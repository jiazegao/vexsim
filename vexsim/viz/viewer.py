"""Live top-down viewer (pygame): drive with keyboard or gamepad, watch autonomous, replay logs.

Keys:
  Space pause/resume    .  step one tick (paused)    + / -  speed    R restart
  G ghost (estimated pose)    T trails    F wheel forces    H help    Esc quit
  Driving (virtual V5 controller): W/S left stick Y, A/D right stick X (arcade),
  Up/Down right stick Y (tank), Left/Right left stick X, Shift = half stick,
  Q/Z = L1/L2, E/C = R1/R2, I/L/K/J = X/A/B/Y, T/G/F/H (with Ctrl) = d-pad.
A connected gamepad is used too (Xbox layout mapped to the V5 controller by position).
"""

from __future__ import annotations

import math
import os
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from vexsim.algorithms.localization.base import Pose
from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.geometry import signed_area
from vexsim.runtime.recorder import Log
from vexsim.runtime.simulation import Simulation
from vexsim.units import m_to_in

# Reference palette (dataviz skill) and neutrals.
SURFACE = (252, 252, 251)
PANEL = (244, 243, 240)
TEXT = (11, 11, 11)
TEXT_2 = (82, 81, 78)
GRID = (214, 213, 208)
WALL = (60, 60, 58)
ROBOT = (40, 40, 38)
ESTIMATE = (42, 120, 214)  # series 1
TARGET = (235, 104, 52)  # series 2
OBSTACLE = (150, 149, 145)
PIECE = (237, 161, 0)
TAPE = (255, 255, 255)
TAPE_EDGE = (102, 101, 96)


def _tint(color: tuple[int, int, int], share: float) -> tuple[int, int, int]:
    """``color`` mixed into the field's surface: ``share`` of it, opaque."""
    return tuple(round(s + (c - s) * share) for c, s in zip(color, SURFACE, strict=True))


def _color(text: str | None, default: tuple[int, int, int]) -> tuple[int, int, int]:
    """A "#rrggbb" color from a field config, or the default."""
    if text and len(text) == 7 and text.startswith("#"):
        try:
            return tuple(int(text[i : i + 2], 16) for i in (1, 3, 5))
        except ValueError:
            pass
    return default


TRAIL = (27, 175, 122)  # series 3
SLIP_LOW, SLIP_HIGH = (90, 90, 86), (227, 73, 72)  # wheel color: grip in use -> sliding

SPEEDS = [0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0, math.inf]
FIELD_PX = 680
PANEL_PX = 380
MARGIN = 20

KEY_ANALOG = {  # key name -> (channel, sign)
    "w": ("LEFT_Y", 1), "s": ("LEFT_Y", -1),
    "d": ("RIGHT_X", 1), "a": ("RIGHT_X", -1),
    "up": ("RIGHT_Y", 1), "down": ("RIGHT_Y", -1),
    "right": ("LEFT_X", 1), "left": ("LEFT_X", -1),
}  # fmt: skip
KEY_BUTTONS = {
    "q": "L1", "z": "L2", "e": "R1", "c": "R2", "i": "X", "l": "A", "k": "B", "j": "Y",
}  # fmt: skip
CTRL_DPAD = {"t": "UP", "g": "DOWN", "f": "LEFT", "h": "RIGHT"}


@dataclass
class WheelView:
    x: float  # field inches
    y: float
    heading: float  # radians
    length: float  # inches
    slip: float  # 0..1 (share of the friction limit in use)
    lateral_force: float  # N, across the grip direction (+left of it)
    roller_angle: float = 0.0  # radians; mecanum rollers turn the grip direction


@dataclass
class Snapshot:
    time: float
    phase: str
    robot_name: str
    footprint: tuple[float, float]  # of the box around a shape
    true_pose: Pose
    est_pose: Pose | None
    speed_in_s: float
    battery_v: float
    battery_soc: float
    motors: list[tuple[int, float, float, bool]]  # port, current A, temperature C, over temp
    wheels: list[WheelView] = field(default_factory=list)
    console: list[str] = field(default_factory=list)
    lcd: list[str] = field(default_factory=list)  # brain screen lines from C++ programs
    overlay_path: np.ndarray | None = None  # (n, 2) inches
    overlay_target: tuple[float, float, float | None] | None = None
    sticks: dict[str, int] = field(default_factory=dict)
    outline: list[list[tuple[float, float]]] | None = None  # a body.shape's edge (robot frame)
    front: float | None = None  # how far ahead of its origin the robot's front is
    field_in: tuple[float, float] = (144.0, 144.0)  # inside the walls
    wall_contacts: list[tuple[float, float]] = field(default_factory=list)  # inches
    # Game elements, inches: obstacles as polygons or (x, y, r) circles (color, solid), lower
    # ones first (taller ones are drawn over them, as the field looks from above), and pieces
    # as (x, y, r, color).
    obstacles: list[tuple[str, tuple, str | None, bool]] = field(default_factory=list)
    pieces: list[tuple[float, float, float, str | None]] = field(default_factory=list)
    # The tape on its floor, inches: each line's corners, its color, and whether it's a divider,
    # whose crossing a run is judged by.
    tape: list[tuple[tuple, str | None, bool]] = field(default_factory=list)


class KeyboardInput:
    """Virtual V5 controller driven by held keys (and a gamepad, if one is connected)."""

    def __init__(self) -> None:
        self.held: set[str] = set()
        self.gamepad = None

    def poll(self, time_s: float) -> tuple[dict[str, float], set[str]]:
        scale = 63.0 if {"left shift", "right shift"} & self.held else 127.0
        ctrl = {"left ctrl", "right ctrl"} & self.held
        analog: dict[str, float] = {}
        digital: set[str] = set()
        for key in self.held:
            if ctrl and key in CTRL_DPAD:
                digital.add(CTRL_DPAD[key])
            elif key in KEY_ANALOG and not ctrl:
                channel, sign = KEY_ANALOG[key]
                analog[channel] = analog.get(channel, 0.0) + sign * scale
            elif key in KEY_BUTTONS:
                digital.add(KEY_BUTTONS[key])
        if self.gamepad is not None:
            pad_analog, pad_digital = self.gamepad.poll()
            for k, v in pad_analog.items():
                if abs(v) > abs(analog.get(k, 0.0)):
                    analog[k] = v
            digital |= pad_digital
        return analog, digital


class Gamepad:
    """First connected game controller, through SDL's GameController mapping."""

    BUTTONS = {  # SDL button -> V5 button, matched by position on the controller
        "a": "B", "b": "A", "x": "Y", "y": "X",
        "leftshoulder": "L1", "rightshoulder": "R1",
        "dpup": "UP", "dpdown": "DOWN", "dpleft": "LEFT", "dpright": "RIGHT",
    }  # fmt: skip

    def __init__(self, controller) -> None:
        self.c = controller

    @classmethod
    def first(cls):
        try:
            from pygame._sdl2 import controller as sdl_controller

            sdl_controller.init()
            for i in range(sdl_controller.get_count()):
                if sdl_controller.is_controller(i):
                    return cls(sdl_controller.Controller(i))
        except (ImportError, AttributeError, Exception):  # optional; keyboard still works
            return None
        return None

    def poll(self) -> tuple[dict[str, float], set[str]]:
        import pygame

        def axis(a: int) -> float:
            value = self.c.get_axis(a) / 32767.0
            return 0.0 if abs(value) < 0.08 else value * 127.0

        analog = {
            "LEFT_X": axis(pygame.CONTROLLER_AXIS_LEFTX),
            "LEFT_Y": -axis(pygame.CONTROLLER_AXIS_LEFTY),
            "RIGHT_X": axis(pygame.CONTROLLER_AXIS_RIGHTX),
            "RIGHT_Y": -axis(pygame.CONTROLLER_AXIS_RIGHTY),
        }
        digital = set()
        for name, v5 in self.BUTTONS.items():
            if self.c.get_button(getattr(pygame, f"CONTROLLER_BUTTON_{name.upper()}")):
                digital.add(v5)
        if self.c.get_axis(pygame.CONTROLLER_AXIS_TRIGGERLEFT) > 16000:
            digital.add("L2")
        if self.c.get_axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) > 16000:
            digital.add("R2")
        return analog, digital


class LiveSource:
    """Snapshots of a running Simulation; ``factory`` rebuilds it for restart."""

    def __init__(self, factory: Callable[[], Simulation]):
        self.factory = factory
        self.sim = factory()

    def restart(self) -> None:
        self.sim.close()
        self.sim = self.factory()

    @property
    def time(self) -> float:
        return self.sim.world.time

    def advance(self, seconds: float) -> None:
        for _ in range(max(0, round(seconds * 1000))):
            self.sim.world.step()

    def snapshot(self) -> Snapshot:
        sim, robot = self.sim, self.sim.robot
        cfg = robot.config
        x, y, h = robot.pose
        c, s = math.cos(h), math.sin(h)
        contacts = robot.contacts
        wheels = []
        for i, w in enumerate(cfg.drivetrain.wheels):
            wx, wy = w.pos_in
            limit = max(robot.grip_mu[i] * contacts.normal[i], 1e-9)
            slip = min(1.0, abs(contacts.traction_force[i]) / limit) if len(contacts.slip) else 0.0
            wheels.append(
                WheelView(
                    x=m_to_in(x) + c * wx - s * wy,
                    y=m_to_in(y) + s * wx + c * wy,
                    heading=h + math.radians(w.heading_deg),
                    length=w.diameter_in,
                    slip=slip,
                    lateral_force=float(contacts.lateral_force[i]) if len(contacts.slip) else 0.0,
                    roller_angle=math.radians(w.roller_angle),
                )
            )
        u, v, _ = robot.body_velocity
        overlay_path, overlay_target = None, None
        chassis = sim.bot.chassis
        active = chassis.active if chassis else None
        if active is not None:
            path = getattr(active, "path", None)
            trajectory = getattr(active, "trajectory", None)
            if path is not None:
                overlay_path = np.asarray(path)
            elif trajectory is not None:
                overlay_path = trajectory.states[:, :2]
            if hasattr(active, "x") and hasattr(active, "y"):
                overlay_target = (active.x, active.y, getattr(active, "heading", None))
        return Snapshot(
            time=sim.world.time,
            phase=sim.phase,
            robot_name=cfg.name or "robot",
            footprint=cfg.body.size_in,
            true_pose=Pose.from_si(robot.pose),
            est_pose=(
                sim.estimated_pose if sim.localizer_ready or sim.reported_pose is not None else None
            ),
            speed_in_s=m_to_in(math.hypot(u, v)),
            battery_v=robot.power.bus_voltage,
            battery_soc=robot.power.battery.soc,
            motors=[
                (p, abs(m.current), m.temperature_c, m.over_temp)
                for p, m in sorted(robot.motors.items())
            ],
            wheels=wheels,
            console=sim.console[-8:],
            lcd=[sim.lcd[k] for k in sorted(sim.lcd) if sim.lcd[k].strip()],
            overlay_path=overlay_path,
            overlay_target=overlay_target,
            sticks=dict(sim.controller.analog),
            field_in=sim.field.size_in,
            wall_contacts=[(m_to_in(c.point[0]), m_to_in(c.point[1])) for c in robot.wall_contacts],
            tape=_tape(sim.field),
            **_elements(sim),
            **_shape(cfg),
        )


def _shape(cfg: RobotConfig) -> dict:
    """A body.shape's outline and front, for drawing it (none: the footprint rectangle)."""
    if cfg.body.shape is None:
        return {}
    return {"outline": cfg.body.outline.loops(), "front": cfg.body.outline.front()}


def _elements(sim) -> dict:
    arena = sim.arena
    if arena is None:
        return {}
    obstacles = []
    tall = float("inf")  # (one of no height is taller than any sensor)
    for shape in sorted(arena.obstacles, key=lambda o: tall if o.height is None else o.height):
        if shape.circle:
            x, y = (m_to_in(v) for v in shape.center)
            geometry = (x, y, m_to_in(shape.half[0]))
            obstacles.append(("circle", geometry, shape.color, shape.solid))
        else:
            corners = tuple((m_to_in(x), m_to_in(y)) for x, y in shape.corners())
            obstacles.append(("polygon", corners, shape.color, shape.solid))
    p = arena.pieces
    pieces = [
        (m_to_in(x), m_to_in(y), m_to_in(r), color)
        for (x, y), r, color in zip(p.position, p.radius, p.colors, strict=True)
    ]
    return {"obstacles": obstacles, "pieces": pieces}


MIN_TAPE_IN = 0.8  # a line narrower than this (or with no width) is drawn as wide


def _tape(cfg: FieldConfig) -> list[tuple[tuple, str | None, bool]]:
    """A field's ``autonomous_line``s; one with no length goes on past the walls (drawing it
    stops there)."""
    found = []
    for line in cfg.elements:
        if line.type != "autonomous_line":
            continue
        (x, y), h = line.pos_in, math.radians(line.heading_deg)
        along = (line.length_in or 2 * math.hypot(*cfg.size_in)) / 2
        across = max(line.width_in or 0.0, MIN_TAPE_IN) / 2
        corners = tuple(
            (x + a * math.cos(h) - b * math.sin(h), y + a * math.sin(h) + b * math.cos(h))
            for a, b in ((along, across), (-along, across), (-along, -across), (along, -across))
        )
        found.append((corners, line.color, line.role == "divider"))
    return found


class ReplaySource:
    """Snapshots read back from a telemetry log."""

    def __init__(self, config: RobotConfig, log: Log):
        self.config, self.log = config, log
        self._t = float(log["time_s"][0])

    def restart(self) -> None:
        self._t = float(self.log["time_s"][0])

    @property
    def time(self) -> float:
        return self._t

    def advance(self, seconds: float) -> None:
        self._t = min(self._t + seconds, float(self.log["time_s"][-1]))

    def snapshot(self) -> Snapshot:
        log = self.log
        i = int(np.searchsorted(log["time_s"], self._t, side="right")) - 1
        i = max(0, min(i, len(log) - 1))
        est = Pose(log["est_x_in"][i], log["est_y_in"][i], log["est_heading_deg"][i])
        return Snapshot(
            time=float(log["time_s"][i]),
            phase=log.phase[i] + " (replay)",
            robot_name=self.config.name or "robot",
            footprint=self.config.body.size_in,
            true_pose=Pose(log["x_in"][i], log["y_in"][i], log["heading_deg"][i]),
            est_pose=None if math.isnan(est.x) else est,
            speed_in_s=float(log["speed_in_s"][i]),
            battery_v=float(log["battery_v"][i]),
            battery_soc=float(log["battery_soc"][i]),
            motors=[
                (p, float(log[f"motor{p}_current_a"][i]), float(log[f"motor{p}_temp_c"][i]), False)
                for p in log.motor_ports
            ],
            **_shape(self.config),
        )

    @property
    def finished(self) -> bool:
        return self._t >= float(self.log["time_s"][-1])


class Viewer:
    def __init__(self, source, *, headless: bool = False, speed: float = 1.0):
        if headless:
            os.environ["SDL_VIDEODRIVER"] = "dummy"
            os.environ["SDL_AUDIODRIVER"] = "dummy"
        import pygame

        self.pg = pygame
        pygame.init()
        pygame.display.set_caption("vexsim")
        self.screen = pygame.display.set_mode((FIELD_PX + PANEL_PX, FIELD_PX))
        # pygame's default font. Not SysFont: on Windows, pygame 2.6 crashes scanning the
        # registry's font list when an entry isn't text.
        self.font = pygame.font.Font(None, 19)
        self.small = pygame.font.Font(None, 16)
        self.big = pygame.font.Font(None, 24)
        self.source = source
        self.keyboard = KeyboardInput()
        self.keyboard.gamepad = None if headless else Gamepad.first()
        if isinstance(source, LiveSource):
            self._attach_input()
        speed = math.inf if speed <= 0 else speed
        self.speed_index = min(range(len(SPEEDS)), key=lambda i: abs(SPEEDS[i] - speed))
        self.paused = False
        self.show_ghost = self.show_trails = self.show_forces = True
        self.show_help = False
        self.running = True
        self.trail_true: deque = deque(maxlen=4000)
        self.trail_est: deque = deque(maxlen=4000)
        self._last_trail_t = -1.0
        self._clock = pygame.time.Clock()
        self.actual_rate = 0.0

    # --- control ----------------------------------------------------------------------

    def _attach_input(self) -> None:
        self.source.sim.input_source = self.keyboard

    @property
    def speed(self) -> float:
        return SPEEDS[self.speed_index]

    def handle(self, event) -> None:
        pg = self.pg
        if event.type == pg.QUIT:
            self.running = False
        elif event.type in (pg.KEYDOWN, pg.KEYUP):
            name = pg.key.name(event.key)
            if event.type == pg.KEYUP:
                self.keyboard.held.discard(name)
                return
            self.keyboard.held.add(name)
            ctrl = bool({"left ctrl", "right ctrl"} & self.keyboard.held)
            if name == "escape":
                self.running = False
            elif name == "space":
                self.paused = not self.paused
            elif name == "." and self.paused:
                self.source.advance(0.001)
            elif name in ("=", "+", "[+]"):
                self.speed_index = min(self.speed_index + 1, len(SPEEDS) - 1)
            elif name in ("-", "[-]"):
                self.speed_index = max(self.speed_index - 1, 0)
            elif name == "r":
                self.source.restart()
                if isinstance(self.source, LiveSource):
                    self._attach_input()
                self.trail_true.clear()
                self.trail_est.clear()
            elif ctrl:
                return
            elif name == "g" and not ctrl:
                self.show_ghost = not self.show_ghost
            elif name == "t":
                self.show_trails = not self.show_trails
            elif name == "f":
                self.show_forces = not self.show_forces
            elif name == "h":
                self.show_help = not self.show_help

    def frame(self, wall_dt: float) -> None:
        """Advance by ``wall_dt`` seconds of wall time (scaled by the speed) and draw."""
        for event in self.pg.event.get():
            self.handle(event)
        if not self.paused:
            before = self.source.time
            if math.isinf(self.speed):
                budget = self.pg.time.get_ticks() + 30  # run flat out for ~30 ms of wall time
                while self.pg.time.get_ticks() < budget:
                    self.source.advance(0.01)
            else:
                self.source.advance(min(wall_dt * self.speed, 0.25))
            if wall_dt > 0:
                self.actual_rate = (self.source.time - before) / wall_dt
        self.draw(self.source.snapshot())

    def run(self) -> None:
        while self.running:
            wall_dt = self._clock.tick(60) / 1000.0
            self.frame(wall_dt)
            self.pg.display.flip()
            if isinstance(self.source, ReplaySource) and self.source.finished:
                self.paused = True
        self.pg.quit()

    def save(self, path: str) -> None:
        self.pg.image.save(self.screen, path)

    def prefill_trails(self, true_xy, est_xy=()) -> None:
        """Seed the trails with a recorded path (inches), e.g. for a still frame."""
        self.trail_true.extend(self._to_px(x, y) for x, y in true_xy)
        self.trail_est.extend(self._to_px(x, y) for x, y in est_xy if x == x)  # skip NaN

    # --- drawing ------------------------------------------------------------------------

    def _to_px(self, x: float, y: float) -> tuple[int, int]:
        scale = (FIELD_PX - 2 * MARGIN) / 144.0
        return round(MARGIN + (x + 72.0) * scale), round(MARGIN + (72.0 - y) * scale)

    def _polygon(self, pose: Pose, points) -> list[tuple[int, int]]:
        """Robot-frame points (inches) on the screen, the robot at ``pose``."""
        h = math.radians(pose.heading)
        c, s = math.cos(h), math.sin(h)
        return [self._to_px(pose.x + c * a - s * b, pose.y + s * a + c * b) for a, b in points]

    def draw(self, snap: Snapshot) -> None:
        pg, scr = self.pg, self.screen
        scr.fill(SURFACE)
        scale = (FIELD_PX - 2 * MARGIN) / 144.0
        for k in range(7):  # 24 in tiles
            a = MARGIN + round(k * 24 * scale)
            pg.draw.line(scr, GRID, (a, MARGIN), (a, FIELD_PX - MARGIN))
            pg.draw.line(scr, GRID, (MARGIN, a), (FIELD_PX - MARGIN, a))
        half_x, half_y = snap.field_in[0] / 2, snap.field_in[1] / 2
        left, top = self._to_px(-half_x, half_y)
        right, bottom = self._to_px(half_x, -half_y)
        walls = pg.Rect(left, top, right - left, bottom - top)
        scr.set_clip(walls)
        for corners, color, divider in snap.tape:
            self._draw_tape([self._to_px(x, y) for x, y in corners], _color(color, TAPE), divider)
        scr.set_clip(None)
        pg.draw.rect(scr, WALL, walls, 3)
        for kind, geometry, color, solid in snap.obstacles:
            fill = _color(color, OBSTACLE)
            # drive-over elements faint, in outline: an opaque tint, so a taller part drawn
            # over a lower one hides it, as seen from above
            pale = fill if solid else _tint(fill, 0.3)
            if kind == "circle":
                x, y, r = geometry
                center, radius = self._to_px(x, y), max(2, round(r * scale))
                pg.draw.circle(scr, pale, center, radius)
                if not solid:
                    pg.draw.circle(scr, fill, center, radius, 2)
            else:
                corners = [self._to_px(x, y) for x, y in geometry]
                pg.draw.polygon(scr, pale, corners)
                if not solid:
                    pg.draw.polygon(scr, fill, corners, 2)
        for x, y, r, color in snap.pieces:
            center = self._to_px(x, y)
            pg.draw.circle(scr, _color(color, PIECE), center, max(2, round(r * scale)))
            pg.draw.circle(scr, WALL, center, max(2, round(r * scale)), 1)

        if snap.time - self._last_trail_t >= 0.03 or snap.time < self._last_trail_t:
            self.trail_true.append(self._to_px(snap.true_pose.x, snap.true_pose.y))
            if snap.est_pose is not None:
                self.trail_est.append(self._to_px(snap.est_pose.x, snap.est_pose.y))
            self._last_trail_t = snap.time
        if self.show_trails:
            if len(self.trail_true) > 1:
                pg.draw.lines(scr, TRAIL, False, list(self.trail_true), 2)
            if self.show_ghost and len(self.trail_est) > 1:
                pg.draw.lines(scr, ESTIMATE, False, list(self.trail_est), 1)

        if snap.overlay_path is not None and len(snap.overlay_path) > 1:
            pg.draw.lines(scr, TARGET, False, [self._to_px(x, y) for x, y in snap.overlay_path], 2)
        if snap.overlay_target is not None:
            tx, ty, th = snap.overlay_target
            px, py = self._to_px(tx, ty)
            pg.draw.circle(scr, TARGET, (px, py), 7, 2)
            if th is not None:
                end = self._to_px(
                    tx + 8 * math.cos(math.radians(th)), ty + 8 * math.sin(math.radians(th))
                )
                pg.draw.line(scr, TARGET, (px, py), end, 2)

        length, width = snap.footprint
        half = (length / 2, width / 2)
        rect = [(half[0], half[1]), (-half[0], half[1]), (-half[0], -half[1]), (half[0], -half[1])]
        loops = snap.outline or [rect]
        if self.show_ghost and snap.est_pose is not None:
            for loop in loops:
                pg.draw.polygon(scr, ESTIMATE, self._polygon(snap.est_pose, loop), 2)
        overlay = pg.Surface(scr.get_size(), pg.SRCALPHA)
        for loop in loops:
            if signed_area(loop) > 0:  # not a hole
                pg.draw.polygon(overlay, (*ROBOT, 70), self._polygon(snap.true_pose, loop))
        scr.blit(overlay, (0, 0))
        for loop in loops:
            pg.draw.polygon(scr, ROBOT, self._polygon(snap.true_pose, loop), 2)
        h = math.radians(snap.true_pose.heading)
        front = length / 2 if snap.front is None else snap.front
        nose = self._to_px(
            snap.true_pose.x + front * math.cos(h), snap.true_pose.y + front * math.sin(h)
        )
        pg.draw.line(scr, ROBOT, self._to_px(snap.true_pose.x, snap.true_pose.y), nose, 3)

        for w in snap.wheels:
            k = w.slip
            color = tuple(
                round(lo + (hi - lo) * k) for lo, hi in zip(SLIP_LOW, SLIP_HIGH, strict=True)
            )
            half = w.length / 2
            a = self._to_px(w.x - half * math.cos(w.heading), w.y - half * math.sin(w.heading))
            b = self._to_px(w.x + half * math.cos(w.heading), w.y + half * math.sin(w.heading))
            pg.draw.line(scr, color, a, b, 6)
            if w.roller_angle:  # mecanum: a stroke along the ground rollers' axis
                g = w.heading + w.roller_angle
                q = 0.35 * w.length
                a = self._to_px(w.x - q * math.cos(g), w.y - q * math.sin(g))
                b = self._to_px(w.x + q * math.cos(g), w.y + q * math.sin(g))
                pg.draw.line(scr, SURFACE, a, b, 2)
            if self.show_forces and abs(w.lateral_force) > 0.2:
                n = w.heading + w.roller_angle + math.pi / 2
                d = w.lateral_force * 0.6  # inches per newton
                end = self._to_px(w.x + d * math.cos(n), w.y + d * math.sin(n))
                pg.draw.line(scr, TARGET, self._to_px(w.x, w.y), end, 2)

        for x, y in snap.wall_contacts:
            pg.draw.circle(scr, TARGET, self._to_px(x, y), 5)

        self._draw_panel(snap)

    def _draw_tape(self, corners: list, color: tuple, divider: bool) -> None:
        """A line on the floor, edged so white tape shows on it, with dashes down the middle of
        one a run is judged by crossing, as the app draws them."""
        pg, scr = self.pg, self.screen
        pg.draw.polygon(scr, color, corners)
        pg.draw.polygon(scr, TAPE_EDGE, corners, 1)
        if not divider:
            return
        (ax, ay), (bx, by), (cx, cy), (dx, dy) = corners
        start, end = ((ax + dx) / 2, (ay + dy) / 2), ((bx + cx) / 2, (by + cy) / 2)
        length = math.dist(start, end) or 1.0
        ux, uy = (end[0] - start[0]) / length, (end[1] - start[1]) / length
        ink = TEXT if sum(color) > 382 else SURFACE
        for at in range(0, round(length), 12):
            a, b = at, min(at + 7, length)
            pg.draw.line(
                scr,
                ink,
                (start[0] + a * ux, start[1] + a * uy),
                (start[0] + b * ux, start[1] + b * uy),
            )

    def _text(self, text: str, pos: tuple[int, int], font=None, color=TEXT) -> int:
        surface = (font or self.font).render(text, True, color)
        self.screen.blit(surface, pos)
        return pos[1] + surface.get_height() + 3

    def _draw_panel(self, snap: Snapshot) -> None:
        pg, scr = self.pg, self.screen
        x0 = FIELD_PX
        pg.draw.rect(scr, PANEL, (x0, 0, PANEL_PX, FIELD_PX))
        x = x0 + 16
        y = self._text(snap.robot_name, (x, 14), self.big)
        speed = "max" if math.isinf(self.speed) else f"{self.speed:g}x"
        state = "PAUSED" if self.paused else f"{speed} (actual {self.actual_rate:.1f}x)"
        y = self._text(f"t = {snap.time:6.2f} s   {snap.phase}", (x, y + 4))
        y = self._text(state, (x, y), color=TEXT_2)

        t, e = snap.true_pose, snap.est_pose
        y = self._text(f"true  x {t.x:7.1f}  y {t.y:7.1f}  h {t.heading_360:6.1f}", (x, y + 8))
        if e is not None:
            err = e.distance_to(t)
            y = self._text(
                f"est   x {e.x:7.1f}  y {e.y:7.1f}  h {e.heading_360:6.1f}",
                (x, y),
                color=ESTIMATE,
            )
            y = self._text(f"odometry error {err:5.2f} in", (x, y), color=TEXT_2)
        y = self._text(f"speed {snap.speed_in_s:5.1f} in/s", (x, y))
        y = self._text(f"battery {snap.battery_v:5.2f} V  {snap.battery_soc * 100:5.1f} %", (x, y))

        y += 8
        y = self._text("motor   current            temp", (x, y), self.small, TEXT_2)
        for port, amps, temp, hot in snap.motors:
            self._text(f"{port:>3}", (x, y), self.small)
            bar_w = 150
            pg.draw.rect(scr, GRID, (x + 40, y + 2, bar_w, 10))
            pg.draw.rect(
                scr,
                TARGET if hot else ESTIMATE,
                (x + 40, y + 2, round(bar_w * min(amps / 2.5, 1.0)), 10),
            )
            self._text(f"{amps:4.2f} A", (x + 196, y), self.small)
            y = self._text(f"{temp:5.1f} C", (x + 252, y), self.small, TARGET if hot else TEXT)

        if snap.sticks:
            s = snap.sticks
            y = self._text(
                f"sticks  LY {s.get('LEFT_Y', 0):4d}  LX {s.get('LEFT_X', 0):4d}  "
                f"RY {s.get('RIGHT_Y', 0):4d}  RX {s.get('RIGHT_X', 0):4d}",
                (x, y + 8),
                self.small,
                TEXT_2,
            )
        if snap.lcd:
            y = self._text("brain screen", (x, y + 8), self.small, TEXT_2)
            for line in snap.lcd[:8]:
                y = self._text(line[:58], (x, y), self.small)
        y = self._text("console", (x, y + 8), self.small, TEXT_2)
        for line in snap.console[-8:]:
            y = self._text(line[:58], (x, y), self.small)
        hint = "H help   Space pause   +/- speed   R restart   Esc quit"
        self._text(hint, (x, FIELD_PX - 24), self.small, TEXT_2)
        if self.show_help:
            self._draw_help()

    def _draw_help(self) -> None:
        pg = self.pg
        lines = (__doc__ or "").strip().splitlines()
        box = pg.Surface((FIELD_PX - 80, 24 + 20 * len(lines)), pg.SRCALPHA)
        box.fill((*SURFACE, 240))
        self.screen.blit(box, (40, 40))
        y = 52
        for line in lines:
            y = self._text(line, (56, y), self.small)
