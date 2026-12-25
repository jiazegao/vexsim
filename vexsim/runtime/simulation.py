"""A ready-to-run simulation: world, robot, sensors, odometry, a program, and telemetry.

Each tick: sensors sample -> controller input and odometry update (every 10 ms)
-> the program runs (checked every 1 ms) -> physics -> telemetry.

A program is a Python module of generator functions, or a native program such
as ``vexsim.bridge.CppProgram`` (compiled PROS code) that provides
``attach(sim)``, ``start_phase(name, limit_s, now_us)`` and ``close()``.
"""

from __future__ import annotations

import csv
import math
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from types import ModuleType
from typing import Any, Protocol

import numpy as np

from vexsim.algorithms.localization.base import Localizer, Pose
from vexsim.algorithms.localization.baselines import baseline_localizers
from vexsim.api import delay
from vexsim.api.chassis import Chassis
from vexsim.api.devices import (
    ANALOG,
    Controller,
    Distance,
    Gps,
    Imu,
    Motor,
    MotorGroup,
    Rotation,
)
from vexsim.api.drive import Drive
from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.devices.devices import ImuDevice
from vexsim.devices.specs import preset_label
from vexsim.devices.suite import SensorSuite, gps_note
from vexsim.physics.arena import Arena
from vexsim.physics.field import Walls
from vexsim.physics.motor import BrakeMode, V5Motor, zero_volt_note
from vexsim.physics.params import assumptions, resolve_params
from vexsim.physics.robot import Robot
from vexsim.physics.world import PRIORITY_CONTROL, PRIORITY_RECORD, World
from vexsim.runtime.drawing import Drawings, Pen
from vexsim.runtime.motions import MotionLog
from vexsim.runtime.program import Coroutine, as_generator
from vexsim.runtime.recorder import Recorder
from vexsim.runtime.settings import Setting, Settings, text_of
from vexsim.units import in_to_m, m_to_in

ORIGIN = Pose(0.0, 0.0, 0.0)

MODES: dict[str, list[tuple[str, float | None]]] = {
    "autonomous": [("initialize", None), ("autonomous", None)],
    "driver": [("initialize", None), ("opcontrol", None)],
    "match": [("initialize", None), ("autonomous", 15.0), ("opcontrol", 105.0)],
    "skills": [("initialize", None), ("autonomous", 60.0)],
}


class InputSource(Protocol):
    def poll(self, time_s: float) -> tuple[dict[str, float], set[str]]: ...


@dataclass
class ScriptedInput:
    """Controller input from time-stamped keyframes; each one holds until the next."""

    keyframes: list[tuple[float, dict[str, float], set[str]]] = field(default_factory=list)

    def poll(self, time_s: float) -> tuple[dict[str, float], set[str]]:
        current: tuple[dict[str, float], set[str]] = ({}, set())
        for t, analog, digital in self.keyframes:
            if t > time_s:
                break
            current = (analog, digital)
        return current

    @classmethod
    def from_csv(cls, path: str | Path) -> ScriptedInput:
        """Columns: time_s, any of LEFT_X/LEFT_Y/RIGHT_X/RIGHT_Y, and buttons (space-separated)."""
        frames = []
        with Path(path).open(newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                analog = {k: float(row[k]) for k in ANALOG if row.get(k) not in (None, "")}
                buttons = set((row.get("buttons") or "").upper().split())
                frames.append((float(row["time_s"]), analog, buttons))
        return cls(sorted(frames, key=lambda f: f[0]))


class Bot:
    """What a robot program receives: device constructors, the controller, the drive, a clock.

    ``bot.drive`` drives any drivetrain from stick-style inputs. ``bot.chassis`` adds
    LemLib-style motions on the left and right sides (differential drives and H-drives).
    ``bot.draw`` draws on the field, to debug with (``vexsim.runtime.drawing``).
    """

    def __init__(self, sim: Simulation):
        self._sim = sim
        self.controller = sim.controller
        self.draw = Pen(sim.drawings)
        drive = sim.robot.config.drivetrain
        self.drive = Drive(sim)
        self.chassis: Chassis | None = None
        if drive.type in ("differential", "hdrive"):
            left = MotorGroup(sim, drive.gearing["left"].motors)
            right = MotorGroup(sim, drive.gearing["right"].motors)
            self.chassis = Chassis(sim, left, right)

    # PROS-style constructors
    def Motor(self, port: int) -> Motor:  # noqa: N802 - mirrors pros::Motor
        return Motor(self._sim, port)

    def MotorGroup(self, ports: list[int]) -> MotorGroup:  # noqa: N802
        return MotorGroup(self._sim, ports)

    def Imu(self, port: int) -> Imu:  # noqa: N802
        return Imu(self._sim, port)

    def Rotation(self, port: int) -> Rotation:  # noqa: N802
        return Rotation(self._sim, port)

    def Distance(self, port: int) -> Distance:  # noqa: N802
        return Distance(self._sim, port)

    def Gps(self, port: int, *args: float) -> Gps:  # noqa: N802
        """``Gps(port[, x, y, heading][, x_offset, y_offset])``, as pros::Gps's constructors."""
        if len(args) == 2:
            return Gps(self._sim, port, x_offset=args[0], y_offset=args[1])
        return Gps(self._sim, port, *args)

    def millis(self) -> int:
        return self._sim.world.clock.us // 1000

    def battery_voltage_mv(self) -> int:
        return round(self._sim.robot.power.bus_voltage * 1000)

    def print(self, *args: Any) -> None:
        """Print to the console panel (and the terminal), stamped with simulation time."""
        self._sim.log(" ".join(str(a) for a in args))

    def setting(
        self,
        name: str,
        default: float | bool | str = "",
        *,
        label: str = "",
        group: str = "",
        about: str = "",
        choices: tuple[str, ...] | list[str] = (),
    ) -> Any:
        """A value this program takes from its run's environment (``vexsim run --env
        NAME=value``, a sweep's ``vary``): the variable's, as ``default``'s kind (a number, on
        or off, or text), or ``default`` where the run doesn't say. Saying which settings a
        program reads, and what its own code has for each, is what lets the app offer them
        as a form in its run bar, and its Sweeps page offer them to vary
        (``vexsim.runtime.settings``). Call it as the program starts: in initialize()."""
        import os

        kind, value = text_of(default)
        listed = tuple(str(c) for c in choices)
        if listed and kind == "text":
            kind = "choice"
        self._sim.settings.say(Setting(name, kind, value, label, group, about, listed))
        given = os.environ.get(name)
        if given is None:
            return default
        if kind == "flag":
            word = given.strip().lower()
            if word in ("1", "true", "on", "yes"):
                return True
            return False if word in ("0", "false", "off", "no") else default
        if kind == "number":
            try:
                number = float(given)
            except ValueError:
                return default
            whole = isinstance(default, int) and number == int(number)
            return int(number) if whole else number
        return given

    def motion_started(
        self,
        name: str,
        *,
        x: float | None = None,
        y: float | None = None,
        heading: float | None = None,
        facing: bool = False,
        tolerance_in: float | None = None,
        tolerance_deg: float | None = None,
    ) -> int:
        """Say that a motion of the program's own starts, and what it aims for: a point (x, y,
        inches), a heading to end at (degrees counter-clockwise from +x, as the chassis has
        them), or with ``facing`` the point to end facing. The run then says how far the robot
        really was from that when the motion ended, apart from how far the program thought
        it was (``vexsim run --headless``, the app's Motions tab, a sweep's steps). The
        chassis says this of its own motions; this is for one the program drives itself.
        Returns the motion's number, for ``motion_ended``."""
        from vexsim.runtime.motions import Target

        shown = None
        if heading is not None:  # (the log keeps headings as LemLib does: say it as written)
            at = "" if x is None or y is None else f"({x:g}, {y:g}) at "
            shown = None if facing else f"{at}{heading:g}°"
        theta = None if heading is None else (heading if facing else (90.0 - heading) % 360.0)
        target = Target(x, y, theta, facing, tolerance_in, tolerance_deg, shown)
        return self._sim.motions.begin(name, target)

    def motion_ended(self, number: int, result: str = "done", how: str = "settled") -> None:
        """Say that the motion ``motion_started`` numbered has ended: ``result`` in the
        program's own word ("done", "timeout"...), and ``how`` as the run sorts it: "settled"
        (it stopped on its target), "passed" (it went through it, on to the next) or "gave up"
        (a timeout, a stall)."""
        from vexsim.runtime.motions import ENDS

        if how not in ENDS:
            raise ValueError(f"how a motion ended is one of {', '.join(ENDS)}, not {how!r}")
        self._sim.motions.ended(number, result, how)

    def sensor_use(self, sensors: Mapping[int, str]) -> None:
        """Say which distance sensors the program's localizer used on its last update: for
        each one it reads, by port, "used", or in one word why it didn't ("obstacle": its beam
        crosses an obstacle; "out_of_range", ...). The app draws the beams of the sensors it
        left out faint, and its readings say why, live and in recorded runs. A sensor not named
        is drawn as usual, and so is every one once the program says none (``{}``: its
        localizer stopped). As ``vexsim::sensor_use`` has it in C++: a space in a word becomes
        an underscore."""
        use = {}
        for port, word in sensors.items():
            if 1 <= int(port) <= 21:
                text = str(word)[:40] if word else "unused"
                use[int(port)] = "".join("_" if c <= " " else c for c in text)
        self._sim.sensor_use = use

    @property
    def pose(self) -> Pose:
        return self._sim.estimated_pose


def default_initialize(bot: Bot) -> Iterator[Any]:
    """Wait for every IMU to finish calibrating, like ``imu.reset(true)`` in initialize()."""
    imus = [d for d in bot._sim.sensors.devices.values() if isinstance(d, ImuDevice)]
    while any(d.calibrating or d.value is None for d in imus):
        yield delay(10)


def default_autonomous(bot: Bot) -> Iterator[Any]:
    """No autonomous(): the robot sits still until field control ends the period, as with
    PROS's empty default (a match's 15 s go by)."""
    while True:
        yield delay(10)


def default_opcontrol(bot: Bot) -> Iterator[Any]:
    """Arcade drive: left stick forward/back, right stick turns. Drivetrains that can
    strafe also strafe with the left stick's sideways axis."""
    controller = bot.controller
    while True:
        forward, turn = controller.get_analog("LEFT_Y"), controller.get_analog("RIGHT_X")
        if bot.drive.holonomic:
            bot.drive.move(forward, controller.get_analog("LEFT_X"), turn)
        elif bot.chassis is not None:
            bot.chassis.arcade(forward, turn)
        else:
            bot.drive.move(forward, 0.0, turn)
        yield delay(10)


DEFAULTS = {
    "initialize": default_initialize,
    "autonomous": default_autonomous,
    "opcontrol": default_opcontrol,
}


class Simulation:
    def __init__(
        self,
        config: RobotConfig,
        *,
        program: ModuleType | None = None,
        field: FieldConfig | None = None,
        seed: int = 0,
        robot_seed: int | None = None,
        run_seed: int | None = None,
        noise: str | None = None,
        start: Pose = ORIGIN,
        believed_start: Pose | None = None,
        battery_soc: float = 1.0,
        localizer: Localizer | None = None,
        input_source: InputSource | None = None,
        record: bool = True,
        echo: Callable[[str], None] | None = print,
        walls: bool = True,
        drawings: bool = True,
    ):
        """``drawings`` False: nothing shows what the robot code draws on the field, so it
        isn't kept (and C++ code isn't asked for it): for runs nobody watches."""
        self.config = config
        self.field = field or FieldConfig()
        self.world = World(seed=seed if run_seed is None else run_seed, robot_seed=robot_seed)
        si_start = (in_to_m(start.x), in_to_m(start.y), start.heading * 3.141592653589793 / 180)
        params = resolve_params(config.overrides)
        # Game elements need the full arena; an empty field only needs its walls.
        self.arena: Arena | None = None
        boundary: Walls | Arena | None = None
        if walls:
            boundary = Walls.of(self.field, params.field)
            if self.field.elements:
                boundary = self.arena = Arena.of(self.field, params.field)
        robot = Robot(config, params=params, pose=si_start, battery_soc=battery_soc, walls=boundary)
        self.robot = self.world.add_system(robot)
        # what it assumes of what nobody has measured (motor.zero_voltage, motor.hold_target)
        cartridges = {motor.cartridge for motor in robot.motors.values()}
        self.assumptions: dict[str, str] = assumptions(params, cartridges)
        self.assumptions["sensor.preset"] = preset_label(config, noise)
        if config.rules:
            self.assumptions["rules"] = config.rules
        if self.arena is not None:
            self.arena.robots.append(robot)
            self.world.add_system(self.arena)  # pieces move after the robot
        self.sensors = SensorSuite(
            self.robot, self.world.rng, field=self.field, noise=noise, arena=self.arena
        )
        self.sensors.attach(self.world)
        # (s, how far it really went to its left, in), as they came
        self.pushes: list[tuple[float, float]] = []
        if self.field.pushes is not None:
            self._schedule_pushes(self.field.pushes)
        native = bool(getattr(program, "native", False))
        baselines = [] if native else baseline_localizers(config)  # robot code localizes itself
        self.localizer = localizer or (baselines[-1] if baselines else None)
        self.localizer_ready = False
        self.start_pose = start  # where the robot really is
        self.believed_start = believed_start or start  # where its odometry starts from
        self.controller = Controller()
        self.input_source = input_source
        self.program = program
        self.native = bool(getattr(program, "native", False))
        self.mode: str | None = None
        self.console: list[str] = []
        self.lcd: dict[int, str] = {}  # brain screen lines (pros::lcd) from native programs
        self.controller_screen: dict[int, str] = {}
        self.reported_pose: Pose | None = None  # the robot code's own estimate, if it reports one
        # which distance sensors the robot code's localizer used on its last update, by port:
        # "used", or its word for why not (vexsim::sensor_use, bot.sensor_use); None: never said
        self.sensor_use: dict[int, str] | None = None
        self._zero_volt_noted: set[str] = set()  # the motor kinds told 0 V in HOLD so far
        self._echo = echo
        if self.arena is not None:
            self.arena.say = self.log  # that it moved a robot that starts on top of something
        # what the robot code drew on the field
        self.drawings = Drawings(warn=self.log, enabled=drawings)
        self.bot = Bot(self)
        self.phase = "disabled"
        self._phases: list[tuple[str, float | None]] = []
        self._current: Coroutine | None = None
        self.recorder = Recorder(self) if record else None
        # the motions the robot code reports, and how its periods ended (runtime/motions.py)
        self.motions = MotionLog(self)
        self.settings = Settings()  # what the program says it reads from its environment

        self.world.every(10, self._before_program, priority=PRIORITY_CONTROL - 1, name="inputs")
        self.world.every(1, self._tick_program, priority=PRIORITY_CONTROL, name="program")
        if self.recorder is not None:
            self.world.every(10, self.recorder.capture, priority=PRIORITY_RECORD, name="record")
        if self.native:
            program.attach(self)  # after the program tick, so a new phase runs in the same ms

    # --- program control -----------------------------------------------------------------

    def start(self, mode: str, *, autonomous_limit_s: float | None = None) -> None:
        """Begin a competition mode; ``autonomous_limit_s`` caps the autonomous period."""
        if mode not in MODES:
            raise ValueError(f"mode must be one of {sorted(MODES)}")
        if (
            mode in ("autonomous", "skills")
            and not self.native
            and not hasattr(self.program, "autonomous")
        ):
            raise ValueError("the program has no autonomous() function")
        self.mode = mode
        for device in self.sensors.devices.values():
            if device.kind == "gps":
                device.strip = self.field.has_strip(mode)
        if note := gps_note(self.config, self.field, mode):
            self.log(note)
        # (name, its time limit, whether field control holds it to that time). A period
        # field control times (a match's, a skills run's) lasts its whole time, whenever
        # its function returns; a limit given to a mode without one only caps the period.
        # A run that follows a log keeps the log's clock, not a field's: its autonomous only
        # sets the code up, and driver control, where the follower drives, starts as it returns.
        own_clock = bool(getattr(self.input_source, "own_clock", False))
        self._phases = [
            (
                name,
                autonomous_limit_s if name == "autonomous" and autonomous_limit_s else limit,
                limit is not None and not own_clock,
            )
            for name, limit in MODES[mode]
        ]
        self._current = None
        self._held = False
        self._returned = False

    @property
    def finished(self) -> bool:
        """The program's last period ended, or its input did (a log it followed)."""
        if getattr(self.input_source, "done", False):
            return True
        return not self._phases and self._current is None and self.phase != "disabled"

    @property
    def period_time_left(self) -> float | None:
        """Seconds left in the current period when field control limits it (a match's
        15 s autonomous and 1:45 driver, skills' 60 s), else None."""
        end = getattr(self._current, "end_us", None)
        return None if end is None else max(0.0, (end - self.world.clock.us) / 1e6)

    def run_for(self, seconds: float) -> None:
        self.world.run_for(seconds)

    def run_until_finished(self, max_seconds: float) -> bool:
        return self.world.run_until(lambda w: self.finished, timeout_s=max_seconds)

    def _schedule_pushes(self, pushes) -> None:
        """Other robots shove this one (phase 25.10): at random moments, it's moved sideways,
        at once, keeping its speed, so nothing on board feels it but the sensors. What's in
        the way stops it (``Robot.shove``)."""
        rng = self.world.rng.stream("field.pushes")
        moments = np.sort(rng.uniform(pushes.after_s, pushes.after_s + pushes.within_s,
                                      pushes.count))  # fmt: skip
        sides = rng.choice((-1.0, 1.0), pushes.count)
        robot = self.robot

        def shove(world, side: float) -> None:
            left = np.array([-math.sin(robot.heading), math.cos(robot.heading)])
            went = robot.shove(left * side * in_to_m(pushes.distance_in))
            self.pushes.append((round(world.time, 3), round(m_to_in(float(went @ left)), 3)))

        for at, side in zip(moments, sides, strict=True):
            self.world.after(round(float(at) * 1000), lambda w, side=side: shove(w, float(side)))

    def close(self, *, at_stop: bool = True) -> None:
        """Stop a native program's host process, its run over (Python programs need nothing):
        what its code does then, such as saving a log still running, is the console's last.
        ``at_stop`` False: it does nothing then, for a run that keeps nothing of the program."""
        close = getattr(self.program, "close", None)
        if self.native and close is not None:
            close(at_stop=at_stop)

    def log(self, text: str) -> None:
        line = f"[{self.world.time:7.2f}] {text}"
        self.console.append(line)
        if self._echo is not None:
            self._echo(line)

    def zero_volts(self, port: int, motor: V5Motor) -> None:
        """The robot code told the motor on ``port`` 0 V. The first time it does that to a
        motor (of a kind) in HOLD, the console says what vexsim assumes that does."""
        group = motor.spec.group
        if motor.brake_mode is BrakeMode.HOLD and group not in self._zero_volt_noted:
            self._zero_volt_noted.add(group)
            self.log(zero_volt_note(port, motor.spec))

    # --- localization ----------------------------------------------------------------------

    @property
    def estimated_pose(self) -> Pose:
        """The robot code's reported pose if it reports one, else the built-in localizer's."""
        if self.reported_pose is not None:
            return self.reported_pose
        if self.localizer is None or not self.localizer_ready:
            return self.believed_start
        return self.localizer.pose

    @property
    def estimate(self) -> Pose | None:
        """Where the robot's code thinks it is, to show and to measure: None before it has said,
        and while what it says isn't a number (an IMU that isn't there reads infinity)."""
        if not self.localizer_ready and self.reported_pose is None:
            return None
        pose = self.estimated_pose
        return pose if all(map(math.isfinite, (pose.x, pose.y, pose.heading))) else None

    def reset_localizer(self, pose: Pose) -> None:
        if self.localizer is None:
            raise RuntimeError("this robot has no sensors a localizer can use")
        self.localizer.reset(pose, self.sensors.frame(self.world.time))
        self.localizer_ready = True

    # --- scheduled hooks -------------------------------------------------------------------

    def _before_program(self, world: World) -> None:
        if self.input_source is not None:
            analog, digital = self.input_source.poll(world.time)
            self.controller.update(analog, digital)
        if self.localizer is None:
            return
        frame = self.sensors.frame(world.time)
        if self.localizer_ready:
            self.localizer.update(frame)
        else:
            try:
                self.localizer.reset(self.believed_start, frame)
                self.localizer_ready = True
            except ValueError:
                pass  # sensors not ready yet (IMU calibrating)

    def _tick_program(self, world: World) -> None:
        now = world.clock.us
        if self._current is None:
            if not self._phases:
                return
            name, limit, self._held = self._phases.pop(0)
            self._returned = False
            self.phase = name
            self.motions.period_started(name, limit, held=self._held)
            if self.native:
                self._current = self.program.start_phase(name, limit, now)
            else:
                fn = getattr(self.program, name, None) if self.program else None
                fn = fn or DEFAULTS[name]
                self._current = Coroutine(name, as_generator(fn, self.bot), now, limit)
        current = self._current
        current.tick(now)
        if not current.finished:
            return
        if self._held and not current.timed_out:
            # Its function returned before field control's time was up. On a field the period
            # goes on: the code's other tasks run and the motors keep their last commands (a
            # motion a library's own task is still making, a motor left running) until the
            # robot is disabled at the period's end.
            if not self._returned:
                self._returned = True
                self.motions.period_ended(self.phase, False)  # how long the code took
            if now < current.end_us:
                return
            current.disable()
            self._disable()
        else:
            self.motions.period_ended(self.phase, current.timed_out)
            if current.timed_out:
                self._disable()
        self._current = None
        if not self._phases:
            self.phase = "done"

    def _disable(self) -> None:
        """Field control ending a period: every motor stops."""
        for motor in self.robot.motors.values():
            motor.disable()
