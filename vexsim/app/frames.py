"""What the UI draws: a run's scene (sent once) and its frames (about 60 a second).

Plain dicts of numbers, ready for JSON: the worker process builds them without pydantic's
cost per frame, and ``vexsim.ui.protocol`` describes their shape (tests check one against
the other). Lengths are inches, angles degrees counter-clockwise from +x, in the field
frame, except where a name says otherwise.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Any

from vexsim.units import m_to_in


def _r(value: float, digits: int = 3) -> float:
    return round(float(value), digits)


def robot_scene(cfg) -> dict[str, Any]:
    """A robot config as the UI draws it: footprint (or outline), wheels, sensors and
    mechanisms."""
    wheels = [
        {
            "name": w.name,
            "x": _r(w.pos_in[0]),
            "y": _r(w.pos_in[1]),
            "heading": _r(w.heading_deg),
            "diameter": _r(w.diameter_in),
            "type": w.type,
            "roller": _r(w.roller_angle, 2),
        }
        for w in cfg.drivetrain.wheels
    ]
    sensors = []
    for s in cfg.sensors:
        if s.type == "rotation":
            continue  # inside the robot; nothing to draw
        heading = getattr(s, "heading_deg", None)
        if heading is None:
            heading = getattr(s, "mount_yaw_deg", 0.0)
        sensors.append(
            {
                "kind": s.type,
                "port": s.port,
                "x": _r(s.pos_in[0]),
                "y": _r(s.pos_in[1]),
                "heading": _r(heading),
            }
        )
    mechanisms = [
        {"name": name, "range": None if m.range_deg is None else [_r(v) for v in m.range_deg]}
        for name, m in cfg.mechanisms.items()
    ]
    scene: dict[str, Any] = {
        "name": cfg.name or "robot",
        "footprint": [_r(v) for v in cfg.body.size_in],
        "wheels": wheels,
        "sensors": sensors,
        "mechanisms": mechanisms,
    }
    if cfg.body.shape is not None:
        scene["outline"] = [[[_r(x), _r(y)] for x, y in loop] for loop in cfg.body.outline.loops()]
    return scene


def _obstacle(shape) -> dict[str, Any]:
    """A field element (``physics.arena.Shape``) as the UI draws it: its outline, and its top
    and bottom (it draws taller ones over lower ones, as seen from above)."""
    item: dict[str, Any] = {"name": shape.name, "color": shape.color, "solid": bool(shape.solid)}
    item["height"] = None if shape.height is None else _r(m_to_in(shape.height))
    item["bottom"] = _r(m_to_in(shape.bottom))
    if shape.trajectory:
        # Offsets from this scene's geometry, also when saved midway through a run.
        item["motion"] = [
            [t, m_to_in(x - shape.center[0]), m_to_in(y - shape.center[1])]
            for t, x, y in shape.trajectory
        ]
    if shape.circle:
        x, y = (m_to_in(v) for v in shape.center)
        item.update(shape="circle", x=_r(x), y=_r(y), radius=_r(m_to_in(shape.half[0])))
    else:
        corners = [[_r(m_to_in(px)), _r(m_to_in(py))] for px, py in shape.corners()]
        item.update(shape="polygon", points=corners)
    return item


def _line(line, index: int) -> dict[str, Any]:
    """A line on the floor (a field config's ``autonomous_line``) as the UI draws it."""
    return {
        "name": line.name or f"line {index}",
        "role": line.role,
        "x": _r(line.pos_in[0]),
        "y": _r(line.pos_in[1]),
        "heading": _r(line.heading_deg),
        "length": None if line.length_in is None else _r(line.length_in),
        "width": None if line.width_in is None else _r(line.width_in),
        "color": line.color,
    }


def off_field(arena) -> list[str] | None:
    """The names of the elements the robot code can change (``changes: true``) that are off the
    field now (``Arena.set_present``), each once, however many parts it has; None for a field
    with none it can change."""
    if arena is None or not arena.changeable:
        return None
    return arena.off_field()


def field_scene(field, arena) -> dict[str, Any]:
    """A field as the UI draws it: its size, obstacles and pieces (from ``arena``, the
    physics' view of the elements, or None for a field without any). The elements on the field
    now are its obstacles; those the robot code can put on it, but which are off it, are
    ``off_field``; the tape on its floor (``autonomous_line``) is its ``lines``."""
    obstacles, pieces, off = [], [], []
    if arena is not None:
        obstacles = [_obstacle(shape) for shape in arena.obstacles]
        off = [
            _obstacle(part) for name in off_field(arena) or () for part in arena.changeable[name]
        ]
        p = arena.pieces
        pieces = [
            {"radius": _r(m_to_in(r)), "color": color}
            for r, color in zip(p.radius, p.colors, strict=True)
        ]
    scene = {
        "name": field.name or "field",
        "size": [_r(v) for v in field.size_in],
        "obstacles": obstacles,
        "pieces": pieces,
    }
    if off:
        scene["off_field"] = off
    tape = [e for e in field.elements if e.type == "autonomous_line"]
    if tape:
        scene["lines"] = [_line(line, n) for n, line in enumerate(tape)]
    return scene


STAND_IN_IN = 18.0  # a robot drawn without its config: the most a robot may be, square


def stand_in_robot(mechanisms: list[str]) -> dict[str, Any]:
    """A robot as the UI draws it with no config to draw it by (a telemetry log played back
    with no robot picked): an 18-inch square, with no wheels or sensors, and ``mechanisms``."""
    return {
        "name": "robot",
        "footprint": [STAND_IN_IN, STAND_IN_IN],
        "wheels": [],
        "sensors": [],
        "mechanisms": [{"name": name, "range": None} for name in mechanisms],
    }


def preview_of(config, field, mechanisms: Sequence[str] = ()) -> dict[str, Any]:
    """A robot and a field before any run: what the field view shows, and where the robot
    can be dragged to its start. Pieces are where the field config puts them. ``config``
    None: a stand-in robot (``stand_in_robot``, with ``mechanisms``)."""
    from vexsim.physics.arena import Arena
    from vexsim.physics.params import resolve_params

    overrides = None if config is None else config.overrides
    arena = Arena.of(field, resolve_params(overrides).field) if field.elements else None
    robot = stand_in_robot(list(mechanisms)) if config is None else robot_scene(config)
    scene = {"robot": robot, "field": field_scene(field, arena)}
    positions = [] if arena is None else arena.pieces.position
    scene["pieces"] = [[_r(m_to_in(px)), _r(m_to_in(py))] for px, py in positions]
    return scene


def scene_of(
    sim, *, mode: str, spec: dict, command: str, run_id: str | None = None
) -> dict[str, Any]:
    """The parts of a run that don't move: the robot's shape and mounts, the field."""
    return {
        "type": "scene",
        "robot": robot_scene(sim.robot.config),
        "field": field_scene(sim.field, sim.arena),
        "mode": mode,
        "start": list(spec["start"]),
        "seed": spec["seed"],
        "spec": spec,
        "command": command,
        "run_id": run_id,
    }


def _pose(pose) -> list[float]:
    return [_r(pose.x), _r(pose.y), _r(math.remainder(pose.heading, 360.0), 2)]


def frame_of(sim, *, state: str, speed: float | None, rate: float) -> dict[str, Any]:
    """Where everything is now. ``speed`` None means as fast as possible."""
    from vexsim.algorithms.localization.base import Pose

    robot = sim.robot
    cfg = robot.config
    x, y, h = robot.pose
    c, s = math.cos(h), math.sin(h)
    contacts = robot.contacts
    wheels = []
    touching = len(contacts.slip) > 0
    for i, w in enumerate(cfg.drivetrain.wheels):
        wx, wy = w.pos_in
        slip = side = 0.0
        if touching:
            limit = max(robot.grip_mu[i] * contacts.normal[i], 1e-9)
            slip = min(1.0, abs(contacts.traction_force[i]) / limit)
            side = float(contacts.lateral_force[i])
        wheels.append(
            [
                _r(m_to_in(x) + c * wx - s * wy),
                _r(m_to_in(y) + s * wx + c * wy),
                _r(math.degrees(h) + w.heading_deg, 2),
                _r(slip, 2),
                _r(side, 2),
            ]
        )
    u, v, _ = robot.body_velocity
    estimated = None
    if sim.localizer_ready or sim.reported_pose is not None:
        estimated = _pose(sim.estimated_pose)
    distance, imu, gps = {}, {}, {}
    for port, device in sim.sensors.devices.items():
        value = device.value
        if device.kind == "distance":
            distance[str(port)] = value  # mm, or None when it sees nothing
        elif device.kind == "imu":  # None while it calibrates
            imu[str(port)] = (
                None if value is None else [_r(value.heading_deg, 2), _r(value.rotation_deg, 2)]
            )
        elif device.kind == "gps":  # None before its first reading
            gps[str(port)] = (
                None
                if value is None
                else [
                    _r(m_to_in(value.x_m), 2),
                    _r(m_to_in(value.y_m), 2),
                    _r(value.heading_deg, 2),
                    _r(m_to_in(value.error_m), 2),
                    bool(value.fix),
                ]
            )
    left = sim.period_time_left
    pieces = []
    if sim.arena is not None:
        pieces = [[_r(m_to_in(px)), _r(m_to_in(py))] for px, py in sim.arena.pieces.position]
    frame: dict[str, Any] = {
        "type": "frame",
        "t": _r(sim.world.time, 4),
        "phase": sim.phase,
        "state": state,
        "speed": speed,
        "rate": _r(rate, 2),
        "pose": _pose(Pose.from_si(robot.pose)),
        "estimate": estimated,
        "speed_in_s": _r(m_to_in(math.hypot(u, v)), 2),
        "battery": [_r(robot.power.bus_voltage, 2), _r(robot.power.battery.soc, 3)],
        "wheels": wheels,
        "distance": distance,
        "pieces": pieces,
        "contacts": [
            [_r(m_to_in(cp.point[0])), _r(m_to_in(cp.point[1]))] for cp in robot.wall_contacts
        ],
        "motors": [
            [port, _r(abs(m.current), 2), _r(m.temperature_c, 1), bool(m.over_temp)]
            for port, m in sorted(robot.motors.items())
        ],
        "lcd": [sim.lcd[k] for k in sorted(sim.lcd)],
        "controller_screen": [sim.controller_screen[k] for k in sorted(sim.controller_screen)],
        "controller": {
            "analog": dict(sim.controller.analog),
            "digital": sorted(sim.controller.digital),
        },
        "imu": imu,
        "gps": gps,
        "mechanisms": [_r(m.position_deg, 1) for m in robot.mechanisms.values()],
        "period_left": None if left is None else _r(left, 2),
    }
    off = off_field(sim.arena)
    if off is not None:  # (a field whose elements the code can change: which are off it)
        frame["off_field"] = off
    if sim.sensor_use is not None:  # (code that says which distance sensors its localizer used)
        frame["sensor_use"] = {str(port): use for port, use in sorted(sim.sensor_use.items())}
    return frame


def overlay_of(sim) -> dict[str, Any]:
    """What a Python program's chassis motion is aiming at: its path and target, if any."""
    import numpy as np

    path, target = None, None
    chassis = sim.bot.chassis
    active = chassis.active if chassis else None
    if active is not None:
        points = getattr(active, "path", None)
        trajectory = getattr(active, "trajectory", None)
        if points is None and trajectory is not None:
            points = trajectory.states[:, :2]
        if points is not None:
            path = [[_r(px, 2), _r(py, 2)] for px, py in np.asarray(points)[:, :2]]
        if hasattr(active, "x") and hasattr(active, "y"):
            heading = getattr(active, "heading", None)
            target = [_r(active.x), _r(active.y), None if heading is None else _r(heading, 2)]
    return {"type": "overlay", "path": path, "target": target}


def routine_of(sim, route=None) -> dict[str, Any]:
    """How the run's routine has gone so far: its steps (``route``'s, if it runs one of the
    autonomous maker's; else the motions its code reported: runtime/motions.py), each against
    where the robot really was, and its competition periods."""
    record = getattr(sim.program, "route_record", None)
    if record is not None and route is not None:
        from vexsim.app.routes import step_rows

        started_us = getattr(sim.program, "autonomous_us", None) or 0
        steps = step_rows(route, record, started_us / 1e6)
    else:
        steps = sim.motions.rows()
    return {
        "steps": steps,
        "periods": [period.row() for period in sim.motions.periods],
        "route": record is not None and route is not None,
    }


def routine_version(sim) -> tuple[int, int]:
    """A number that changes whenever ``routine_of`` would say something new."""
    record = getattr(sim.program, "route_record", None)
    return (sim.motions.version, -1 if record is None else record.version)
