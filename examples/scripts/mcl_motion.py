"""How far 1239E's robot slid sideways, which its one tracking wheel can't see, and how far the
simulated one does, in the routines' opening and in every fast swing of the logs.

No log has the truth or a motor command, except the opening's: left and right drives at -15 and
-127 for a second. So the real slide is what the walls say beyond the wheel and the IMU
(``where``), and the simulated robot is driven so that its wheel and heading do what the log's did
(``drive_as_logged``): what it slides then is the wheels' friction alone.

    python mcl_motion.py LOGS ROBOT FIELD OUT [--grid] [--fit]

docs/mcl-replay.md has the files that go in, and what comes out.
"""

from __future__ import annotations

import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from vexsim.config import load_field, load_robot
from vexsim.config.field import FieldConfig
from vexsim.mcllog import MclLog
from vexsim.runtime.follow import drive_geometry
from vexsim.runtime.simulation import Pose, Simulation
from vexsim.units import in_to_m, m_to_in

if __package__:
    from .mcl_field_logs import GROUPS
    from .mcl_inputs import as_logged_robot, generation, solid_bases
    from .paired_mcl import source
else:
    from mcl_field_logs import GROUPS
    from mcl_inputs import as_logged_robot, generation, solid_bases
    from paired_mcl import source

# --- where the robot was ----------------------------------------------------------------------

STEP_IN, REACH_IN = 0.75, 15.0  # the grid of corrections to dead reckoning
SHIFTS_IN = np.array([0, 0.2, -0.2, 0.45, -0.45, 0.9, -0.9, 1.6, -1.6, 2.6, -2.6])
SENSOR_LAG_S = 0.022
MOUNTS = (  # the log's sensor lines: forward, left (in) and where they point
    (2.754921, 6.500079, 0.0), (-5.374094, -4.756890, math.pi),
    (0.289449, 6.759719, 0.5 * math.pi), (0.289449, -6.759720, 1.5 * math.pi),
    (-5.833577, 6.104867, 0.75 * math.pi), (-5.833577, -6.104868, 1.25 * math.pi),
)  # fmt: skip
# What the logs leave open: the field as the map has it, as wide as opposite sensors read it, or
# the sensors reading long by as much, and the wheel with them
WORLDS = {"map": {}, "wide": {"half": 71.85}, "long": {"gain": 1.03, "wheel": 0.97}}


def where(log, *, half=70.2, gain=1.0, wheel=1.0, imu_deg=0.0, wheel_left_in=0.0) -> dict:
    """The robot's path by the logged wheel, IMU and readings of the walls, forward and backward
    in time: ``dead_x`` and ``dead_y`` are the wheel's and IMU's alone, and ``slid_x`` and
    ``slid_y`` what the walls add, which can only build up sideways, faster the faster the robot
    drives and turns. The estimate the log holds is only where the search starts.

    ``half``: the walls' distance from the center (in). ``gain``: the sensors read this many times
    the distance. ``wheel``: the robot goes this far for an inch of the tracking wheel's.
    ``imu_deg`` and ``wheel_left_in``: how far off the IMU and the wheel's place are."""
    t = np.array(log.times())
    rows = np.array([[u.readings[i] for i in range(6)] for u in log.updates], float)
    mm, confidence = rows[:, :, 0], rows[:, :, 4]
    heading = np.unwrap([u.stat("imu_theta") for u in log.updates]) + math.radians(imu_deg)
    turn = np.r_[0, np.diff(heading)]
    step = np.array([u.stat("d_vert") for u in log.updates]) * wheel + wheel_left_in * turn
    step[0] = 0.0
    middle = heading - 0.5 * turn
    x0, y0, _ = log.updates[0].estimate
    dead_x = x0 + np.cumsum(step * np.cos(middle))
    dead_y = y0 + np.cumsum(step * np.sin(middle))
    then_x, then_y, then_h = (np.interp(t - SENSOR_LAG_S, t, a) for a in (dead_x, dead_y, heading))
    # (the front and back sensors read the lift and the claw under 200 mm)
    usable = (mm > 200) & (mm <= 2000) & (confidence >= 20)
    usable |= (mm >= 20) & (mm <= 200) & (np.arange(6) > 1)
    axis = np.arange(-REACH_IN, REACH_IN + 1e-9, STEP_IN)
    n = len(axis)
    off_x, off_y = (a.ravel() for a in np.meshgrid(axis, axis, indexing="ij"))
    seen = np.zeros((len(t), n * n))
    for k, i in zip(*np.nonzero(usable), strict=True):
        forward, left, points = MOUNTS[i]
        c, s = math.cos(then_h[k]), math.sin(then_h[k])
        px = then_x[k] + off_x + c * forward - s * left
        py = then_y[k] + off_y + s * forward + c * left
        seen[k] += _wall_evidence(px, py, then_h[k] + points, mm[k, i] / 25.4 / gain, half)
    seen -= seen.max(axis=1, keepdims=True)

    def moved(p, k, sign):
        reach = 0.01 + 0.25 * abs(step[k]) + 0.6 * abs(turn[k])
        weights = np.exp(-np.abs(SHIFTS_IN) / reach)
        weights /= weights.sum()
        side = -math.sin(middle[k]), math.cos(middle[k])
        out = weights[0] * p
        for shift, weight in zip(SHIFTS_IN[1:], weights[1:], strict=True):
            if weight > 1e-6:
                cells = [sign * shift * a / STEP_IN for a in side]
                out = out + weight * _shifted(p.reshape(n, n), *cells).ravel()
        return out

    before = np.empty_like(seen)
    p = np.exp(-0.5 * (off_x**2 + off_y**2) / 2.0**2)
    for k in range(len(t)):
        p = (moved(p, k, 1) if k else p) * np.exp(seen[k]) + 1e-300
        before[k] = p = p / p.sum()
    after = np.ones(n * n)
    slid = np.empty((len(t), 2))
    spread = np.empty(len(t))
    for k in range(len(t) - 1, -1, -1):
        q = before[k] * after
        q /= q.sum()
        slid[k] = q @ off_x, q @ off_y
        spread[k] = math.sqrt(q @ ((off_x - slid[k, 0]) ** 2 + (off_y - slid[k, 1]) ** 2))
        after = after * np.exp(seen[k])
        after = moved(after, k, -1) if k else after
        after /= after.max()
    return dict(
        t=t, heading=heading, travel=np.cumsum(step), dead_x=dead_x, dead_y=dead_y,
        slid_x=slid[:, 0], slid_y=slid[:, 1], spread_in=spread,
    )  # fmt: skip


def _wall_evidence(px, py, angle, reading, half):
    """The log-likelihood of a reading from each place: of the wall, of the wall stack or loader
    against it, or of anything else (three in ten); a wall met past 48 degrees says nothing."""
    dx, dy = math.cos(angle), math.sin(angle)
    with np.errstate(divide="ignore", invalid="ignore"):
        to_x = (math.copysign(half, dx) - px) / dx if dx else np.full_like(px, np.inf)
        to_y = (math.copysign(half, dy) - py) / dy if dy else np.full_like(py, np.inf)
    wall = np.minimum(to_x, to_y)
    side = to_x < to_y
    square = np.where(side, abs(dx), abs(dy))
    along = np.abs(np.where(side, py + wall * dy, px + wall * dx))
    loader = side & (np.abs(along - 58.75) < 2.0)
    depth = np.where(np.abs(along - 23.5) < 5.5, 2.8, np.where(loader, 3.7, 0.0))
    sigma = math.hypot(0.7, 0.02 * reading)

    def near(distance):
        return np.exp(-0.5 * ((reading - distance) / sigma) ** 2) / (sigma * 2.5066)

    p = 0.4 * near(wall) + 0.3 * near(wall - depth / np.maximum(square, 0.3)) + 0.3 / 90
    # (halved: a sensor's readings one after another err together)
    return 0.5 * np.log(np.where(square < math.cos(math.radians(48)), 1.0 / 90, p))


def _shifted(p, across, up):
    """A grid moved by a part of a cell each way."""
    n = len(p)
    i, j = math.floor(across), math.floor(up)
    fx, fy = across - i, up - j
    out = np.zeros_like(p)
    for a, wa in ((i, 1 - fx), (i + 1, fx)):
        for b, wb in ((j, 1 - fy), (j + 1, fy)):
            out[max(0, a) : n + min(0, a), max(0, b) : n + min(0, b)] += (
                wa * wb * p[max(0, -a) : n - max(0, a), max(0, -b) : n - max(0, b)]
            )
    return out


def sideways(path: dict, begin: int, end: int) -> float:
    """How far a path (``where``'s, or a simulated one's) slid between two moments to the left
    (in) of the heading halfway: of the slide's two ends alone, since on the way the readings'
    lag shows as a slide out and back."""
    dx, dy = (path[k][end] - path[k][begin] for k in ("slid_x", "slid_y"))
    middle = 0.5 * (path["heading"][begin] + path["heading"][end])
    return float(dy * math.cos(middle) - dx * math.sin(middle))


# --- the opening --------------------------------------------------------------------------------

AT_S = (0.25, 0.5, 0.75, 1.0)
TURNED = 20.0, 0.30  # the clock is set by when the robot has turned this far: here, 0.30 s
START = Pose(61.8, 6.8, 0)  # the logs' middle, by the walls


def opening_begins(log) -> int | None:
    """The update the opening's turn begins after: 80 degrees clockwise in the next second."""
    t = np.array(log.times())
    turned = -np.degrees(np.unwrap([u.stat("imu_theta") for u in log.updates]))
    travel = np.cumsum([u.stat("d_vert") for u in log.updates])
    for k in range(1, len(t)):
        later = np.searchsorted(t, t[k] + 1.0)
        if t[k] > 15 or later >= len(t):
            return None
        if turned[later] - turned[k] > 80 and abs(turned[k] - turned[max(k - 3, 0)]) < 1:
            while abs(turned[k + 1] - turned[k]) < 1 and abs(travel[k + 1] - travel[k]) < 0.3:
                k += 1
            return k
    return None


def _history(t, turned, back, slid_x, slid_y) -> dict:
    """An opening's columns at AT_S, on the clock TURNED sets (NaN if it never turned so far)."""
    past = np.flatnonzero(turned > TURNED[0])
    clock = np.full_like(t, np.nan)
    if len(past):
        k = max(int(past[0]), 1)
        clock = t - np.interp(TURNED[0], turned[k - 1 : k + 1], t[k - 1 : k + 1]) + TURNED[1]
    return {
        f"{name}_{round(1000 * at)}": float(np.interp(at, clock, values))
        for name, values in (("deg", turned), ("back_in", back), ("x_in", slid_x), ("y_in", slid_y))
        for at in AT_S
    }


def logged_opening(log, **world) -> dict | None:
    """How a log's opening turned, went back by the tracking wheel, and slid by the walls."""
    k = opening_begins(log)
    if k is None:
        return None
    begin = log.updates[k].t
    log = MclLog(log.name, [u for u in log.updates if -0.5 <= u.t - begin <= 5.0])
    path = where(log, **world)
    k = int(np.argmin([abs(u.t - begin) for u in log.updates]))
    since = {name: v - v[k] for name, v in path.items() if name != "spread_in"}
    return _history(
        since["t"], -np.degrees(since["heading"]), -since["travel"], since["slid_x"],
        since["slid_y"],
    )  # fmt: skip


def opening(robot, field, *, start=START, volts=12.0) -> dict:
    """The simulated opening's, and what the robot touched."""
    sim = Simulation(robot, field=field, start=start, echo=None)
    try:
        body = sim.robot
        body.group("left").set_voltage(-volts * 15 / 127)
        body.group("right").set_voltage(-volts)
        rows = [_place(body, None)]
        for _ in range(1300):
            sim.world.run_for(0.001)
            rows.append(_place(body, rows[-1]))
        path = _path(rows)
        return dict(
            **_history(path["t"], -np.degrees(path["heading"] - path["heading"][0]),
                       -path["travel"], path["slid_x"], path["slid_y"]),
            contacts="|".join(sorted(body.contact_names)),
        )  # fmt: skip
    finally:
        sim.close()


def _place(body, last):
    """Where a simulated robot is, and where its wheel and heading alone would have it."""
    x, y, heading = body.pose
    x, y = m_to_in(x), m_to_in(y)
    if last is None:
        return (0.0, x, y, heading, 0.0, x, y)
    t, _, _, before, travel, dead_x, dead_y = last
    step, middle = m_to_in(body.body_velocity[0]) * 0.001, 0.5 * (heading + before)
    return (
        t + 0.001, x, y, heading, travel + step,
        dead_x + step * math.cos(middle), dead_y + step * math.sin(middle),
    )  # fmt: skip


def _path(rows) -> dict:
    t, x, y, heading, travel, dead_x, dead_y = np.array(rows).T
    return dict(t=t, heading=heading, travel=travel, slid_x=x - dead_x, slid_y=y - dead_y)


# --- the swings ---------------------------------------------------------------------------------


def swings(log) -> list[dict]:
    """The log's hard swings but for the opening, 1.5 s or more apart: over 45 in/s backward with
    35 degrees or more of turn around it ("fast"), or 2.2 m/s^2 or more toward the inside of the
    turn ("tight")."""
    t = np.array(log.times())
    travel = np.cumsum([u.stat("d_vert") for u in log.updates])
    heading = np.unwrap([u.stat("imu_theta") for u in log.updates])
    if len(t) < 6:
        return []
    span = t[5:] - t[:-5]
    middle = 0.5 * (t[5:] + t[:-5])
    speed, rate = (travel[5:] - travel[:-5]) / span, (heading[5:] - heading[:-5]) / span
    begins = opening_begins(log)
    opening_s = t[begins] if begins is not None else -9.0
    found = []
    for kind, size, least, window in (
        ("fast", -speed, 45.0, (-0.9, 1.5)),
        ("tight", np.abs(in_to_m(speed) * rate), 2.2, (-0.7, 0.9)),
    ):
        left = size.copy()
        while len(left) and left.max() >= least:
            at = middle[int(left.argmax())]
            left[np.abs(middle - at) < 1.5] = -np.inf
            near = heading[(t > at - 0.8) & (t < at + 1.0)]
            if kind == "fast" and np.degrees(np.ptp(near)) < 35:
                continue
            if at < 1.5 or at > t[-1] - 3.0 or -0.2 < at - opening_s < 1.8:
                continue
            if any(abs(at - s["at_s"]) < 1.5 for s in found):
                continue
            k = int(np.argmin(np.abs(middle - at)))
            found.append(dict(kind=kind, at_s=float(at), speed=float(speed[k]),
                              turned=float(np.degrees(np.ptp(near))), window=window))  # fmt: skip
    return sorted(found, key=lambda s: s["at_s"])


def slide(log, swing: dict, **world) -> tuple[float, float, float]:
    """What the robot slid in a swing by the walls: to its left, along x, and how sure (in)."""
    at, (begin, end) = swing["at_s"], swing["window"]
    first = log.start_t
    piece = MclLog(log.name, [u for u in log.updates if at - 1.5 <= u.t - first <= at + 3.0])
    path = where(piece, **world)
    clock = path["t"] + piece.start_t - first - at
    a, b = np.searchsorted(clock, begin), np.searchsorted(clock, end)
    x = float(path["slid_x"][b] - path["slid_x"][a])
    return sideways(path, a, b), x, float(math.hypot(path["spread_in"][a], path["spread_in"][b]))


def drive_as_logged(log, robot) -> dict:
    """The simulated robot on open floor, its drive's voltages closing the loop on the log's own
    wheel travel and heading: how it slid, and how far it was from doing as the log did."""
    t = np.array(log.times())
    travel = in_to_m(np.cumsum([0.0, *(u.stat("d_vert") for u in log.updates[1:])]))
    heading = np.unwrap([u.stat("imu_theta") for u in log.updates])
    clock = np.arange(0, t[-1], 0.001)
    # (the wheel's value changes every 20 ms: smoothed over 30)
    travel, heading = (_smooth(np.interp(clock, t, v), 30) for v in (travel, heading))
    speed, rate = np.gradient(travel, 0.001), np.gradient(heading, 0.001)
    gain = np.gradient(_smooth(speed, 10), 0.001)
    track, top_speed = drive_geometry(robot)
    half, top_speed = in_to_m(track) / 2, in_to_m(top_speed)
    floor = FieldConfig(size_in=(400, 400))
    sim = Simulation(
        robot, field=floor, start=Pose(0, 0, math.degrees(heading[0])), echo=None
    )  # fmt: skip
    try:
        body = sim.robot
        body.qdot[0], body.qdot[2] = speed[0], rate[0]
        rows, error = [_place(body, None)], np.zeros(2)
        for k in range(len(clock)):
            ahead = min(k + 15, len(clock) - 1)
            gone, off = in_to_m(rows[-1][4]), heading[k] - body.pose[2]
            error = np.maximum(error, np.abs((travel[k] - gone, off)))
            v = speed[ahead] + 6 * (travel[k] - gone)
            w = rate[ahead] + 10 * off
            push = 14 * (v - body.body_velocity[0]) + 0.6 * gain[ahead]
            twist = 3 * (w - body.body_velocity[2])
            for name, sign in (("left", -1), ("right", 1)):
                volts = 12 * (v + sign * w * half) / top_speed + push + sign * twist
                body.group(name).set_voltage(float(np.clip(volts, -12, 12)))
            sim.world.run_for(0.001)
            rows.append(_place(body, rows[-1]))
        return dict(
            **_path(rows),
            wheel_error_in=m_to_in(error[0]),
            heading_error_deg=math.degrees(error[1]),
        )
    finally:
        sim.close()


def _smooth(values, sigma):
    reach = np.arange(-4 * sigma, 4 * sigma + 1)
    kernel = np.exp(-0.5 * (reach / sigma) ** 2)
    ends = np.pad(values, 4 * sigma, mode="reflect", reflect_type="odd")
    return np.convolve(ends, kernel / kernel.sum(), "valid")


def simulated_slide(log, swing: dict, robot) -> tuple[float, float, float, float]:
    """What the simulated robot slides in a log's swing: to its left and along x (in); and its
    worst errors in following the wheel (in) and the heading (degrees)."""
    at, (begin, end) = swing["at_s"], swing["window"]
    lead = 0.3
    first = log.start_t
    piece = [u for u in log.updates if begin - lead <= u.t - first - at <= end + 0.1]
    path = drive_as_logged(MclLog(log.name, piece), robot)
    a, b = np.searchsorted(path["t"], lead), np.searchsorted(path["t"], lead + end - begin)
    b = min(b, len(path["t"]) - 1)
    x = float(path["slid_x"][b] - path["slid_x"][a])
    return sideways(path, a, b), x, path["wheel_error_in"], path["heading_error_deg"]


# --- the comparisons ----------------------------------------------------------------------------


def with_drive(robot, **changes):
    """``robot`` with another ``mass_kg``, or other overrides by the last part of their names."""
    body = robot.body
    if "mass_kg" in changes:
        body = body.model_copy(update={"mass_kg": changes.pop("mass_kg")})
    overrides = {**robot.overrides, **{f"wheel.omni.{k}": v for k, v in changes.items()}}
    return robot.model_copy(update={"body": body, "overrides": overrides})


def with_middle(robot, up_in: float | None):
    """``robot`` with its middle wheels this much higher than its others (in), which takes weight
    off them: level they carry a third of 6.2 kg, 0.01 up 22%, 0.02 up 11%. None: without them."""

    def middle(wheel):
        return abs(wheel.pos_in[0]) < 1

    drive = robot.drivetrain
    if up_in is None:
        wheels = tuple(w for w in drive.wheels if not middle(w))
    else:
        wheels = tuple(
            w if middle(w) else w.model_copy(update={"drop_in": up_in}) for w in drive.wheels
        )
    names = {w.name for w in wheels}
    gearing = {
        side: g.model_copy(update={"wheels": tuple(n for n in g.wheels if n in names)})
        for side, g in drive.gearing.items()
    }
    return robot.model_copy(
        update={"drivetrain": drive.model_copy(update={"wheels": wheels, "gearing": gearing})}
    )


def openings(robot, field) -> dict:
    """The openings to compare: the historical robot over its base and against it, and the robot
    as logged against the game's, over it, with less grip and more, heavier, and with less weight
    on its middle wheels or without them."""
    solid = field.model_copy(
        update={
            "elements": tuple(
                e.model_copy(update={"solid": True})
                if (e.name or "").startswith("alliance base")
                else e
                for e in field.elements
            )
        }
    )
    logged, game = as_logged_robot(robot), solid_bases(field)
    return {
        "historical, drive-over base": (robot, field),
        "historical, solid base": (robot, solid),
        "historical, solid base, mu 0.15": (with_drive(robot, lateral_mu=0.15), solid),
        "as logged, game's base": (logged, game),
        "as logged, drive-over base": (logged, field),
        "as logged, game's base, mu 0.15": (with_drive(logged, lateral_mu=0.15), game),
        "as logged, game's base, mu 0.3": (with_drive(logged, lateral_mu=0.3), game),
        "as logged, game's base, mu 0.6": (with_drive(logged, lateral_mu=0.6), game),
        "as logged, game's base, 9 kg, mu 0.4": (
            with_drive(logged, mass_kg=9.0, lateral_mu=0.4),
            game,
        ),
        "as logged, game's base, middle 0.01 in up": (with_middle(logged, 0.01), game),
        "as logged, game's base, four wheels": (with_middle(logged, None), game),
    }


ROBOTS = {
    "historical": lambda robot: robot,
    "mu_0.10": lambda robot: with_drive(as_logged_robot(robot), lateral_mu=0.1),
    "mu_0.20": lambda robot: with_drive(as_logged_robot(robot), lateral_mu=0.2),
    "mu_0.30": lambda robot: with_drive(as_logged_robot(robot), lateral_mu=0.3),
    "as_logged": as_logged_robot,
    "mu_0.60": lambda robot: with_drive(as_logged_robot(robot), lateral_mu=0.6),
    "middle_up": lambda robot: with_middle(as_logged_robot(robot), 0.01),
    "four_wheels": lambda robot: with_middle(as_logged_robot(robot), None),
}
MIDDLES = {"level": 0.0, "0.01 up": 0.01, "0.02 up": 0.02, "none": None}  # the grid's


def _swing_row(task):
    root, n, swing, robot = task
    log = source(root, n)
    row = dict(log=n, kind=swing["kind"], at_s=swing["at_s"], speed_in_s=swing["speed"],
               turned_deg=swing["turned"])  # fmt: skip
    for name, world in WORLDS.items():
        row[f"{name}_left_in"], row[f"{name}_x_in"], spread = slide(log, swing, **world)
        if name == "map":
            row["spread_in"] = spread
    for degrees in (-1, 1):
        row[f"imu_{degrees:+}_left_in"] = slide(log, swing, imu_deg=degrees)[0]
    for name, change in ROBOTS.items():
        left, x, wheel, heading = simulated_slide(log, swing, change(robot))
        row[f"{name}_left_in"] = left
        if name == "mu_0.10":  # outward is the way a robot with hardly any grip slides
            row["outward"] = 1 if left > 0 else -1
        if name == "as_logged":
            row.update(as_logged_x_in=x, wheel_error_in=wheel, heading_error_deg=heading)
    return row


def _grid_row(task):
    robot, field, middle, mass, mu, volts = task
    robot = with_middle(with_drive(robot, mass_kg=mass, lateral_mu=mu), MIDDLES[middle])
    found = opening(robot, field, volts=volts)
    return dict(middle=middle, mass_kg=mass, lateral_mu=mu, volts=volts, **found)


# What a robot that fits may be off by in the opening, at each of AT_S
OFF_BY = {"deg": (6, 6, 6, 8), "back_in": (0.6, 0.6, 0.6, 0.6), "x_in": (0.5, 0.7, 1, 1)}


def from_logs(openings: list[dict], swung: list[dict], world: str) -> dict:
    """What a robot is to fit by one of ``WORLDS``: the openings' medians, and the mean slide
    outward of each kind of swing with its standard error."""
    keys = [f"{name}_{round(1000 * at)}" for name in OFF_BY for at in AT_S]
    slides = {}
    for kind in ("fast", "tight"):
        slid = [r["outward"] * r[f"{world}_left_in"] for r in swung if r["kind"] == kind]
        slides[kind] = float(np.mean(slid)), float(np.std(slid, ddof=1) / math.sqrt(len(slid)))
    return {k: float(np.median([o[k] for o in openings])) for k in keys} | slides


def misfit(found: dict, logs: dict) -> tuple[float, float]:
    """How far a robot's opening and swings are from the logs' (``from_logs``). The opening's: the
    mean square of its numbers' errors over ``OFF_BY``, counted as four, as the twelve hang
    together. The swings': the two means' squared errors over their standard errors."""
    errors = [
        (found[f"{name}_{round(1000 * at)}"] - logs[f"{name}_{round(1000 * at)}"]) / off
        for name, offs in OFF_BY.items()
        for at, off in zip(AT_S, offs, strict=True)
    ]
    slid = [(found[kind] - logs[kind][0]) / logs[kind][1] for kind in ("fast", "tight")]
    return 4 * float(np.mean(np.square(errors))), float(np.sum(np.square(slid)))


def _fit_row(task):
    root, robot, field, swung, logs, middle, mass, mu = task
    robot = with_middle(with_drive(robot, mass_kg=mass, lateral_mu=mu), MIDDLES[middle])
    found = opening(robot, field)
    for kind in ("fast", "tight"):
        found[kind] = float(
            np.mean(
                [
                    outward * simulated_slide(source(root, n), swing, robot)[0]
                    for n, swing, outward in swung
                    if swing["kind"] == kind
                ]
            )
        )
    by = {world: misfit(found, of) for world, of in logs.items()}
    world = min(by, key=lambda w: sum(by[w]))  # (the reading of the logs that suits it best)
    return dict(middle=middle, mass_kg=mass, lateral_mu=mu, misfit=sum(by[world]),
                opening_misfit=by[world][0], swings_misfit=by[world][1], logs_read=world,
                fast_in=found.pop("fast"), tight_in=found.pop("tight"), **found)  # fmt: skip


def _write(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("logs", "robot", "field", "out"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument(
        "--grid",
        action="store_true",
        help="also the opening over the middle wheels' height, mass, friction and voltage",
    )
    parser.add_argument(
        "--fit",
        action="store_true",
        help="also how well the opening and the swings fit together, over the middle wheels' "
        "height, mass and friction (minutes)",
    )
    args = parser.parse_args()
    robot, field = load_robot(args.robot), load_field(args.field)
    robot = robot.model_copy(
        update={"sensors": tuple(s for s in robot.sensors if s.type != "distance")}
    )
    args.out.mkdir(exist_ok=True, parents=True)
    numbers = [n for logs in GROUPS.values() for n in logs]
    rows, began = [], {}
    for world, given in WORLDS.items():
        found = {n: logged_opening(source(args.logs, n), **given) for n in numbers}
        began[world] = [r for r in found.values() if r]
        for name in ("1129", "1130", "1203"):
            mine = [r for n, r in found.items() if r and generation(n) == name]
            middle = {k: float(np.median([r[k] for r in mine])) for k in mine[0]}
            rows.append(dict(opening=f"logs of {name}, {world}", logs=len(mine), **middle))
    for name, (bot, ground) in openings(robot, field).items():
        rows.append(dict(opening=name, logs="", **opening(bot, ground)))
    fields = [*rows[0], "contacts"]
    _write(args.out / "opening.csv", [{k: r.get(k, "") for k in fields} for r in rows])
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        tasks = [
            (args.logs, n, swing, robot) for n in numbers for swing in swings(source(args.logs, n))
        ]
        swung = list(pool.map(_swing_row, tasks))
        _write(args.out / "swings.csv", swung)
        as_logged, game = as_logged_robot(robot), solid_bases(field)
        if args.fit:
            logs = {world: from_logs(began[world], swung, world) for world in WORLDS}
            each = [(n, s, r["outward"]) for (_, n, s, _), r in zip(tasks, swung, strict=True)]
            fits = [
                (args.logs, as_logged, game, each, logs, middle, mass, mu)
                for middle in MIDDLES
                for mass in (6.2, 7.0, 8.0, 9.0)
                for mu in (0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6)
            ]
            _write(args.out / "fit.csv", list(pool.map(_fit_row, fits)))
        if args.grid:
            tasks = [
                (as_logged, game, middle, mass, mu, volts)
                for middle in MIDDLES
                for mass in (6.2, 7.0, 8.0, 9.0)
                for mu in (0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6)
                for volts in (12.0, 10.2)
            ]
            _write(args.out / "grid.csv", list(pool.map(_grid_row, tasks)))


if __name__ == "__main__":
    main()
