"""Judge the distance-sensor model by 1239E's logs with no filter in between.

Each reading a log holds, and the one the model gives at the same moment along the log's own path,
is put to the rules of the code that wrote the log (range, confidence, exclusion lines, the wall's
angle) and compared with that code's map. The rules, worked out again from the log's numbers, give
its own flags back (``agree_pct``), so what differs is the sensors and the field.

    python mcl_sensors.py LOGS ROBOT FIELD OUT     (the files docs/mcl-replay.md names)
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from vexsim import mclstats
from vexsim.config import load_field, load_robot
from vexsim.core.rng import RngStreams
from vexsim.devices.suite import SensorSuite
from vexsim.mcllog import NO_READING_MM, MclLog
from vexsim.mclstats import OFF_IN, TARGETS, TeamMap
from vexsim.physics.arena import Arena
from vexsim.physics.robot import Robot
from vexsim.runtime.follow import LoggedPath
from vexsim.units import in_to_m

if __package__:
    from .mcl_field_logs import GROUPS
    from .mcl_inputs import as_logged_field, as_logged_robot, generation, stack_face
    from .paired_mcl import ROUTES
else:
    from mcl_field_logs import GROUPS
    from mcl_inputs import as_logged_field, as_logged_robot, generation, stack_face
    from paired_mcl import ROUTES

PORTS = (2, 21, 3, 5, 4, 11)  # the log's sensor lines, front to back right
# The six-bar's leftAutonObstacles (configs.hpp), which the left routes' code of 11/30 and 12/3 has
LEFT_LINES = [
    (-72, 72, 30, -30), (30, 30, -72, -72), (30, -30, 30, -72), (30, 30, 30, 72),
    (-72, 72, 30, 72), (-72, 72, -72, -72), (-72, -72, 30, -72),
]  # fmt: skip
MAX_WALL_DEG = 50.0
# From scene to sample (ms), as a pose from the tracking wheel sees it: the review's. (In a
# simulation, whose wheel is late too, the robot as logged has 19.)
SCENE_MS = 4.0
BINS = ((5, 12), (12, 18), (18, 24), (24, 30), (30, 36), (36, 42), (42, 50), (50, 60))


class Readings:
    """A log's readings as arrays, an update a row and a sensor a column."""

    def __init__(self, log: MclLog):
        rows = np.array([[u.readings[i] for i in range(6)] for u in log.updates], float)
        self.t = np.array(log.times())
        self.mm, self.x, self.y, self.angle, self.confidence = np.moveaxis(rows[:, :, :5], 2, 0)
        self.status = rows[:, :, 7]
        self.pins = np.array([u.stat("pins_off") or 0 for u in log.updates], int)
        self.bases = np.array([u.stat("bases_scored") or 0 for u in log.updates], int)
        self.path = LoggedPath(*log.path())

    def ray(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self.x.ravel(), self.y.ravel(), self.angle.ravel()


def rules(readings: Readings, number: int):
    """What the log's code makes of a reading: a function from millimeters and confidences to its
    statuses, and the distance its map expects along each logged ray with what is there."""
    shape = readings.mm.shape
    x, y, angle = readings.ray()
    masks = (np.repeat(m, shape[1]) for m in (readings.pins, readings.bases))
    expected, target = TeamMap(stack_face(number)).cast(x, y, angle, *masks)
    dx, dy = np.cos(angle), np.sin(angle)
    side = np.abs(np.abs(x + expected * dx) - 70.2) < np.abs(np.abs(y + expected * dy) - 70.2)
    steep = np.where(side, np.abs(dx), np.abs(dy)) < math.cos(math.radians(MAX_WALL_DEG))
    steep &= target == TARGETS.index("wall")
    crossed = np.zeros(len(x), bool)
    if generation(number) != "1129":
        crossed = mclstats._cast_segments(x, y, dx, dy, LEFT_LINES) < mclstats.MAX_RANGE_IN - 1e-3
    steep, crossed, expected, target = (
        a.reshape(shape) for a in (steep, crossed, expected, target)
    )
    disabled = readings.status == 1

    def judge(mm: np.ndarray, confidence: np.ndarray) -> np.ndarray:
        out_of_range = (mm > 2000) | (mm < 10)
        unsure = (mm > 200) & (confidence < 20)
        return np.select([disabled, out_of_range, unsure, crossed, steep], [1, 2, 3, 4, 5], 0)

    return judge, expected, target


def modeled(readings: Readings, robot, field, seed: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """What the model's sensors read, and with what confidence, along the log's path, at each of
    its updates: the last sample of each sensor's own clock, of the scene SCENE_MS before it, with
    the pins and bases the log says were there."""
    arena = Arena.of(field)
    path = np.column_stack([readings.path.x, readings.path.y, readings.path.theta])
    only = robot.model_copy(
        update={"sensors": tuple(s for s in robot.sensors if s.type == "distance")}
    )
    names = {name for s in only.sensors for o in s.occluders for name in o.when}
    body = SimpleNamespace(
        config=only, params=Robot(robot).params, motors={}, pose=(0.0, 0.0, 0.0),
        mechanisms={name: SimpleNamespace(position_deg=0.0) for name in names},
    )  # fmt: skip
    rng = RngStreams(seed)
    suite = SensorSuite(body, rng, field=field, arena=arena)
    clock = rng.stream("replayed.clocks")
    samples = []
    for i, port in enumerate(PORTS):
        spec = suite.device(port).spec
        t = -clock.uniform(0, spec.period_ms)
        while t / 1000 < readings.t[-1]:
            samples.append((t / 1000, i))
            t += spec.period_ms + clock.uniform(-spec.period_jitter_ms, spec.period_jitter_ms)
    taken = [[] for _ in PORTS]
    seen = None
    for t, i in sorted(samples):
        k = max(int(np.searchsorted(readings.t, t, side="right")) - 1, 0)
        if seen != (masks := (readings.pins[k], readings.bases[k])):
            seen = masks
            for q in range(12):
                arena.set_present(f"pin or cup {q}", not masks[0] >> q & 1)
            for q in range(4):
                arena.set_present(f"scored alliance base {q}", bool(masks[1] >> q & 1))
        x, y, heading = (np.interp(t - SCENE_MS / 1000, readings.path.t, p) for p in path.T)
        body.pose = (in_to_m(x), in_to_m(y), float(heading))
        device = suite.device(PORTS[i])
        device._cone_hit = None
        mm = device.measure(0)
        taken[i].append((t, NO_READING_MM if mm is None else mm, device._besides.pop()[0]))
    mm, confidence = np.empty(readings.mm.shape), np.empty(readings.mm.shape)
    for i, rows in enumerate(taken):
        times, values, confidences = np.array(rows).T
        last = np.maximum(np.searchsorted(times, readings.t, side="right") - 1, 0)
        mm[:, i], confidence[:, i] = values[last], confidences[last]
    return mm, confidence


def counted(readings: Readings, used: np.ndarray) -> np.ndarray:
    """``used``, a parked robot's readings once (``mclstats``)."""
    found, last = np.zeros_like(used), {}
    for k, i in zip(*np.nonzero(used), strict=True):
        row = (0, readings.x[k, i], readings.y[k, i], readings.angle[k, i])
        found[k, i] = mclstats._counts(last, i, row)
    return found


def compare(log: MclLog, number: int, inputs: dict, seed: int = 0) -> dict:
    """The sensors used an update and the share of them more than 3 in off the map: the log's,
    and those of each (robot, field) in ``inputs``, by the rules of the log's own code."""
    readings = Readings(log)
    judge, expected, _ = rules(readings, number)
    own = judge(readings.mm, readings.confidence)
    row = {"agree_pct": 100 * np.mean(own == readings.status)}

    def score(name, mm, status):
        used = status == 0
        off = np.abs(mm / mclstats.MM_PER_IN - expected)[counted(readings, used)] > OFF_IN
        row[f"{name}_used"] = used.sum(axis=1).mean()
        row[f"{name}_off_pct"] = 100 * off.mean() if len(off) else None

    score("real", readings.mm, readings.status)
    for name, (robot, field) in inputs.items():
        mm, confidence = modeled(readings, robot, field, seed)
        score(name, mm, judge(mm, confidence))
    return row


def seen(logs: dict[int, MclLog]) -> list[dict]:
    """How often a beam whose axis comes within 3.5 degrees of an element, with nothing the map has
    before it, reads it (within 3 in), and reads it with a confidence the code uses, by distance."""
    kinds = {
        "pin or cup": (mclstats.PIN_CENTERS, 2.0),
        "neutral base": (mclstats.NEUTRAL_CENTERS, 2.5),
        "unscored base": (mclstats.ALLIANCE_CENTERS, 2.5),
        "scored base": (mclstats.ALLIANCE_CENTERS, 2.0),
        "center": ([(0.0, 0.0)], 2.0),
    }
    counts: dict[tuple, np.ndarray] = {}
    for number, log in logs.items():
        r = Readings(log)
        _, expected, _ = rules(r, number)
        moved = counted(r, np.ones(r.mm.shape, bool))
        dx, dy = np.cos(r.angle), np.sin(r.angle)
        for kind, (centers, radius) in kinds.items():
            for q, (cx, cy) in enumerate(centers):
                there = {
                    "pin or cup": ~r.pins >> q & 1,
                    "unscored base": ~r.bases >> q & 1,
                    "scored base": r.bases >> q & 1,
                }.get(kind, np.ones(len(r.t), int))
                along = (cx - r.x) * dx + (cy - r.y) * dy
                across = np.abs((cy - r.y) * dx - (cx - r.x) * dy)
                distance = np.hypot(cx - r.x, cy - r.y) - radius
                on = moved & (there[:, None] == 1) & (along > 0) & (expected > distance - 3)
                on &= np.degrees(np.arctan2(across, along)) < 3.5
                hit = np.abs(r.mm / mclstats.MM_PER_IN - distance) < 3
                usable = hit & ((r.confidence >= 20) | (r.mm <= 200))
                for lo, hi in BINS:
                    here = on & (distance >= lo) & (distance < hi)
                    for sensors, group in (([2, 3], "left and right"), ([0, 1, 4, 5], "others")):
                        key = (kind, group, lo, hi)
                        total = [
                            int(a[:, sensors].sum()) for a in (here, here & hit, here & usable)
                        ]
                        counts[key] = counts.get(key, np.zeros(3, int)) + total
    return [
        dict(element=k[0], sensors=k[1], from_in=k[2], to_in=k[3], rays=int(n),
             read_pct=100 * hit / n, used_pct=100 * usable / n)
        for k, (n, hit, usable) in counts.items() if n >= 15
    ]  # fmt: skip


def windows(root: Path):
    """The paired replays' windows (``paired_mcl.py``), and the first minute of every other log."""
    grouped = {n for logs in ROUTES.values() for n in logs}
    for group, logs in ROUTES.items():
        for n in logs:
            log = MclLog.read(root / f"mcl_log{n}.1239e")
            for start in (0,) if group == "left" else (0, 15, 30, 45):
                yield group, n, start, part(log, start, start + 15)
    for n in (n for logs in GROUPS.values() for n in logs if n not in grouped):
        if n != 99:  # (its code had exclusion lines of its own, which no log or packet gives)
            yield "others", n, 0, part(MclLog.read(root / f"mcl_log{n}.1239e"), 0, 60)


def part(log: MclLog, start: float, end: float) -> MclLog:
    return MclLog(log.name, [u for u in log.updates if start <= u.t - log.start_t <= end])


def _write(path: Path, rows: list[dict]) -> None:
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("logs", "robot", "field", "out"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    robot, field = load_robot(args.robot), load_field(args.field)
    args.out.mkdir(exist_ok=True, parents=True)
    rows = []
    for group, n, start, log in windows(args.logs):
        inputs = {
            "historical": (robot, field),
            "as_logged": (as_logged_robot(robot), as_logged_field(field, n)),
        }
        rows.append(dict(group=group, log=n, start=start, **compare(log, n, inputs, seed=n)))
    _write(args.out / "sensors.csv", rows)
    for group in ("mixed", "left", "others"):
        mine = [r for r in rows if r["group"] == group]
        means = {k: np.mean([r[k] for r in mine]) for k in list(mine[0])[3:]}
        print(group, " ".join(f"{k} {v:.2f}" for k, v in means.items()))
    others = {
        n: MclLog.read(args.logs / f"mcl_log{n}.1239e")
        for n in (n for logs in GROUPS.values() for n in logs)
        if n < 160 and not any(n in logs for logs in ROUTES.values())
    }
    _write(args.out / "seen.csv", seen(others))


if __name__ == "__main__":
    main()
