"""The Python chassis' motions to twenty targets each: how many settle, how soon, and how near.

    python examples/scripts/python_motions.py
    python examples/scripts/python_motions.py --shove
    python examples/scripts/python_motions.py --off-centre

On four of the example robots, with ordinary sensor noise. ``--shove`` pushes each robot sideways
(30 N for 0.35 s) a second after it sets off, which is about when it arrives. ``--off-centre``
runs ``exported_motions.py``'s robots with their weight or their grip at one end, which don't turn
about their middle.
"""

from __future__ import annotations

import argparse
import csv
import math
import random
import statistics
import tempfile
import time
import types
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np
from exported_motions import ROBOTS, off_centre

from vexsim.algorithms.control.base import wrap_degrees
from vexsim.algorithms.control.paths import spline
from vexsim.config import load_robot
from vexsim.runtime.simulation import Simulation
from vexsim.workers import default_workers

NAMES = ("full_omni_6m", "traction_6m", "lemlib_example", "override_tank_55w")
draw = random.Random(7)
AHEAD, BEHIND = (
    [(round(draw.uniform(*x), 1), round(draw.uniform(-30, 30), 1)) for _ in range(20)]
    for x in ((8, 45), (-36, -8))
)


SIDE = [round(draw.uniform(-90, 90)) for _ in range(20)]  # how far off its bearing a pose faces


def bend(x: float, y: float) -> list[tuple[float, float]]:
    return [(0, 0), (0.6 * x, 0.2 * y), (x, y)]


def way(k: int) -> float:
    """The heading a pose at the k-th point ahead has."""
    x, y = AHEAD[k]
    return round(math.degrees(math.atan2(y, x))) + SIDE[k]


def end_of(path: list[tuple[float, float]]) -> float:
    """The way a path goes at its end."""
    (x0, y0), (x1, y1) = spline(path, 0.5)[-2:]
    return math.degrees(math.atan2(y1 - y0, x1 - x0))


FACING = {  # the heading each motion should end at, where it has one
    "move_to_pose": way,
    "drive": lambda k: 0,
    "follow, RAMSETE": lambda k: end_of(bend(*AHEAD[k])),
    "follow, RAMSETE, straight": lambda k: end_of([(0, 0), AHEAD[k]]),
    "follow, RAMSETE, behind": lambda k: end_of([(0, 0), BEHIND[k]]),
    "follow, pure pursuit": lambda k: end_of(bend(*AHEAD[k])),
    "follow, pure pursuit, behind": lambda k: end_of([(0, 0), BEHIND[k]]),
}
MOTIONS = {  # each from (0, 0), facing +x
    "move_to_point": lambda c, to, _: c.move_to_point(*to),
    "move_to_point, backwards": lambda c, _, to: c.move_to_point(*to, forwards=False),
    "move_to_pose": lambda c, to, _: c.move_to_pose(*to, way(AHEAD.index(to))),
    "drive": lambda c, to, _: c.drive(to[0]),
    "follow, RAMSETE": lambda c, to, _: c.follow(bend(*to), method="ramsete"),
    "follow, RAMSETE, straight": lambda c, to, _: c.follow([(0, 0), to], method="ramsete"),
    "follow, RAMSETE, behind": lambda c, _, to: c.follow([(0, 0), to], method="ramsete"),
    "follow, pure pursuit": lambda c, to, _: c.follow(bend(*to)),
    "follow, pure pursuit, behind": lambda c, _, to: c.follow([(0, 0), to]),
}


def trial(job: tuple) -> dict:
    robot, motion, k, shove = job
    began, facing = [math.inf], [math.nan]

    def autonomous(bot):
        began[0] = sim.world.time
        yield from MOTIONS[motion](bot.chassis, AHEAD[k], BEHIND[k])
        facing[0] = bot.chassis.pose.heading

    def push(world):
        pushed = shove and 1.0 <= world.time - began[0] < 1.35
        sim.robot.external_force = np.array((0.0, 30.0 if pushed else 0.0))

    program = types.SimpleNamespace(autonomous=autonomous)
    sim = Simulation(load_robot(robot), program=program, seed=k, noise="default", echo=None)
    sim.world.every(10, push)
    sim.start("autonomous")
    sim.run_until_finished(13)
    row = sim.motions.rows()[-1]
    keep = ("result", "duration_s", "believed_in", "error_in", "moving")
    off = abs(wrap_degrees(FACING[motion](k) - facing[0])) if motion in FACING else math.nan
    return {
        "robot": Path(robot).stem,
        "motion": motion,
        "target": k,
        **{key: row[key] for key in keep},
        "off_heading_deg": off,
    }


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--off-centre", action="store_true", help="robots off balance, instead")
    p.add_argument("--shove", action="store_true", help="push each robot as it arrives")
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--csv", type=Path, help="write a row for each trial")
    args = p.parse_args()

    started = time.perf_counter()
    with tempfile.TemporaryDirectory() as folder:
        robots = [str(ROBOTS / f"{name}.yaml") for name in NAMES]
        if args.off_centre:
            robots = off_centre(Path(folder))
        jobs = [(*what, args.shove) for what in product(robots, MOTIONS, range(20))]
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(trial, jobs, chunksize=8))
    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, rows[0])
            writer.writeheader()
            writer.writerows(rows)

    print(f"{len(rows)} trials in {time.perf_counter() - started:.0f} s; the mean, and the most:")
    print(f"{'':30}{'settled':>13}{'time (s)':>14}{'off target (in)':>18}{'and heading (deg)':>20}")
    for motion in [*MOTIONS, "all of them"]:
        mine = [row for row in rows if motion in (row["motion"], "all of them")]
        settled = f"{sum(row['result'] == 'SETTLED' for row in mine)} of {len(mine)}"
        said = [f"{motion:30}{settled:>13}"]
        for key, width in (("duration_s", 14), ("believed_in", 18), ("off_heading_deg", 20)):
            values = [row[key] for row in mine if not math.isnan(row[key])]
            both = f"{statistics.mean(values):.2f}, {max(values):.2f}" if values else ""
            said.append(f"{both:>{width}}")
        print("".join(said).rstrip())


if __name__ == "__main__":
    main()
