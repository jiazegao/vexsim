"""The Python chassis' motions to twenty targets each: how many settle, and how soon.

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

from vexsim.config import load_robot
from vexsim.runtime.simulation import Simulation
from vexsim.workers import default_workers

NAMES = ("full_omni_6m", "traction_6m", "lemlib_example", "override_tank_55w")
draw = random.Random(7)
AHEAD, BEHIND = (
    [(round(draw.uniform(*x), 1), round(draw.uniform(-30, 30), 1)) for _ in range(20)]
    for x in ((8, 45), (-36, -8))
)


def bend(x: float, y: float) -> list[tuple[float, float]]:
    return [(0, 0), (0.6 * x, 0.2 * y), (x, y)]


MOTIONS = {  # each from (0, 0), facing +x
    "move_to_point": lambda c, to, _: c.move_to_point(*to),
    "move_to_point, backwards": lambda c, _, to: c.move_to_point(*to, forwards=False),
    "drive": lambda c, to, _: c.drive(to[0]),
    "follow, RAMSETE": lambda c, to, _: c.follow(bend(*to), method="ramsete"),
    "follow, RAMSETE, straight": lambda c, to, _: c.follow([(0, 0), to], method="ramsete"),
    "follow, RAMSETE, behind": lambda c, _, to: c.follow([(0, 0), to], method="ramsete"),
    "follow, pure pursuit": lambda c, to, _: c.follow(bend(*to)),
    "follow, pure pursuit, behind": lambda c, _, to: c.follow([(0, 0), to]),
}


def trial(job: tuple) -> dict:
    robot, motion, k, shove = job
    began = [math.inf]

    def autonomous(bot):
        began[0] = sim.world.time
        yield from MOTIONS[motion](bot.chassis, AHEAD[k], BEHIND[k])

    def push(world):
        pushed = shove and 1.0 <= world.time - began[0] < 1.35
        sim.robot.external_force = np.array((0.0, 30.0 if pushed else 0.0))

    program = types.SimpleNamespace(autonomous=autonomous)
    sim = Simulation(load_robot(robot), program=program, seed=k, noise="default", echo=None)
    sim.world.every(10, push)
    sim.start("autonomous")
    sim.run_until_finished(13)
    row = sim.motions.rows()[-1]
    keep = ("result", "duration_s", "believed_in", "error_in")
    return {
        "robot": Path(robot).stem,
        "motion": motion,
        "target": k,
        **{key: row[key] for key in keep},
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
    print(f"{'':30}{'settled':>12}{'time (s)':>14}{'off target (in)':>18}")
    for motion in [*MOTIONS, "all of them"]:
        mine = [row for row in rows if motion in (row["motion"], "all of them")]
        settled = f"{sum(row['result'] == 'SETTLED' for row in mine)} of {len(mine)}"
        times, off = ([row[key] for row in mine] for key in ("duration_s", "believed_in"))
        said = [f"{statistics.mean(values):.2f}, {max(values):.2f}" for values in (times, off)]
        print(f"{motion:30}{settled:>12}{said[0]:>14}{said[1]:>18}")


if __name__ == "__main__":
    main()
