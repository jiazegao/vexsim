"""Replay log windows through native FBLib localization as the logs' own code ran, each seed once
without and once with the readings no map has (``mcl_inputs`` has what is corrected and why)."""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path

import numpy as np

from vexsim.bridge.program import CppProgram
from vexsim.config import load_field, load_robot
from vexsim.mcllog import MclLog
from vexsim.mclstats import TeamMap, used_residuals
from vexsim.runtime.follow import LoggedPath, drive_geometry
from vexsim.runtime.simulation import Pose, Simulation

if __package__:
    from .mcl_inputs import (
        LogFollower,
        as_logged_field,
        as_logged_robot,
        blocked_readings,
        replay_settings,
        stack_face,
    )
else:
    from mcl_inputs import (
        LogFollower,
        as_logged_field,
        as_logged_robot,
        blocked_readings,
        replay_settings,
        stack_face,
    )

ROUTES = {
    "left": (161, 163, 164, 165, 167, 1001, 1018),
    "mixed": (110, 119, 121, 128, 136, 138, 140, 152),
}


@lru_cache(maxsize=16)
def configs(robot, field, number):
    bot = as_logged_robot(load_robot(robot))
    plain = bot.model_copy(
        update={
            "sensors": tuple(
                s.model_copy(update={"occlusion": None}) if s.type == "distance" else s
                for s in bot.sensors
            )
        }
    )
    return (plain, bot), as_logged_field(load_field(field), number)


@lru_cache(maxsize=16)
def source(root, n):
    return MclLog.read(root / f"mcl_log{n}.1239e")


def replay(g, bot, field, seed, card, exe, side, number):
    """Drive ``bot`` along log ``number``'s path ``g``, localizing as the log's own code did: its
    generation's filter, its pins, bases and disabled sensors, and what the robot put in front of
    its own sensors. ``exe`` is ``mcl_inputs.replay_program``'s."""
    track, speed = drive_geometry(bot)
    f = LogFollower(
        LoggedPath(*g.path()),
        g.times(),
        blocked_readings(g, number),
        track_in=track,
        top_speed_in_s=speed,
        curve=(15, 20, 1.05),
    )
    card.mkdir(exist_ok=True)
    env = {"FBLIB_LOCALIZE": side, "FBLIB_BRAKE": "hold", "VEXSIM_SD_DIR": str(card)}
    env.update(replay_settings(g, number))
    sim = Simulation(
        bot,
        program=CppProgram(exe, env=env),
        field=field,
        seed=seed,
        start=Pose(*g.start),
        input_source=f,
        echo=None,
        drawings=False,
    )
    f.attach(sim)
    try:
        sim.start("driver")
        sim.run_until_finished(math.ceil(g.duration) + 6)
    finally:
        sim.close()
    return sim, f


@contextmanager
def scratch_card():
    # On Windows a simulator process can take a moment to release its card on exit.
    tmp = tempfile.TemporaryDirectory()
    try:
        yield Path(tmp.name)
    finally:
        for attempt in range(10):
            try:
                tmp.cleanup()
                break
            except PermissionError:
                if attempt == 9:
                    raise
                time.sleep(0.1)


def run(task):
    args, group, seed = task
    # Left routes start at the opening. Give each mixed route four windows
    # across its first minute, without following the long parked tails.
    cases = ROUTES[group]
    n = cases[seed % len(cases)]
    start = 0 if group == "left" else (0, 15, 30, 45)[(seed // len(cases)) % 4]
    g = source(args.logs, n)
    g = MclLog(g.name, [u for u in g.updates if start <= u.t - g.start_t <= start + 15])
    robots, field = configs(args.robot, args.field, n)
    side = "left" if group == "left" else "on"
    result = dict(group=group, seed=seed, log=n, start=start)
    real = used_residuals(g, TeamMap(stack_face(n)))
    result.update({"real_" + k: v for k, v in real.items() if v is not None})
    for label, bot in zip(("without", "with"), robots, strict=True):
        with scratch_card() as card:
            sim, f = replay(g, bot, field, seed, card, args.exe, side, n)
            if not f.done:
                raise RuntimeError(f"Follow failed on {n} seed {seed}")
            raw = MclLog.read(next(card.glob("mcl_log*")))
            sample = MclLog(raw.name, [u for u in raw.updates if u.t <= g.duration])
            truth = np.array([[r[0] - f.start_s, *r[2:5]] for r in sim.recorder.rows])
            metrics = used_residuals(sample, truth=truth)
            metrics.update(
                follow_in=statistics.mean(f.following),
                pose_in=sim.recorder.pose_error("opcontrol").mean_in,
            )
            result.update({label + "_" + k: v for k, v in metrics.items()})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("logs", "robot", "field", "exe", "csv"):
        parser.add_argument(arg, type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--pairs", type=int, default=256)
    args = parser.parse_args()
    if args.workers < 1 or args.pairs < 1:
        parser.error("workers and pairs must be positive")
    jobs = ((args, group, seed) for seed in range(args.pairs) for group in ROUTES)
    with ProcessPoolExecutor(max_workers=args.workers) as pool, args.csv.open("w", newline="") as f:
        for i, row in enumerate(pool.map(run, jobs)):
            if i == 0:
                writer = csv.DictWriter(f, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            f.flush()


if __name__ == "__main__":
    main()
