"""Replay reference paths through the real sensor suite and tracking-wheel odometry.

    python -m examples.scripts.sensor_checks first.csv
    python -m examples.scripts.sensor_checks fresh.csv --first-seed 40 --seeds 200

The motion reference is imposed so sensor changes never alter the driven trace.
Distances are inches and headings are CCW. The 328 in route is a documented
replacement for the unspecified research route. Run from the repository root.

Besides how far the pose ends off, it says how much of that is along one line: of all the runs'
squared error, the share along the direction that has the most of it (50%: no direction has more
than another, 100%: every run ends off along the same line). It asks nothing of which line. The
IMU's scale error alone puts the square's end off along a diagonal, which a share for x and one
for y can't tell from no direction at all.
"""

import argparse
import csv
import math
from functools import partial
from itertools import product
from pathlib import Path

import numpy as np

from vexsim.algorithms.localization.base import Pose
from vexsim.algorithms.localization.baselines import baseline_localizers
from vexsim.config import load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics.robot import Robot
from vexsim.physics.world import World
from vexsim.workers import default_workers, process_pool

ROBOT = Path(__file__).resolve().parents[1] / "robots/full_omni_6m.yaml"
ROUTES = {"square": (30, 30, 30, 30), "route328": (100, 76, 100, 52)}
NAME = "tracking wheels + IMU"
# A preset, and what's changed in it. The two after the first are its halves: the errors each
# device keeps from run to run, and those that come at random.
NO_LIFTOFF = {"sensor.rotation.liftoff_rate_hz": 0}
RANDOM_ONLY = {
    "sensor.imu.scale_error_mean": 0,
    "sensor.imu.scale_error": 0,
    "sensor.rotation.diameter_bias": 0,
    "sensor.rotation.diameter_error": 0,
    "sensor.rotation.offset_error_in": 0,
    "sensor.rotation.yaw_error_deg": 0,
    "sensor.rotation.scrub_bias": 0,
}
CASES = {
    "uncalibrated": ("uncalibrated", {}),
    "uncalibrated, no lift-offs": ("uncalibrated", NO_LIFTOFF),
    "uncalibrated, random errors only": ("uncalibrated", RANDOM_ONLY),
    "calibrated": ("calibrated", {}),
    "default": ("default", {}),
}


def trial(config, legs, seed, case):
    """How far off odometry ends (in): dx and dy, in per 100 in driven, and the IMU's error (%)."""
    preset, changed = CASES[case]
    config = config.model_copy(update={"overrides": {**config.overrides, **changed}})
    robot = Robot(config, pose=(-legs[0] * 0.0127, -legs[1] * 0.0127, 0))
    world = World(seed=seed)

    class Reference:
        def step(self, world, dt):
            u, _, w = robot.qdot[:3].tolist()
            robot.cg_position[0] += math.cos(robot.heading) * u * dt
            robot.cg_position[1] += math.sin(robot.heading) * u * dt
            robot.heading += w * dt
            robot.time += dt

    world.add_system(Reference())
    suite = SensorSuite(robot, world.rng, noise=preset).attach(world)
    loc = next(loc for loc in baseline_localizers(config) if loc.name == NAME)
    world.run_for(2.1)
    loc.reset(Pose.from_si(robot.pose), suite.frame(world.time))
    # One 10 ms odometry update per ten plant ticks. Settle before scoring.
    for inches in legs:
        for ticks, speed, omega in [
            (math.ceil(inches / 0.4), 0.0254 * inches * 100 / math.ceil(inches / 0.4), 0),
            (50, 0, math.pi),
        ]:
            robot.qdot[:3] = (speed, 0, omega)
            for _ in range(ticks):
                world.run_for(0.01)
                loc.update(suite.frame(world.time))
    robot.qdot[:3] = 0
    world.run_for(0.10)
    p = loc.update(suite.frame(world.time))
    true = Pose.from_si(robot.pose)
    x, y = p.x - true.x, p.y - true.y
    return x, y, math.hypot(x, y) * 100 / sum(legs), abs(p.heading_error(true)) / 3.6


def along_one_line(errors):
    """Of the runs' squared errors (dx, dy), about zero, the share along the direction that has
    the most, 0.5 to 1; and that direction, in degrees from +x (0 to 180: a line's)."""
    errors = np.asarray(errors, dtype=float)
    amounts, directions = np.linalg.eigh(errors.T @ errors)
    x, y = directions[:, 1]
    return float(amounts[1] / amounts.sum()), math.degrees(math.atan2(y, x)) % 180


def _job(config, job):
    case, route, seed = job
    return trial(config, ROUTES[route], seed, case)


def drifts(seeds, cases=tuple(CASES), workers=None):
    """Each case's and route's runs, as an array with a row for each seed, as ``trial`` has it."""
    config = load_robot(ROBOT)
    jobs = list(product(cases, ROUTES, seeds))
    with process_pool(workers or default_workers()) as pool:
        rows = iter(list(pool.map(partial(_job, config), jobs, chunksize=8)))
    return {
        (case, route): np.array([next(rows) for _ in seeds])
        for case, route in product(cases, ROUTES)
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out", type=Path)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--seeds", type=int, default=40)
    parser.add_argument("--workers", type=int)
    args = parser.parse_args()
    if args.first_seed < 0 or args.seeds <= 0:
        parser.error("expected a nonnegative first seed and a positive count")
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    with args.out.open("x", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["preset", "path", "seed", "dx_in", "dy_in", "in_per_100", "imu_pct"])
        print("the median drift, how much of it is along one line, the median IMU error")
        for (case, route), rows in drifts(seeds, workers=args.workers).items():
            writer.writerows(
                [case, route, seed, *row] for seed, row in zip(seeds, rows, strict=True)
            )
            share, way = along_one_line(rows[:, :2])
            drift, imu = np.median(rows[:, 2:], axis=0)
            print(
                f"{case:33} {route:9} {drift:.4f} in/100 in, {share:6.1%} at {way:3.0f} deg, "
                f"{imu:.4f}%"
            )


if __name__ == "__main__":
    main()
