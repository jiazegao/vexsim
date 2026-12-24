"""Replay reference paths through the real sensor suite and tracking-wheel odometry.

The motion reference is imposed so sensor changes never alter the driven trace.
Distances are inches and headings are CCW. The 328 in route is a documented
replacement for the unspecified research route. Run from the repository root.
"""

import argparse
import csv
import math
from pathlib import Path

import numpy as np

from vexsim.algorithms.localization.base import Pose
from vexsim.algorithms.localization.baselines import baseline_localizers
from vexsim.config import load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics.robot import Robot
from vexsim.physics.world import World

ROUTES = {"square": (30, 30, 30, 30), "route328": (100, 76, 100, 52)}
NAME = "tracking wheels + IMU"


def trial(config, legs, seed, preset):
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
    err = math.hypot(x, y)
    return (
        x,
        y,
        err * 100 / sum(legs),
        max(abs(x), abs(y)) / err if err else 0,
        abs(p.heading_error(true)) / 3.6,
    )


def summary(rows):
    values = np.asarray(rows)
    median = np.median(values, axis=0)
    print(
        f"drift {median[2]:.4f} in/100 in, dominant axis {np.median(values[:, 3] ** 2):.1%}"
        f" of squared error, IMU {median[4]:.4f}%",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--seeds", type=int, default=40)
    args = parser.parse_args()
    if args.first_seed < 0 or args.seeds <= 0:
        parser.error("expected a nonnegative first seed and a positive count")
    config = load_robot("examples/robots/full_omni_6m.yaml")
    with args.out.open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["preset", "path", "seed", "dx_in", "dy_in", "in_per_100", "major_share", "imu_pct"]
        )
        for preset in ("uncalibrated", "calibrated", "default"):
            for name, legs in ROUTES.items():
                results = []
                for seed in range(args.first_seed, args.first_seed + args.seeds):
                    row = trial(config, legs, seed, preset)
                    results.append(row)
                    writer.writerow([preset, name, seed, *row])
                print(preset, name, end=" ")
                summary(results)


if __name__ == "__main__":
    main()
