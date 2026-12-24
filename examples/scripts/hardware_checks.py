"""Repeat the Phase 21 timing and hot Skills comparisons from the project root.

The PD gains and shuttle period were selected to reconstruct the plan's examples.
Use a 10 ms feedback loop, SI physics at 1 ms and an ideal continuous heading.
"""

import csv
import math
import random
import sys

from vexsim.config import load_robot
from vexsim.physics.robot import Robot


def plant(**settings):
    config = load_robot("examples/robots/full_omni_6m.yaml")
    return Robot(config.model_copy(update={"overrides": {**config.overrides, **settings}}))


def turn(delay_ms, kp=0.295, kd=0.011):
    robot = plant(**{"motor.command_latency_ms": delay_ms})
    left, right = robot.group("left"), robot.group("right")
    peak, previous = 0, 90
    for _ in range(110):
        error = 90 - math.degrees(robot.heading)
        volts = max(-12, min(12, kp * error + kd * (error - previous) / 0.01))
        previous = error
        left.set_voltage(-volts)
        right.set_voltage(volts)
        robot.run(0.01)
        peak = max(peak, math.degrees(robot.heading))
    return peak - 90


def shuttle(start_c):
    robot = plant(**{"thermal.initial_c": start_c})
    peak = start_c
    for i in range(100):
        for group in robot.groups:
            group.set_voltage(12 if i % 2 == 0 else -12)
        robot.run(0.6)
        peak = max(peak, *(m.temperature_c for m in robot.motors.values()))
    return robot.first_derate_s, robot.derated_s, peak


if __name__ == "__main__":
    rows = csv.writer(sys.stdout, lineterminator="\n")
    rows.writerow(
        [
            "test",
            "seed",
            "delay_ms",
            "overshoot_deg",
            "initial_c",
            "first_derate_s",
            "derated_s",
            "peak_sample_c",
        ]
    )
    for ms in (0, 10, 20, 30):
        rows.writerow(["turn", "", ms, turn(ms), "", "", "", ""])
    for start in (25, 40, 45, 50, 54):
        rows.writerow(["shuttle", "", "", "", start, *shuttle(start)])
    for seed in range(10):
        start = random.Random(seed).uniform(40, 50)
        rows.writerow(["skills", seed, "", "", start, *shuttle(start)])
