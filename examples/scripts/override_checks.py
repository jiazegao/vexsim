"""Reproduce the Phase 23 straight-line and motor inventory comparisons.

From the project root run python -m examples.scripts.override_checks OUT_DIR.
These are true position crossings from rest, with no stop or sensor delay.
"""

import csv
import json
import math
import sys
from pathlib import Path

from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import _setup
from vexsim.config import load_robot, validate_robot
from vexsim.physics.robot import Robot

EXAMPLES = Path(__file__).resolve().parents[1]
ROBOTS = EXAMPLES / "robots"


def crossings(config) -> list[int]:
    robot = Robot(config)
    for group in robot.groups:
        group.set_voltage(12)
    times = []
    for distance in (24, 48):
        while robot.pose[0] < distance * 0.0254:
            if robot.time > 5:
                raise RuntimeError(f"did not reach {distance} in")
            robot.advance(0.001)
        times.append(round(robot.time * 1000))
    return times


def main(out: Path):
    out.mkdir(parents=True, exist_ok=False)
    with (out / "motors.csv").open("w", newline="", encoding="utf8") as f:
        table = csv.writer(f)
        table.writerow(["robot", "total_w", "drive_w", "unplugged", "override", "pinnacle"])
        for path in sorted(ROBOTS.glob("*.yaml")):
            robot = load_robot(path)
            results = []
            for game in ("override", "pinnacle"):
                report = validate_robot(path, rules=game)
                results.append(" / ".join(i.message for i in report.errors) or "pass")
            table.writerow(
                [path.name, robot.total_w, robot.drive_w, len(robot.unplugged_motors), *results]
            )

    times = [
        crossings(load_robot(ROBOTS / f"{name}.yaml"))
        for name in ("full_omni_6m", "override_tank_55w")
    ]
    with (out / "crossings.csv").open("w", newline="", encoding="utf8") as f:
        table = csv.writer(f)
        table.writerow(["distance_in", "66w_ms", "55w_ms", "extra_time_percent"])
        for distance, reference, mixed in zip((24, 48), *times, strict=True):
            delta = 100 * (mixed / reference - 1)
            table.writerow([distance, reference, mixed, round(delta, 4)])
            print(f"{distance} in at 12 V: {reference} -> {mixed} ms ({delta:+.1f}%)")

    loaded = load_scenario(EXAMPLES / "scenarios/override_field_drive.yaml")
    layouts = [_setup(loaded, seed).placement for seed in range(40)]
    (out / "layouts.json").write_text(json.dumps(layouts, indent=2), encoding="utf8")
    radii = [math.hypot(*v) for layout in layouts for v in layout["offsets_in"].values()]
    print(f"{len(radii)} offsets in {len(layouts)} layouts, maximum {max(radii):.6f} in")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
