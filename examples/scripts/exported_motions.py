"""vexsim's own motions, as an export runs them, on many paths: what one S-curve can't show.

    python examples/scripts/exported_motions.py
    python examples/scripts/exported_motions.py --ramsete --robots full_omni_6m
    python examples/scripts/exported_motions.py --off-centre

Eight paths on four robots, each left alone, shoved half way, shoved as it ends, and blocked, and
every seed a start a little off (0.5 in, 1 degree) and another battery charge. It says how the
motions ended: how many settled, how much later than planned, how far from the path's end and how
far off the way it ends they were by the robot's own account, and how much of the time the
tracker's own limits held the drive back. (One that doesn't settle in 12 s was mostly thrown
against a wall, where its odometry can't tell it isn't moving.)

``--off-centre`` runs robots with their weight, or their only traction wheels, at one end. They
don't turn about their middle, which is what the odometry follows, so each turn moves it aside.
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
from pathlib import Path

import yaml

from vexsim.algorithms.control.base import ChassisGeometry
from vexsim.algorithms.control.trajectory import Limits, plan_path
from vexsim.bench.motions import PROJECT
from vexsim.bench.scenario import LoadedScenario, validate_scenario
from vexsim.bench.trial import run_trial
from vexsim.bridge.build import build_project
from vexsim.calibration.feedforward import characterize
from vexsim.config import load_robot
from vexsim.workers import default_workers

ROBOTS = Path(__file__).resolve().parents[1] / "robots"
NAMES = ("full_omni_6m", "traction_6m", "override_tank_55w", "1239e_six_bar_cad")
# An example robot, and its weight so far ahead (in) or traction wheels at that end (1: in front)
OFF_CENTRE = {
    "full_omni_6m, weight back": ("full_omni_6m", -2, 0),
    "full_omni_6m, weight ahead": ("full_omni_6m", 2, 0),
    "lemlib_example, weight back": ("lemlib_example", -2.5, 0),
    "override_tank_55w, weight back": ("override_tank_55w", -1.5, 0),
    "full_omni_6m, grip behind": ("full_omni_6m", 0, -1),
    "full_omni_6m, grip in front": ("full_omni_6m", 0, 1),
    "lemlib_example, grip behind": ("lemlib_example", 0, -1),
}
START = (-40.0, -20.0)  # in, facing +x
PATHS = {
    "S-curve": [(-10, -20), (10, 10), (40, 10)],
    "bend": [(-16, -20), (-4, 8), (-4, 40)],
    "straight": [(8, -20)],
    "hook": [(-18, -20), (-6, -8), (-14, 6)],
    "short": [(-28, -20)],
    "slalom": [(-20, -10), (0, -30), (20, -20)],
    "U-turn": [(-10, -20), (4, 0), (-10, 20), (-36, 20)],
    "diagonal": [(-12, 8)],  # its first point is behind the robot's shoulder
}
CASES = {
    "left alone": "none",
    "shoved half way": "25 N sideways for 0.3 s",
    "shoved as it ends": "30 N to the left for 0.35 s, over the plan's end",
    "blocked": "50 N against it for up to 0.8 s, from 40% of the way",
}


def off_centre(folder: Path) -> list[str]:
    """Writes ``OFF_CENTRE``'s robots into ``folder``: their files."""
    files = []
    for name, (base, ahead, grip) in OFF_CENTRE.items():
        robot = load_robot(ROBOTS / f"{base}.yaml").model_dump(mode="json")
        robot["name"] = name
        robot["body"]["cg_in"][0] += ahead
        for wheel in robot["drivetrain"]["wheels"]:
            if wheel["pos_in"][0] * grip > 1:
                wheel["type"] = "traction"
        files.append(folder / f"{name}.yaml")
        files[-1].write_text(yaml.safe_dump(robot), encoding="utf-8")
    return [str(file) for file in files]


@lru_cache
def plan(robot: str, path: str) -> tuple[float, float]:
    """How long the planned path takes, and the way it ends (radians)."""
    config = load_robot(robot)
    model = characterize(config)
    limits = Limits(
        max_velocity=model.max_velocity,
        max_accel=model.max_accel,
        max_lateral_accel=model.max_lateral_accel,
        track_width=ChassisGeometry.from_config(config).track_width_in,
        max_volts=10.5,
        kS=model.kS,
        kV=model.kV,
        kA=model.kA,
        kT=model.kT,
    )
    states = plan_path(*START, 0, PATHS[path], True, None, model.max_velocity, limits)
    return states[-1].t, states[-1].heading


def pushes(case: str, takes: float, heading: float) -> list[dict]:
    along, left = (math.cos(heading), math.sin(heading)), (-math.sin(heading), math.cos(heading))
    at, lasts, force = {
        "left alone": (0, 0, None),
        "shoved half way": (0.35 * takes, 0.3, (0, 25)),
        "shoved as it ends": (max(0, takes - 0.45), 0.35, [30 * c for c in left]),
        "blocked": (0.4 * takes, min(0.8, 0.35 * takes), [-50 * c for c in along]),
    }[case]
    return [dict(type="push", at_s=at, duration_s=lasts, force_n=list(force))] if force else []


def trial(job: tuple) -> dict:
    robot, path, case, seed, options, executable = job
    takes, heading = plan(robot, path)
    data = dict(
        version=1,
        name=path,
        robot=robot,
        start=dict(x=START[0], y=START[1], heading=0),
        noise="default",
        time_limit_s=12,
        task=dict(type="follow", waypoints=[START, *PATHS[path]], tolerance_in=2),
        disturbances=pushes(case, takes, heading),
        randomize=dict(start_xy_in=0.5, start_heading_deg=1, battery_soc=[0.6, 1.0]),
        controllers=[dict(name="motions", kind="vexsim_motions", options=options)],
    )
    loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), ROBOTS)
    ran = run_trial(loaded, seed, "robot code", loaded.controllers[0], executable=executable)
    m = ran.metrics
    done = min(round(m.completion_time_s / 0.01), len(ran.time) - 1)
    off = (ran.estimate[done, 2] - math.degrees(heading) + 180) % 360 - 180
    return dict(
        robot=Path(robot).stem,
        path=path,
        case=case,
        seed=seed,
        ended=m.reported,
        planned_s=round(takes, 3),
        took_s=round(m.completion_time_s, 3),
        off_target_in=round(m.control_error_in, 3),
        off_heading_deg=round(abs(off), 2),
        held_back=round(m.sat_share, 4),
    )


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--robots", default=",".join(NAMES), help="files of examples/robots")
    p.add_argument("--off-centre", action="store_true", help="robots off balance, instead")
    p.add_argument("--seeds", type=int, default=3)
    p.add_argument("--ramsete", action="store_true", help="RAMSETE tracks the paths, not LTV")
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--csv", type=Path, help="write a row for each trial")
    args = p.parse_args()

    started = time.perf_counter()
    options = {"ltv": False} if args.ramsete else {}
    executable = str(build_project(PROJECT, motions=True).executable)
    seeds = range(args.seeds)
    with tempfile.TemporaryDirectory() as folder:
        robots = [str(ROBOTS / f"{name}.yaml") for name in args.robots.split(",")]
        if args.off_centre:
            robots = off_centre(Path(folder))
        jobs = [(*what, options, executable) for what in product(robots, PATHS, CASES, seeds)]
        with ProcessPoolExecutor(args.workers) as pool:
            rows = list(pool.map(trial, jobs, chunksize=4))
    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, rows[0])
            writer.writeheader()
            writer.writerows(rows)

    print(f"{len(rows)} trials in {time.perf_counter() - started:.0f} s; the mean, and the most:")
    heads = ("settled", "late (s)", "off target (in)", "off heading (deg)", "held back")
    print(f"{'':18}" + "".join(f"{head:>18}" for head in heads))
    for case in CASES:
        mine = [row for row in rows if row["case"] == case]

        def said(values, digits: int = 2) -> str:
            values = list(values)
            return f"{statistics.mean(values):.{digits}f}, {max(values):.{digits}f}"

        cells = (
            f"{sum(row['ended'] == 'SETTLED' for row in mine)} of {len(mine)}",
            said(row["took_s"] - row["planned_s"] for row in mine),
            said(row["off_target_in"] for row in mine),
            said((row["off_heading_deg"] for row in mine), 1),
            f"{100 * statistics.mean(row['held_back'] for row in mine):.1f}%",
        )
        print(f"{case:18}" + "".join(f"{cell:>18}" for cell in cells))


if __name__ == "__main__":
    main()
