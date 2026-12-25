"""The Analyze page's jobs: ``vexsim motor-curves``, ``drift``, ``odometry`` and ``mcl-stats``
as data.

Each runs in a job's process (see jobs.py) and returns what its charts draw, rounded,
rather than the PNG and CSV the commands write: the page builds those from it. ``mcl_stats``
returns the numbers as the command's --json writes them.
"""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

from vexsim.app.chartdata import every, rounded

if TYPE_CHECKING:
    from vexsim.app.jobs import Report
    from vexsim.config.robot import RobotConfig

MAX_POINTS = 2000  # samples per series, at most: the commands' CSVs have fewer, so the page's
# CSVs (built from these results) have every sample, each to the digits the commands write


def motor_curves(params: dict, report: Report) -> dict:
    """Torque, current and output power against speed, under move_velocity(max) and
    move_voltage(12000), on the simulated dynamometer."""
    from vexsim.physics.motor import V5Motor
    from vexsim.units import rad_s_to_rpm
    from vexsim.viz.motor_curves import LABELS, compute

    cartridge = params.get("cartridge", "green")
    volts = float(params.get("supply_voltage", 12.8))
    curves = compute(cartridge, volts, points=int(params.get("points", 61)))
    return {
        "cartridge": cartridge,
        "supply_voltage": volts,
        "current_limit_a": V5Motor(cartridge).spec.current_limit_a,
        "curves": [
            {
                "command": c.command,
                "label": LABELS[c.command],
                "speed_rpm": rounded([rad_s_to_rpm(w) for w in c.speed], 2),
                "torque_nm": rounded(c.torque, 4),
                "current_a": rounded(c.current, 4),
                "power_w": rounded(c.power_out, 3),
            }
            for c in curves
        ],
    }


def drift(params: dict, report: Report) -> dict:
    """An arc at fixed side speeds, for each roller friction: the true path against what
    drive-encoder odometry believes, every 10 ms (10 s at most: 1000 samples), to 0.01 in as
    ``vexsim drift --csv`` writes them."""
    from vexsim.viz.drift import run_arc

    config = robot_config(params)
    if config.drivetrain.type != "differential":
        raise ValueError(
            f"drift runs need a differential drivetrain, and {_name(params)} is "
            f"{config.drivetrain.type}"
        )
    left, right = float(params.get("left", 1.0)), float(params.get("right", 0.4))
    seconds = float(params.get("seconds", 1.5))
    runs = []
    for mu in params.get("lateral_mu", [0.4, 0.2, 0.1]):
        run = run_arc(config, float(mu), left=left, right=right, seconds=seconds)
        runs.append(
            {
                "lateral_mu": float(mu),
                "true": rounded(run.true_xy[every(len(run.true_xy), MAX_POINTS)], 2),
                "odometry": rounded(run.odom_xy[every(len(run.odom_xy), MAX_POINTS)], 2),
                # where it ends, and odometry's error then, to 0.1 in as the command prints
                # them: rounded once (the path's end, to 0.01 in, can round the other way)
                "end_in": rounded(run.true_xy[-1], 1),
                "final_error_in": round(run.final_error_in, 1),
            }
        )
        report(
            f"roller friction {mu:g}: drive-encoder odometry off by "
            f"{run.final_error_in:.1f} in after {seconds:g} s"
        )
    return {"left": left, "right": right, "seconds": seconds, "runs": runs}


def odometry(params: dict, report: Report) -> dict:
    """A scripted drive, and every baseline localizer the robot's sensors allow, against
    the truth."""
    from vexsim.algorithms.localization.runner import run_odometry
    from vexsim.config.field import FieldConfig
    from vexsim.devices.specs import preset_label
    from vexsim.devices.suite import gps_note

    config = robot_config(params)
    field = FieldConfig(gps_strip=bool(params.get("gps_strip", False)))
    script = params.get("script", "aggressive")
    noise = params.get("noise") or None
    seed = int(params.get("seed", 0))
    run = run_odometry(config, script, seed=seed, noise=noise, field=field)
    if not run.estimates:
        raise ValueError(f"{_name(params)} has no sensors any baseline localizer can use")
    keep = every(len(run.time), MAX_POINTS)
    estimates = []
    for name, path in run.estimates.items():
        position, heading = run.errors(name)
        estimates.append(
            {
                "name": name,
                "path": rounded(path[keep], 3),
                "position_error_in": rounded(position[keep], 3),
                "heading_error_deg": rounded(heading[keep], 3),
                # the final and worst errors to 0.01, as the command prints them: rounded once
                "final_in": round(float(position[-1]), 2),
                "final_deg": round(float(heading[-1]), 2),
                "worst_in": round(float(position.max()), 2),
            }
        )
    return {
        "script": script,
        "noise": preset_label(config, noise),
        "seed": seed,
        "note": gps_note(config, field, remedy="tick GPS code strip for one, as in Skills"),
        "time_s": rounded(run.time[keep], 3),
        "truth": rounded(run.truth[keep], 3),
        "estimates": estimates,
    }


def mcl_stats(params: dict, report: Report) -> dict:
    """The MCL review's numbers over MCL logs, a real robot's and a simulated one's alike
    (``vexsim.mclstats``), with the wall stacks' face at ``stack_face``: what ``vexsim
    mcl-stats --json`` writes. ``logs``: the files; ``log_names``: what to call them. ``truth``:
    the telemetry of the one log's run, to score it against where the robot really was too, its
    clock having started ``mcl_start_s`` into it (None: worked out, ``vexsim.mcltruth``)."""
    from vexsim.mcllog import MclLog, MclLogError
    from vexsim.mclstats import TeamMap, stats

    paths = params["logs"]
    names = params.get("log_names") or paths
    logs = []
    for k, (path, name) in enumerate(zip(paths, names, strict=True)):
        try:
            logs.append(MclLog.read(path))
        except MclLogError as exc:
            raise MclLogError(f"{name}: {exc}") from None
        report.progress(k + 1, len(paths))
    team_map = TeamMap(stack_face=float(params.get("stack_face", 67.4)))
    found = stats(logs, team_map=team_map)
    pooled = found["pooled"]
    report(
        f"{found['logs']} log(s), {pooled['updates']} updates over {pooled['seconds']} s, "
        f"{pooled['readings']} readings"
    )
    if params.get("truth"):
        from vexsim.mcltruth import against_truth, find_start

        telemetry = read_telemetry(params["truth"], params.get("truth_name"))
        start = params.get("mcl_start_s")
        if start is None:
            start = find_start(logs[0], telemetry).seconds
        found["truth"] = against_truth(logs[0], telemetry, float(start), team_map)
        report(f"against the run's telemetry, the log's clock starting {float(start):g} s into it")
    return found


def read_telemetry(path: str | Path, name: str | None = None):
    """A telemetry log (``vexsim.runtime.recorder.Log``), called ``name`` if it can't be read."""
    import csv
    import zlib

    from vexsim.runtime.recorder import Log

    try:
        return Log.read(path)
    except (ValueError, OSError, IndexError, StopIteration, EOFError, csv.Error, zlib.error):
        raise ValueError(f"{name or path} isn't a vexsim telemetry log") from None


def robot_config(params: dict) -> RobotConfig:
    from vexsim.config.loader import validate_robot

    rules = params.get("rules")
    checked = validate_robot(params["robot"], rules=rules)
    if checked.ok and checked.config is not None:
        return checked.config
    problems = "; ".join(
        f"{i.location}: {i.message}" if i.location else i.message for i in checked.errors[:3]
    )
    held = f" under {rules.capitalize()}'s motor rules" if rules else ""
    raise ValueError(f"{_name(params)} isn't a valid robot config{held}: {problems}")


def _name(params: dict) -> str:
    return params.get("robot_name") or params["robot"]
