"""``vexsim validate-config``, ``motor-curves``, ``drift`` and ``odometry``."""

from __future__ import annotations

import argparse
import sys

from vexsim.cli.common import EXIT_INVALID, EXIT_OK, _print_issues
from vexsim.config.loader import validate_field, validate_robot
from vexsim.config.robot import NOISE_PRESETS, RULES
from vexsim.config.summary import field_summary, robot_summary


def cmd_validate_config(args: argparse.Namespace) -> int:
    reports = []

    robot = validate_robot(args.robot, rules=args.rules)
    reports.append(robot)
    print(f"Robot  {robot.source}")
    if robot.config is not None and not args.quiet:
        print("\n".join(robot_summary(robot.config)))
    _print_issues(robot.issues)

    if args.field:
        field = validate_field(args.field)
        reports.append(field)
        print(f"Field  {field.source}")
        if field.config is not None and not args.quiet:
            print("\n".join(field_summary(field.config)))
        _print_issues(field.issues)

    n_err = sum(len(r.errors) for r in reports)
    n_warn = sum(len(r.warnings) for r in reports)
    failed = n_err > 0 or (args.strict and n_warn > 0)
    verdict = "INVALID" if failed else "OK"
    strict_note = " (--strict: warnings count as failures)" if args.strict and n_warn else ""
    print(f"\nResult: {verdict} ({n_err} error(s), {n_warn} warning(s)){strict_note}")
    return EXIT_INVALID if failed else EXIT_OK


def cmd_motor_curves(args: argparse.Namespace) -> int:
    from vexsim.viz import motor_curves

    curves = motor_curves.compute(args.cartridge, args.supply_voltage, points=args.points)
    if args.csv:
        sys.stdout.write(motor_curves.to_csv(curves))
    if args.out:
        try:
            path = motor_curves.plot(curves, args.out)
        except ModuleNotFoundError:
            print('error: plotting needs matplotlib; install it with: pip install -e ".[viz]"')
            return EXIT_INVALID
        print(f"wrote {path}")
    return EXIT_OK


def cmd_drift(args: argparse.Namespace) -> int:
    from vexsim.viz import drift

    report = validate_robot(args.robot, rules=args.rules)
    if not report.ok or report.config is None:
        _print_issues(report.issues)
        return EXIT_INVALID
    try:
        mus = [float(v) for v in args.lateral_mu.split(",")]
    except ValueError:
        print(f"error: --lateral-mu must be comma-separated numbers, got {args.lateral_mu!r}")
        return EXIT_INVALID
    if report.config.drivetrain.type != "differential":
        kind = report.config.drivetrain.type
        print(f"error: drift runs need a differential drivetrain, not {kind}")
        return EXIT_INVALID
    runs = [
        drift.run_arc(report.config, mu, left=args.left, right=args.right, seconds=args.seconds)
        for mu in mus
    ]
    for run in runs:
        x, y = run.true_xy[-1]
        print(
            f"roller friction {run.lateral_mu:g}: ends at ({x:.1f}, {y:.1f}) in, "
            f"drive-encoder odometry off by {run.final_error_in:.1f} in"
        )
    if args.csv:
        sys.stdout.write(drift.to_csv(runs))
    if args.out:
        title = (
            f"Arc at left {args.left:g} / right {args.right:g} of rated speed for "
            f"{args.seconds:g} s: solid = true path, dashed = odometry"
        )
        try:
            path = drift.plot(runs, args.out, title=title)
        except ModuleNotFoundError:
            print('error: plotting needs matplotlib; install it with: pip install -e ".[viz]"')
            return EXIT_INVALID
        print(f"wrote {path}")
    return EXIT_OK


def cmd_odometry(args: argparse.Namespace) -> int:
    from vexsim.algorithms.localization.runner import run_odometry
    from vexsim.config.field import FieldConfig
    from vexsim.devices.suite import gps_note
    from vexsim.viz import odometry

    report = validate_robot(args.robot, rules=args.rules)
    if not report.ok or report.config is None:
        _print_issues(report.issues)
        return EXIT_INVALID
    field = FieldConfig(gps_strip=args.gps_strip)
    try:
        run = run_odometry(
            report.config, args.script, seed=args.seed, noise=args.noise, field=field
        )
    except ValueError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    if not run.estimates:
        print("this robot has no sensors any baseline localizer can use")
        return EXIT_INVALID
    from vexsim.devices.specs import preset_label

    noise = preset_label(report.config, args.noise)
    print(f"{args.script} drive, {noise} sensor noise, seed {args.seed}:")
    width = max(len(name) for name in run.estimates)
    for name in run.estimates:
        position, heading = run.errors(name)
        print(
            f"  {name:<{width}}  final error {position[-1]:6.2f} in {heading[-1]:6.2f} deg"
            f"   worst {position.max():6.2f} in"
        )
    if note := gps_note(report.config, field, remedy="give --gps-strip for one, as in Skills"):
        print(f"  note: {note}")
    if args.csv:
        sys.stdout.write(odometry.to_csv(run))
    if args.out:
        title = f"Odometry baselines: {args.script} drive, {noise} sensor noise, seed {args.seed}"
        try:
            path = odometry.plot(run, args.out, title=title)
        except ModuleNotFoundError:
            print('error: plotting needs matplotlib; install it with: pip install -e ".[viz]"')
            return EXIT_INVALID
        print(f"wrote {path}")
    return EXIT_OK


def cmd_mcl_stats(args: argparse.Namespace) -> int:
    import json
    from pathlib import Path

    from vexsim.mcllog import MclLog, MclLogError
    from vexsim.mclstats import TeamMap, stats

    try:
        logs = [MclLog.read(path) for path in args.logs]
    except MclLogError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    team_map = TeamMap(stack_face=args.stack_face)
    found = stats(logs, team_map=team_map)
    if args.truth is not None or args.mcl_start_s is not None:
        from vexsim.mcltruth import against_truth, find_start
        from vexsim.runtime.recorder import Log

        if len(logs) != 1 or args.truth is None:
            print("error: --truth takes one simulated log (and --mcl-start-s goes with it)")
            return EXIT_INVALID
        try:
            rec = Log.read(args.truth)
        except (ValueError, OSError, IndexError, StopIteration) as exc:
            print(f"error reading telemetry: {exc}")
            return EXIT_INVALID
        start = args.mcl_start_s
        try:
            if start is None:
                lined = find_start(logs[0], rec)
                start = lined.seconds
                print(
                    f"The log's clock started {start:.3f} s into the telemetry: there the pose the "
                    f"log has is {lined.apart_in:.2f} in from the one the code reported, on average"
                )
            comparison = against_truth(logs[0], rec, start, team_map)
        except ValueError as exc:
            hint = (
                "" if args.mcl_start_s is not None else ": --mcl-start-s gives it, if you know it"
            )
            print(f"error: {exc}{hint}")
            return EXIT_INVALID
        found["truth"] = comparison
        off, really = (
            "-" if v is None else f"{v:.2f}"
            for v in (comparison["off_pct"], comparison["truth_off_pct"])
        )
        print(f"Used rays off map (%) from estimate {off}, from truth {really}")
    pooled = found["pooled"]
    print(f"{found['logs']} log(s), {pooled['updates']} updates over {pooled['seconds']} s, "
          f"{pooled['readings']} readings (-: not in the logs)")  # fmt: skip

    def shown(value):
        return "-" if value is None else value

    headings = {
        "confidence": "confidence (readings over 200 mm, a parked robot's once; off the map, in):",
        "delay": "delay (ms) of each sensor's readings behind the tracking wheel:",
    }
    for part in ("sensor", "filter", "confidence", "delay"):
        print(headings.get(part, f"{part}:"))
        for key, value in pooled[part].items():
            if isinstance(value, dict):
                value = ", ".join(f"{k} {shown(v)}" for k, v in value.items())
            print(f"  {key:<28} {shown(value)}")
    if len(found["each"]) > 1:
        print("each log: updates, used per update, used off the map (%), lag (ms)")
        for row in found["each"]:
            print(f"  {row['log']:<22} {row['updates']:>6} {shown(row['used_per_update'])!s:>6} "
                  f"{shown(row['used_off_map_pct'])!s:>7} {shown(row['lag_ms'])!s:>6}")  # fmt: skip
    if args.json:
        Path(args.json).write_text(json.dumps(found, indent=1) + "\n", encoding="utf-8")
        print(f"wrote {args.json}")
    return EXIT_OK


def add_analysis(sub) -> None:
    """The parser's commands: validate-config, motor-curves, drift, odometry."""
    p = sub.add_parser(
        "validate-config",
        help="check a robot (and optionally field) config and print a summary",
        description="Check a robot config for errors and print what the simulator will build.",
    )
    p.add_argument("robot", help="robot YAML file")
    p.add_argument("--rules", choices=RULES, help="check the robot against this motor budget")
    p.add_argument("--field", help="field YAML file to check as well")
    p.add_argument("--strict", action="store_true", help="treat warnings as failures")
    p.add_argument("-q", "--quiet", action="store_true", help="print only problems and the result")
    p.set_defaults(func=cmd_validate_config)

    p = sub.add_parser(
        "mcl-stats",
        help="what MCL logs say of the distance sensors and the filter (1239E's log format)",
        description=(
            "The MCL review's numbers (docs/research/1239e_mcl_sensor_packet.md, section 2) over "
            "1239E's MCL logs, real or simulated alike: what nothing reads as, confidence close "
            "up, sizes, repeats and the sample period, sensors used per update, used readings off "
            "the team's map, the estimate's lag and jitter against odometry, ESS, resamples, "
            "compute and the loop; readings off the map by confidence (section 4.7); and how far "
            "each sensor's readings trail the tracking wheel (section 2.1)."
        ),
    )
    p.add_argument("logs", nargs="+", help="mcl_log<N>.1239e files")
    p.add_argument("--stack-face", type=float, default=67.4,
                   help="the wall stacks' face in the map (68.0 for logs 99-110)")  # fmt: skip
    p.add_argument("--json", help="also write the numbers to this JSON file")
    p.add_argument("--truth", help="simulator telemetry CSV for one simulated MCL log")
    p.add_argument("--mcl-start-s", type=float,
                   help="telemetry time at MCL clock zero (s; left out: found by lining up the "
                   "pose the robot's code had in each)")  # fmt: skip
    p.set_defaults(func=cmd_mcl_stats)

    p = sub.add_parser(
        "motor-curves",
        help="plot or tabulate a V5 motor's torque/current/power vs. speed",
        description=(
            "Measure the simulated motor on a dynamometer under move_velocity(max) and "
            "move_voltage(12000), and write a plot (--out) and/or CSV (--csv)."
        ),
    )
    p.add_argument(
        "--cartridge",
        choices=["red", "green", "blue", "5.5w"],
        default="green",
        help="an 11W motor's cartridge, or 5.5w for the 5.5W motor (default green)",
    )
    p.add_argument(
        "--supply-voltage", type=float, default=12.8, help="battery voltage (default 12.8)"
    )
    p.add_argument("--points", type=int, default=61, help="speed samples (default 61)")
    p.add_argument("--out", help="PNG file to write (needs the viz extra)")
    p.add_argument("--csv", action="store_true", help="print the data as CSV")
    p.set_defaults(func=cmd_motor_curves)

    p = sub.add_parser(
        "drift",
        help="drive an arc and compare the true path with drive-encoder odometry",
        description=(
            "Drive a differential robot with fixed left/right speeds (fractions of rated "
            "speed) for several omni roller friction values. Compare the plot with a video "
            "of your real robot to calibrate wheel.omni.lateral_mu."
        ),
    )
    p.add_argument("robot", help="robot YAML file")
    p.add_argument("--rules", choices=RULES, help="check the robot against this motor budget")
    p.add_argument("--left", type=float, default=1.0, help="left side, fraction of rated speed")
    p.add_argument("--right", type=float, default=0.4, help="right side, fraction of rated speed")
    p.add_argument("--seconds", type=float, default=1.5)
    p.add_argument(
        "--lateral-mu", default="0.4,0.2,0.1", help="up to 3 comma-separated values to compare"
    )
    p.add_argument("--out", help="PNG file to write (needs the viz extra)")
    p.add_argument("--csv", action="store_true", help="print the sampled paths as CSV")
    p.set_defaults(func=cmd_drift)

    p = sub.add_parser(
        "odometry",
        help="drive a scripted path and compare the baseline localizers with the truth",
        description=(
            "Calibrate the IMU, drive a scripted path with the robot's motors, and run every "
            "baseline localizer the robot's sensors allow (drive encoders, tracking wheels, IMU, "
            "GPS)."
        ),
    )
    p.add_argument("robot", help="robot YAML file")
    p.add_argument("--rules", choices=RULES, help="check the robot against this motor budget")
    p.add_argument("--script", choices=["gentle", "aggressive"], default="aggressive")
    p.add_argument(
        "--noise",
        choices=NOISE_PRESETS,
        help="use this sensor noise preset for every sensor (default: as configured)",
    )
    p.add_argument("--seed", type=int, default=0)
    p.add_argument(
        "--gps-strip",
        action="store_true",
        help="put the code strip a GPS reads on the walls, as a Skills field has it",
    )
    p.add_argument("--out", help="PNG file to write (needs the viz extra)")
    p.add_argument("--csv", action="store_true", help="print truth and estimates as CSV")
    p.set_defaults(func=cmd_odometry)
