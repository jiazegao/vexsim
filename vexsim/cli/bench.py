"""``vexsim bench``."""

from __future__ import annotations

import argparse

from vexsim.cli.common import EXIT_INVALID, EXIT_OK, EXIT_STOPPED, _print_issues
from vexsim.config.robot import RULES


def cmd_bench(args: argparse.Namespace) -> int:
    import math
    from pathlib import Path

    from vexsim.bench.runner import BenchError, run_bench
    from vexsim.bench.scenario import validate_scenario
    from vexsim.bridge import cpu
    from vexsim.config.issues import ConfigError

    report = validate_scenario(args.scenario)
    if not report.ok:
        print(f"Scenario  {report.source}")
        _print_issues(report.issues)
        return EXIT_INVALID

    def names(text: str | None) -> list[str] | None:
        return [n.strip() for n in text.split(",") if n.strip()] if text else None

    first = args.first_seed or 0
    seeds = list(range(first, first + (20 if args.seeds is None else args.seeds)))
    last = [0]

    def progress(done: int, total: int) -> None:
        if done == total or done - last[0] >= max(1, total // 10):
            last[0] = done
            print(f"  {done}/{total} trials", flush=True)

    try:
        robots = [int(x) for x in args.robot_seeds.split(",")] if args.robot_seeds else None
        runs = [int(x) for x in args.run_seeds.split(",")] if args.run_seeds else None
        _say_ignored(args, robots, runs, report.config)
        result = run_bench(
            args.scenario,
            seeds,
            robot_seeds=robots,
            run_seeds=runs,
            localizers=names(args.localizers),
            controllers=names(args.controllers),
            workers=args.workers,
            rules=args.rules,
            progress=progress,
            log=lambda line: print(f"  {line}", flush=True),
            isolate=True,
            cpu=cpu.config(args),
        )
    except ConfigError as exc:  # its robot or its field, or how it varies the field
        same = Path(exc.source) == Path(args.scenario).resolve()
        print(f"Scenario  {report.source}" if same else f"error: {exc.source} doesn't load")
        _print_issues(exc.issues)
        return EXIT_INVALID
    except (ValueError, OSError, BenchError) as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    except KeyboardInterrupt:
        print("stopped: nothing was written")
        return EXIT_STOPPED
    from vexsim.bench.report import (
        describe_assumptions,
        describe_told,
        ending_notes,
        rerun_notes,
    )

    print(
        f"\n{result.loaded.scenario.name}: {len(result.rows)} trials in {result.wall_time_s:.0f} s"
    )
    if result.cap_ranking():
        print(f"  {result.cap_ranking()}")
    if result.rules:
        print(
            f"  motor rules: {result.rules} ({result.total_w:g} W total, "
            f"{result.drive_w:g} W drive)"
        )
    print(f"  sensor preset: {result.sensor_preset}")
    if told := describe_told(result.assumes):
        print(f"  with {told}")
    print(f"  assuming {describe_assumptions(result.assumes)} (not measured on a robot)")
    width = max(len(f"{e['localizer']} / {e['controller']}") for e in result.summary())
    # a turn's result is its heading, and how long it took: it has nowhere to drive to
    turn = result.loaded.scenario.task.type == "turn_to_heading"
    columns = (
        "heading error mean/p95  time mean/p95"
        if turn
        else ("final error mean/p95  loc error mean/p95")
    )
    print(f"  {'localizer / controller':<{width}}  success  {columns}")
    for e in result.summary():
        label = f"{e['localizer']} / {e['controller']}"
        if turn:
            first, second = e["final_heading_error_deg"], e["completion_time_s"]
            units = ("deg", "s")
        else:
            first, second = e["final_error_in"], e["loc_error_final_in"]
            units = ("in", "in")
        rate = f"  {label:<{width}}  {e['success_rate'] * 100:6.0f}%"
        if e["crashed"] == e["trials"]:
            print(f"{rate}  every trial crashed")
            continue
        nothing = {"mean": math.nan, "p95": math.nan}  # (an estimate that isn't a number)
        first, second = first or nothing, second or nothing
        print(
            f"{rate}  {first['mean']:7.2f} / {first['p95']:5.2f} {units[0]:<3}   "
            f"{second['mean']:6.2f} / {second['p95']:5.2f} {units[1]}"
        )
    if result.robot_seeds is not None:
        from vexsim.bench.runner import robot_spread

        print("  Run-to-run sample SD (robot_spread.csv)")
        for row in robot_spread(result.rows, result.combos()):
            robot = row["robot_seed"] if row["robot_seed"] is not None else "pooled"
            key = "final_heading_error_deg_sd" if turn else "final_error_in_sd"
            value = row[key]
            spread = f"{value:.3f} {units[0]}" if value is not None else "n/a"
            print(f"    {row['localizer']} / {row['controller']}  robot {robot}  {spread}")
    for line in ending_notes(result.summary(), result.rows):
        print(f"  note: {line}")
    out = Path(args.out or f"bench_{Path(args.scenario).stem}")
    try:
        from vexsim.bench.report import write_report

        result.cpu_limits = cpu.limits(args)
        path = write_report(result, out, worst_cases=not args.no_worst)
    except ModuleNotFoundError:
        from vexsim.bench.report import write_csv, write_settings

        out.mkdir(parents=True, exist_ok=True)
        path = write_csv(out / "trials.csv", result.rows)
        write_settings(out / "bench.json", result)
        print('note: install the viz extra for the HTML report: pip install -e ".[viz]"')
    if args.cpu != "off":
        if not result.executables:
            print("No PROS controllers to profile.")
        elif not result.cpu_trials:
            print("No PROS trial ran to its end: there's no CPU to report.")
        else:
            print(*cpu.summary_lines(result.cpu_summary or result.write_cpu(out)), sep="\n")
    for line in rerun_notes(result):
        print(f"  note: {line}")
    print(f"wrote {path}")
    return EXIT_INVALID if any(row["error"] for row in result.rows) else EXIT_OK


def _say_ignored(args: argparse.Namespace, robots, runs, scenario) -> None:
    """A note, before it runs, that a grid of robots by runs has seeds of its own."""
    whose = "--robot-seeds and --run-seeds give"
    if robots is None and runs is None:
        robots, runs = scenario.robot_seeds, scenario.run_seeds
        whose = "the scenario's robot_seeds and run_seeds are"
    given = {"--seeds": args.seeds, "--first-seed": args.first_seed}
    ignored = [flag for flag, value in given.items() if value is not None]
    if robots and runs and ignored:
        print(
            f"note: {' and '.join(ignored)} ignored: {whose} a grid of robots by runs, "
            f"{len(robots)} x {len(runs)}"
        )


def cmd_bench_compare(args: argparse.Namespace) -> int:
    import json
    from pathlib import Path

    from vexsim.app.jsonsafe import finite
    from vexsim.bench.compare import compare_runs, describe, read_run, shared_combinations

    try:
        run_a = read_run(args.run_a)
        run_b = read_run(args.run_b) if args.run_b else run_a
        if args.run_b is None and not (args.a and args.b):
            raise ValueError("two combinations of one run: say which with --a and --b")
        if not (args.a or args.b) and not shared_combinations(run_a, run_b):
            raise ValueError("the runs share no combination: say which to compare with --a and --b")
        # (two runs, no combination named: each one they share, against itself)
        comparisons = compare_runs(run_a, run_b, args.a, args.b, trades_time=args.trades_time)
    except (OSError, ValueError, KeyError, TypeError) as exc:  # (a trials.csv mangled)
        print(f"error: {exc}")
        return EXIT_INVALID
    print("\n\n".join(describe(c) for c in comparisons))
    if args.json:
        out = Path(args.json)
        said = finite([c.as_dict() for c in comparisons])  # (JSON has no NaN)
        out.write_text(json.dumps(said, indent=2) + "\n", encoding="utf-8")
        print(f"wrote {out}")
    if args.fail_on_regression and any(c.regresses for c in comparisons):
        return EXIT_INVALID
    return EXIT_OK


def compare_parser() -> argparse.ArgumentParser:
    """``vexsim bench compare``'s parser (main() hands it the arguments after the two words)."""
    p = argparse.ArgumentParser(
        prog="vexsim bench compare",
        description=(
            "Compare B's trials with A's, paired by seed: each metric's mean difference with "
            "its 95%% interval and its p95's change, success with Wilson intervals and "
            "McNemar's exact p, and a verdict on whether B regresses (docs/benchmarking.md). "
            "A and B are bench output folders (or their trials.csv); with one folder, --a "
            "and --b say which of its combinations to compare."
        ),
    )
    p.add_argument("run_a", metavar="A", help="the baseline: a bench output folder or trials.csv")
    p.add_argument("run_b", metavar="B", nargs="?", help="the candidate (default: A's folder)")
    p.add_argument("--a", help='A\'s combination: "localizer / controller", or a controller')
    p.add_argument("--b", help="B's combination, the same way")
    p.add_argument(
        "--trades-time",
        action="store_true",
        help="B trades completion time for accuracy: don't hold its time to A's",
    )
    p.add_argument("--json", help="also write the comparisons to this JSON file")
    p.add_argument(
        "--fail-on-regression",
        action="store_true",
        help="exit with code 1 when B regresses on A",
    )
    p.set_defaults(func=cmd_bench_compare)
    return p


def add_bench(sub) -> None:
    """The parser's commands: bench (and bench compare, which main() hands to its own parser)."""
    p = sub.add_parser(
        "bench",
        help="Monte-Carlo comparison of localizers and controllers on a scenario",
        description=(
            "Run every seed x localizer x controller of a scenario in parallel, then write "
            "trials.csv, summary.csv, bench.json, worst-case telemetry and a self-contained "
            "report.html. `vexsim bench compare A B` compares two runs, paired by seed "
            "(vexsim bench compare --help)."
        ),
    )
    from vexsim.bridge import cpu

    cpu.options(p)
    p.add_argument("scenario", help="scenario YAML file")
    p.add_argument("--rules", choices=RULES, help="override the scenario or robot motor rules")
    p.add_argument(
        "--seeds",
        type=int,
        help="number of seeds (default 20). Ignored for a grid: a scenario with robot_seeds and "
        "run_seeds, or the two options below",
    )
    p.add_argument(
        "--robot-seeds", help="comma-separated static robot seeds, paired with --run-seeds"
    )
    p.add_argument("--run-seeds", help="comma-separated run seeds, crossed with every robot seed")
    p.add_argument("--first-seed", type=int, help="the first of them (default 0)")
    p.add_argument(
        "--workers",
        type=int,
        help="worker processes (default: CPU cores - 1, or half of them with --cpu measure)",
    )
    p.add_argument("--localizers", help="comma-separated subset of the scenario's localizers")
    p.add_argument("--controllers", help="comma-separated subset of the scenario's controllers")
    p.add_argument("--out", help="output directory (default: bench_<scenario name>)")
    p.add_argument("--no-worst", action="store_true", help="skip re-running the worst cases")
    p.set_defaults(func=cmd_bench)
