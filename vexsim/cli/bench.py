"""``vexsim bench``."""

from __future__ import annotations

import argparse

from vexsim.cli.common import EXIT_INVALID, EXIT_OK, _print_issues


def cmd_bench(args: argparse.Namespace) -> int:
    from pathlib import Path

    from vexsim.bench.runner import run_bench
    from vexsim.bench.scenario import validate_scenario
    from vexsim.config.issues import ConfigError

    report = validate_scenario(args.scenario)
    if not report.ok:
        print(f"Scenario  {report.source}")
        _print_issues(report.issues)
        return EXIT_INVALID

    def names(text: str | None) -> list[str] | None:
        return [n.strip() for n in text.split(",") if n.strip()] if text else None

    seeds = list(range(args.first_seed, args.first_seed + args.seeds))
    step = max(1, args.seeds // 10)
    last = [0]

    def progress(done: int, total: int) -> None:
        if done == total or done - last[0] >= step * max(1, total // args.seeds):
            last[0] = done
            print(f"  {done}/{total} trials", flush=True)

    try:
        result = run_bench(
            args.scenario,
            seeds,
            localizers=names(args.localizers),
            controllers=names(args.controllers),
            workers=args.workers,
            progress=progress,
        )
    except ConfigError as exc:  # its robot or its field
        print(f"error: {exc.source} doesn't load")
        _print_issues(exc.issues)
        return EXIT_INVALID
    except ValueError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    from vexsim.bench.report import describe_assumptions, ending_notes

    print(
        f"\n{result.loaded.scenario.name}: {len(result.rows)} trials in {result.wall_time_s:.0f} s"
    )
    print(f"  assuming {describe_assumptions(result.assumes)} (not measured on a robot)")
    width = max(len(f"{e['localizer']} / {e['controller']}") for e in result.summary())
    # a turn's result is its heading, and how long it took: it has nowhere to drive to
    turn = result.loaded.scenario.task.type == "turn_to_heading"
    columns = "heading error mean/p95  time mean/p95" if turn else (
        "final error mean/p95  loc error mean/p95"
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
        print(
            f"  {label:<{width}}  {e['success_rate'] * 100:6.0f}%  "
            f"{first['mean']:7.2f} / {first['p95']:5.2f} {units[0]:<3}   "
            f"{second['mean']:6.2f} / {second['p95']:5.2f} {units[1]}"
        )
    for line in ending_notes(result.summary()):
        print(f"  note: {line}")
    out = Path(args.out or f"bench_{Path(args.scenario).stem}")
    try:
        from vexsim.bench.report import write_report

        path = write_report(result, out, worst_cases=not args.no_worst)
    except ModuleNotFoundError:
        from vexsim.bench.report import write_csv, write_settings

        out.mkdir(parents=True, exist_ok=True)
        path = write_csv(out / "trials.csv", result.rows)
        write_settings(out / "bench.json", result)
        print('note: install the viz extra for the HTML report: pip install -e ".[viz]"')
    print(f"wrote {path}")
    return EXIT_OK


def cmd_bench_compare(args: argparse.Namespace) -> int:
    import json
    from pathlib import Path

    from vexsim.bench.compare import compare, describe, read_run

    try:
        run_a = read_run(args.run_a)
        run_b = read_run(args.run_b) if args.run_b else run_a
        if args.a or args.b or args.run_b is None:
            if args.run_b is None and not (args.a and args.b):
                raise ValueError("two combinations of one run: say which with --a and --b")
            sides = [(run_a.pick(args.a), run_b.pick(args.b))]
        else:  # two runs: each combination they share, against itself
            shared = [c for c in run_a.combinations() if c in run_b.combinations()]
            if not shared:
                raise ValueError(
                    "the runs share no combination: say which to compare with --a and --b"
                )
            names = [f"{loc} / {ctrl}" for loc, ctrl in shared]
            sides = [(run_a.pick(name), run_b.pick(name)) for name in names]
        comparisons = []
        for (combo_a, rows_a), (combo_b, rows_b) in sides:
            comparisons.append(
                compare(
                    rows_a,
                    rows_b,
                    a=f"{combo_a[0]} / {combo_a[1]} ({run_a.path})",
                    b=f"{combo_b[0]} / {combo_b[1]} ({run_b.path})",
                    trades_time=args.trades_time,
                    ambient=(run_a.ambient_c, run_b.ambient_c),
                    assumes=(run_a.assumes, run_b.assumes),
                )
            )
    except (OSError, ValueError, KeyError) as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    print("\n\n".join(describe(c) for c in comparisons))
    if args.json:
        out = Path(args.json)
        out.write_text(json.dumps([c.as_dict() for c in comparisons], indent=2) + "\n")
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
    p.add_argument("scenario", help="scenario YAML file")
    p.add_argument("--seeds", type=int, default=20, help="number of seeds (default 20)")
    p.add_argument("--first-seed", type=int, default=0)
    p.add_argument("--workers", type=int, help="worker processes (default: CPU cores - 1)")
    p.add_argument("--localizers", help="comma-separated subset of the scenario's localizers")
    p.add_argument("--controllers", help="comma-separated subset of the scenario's controllers")
    p.add_argument("--out", help="output directory (default: bench_<scenario name>)")
    p.add_argument("--no-worst", action="store_true", help="skip re-running the worst cases")
    p.set_defaults(func=cmd_bench)
