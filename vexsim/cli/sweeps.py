"""``vexsim sweep``: a workspace's sweeps (app/sweeps.py) from the command line."""

from __future__ import annotations

import argparse
import threading

from vexsim.cli.common import EXIT_INVALID, EXIT_OK


class _Console:
    """What a sweep's job reports to, on a terminal (app/jobs.py's ``Report``)."""

    def __init__(self, quiet: bool):
        self.quiet = quiet
        self.stopping = threading.Event()
        self._last = 0

    def __call__(self, line: str) -> None:
        if not self.quiet:
            print(line, flush=True)

    def progress(self, done: int, total: int) -> None:
        if self.quiet or not done:
            return
        if done == total or done - self._last >= max(1, total // 10):
            self._last = done
            print(f"  {done}/{total} trials", flush=True)

    def item(self, data: dict) -> None:
        pass


def _vary(items: list[str] | None) -> dict[str, list[str]]:
    vary: dict[str, list[str]] = {}
    for item in items or []:
        key, sep, values = item.partition("=")
        if not sep or not key or not values:
            raise ValueError(f"--vary takes NAME=value,value,... (got {item!r})")
        vary[key] = [value for value in values.split(",") if value != ""]
    return vary


def cmd_sweep(args: argparse.Namespace) -> int:
    import json
    from pathlib import Path

    from pydantic import ValidationError

    from vexsim.app import results
    from vexsim.app.launch import LaunchFileError
    from vexsim.app.sweeps import (
        Sweep,
        SweepError,
        ranking_lines,
        read_sweeps,
        run_sweep,
        summary_lines,
    )

    root = Path(args.root).resolve()
    try:
        saved = read_sweeps(root)
        if args.list:
            for sweep in saved:
                trials = len(sweep.runs) * sweep.seeds
                for values in sweep.vary.values():
                    trials *= len(values)
                about = f"  {sweep.description}" if sweep.description else ""
                print(f"{sweep.name}: {trials} trials{about}")
            if not saved:
                print(f"{root} has no sweeps (.vexsim/sweeps.yaml)")
            return EXIT_OK
        if args.runs:
            data: dict = {"name": args.name or "sweep", "runs": args.runs, "vary": _vary(args.vary)}
        elif args.name:
            found = next((sweep for sweep in saved if sweep.name == args.name), None)
            if found is None:
                names = ", ".join(repr(sweep.name) for sweep in saved) or "none"
                print(f"error: {root} has no sweep named {args.name!r} (it has: {names})")
                return EXIT_INVALID
            data = found.model_dump()
            if args.vary:
                data["vary"] = {**data["vary"], **_vary(args.vary)}
        else:
            print("error: name a saved sweep (vexsim sweep --list), or give --runs")
            return EXIT_INVALID
        for key, value in (
            ("seeds", args.seeds), ("first_seed", args.first_seed),
            ("max_seconds", args.max_seconds), ("placement_sd", args.placement),
        ):  # fmt: skip
            if value is not None:
                data[key] = value
        # logs to replay: as given, from this folder (the saved runs' paths are the root's)
        follow = [str(Path(log).resolve()) for log in args.follow or []]
        if follow and args.max_seconds is None:
            data["max_seconds"] = replay_seconds(follow, data.get("max_seconds", 60.0))
        sweep = Sweep.model_validate(data)
        store = Path(args.out).resolve() if args.out else results.results_root(root, "sweeps")
        done = run_sweep(
            {"sweep": sweep.model_dump(), "root": str(root), "results": str(store),
             "workers": args.workers, "follow": follow},
            _Console(args.json),
        )  # fmt: skip
    except (SweepError, LaunchFileError, ValueError, ValidationError) as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    result = results.read_result(store, done["id"])
    if args.json:
        said = {key: result[key] for key in ("about", "summary", "ranking")}
        print(json.dumps(said, indent=1))
    else:
        print(f"\n{result['about']['title']}: {result['about']['summary']}")
        ranking = ranking_lines(result["ranking"], list(result["sweep"]["vary"]))
        for line in summary_lines(result["summary"]) + ranking:
            print(line)
        folder = results.result_dir(store, done["id"])
        print(f"wrote {folder} (result.json, trials.csv, steps.csv)")
    failed = sum(bool(trial["error"]) for trial in result["trials"])
    return EXIT_INVALID if failed else EXIT_OK


def replay_seconds(logs: list[str], at_least: float = 60.0) -> float:
    """A trial's time limit for replays of ``logs``: whole seconds, enough for the longest of
    them and what comes before it (initialize), and ``at_least``. A log that doesn't read
    counts for nothing here (the sweep says so itself)."""
    import math

    from vexsim.app.runspec import RunError, logged_path

    longest = 0.0
    for log in logs:
        try:
            times, _ = logged_path(log)
        except (RunError, OSError, ValueError):
            continue
        longest = max(longest, times[-1] - times[0] if len(times) else 0.0)
    return float(min(max(at_least, math.ceil(longest + 10.0)), 3600))


def _placement(text: str) -> tuple[float, float, float]:
    try:
        x, y, heading = (float(value) for value in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(
            "--placement takes X,Y,HEADING: standard deviations in inches and degrees"
        ) from None
    return (x, y, heading)


def add_sweeps(sub) -> None:
    """The parser's commands: sweep."""
    p = sub.add_parser(
        "sweep",
        help="run saved runs many times over (seeds, settings) and sum up how they went",
        description=(
            "Run a sweep: saved runs (the folder's .vexsim/launch.yaml), each once per "
            "variation of the environment variables its program reads and per seed, the robot "
            "put down a little off its start each time. It says how long the autonomous "
            "period took, whether the robot ended it clear of the perimeter, how far the "
            "code's position was from the truth, and, for a route or for code that reports "
            "its motions (vexsim::motion_started), how each step ended against where the "
            "robot really was. The result is kept with the app's (the Sweeps page lists it)."
        ),
    )
    p.add_argument("name", nargs="?", help="a saved sweep (.vexsim/sweeps.yaml); --list shows them")
    p.add_argument("--root", default=".", help="the workspace folder (default: this one)")
    p.add_argument("--list", action="store_true", help="list the folder's saved sweeps")
    p.add_argument(
        "--runs",
        nargs="+",
        metavar="RUN",
        help="a sweep that isn't saved: these saved runs (then NAME only names its result)",
    )
    p.add_argument(
        "--vary",
        action="append",
        metavar="NAME=V1,V2",
        help="an environment variable and the values to run with; repeatable (every "
        "combination runs). Added to a saved sweep's own",
    )
    p.add_argument(
        "--follow",
        nargs="+",
        metavar="LOG",
        help="replay these logs (a real robot's MCL logs, or vexsim's robot logs): each run "
        "once per log, following it through the program's driver control from where the log "
        "starts, as `vexsim run --follow` does; the runs say how the program drives from "
        "the sticks (their `follow`)",
    )
    p.add_argument("--seeds", type=int, help="how many seeds (a saved sweep's own, else 3)")
    p.add_argument("--first-seed", type=int, help="the first seed (default 0)")
    p.add_argument(
        "--placement",
        type=_placement,
        metavar="X,Y,HEADING",
        help="how far off its start a hand puts the robot: standard deviations (in, in, deg)",
    )
    p.add_argument("--max-seconds", type=float, help="a trial's time limit (default 60)")
    p.add_argument("--workers", type=int, help="worker processes (default: all but one core)")
    p.add_argument("--out", help="keep the result in this folder, not in .vexsim/sweeps")
    p.add_argument("--json", action="store_true", help="print the summary as JSON, nothing else")
    p.set_defaults(func=cmd_sweep)
