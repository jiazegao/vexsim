"""``vexsim sweep``: a workspace's sweeps (app/sweeps.py) from the command line."""

from __future__ import annotations

import argparse
import threading
from pathlib import Path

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


def _named(path: str, root: Path) -> str:
    """A file given from this folder as the workspace names it (a recorded run's, by the name the
    app gives it), for the app to run its trials again; one outside it, in full."""
    from vexsim.app.runs import kept_elsewhere

    if kept_elsewhere(path) is not None:
        return path
    full = Path(path).resolve()
    return full.relative_to(root).as_posix() if full.is_relative_to(root) else str(full)


def cmd_sweep(args: argparse.Namespace) -> int:
    import json

    from pydantic import ValidationError

    from vexsim.app import results
    from vexsim.app.launch import LaunchFileError
    from vexsim.app.sweeps import (
        Sweep,
        SweepError,
        ranking_lines,
        read_sweeps,
        replay_seconds,
        run_sweep,
        summary_lines,
        trial_count,
    )

    root = Path(args.root).resolve()
    try:
        saved = read_sweeps(root)
        if args.list:
            for sweep in saved:
                logs = len(sweep.follow)
                replays = f", replaying {logs} log{'' if logs == 1 else 's'}" if logs else ""
                about = f"  {sweep.description}" if sweep.description else ""
                print(f"{sweep.name}: {trial_count(sweep)} trials{replays}{about}")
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
        # logs to replay: --follow's, as given from this folder, in place of a saved sweep's
        # own (which are the workspace's, as the saved runs' paths are)
        if args.follow:
            data["follow"] = [_named(log, root) for log in args.follow]
        follow = data.get("follow") or []
        if follow and args.max_seconds is None:  # each replay to its log's end
            data["max_seconds"] = replay_seconds(follow, data.get("max_seconds", 60.0), root)
        sweep = Sweep.model_validate(data)
        store = Path(args.out).resolve() if args.out else results.results_root(root, "sweeps")
        from vexsim.app.runspec import Cpu
        from vexsim.bridge import cpu

        asked = cpu.chosen(args)
        if asked is not None:  # (its files, given from this folder)
            files = {key: asked[key] and _named(asked[key], root) for key in ("costs", "session")}
            asked = Cpu(**{**asked, **files}).model_dump()
        elif args.cpu == "off":  # (not given, it's as the saved runs ask)
            asked = "off"
        done = run_sweep(
            {"sweep": sweep.model_dump(), "root": str(root), "results": str(store),
             "workers": args.workers, "cpu": asked, "cpu_limits": cpu.limits(args)},
            _Console(args.json),
        )  # fmt: skip
    except (SweepError, LaunchFileError, ValueError, ValidationError, OSError) as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    result = results.read_result(store, done["id"])
    if args.json:
        said = {key: result[key] for key in ("about", "summary", "ranking")}
        if "cpu" in result:
            said["cpu"] = result["cpu"]
        print(json.dumps(said, indent=1))
    else:
        print(f"\n{result['about']['title']}: {result['about']['summary']}")
        ranking = ranking_lines(result["ranking"], list(result["sweep"]["vary"]))
        for line in summary_lines(result["summary"]) + ranking:
            print(line)
        for line in cpu.summary_lines(result.get("cpu")):
            print(line)
        folder = results.result_dir(store, done["id"])
        print(f"wrote {folder} ({', '.join(['result.json', *result['files']])})")
    failed = sum(bool(trial["error"]) for trial in result["trials"])
    return EXIT_INVALID if failed else EXIT_OK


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
    from vexsim.bridge import cpu

    cpu.options(p, saved=True)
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
        "the sticks (their `follow`). In place of a saved sweep's own logs",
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
    p.add_argument(
        "--workers",
        type=int,
        help="worker processes (default: all but one core, or half of them with --cpu measure)",
    )
    p.add_argument("--out", help="keep the result in this folder, not in .vexsim/sweeps")
    p.add_argument("--json", action="store_true", help="print the summary as JSON, nothing else")
    p.set_defaults(func=cmd_sweep)
