"""The Bench page: a scenario described before it runs, ``vexsim bench`` as a job, the
benchmarks run at a terminal, and ``vexsim bench compare``.

A benchmark's result goes to the workspace's .vexsim/bench/<id>/ (see results.py): what
the page shows in result.json, beside the files ``vexsim bench`` writes (trials.csv,
bench.json, each combination's worst trial as a telemetry log, and with matplotlib,
summary.csv, charts and report.html). A folder of the workspace's that ``vexsim bench --out``
wrote (trials.csv and bench.json) is read as the page shows a saved one (``bench_folders``,
``read_bench_folder``).
"""

from __future__ import annotations

import html
import importlib.util
import json
import math
import os
import re
import shutil
from pathlib import Path
from typing import TYPE_CHECKING

from vexsim.app.workspace import MAX_DEPTH, PROJECT_DIRS, SKIP_DIRS, Workspace

if TYPE_CHECKING:
    from vexsim.app.jobs import Report
    from vexsim.bench.compare import Run


class ScenarioProblem(ValueError):
    """A scenario that doesn't load; ``issues`` as ``vexsim bench`` prints them."""

    def __init__(self, message: str, issues: list):
        super().__init__(message)
        self.issues = issues


def describe_scenario(path: Path, root: Path) -> dict:
    """What the page shows about a scenario before it runs (raises ScenarioProblem when it,
    its robot or its field doesn't load, or it can't vary the field as it asks)."""
    from vexsim.bench.placement import placement_problems
    from vexsim.bench.report import describe_disturbance, describe_task
    from vexsim.bench.scenario import (
        CONTROLLER_KINDS,
        NATIVE_KINDS,
        LoadedScenario,
        validate_scenario,
    )
    from vexsim.bench.trial import available_localizers
    from vexsim.config.loader import validate_field, validate_robot

    workspace = Workspace(root)

    def named(config: Path) -> str:
        try:
            return workspace.relative(config)
        except ValueError:  # on another drive (Windows): no path leads there from the workspace
            return config.as_posix()

    checked = validate_scenario(path)
    if not checked.ok or checked.config is None:
        raise ScenarioProblem(f"{workspace.relative(path)}: invalid scenario", checked.issues)
    loaded = LoadedScenario(checked.config, path.resolve().parent)
    s = loaded.scenario
    robot = validate_robot(loaded.path(s.robot), rules=s.rules)
    if not robot.ok or robot.config is None:
        message = f"{named(loaded.path(s.robot))}: invalid robot config"
        raise ScenarioProblem(message, robot.issues)
    field = validate_field(loaded.path(s.field)) if s.field else None
    if field is not None and not field.ok:  # each trial loads it: none would run
        message = f"{named(loaded.path(s.field))}: invalid field config"
        raise ScenarioProblem(message, field.issues)
    problems = placement_problems(field.config if field else None, s.randomize)
    if any(problem.severity == "error" for problem in problems):
        raise ScenarioProblem(f"{workspace.relative(path)}: invalid scenario", problems)
    default_kind = CONTROLLER_KINDS[s.task.type][0]
    return {
        "name": s.name,
        "description": s.description,
        "path": workspace.relative(path),
        "robot": named(loaded.path(s.robot)),
        "field": named(loaded.path(s.field)) if s.field else None,
        "task": html.unescape(describe_task(s.task)),
        "tolerance_in": getattr(s.task, "tolerance_in", None),
        "time_limit_s": s.time_limit_s,
        "noise": s.noise,
        "rules": robot.config.rules,
        "disturbances": [html.unescape(describe_disturbance(d)) for d in s.disturbances],
        "randomized": describe_randomized(s, field.config.placement_tolerance_in if field else 0),
        "robot_seeds": s.robot_seeds,
        "run_seeds": s.run_seeds,
        "localizers": available_localizers(loaded, robot.config),
        "controllers": [
            {
                "name": c.name,
                "kind": c.kind or default_kind,
                "project": c.project,
                "native": (c.kind or default_kind) in NATIVE_KINDS,
                "options": dict(c.options),
            }
            for c in loaded.controllers
        ],
    }


def describe_randomized(s, tolerance: float = 0) -> list[str]:
    """What each seed of a scenario changes (its ``randomize``), in words."""
    r = s.randomize
    out = r.describe_placement(tolerance)
    if r.field_xy_in:
        per = "robot" if r.fix_field_offsets else "run"
        out.append(f"element placement per {per} (standard deviation {r.field_xy_in:g} in)")
    if r.start_xy_in or r.start_heading_deg:
        out.append(
            f"where the robot really starts: off by {r.start_xy_in:g} in and "
            f"{r.start_heading_deg:g}° (standard deviations)"
        )
    if r.battery_soc:
        low, high = r.battery_soc
        out.append(f"battery charge {low:.0%} to {high:.0%}")
    for key, (low, high) in r.params.items():
        out.append(f"{key} {low:g} to {high:g}")
    return out


def run_benchmark(params: dict, report: Report) -> dict:
    """``vexsim bench`` for the page: progress per trial, then the report. Params:
    ``scenario`` (a file), ``root`` (the workspace), ``results`` (where results go),
    ``seeds``, ``first_seed``, ``workers``, ``localizers``, ``controllers``, ``worst_cases``,
    ``cpu`` (a ``runspec.Cpu``'s data) and ``cpu_limits``."""
    from vexsim.app import results
    from vexsim.app.runspec import Cpu
    from vexsim.bench.report import (
        rerun_notes,
        worst_case_name,
        write_csv,
        write_report,
        write_settings,
        write_worst_cases,
    )
    from vexsim.bench.runner import SUMMARY_METRICS, robot_spread, run_bench

    root = Path(params["root"])
    path = Path(params["scenario"])
    scenario = describe_scenario(path, root)
    first, count = int(params.get("first_seed", 0)), int(params.get("seeds", 20))
    asked = Cpu.model_validate(params["cpu"]) if params.get("cpu") else None
    store = Path(params["results"])
    result_id, folder = results.new_result(store)
    try:
        if scenario.get("robot_seeds"):
            count = len(scenario["robot_seeds"]) * len(scenario["run_seeds"])
        report(f"Running {scenario['name']} with {count} seed{'s' if count != 1 else ''}")
        bench = run_bench(
            path,
            list(range(first, first + count)),
            localizers=params.get("localizers") or None,
            controllers=params.get("controllers") or None,
            workers=params.get("workers") or None,
            progress=report.progress,
            log=report,
            isolate=True,
            cpu=asked and asked.resolved(root).request(),
        )
        bench.cpu_limits.update(params.get("cpu_limits") or {})
        if bench.robot_seeds is not None:
            first, count = 0, len(bench.seeds)
            params = dict(params, robot_seeds=bench.robot_seeds, run_seeds=bench.run_seeds)
        report(f"{len(bench.rows)} trials in {bench.wall_time_s:.1f} s on {bench.workers} workers")
        worst_cases = params.get("worst_cases", True)
        if worst_cases:
            report("Re-running the worst trial of each combination with full telemetry")
        has_charts = importlib.util.find_spec("matplotlib") is not None
        if has_charts:
            write_report(bench, folder, worst_cases=worst_cases)
        else:  # (as vexsim bench writes it: bench.json too, for vexsim bench compare)
            bench.write_cpu(folder)
            write_csv(folder / "trials.csv", bench.rows)
            if bench.robot_seeds is not None:
                write_csv(folder / "robot_spread.csv", robot_spread(bench.rows, bench.combos()))
            write_settings(folder / BENCH_FILE, bench)
            if worst_cases:
                write_worst_cases(bench, folder)
            report('The HTML report needs matplotlib: pip install -e ".[viz]"')
        for line in rerun_notes(bench):
            report(line)
        combos = bench.combos()
        worst = [
            {
                "localizer": loc,
                "controller": ctrl,
                "seed": row["seed"],
                "file": worst_case_name(loc, ctrl),
            }
            for loc, ctrl in combos
            if (row := bench.worst(loc, ctrl)) and (loc, ctrl) not in bench.rerun_errors
        ]
        files = _files(folder)
        trials = len(bench.rows)
        about = results.write_result(
            folder,
            "bench",
            scenario["name"],
            f"{_count(len(bench.localizers), 'localizer')} x "
            f"{_count(len(bench.controllers), 'controller')} x {_count(count, 'seed')}: "
            f"{trials} trials{_crashed(bench.rows)} in {bench.wall_time_s:.0f} s",
            {
                "scenario": scenario,
                "first_seed": first,
                "seeds": count,
                "workers": bench.workers,
                "wall_time_s": bench.wall_time_s,
                "metrics": [{"key": k, "label": label} for k, label in SUMMARY_METRICS],
                "combos": [{"localizer": loc, "controller": ctrl} for loc, ctrl in combos],
                **({"cpu": bench.cpu_summary} if bench.cpu_summary else {}),
                "summary": _summary(bench.summary()),
                "robot_spread": robot_spread(bench.rows, combos),
                "rows": bench.rows,
                "worst": worst if worst_cases else [],
                "report": "report.html" if has_charts else None,
                "files": files,
                "command": _command(
                    scenario["path"], first, count, {**params, "rules": bench.rules}
                ),
                # what its trials assumed of what nobody has measured (motor.zero_voltage, ...)
                "rules": bench.rules,
                "assumes": bench.assumes,
                "notes": bench.notes,
                "cap_ranking": bench.cap_ranking(),
                "ambient_c": bench.ambient_c,
            },
        )
    except BaseException:
        shutil.rmtree(folder, ignore_errors=True)
        raise
    results.prune(store)
    return {"id": about["id"]}


def _summary(summary: list[dict]) -> list[dict]:
    """``runner.summarize``'s entries as the page has them (a ``BenchSummary`` each)."""
    from vexsim.bench.runner import SUMMARY_METRICS

    return [
        {
            **{
                k: e[k]
                for k in ("localizer", "controller", "trials", "timeouts", "gave_up", "crashed")
            },
            **{
                k: e[k]
                for k in (
                    "moving",
                    "lost",
                    "touching",
                    "reported",
                    "line_crossed",
                    "line_checked",
                    "awp_checked",
                    "awp_perimeter_clear",
                    "toggle_contact",
                    "loader_contact",
                )
            },
            "success_rate": e["success_rate"],
            "stats": {key: e[key] for key, _ in SUMMARY_METRICS},
        }
        for e in summary
    ]


def _files(folder: Path) -> list[str]:
    """A benchmark's files to offer: its CSVs, report.html and bench.json."""
    offered = (".csv", ".html", ".json")
    return sorted(
        p.name
        for p in folder.iterdir()
        if p.suffix in offered and p.name != "result.json" and _own(folder, p.name)
    )


def _own(folder: Path, name: str) -> bool:
    """Whether a folder holds a file of that name itself, not a link to a file elsewhere: a
    benchmark's files are its folder's, and the page reads nothing outside the workspace."""
    path = folder / name
    return path.is_file() and path.resolve().parent == folder.resolve()


# each of the command's CPU limits: its option, its name here, and what it is unless it's given
CPU_LIMITS = (
    ("--cpu-budget", "budget", 60),
    ("--cpu-epsilon", "epsilon", 0.1),
    ("--cpu-control-ms", "control_ms", 2),
)


def _command(scenario: str, first: int, count: int, params: dict) -> str:
    from vexsim.app.runspec import Cpu, quote_arg

    args = ["vexsim", "bench", scenario, "--seeds", str(count)]
    if params.get("robot_seeds"):
        args = [
            "vexsim",
            "bench",
            scenario,
            "--robot-seeds",
            ",".join(map(str, params["robot_seeds"])),
            "--run-seeds",
            ",".join(map(str, params["run_seeds"])),
        ]
    elif first:
        args += ["--first-seed", str(first)]
    if params.get("rules") in ("override", "pinnacle"):
        args += ["--rules", params["rules"]]
    for flag in ("localizers", "controllers"):
        if params.get(flag):
            args += [f"--{flag}", ",".join(params[flag])]
    if params.get("cpu"):
        args += Cpu.model_validate(params["cpu"]).to_args()
        limits = params.get("cpu_limits") or {}
        for flag, key, usual in CPU_LIMITS:
            if limits.get(key, usual) != usual:
                args += [flag, f"{limits[key]:.10g}"]
    if not params.get("worst_cases", True):
        args.append("--no-worst")
    if params.get("out"):
        args += ["--out", params["out"]]
    return " ".join(quote_arg(a) for a in args)


def _crashed(rows: list[dict]) -> str:
    """How many of a benchmark's trials stopped with an error, for its summary line."""
    n = sum(bool(row.get("error")) for row in rows)
    return f" ({n} crashed)" if n else ""


def _count(n: int, noun: str) -> str:
    return f"{n} {noun}{'' if n == 1 else 's'}"


# --- benchmarks run at a terminal ---------------------------------------------------------

TRIALS_FILE = "trials.csv"
BENCH_FILE = "bench.json"  # how its trials were run (bench.report.write_settings)
_TEXT = {"localizer", "controller", "reported", "contacts", "field_placement", "error"}
_WHOLE = re.compile(r"^-?\d+$")


def is_bench_folder(folder: Path) -> bool:
    """Whether a folder holds a benchmark that ``vexsim bench`` wrote: its trials.csv and
    bench.json, its own, not links to files elsewhere (a result of the app's holds its
    result.json too)."""
    return _own(folder, TRIALS_FILE) and _own(folder, BENCH_FILE)


def _settings(folder: Path) -> dict | None:
    try:
        settings = json.loads((folder / BENCH_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return settings if isinstance(settings, dict) else None


def bench_folders(root: Path) -> list[dict]:
    """The workspace's folders that hold a benchmark run at a terminal (``vexsim bench
    --out``, or one kept in the repository), newest first: a ``BenchFolder`` each. Looked
    for as the workspace's scan looks (not in hidden folders, nor a PROS project's own)."""
    workspace = Workspace(root)
    found = []
    for folder, dirs, files in os.walk(workspace.root):
        here = Path(folder)
        depth = len(here.relative_to(workspace.root).parts)
        if "project.pros" in files:
            if depth > 0:
                dirs[:] = []
                continue
            dirs[:] = [d for d in dirs if d not in PROJECT_DIRS]
        dirs[:] = sorted(
            d for d in dirs if not d.startswith(".") and d not in SKIP_DIRS and depth < MAX_DEPTH
        )
        if TRIALS_FILE not in files or BENCH_FILE not in files or "result.json" in files:
            continue
        settings = _settings(here) if is_bench_folder(here) else None
        if settings is None or "vexsim-bench" not in settings:
            continue
        counted = [  # (as vexsim bench lists them: one edited by hand may not, and says less)
            _count(len(value), noun)
            for value, noun in (
                (settings.get("combinations"), "combination"),
                (settings.get("seeds"), "seed"),
            )
            if isinstance(value, list)
        ]
        summary = " x ".join(counted) or "a benchmark"
        wall = settings.get("wall_time_s")
        if isinstance(wall, int | float) and math.isfinite(wall):
            summary += f" in {wall:.0f} s"
        found.append(
            {
                "path": workspace.relative(here),
                "title": str(settings.get("scenario") or here.name),
                "created": (here / TRIALS_FILE).stat().st_mtime,
                "summary": summary,
            }
        )
    return sorted(found, key=lambda f: f["created"], reverse=True)


def _cell(column: str, text: str | None):
    """A cell of trials.csv as its trial's row had it (``report.write_csv`` wrote it as
    text): a word, a flag, a whole number or a number (NaN where there was none)."""
    if column in _TEXT:
        return text or ""
    if text is None or text == "":
        return None
    if text in ("True", "False"):
        return text == "True"
    if _WHOLE.match(text):
        return int(text)
    try:
        return float(text)
    except ValueError:
        return text


def read_bench_folder(folder: Path, root: Path) -> dict:
    """A benchmark run at a terminal, read from its folder as the page shows a saved one (a
    ``BenchResult``, with ``folder``): its trials, summed up as ``vexsim bench`` sums them;
    its scenario, if the workspace has it where bench.json says; its worst cases and
    report, where it has them. Raises ValueError for a folder that isn't a benchmark's."""
    from vexsim.bench.compare import read_run
    from vexsim.bench.report import worst_case_name
    from vexsim.bench.runner import SUMMARY_METRICS, robot_spread, summarize, worst_of
    from vexsim.bench.trial import ROBOT_CODE

    workspace = Workspace(root)
    where = workspace.relative(folder)
    if not is_bench_folder(folder):
        raise ValueError(f"{where} isn't a benchmark's folder: it has no trials.csv and bench.json")
    run = read_run(folder, where)
    rows = [  # (a row longer than the header has its extra cells under None: left out)
        {column: _cell(column, text) for column, text in row.items() if column is not None}
        for row in run.rows
    ]
    if not all("localizer" in row and "controller" in row for row in rows):
        raise ValueError(f"{where}/trials.csv isn't a benchmark's: it has no localizer column")
    for row in rows:  # (trials.csv from before a metric was measured)
        for key, _ in SUMMARY_METRICS:
            row.setdefault(key, None)
    combos = run.combinations()
    seeds = sorted({row["seed"] for row in rows})
    first, count = (seeds[0] if seeds else 0), len(seeds)
    settings = run.settings
    if settings.get("robot_seeds"):
        first = 0
    scenario = _scenario_of(run, workspace)
    worst = []
    for loc, ctrl in combos:
        name = worst_case_name(loc, ctrl)
        if _own(folder, name):
            mine = [r for r in rows if r["localizer"] == loc and r["controller"] == ctrl]
            found = worst_of(mine)
            if found:
                worst.append(
                    {"localizer": loc, "controller": ctrl, "seed": found["seed"], "file": name}
                )
    localizers = list(dict.fromkeys(loc for loc, _ in combos if loc != ROBOT_CODE))
    controllers = list(dict.fromkeys(ctrl for _, ctrl in combos))
    every = scenario["controllers"] and scenario["localizers"]  # (the scenario was read)
    params = {
        "localizers": localizers
        if every and set(localizers) < set(scenario["localizers"])
        else None,
        "controllers": controllers
        if every and set(controllers) < {c["name"] for c in scenario["controllers"]}
        else None,
        "worst_cases": bool(worst),
        "out": where,
    }
    wall = settings.get("wall_time_s")
    wall = float(wall) if isinstance(wall, int | float) and math.isfinite(wall) else 0.0
    parts = [_count(len(localizers), "localizer")] if localizers else []
    parts += [_count(len(controllers), "controller"), _count(count, "seed")]
    summary = " x ".join(parts) + f": {len(rows)} trials{_crashed(rows)}"
    summary += f" in {wall:.0f} s" if wall else ""
    ambient = settings.get("ambient_c")
    return {
        "about": {
            "id": where,
            "kind": "bench",
            "title": str(settings.get("scenario") or scenario["name"]),
            "created": (folder / TRIALS_FILE).stat().st_mtime,
            "summary": summary,
        },
        "scenario": scenario,
        "first_seed": first,
        "seeds": count,
        "workers": int(settings.get("workers") or 1),
        "wall_time_s": wall,
        "metrics": [{"key": k, "label": label} for k, label in SUMMARY_METRICS],
        "combos": [{"localizer": loc, "controller": ctrl} for loc, ctrl in combos],
        "summary": _summary(summarize(rows, combos)),
        "robot_spread": robot_spread(rows, combos),
        "rows": rows,
        "worst": worst,
        "report": "report.html" if _own(folder, "report.html") else None,
        "files": _files(folder),
        "command": _command(scenario["path"] or "SCENARIO", first, count, {**settings, **params}),
        "rules": settings.get("rules"),
        "assumes": run.assumes,
        "notes": [str(note) for note in settings.get("notes") or []],
        "cap_ranking": str(settings.get("cap_ranking") or ""),
        "ambient_c": float(ambient) if isinstance(ambient, int | float) else None,
        "folder": where,
    }


def _scenario_of(run: Run, workspace: Workspace) -> dict:
    """The scenario a benchmark ran, described (``describe_scenario``), where bench.json
    names one the workspace has (its path as the command was given it, from the folder
    the command ran in: the workspace's, mostly); else what bench.json and the trials say."""
    from vexsim.bench.report import describe_task

    settings, task = run.settings, run.task
    named = settings.get("scenario_path")
    if isinstance(named, str) and named:
        try:
            path = workspace.path(named)
            if path.is_file():
                return describe_scenario(path, workspace.root)
        except (ValueError, OSError):  # (a ScenarioProblem too: as it is now, it doesn't load)
            pass
    return {
        "name": str(settings.get("scenario") or ""),
        "description": "",
        "path": named if isinstance(named, str) else "",
        "robot": "",
        "field": None,
        # "": bench.json doesn't say (the page shows the final error of a position, then)
        "task": html.unescape(describe_task(task)) if task else "",
        "tolerance_in": getattr(task, "tolerance_in", None),
        "time_limit_s": 0.0,
        "noise": None,
        "disturbances": [],
        "randomized": [],
        "localizers": [],
        "controllers": [],
    }


def compare_benchmarks(
    a: tuple[Path, str],
    b: tuple[Path, str] | None,
    a_combination: str | None = None,
    b_combination: str | None = None,
    trades_time: bool = False,
) -> list[dict]:
    """``vexsim bench compare`` for the page: each side a benchmark's folder and what to call
    it; ``b`` None: A's (two of its combinations, both named). The comparisons as
    ``Comparison.as_dict`` has them. Raises ValueError (KeyError: a column missing)."""
    from vexsim.bench.compare import compare_runs, read_run

    run_a = read_run(*a)
    run_b = read_run(*b) if b else run_a
    if b is None and not (a_combination and b_combination):
        raise ValueError("two combinations of one benchmark: pick A's and B's")
    comparisons = compare_runs(
        run_a, run_b, a_combination or None, b_combination or None, trades_time=trades_time
    )
    return [c.as_dict() for c in comparisons]
