"""Sweeps: saved runs run many times over, and measured. The workspace's
``.vexsim/sweeps.yaml`` keeps them.

A sweep runs each of its saved runs (from .vexsim/launch.yaml) once per variation (values
of environment variables the robot code reads) and seed, with the robot put down a little
off its start as a hand would, headless and in parallel. It measures how far the robot
code's pose was from the truth while the program ran, and how the routine went: each of
its steps (a route's, or the motions the robot code reports: runtime/motions.py) against
where the robot really was, how long the autonomous period took, and whether the robot
ended it clear of the field's perimeter. ``summarize`` sums each run and variation up over
its seeds. Team 1239E's six-bar program's localization against odometry alone is one::

    version: 1
    sweeps:
      - name: "1239E six-bar on FBLib: RCL + MCL vs odometry"
        runs: ["1239E six-bar on FBLib: L_5P", "1239E six-bar on FBLib: Skills", ...]
        vary: {FBLIB_TRACKING: [rcl+mcl, odom]}
        seeds: 6
        placement_sd: [0.5, 0.5, 1]
        max_seconds: 75

Placement errors are drawn from numpy's ``default_rng([seed, 1239])``, so a seed puts the
robot down the same way for every run and variation. A sweep's result goes to the
workspace's .vexsim/sweeps/<id>/ (see results.py): every trial's numbers, its steps and its
error over time in result.json, with the summary; and trials.csv and steps.csv.

A sweep can replay logs (``follow``: a real robot's MCL logs, or vexsim's robot logs, by their
paths in the workspace): then each of its runs runs once per log, following it (``replays``),
named for both (two logs of one file name with as much of their folders as tells them apart)::

      - name: "Sensor lag on the left logs"
        runs: ["Replay an MCL log"]
        follow: [logs/mcl_log1.1239e, logs/mcl_log2.1239e]
        vary: {FBLIB_MCL_SENSOR_LAG_MS: [0, 20, 40]}
"""

from __future__ import annotations

import csv
import itertools
import math
import os
import shutil
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from pathlib import Path
from typing import TYPE_CHECKING, Annotated, Any

import numpy as np
import yaml
from pydantic import BaseModel, BeforeValidator, ConfigDict, Field, ValidationError

from vexsim.app.launch import Inline, change_in_place, dump_yaml, read_configurations
from vexsim.app.runspec import Cpu, RunSpec
from vexsim.config.yaml_io import parse_yaml
from vexsim.runtime.motions import AUTONOMOUS_S, LOST_IN, TOUCHING_IN
from vexsim.runtime.recorder import ACTIVE_PHASES

if TYPE_CHECKING:
    from vexsim.app.jobs import Report
    from vexsim.app.launch import RunConfiguration

SWEEPS_FILE = ".vexsim/sweeps.yaml"
VERSION = 1
HEADER = """\
# Sweeps for `vexsim ui`: each runs saved runs (.vexsim/launch.yaml) once per variation of
# their environment variables and per seed, puts the robot down a little off its start
# (placement_sd: x, y in inches, heading in degrees), and measures how far the robot
# code's pose is from the truth. The app rewrites this file when you save from it
# (comments here aren't kept).
"""
PLACEMENT_STREAM = 1239  # the random stream of placement errors (1239E's evaluation script's)
TRACE_STEP_MS = 100  # the error over time, every this often
MAX_TRIALS = 5000
TRY_SECONDS = 120.0  # how long a seed of the maker's has, as its one simulated run
NO_OUTCOME: dict[str, Any] = {"steps": [], "autonomous": None}


def _text(value: Any) -> Any:
    """Values YAML reads as numbers or booleans, as the text a program reads from its
    environment."""
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value) if isinstance(value, int | float) else value


EnvName = Annotated[str, Field(pattern=r"^[A-Za-z_][A-Za-z0-9_]*$")]
EnvValue = Annotated[str, BeforeValidator(_text)]
NonNegative = Annotated[float, Field(ge=0, allow_inf_nan=False)]


class Sweep(BaseModel):
    """A sweep, as .vexsim/sweeps.yaml keeps it."""

    model_config = ConfigDict(extra="forbid")

    name: Annotated[str, Field(min_length=1, max_length=80)]
    description: str = ""
    runs: Annotated[list[str], Field(min_length=1)]  # saved runs' names
    # logs to replay, each run once per log (``replays``): their paths, from the workspace
    follow: list[Annotated[str, Field(min_length=1)]] = Field(default_factory=list)
    vary: dict[EnvName, Annotated[list[EnvValue], Field(min_length=1)]] = Field(
        default_factory=dict
    )
    seeds: Annotated[int, Field(ge=1, le=1000)] = 3
    first_seed: Annotated[int, Field(ge=0)] = 0
    placement_sd: tuple[NonNegative, NonNegative, NonNegative] = (0.0, 0.0, 0.0)
    max_seconds: Annotated[float, Field(gt=0, le=3600)] = 60.0


class SweepError(ValueError):
    """A sweep that can't run as it is, or a sweeps file that can't be used."""


# --- the file ---------------------------------------------------------------------------------


def read_sweeps(root: Path) -> list[Sweep]:
    """The workspace's sweeps (none without a file); raises SweepError when the file is
    there but broken."""
    path = Path(root) / SWEEPS_FILE
    if not path.is_file():
        return []
    try:
        return _parsed(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
        raise SweepError(f"{SWEEPS_FILE}: {exc}") from None


def _parsed(text: str) -> list[Sweep]:
    data = parse_yaml(text)
    if data is None:
        return []
    if not isinstance(data, dict) or not isinstance(data.get("sweeps", []), list):
        raise SweepError(f"{SWEEPS_FILE}: expected a list under 'sweeps'")
    sweeps = []
    for i, item in enumerate(data.get("sweeps") or []):
        try:
            sweeps.append(Sweep.model_validate(item))
        except ValidationError as exc:
            error = exc.errors()[0]
            where = ".".join(str(part) for part in error["loc"])
            name = item.get("name") if isinstance(item, dict) else None
            label = f"sweep {i + 1}" + (f" ({name})" if name else "")
            raise SweepError(
                f"{SWEEPS_FILE}: {label}: {where + ': ' if where else ''}{error['msg']}"
            ) from None
    _check_names(sweeps)
    return sweeps


def change_routines(root: Path, changes: Sequence[tuple[str, Mapping[str, str]]]) -> None:
    """Some sweeps' values of FBLIB_AUTON (each sweep by its name, each value by what it is)
    changed where they're written, as ``launch.change_configurations`` changes saved runs."""
    from vexsim.app.configs import PatchError
    from vexsim.app.yamledit import Change

    kept = {sweep.name: (i, sweep) for i, sweep in enumerate(read_sweeps(root))}
    edits = []
    for name, words in changes:
        if name not in kept:
            raise SweepError(f"{SWEEPS_FILE} has no sweep named {name!r}")
        at, sweep = kept[name]
        for i, value in enumerate(sweep.vary.get("FBLIB_AUTON", [])):
            if value in words:
                edits.append(Change("set", f"sweeps[{at}].vary.FBLIB_AUTON[{i}]", words[value]))
    try:
        change_in_place(Path(root) / SWEEPS_FILE, edits, _parsed)
    except (PatchError, yaml.YAMLError) as exc:
        raise SweepError(f"{SWEEPS_FILE}: {exc}") from None


def write_sweeps(root: Path, sweeps: list[Sweep]) -> Path:
    """Save the sweeps (creating .vexsim/ if needed); returns the file."""
    _check_names(sweeps)
    path = Path(root) / SWEEPS_FILE
    entries = []
    for sweep in sweeps:
        entry: dict[str, Any] = {"name": sweep.name}
        if sweep.description:
            entry["description"] = sweep.description
        entry["runs"] = list(sweep.runs)
        if sweep.follow:
            entry["follow"] = list(sweep.follow)
        if sweep.vary:
            entry["vary"] = {key: Inline(values) for key, values in sweep.vary.items()}
        entry["seeds"] = sweep.seeds
        if sweep.first_seed:
            entry["first_seed"] = sweep.first_seed
        if any(sweep.placement_sd):
            entry["placement_sd"] = Inline(_number(v) for v in sweep.placement_sd)
        entry["max_seconds"] = _number(sweep.max_seconds)
        entries.append(entry)
    text = dump_yaml({"version": VERSION, "sweeps": entries})
    head, *rest = text.split("\n  - name:")  # a blank line between sweeps
    text = HEADER + head
    text += "".join(("\n\n" if i else "\n") + "  - name:" + e for i, e in enumerate(rest))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="\n")
    return path


def _check_names(sweeps: list[Sweep]) -> None:
    seen: set[str] = set()
    for sweep in sweeps:
        key = sweep.name.strip().casefold()
        if key in seen:
            raise SweepError(f"two sweeps are named {sweep.name!r}")
        seen.add(key)


def _number(value: float) -> float | int:
    return int(value) if float(value).is_integer() else value


# --- trials -----------------------------------------------------------------------------------


@dataclass(frozen=True)
class Trial:
    index: int
    run: str  # the saved run's name
    variation: dict[str, str]  # the environment variables it sets
    seed: int
    spec: RunSpec  # what runs: the saved run, varied, with its seed and placement


def variations(sweep: Sweep) -> list[dict[str, str]]:
    """Every combination of the varied values, in order ([{}] when nothing varies)."""
    keys = list(sweep.vary)
    product = itertools.product(*sweep.vary.values())
    return [dict(zip(keys, values, strict=True)) for values in product]


def label(variation: dict[str, str]) -> str:
    """What a variation is called: its value, when one variable varies."""
    if not variation:
        return "as saved"
    if len(variation) == 1:
        return next(iter(variation.values()))
    return ", ".join(f"{key}={value}" for key, value in variation.items())


def placement(
    start: tuple[float, float, float], seed: int, sd: tuple[float, float, float]
) -> tuple[float, float, float]:
    """Where the robot really starts: ``start`` plus a hand placement error, the same for
    every run and variation with this seed."""
    if not any(sd):
        return start
    dx, dy, dh = np.random.default_rng([seed, PLACEMENT_STREAM]).normal(0.0, sd)
    return (start[0] + float(dx), start[1] + float(dy), start[2] + float(dh))


def log_file(log: str, root: Path | None = None) -> Path:
    """Where a log to replay is: a run's file by the name the app gives it, wherever the runs
    are kept (``runspec.followed``); any other relative path from ``root``."""
    from vexsim.app.runspec import followed

    path = Path(followed(log))
    return path if root is None or path.is_absolute() else Path(root) / path


def replay_seconds(logs: list[str], at_least: float = 60.0, root: Path | None = None) -> float:
    """A trial's time limit for replays of ``logs`` (paths from ``root``): whole seconds,
    enough for the longest of them and what comes before it (initialize), and ``at_least``.
    A log that doesn't read counts for nothing here (the sweep says so itself)."""
    from vexsim.app.runspec import RunError, logged_path

    longest = 0.0
    for log in logs:
        try:
            times, _ = logged_path(log_file(log, root))
        except (RunError, OSError, ValueError):
            continue
        longest = max(longest, times[-1] - times[0] if len(times) else 0.0)
    return float(min(max(at_least, math.ceil(longest + 10.0)), 3600))


def log_names(logs: Sequence[str]) -> list[str]:
    """What each log to replay is called, in its replays' names: its file, or, for logs whose
    files have the same name, as much of its folders with it as tells it from the others
    (``a/mcl_log1.1239e`` and ``b/mcl_log1.1239e``)."""
    paths = [Path(log).parts for log in logs]
    names = []
    for i, parts in enumerate(paths):
        others = [other for j, other in enumerate(paths) if j != i]
        n = 1
        while n < len(parts) and any(other[-n:] == parts[-n:] for other in others):
            n += 1
        names.append("/".join(parts[-n:]))
    return names


def _titles(runs: Sequence[str], logs: Sequence[str]) -> list[list[str]]:
    """Each run's replay of each log, named for both in 80 characters at most (as a saved run's
    name is): a long run's name is cut short, then a long log's. A name cut to one that's
    taken is numbered."""
    taken: set[str] = set()

    def title(run: str, log: str) -> str:
        text = f"{run}: {log}"
        if len(text) > 80:
            text = f"{run[: max(1, 77 - len(log))]}…: {log}"[:80]
        number, cut = 1, text
        while text in taken:
            number += 1
            text = f"{cut[: 80 - len(f' ({number})')]} ({number})"
        taken.add(text)
        return text

    return [[title(run, log) for log in logs] for run in runs]


def replays(
    sweep: Sweep, configurations: list[RunConfiguration], logs: list[str], root: Path
) -> tuple[Sweep, list[RunConfiguration]]:
    """``sweep`` with each of its runs once per log to follow (``vexsim sweep --follow``, a
    sweep's ``follow``): a run named for both, which follows the log, with the saved run's own
    sticks and drive curve, from where the log starts. So a real robot's logs are replayed
    through the code, each once per variation and seed. The sweep it returns runs those runs
    (it has no logs of its own left to replay). Raises SweepError."""
    from vexsim.app.runspec import Follow, RunError, log_start

    saved = {c.name: c for c in configurations}
    missing = [name for name in sweep.runs if name not in saved]
    if missing:
        names = ", ".join(repr(name) for name in missing)
        raise SweepError(f"no saved run named {names} (they're in .vexsim/launch.yaml)")
    files = [log_file(log, root).resolve() for log in logs]
    for i, log in enumerate(logs):
        if files[i] in files[:i]:
            raise SweepError(f"{log} is given twice: each log to follow is replayed once")
    starts = []  # each log's, read once
    for log in logs:
        try:
            starts.append(log_start(log_file(log, root), log))
        except RunError as exc:
            raise SweepError(exc.message) from None
    derived, names = [], []
    for name, titles in zip(sweep.runs, _titles(sweep.runs, log_names(logs)), strict=True):
        base = saved[name]
        for log, title, start in zip(logs, titles, starts, strict=True):
            follow = (base.follow or Follow()).model_copy(update={"log": str(log)})
            derived.append(
                base.model_copy(update={"name": title, "follow": follow, "start": start})
            )
            names.append(title)
    return sweep.model_copy(update={"runs": names, "follow": []}), derived


def waiting_for_logs(sweep: Sweep, configurations: list[RunConfiguration]) -> list[str]:
    """The sweep's saved runs that replay whichever log they're given (their ``follow`` names
    none), while the sweep has no logs to give them: they couldn't start."""
    if sweep.follow:
        return []
    saved = {c.name: c for c in configurations}
    return [
        name
        for name in sweep.runs
        if name in saved and saved[name].follow is not None and not saved[name].follow.log
    ]


def as_run(
    sweep: Sweep, configurations: list[RunConfiguration], root: Path
) -> tuple[Sweep, list[RunConfiguration]]:
    """The sweep as it runs, and the saved runs it runs: with logs to replay, each of its runs
    once per log (``replays``); without, as they're saved. Raises SweepError, for one thing
    when a run replays whichever log it's given and the sweep has none to give it."""
    if sweep.follow:
        return replays(sweep, configurations, list(sweep.follow), root)
    waiting = waiting_for_logs(sweep, configurations)
    if waiting:
        names = ", ".join(repr(name) for name in waiting)
        what = "replays whichever log it's" if len(waiting) == 1 else "replay whichever log they're"
        raise SweepError(f"{names} {what} given: give the sweep logs to replay")
    return sweep, configurations


def trial_count(sweep: Sweep) -> int:
    """How many trials a sweep makes: each run, once per log if it replays logs, per
    variation and seed."""
    count = len(sweep.runs) * max(1, len(sweep.follow)) * sweep.seeds
    for values in sweep.vary.values():
        count *= len(values)
    return count


def expand(sweep: Sweep, configurations: list[RunConfiguration]) -> list[Trial]:
    """The sweep's trials: each run, each variation, each seed (raises SweepError)."""
    saved = {c.name: c for c in configurations}
    missing = [name for name in sweep.runs if name not in saved]
    if missing:
        names = ", ".join(repr(name) for name in missing)
        raise SweepError(f"no saved run named {names} (they're in .vexsim/launch.yaml)")
    if len(set(sweep.runs)) != len(sweep.runs):
        raise SweepError("a saved run is listed twice")
    combos = variations(sweep)
    total = len(sweep.runs) * len(combos) * sweep.seeds
    if total > MAX_TRIALS:
        raise SweepError(f"that's {total} trials; a sweep runs at most {MAX_TRIALS}")
    trials = []
    seeds = range(sweep.first_seed, sweep.first_seed + sweep.seeds)
    for run, variation, seed in itertools.product(sweep.runs, combos, seeds):
        base = saved[run]
        spec = RunSpec.model_validate(base.model_dump(exclude={"name"})).model_copy(
            update={
                "env": {**base.env, **variation},
                "seed": seed,
                "start": placement(base.start, seed, sweep.placement_sd),
            }
        )
        trials.append(Trial(len(trials), run, variation, seed, spec))
    return trials


# --- one trial, in a worker process --------------------------------------------------------


def measure(rows: list[list]) -> dict[str, Any]:
    """How far the robot code's pose was from the truth while its program ran (the
    autonomous and driver periods' telemetry rows that have an estimate): as
    ``Recorder.pose_error`` has it, and every TRACE_STEP_MS from the first estimate on."""
    active = [r for r in rows if r[1] in ACTIVE_PHASES]
    estimated = [r for r in active if not math.isnan(r[5])]
    out: dict[str, Any] = {
        "seconds": active[-1][0] - active[0][0] if active else None,
        "end": [active[-1][2], active[-1][3], active[-1][4]] if active else None,
        "end_estimate": None,
        "mean_in": None,
        "max_in": None,
        "final_in": None,
        "max_deg": None,
        "lost": None,
        "trace": [],
    }
    if not estimated:
        return out
    begin = estimated[0][0]
    distance = [math.hypot(r[2] - r[5], r[3] - r[6]) for r in estimated]
    turn = [abs((r[4] - r[7] + 180.0) % 360.0 - 180.0) for r in estimated]
    at = {round((r[0] - begin) * 1000): error for r, error in zip(estimated, distance, strict=True)}
    steps = max(at) // TRACE_STEP_MS + 1
    trace = [at.get(k * TRACE_STEP_MS) for k in range(steps)]  # None where it had no estimate
    last = estimated[-1]
    out.update(
        end_estimate=[last[5], last[6], last[7]],
        mean_in=sum(distance) / len(distance),
        max_in=max(distance),
        final_in=distance[-1],
        max_deg=max(turn),
        lost=max(distance) > LOST_IN,  # the code's pose that far off at some point
        trace=[None if e is None else round(e, 3) for e in trace],
    )
    return out


def outcome(sim, prepared) -> dict[str, Any]:
    """How a run's routine went: its steps (a route's or an FBLib routine's, else the motions
    its code reported), each against where the robot really was, and its autonomous period."""
    from vexsim.app.frames import routine_of

    steps = routine_of(sim, prepared.steps)["steps"]
    period = sim.motions.autonomous
    return {"steps": steps, "autonomous": None if period is None else period.row()}


def run_trial(
    index: int,
    spec_data: dict,
    root: str,
    executable: str | None,
    max_seconds: float,
    cpu=None,
    texts: Mapping[str, str | None] | None = None,
) -> dict:
    """One trial (in a pool's worker): run the spec headless until its program finishes
    (and a motion it left going ends) or ``max_seconds`` pass, and measure it. ``texts``: the
    route's or the routine's file as the maker has it, not saved (``runspec.check``'s, by name).
    Never raises: a failure is the row's error."""
    from vexsim.app.runspec import check, program_factory, simulation_factory
    from vexsim.runtime.motions import run_to_the_end

    started = time.perf_counter()
    spec = RunSpec.model_validate(spec_data)
    environment = dict(os.environ)
    try:
        prepared = check(spec, root, **(texts or {}))
        make_program, mode = program_factory(prepared, executable, cpu=cpu)
        sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
        try:
            finished = run_to_the_end(sim, max_seconds)
            stats = measure(sim.recorder.rows)
            if finished and sim.mode == "autonomous" and texts is None:  # (the maker's: not asked)
                sim.motions.observe_awp(max_seconds)
        finally:
            sim.close()
        # (why the maker's route didn't run, where the program ran all the same)
        record = getattr(sim.program, "route_record", None) if texts is not None else None
        result = {
            "finished": finished, "error": record.error if record is not None else None, **stats,
            **outcome(sim, prepared),
            **({"cpu": sim.program.cpu_report} if getattr(sim.program, "cpu_report", None) else {}),
        }  # fmt: skip
    except SystemExit:
        result = _failed("the program called sys.exit()")
    except Exception as exc:  # the trial failed; the sweep goes on
        result = _failed(getattr(exc, "message", None) or str(exc) or type(exc).__name__)
    finally:  # a Python program's environment variables don't outlive its trial
        os.environ.clear()
        os.environ.update(environment)
    return {"index": index, "wall_s": round(time.perf_counter() - started, 2), **result}


def _runs(spec: RunSpec) -> tuple:
    """What a trial runs, whatever it varies: trials alike in it share one check and build."""
    return (spec.robot, spec.field, spec.program, spec.input, spec.routine, spec.cpu)


def _uncounted(spec: RunSpec) -> RunSpec:
    """A run without what it asks of its code's time (in the environment, as it once did, too)."""
    env = {name: value for name, value in spec.env.items() if name != "VEXSIM_CPU"}
    return spec.model_copy(update={"cpu": None, "env": env})


def _failed(message: str) -> dict[str, Any]:
    """What a trial that failed leaves: why, and no numbers."""
    return {"finished": False, "error": message, **measure([]), **NO_OUTCOME}


def _run_trial(args: tuple) -> dict:
    return run_trial(*args)


# --- the job ---------------------------------------------------------------------------------


def run_sweep(params: dict, report: Report) -> dict:
    """A sweep as a job: each trial's row as an item once it's done, then the result.
    Params: ``sweep`` (a Sweep's data: with logs to replay, each of its runs once per log,
    ``replays``), ``root`` (the workspace), ``results`` (where results go), ``workers``,
    ``cpu`` (a ``runspec.Cpu``'s data: its PROS programs' time measured or charged, whatever
    its saved runs ask; ``off``: neither, whatever they ask) and ``cpu_limits``."""
    from vexsim.app import results
    from vexsim.app.runspec import RunError, build, check
    from vexsim.bridge.cpu import refusal
    from vexsim.workers import WorkerDied, default_workers, run_jobs

    root = Path(params["root"])
    off = params.get("cpu") == "off"
    asked = Cpu.model_validate(params["cpu"]) if params.get("cpu") and not off else None
    try:
        request = None if asked is None else asked.request(root)
    except RunError as exc:
        raise SweepError(exc.message) from None
    sweep = Sweep.model_validate(params["sweep"])
    sweep, configurations = as_run(sweep, read_configurations(root), root)
    trials = expand(sweep, configurations)
    runs, combos = len(sweep.runs), len(variations(sweep))
    report(
        f"{sweep.name}: {_count(runs, 'run')} x {_count(combos, 'variation')} x "
        f"{_count(sweep.seeds, 'seed')} = {_count(len(trials), 'trial')}"
    )
    # The PROS projects, built once each; an FBLib routine run by its name is built once for
    # each routine (a routine build: bridge/build.py), a routine of the auton header's switch
    # isn't (the project's one build picks it)
    executables: dict[tuple[str | None, str | None], str] = {}
    built: dict[tuple, tuple[str | None, str | None]] = {}  # each trial's build, by what it runs
    measuring = False  # some trial times its code (which wants spare cores)
    if asked is not None or off:  # each run's own choice, if it has one, isn't this sweep's
        trials = [replace(t, spec=_uncounted(t.spec)) for t in trials]
    for trial in trials:
        spec = trial.spec
        key = _runs(spec)
        if key in built:
            continue
        try:
            prepared = check(spec, root)
        except RunError as exc:
            problems = "; ".join(f"{i.location}: {i.message}" for i in exc.issues[:3])
            detail = f": {problems}" if problems else ""
            raise SweepError(f"{trial.run}: {exc.message}{detail}") from None
        by_name = prepared.fblib_routine is not None
        built[key] = (spec.program, spec.routine if by_name else None)
        if prepared.project is None:
            continue
        if built[key] not in executables:
            report(f"Building {spec.program}" + (f" for {spec.routine}" if by_name else ""))
            executables[built[key]] = str(build(prepared, log=report))
        how = request or prepared.cpu
        if why := refusal(how, executables[built[key]]):
            raise SweepError(f"{trial.run}: {why}")
        measuring |= (how or {}).get("mode") == "measure"
    if asked is not None:  # (each trial's row says so: it runs again as it ran)
        trials = [
            replace(t, spec=t.spec.model_copy(update={"cpu": asked}))
            if built[_runs(t.spec)] in executables
            else t
            for t in trials
        ]
    store = Path(params["results"])
    result_id, folder = results.new_result(store)
    try:
        started = time.perf_counter()
        if request is None and executables:  # (a run may ask in the environment, as it once did)
            measuring |= any(t.spec.env.get("VEXSIM_CPU") == "measure" for t in trials)
        workers = max(1, min(params.get("workers") or default_workers(measuring), len(trials)))
        report(f"Running {_count(len(trials), 'trial')} on {_count(workers, 'worker')}")
        report.progress(0, len(trials))
        rows: list[dict | None] = [None] * len(trials)
        jobs = []
        measured = {}  # each run and variation whose code's time is counted
        for t in trials:
            # (the sweep's request goes with the job, read once: its trial needn't read it again)
            spec = t.spec if asked is None else t.spec.model_copy(update={"cpu": None})
            which = built[_runs(spec)]
            jobs.append((t.index, spec.model_dump(), str(root), executables.get(which)))
            counted = request or t.spec.cpu or t.spec.env.get("VEXSIM_CPU") == "measure"
            if which in executables and counted:
                measured[t.run, label(t.variation)] = None

        def done(index: int, outcome: dict | WorkerDied) -> None:
            if isinstance(outcome, WorkerDied):
                outcome = {"wall_s": 0.0, **_failed(str(outcome))}
            trial = trials[index]
            row = {
                "index": trial.index,
                "run": trial.run,
                "variation": label(trial.variation),
                "env": trial.variation,
                "seed": trial.seed,
                "start": list(trial.spec.start),
                "spec": trial.spec.model_dump(),
                **outcome,
            }
            rows[index] = row
            report.item({k: v for k, v in row.items() if k != "cpu"})
            report.progress(sum(r is not None for r in rows), len(trials))
            if outcome["error"]:
                where = f"{trial.run}, {label(trial.variation)}, seed {trial.seed}"
                report(f"{where}: {outcome['error']}")

        run_jobs(_run_trial, [(*job, sweep.max_seconds, request) for job in jobs], workers, done)
        wall = time.perf_counter() - started
        finished = [row for row in rows if row is not None]
        unfinished = sum(not row["finished"] for row in finished)
        _write_csv(folder / "trials.csv", finished)
        _write_steps(folder / "steps.csv", finished)
        from vexsim.bridge.cpu import write_trials

        cpu = write_trials(
            folder,
            [
                dict(
                    run=r["run"],
                    setting=r["variation"],
                    seed=r["seed"],
                    error_in=r["final_in"],
                    profile=r.pop("cpu"),
                )
                for r in finished
                if "cpu" in r
            ],
            asked=list(measured),
            seeds=range(sweep.first_seed, sweep.first_seed + sweep.seeds),
            **(params.get("cpu_limits") or {}),
        )
        about = results.write_result(
            folder,
            "sweeps",
            sweep.name,
            f"{_count(runs, 'run')} x {_count(combos, 'variation')} x "
            f"{_count(sweep.seeds, 'seed')}: {_count(len(finished), 'trial')}"
            + (f" ({unfinished} unfinished)" if unfinished else "")
            + f" in {_duration(wall)}",
            {
                "sweep": sweep.model_dump(),
                "variations": [{"label": label(v), "env": v} for v in variations(sweep)],
                "trace_step_s": TRACE_STEP_MS / 1000,
                "workers": workers,
                "wall_time_s": wall,
                "trials": finished,
                "summary": summarize(finished),
                "ranking": rank(finished),
                **({"cpu": cpu} if cpu else {}),
                "files": ["trials.csv", "steps.csv"]
                + (["cpu_trials.csv", "cpu.json"] if cpu else []),
            },
        )
    except BaseException:
        shutil.rmtree(folder, ignore_errors=True)
        raise
    results.prune(store)
    return {"id": about["id"]}


def try_seeds(params: dict, report: Report) -> dict:
    """A ``route_seeds`` job: a route or an FBLib routine as the maker has it (``routes.job_spec``'s
    params), run once for each of ``seeds`` seeds from 0, side by side as a sweep's trials are.
    Its result (a ``RouteSeeds``) says how each seed went, step by step, and what the steps and
    the whole came to over them; nothing's kept in the workspace."""
    from vexsim.app.routes import job_spec
    from vexsim.app.runspec import RunError, build, check
    from vexsim.workers import WorkerDied, default_workers, run_jobs

    spec, texts = job_spec(params)
    prepared = check(spec, params["root"], **texts)
    if prepared.steps is None:
        raise RunError("the run has no steps: a route, or an FBLib routine read from its C++")
    executable = str(build(prepared, log=report))
    seeds = range(params["seeds"])
    workers = min(params.get("workers") or default_workers(), len(seeds))
    report(f"Running {_count(len(seeds), 'seed')} on {_count(workers, 'worker')}")
    report.progress(0, len(seeds))
    rows: list[dict | None] = [None] * len(seeds)

    def done(index: int, outcome: dict | WorkerDied) -> None:
        if isinstance(outcome, WorkerDied):
            outcome = _failed(str(outcome))
        steps = outcome["steps"]
        ended = [step["ended_s"] for step in steps]
        finished = outcome["finished"] and bool(steps) and None not in ended
        rows[index] = {
            "seed": seeds[index], "error": outcome["error"], "finished": finished,
            "ended_s": max((s for s in ended if s is not None), default=None), "steps": steps,
        }  # fmt: skip
        report.progress(sum(row is not None for row in rows), len(seeds))

    jobs = [
        (seed, spec.model_copy(update={"seed": seed}).model_dump(), params["root"], executable,
         TRY_SECONDS, None, texts)
        for seed in seeds
    ]  # fmt: skip
    run_jobs(_run_trial, jobs, workers, done)
    return {
        "seeds": rows,
        "steps": summarize_steps([row["steps"] for row in rows]),
        "ended_s": _spread(row["ended_s"] for row in rows if row["finished"]),
        "period_s": AUTONOMOUS_S,
    }


CSV_COLUMNS = [
    "run", "variation", "seed", "start_x_in", "start_y_in", "start_heading_deg", "finished",
    "seconds", "mean_in", "max_in", "final_in", "max_deg", "lost", "autonomous_s", "late",
    "perimeter_gap_in", "perimeter_clear", "awp_perimeter_gap_in", "awp_perimeter_clear",
    "line_crossed", "toggle_contact", "loader_contact", "contacts", "error",
]  # fmt: skip
STEP_COLUMNS = [
    "number", "label", "result", "end", "started_s", "ended_s", "duration_s", "error_in",
    "error_deg", "believed_in", "believed_deg", "localization_in", "exit_speed_in_s",
    "exit_yaw_deg_s", "moving", "missed",
]  # fmt: skip


def _late(period: dict | None) -> bool | None:
    """Whether an autonomous period (``Period.row``) didn't fit in its time."""
    return None if period is None else bool(period["overran"] or period["cut"])


def _write_csv(path: Path, rows: list[dict]) -> Path:
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)
        for row in rows:
            period = row.get("autonomous") or {}
            values = [row["run"], row["variation"], row["seed"], *row["start"], row["finished"]]
            values += [row[k] for k in ("seconds", "mean_in", "max_in", "final_in", "max_deg")]
            values += [row.get("lost"), period.get("seconds"), _late(row.get("autonomous"))]
            values += [period.get("perimeter_gap_in"), period.get("perimeter_clear")]
            values += [
                period.get(k)
                for k in (
                    "awp_perimeter_gap_in",
                    "awp_perimeter_clear",
                    "line_crossed",
                    "toggle_contact",
                    "loader_contact",
                )
            ]
            values.append(" | ".join(period.get("contacts", [])))
            values.append(row["error"] or "")
            writer.writerow(_cell(v) for v in values)
    return path


def _write_steps(path: Path, rows: list[dict]) -> Path:
    """Every trial's steps, a line each."""
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["run", "variation", "seed", *STEP_COLUMNS])
        for row in rows:
            for step in row.get("steps") or []:
                values = [row["run"], row["variation"], row["seed"]]
                writer.writerow(_cell(v) for v in [*values, *(step[k] for k in STEP_COLUMNS)])
    return path


# --- summed up over the seeds ------------------------------------------------------------------


def _spread(values) -> dict[str, float] | None:
    """How a number came out over the trials that have it (None if none does)."""
    found = [float(v) for v in values if v is not None]
    if not found:
        return None
    numbers = np.asarray(found)
    return {
        "n": len(found),
        "mean": float(numbers.mean()),
        "p95": float(np.percentile(numbers, 95)),
        "min": float(numbers.min()),
        "max": float(numbers.max()),
    }


def summarize_steps(trials: list[list[dict]]) -> list[dict[str, Any]]:
    """Each step over the trials: how it ended (the code's words, counted), and how its
    numbers came out. A step the run didn't get to counts as "not reached", and one still
    going when the run ended as "still going"."""
    numbers = sorted({step["number"] for steps in trials for step in steps})
    out = []
    for number in numbers:
        rows = [step for steps in trials for step in steps if step["number"] == number]
        labels: dict[str, int] = {}
        results: dict[str, int] = {}
        for row in rows:
            labels[row["label"]] = labels.get(row["label"], 0) + 1
            if row["started_s"] is None:
                word = "not reached"
            else:
                word = row["result"] or "still going"
            results[word] = results.get(word, 0) + 1
        out.append(
            {
                "number": number,
                "label": max(labels, key=labels.get),
                "varies": len(labels) > 1,  # it isn't the same motion in every trial
                "trials": len(rows),
                "ended": sum(row["ended_s"] is not None for row in rows),
                "results": dict(sorted(results.items(), key=lambda item: -item[1])),
                "moving": sum(row["moving"] for row in rows),
                "missed": sum(row["missed"] for row in rows),
                **{
                    key: _spread(row[key] for row in rows)
                    for key in (
                        "ended_s",
                        "duration_s",
                        "error_in",
                        "error_deg",
                        "believed_in",
                        "believed_deg",
                        "localization_in",
                        "exit_speed_in_s",
                        "exit_yaw_deg_s",
                    )
                },
            }  # fmt: skip
        )
    return out


def summarize(rows: list[dict]) -> list[dict[str, Any]]:
    """Each run and variation of a sweep, over its seeds: how long its program and its
    autonomous period took, how often the routine didn't fit in its time, ended touching the
    perimeter, or lost the robot; how far the code's pose was from the truth; and each step
    (``summarize_steps``)."""
    groups: dict[tuple[str, str], list[dict]] = {}
    for row in rows:
        groups.setdefault((row["run"], row["variation"]), []).append(row)
    out = []
    for (run, variation), trials in groups.items():
        periods = [t["autonomous"] for t in trials if t.get("autonomous")]
        gaps = [p["perimeter_gap_in"] for p in periods if p["perimeter_gap_in"] is not None]
        limit = next((p["limit_s"] for p in periods if p["limit_s"]), None)
        out.append(
            {
                "run": run,
                "variation": variation,
                "trials": len(trials),
                "finished": sum(bool(t["finished"]) for t in trials),
                "failed": sum(bool(t["error"]) for t in trials),
                "seconds": _spread(t["seconds"] for t in trials),
                "autonomous_s": _spread(p["seconds"] for p in periods),
                "autonomous_limit_s": limit or AUTONOMOUS_S,
                "late": sum(bool(_late(p)) for p in periods),
                "awp_checked": sum(p.get("awp_perimeter_clear") is not None for p in periods),
                "awp_perimeter_clear": sum(p.get("awp_perimeter_clear") is True for p in periods),
                "line_checked": sum(p.get("line_crossed") is not None for p in periods),
                "line_crossed": sum(p.get("line_crossed") is True for p in periods),
                "toggle_contact": sum(bool(p.get("toggle_contact")) for p in periods),
                "loader_contact": sum(bool(p.get("loader_contact")) for p in periods),
                "perimeter_checked": len(gaps),
                "perimeter_clear": sum(gap > TOUCHING_IN for gap in gaps),
                "perimeter_gap_in": _spread(gaps),
                "estimated": sum(t["mean_in"] is not None for t in trials),
                "lost": sum(bool(t.get("lost")) for t in trials),
                "mean_in": _spread(t["mean_in"] for t in trials),
                "max_in": _spread(t["max_in"] for t in trials),
                "final_in": _spread(t["final_in"] for t in trials),
                "steps": summarize_steps([t.get("steps") or [] for t in trials]),
            }
        )
    return out


def rank(rows: list[dict]) -> list[dict[str, Any]]:
    """A sweep's variations, best first by how far the code's pose was from the truth: each
    over all of its trials (every run, every seed) that have an estimate. The order is by the
    mean error, then the error at the end. One with no estimate for some trial that another has
    one for (``missed``) isn't ranked, and comes after those that are: it may have failed on the
    hard ones. Empty for a sweep with one variation: there is nothing to rank."""
    groups: dict[str, list[dict]] = {}
    for row in rows:
        groups.setdefault(row["variation"], []).append(row)
    if len(groups) < 2:
        return []

    def done(trials: list[dict]) -> set[tuple]:
        return {(t["run"], t["seed"]) for t in trials if t["mean_in"] is not None}

    some = done(rows)
    out = []
    for variation, trials in groups.items():
        estimated = [t for t in trials if t["mean_in"] is not None]
        mean = _spread(t["mean_in"] for t in estimated)
        final = _spread(t["final_in"] for t in estimated)
        worst = _spread(t["max_in"] for t in estimated)
        out.append(
            {
                "variation": variation,
                "runs": len({t["run"] for t in trials}),
                "trials": len(trials),
                "failed": sum(bool(t["error"]) for t in trials),
                "estimated": len(estimated),
                "missed": len(some - done(trials)),
                "lost": sum(bool(t.get("lost")) for t in estimated),
                "mean_in": None if mean is None else mean["mean"],
                "final_in": None if final is None else final["mean"],
                "max_in": None if worst is None else worst["max"],
            }
        )
    inf = float("inf")
    out.sort(key=lambda r: (r["missed"] > 0, r["mean_in"] or inf, r["final_in"] or inf))
    return out


def ranking_lines(ranking: list[dict], varied: list[str] | tuple[str, ...] = ()) -> list[str]:
    """A sweep's ranking (``rank``) as a table, for the terminal; ``varied``: the variables
    the sweep varies (one names the column: its values are the labels)."""
    if not ranking:
        return []
    column = varied[0] if len(varied) == 1 else "variation"
    width = max(len(column), max(len(r["variation"]) for r in ranking))
    runs, trials = ranking[0]["runs"], ranking[0]["trials"]
    lines = [
        f"ranked by how far the code's position was from the truth, each over "
        f"{_count(trials, 'trial')} ({_count(runs, 'run')}):",
        f"  {'#':>2}  {column:<{width}}  {'on average':>10}  {'at the end':>10}  "
        f"{'at worst':>9}  lost (over {LOST_IN:g} in off)",
    ]
    for place, r in enumerate(ranking, start=1):
        place = "-" if r["missed"] else place
        if r["mean_in"] is None:
            lines.append(f"  {place:>2}  {r['variation']:<{width}}  no estimate")
            continue
        notes = [f"{r['failed']} failed"] if r["failed"] else []
        if r["missed"]:
            notes.append(f"not ranked: no estimate in {_count(r['missed'], 'trial')} others have")
        lines.append(
            f"  {place:>2}  {r['variation']:<{width}}  {r['mean_in']:>7.2f} in  "
            f"{r['final_in']:>7.2f} in  {r['max_in']:>6.2f} in  {r['lost']} of {r['estimated']}"
            + (f"  ({'; '.join(notes)})" if notes else "")
        )
    return lines


def _numbers(spread: dict | None, digits: int = 2, unit: str = "") -> str:
    """A spread as "mean / p95 / max"."""
    if spread is None:
        return "-"
    values = " / ".join(f"{spread[key]:.{digits}f}" for key in ("mean", "p95", "max"))
    return values + unit


def summary_lines(summary: list[dict]) -> list[str]:
    """A sweep's summary (``summarize``) as text, for the terminal."""
    lines = []
    for group in summary:
        n = group["trials"]
        unfinished = n - group["finished"]
        lines.append(
            f"{group['run']}, {group['variation']}: {_count(n, 'trial')}"
            + (f", {unfinished} unfinished" if unfinished else "")
            + (f", {group['failed']} failed" if group["failed"] else "")
        )
        if group["autonomous_s"] is not None:
            late = group["late"]
            fits = "all within" if not late else f"{late} of {n} past"
            lines.append(
                f"  autonomous: {_numbers(group['autonomous_s'])} s (mean / p95 / max), "
                f"{fits} its {group['autonomous_limit_s']:g} s"
            )
        if group["perimeter_checked"]:
            checked, clear = group["perimeter_checked"], group["perimeter_clear"]
            nearest = group["perimeter_gap_in"]["min"]
            lines.append(
                f"  at its end: clear of the perimeter in {clear} of {checked} "
                f"(the nearest wall {nearest:.2f} in away at the closest)"
            )
        if group.get("awp_checked"):
            lines.append(
                f"  clear of the walls at 15 s in {group['awp_perimeter_clear']} of "
                f"{group['awp_checked']}"
            )
        if group.get("line_checked"):
            lines.append(
                f"  crossed the autonomous line in {group['line_crossed']} of "
                f"{group['line_checked']}"
            )
        if group.get("toggle_contact") or group.get("loader_contact"):
            lines.append(
                f"  trials touching toggles {group['toggle_contact']}, "
                f"loaders {group['loader_contact']}"
            )
        if group["estimated"]:
            lines.append(
                f"  the code's position: off by {group['mean_in']['mean']:.2f} in on average, "
                f"{_numbers(group['final_in'])} in at the end (mean / p95 / max); lost (over "
                f"{LOST_IN:g} in off at some point) in {group['lost']} of {group['estimated']}"
            )
        steps = group["steps"]
        if steps:
            width = max(6, min(44, max(len(step["label"]) for step in steps)))
            off = "really off: mean / p95 / max"
            lines.append(
                f"  {'#':>3}  {'step':<{width}}  {'ended (s)':>9}  {off:<30}  "
                f"{'it thought':<12}  how it ended"
            )
            for step in steps:
                off = (
                    _numbers(step["error_in"], 2, " in")
                    if step["error_in"]
                    else _numbers(step["error_deg"], 1, "°")
                )
                thought = step["believed_in"] or step["believed_deg"]
                unit = " in" if step["believed_in"] else "°"
                believed = "-" if thought is None else f"{thought['mean']:.2f}{unit}"
                ended = "-" if step["ended_s"] is None else f"{step['ended_s']['mean']:.2f}"
                results = ", ".join(f"{word} {count}" for word, count in step["results"].items())
                notes = []
                if step["moving"]:
                    notes.append(f"settled while moving {step['moving']}")
                if step["missed"]:
                    notes.append(f"outside its tolerance {step['missed']}")
                if step["varies"]:
                    notes.append("not the same step in every trial")
                name = step["label"][:width]
                lines.append(
                    f"  {step['number']:>3}  {name:<{width}}  {ended:>9}  {off:<30}  "
                    f"{believed:<12}  {results}" + (f" ({'; '.join(notes)})" if notes else "")
                )
    return lines


def _cell(value) -> str:
    if value is None:
        return ""
    return f"{value:.4f}" if isinstance(value, float) else str(value)


def _count(n: int, noun: str) -> str:
    return f"{n} {noun}{'' if n == 1 else 's'}"


def _duration(seconds: float) -> str:
    if seconds < 90:
        return f"{seconds:.0f} s"
    return f"{seconds / 60:.0f} min"
