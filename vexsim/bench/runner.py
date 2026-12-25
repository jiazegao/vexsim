"""Monte-Carlo benchmark: every seed x localizer x controller, in parallel worker processes."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import time
from collections.abc import Callable, Sequence
from dataclasses import asdict, dataclass, field
from itertools import combinations, product
from pathlib import Path

import numpy as np

from vexsim.bench.compare import compare
from vexsim.bench.motions import KIND as MOTIONS_KIND
from vexsim.bench.motions import PROJECT as MOTIONS_PROJECT
from vexsim.bench.motions import robot_options, why_not
from vexsim.bench.placement import placement_problems, start_problems
from vexsim.bench.scenario import CONTROLLER_KINDS, LoadedScenario, load_scenario
from vexsim.bench.trial import (
    ROBOT_CODE,
    available_localizers,
    blind_gps,
    builtin_options,
    crashed_trial,
    describe_error,
    make_controller,
    pair_id,
    run_trial,
)
from vexsim.config.field import FieldConfig
from vexsim.config.issues import ConfigError
from vexsim.config.loader import load_field, load_robot
from vexsim.config.robot import Rules
from vexsim.devices.specs import preset_label
from vexsim.physics.params import config_assumptions, resolve_params
from vexsim.workers import WorkerDied, default_workers, run_jobs

# Metrics summarized per combination, with how to read them.
SUMMARY_METRICS = [
    ("final_error_in", "final position error (in)"),
    ("final_heading_error_deg", "final heading error (deg)"),
    ("completion_time_s", "completion time (s)"),
    ("settle_time_s", "settle time (s)"),
    ("overshoot_in", "overshoot (in)"),
    ("path_rms_in", "path RMS error (in)"),
    ("path_max_in", "path max error (in)"),
    ("plan_rms_in", "time-aligned plan RMS error (in)"),
    ("sat_share", "fraction of drive samples saturated"),
    ("awp_perimeter_gap_in", "wall gap at 15 s (in)"),
    ("loc_error_final_in", "localization error at end (in)"),
    ("loc_error_per_100in", "localization error per 100 in"),
    ("energy_j", "energy (J)"),
    ("peak_motor_temp_c", "peak motor temperature (C)"),
    ("derated_s", "time with any motor derated (s)"),
    ("wall_contacts", "wall contacts"),
    ("exit_speed_in_s", "speed when it reported done (in/s)"),
    ("dwell_s", "time stopped in tolerance before done (s)"),
    ("control_error_in", "control error: the estimate to the target (in)"),
    ("perimeter_gap_in", "nearest wall at the end (in)"),
]


class BenchError(RuntimeError):
    """A benchmark with nothing to show: a controller's project doesn't build, or every trial
    stopped with an error."""


def _counts(words) -> dict[str, int]:
    """How often each word came up (none of the empty ones), the commonest first."""
    found: dict[str, int] = {}
    for word in words:
        if word:
            found[word] = found.get(word, 0) + 1
    return dict(sorted(found.items(), key=lambda item: -item[1]))


def digest_of(config) -> str:
    """A digest of what a robot or a field holds, but its name, and the rules, which are said
    apart: whether two benchmarks used the same one, or its file has changed since."""
    held = config.model_dump(mode="json", exclude_defaults=True, exclude={"name", "rules"})
    text = json.dumps(held, sort_keys=True).encode()
    return hashlib.blake2b(text, digest_size=6).hexdigest()


def _used(path: Path, config) -> dict:
    """A robot or a field as bench.json names it."""
    return {"path": str(path), "digest": digest_of(config)}


def _charged(request: dict | None) -> dict:
    """What bench.json says of the CPU time its trials were charged (``--cpu charge``): the
    recording's file, how many times slower than the PC it takes a Brain to be, and a digest of
    its costs. Nothing where they weren't."""
    if not request or request["mode"] != "charge":
        return {}
    text = json.dumps(request["costs"], sort_keys=True).encode()
    digest = hashlib.blake2b(text, digest_size=6).hexdigest()
    return {"cpu_charged": {"path": request["file"], "factor": request["factor"], "digest": digest}}


def _version() -> str:
    from importlib.metadata import PackageNotFoundError, version

    try:
        return version("vexsim")
    except PackageNotFoundError:
        return "unknown"


def _job(args: tuple) -> dict:
    """Run one trial in a worker. Top-level so it pickles for spawned processes (Windows). A
    trial that stops with an error is a row that says so: the others go on, as a sweep's do."""
    loaded, seed, localizer, controller_index, executable, robot_seed, cpu = args
    controller = loaded.controllers[controller_index]
    try:
        trial = run_trial(
            loaded,
            seed,
            localizer,
            controller,
            executable=executable,
            robot_seed=robot_seed,
            cpu=cpu,
        )
    except KeyboardInterrupt:  # Ctrl+C: it ends the benchmark
        raise
    except BaseException as exc:
        return _crashed(args, exc)
    row = trial.row()
    if trial.cpu:
        row["_cpu"] = trial.cpu
    return row


def _crashed(args: tuple, exc: BaseException) -> dict:
    loaded, seed, localizer, controller_index, _, robot_seed, _ = args
    controller = loaded.controllers[controller_index]
    why = describe_error(exc)
    return crashed_trial(loaded, seed, localizer, controller, why, robot_seed).row()


def _settings(loaded, config, controllers) -> list[dict]:
    """Capture the settings actually used, including defaults absent from the YAML."""
    from vexsim.algorithms.control.base import ChassisGeometry

    task = loaded.scenario.task
    results = []
    for c in loaded.controllers:
        if c.name not in controllers:
            continue
        kind = c.kind or CONTROLLER_KINDS[task.type][0]
        entry = c.model_dump(mode="json")
        entry["kind"] = kind
        if kind == MOTIONS_KIND:
            options = {
                "b_bar": 2,
                "zeta": 0.7,
                "brake": "coast",
                "odometry": "tracking_wheels",
                **robot_options(config),
                **c.options,
            }
            if "b" in c.options:
                options.pop("b_bar")
            entry["options"] = options
        elif not c.native and ":" not in kind:
            geometry = ChassisGeometry.from_config(config)
            ctrl = make_controller(c, task, geometry, loaded.base_dir)
            entry["default_limits"] = asdict(geometry.limits)
            options = {key: getattr(ctrl, key, None) for key in builtin_options(kind)}
            for key in ("exit", "pid", "lateral", "angular"):
                if hasattr(ctrl, key):
                    options[key] = {
                        k: v
                        for k, v in asdict(getattr(ctrl, key)).items()
                        if not isinstance(v, float) or math.isfinite(v)
                    }
            entry["options"] = {**{k: v for k, v in options.items() if v is not None}, **c.options}
        results.append(entry)
    return results


@dataclass
class BenchResult:
    scenario_path: Path
    loaded: LoadedScenario
    seeds: list[int]
    localizers: list[str]
    controllers: list[str]
    rows: list[dict] = field(default_factory=list)
    cpu_request: dict | None = None  # (a charged trial that runs again is charged again)
    cpu_trials: list[dict] = field(default_factory=list)
    cpu_summary: dict = field(default_factory=dict)
    cpu_limits: dict = field(default_factory=dict)
    # the combinations whose worst trial didn't run again (report.write_worst_cases), and why
    rerun_errors: dict[tuple[str, str], str] = field(default_factory=dict)
    wall_time_s: float = 0.0
    workers: int = 1
    isolated: bool = False  # its trials ran in worker processes, even with one worker
    executables: dict[str, str] = field(default_factory=dict)  # PROS-project controllers, built
    pairs: list[tuple[str, str]] | None = None  # (localizer, controller) combinations run
    # what its trials assumed of what nobody has measured (motor.zero_voltage, ...)
    assumes: dict[str, str] = field(default_factory=dict)
    # what was said of the scenario before its first trial: a GPS that can't work, a layout that
    # comes apart
    notes: list[str] = field(default_factory=list)
    ambient_c: float = math.nan  # the motors' surroundings, as the robot's config has them

    robot_used: dict = field(default_factory=dict)  # the robot's file, and the field's (``_used``)
    field_used: dict | None = None
    rules: Rules | None = None
    drive_w: float = 0
    total_w: float = 0
    placement_tolerance_in: float = 0
    sensor_preset: str = "as configured"
    controller_settings: list[dict] = field(default_factory=list)
    robot_seeds: list[int] | None = None
    run_seeds: list[int] | None = None

    def settings(self) -> dict:
        """What bench.json says of how the trials were run, beside trials.csv."""
        s = self.loaded.scenario
        return {
            "vexsim-bench": 1,
            "scenario": s.name,
            "scenario_path": str(self.scenario_path),
            # what the robot was told to do, and how close is done: what the trials measured,
            # for a reader without the scenario (the app, where the folder doesn't have it)
            "task": s.task.model_dump(mode="json"),
            "seeds": self.seeds,
            **(
                {"robot_seeds": self.robot_seeds, "run_seeds": self.run_seeds}
                if self.robot_seeds is not None
                else {}
            ),
            "controllers": self.controller_settings,
            "check_awp": s.observes_awp,
            "randomize": s.randomize.model_dump(mode="json"),
            "combinations": [list(c) for c in self.combos()],
            # what else decides how the trials went: two benchmarks that differ here are compared
            # with a note of it (bench/compare.py's CONDITIONS)
            "robot": self.robot_used,
            "field": self.field_used,
            "disturbances": [d.model_dump(mode="json") for d in s.disturbances],
            "time_limit_s": s.time_limit_s,
            "settle_window_s": s.settle_window_s,
            "assumes": self.assumes,
            **({"notes": self.notes} if self.notes else {}),
            "sensor_preset": self.sensor_preset,
            "rules": self.rules,
            **_charged(self.cpu_request),
            "drive_w": self.drive_w,
            "total_w": self.total_w,
            "placement_tolerance_in": self.placement_tolerance_in,
            "cap_ranking": self.cap_ranking(),
            "ambient_c": self.ambient_c,
            "workers": self.workers,
            "wall_time_s": round(self.wall_time_s, 1),
            "vexsim": _version(),
        }

    def cap_ranking(self) -> str:
        """Order each cap by success rate, then mean endpoint error, then mean time, and say
        whether the order hangs on the cap. A few seeds shuffle controllers that are as good as
        each other: it flips only where the pairs say, surely, one thing under one cap and the
        other under the other."""
        caps = self.loaded.scenario.assume.voltage_cap
        if len(caps) < 2:
            return ""
        orders, trials = {}, {}
        for cap in caps:
            suffix = f" [cap={cap}]"
            ranked = []
            for loc, ctrl in self.combos():
                if not ctrl.endswith(suffix):
                    continue
                rows = self.rows_for(loc, ctrl)
                ran = [r for r in rows if not r.get("error")]
                if ran:
                    name = f"{loc} / {ctrl.removesuffix(suffix)}"
                    trials[cap, name] = rows
                    ranked.append(
                        (
                            -sum(r["success"] for r in rows) / len(rows),
                            np.mean([r["final_error_in"] for r in ran]),
                            np.mean([r["completion_time_s"] for r in ran]),
                            name,
                        )
                    )
            orders[cap] = [t[-1] for t in sorted(ranked)]
        one, other = (orders[cap] for cap in caps)
        if not one or set(one) != set(other):
            return "Cap comparison incomplete"
        by = "by success, mean final error and mean time"
        swapped = [
            (a, b) for a, b in combinations(one, 2) if other.index(a) > other.index(b)
        ]  # (a comes first under the one, b under the other)
        surely = [
            (a, b)
            for a, b in swapped
            if _ahead(trials[caps[0], a], trials[caps[0], b]) > 0
            and _ahead(trials[caps[1], a], trials[caps[1], b]) < 0
        ]
        if not swapped:
            said = f"Ranking unchanged {by}. "
        else:
            pairs = "; ".join(f"{a} and {b}" for a, b in surely or swapped)
            said = f"Ranking {'flips' if surely else 'unchanged but for chance'} {by}: "
            said += f"{pairs} change places{'' if surely else ', by no more than chance'}. "
        return said + " | ".join(f"{cap}: " + " > ".join(names) for cap, names in orders.items())

    def no_cpu(self) -> str:
        """Why there's no CPU to report of a benchmark that was asked for it ("": there is)."""
        if not self.cpu_request or self.cpu_trials:
            return ""
        if not self.executables:
            return "No PROS controllers to profile."
        return "No PROS trial ran to its end: there's no CPU to report."

    def write_cpu(self, folder: Path) -> dict:
        """Its PROS programs' CPU measurements beside trials.csv, and what they come to."""
        from vexsim.bridge.cpu import write_trials

        asked = [combo for combo in self.combos() if combo[1] in self.executables]
        self.cpu_summary = write_trials(
            folder, self.cpu_trials, asked=asked, seeds=self.seeds, **self.cpu_limits
        )
        return self.cpu_summary

    def combos(self) -> list[tuple[str, str]]:
        if self.pairs is not None:
            return list(self.pairs)
        return list(product(self.localizers, self.controllers))

    def rows_for(self, localizer: str, controller: str) -> list[dict]:
        return [
            r for r in self.rows if r["localizer"] == localizer and r["controller"] == controller
        ]

    def summary(self) -> list[dict]:
        return summarize(self.rows, self.combos())

    def worst(self, localizer: str, controller: str) -> dict | None:
        """The worst trial of a combination: failures first, then the largest final error."""
        return worst_of(self.rows_for(localizer, controller))


def _ahead(a: list[dict], b: list[dict]) -> int:
    """Which of two combinations' trials do better, on the same seeds: 1 for A, -1 for B, 0 where
    chance could have it either way. By success, or where that can't tell by final error, or by
    time, as ``cap_ranking`` orders them."""
    c = compare(a, b)
    if c.success.p < 0.05:
        return 1 if c.success.lost > c.success.gained else -1
    for name in ("final_error_in", "completion_time_s"):
        m = c.metric(name)
        if m is not None and (m.low > 0 or m.high < 0):
            return 1 if m.low > 0 else -1
    return 0


def summarize(rows: list[dict], combos: list[tuple[str, str]]) -> list[dict]:
    """Each combination's trials summed up: how many succeeded, timed out, gave up and crashed
    (stopped with an error: no success either), how they ended, and each metric's mean, median,
    p95 and max over the trials that have one (None where none does)."""
    out = []
    for loc, ctrl in combos:
        mine = [r for r in rows if r["localizer"] == loc and r["controller"] == ctrl]
        entry = {
            "localizer": loc,
            "controller": ctrl,
            "trials": len(mine),
            "success_rate": float(np.mean([r["success"] for r in mine])) if mine else math.nan,
            "timeouts": int(sum(r["timed_out"] for r in mine)),
            "gave_up": int(sum(bool(r.get("gave_up")) for r in mine)),
            "crashed": int(sum(bool(r.get("error")) for r in mine)),
            # how they ended: done while still moving, an estimate lost, a wall touched
            "moving": int(sum(bool(r.get("settled_while_moving")) for r in mine)),
            "lost": int(sum(bool(r.get("lost")) for r in mine)),
            "touching": int(sum(not r.get("perimeter_clear", True) for r in mine)),
            **{
                k: sum(r.get(k) is True for r in mine)
                for k in ("toggle_contact", "loader_contact", "line_crossed", "awp_perimeter_clear")
            },
            "awp_checked": sum(r.get("awp_perimeter_clear") is not None for r in mine),
            "line_checked": sum(r.get("line_crossed") is not None for r in mine),
            "reported": _counts(r.get("reported") or "" for r in mine),
        }
        for key, _ in SUMMARY_METRICS:
            values = np.array([r.get(key) for r in mine], dtype=float)
            values = values[~np.isnan(values)]
            if len(values) == 0:
                entry[key] = None
                continue
            entry[key] = {
                "mean": float(values.mean()),
                "median": float(np.median(values)),
                "p95": float(np.percentile(values, 95)),
                "max": float(values.max()),
            }
        out.append(entry)
    return out


def robot_spread(rows: list[dict], combos: list[tuple[str, str]]) -> list[dict]:
    """Within-robot and pooled sample deviations, kept separate for each comparison."""
    if not rows or "robot_seed" not in rows[0]:
        return []
    out = []
    for loc, ctrl in combos:
        samples = [r for r in rows if (r["localizer"], r["controller"]) == (loc, ctrl)]
        by_robot = {}
        for row in samples:
            by_robot.setdefault(row["robot_seed"], []).append(row)
        for robot, group in [(None, samples), *by_robot.items()]:
            entry = {
                "localizer": loc,
                "controller": ctrl,
                "robot_seed": robot,
                "trials": len(group),
            }
            for key in (
                "final_error_in",
                "final_heading_error_deg",
                "completion_time_s",
                "control_error_in",
            ):
                values = np.asarray([r.get(key) for r in group], dtype=float)
                values = values[np.isfinite(values)]
                entry[key + "_sd"] = float(np.std(values, ddof=1)) if len(values) > 1 else None
            out.append(entry)
    return out


def worst_of(rows: list[dict]) -> dict | None:
    """The worst of a combination's trials: failures first, then the largest final error. Of
    those that ran to their end: one that crashed would only crash again (None: all did)."""
    ran = [r for r in rows if not r.get("error")]
    return max(ran, key=lambda r: (not r["success"], r["final_error_in"]), default=None)


def trial_name(row: dict) -> str:
    """Which of its combination's trials a row is: its seed, or in a grid its robot's and run's."""
    if row.get("robot_seed") is None:
        return f"seed {row['seed']}"
    return f"robot {row['robot_seed']} run {row['run_seed']}"


def _kind(error: str) -> str:
    """An error but for its numbers (not its line's), which may be this one trial's."""
    number = r"(line )?[-+]?\d[\d.]*"
    return re.sub(number, lambda m: m[0] if m[1] else "#", error.splitlines()[0])


def crash_notes(rows: list[dict]) -> list[str]:
    """The trials that stopped with an error, a line for each combination and kind of error: how
    many, which ones, and why (the first one's first line: trials.csv has the rest)."""
    found: dict[tuple[str, str, str], tuple[str, list[str]]] = {}
    for row in rows:
        if row.get("error"):
            key = row["localizer"], row["controller"], _kind(row["error"])
            first = row["error"].splitlines()[0]
            found.setdefault(key, (first, []))[1].append(trial_name(row))
    notes = []
    for (loc, ctrl, _), (why, which) in found.items():
        trials = sum((r["localizer"], r["controller"]) == (loc, ctrl) for r in rows)
        some = ", ".join(which[:5]) + (f" and {len(which) - 5} more" if len(which) > 5 else "")
        notes.append(f"{loc} / {ctrl} in {len(which)} of {trials} trials ({some}): {why}")
    return notes


def check_grid(robot_seeds: Sequence[int] | None, run_seeds: Sequence[int] | None) -> None:
    """Raises ValueError unless they're a grid's: robots' seeds and runs', none twice."""
    for axis in (robot_seeds, run_seeds):
        if (
            not axis
            or any(type(n) is not int or n < 0 for n in axis)
            or len(set(axis)) != len(axis)
        ):
            raise ValueError("give two lists of unique, nonnegative robot and run seeds")


def run_bench(
    scenario_path: str | os.PathLike[str],
    seeds: Sequence[int] = (),
    *,
    cpu: dict | None = None,
    rules: Rules | None = None,
    robot_seeds: Sequence[int] | None = None,
    run_seeds: Sequence[int] | None = None,
    localizers: Sequence[str] | None = None,
    controllers: Sequence[str] | None = None,
    workers: int | None = None,
    progress: Callable[[int, int], None] | None = None,
    log: Callable[[str], None] | None = None,
    isolate: bool = False,
) -> BenchResult:
    """Run every seed x localizer x controller. A grid, ``robot_seeds`` by ``run_seeds`` or the
    scenario's own, runs in place of ``seeds``. ``workers=1`` runs in this process, unless told
    to ``isolate`` it: a trial can then crash hard without ending this one. A trial that stops
    with an error is a row with that ``error`` and no numbers, and the others go on: ``log``
    hears each error as a combination first meets it. Raises ConfigError when the robot or the
    field doesn't load, or the scenario can't vary the field as it asks (before any trial runs),
    and BenchError when there's nothing to show."""
    path = str(Path(scenario_path).resolve())
    # Give every worker the same validated scenario, including a CLI profile override.
    loaded = load_scenario(path)
    if rules is not None:
        loaded.scenario = loaded.scenario.model_copy(update={"rules": rules})
    if robot_seeds is None and run_seeds is None:
        robot_seeds, run_seeds = loaded.scenario.robot_seeds, loaded.scenario.run_seeds
    if robot_seeds is not None or run_seeds is not None:
        check_grid(robot_seeds, run_seeds)
        cases = list(product(robot_seeds, run_seeds))
        seeds = [pair_id(robot, run) for robot, run in cases]
    else:
        if not seeds:
            raise ValueError("give seeds or a robot_seeds by run_seeds grid")
        cases = [(None, seed) for seed in seeds]
    config = load_robot(loaded.path(loaded.scenario.robot), rules=loaded.scenario.rules)
    tolerance, field_used, field_config = 0.0, None, FieldConfig()
    notes = []
    if loaded.scenario.field:  # each trial loads it: its errors here, not in a worker
        where = loaded.path(loaded.scenario.field)
        field_config = load_field(where)
        tolerance, field_used = field_config.placement_tolerance_in, _used(where, field_config)
        problems = placement_problems(field_config, loaded.scenario.randomize)
        if any(problem.severity == "error" for problem in problems):
            raise ConfigError(path, problems)
        notes = [problem.message for problem in problems]
    moved = start_problems(config, field_config, loaded.scenario.start)
    notes += [problem.message for problem in moved]
    all_locs = available_localizers(loaded, config)
    locs = list(localizers) if localizers else all_locs
    unknown = set(locs) - set(all_locs)
    if unknown:
        raise ValueError(f"unknown localizers {sorted(unknown)} (scenario has {all_locs})")
    names = [c.name for c in loaded.controllers]
    ctrls = list(controllers) if controllers else names
    unknown = set(ctrls) - set(names)
    if unknown:
        raise ValueError(f"unknown controllers {sorted(unknown)} (scenario has {names})")
    asked = [c for c in loaded.controllers if c.name in ctrls]
    if note := blind_gps(config, field_config, locs, asked):
        notes.append(note)
    for note in notes if log else ():
        log(f"note: {note}")

    # PROS-project controllers localize themselves: one combination each, built once here
    # (the workers only run the executable). vexsim's own motions are vexsim's project, with
    # the motions library as an export copies it.
    executables = {}
    for c in loaded.controllers:
        if c.native and c.name in ctrls:
            from vexsim.bridge.build import BuildError, build_project
            from vexsim.bridge.cpu import refusal

            try:
                if c.kind == MOTIONS_KIND:
                    why = why_not(config)
                    if why:
                        raise ValueError(f"controller {c.name!r}: {why}")
                    built = build_project(MOTIONS_PROJECT, motions=True)
                else:
                    built = build_project(loaded.path(c.project))
            except BuildError as exc:  # none of its trials could run
                raise BenchError(f"controller {c.name!r} doesn't build: {exc}") from None
            executables[c.name] = str(built.executable)
            if why := refusal(cpu, built.executable):
                raise BenchError(f"controller {c.name!r}: {why}")
    pairs = []
    for c in ctrls:
        pairs += [(ROBOT_CODE, c)] if c in executables else [(loc, c) for loc in locs]
    jobs = [
        (loaded, run, loc, names.index(c), executables.get(c), robot, cpu)
        for robot, run in cases
        for loc, c in pairs
    ]
    workers = workers or default_workers(bool(executables and cpu and cpu["mode"] == "measure"))
    started = time.perf_counter()
    found: dict[int, dict] = {}
    told = set()

    def done(index: int, row: dict | WorkerDied) -> None:
        if isinstance(row, WorkerDied):
            row = _crashed(jobs[index], row)
        found[index] = row
        if row["error"] and log:
            combo = f"{row['localizer']} / {row['controller']}"
            if (combo, _kind(row["error"])) not in told:
                told.add((combo, _kind(row["error"])))
                log(f"{combo}, {trial_name(row)}, stopped with an error: {row['error']}")
        if progress:
            progress(len(found), len(jobs))

    isolate = isolate or workers > 1
    if not isolate:
        for index, job in enumerate(jobs):
            done(index, _job(job))
    else:
        run_jobs(_job, jobs, workers, done)
    rows = [found[index] for index in range(len(jobs))]
    if all(row["error"] for row in rows):
        first, *others = crash_notes(rows)
        last_lines = rows[0]["error"].splitlines()[1:]  # (robot code's: of the first)
        said = ["every trial stopped with an error:", first, *last_lines, *others]
        raise BenchError("\n".join(said))
    cpu_trials = [
        dict(
            run=row["localizer"],
            setting=row["controller"],
            seed=row["seed"],
            error_in=row["loc_error_final_in"],
            profile=row.pop("_cpu"),
        )
        for row in rows
        if "_cpu" in row
    ]
    assumes = config_assumptions(config)
    if loaded.scenario.assume.voltage_cap:
        assumes["motor.voltage_cap"] = " / ".join(loaded.scenario.assume.voltage_cap)
        assumes.pop("motor_5_5w.voltage_cap", None)
    return BenchResult(
        cpu_request=cpu,
        cpu_trials=cpu_trials,
        scenario_path=Path(path),
        loaded=loaded,
        seeds=list(seeds),
        robot_seeds=list(robot_seeds) if robot_seeds is not None else None,
        run_seeds=list(run_seeds) if run_seeds is not None else None,
        localizers=locs,
        controllers=ctrls,
        controller_settings=_settings(loaded, config, ctrls),
        rows=rows,
        wall_time_s=time.perf_counter() - started,
        workers=workers,
        isolated=isolate,
        executables=executables,
        pairs=pairs,
        assumes=assumes,
        notes=notes,
        robot_used=_used(loaded.path(loaded.scenario.robot), config),
        field_used=field_used,
        sensor_preset=preset_label(config, loaded.scenario.noise),
        rules=config.rules,
        total_w=config.total_w,
        drive_w=config.drive_w,
        placement_tolerance_in=tolerance,
        ambient_c=resolve_params(config.overrides).thermal.ambient_c,
    )
