"""Monte-Carlo benchmark: every seed x localizer x controller, in parallel worker processes."""

from __future__ import annotations

import math
import os
import time
from collections.abc import Callable, Sequence
from concurrent.futures import as_completed
from dataclasses import asdict, dataclass, field
from itertools import product
from pathlib import Path

import numpy as np

from vexsim.bench.motions import KIND as MOTIONS_KIND
from vexsim.bench.motions import PROJECT as MOTIONS_PROJECT
from vexsim.bench.motions import robot_options, why_not
from vexsim.bench.scenario import CONTROLLER_KINDS, LoadedScenario, load_scenario
from vexsim.bench.trial import (
    ROBOT_CODE,
    available_localizers,
    builtin_options,
    make_controller,
    pair_id,
    run_trial,
)
from vexsim.config.loader import load_field, load_robot
from vexsim.config.robot import Rules
from vexsim.devices.specs import preset_label
from vexsim.physics.params import config_assumptions, resolve_params
from vexsim.workers import default_workers, process_pool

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


def _counts(words) -> dict[str, int]:
    """How often each word came up (none of the empty ones), the commonest first."""
    found: dict[str, int] = {}
    for word in words:
        if word:
            found[word] = found.get(word, 0) + 1
    return dict(sorted(found.items(), key=lambda item: -item[1]))


def _version() -> str:
    from importlib.metadata import PackageNotFoundError, version

    try:
        return version("vexsim")
    except PackageNotFoundError:
        return "unknown"


def _job(args: tuple) -> dict:
    """Run one trial in a worker. Top-level so it pickles for spawned processes (Windows)."""
    loaded, seed, localizer, controller_index, executable, robot_seed, cpu = args
    controller = loaded.controllers[controller_index]
    trial = run_trial(
        loaded, seed, localizer, controller, executable=executable, robot_seed=robot_seed, cpu=cpu
    )
    row = trial.row()
    if trial.cpu:
        row["_cpu"] = trial.cpu
    return row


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
    cpu_trials: list[dict] = field(default_factory=list)
    cpu_summary: dict = field(default_factory=dict)
    cpu_limits: dict = field(default_factory=dict)
    wall_time_s: float = 0.0
    workers: int = 1
    executables: dict[str, str] = field(default_factory=dict)  # PROS-project controllers, built
    pairs: list[tuple[str, str]] | None = None  # (localizer, controller) combinations run
    # what its trials assumed of what nobody has measured (motor.zero_voltage, ...)
    assumes: dict[str, str] = field(default_factory=dict)
    ambient_c: float = math.nan  # the motors' surroundings, as the robot's config has them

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
            "assumes": self.assumes,
            "sensor_preset": self.sensor_preset,
            "rules": self.rules,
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
        """Order each cap by success rate, then mean endpoint error, then mean time."""
        caps = self.loaded.scenario.assume.voltage_cap
        if len(caps) < 2:
            return ""
        orders = {}
        for cap in caps:
            suffix = f" [cap={cap}]"
            ranked = []
            for loc, ctrl in self.combos():
                if not ctrl.endswith(suffix):
                    continue
                rows = self.rows_for(loc, ctrl)
                if rows:
                    ranked.append(
                        (
                            -sum(r["success"] for r in rows) / len(rows),
                            np.mean([r["final_error_in"] for r in rows]),
                            np.mean([r["completion_time_s"] for r in rows]),
                            f"{loc} / {ctrl.removesuffix(suffix)}",
                        )
                    )
            orders[cap] = [t[-1] for t in sorted(ranked)]
        if not all(orders.values()) or set(orders[caps[0]]) != set(orders[caps[1]]):
            return "Cap comparison incomplete"
        status = "unchanged" if orders[caps[0]] == orders[caps[1]] else "flips"
        return f"Ranking {status} by success, mean final error and mean time. " + " | ".join(
            f"{cap}: " + " > ".join(names) for cap, names in orders.items()
        )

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

    def worst(self, localizer: str, controller: str) -> dict:
        """The worst trial of a combination: failures first, then the largest final error."""
        return worst_of(self.rows_for(localizer, controller))


def summarize(rows: list[dict], combos: list[tuple[str, str]]) -> list[dict]:
    """Each combination's trials summed up: how many succeeded, timed out and gave up, how they
    ended, and each metric's mean, median, p95 and max (None where no trial has one)."""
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


def worst_of(rows: list[dict]) -> dict:
    """The worst of a combination's trials: failures first, then the largest final error."""
    return max(rows, key=lambda r: (not r["success"], r["final_error_in"]))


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
) -> BenchResult:
    """Run every seed x localizer x controller. ``workers=1`` runs in this process. Raises
    ConfigError when the robot or the field doesn't load (before any trial runs)."""
    path = str(Path(scenario_path).resolve())
    # Give every worker the same validated scenario, including a CLI profile override.
    loaded = load_scenario(path)
    if rules is not None:
        loaded.scenario = loaded.scenario.model_copy(update={"rules": rules})
    if robot_seeds is None and run_seeds is None:
        robot_seeds, run_seeds = loaded.scenario.robot_seeds, loaded.scenario.run_seeds
    if robot_seeds is not None or run_seeds is not None:
        for axis in (robot_seeds, run_seeds):
            if (
                not axis
                or any(type(n) is not int or n < 0 for n in axis)
                or len(set(axis)) != len(axis)
            ):
                raise ValueError("give two lists of unique, nonnegative robot and run seeds")
        cases = list(product(robot_seeds, run_seeds))
        seeds = [pair_id(robot, run) for robot, run in cases]
    else:
        if not seeds:
            raise ValueError("give seeds or a robot_seeds by run_seeds grid")
        cases = [(None, seed) for seed in seeds]
    config = load_robot(loaded.path(loaded.scenario.robot), rules=loaded.scenario.rules)
    tolerance = 0.0
    if loaded.scenario.field:  # each trial loads it: its errors here, not in a worker
        tolerance = load_field(loaded.path(loaded.scenario.field)).placement_tolerance_in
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

    # PROS-project controllers localize themselves: one combination each, built once here
    # (the workers only run the executable). vexsim's own motions are vexsim's project, with
    # the motions library as an export copies it.
    executables = {}
    for c in loaded.controllers:
        if c.native and c.name in ctrls:
            from vexsim.bridge.build import build_project

            if c.kind == MOTIONS_KIND:
                why = why_not(config)
                if why:
                    raise ValueError(f"controller {c.name!r}: {why}")
                built = build_project(MOTIONS_PROJECT, motions=True)
            else:
                built = build_project(loaded.path(c.project))
            executables[c.name] = str(built.executable)
    pairs = []
    for c in ctrls:
        pairs += [(ROBOT_CODE, c)] if c in executables else [(loc, c) for loc in locs]
    jobs = [
        (loaded, run, loc, names.index(c), executables.get(c), robot, cpu)
        for robot, run in cases
        for loc, c in pairs
    ]
    workers = workers or default_workers()
    started = time.perf_counter()
    rows: list[dict] = []
    if workers == 1:
        for i, job in enumerate(jobs):
            rows.append(_job(job))
            if progress:
                progress(i + 1, len(jobs))
    else:
        with process_pool(workers) as pool:
            futures = [pool.submit(_job, job) for job in jobs]
            for i, future in enumerate(as_completed(futures)):
                rows.append(future.result())
                if progress:
                    progress(i + 1, len(jobs))
    order = {(s, loc, c): k for k, (s, (loc, c)) in enumerate(product(seeds, pairs))}
    rows.sort(key=lambda r: order[(r["seed"], r["localizer"], r["controller"])])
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
        executables=executables,
        pairs=pairs,
        assumes=assumes,
        sensor_preset=preset_label(config, loaded.scenario.noise),
        rules=config.rules,
        total_w=config.total_w,
        drive_w=config.drive_w,
        placement_tolerance_in=tolerance,
        ambient_c=resolve_params(config.overrides).thermal.ambient_c,
    )
