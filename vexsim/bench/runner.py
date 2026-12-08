"""Monte-Carlo benchmark: every seed x localizer x controller, in parallel worker processes."""

from __future__ import annotations

import math
import os
import time
from collections.abc import Callable, Sequence
from concurrent.futures import as_completed
from dataclasses import dataclass, field
from functools import lru_cache
from itertools import product
from pathlib import Path

import numpy as np

from vexsim.bench.motions import KIND as MOTIONS_KIND
from vexsim.bench.motions import PROJECT as MOTIONS_PROJECT
from vexsim.bench.motions import why_not
from vexsim.bench.scenario import LoadedScenario, load_scenario
from vexsim.bench.trial import ROBOT_CODE, available_localizers, run_trial
from vexsim.config.loader import load_field, load_robot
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
    ("loc_error_final_in", "localization error at end (in)"),
    ("loc_error_per_100in", "localization error per 100 in"),
    ("energy_j", "energy (J)"),
    ("peak_motor_temp_c", "peak motor temperature (C)"),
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


@lru_cache(maxsize=8)
def _loaded(path: str) -> LoadedScenario:
    return load_scenario(path)


def _job(args: tuple[str, int, str, int, str | None]) -> dict:
    """Run one trial in a worker. Top-level so it pickles for spawned processes (Windows)."""
    path, seed, localizer, controller_index, executable = args
    loaded = _loaded(path)
    controller = loaded.controllers[controller_index]
    return run_trial(loaded, seed, localizer, controller, executable=executable).row()


@dataclass
class BenchResult:
    scenario_path: Path
    loaded: LoadedScenario
    seeds: list[int]
    localizers: list[str]
    controllers: list[str]
    rows: list[dict] = field(default_factory=list)
    wall_time_s: float = 0.0
    workers: int = 1
    executables: dict[str, str] = field(default_factory=dict)  # PROS-project controllers, built
    pairs: list[tuple[str, str]] | None = None  # (localizer, controller) combinations run
    # what its trials assumed of what nobody has measured (motor.zero_voltage, ...)
    assumes: dict[str, str] = field(default_factory=dict)
    ambient_c: float = math.nan  # the motors' surroundings, as the robot's config has them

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
            "combinations": [list(c) for c in self.combos()],
            "assumes": self.assumes,
            "ambient_c": self.ambient_c,
            "workers": self.workers,
            "wall_time_s": round(self.wall_time_s, 1),
            "vexsim": _version(),
        }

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
    """Each combination's trials summed up: how many succeeded and timed out, how they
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
            # how they ended: done while still moving, an estimate lost, a wall touched
            "moving": int(sum(bool(r.get("settled_while_moving")) for r in mine)),
            "lost": int(sum(bool(r.get("lost")) for r in mine)),
            "touching": int(sum(not r.get("perimeter_clear", True) for r in mine)),
            "reported": _counts(r.get("reported") or "" for r in mine),
        }
        for key, _ in SUMMARY_METRICS:
            values = np.array([r[key] for r in mine], dtype=float)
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


def worst_of(rows: list[dict]) -> dict:
    """The worst of a combination's trials: failures first, then the largest final error."""
    return max(rows, key=lambda r: (not r["success"], r["final_error_in"]))


def run_bench(
    scenario_path: str | os.PathLike[str],
    seeds: Sequence[int],
    *,
    localizers: Sequence[str] | None = None,
    controllers: Sequence[str] | None = None,
    workers: int | None = None,
    progress: Callable[[int, int], None] | None = None,
) -> BenchResult:
    """Run every seed x localizer x controller. ``workers=1`` runs in this process. Raises
    ConfigError when the robot or the field doesn't load (before any trial runs)."""
    path = str(Path(scenario_path).resolve())
    loaded = _loaded(path)
    config = load_robot(loaded.path(loaded.scenario.robot))
    if loaded.scenario.field:  # each trial loads it: its errors here, not in a worker
        load_field(loaded.path(loaded.scenario.field))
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
    jobs = [(path, s, loc, names.index(c), executables.get(c)) for s in seeds for loc, c in pairs]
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
    order = {
        (s, loc, c): k
        for k, (_, s, loc, c) in enumerate((j[0], j[1], j[2], names[j[3]]) for j in jobs)
    }
    rows.sort(key=lambda r: order[(r["seed"], r["localizer"], r["controller"])])
    return BenchResult(
        scenario_path=Path(path),
        loaded=loaded,
        seeds=list(seeds),
        localizers=locs,
        controllers=ctrls,
        rows=rows,
        wall_time_s=time.perf_counter() - started,
        workers=workers,
        executables=executables,
        pairs=pairs,
        assumes=config_assumptions(config),
        ambient_c=resolve_params(config.overrides).thermal.ambient_c,
    )
