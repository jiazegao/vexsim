"""Runs the marks of the plan's phases 18 to 25 again (PLAN.md, sections 20 and 21): each with what
it asks, the number it comes to now, and whether that meets it.

    python examples/scripts/plan_marks.py                  # every mark, on 40 seeds
    python examples/scripts/plan_marks.py 18.2 24          # one, or a phase's
    python examples/scripts/plan_marks.py --seeds 100      # as many as the plan's own numbers have
    python examples/scripts/plan_marks.py --list           # what checks each mark, the tests' too

Most are about the S-curve of examples/scenarios/s_curve.yaml: left alone, shoved, or blocked. Its
variants are made from that one file, so they're the same trials but for what they change.
``--scenarios FOLDER`` writes them out, to open in the app or give ``vexsim bench``.

To see what a change of yours does to them, keep the trials from before it (``--out before``),
then run ``--against before``. ``vexsim bench compare before/clean after/clean`` has the rest.

A mark that isn't met is said to be, and the script goes on: with few seeds, one close to its
target can come out either way. Needs g++, and LemLib is fetched on the first run.
"""

from __future__ import annotations

import argparse
import copy
import math
import statistics
import subprocess
import sys
import tempfile
import time
from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass
from functools import cached_property
from itertools import product
from pathlib import Path

import exported_motions
import numpy as np
import python_motions
import sensor_checks
import yaml

from vexsim.bench.compare import Comparison, compare, read_run
from vexsim.bench.report import write_csv, write_settings
from vexsim.bench.runner import run_bench
from vexsim.config.yaml_io import load_yaml_file
from vexsim.workers import default_workers, process_pool

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = ROOT / "examples" / "scenarios"
PUBLISHED = ROOT / "docs" / "benchmarks" / "s_curve_100"
WHEELS = "tracking wheels + IMU"

# --- the S-curve's variants ----------------------------------------------------------------------


def block(at_s: float) -> dict:
    """Held back by 50 N for a second, in place of the shove."""
    return {
        "disturbances": [{"type": "push", "at_s": at_s, "duration_s": 1.0, "force_n": [-50, 0]}]
    }


def motions(name: str, **options) -> dict:
    return {"name": name, "kind": "vexsim_motions", "options": options}


PURSUIT, LTV, RAMSETE = "pure pursuit", "LTV", "RAMSETE"  # as s_curve.yaml names them
OLD_GAIN = motions("RAMSETE at the old gain", ltv=False, b=2.0)
LIMITS = (12.9, 20, 25, 30, 40)  # in/s^2
HALVES = [motions("a stop between", split=2, endVelocity=0), motions("on", split=2, endVelocity=20)]
IN_HALVES = {"task": {"waypoints": [[-40, -20], [-10, -20], [0, -5], [10, 10], [40, 10]]}}
IDEAL = {"noise": "ideal", "randomize": {"start_xy_in": 0.0, "start_heading_deg": 0.0}}
ALONE = {"disturbances": []}
VARIANTS: dict[str, tuple[str, dict, list[dict]]] = {
    # name: what it is, what it changes of s_curve.yaml, and what it runs besides its followers
    # (or, for the last three, in their place)
    "ideal": ("left alone, with ideal sensors, put down exactly", {**ALONE, **IDEAL}, []),
    "clean": ("left alone", ALONE, []),
    "shoved": ("shoved half way, as the scenario has it", {}, [OLD_GAIN]),
    "early_block": ("held back from 0.5 to 1.5 s", block(0.5), []),
    "late_block": ("held back from 2.2 to 3.2 s, as section 30 has it", block(2.2), []),
    # Phase 18's motions took 4.5 s. Today's are all but over at 3 s.
    "later_block": ("held back from 3 to 4 s, as phase 18 has it", block(3.0), []),
    "turning_limits": (
        "shoved, at five turning limits",
        {},
        [motions(f"{limit:g} in/s^2", maxLateralAccel=limit) for limit in LIMITS],
    ),
    "halves": ("left alone, in two halves", {**ALONE, **IN_HALVES}, HALVES),
    "halves_shoved": ("shoved, in two halves", IN_HALVES, HALVES),
}
FOLLOWED = ("ideal", "clean", "shoved", "early_block", "late_block", "later_block")
# Which of two controllers is thrown further hangs on where in a bend a block finds them, so a
# single one says little of them. These are for LTV and RAMSETE alone
BLOCKS = {f"block_{at:g}": at for at in (1.0, 1.4, 1.8, 2.6)}
for _name, _at in BLOCKS.items():
    VARIANTS[_name] = (f"held back from {_at:g} to {_at + 1:g} s", block(_at), [])


def variant(name: str) -> dict:
    """The scenario, as its file would hold it: s_curve.yaml, but for what the variant changes."""
    what, changes, controllers = VARIANTS[name]
    data = copy.deepcopy(load_yaml_file(SCENARIOS / "s_curve.yaml"))
    for key, value in changes.items():
        data[key] = {**data[key], **value} if isinstance(value, dict) else value
    if name in FOLLOWED or name in BLOCKS:
        followers = (LTV, RAMSETE) if name in BLOCKS else (PURSUIT, LTV, RAMSETE)
        controllers = [c for c in data["controllers"] if c["name"] in followers] + controllers
    robot = (SCENARIOS / data["robot"]).resolve().as_posix()
    return {
        **data,
        "name": f"S-curve, {what}",
        "description": "Made from examples/scenarios/s_curve.yaml by plan_marks.py.",
        "robot": robot,
        "localizers": [WHEELS],
        "controllers": controllers,
    }


def write_variants(folder: Path) -> None:
    folder.mkdir(parents=True, exist_ok=True)
    for name in VARIANTS:
        text = yaml.safe_dump(variant(name), sort_keys=False, allow_unicode=True)
        (folder / f"s_curve_{name}.yaml").write_text(text, encoding="utf-8", newline="\n")


class Runs:
    """The benchmarks the marks ask for, each run once, when the first one does."""

    def __init__(self, folder: Path, seeds: range, workers: int, out: Path | None, against):
        self.folder, self.seeds, self.workers = folder, seeds, workers
        self.out, self.against = out, against
        self.trials: dict[str, dict[str, list[dict]]] = {}
        write_variants(folder)

    def bench(self, name: str, path: Path | None = None):
        path = path or self.folder / f"s_curve_{name}.yaml"
        result = run_bench(path, list(self.seeds), workers=self.workers, isolate=True, log=note)
        note(f"{name}: {len(result.rows)} trials in {result.wall_time_s:.0f} s")
        if self.out:
            (self.out / name).mkdir(parents=True, exist_ok=True)
            write_csv(self.out / name / "trials.csv", result.rows)
            write_settings(self.out / name / "bench.json", result)
        return result

    def of(self, name: str, controller: str) -> list[dict]:
        """A variant's trials of one controller."""
        if name not in self.trials:
            result = self.bench(name)
            self.trials[name] = {c: result.rows_for(loc, c) for loc, c in result.combos()}
        return self.trials[name][controller]

    def before(self, name: str, controller: str) -> list[dict] | None:
        """The same trials from before a change: ``--against``'s, or for the shoved S-curve the
        published ones."""
        if self.against:
            return read_run(self.against / name).pick(controller)[1]
        return read_run(PUBLISHED).pick(controller)[1] if name == "shoved" else None

    @cached_property
    def drift(self) -> dict:
        cases = ("uncalibrated", "calibrated")
        return sensor_checks.drifts(self.seeds, cases, self.workers)


def note(line: str) -> None:
    print(f"  {line}", file=sys.stderr, flush=True)


# --- the marks -----------------------------------------------------------------------------------


@dataclass(frozen=True)
class Mark:
    number: str
    asks: str
    measure: Callable[[Runs], tuple[bool | None, str]]  # met (None: no target), and the numbers
    slow: bool = False  # only when it's asked for by its number


MARKS: list[Mark] = []


def mark(number: str, asks: str, **how):
    def keep(measure):
        MARKS.append(Mark(number, asks, measure, **how))
        return measure

    return keep


def mean(rows: list[dict], key: str) -> float:
    return statistics.mean(row[key] for row in rows)


def p95(rows: list[dict], key: str) -> float:
    return float(np.percentile([row[key] for row in rows], 95))


def rate(rows: list[dict]) -> float:
    return sum(row["success"] for row in rows) / len(rows)


def change(c: Comparison, metric: str) -> str:
    m = c.metric(metric)
    return f"{m.diff:+.3f} [{m.low:+.3f}, {m.high:+.3f}]"


def broken(c: Comparison) -> str:
    """The rules of 19.3 that B breaks against A, in short."""
    found = [f"{rule.name} ({rule.detail})" for rule in c.rules if not rule.holds]
    return "; ".join(found) or "none"


def ends_as_near(c: Comparison) -> bool:
    """19.3's rules for the final error, B's against A's."""
    m = c.metric("final_error_in")
    return m.high <= 0.15 and m.p95_change <= 0.30


@mark("18.1", "left alone with ideal sensors, it ends within 0.5 in at p95")
def _(runs: Runs):
    near = {c: p95(runs.of("ideal", c), "final_error_in") for c in (LTV, RAMSETE)}
    return max(near.values()) <= 0.5, ", ".join(f"{c} {x:.3f} in" for c, x in near.items())


@mark("18.1", "...its settle adding 0.25 s or less to the plan on average")
def _(runs: Runs):
    planned, _ = exported_motions.plan(variant("ideal")["robot"], "S-curve")
    late = {c: mean(runs.of("ideal", c), "completion_time_s") - planned for c in (LTV, RAMSETE)}
    said = ", ".join(f"{c} {s:+.3f} s" for c, s in late.items())
    return late[LTV] <= 0.25, f"{said}, of {planned:.2f} s (judged by LTV, the default)"


@mark("18.1", "no variant of the S-curve is SETTLED while it moves (over 2 in/s or 10°/s)")
def _(runs: Runs):
    rows = [r for name, c in product(FOLLOWED, (LTV, RAMSETE)) for r in runs.of(name, c)]
    settled = [row for row in rows if row["reported"] == "SETTLED"]
    fastest = max(row["exit_speed_in_s"] for row in settled)
    moving = sum(row["settled_while_moving"] for row in settled)
    return not moving, f"{moving} of {len(settled)}, the fastest at {fastest:.2f} in/s"


@mark("18.2", "blocked late, it succeeds at least as often as pure pursuit")
def _(runs: Runs):
    """Each blocked two thirds of the way through its run, which takes LTV 3.3 s and pure pursuit
    4.6. At the other's time a block is another one: from 2.2 s it catches pure pursuit side on in
    the last bend, and from 3 s it outlasts LTV and pushes the robot away after it has ended."""
    trials = {
        (c, at): rate(runs.of(name, c))
        for name, at in (("late_block", 2.2), ("later_block", 3))
        for c in (LTV, RAMSETE, PURSUIT)
    }
    said = ", ".join(f"{c} from {at:g} s {share:.0%}" for (c, at), share in trials.items())
    met = trials[LTV, 2.2] >= trials[PURSUIT, 3]
    return met, f"{said} (judged: LTV from 2.2 s, pure pursuit from 3 s)"


@mark("18.2", "blocked for a second, it ends SETTLED or STALLED, never done far short")
def _(runs: Runs):
    rows = [r for c in (LTV, RAMSETE) for r in runs.of("late_block", c)]
    words = Counter(row["reported"] for row in rows)
    off = max((r["control_error_in"] for r in rows if r["reported"] == "SETTLED"), default=0.0)
    said = ", ".join(f"{word} {n}" for word, n in words.most_common())
    met = words.keys() <= {"SETTLED", "STALLED"} and off <= 1.5  # (its wide window)
    return met, f"{said}, the furthest SETTLED one {off:.2f} in off by its own account"


@mark("18.3", "shoved, RAMSETE's control error is under 0.985 in, what it was before phase 18")
def _(runs: Runs):
    """With the gain it had then, b = 2 (a b_bar of 0.19), it ends as near now: the settle sees to
    that. So what the gain does is said too."""
    error = mean(runs.of("shoved", RAMSETE), "control_error_in")
    c = compare(runs.of("shoved", OLD_GAIN["name"]), runs.of("shoved", RAMSETE))
    said = f"control error {change(c, 'control_error_in')} in"
    return error < 0.985, (
        f"{error:.3f} in; against the gain it had: {said}, time {change(c, 'completion_time_s')} s"
    )


@mark("18.3", "blocked early, it succeeds on 75% of the seeds or more")
def _(runs: Runs):
    won = {c: rate(runs.of("early_block", c)) for c in (LTV, RAMSETE)}
    return min(won.values()) >= 0.75, ", ".join(f"{c} {share:.0%}" for c, share in won.items())


@mark("19.1", "the published S-curve is what these motions do")
def _(runs: Runs):
    published, said, met = read_run(PUBLISHED), [], True
    for controller, name in ((PURSUIT, f"{WHEELS} / {PURSUIT}"), (LTV, LTV), (RAMSETE, RAMSETE)):
        theirs = {int(r["seed"]): float(r["final_error_in"]) for r in published.pick(name)[1]}
        off = [
            abs(r["final_error_in"] - theirs[r["seed"]])
            for r in runs.of("shoved", controller)
            if r["seed"] in theirs
        ]
        met &= bool(off) and max(off) < 0.05
        said.append(f"{controller} {max(off, default=math.nan):.3f} in")
    return met, f"on a seed of both, the most a final error differs: {', '.join(said)}"


@mark("19.2", "control and localization error bound the final error on every trial")
def _(runs: Runs):
    rows = [r for name in FOLLOWED for r in _all(runs, name)]
    over = max(r["final_error_in"] - r["control_error_in"] - r["loc_error_final_in"] for r in rows)
    return over <= 1e-6, f"{len(rows)} trials, over by {max(over, 0):.1g} in at most"


def _all(runs: Runs, name: str) -> list[dict]:
    runs.of(name, LTV)
    return [row for rows in runs.trials[name].values() for row in rows]


@mark("19.4", "no Python motion is SETTLED above its stop speed")
def _(runs: Runs):
    robots = [str(python_motions.ROBOTS / f"{name}.yaml") for name in python_motions.NAMES]
    jobs = list(product(robots, python_motions.MOTIONS, range(10), (False,)))
    with process_pool(runs.workers) as pool:
        rows = list(pool.map(python_motions.trial, jobs, chunksize=8))
    rows = [row for row in rows if row["result"] == "SETTLED"]
    rows += [
        {"moving": row["settled_while_moving"]}
        for name in FOLLOWED
        for row in runs.of(name, PURSUIT)
        if row["reported"] == "SETTLED"
    ]
    moving = sum(bool(row["moving"]) for row in rows)
    return not moving, f"{moving} of {len(rows)}: nine motions on four robots, and pure pursuit"


@mark("19.5", "a team's left_start in a sweep reports each step, the time, the walls and the line")
def _(runs: Runs):
    """The route of tests/teamproject.py (what's left of 1239E's), on the game's field with a line
    across the middle, put down 0.5 in and 1 degree off."""
    from vexsim.app import results
    from vexsim.app.sweeps import run_sweep, summary_lines

    class Report:
        def __call__(self, line):
            note(line)

        def progress(self, done, total):
            pass

        def item(self, data):
            pass

    root = runs.folder / "team"
    command = [sys.executable, "-m", "tests.teamproject", str(root)]
    subprocess.run(command, cwd=ROOT, check=True, capture_output=True)
    field = root / "fields" / "v5rc_override.yaml"
    data = load_yaml_file(field)
    data["elements"].append({"type": "autonomous_line", "pos_in": [0, 0], "heading_deg": 90})
    field.write_text(yaml.safe_dump(data), encoding="utf-8")
    run = {
        "name": "Left start",
        "robot": "robots/lemlib_example.yaml",
        "program": "pros_projects/team",
        "route": "pros_projects/team/routes/left_start.yaml",
        "field": "fields/v5rc_override.yaml",
        "start": [60, 0, 0],
    }
    (root / ".vexsim").mkdir()
    launch = yaml.safe_dump({"version": 1, "configurations": [run]})
    (root / ".vexsim" / "launch.yaml").write_text(launch, encoding="utf-8")
    sweep = {
        "name": "left_start",
        "runs": ["Left start"],
        "seeds": len(runs.seeds),
        "first_seed": runs.seeds.start,
        "placement_sd": [0.5, 0.5, 1.0],
        "max_seconds": 20,
    }
    params = {"sweep": sweep, "root": str(root), "results": str(root / "results")}
    done = run_sweep({**params, "workers": runs.workers}, Report())
    summary = results.read_result(root / "results", done["id"])["summary"]
    (group,) = summary
    n = len(runs.seeds)
    told = group["finished"] == group["awp_checked"] == group["line_checked"] == n
    told &= all(sum(step["results"].values()) == n for step in group["steps"])
    return told, "\n".join(line.strip() for line in summary_lines(summary))


@mark("20.1", "a made-up load of 2 ms every 10 reads 20 ± 2%", slow=True)
def _(runs: Runs):
    from vexsim.bridge import cpu
    from vexsim.bridge.build import build_project
    from vexsim.bridge.host import RobotHost

    exe = build_project(ROOT / "tests" / "cpp" / "bridge_test").executable
    request = {"mode": "measure"}
    host, at = RobotHost(exe, [], cpu=request, env={"VEXSIM_TEST": "cpu_load"}), 0
    try:
        while at is not None:
            at = host.run(at, [] if at else ["MODE 1 initialize 0"]).next_wake_us
        (task,) = cpu.summarize(host.profile(), 1, request)["tasks"]
    finally:
        host.close()
    load = task["utilization_pct"]
    return abs(load - 20) <= 2, f"{load:.2f}%; only on a PC at rest"


@mark("20.1", "measuring the CPU slows 1239E's Skills run by under 2%", slow=True)
def _(runs: Runs):
    robot, field = "1239e_six_bar_cad.yaml", "v5rc_override_skills.yaml"
    command = [
        *(sys.executable, "-m", "vexsim", "run", f"examples/robots/{robot}", "--headless"),
        *("--program", "examples/pros_projects/1239e_six_bar_fblib", "--routine", "skills"),
        *("--field", f"examples/fields/{field}", "--mode", "skills", "--start", "62,6.5,0"),
        *("--max-seconds", "75", "--cpu"),
    ]
    taken = {"off": [], "measure": []}
    for turn in range(4):
        for cpu in taken:
            started = time.perf_counter()
            subprocess.run([*command, cpu], cwd=ROOT, check=True, capture_output=True)
            if turn:  # (the first builds it)
                taken[cpu].append(time.perf_counter() - started)
    off, on = (statistics.median(seconds) for seconds in taken.values())
    said = f"{off:.2f} to {on:.2f} s ({on / off - 1:+.1%}), the median of three each"
    return on / off < 1.02, f"{said}; only on a PC at rest"


@mark("21.4", "both voltage caps rank alike, or the report says it flips, where they can tell")
def _(runs: Runs):
    result = runs.bench("straight_caps", SCENARIOS / "straight_caps.yaml")
    differ, said = 0, []
    names = [c.removesuffix(" [cap=none]") for c in result.controllers if c.endswith("none]")]
    for name in names:
        free, held = (
            [r for r in result.rows if r["controller"] == f"{name} [cap={cap}]"]
            for cap in ("none", "rated")
        )
        c = compare(free, held)
        differ += any(a["energy_j"] != b["energy_j"] for a, b in zip(free, held, strict=True))
        said.append(f"{name}: {change(c, 'completion_time_s')} s")
    ranking = result.cap_ranking()
    met = differ > 0 and not ranking.startswith("Cap comparison incomplete")
    return met, f"{ranking.split('. ')[0]}\nrated against none: {', '.join(said)}"


@mark("22.1", "uncalibrated odometry drifts 1.2-1.8 in per 100 in, the median, on both routes")
def _(runs: Runs):
    drift = [np.median(runs.drift["uncalibrated", route][:, 2]) for route in sensor_checks.ROUTES]
    return all(1.2 <= d <= 1.8 for d in drift), " and ".join(f"{d:.2f}" for d in drift)


@mark("22.1", "...mostly along one line: 80% or more of its squared error")
def _(runs: Runs):
    shares = {
        case: [
            sensor_checks.along_one_line(runs.drift[case, route][:, :2])[0]
            for route in sensor_checks.ROUTES
        ]
        for case in ("uncalibrated", "calibrated")
    }
    said = [f"{case} {' and '.join(f'{s:.0%}' for s in shares[case])}" for case in shares]
    return min(shares["uncalibrated"]) >= 0.8, ", ".join(said)


@mark("22.1", "calibrated odometry drifts under 0.3 in per 100 in")
def _(runs: Runs):
    drift = [np.median(runs.drift["calibrated", route][:, 2]) for route in sensor_checks.ROUTES]
    return max(drift) < 0.3, " and ".join(f"{d:.3f}" for d in drift)


@mark("22.2", "the uncalibrated IMU is 0.7-1.0% off, the median")
def _(runs: Runs):
    off = [np.median(runs.drift["uncalibrated", route][:, 3]) for route in sensor_checks.ROUTES]
    return all(0.7 <= x <= 1.0 for x in off), " and ".join(f"{x:.2f}%" for x in off)


@mark("24.1", "under 1% of the S-curve's steps are saturated")
def _(runs: Runs):
    share = {name: mean(runs.of(name, LTV), "sat_share") for name in FOLLOWED}
    said = ", ".join(f"{name.replace('_', ' ')} {s:.1%}" for name, s in share.items())
    return max(share["clean"], share["shoved"]) < 0.01, f"{said} (judged by clean and shoved)"


@mark("24.1", "...its final error no worse than before (--against, or the published trials)")
def _(runs: Runs):
    said, met = [], None
    for name in ("clean", "shoved"):
        if (before := runs.before(name, LTV)) is None:
            continue
        c = compare(before, runs.of(name, LTV))
        met = met is not False and c.metric("final_error_in").low <= 0
        errors = f"final {change(c, 'final_error_in')}, control {change(c, 'control_error_in')} in"
        said.append(f"{name}: {errors}, time {change(c, 'completion_time_s')} s")
    return met, "\n".join(said)


@mark("24.2", "30 in/s^2 is 10% quicker than 12.9 or more, and ends as near")
def _(runs: Runs):
    trials = {limit: runs.of("turning_limits", f"{limit:g} in/s^2") for limit in LIMITS}
    lines, met = [], None
    for limit, rows in trials.items():
        c = compare(trials[LIMITS[0]], rows)
        time_s = c.metric("completion_time_s")
        quicker = 1 - time_s.mean_b / time_s.mean_a
        if limit == 30:
            met = quicker >= 0.10 and ends_as_near(c)
        lines.append(
            f"{limit:>4g}: {time_s.mean_b:.3f} s ({quicker:.1%} quicker), "
            f"{mean(rows, 'final_error_in'):.3f} / {p95(rows, 'final_error_in'):.3f} in, "
            f"{change(c, 'final_error_in')}, {rate(rows):.0%}, {mean(rows, 'energy_j'):.0f} J; "
            f"breaks: {broken(c)}"
        )
    return met, "\n".join(lines)


@mark("24.3", "two halves chained are 0.3 s quicker than with a stop between, and end as near")
def _(runs: Runs):
    lines, near, all_saved = [], True, []
    for name in ("halves", "halves_shoved"):
        c = compare(*(runs.of(name, half["name"]) for half in HALVES))
        saved = -c.metric("completion_time_s").diff
        near &= ends_as_near(c)
        all_saved.append(saved)
        lines.append(
            f"{'shoved' if 'shoved' in name else 'clean'}: {saved:.3f} s saved, "
            f"final error {change(c, 'final_error_in')} in; breaks: {broken(c)}"
        )
    saved = statistics.mean(all_saved)
    lines.append(f"both: {saved:.3f} s saved (judged by this)")
    return near and saved >= 0.3, "\n".join(lines)


def blocked(runs: Runs, controller: str) -> list[dict]:
    """A controller's trials blocked from every moment, each a trial of its own to pair by."""
    rows = []
    for n, name in enumerate(("early_block", *BLOCKS, "late_block")):  # (LTV is done by the later)
        rows += [{**r, "seed": 1000 * n + r["seed"]} for r in runs.of(name, controller)]
    return rows


@mark("24.5", "LTV is no worse than RAMSETE by 19.3's rules, shoved or not, and blocked")
def _(runs: Runs):
    lines, met = [], True
    pairs = {name: [runs.of(name, c) for c in (RAMSETE, LTV)] for name in ("clean", "shoved")}
    pairs["blocked from six moments"] = [blocked(runs, c) for c in (RAMSETE, LTV)]
    alone = {
        name: [runs.of(name, c) for c in (RAMSETE, LTV)] for name in ("early_block", "late_block")
    }
    for name, both in {**pairs, **alone}.items():
        c = compare(*both)
        met &= not c.regresses or name in alone  # (each of them is in the six)
        time_s, control = c.metric("completion_time_s"), c.metric("control_error_in")
        lines.append(
            f"{name.replace('_', ' ')}: {time_s.mean_a:.2f} to {time_s.mean_b:.2f} s, "
            f"final error {change(c, 'final_error_in')}, control error {control.mean_a:.3f} to "
            f"{control.mean_b:.3f}, {change(c, 'control_error_in')}; breaks: {broken(c)}"
        )
    return met, "\n".join(lines)


@mark("24.5", "...and its table is built in under 2 ms on a Brain")
def _(runs: Runs):
    from vexsim.bridge.build import MOTIONS_INCLUDE, find_toolchain
    from vexsim.bridge.build import _run as compile_it

    source, exe = ROOT / "tests/cpp/trajectory/gains.cpp", runs.folder / "gains.exe"
    command = [find_toolchain().cxx, "-std=gnu++17", "-O2", f"-I{MOTIONS_INCLUDE}", str(source)]
    built = compile_it(
        [*command, *(["-static"] if sys.platform == "win32" else []), "-o", str(exe)]
    )
    if built.returncode:
        raise SystemExit(f"{source} doesn't compile:\n{built.stdout}{built.stderr}")
    out = subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout
    took = [float(line.split(",")[-1]) for line in out.splitlines()[1:] if line.startswith("30.0")]
    ms = statistics.median(took) / 1e6
    said = f"{35 * ms:.3f} ms at 35 times this computer's {1000 * ms:.1f} us"
    return 35 * ms < 2, f"{said} (no Brain has been measured)"


@mark("25.5", "a pin off the beam's axis is read as often as in the logs (no tolerance was set)")
def _(runs: Runs):
    """Pins 12 to 48 in away before a wall 70 in away, by how far off the axis they stand: the
    logs' shares are docs/research/1239e_mcl_sensor_packet.md's, 4.6."""
    logs = {(0, 0.5): 0.95, (0.5, 2.5): 0.89, (2.5, 4.5): 0.04, (4.5, 6.5): 0.98}
    logs |= {(6.5, 8.5): 0.54, (8.5, 12.5): 0.04, (12.5, 20): 0.0}
    said = []
    for (low, high), real in logs.items():
        angles, away = np.linspace(low, high, 9)[1::2], range(12, 49, 6)
        share = statistics.mean(reads_pin(a, d) for a, d in product(angles, away))
        said.append(f"{low:g}-{high:g}° {share:.2f} ({real:.2f})")
    return None, ", ".join(said) + "; the logs' dip at 2.5-4.5° is unexplained"


def reads_pin(off_deg: float, away_in: float) -> bool:
    from vexsim.config import load_robot
    from vexsim.config.field import FieldConfig
    from vexsim.core.rng import RngStreams
    from vexsim.devices.suite import SensorSuite
    from vexsim.physics.arena import Arena
    from vexsim.physics.robot import Robot

    robot = load_robot(ROOT / "examples/robots/full_omni_6m.yaml")
    robot = robot.model_copy(update={"overrides": {"sensor.distance.beam": "cone"}})
    port = next(s.port for s in robot.sensors if s.type == "distance")  # 7 in ahead of its middle
    x, y = (away_in * f(math.radians(off_deg)) for f in (math.cos, math.sin))
    pin = {"type": "obstacle", "shape": "circle", "diameter_in": 4, "solid": False}
    field = FieldConfig(size_in=(140, 140), elements=[{**pin, "pos_in": [x, y]}])
    suite = SensorSuite(
        Robot(robot, pose=(-7 * 0.0254, 0, 0)),
        RngStreams(0),
        field=field,
        noise="ideal",
        arena=Arena.of(field),
    )
    return suite.device(port).true_distance_mm() / 25.4 < away_in + 5


# --- what checks the others ----------------------------------------------------------------------

# Each mark's other parts, and the marks above nothing here measures: the tests that check them,
# or why nothing does. tests/test_plan_marks.py looks that each test is there.
CHECKED: dict[str, list[tuple[str, str]]] = {
    "18.1": [
        (
            "a miss of 1.5 in to the side alone is put right",
            "test_motions.py::test_settling_and_cancellation_on_a_lemlib_chassis",
        )
    ],
    "18.2": [
        (
            "without a block, no later and no further off than the motions before",
            "nothing: a seed draws another trial since, so theirs don't pair with today's",
        )
    ],
    "18.3": [
        ("b = b_bar/W^2 at two track widths", "test_control.py::test_ramsete_dimensionless_gain")
    ],
    "18.4": [
        (
            "a cancelled motion says so",
            "test_motions.py::test_settling_and_cancellation_on_a_lemlib_chassis",
        )
    ],
    "19.1": [("one trial of it in CI", "test_bench.py::test_one_trial_of_the_exported_motions")],
    "19.2": [
        (
            "done at 10 in/s is flagged",
            "test_bench.py::test_a_controller_that_reports_done_while_moving_is_flagged",
        ),
        (
            "resting flush reads touching, 0.05 in away clear",
            "test_motion_reports.py::test_resting_flush_reads_touching_and_a_hair_away_clear",
        ),
    ],
    "19.3": [
        (
            "intervals and McNemar's p as worked by hand",
            "test_bench_compare.py::test_the_intervals_and_mcnemar_match_hand_worked_ones",
        ),
        ("each rule", "test_bench_compare.py::test_each_rule_catches_its_regression"),
    ],
    "19.4": [("point moves and paths", "test_control.py::test_ordinary_motions_settle")],
    "19.6": [
        (
            "one robot, many runs",
            "test_phase19.py::test_fixed_robot_and_different_runs_keep_only_static_errors",
        )
    ],
    "20.1": [
        (
            "trials.csv the same, measured or not",
            "test_cpu.py::test_observing_a_cpp_benchmark_leaves_the_trial_file_identical",
        ),
    ],
    "20.2": [
        ("the factor from a CPU test's log", "test_cpu.py::test_calibration_band_and_response"),
        (
            "...and from a session's",
            "test_calibration_program.py::test_cpu_test_logs_seven_kernels_and_identifies_a_simulation",
        ),
        (
            "a hint of the factor, by a robot's logs",
            "test_cpu.py::test_a_robots_log_says_how_much_slower_its_brain_is",
        ),
    ],
    "20.3": [
        (
            "the front and its choices",
            "test_cpu.py::test_front_includes_near_best_and_budget_choice",
        ),
        (
            "settings compared by seed, and judged at any factor",
            "test_cpu.py::test_a_particle_sweep_is_judged_once_a_brain_is_measured",
        ),
        (
            "...as measuring with that factor would have it",
            "test_cpu.py::test_a_profile_can_be_judged_at_another_factor_with_nothing_run_again",
        ),
        ("the sweep of 256 to 2,048 particles", "mcl_particles.py, on its published trials"),
    ],
    "20.4": [
        ("nothing changes uncharged", "test_cpu.py::test_work_that_costs_nothing_changes_nothing"),
        (
            "an update takes its cost and lets the others in",
            "test_port_1239e_six_bar_fblib.py"
            "::test_a_charged_mcl_update_takes_its_cost_and_lets_the_others_in",
        ),
        (
            "...and an MCL log says so",
            "test_fblib.py::test_a_charged_runs_log_has_what_its_updates_took",
        ),
        (
            "tasks run when the kernel would run them",
            "test_cpu.py::test_a_replay_runs_tasks_as_the_kernel_would",
        ),
        (
            "a call that wasn't recorded puts no work inside a mutex",
            "test_cpu.py::test_a_call_that_wasnt_recorded_puts_no_work_inside_a_mutex",
        ),
    ],
    "21.1": [
        (
            "the default as it was",
            "test_zero_voltage.py::test_by_default_0_v_stops_as_the_brake_mode_says_holding_in_hold",
        ),
        (
            "no_hold, and brake() against 30 N",
            "test_zero_voltage.py::test_no_hold_brakes_on_0_v_in_hold_while_brake_still_holds",
        ),
        (
            "hold_target: rest",
            "test_zero_voltage.py::test_hold_at_rest_brakes_then_holds_where_it_stopped",
        ),
        ("both physics steps", "test_zero_voltage.py::test_both_steps_agree_on_every_setting"),
    ],
    "21.2": [
        (
            "the current comes the delay later",
            "test_hardware.py::test_step_current_and_queued_stop",
        ),
        (
            "the PD turn's overshoots",
            "test_hardware.py::test_documented_replacement_turn_and_shuttle",
        ),
        ("a hidden 12 ms", "test_hardware.py::test_hidden_hardware"),
    ],
    "21.3": [
        (
            "54 °C derates at 59.5 s",
            "test_hardware.py::test_documented_replacement_turn_and_shuttle",
        ),
        ("5 °C steps", "test_hardware.py::test_seeded_heat_and_temperature_resolution"),
        (
            "constants x0.6 found",
            "test_hardware.py::test_the_heat_fit_finds_where_in_its_step_each_log_started",
        ),
    ],
    "21.4": [
        ("a flip is said", "test_hardware.py::test_a_ranking_that_hangs_on_the_cap_says_so"),
    ],
    "21.5": [
        ("T1 to T8", "test_hardware.py::test_hidden_hardware"),
        ("T9", "test_hardware.py::test_t9_separate_localization_check"),
        ("T10", "test_hardware.py::test_t10_tape_separates_field_size_and_all_six_beam_biases"),
        ("a held-out run", "test_hardware.py::test_held_out_maneuver_and_position"),
    ],
    "22.1": [("the same, on seeds 0-39", "test_sensor_presets.py::test_40_seed_drift_and_heading")],
    "22.2": [
        (
            "each direction's scale found",
            "test_sensor_presets.py::test_session_fit_writes_resolved_per_port_values",
        )
    ],
    "22.3": [
        (
            "1530 mm at 1500",
            "test_sensor_presets.py::test_measured_timing_and_explicit_percent_scale",
        ),
        (
            "scale and delay found",
            "test_sensor_presets.py::test_session_fit_writes_resolved_per_port_values",
        ),
    ],
    "22.4": [
        (
            "the dead zone and the noise",
            "test_sensor_presets.py::test_gps_dead_zone_and_motion_noise",
        ),
        ("no strip, no fix", "test_sensor_presets.py::test_strip_required_even_for_ideal_gps"),
    ],
    "23.1": [
        ("two errors and one", "test_phase23.py::test_motor_profiles_and_independent_violations"),
        (
            "the holonomic examples pass",
            "test_phase23.py::test_mounted_six_bar_lift_motor_counts_even_when_unplugged",
        ),
        ("the first two 1239E robots pass", "nothing: their files were retired in 31.7"),
        (
            "7.0 and 4.3% slower on 55 W",
            "test_phase23.py::test_reference_drive_and_export_use_the_actual_mixed_gearing",
        ),
    ],
    "23.2": [
        (
            "the field validates",
            "test_phase23.py::test_field_inventory_heights_markings_and_automatic_strip",
        ),
        (
            "offsets logged, within 1 in",
            "test_phase23.py::test_layouts_survive_csv_and_report_and_are_paired",
        ),
        ("no strip, no fix", "test_sensor_presets.py::test_strip_required_even_for_ideal_gps"),
    ],
    "24.1": [("no state over the volts", "test_phase24.py::test_voltage_budget_both_wheels")],
    "24.4": [
        ("kA and kV from a made-up log", "test_phase24.py::test_identification_and_validation")
    ],
    "25.0": [
        (
            "a simulated run's log reads and scores",
            "test_port_1239e_six_bar_fblib.py::test_its_mcl_log_reads_and_scores",
        ),
        ("the packet's numbers", "mcl_field_logs.py, with the team's logs"),
    ],
    "25.1": [
        ("the sensors, with no filter", "mcl_sensors.py, with the team's logs"),
        ("readings used and off the map", "paired_mcl.py, with the team's logs"),
    ],
    "25.2": [
        ("the setting", "test_sensors.py::test_glancing_walls_read_short"),
        ("the logs' table", "nothing: the robot with these settings was retired in 31.7"),
    ],
    "25.3": [
        (
            "36 ms, each at its own phase",
            "test_sensors.py::test_distance_sensors_on_clocks_of_their_own",
        ),
        ("22 ms behind the wheel", "nothing: the robot with these settings was retired in 31.7"),
    ],
    "25.4": [("the logs' table", "test_sensors.py::test_confidence_from_the_logs_table")],
    "25.5": [
        (
            "walls along the axis",
            "test_sensors.py::test_a_cone_reads_a_pin_near_its_axis_and_walls_along_it",
        ),
        (
            "the bench's stack",
            "test_sensors.py::test_elements_seen_only_close_and_ones_the_code_changes",
        ),
    ],
    "25.6": [
        (
            "stacks, and pins that go",
            "test_sensors.py::test_elements_seen_only_close_and_ones_the_code_changes",
        ),
        (
            "on the game's field",
            "test_override_field.py::test_the_code_finds_every_element_it_changes",
        ),
    ],
    "25.7": [
        ("sizes by target", "test_sensors.py::test_object_size_as_the_logs_give_it"),
        (
            "the lift's 10-12",
            "test_sensors.py::test_a_mechanism_in_front_of_a_sensor_is_what_it_reads",
        ),
    ],
    "25.8": [("the opening and the swings", "mcl_motion.py, with the team's logs")],
    "25.9": [
        ("the settings", "test_sensors.py::test_a_sensors_own_bias_and_its_noise"),
        ("the real sensors' fits", "nothing until T10 is taped"),
    ],
    "25.10": [
        ("pushes", "test_field_config.py::test_other_robots_shove_yours"),
        (
            "a robot across a beam",
            "test_elements.py::test_scripted_robot_crosses_a_beam_even_on_a_field_without_pieces",
        ),
    ],
}


def numbers() -> list[str]:
    """Every mark's number, in the plan's order."""
    found = {m.number for m in MARKS} | set(CHECKED)
    return sorted(found, key=lambda number: [int(part) for part in number.split(".")])


def print_list() -> None:
    for number in numbers():
        print(number)
        for m in MARKS:
            if m.number == number:
                print(f"  {m.asks}: this script{', if asked for by its number' if m.slow else ''}")
        for what, where in CHECKED.get(number, ()):
            print(f"  {what}: {where}")


def main(argv: list[str] | None = None) -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("marks", nargs="*", metavar="MARK", help="18.2, or 18 for all of its marks")
    p.add_argument("--seeds", type=int, default=40, help="100: as the plan's own (default 40)")
    p.add_argument("--first-seed", type=int, default=0)
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--list", action="store_true", help="what checks each mark; run nothing")
    p.add_argument(
        "--scenarios", type=Path, metavar="FOLDER", help="write the variants; run nothing"
    )
    p.add_argument("--out", type=Path, metavar="FOLDER", help="keep each benchmark's trials there")
    p.add_argument("--against", type=Path, metavar="FOLDER", help="an --out from before a change")
    args = p.parse_args(argv)
    for stream in (sys.stdout, sys.stderr):  # (a console that can't write a character: a ?)
        stream.reconfigure(errors="replace")
    if args.list:
        return print_list()
    if args.scenarios:
        write_variants(args.scenarios)
        return print(f"wrote {len(VARIANTS)} scenarios to {args.scenarios}")
    wanted = [
        m
        for m in MARKS
        if m.number in args.marks
        or (not m.slow and (not args.marks or m.number.split(".")[0] in args.marks))
    ]
    if unknown := {w for w in args.marks if not any(m.number.startswith(w) for m in MARKS)}:
        p.error(f"nothing here measures {', '.join(sorted(unknown))}: --list says what checks it")

    started, tally = time.perf_counter(), Counter()
    seeds = range(args.first_seed, args.first_seed + args.seeds)
    with tempfile.TemporaryDirectory() as folder:
        runs = Runs(Path(folder), seeds, args.workers, args.out, args.against)
        for m in wanted:
            met, said = m.measure(runs)
            word = {True: "met", False: "NOT MET", None: "measured"}[
                met if met is None else bool(met)
            ]
            tally[word] += 1
            print(f"{m.number}  {m.asks}\n      {word}: ", end="")
            print(said.replace("\n", "\n      "), flush=True)
    said = ", ".join(f"{n} {word}" for word, n in tally.items())
    print(f"{len(wanted)} marks in {time.perf_counter() - started:.0f} s: {said}")


if __name__ == "__main__":
    main()
