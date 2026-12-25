"""Comparing two benchmark runs, or two combinations of one, trial by trial: what B changes from
A, how sure that is, and whether it makes anything worse (PLAN.md section 20, 19.3).

Trials pair by seed. The same seed starts the robot in the same place, with the same battery and
the same drawn parameters, so a pair's difference is the change's alone, and pairs resolve far
smaller changes than two runs' summaries do. That's checked: another task, or a seed that isn't
the same trial on both sides, is refused, and whatever else the two ran under that differs (the
robot, its rules, the noise, a battery each fixed...) is said. Per metric: the pairs' mean
difference, B - A, with its 95% interval (Student's t), and the 95th percentile's change. For
success: each side's rate with its Wilson 95% interval, and the seeds B gained and lost, with
McNemar's exact p.

A grid's trials (``robot_seeds`` by ``run_seeds``) aren't independent: they share a robot along
one side and a run along the other. Its intervals and p's allow for both (stats.py).

Then the verdict, on the research's rules, B against A, all of which must hold:

1. no new timeouts or crashes;
2. final error: the mean difference's interval tops out at +0.15 in or less;
3. final error's p95 is A's + 0.30 in or less;
4. final heading error, where the task has a heading to end at: the interval tops out at +0.5
   degrees or less, and the p95 is A's + 1 degree or less (the research has no rule for it: half
   a degree is 0.2 in after the next 24 in);
5. control error (the estimate to the target): the interval tops out at +0.15 in or less, where
   the two localize alike;
6. success is down 5 points at most, with no significant loss (McNemar p < 0.05);
7. completion time: the interval tops out at +0.10 s or less, unless B trades time for
   accuracy (``trades_time``);
8. localization error at the end: the interval tops out at +0.10 in or less, and no more
   trials are lost (an estimate more than 6 in off at some point);
9. energy is 10% worse at most, and the motors' heat (their peak temperature above the
   surroundings) 10% and 1 C worse at most.

An improvement needs more, either of: final error's interval (or final heading error's) wholly
below 0, and McNemar's p under 0.05 (more gained than lost) or 5 points more success; or, where
the two localize alike, control error's interval wholly below 0 and its mean 0.15 in better,
with the robot neither surely further off nor succeeding less often. A rule that fails for a wide
interval, not for a B that's clearly worse, says so.
"""

from __future__ import annotations

import csv
import html
import json
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from vexsim.bench.stats import Grid, change_p, fewest, half_width, rate_interval

CONTROL = "control_error_in"
HEADING = "final_heading_error_deg"
ROBOT_CODE = "robot code"  # bench/trial.py's: the localizer of robot code, which has its own
LOST_IN = 6.0  # an estimate further off than this, at some point, is lost
HEAT_C = 1.0  # heat this much worse (as well as 10%) is worse: a degree is in the noise
ERROR_IN = 0.15  # a final or control error this much worse is worse
HEADING_DEG = 0.5  # and a final heading error this much
LOCALIZATION_IN = 0.10  # and a localization error this much
# (metric, how it reads, its unit): compared in this order where either side has numbers
METRICS = (
    ("final_error_in", "final position error", "in"),
    ("control_error_in", "control error (the estimate to the target)", "in"),
    (HEADING, "final heading error", "deg"),
    ("completion_time_s", "completion time", "s"),
    ("settle_time_s", "settle time", "s"),
    ("overshoot_in", "overshoot", "in"),
    ("path_rms_in", "path RMS error", "in"),
    ("plan_rms_in", "time-aligned plan RMS error", "in"),
    ("sat_share", "fraction of drive samples saturated", ""),
    ("loc_error_final_in", "localization error at the end", "in"),
    ("loc_error_max_in", "localization error at most", "in"),
    ("energy_j", "energy", "J"),
    ("heat_c", "motor heat above ambient", "C"),
    ("wall_contacts", "wall contacts", ""),
)
# A share of the run is said in percent: in two decimals, most of one's changes are 0.00
SHARES = {"sat_share": "drive samples saturated (%)"}


# --- one metric, paired ------------------------------------------------------------------------


@dataclass(frozen=True)
class Paired:
    """A metric, B against A over the seeds both have a number for."""

    metric: str
    label: str
    unit: str
    n: int
    mean_a: float
    mean_b: float
    diff: float  # the pairs' mean difference, B - A
    low: float  # its 95% interval
    high: float
    p95_a: float
    p95_b: float

    @property
    def p95_change(self) -> float:
        return self.p95_b - self.p95_a


def paired(
    metric: str,
    a: list[float],
    b: list[float],
    label: str = "",
    unit: str = "",
    grid: Grid = None,
) -> Paired:
    """``a`` and ``b`` are the same seeds' values; a pair with a NaN on either side is left out.
    ``grid``: the robot and the run each is of, where they're a grid's."""
    x, y = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    keep = np.isfinite(x) & np.isfinite(y)
    x, y = x[keep], y[keep]
    n = len(x)
    if grid is not None:
        grid = _table(*(np.asarray(seeds)[keep] for seeds in grid))
    if n == 0:
        nan = math.nan
        return Paired(metric, label or metric, unit, 0, nan, nan, nan, nan, nan, nan, nan)
    d = y - x
    diff = float(d.mean())
    if n > 1:
        half = half_width(d, grid)
        low, high = diff - half, diff + half
    else:
        low = high = math.nan
    return Paired(
        metric, label or metric, unit, n, float(x.mean()), float(y.mean()), diff, low, high,
        float(np.percentile(x, 95)), float(np.percentile(y, 95)),
    )  # fmt: skip


@dataclass(frozen=True)
class Successes:
    """Success, B against A, over the paired seeds."""

    n: int
    a: int
    b: int
    gained: int  # failed in A, succeeded in B
    lost: int  # succeeded in A, failed in B
    interval_a: tuple[float, float]  # each rate's Wilson 95% interval
    interval_b: tuple[float, float]
    p: float  # McNemar's exact p

    @property
    def rate_a(self) -> float:
        return self.a / self.n if self.n else math.nan

    @property
    def rate_b(self) -> float:
        return self.b / self.n if self.n else math.nan


def successes(a: list[bool], b: list[bool], grid: Grid = None) -> Successes:
    """``a`` and ``b``: whether each of the same seeds succeeded; ``grid`` as ``paired`` has it."""
    x, y = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    return Successes(
        n=len(x),
        a=int(x.sum()),
        b=int(y.sum()),
        gained=int((y > x).sum()),
        lost=int((y < x).sum()),
        interval_a=rate_interval(x, grid),
        interval_b=rate_interval(y, grid),
        p=change_p(y - x, grid),
    )


# --- the comparison ------------------------------------------------------------------------------


@dataclass(frozen=True)
class Rule:
    name: str
    holds: bool
    detail: str


@dataclass(frozen=True)
class Difference:
    """Something the two sides ran under that isn't the same."""

    what: str
    a: str
    b: str


@dataclass
class Comparison:
    a: str  # what each side is
    b: str
    seeds: list[int]  # the paired ones
    only_a: list[int]  # seeds one side has and the other doesn't (left out)
    only_b: list[int]
    metrics: list[Paired]
    success: Successes
    # Trials the time limit cut off or whose controller gave up: A's, B's, and B's on seeds
    # A's didn't; and those that stopped with an error, the same way
    timeouts: tuple[int, int, int]
    crashes: tuple[int, int, int]
    rules: list[Rule]
    trades_time: bool = False
    assumes: tuple[dict, dict] = field(default_factory=lambda: ({}, {}))
    # what else the two ran under that differs (``Difference``), and what can't be told, since
    # one of them doesn't record it
    differs: list[Difference] = field(default_factory=list)
    unrecorded: list[str] = field(default_factory=list)
    grid: tuple[int, int] | None = None  # how many robots and runs, where the trials are a grid's
    localizers: tuple[str, str] = ("", "")

    def metric(self, name: str) -> Paired | None:
        return next((m for m in self.metrics if m.metric == name), None)

    @property
    def regresses(self) -> bool:
        return not all(rule.holds for rule in self.rules)

    @property
    def localize_alike(self) -> bool:
        """Whether control error can compare the two's controllers, each side's being measured from
        its own estimate: the same localizer (or robot code, which doesn't say how it localizes),
        and nothing that says one localizes better, by over 0.10 in at the end and not by
        chance."""
        named = set(self.localizers) - {ROBOT_CODE}
        m = self.metric("loc_error_final_in")
        surely = m is not None and (m.low > 0 or m.high < 0) and abs(m.diff) > LOCALIZATION_IN
        return len(named) < 2 and not surely

    @property
    def improved(self) -> list[str]:
        """What B is better in: "final error" or "final heading error", when its interval is
        wholly below 0, with McNemar's p under 0.05 (more gained than lost) or 5 points more
        success; "control error", when its interval is and its mean is 0.15 in better, which
        localization noise can hide from the others. But it can't hide the opposite: not if the
        robot surely ends further off, or succeeds less often. Nothing, for a B that regresses."""
        if self.regresses:
            return []
        control, s = self.metric(CONTROL), self.success
        ends = [("final error", "final_error_in"), ("final heading error", HEADING)]
        ends = [(what, self.metric(name)) for what, name in ends if self.metric(name) is not None]
        more = s.rate_b - s.rate_a >= 0.05 or (s.p < 0.05 and s.gained > s.lost)
        found = [what for what, error in ends if error.high < 0 and more]
        contradicted = any(error.low > 0 for _, error in ends) or s.lost > s.gained
        sure = control is not None and control.high < 0 and self.localize_alike
        if sure and control.diff <= -ERROR_IN and not contradicted:
            found.append("control error")
        return found

    @property
    def verdict(self) -> str:
        if self.regresses:
            return "regression"
        return "improvement" if self.improved else "no regression"

    def as_dict(self) -> dict:
        s, sides = self.success, ("a", "b", "new")
        return {
            "a": self.a,
            "b": self.b,
            "seeds": self.seeds,
            "only_a": self.only_a,
            "only_b": self.only_b,
            "grid": {"robots": self.grid[0], "runs": self.grid[1]} if self.grid else None,
            "metrics": [{**asdict(m), "p95_change": m.p95_change} for m in self.metrics],
            "success": {
                "n": s.n,
                "a": s.a,
                "b": s.b,
                "gained": s.gained,
                "lost": s.lost,
                "rate_a": s.rate_a,
                "rate_b": s.rate_b,
                "interval_a": list(s.interval_a),
                "interval_b": list(s.interval_b),
                "mcnemar_p": s.p,
            },
            "timeouts": dict(zip(sides, self.timeouts, strict=True)),
            "crashes": dict(zip(sides, self.crashes, strict=True)),
            "rules": [asdict(r) for r in self.rules],
            "trades_time": self.trades_time,
            "assumes": {"a": self.assumes[0], "b": self.assumes[1]},
            "differs": [asdict(d) for d in self.differs],
            "unrecorded": self.unrecorded,
            "verdict": self.verdict,
            "improved": self.improved,
        }


def _flag(value: Any) -> bool:
    return value in (True, "True", "true", "1", 1)


def _value(row: dict, metric: str, ambient: float) -> float:
    if metric == "heat_c":
        return float(row["peak_motor_temp_c"]) - ambient
    value = row.get(metric, "")
    return math.nan if value in ("", None) else float(value)


def _table(robots: Sequence[int], runs: Sequence[int]) -> Grid:
    """A grid; None when it has one robot or one run, and so is a list of seeds."""
    return (robots, runs) if fewest((robots, runs)) > 1 else None


def _grid(rows: list[dict]) -> Grid:
    """The grid the trials make, or None."""
    if any(row.get("robot_seed") in (None, "") for row in rows):
        return None
    return _table([int(r["robot_seed"]) for r in rows], [int(r["run_seed"]) for r in rows])


BATTERY = "battery_soc"
# What the scenario sets for a whole combination (``assume: {voltage_cap: ...}``), no seed's draw
_ASSUMED = ("param:motor.voltage_cap", "param:motor_5_5w.voltage_cap")


def _varied(pair: tuple[dict, dict], drawn: list[dict[str, str]]) -> list[Difference]:
    """What only one side's seeds draw, and a battery both sides fix, but not at the same charge."""

    def said(column: str, side: int) -> str | None:
        if column in drawn[side]:
            return "drawn per seed"
        if column != BATTERY:
            return "the robot's own"
        charge = _value(pair[side], BATTERY, 0)
        return f"{charge:.0%}" if math.isfinite(charge) else None  # (None: it doesn't say)

    found = []
    for column, name in {**drawn[0], **drawn[1], BATTERY: "battery charge"}.items():
        a, b = said(column, 0), said(column, 1)
        if a and b and a != b:
            found.append(Difference(name, a, b))
    return found


def _drawn(rows: list[dict]) -> dict[str, str]:
    """What the trials' seeds draw besides the start and the field, by its column: the robot's
    parameters, and the battery's charge unless every trial has the same."""
    columns = {c for row in rows for c in row if c and c.startswith("param:")}
    drawn = {c: c.removeprefix("param:") for c in sorted(columns.difference(_ASSUMED))}
    if len({v for row in rows if math.isfinite(v := _value(row, BATTERY, 0))}) > 1:
        drawn[BATTERY] = "battery charge"
    return drawn


def _close(x: float, y: float) -> bool:
    """The same number, as far as both are written: trials.csv keeps 4 decimals of most."""
    return math.isclose(x, y, rel_tol=1e-6) or round(x, 4) == y or round(y, 4) == x


def _unlike(a: dict, b: dict, drawn: dict[str, str], same_field: bool) -> str | None:
    """How a seed's two trials differ in what the seed decides (``drawn``: what both sides draw),
    in words; None when they're the same trial, as far as the rows say (a number one of them
    lacks says nothing)."""

    def differ(column: str) -> bool:
        x, y = _value(a, column, 0), _value(b, column, 0)
        return math.isfinite(x) and math.isfinite(y) and not _close(x, y)

    start = [f"true_start_{axis}" for axis in ("x", "y", "heading")]
    if any(differ(column) for column in start):
        at = "({:.2f}, {:.2f}) facing {:.1f}°"
        x, y = (at.format(*(float(row[column]) for column in start)) for row in (a, b))
        return f"starts at {x} in A and at {y} in B"
    for column, name in drawn.items():
        if differ(column):
            x, y = (float(row[column]) for row in (a, b))
            return f"has {name} {x:.4g} in A and {y:.4g} in B"
    if same_field and a.get("field_placement") and b.get("field_placement"):
        x, y = json.loads(a["field_placement"]), json.loads(b["field_placement"])
        if x != y:
            return "has its field laid out differently in A and B"
    return None


def _check_pairs(pairs: list[tuple[dict, dict]], drawn: dict[str, str], same_field: bool) -> None:
    """Raises ValueError when a seed isn't the same trial on both sides: its difference wouldn't
    be the change's, nor its timeout new."""
    unlike = [(a, how) for a, b in pairs if (how := _unlike(a, b, drawn, same_field))]
    if unlike:
        row, how = unlike[0]
        which = f"seed {row['seed']}"
        if row.get("robot_seed") not in (None, ""):
            which = f"robot {row['robot_seed']} run {row['run_seed']}"
        raise ValueError(
            f"these trials don't pair: {which} {how} ({len(unlike)} of {len(pairs)} differ so). "
            "Run both with the same start and randomize, on the same vexsim: an older one may have "
            "drawn a seed's trial differently"
        )


def compare(
    a_rows: list[dict],
    b_rows: list[dict],
    *,
    a: str = "A",
    b: str = "B",
    trades_time: bool = False,
    ambient: tuple[float, float] = (25.0, 25.0),
    assumes: tuple[dict, dict] = ({}, {}),
    differs: Sequence[Difference] = (),
    unrecorded: Sequence[str] = (),
) -> Comparison:
    """B's trials against A's, paired by seed: rows as trials.csv has them (or as
    ``TrialResult.row()`` makes them), one combination each. Raises ValueError when they don't
    pair: no seed in common, or one that isn't the same trial on both sides."""
    by_a = {int(r["seed"]): r for r in a_rows}
    by_b = {int(r["seed"]): r for r in b_rows}
    if len(by_a) != len(a_rows) or len(by_b) != len(b_rows):
        raise ValueError("a side has a seed twice: pick one combination of each run")
    seeds = sorted(by_a.keys() & by_b.keys())
    if not seeds:
        raise ValueError("the two sides have no seed in common")
    pairs = [(by_a[s], by_b[s]) for s in seeds]
    drawn = [_drawn(rows) for rows in (a_rows, b_rows)]
    both = {column: name for column, name in drawn[0].items() if column in drawn[1]}
    _check_pairs(pairs, both, same_field=not any(d.what == "field" for d in differs))
    differs = [*differs, *_varied(pairs[0], drawn)]
    grid = _grid([ra for ra, _ in pairs])
    metrics = []
    for metric, label, unit in METRICS:
        if metric != "heat_c" and metric not in a_rows[0]:
            continue
        x = [_value(ra, metric, ambient[0]) for ra, _ in pairs]
        y = [_value(rb, metric, ambient[1]) for _, rb in pairs]
        if any(math.isfinite(v) and v != 0 for v in (*x, *y)):  # (all 0: nothing to say)
            metrics.append(paired(metric, x, y, label, unit, grid))
    won = [(_flag(ra["success"]), _flag(rb["success"])) for ra, rb in pairs]
    success = successes([x for x, _ in won], [y for _, y in won], grid)

    def crashed(row: dict) -> bool:
        return bool(row.get("error"))

    def late(row: dict) -> bool:
        return _flag(row["timed_out"]) or _flag(row.get("gave_up"))

    def count(happened, but=crashed) -> tuple[int, int, int]:  # in A's trials, in B's, and in B's
        both = [(happened(ra), happened(rb), but(ra)) for ra, rb in pairs]  # but not in A's
        new = sum(y and not (x or spared) for x, y, spared in both)
        return sum(x for x, _, _ in both), sum(y for _, y, _ in both), new

    # (B gets no worse a mark for finishing late, or lost, a trial that A crashed in)
    timeouts, crashes = count(late), count(crashed)
    ran = [(ra, rb) for ra, rb in pairs if not crashed(ra)]
    lost = tuple(
        sum(_value(pair[side], "loc_error_max_in", 0) > LOST_IN for pair in ran) for side in (0, 1)
    )
    comparison = Comparison(
        a=a,
        b=b,
        seeds=seeds,
        only_a=sorted(by_a.keys() - by_b.keys()),
        only_b=sorted(by_b.keys() - by_a.keys()),
        metrics=metrics,
        success=success,
        timeouts=timeouts,
        crashes=crashes,
        rules=[],
        trades_time=trades_time,
        assumes=assumes,
        differs=differs,
        unrecorded=list(unrecorded),
        grid=(len(set(grid[0])), len(set(grid[1]))) if grid else None,
        localizers=(str(a_rows[0].get("localizer", "")), str(b_rows[0].get("localizer", ""))),
    )
    comparison.rules = _rules(comparison, lost)
    return comparison


def _rules(c: Comparison, lost: tuple[int, int]) -> list[Rule]:
    get = c.metric

    def top(m: Paired | None, limit: float, unit: str) -> tuple[bool, str]:
        if m is None or not math.isfinite(m.high):
            return True, "no numbers to judge"
        said = f"the difference's interval tops out at {m.high:+.2f} {unit}"
        if m.high > limit and m.low <= 0:
            said += ", but has 0 in it: too few trials to tell"
        return m.high <= limit, said

    late, crashed = c.timeouts[2], c.crashes[2]
    counted = f"{late} new" if not any(c.crashes) else f"{late} new timeouts, {crashed} new crashes"
    rules = [Rule("no new timeouts or crashes", late == crashed == 0, counted)]
    for name, what, limit, said, twice in (
        ("final_error_in", "final error", ERROR_IN, "0.15 in", "0.30 in"),
        (HEADING, "final heading error", HEADING_DEG, "0.5 deg", "1 deg"),
    ):
        error = get(name)
        if name == HEADING and error is None:  # the task has no heading to end at
            continue
        unit = "in" if error is None else error.unit
        holds, detail = top(error, limit, unit)
        rules.append(Rule(f"{what} up {said} at most", holds, detail))
        if error is not None and math.isfinite(error.p95_b):
            rules.append(
                Rule(
                    f"{what}'s p95 up {twice} at most",
                    error.p95_change <= 2 * limit,
                    f"{error.p95_a:.2f} to {error.p95_b:.2f} {unit} ({error.p95_change:+.2f})",
                )
            )
    if c.localize_alike:
        holds, detail = top(get(CONTROL), ERROR_IN, "in")
    else:
        holds, detail = True, "not judged: the two localize differently"
    rules.append(Rule("control error up 0.15 in at most", holds, detail))
    s = c.success
    drop = s.rate_a - s.rate_b
    significant = s.p < 0.05 and s.lost > s.gained
    rules.append(
        Rule(
            "success down 5 points at most, with no significant loss",
            drop <= 0.05 + 1e-12 and not significant,
            f"{s.rate_a:.0%} to {s.rate_b:.0%}: {s.gained} gained, {s.lost} lost "
            f"(McNemar p = {s.p:.2g})",
        )
    )
    if c.trades_time:
        rules.append(Rule("completion time (B trades it for accuracy)", True, "not judged"))
    else:
        holds, detail = top(get("completion_time_s"), 0.10, "s")
        rules.append(Rule("completion time up 0.10 s at most", holds, detail))
    holds, detail = top(get("loc_error_final_in"), LOCALIZATION_IN, "in")
    rules.append(
        Rule(
            "localization error up 0.10 in at most, with no more trials lost",
            holds and lost[1] <= lost[0],
            f"{detail}; lost (over {LOST_IN:g} in) {lost[0]} to {lost[1]}",
        )
    )
    for name, label, floor in (("energy_j", "energy", 0.0), ("heat_c", "motor heat", HEAT_C)):
        m = get(name)
        if m is None or not (math.isfinite(m.mean_a) and math.isfinite(m.mean_b)):
            continue
        worse = m.mean_b > max(1.10 * m.mean_a, m.mean_a + floor)
        rules.append(
            Rule(
                f"{label} 10% worse at most" + (f" (and {floor:g} {m.unit})" if floor else ""),
                not worse,
                f"{m.mean_a:.3g} to {m.mean_b:.3g} {m.unit}",
            )
        )
    return rules


# --- reading runs -----------------------------------------------------------------------------


@dataclass
class Run:
    """A benchmark run's trials (trials.csv) and how they were run (bench.json, if found).
    ``name``: what to call it (default: its path)."""

    path: Path
    rows: list[dict]
    settings: dict
    name: str = ""

    @property
    def label(self) -> str:
        return self.name or str(self.path)

    def combinations(self) -> list[tuple[str, str]]:
        seen: dict[tuple[str, str], None] = {}
        for row in self.rows:
            seen.setdefault((row["localizer"], row["controller"]), None)
        return list(seen)

    def pick(self, choice: str | None) -> tuple[tuple[str, str], list[dict]]:
        """One combination's rows: ``choice`` is "localizer / controller", or a controller
        (or localizer) that names just one; None when the run has only one."""
        combos = self.combinations()
        if choice is None:
            if len(combos) != 1:
                raise ValueError(f"{self.label} has {len(combos)} combinations: {_listed(combos)}")
            found = combos
        else:
            wanted = choice.strip()
            found = [c for c in combos if f"{c[0]} / {c[1]}" == wanted]
            found = found or [c for c in combos if wanted in c]
            if len(found) != 1:
                how = "names more than one" if found else "names none"
                raise ValueError(f"{choice!r} {how} of {self.label}'s: {_listed(combos)}")
        combo = found[0]
        return combo, [r for r in self.rows if (r["localizer"], r["controller"]) == combo]

    @property
    def ambient_c(self) -> float:
        value = self.settings.get("ambient_c")
        return float(value) if isinstance(value, int | float) else 25.0

    @property
    def assumes(self) -> dict:
        return dict(self.settings.get("assumes") or {})

    @property
    def task(self):
        """The scenario's task (``bench.scenario``'s), or None where bench.json doesn't say: one
        written before it did, or edited by hand."""
        from pydantic import TypeAdapter, ValidationError

        from vexsim.bench.scenario import Task

        try:
            return TypeAdapter(Task).validate_python(self.settings.get("task"))
        except ValidationError:
            return None


# What a benchmark ran under, beside its task and what its seeds draw: bench.json's name for each,
# and ours. Two that differ in one are compared, and the comparison says so.
CONDITIONS = (
    ("robot", "robot"),
    ("rules", "motor rules"),
    ("field", "field"),
    ("sensor_preset", "sensor noise"),
    ("disturbances", "disturbances"),
    ("time_limit_s", "time limit"),
    ("settle_window_s", "time watched after it's done"),
    ("cpu_charged", "CPU time charged"),  # (named only by a benchmark that was)
)

# What every benchmark says it assumed; one that doesn't is from before it was recorded
_ALWAYS = ("motor.zero_voltage", "motor.hold_target", "motor.voltage_cap")


def assumed_differently(a: dict, b: dict) -> bool:
    """Whether two benchmarks' assumptions differ, as far as both say."""
    unknown = {k for k in _ALWAYS if k not in a or k not in b}
    known = (a.keys() | b.keys()) - unknown if a and b else set()
    return any(a.get(k) != b.get(k) for k in known)


def _conditions(a: dict, b: dict) -> tuple[list[Difference], list[str]]:
    """What two benchmarks' settings differ in, and what one of them doesn't record."""
    differs, unrecorded = [], []
    a, b = ({"cpu_charged": None, **settings} for settings in (a, b))
    for key, what in CONDITIONS:
        if key not in a or key not in b:
            unrecorded.append(what)
            continue
        said = [_condition(key, settings[key]) for settings in (a, b)]
        files = [v if isinstance(v, dict) else {} for v in (a[key], b[key])]
        if files[0] and files[1]:  # a file: the same by what it holds, not by name
            if files[0].get("digest") == files[1].get("digest"):
                continue
            if said[0] == said[1]:
                said[1] = "the same file, changed"
        if said[0] != said[1]:
            differs.append(Difference(what, *said))
    return differs, unrecorded


def _condition(key: str, value: Any) -> str:
    """A setting of bench.json's in words."""
    if isinstance(value, int | float):
        return f"{value:g} s"
    if not value:
        return "none"
    if isinstance(value, dict):
        factor = f" at {value['factor']:g}×" if "factor" in value else ""
        return f"{value.get('path')}{factor}"
    if key == "disturbances":
        from pydantic import TypeAdapter

        from vexsim.bench.report import describe_disturbance
        from vexsim.bench.scenario import Disturbance

        parsed = TypeAdapter(list[Disturbance]).validate_python(value)
        return html.unescape("; ".join(describe_disturbance(d) for d in parsed))
    return str(value)


def _check_task(run_a: Run, run_b: Run) -> bool:
    """Whether both say what their robot was told to do. Raises ValueError when it isn't the
    same: how near one task's target a robot ends says nothing of another's."""
    a, b = run_a.task, run_b.task
    if a is None or b is None:
        return False
    if a != b:
        from vexsim.bench.report import describe_task

        said = [html.unescape(describe_task(task)) for task in (a, b)]
        raise ValueError(f"A and B ran different tasks: A to {said[0]}; B to {said[1]}")
    return True


def _listed(combos: list[tuple[str, str]]) -> str:
    return "; ".join(f"{loc} / {ctrl}" for loc, ctrl in combos)


def shared_combinations(run_a: Run, run_b: Run) -> list[tuple[str, str]]:
    """The combinations both runs have, in A's order."""
    theirs = run_b.combinations()
    return [c for c in run_a.combinations() if c in theirs]


def compare_runs(
    run_a: Run,
    run_b: Run,
    a: str | None = None,
    b: str | None = None,
    *,
    trades_time: bool = False,
) -> list[Comparison]:
    """What ``vexsim bench compare`` compares: run B's combination ``b`` against run A's
    ``a`` (``Run.pick``: one left out is its run's only one), or, with neither named, each
    combination the two runs share against itself. Two combinations of one run: ``run_b``
    is ``run_a``, with both named. Raises ValueError, also for trials that don't pair (KeyError
    for rows without a column)."""
    if a or b:
        sides = [(run_a.pick(a), run_b.pick(b))]
    else:
        shared = [f"{loc} / {ctrl}" for loc, ctrl in shared_combinations(run_a, run_b)]
        if not shared:
            raise ValueError("the two runs share no combination: say which of each to compare")
        sides = [(run_a.pick(name), run_b.pick(name)) for name in shared]
    differs: list[Difference] = []
    unrecorded: list[str] = []
    if run_a is not run_b:
        known = _check_task(run_a, run_b)
        differs, unrecorded = _conditions(run_a.settings, run_b.settings)
        unrecorded = unrecorded if known else ["task", *unrecorded]
    return [
        compare(
            rows_a,
            rows_b,
            a=f"{combo_a[0]} / {combo_a[1]} ({run_a.label})",
            b=f"{combo_b[0]} / {combo_b[1]} ({run_b.label})",
            trades_time=trades_time,
            ambient=(run_a.ambient_c, run_b.ambient_c),
            assumes=(run_a.assumes, run_b.assumes),
            differs=differs,
            unrecorded=unrecorded,
        )
        for (combo_a, rows_a), (combo_b, rows_b) in sides
    ]


def read_run(path: str | Path, name: str = "") -> Run:
    """A run's folder (with trials.csv, and bench.json if it was written), or its trials.csv.
    ``name``: what to call it (default: ``path``)."""
    path = Path(path)
    trials = path / "trials.csv" if path.is_dir() else path
    if not trials.is_file():
        raise ValueError(f"{path} has no trials.csv")
    with open(trials, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{trials} has no trials")
    settings_file = trials.with_name("bench.json")
    settings = {}
    if settings_file.is_file():
        try:
            settings = json.loads(settings_file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            settings = {}
    return Run(path, rows, settings if isinstance(settings, dict) else {}, name)


# --- saying it -----------------------------------------------------------------------------------


def _number(value: float, unit: str = "") -> str:
    if not math.isfinite(value):
        return "-"
    text = f"{value:.2f}" if abs(value) < 1000 else f"{value:.0f}"
    return f"{text} {unit}".rstrip()


def _signed(value: float) -> str:
    return "-" if not math.isfinite(value) else f"{value:+.2f}"


def _named(m: Paired) -> str:
    return SHARES.get(m.metric) or (f"{m.label} ({m.unit})" if m.unit else m.label)


def describe(c: Comparison) -> str:
    """The comparison as text: the metrics, success, each rule, and the verdict."""
    lines = [f"A: {c.a}", f"B: {c.b}"]
    left_out = f" ({len(c.only_a) + len(c.only_b)} seeds only one side has, left out)"
    paired_up = f"{len(c.seeds)} seeds paired"
    if c.grid:
        paired_up = f"{len(c.seeds)} trials paired, {c.grid[0]} robots x {c.grid[1]} runs"
    lines.append(f"{paired_up}{left_out if c.only_a or c.only_b else ''}")
    if c.grid:
        lines.append(
            "note: trials that share a robot or a run aren't independent: the intervals and p "
            "allow for both"
        )
    if assumed_differently(*c.assumes):
        lines.append(f"note: the runs assumed differently: A {c.assumes[0]}, B {c.assumes[1]}")
    lines += [f"note: the two differ in {d.what}: A {d.a}, B {d.b}" for d in c.differs]
    if c.unrecorded:
        lines.append(f"note: not recorded, so not checked: {', '.join(c.unrecorded)}")
    names = [_named(m) for m in c.metrics]
    width = max(map(len, names), default=0)
    head = f"{'':<{width}}  {'A mean':>8}  {'B mean':>8}  {'B - A [95% CI]':<24}  p95 A to B"
    lines += ["", head]
    for name, m in zip(names, c.metrics, strict=True):
        by = 100 if m.metric in SHARES else 1
        interval = f"{_signed(m.diff * by)} [{_signed(m.low * by)}, {_signed(m.high * by)}]"
        lines.append(
            f"{name:<{width}}  {_number(m.mean_a * by):>8}  {_number(m.mean_b * by):>8}  "
            f"{interval:<24}  {_number(m.p95_a * by)} to {_number(m.p95_b * by)} "
            f"({_signed(m.p95_change * by)})"
        )
    s = c.success
    (a_low, a_high), (b_low, b_high) = s.interval_a, s.interval_b
    lines += [
        "",
        f"success: A {s.rate_a:.0%} [{a_low:.0%}, {a_high:.0%}], "
        f"B {s.rate_b:.0%} [{b_low:.0%}, {b_high:.0%}] (Wilson 95%); "
        f"{s.gained} gained, {s.lost} lost, McNemar p = {s.p:.2g}",
        f"timeouts (cut off, or gave up): A {c.timeouts[0]}, B {c.timeouts[1]}",
    ]
    if any(c.crashes):
        lines.append(f"stopped with an error: A {c.crashes[0]}, B {c.crashes[1]}")
    lines += ["", "rules, B against A:"]
    for rule in c.rules:
        lines.append(f"  {'holds' if rule.holds else 'FAILS':<5}  {rule.name}: {rule.detail}")
    lines += ["", f"verdict: {c.verdict}{' in ' + ' and '.join(c.improved) if c.improved else ''}"]
    return "\n".join(lines)
