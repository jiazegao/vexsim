"""Comparing two benchmark runs, or two combinations of one, trial by trial: what B changes from
A, how sure that is, and whether it makes anything worse (PLAN.md section 20, 19.3).

Trials pair by seed. The same seed starts the robot in the same place, with the same battery and
the same drawn parameters, so a pair's difference is the change's alone, and pairs resolve far
smaller changes than two runs' summaries do. Per metric: the pairs' mean difference, B - A,
with its 95% interval (Student's t), and the 95th percentile's change. For success: each side's
rate with its Wilson 95% interval, and the seeds B gained and lost, with McNemar's exact p.

Then the verdict, on the research's rules, B against A, all of which must hold:

1. no new timeouts;
2. final error: the mean difference's interval tops out at +0.15 in or less;
3. final error's p95 is A's + 0.30 in or less;
4. success is down 5 points at most, with no significant loss (McNemar p < 0.05);
5. completion time: the interval tops out at +0.10 s or less, unless B trades time for
   accuracy (``trades_time``);
6. localization error at the end: the interval tops out at +0.10 in or less, and no more
   trials are lost (an estimate more than 6 in off at some point);
7. energy is 10% worse at most, and the motors' heat (their peak temperature above the
   surroundings) 10% and 1 C worse at most.

An improvement needs more: final error's interval wholly below 0, and McNemar's p under 0.05
(more gained than lost) or 5 points more success.
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

Z95 = 1.959963984540054  # the normal distribution's 97.5th percentile
LOST_IN = 6.0  # an estimate further off than this, at some point, is lost
HEAT_C = 1.0  # heat this much worse (as well as 10%) is worse: a degree is in the noise
# (metric, how it reads, its unit): compared in this order where either side has numbers
METRICS = (
    ("final_error_in", "final position error", "in"),
    ("control_error_in", "control error (the estimate to the target)", "in"),
    ("final_heading_error_deg", "final heading error", "deg"),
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


# --- statistics ----------------------------------------------------------------------------------


def _beta_fraction(a: float, b: float, x: float) -> float:
    """The incomplete beta function's continued fraction (modified Lentz)."""
    tiny = 1e-300
    c, d = 1.0, 1.0 - (a + b) * x / (a + 1.0)
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 400):
        for numerator in (
            m * (b - m) * x / ((a + 2 * m - 1.0) * (a + 2 * m)),
            -(a + m) * (a + b + m) * x / ((a + 2 * m) * (a + 2 * m + 1.0)),
        ):
            d = 1.0 + numerator * d
            d = 1.0 / (d if abs(d) > tiny else tiny)
            c = 1.0 + numerator / c
            c = c if abs(c) > tiny else tiny
            h *= c * d
        if abs(c * d - 1.0) < 1e-15:
            break
    return h


def _beta(a: float, b: float, x: float) -> float:
    """The regularized incomplete beta function, I_x(a, b)."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    log_front = (
        math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log1p(-x)
    )
    front = math.exp(log_front)
    if x < (a + 1.0) / (a + b + 2.0):
        return front * _beta_fraction(a, b, x) / a
    return 1.0 - front * _beta_fraction(b, a, 1.0 - x) / b


def t_cdf(t: float, dof: float) -> float:
    """Student's t distribution with ``dof`` degrees of freedom: P(T <= t)."""
    tail = 0.5 * _beta(dof / 2.0, 0.5, dof / (dof + t * t))
    return 1.0 - tail if t > 0 else tail


def t_quantile(p: float, dof: float) -> float:
    """The t with P(T <= t) = ``p``, by bisection: to 1e-12."""
    if not 0.0 < p < 1.0:
        raise ValueError(f"p must be in (0, 1), got {p}")
    if p < 0.5:
        return -t_quantile(1.0 - p, dof)
    low, high = 0.0, 1.0
    while t_cdf(high, dof) < p:
        low, high = high, high * 2.0
    while high - low > 1e-12 * max(1.0, high):
        middle = 0.5 * (low + high)
        low, high = (middle, high) if t_cdf(middle, dof) < p else (low, middle)
    return 0.5 * (low + high)


def wilson(successes: int, n: int, z: float = Z95) -> tuple[float, float]:
    """The Wilson score interval of a success rate (95% by default)."""
    if n == 0:
        return (math.nan, math.nan)
    rate = successes / n
    scale = 1.0 + z * z / n
    center = (rate + z * z / (2 * n)) / scale
    half = z * math.sqrt(rate * (1.0 - rate) / n + z * z / (4 * n * n)) / scale
    return (max(0.0, center - half), min(1.0, center + half))


def mcnemar(gained: int, lost: int) -> float:
    """McNemar's exact two-sided p for paired successes: of the pairs that differ, ``gained``
    went one way and ``lost`` the other; under no change each way is a coin's toss."""
    n = gained + lost
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, k) for k in range(min(gained, lost) + 1))
    return min(1.0, 2 * tail / 2**n)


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


def paired(metric: str, a: list[float], b: list[float], label: str = "", unit: str = "") -> Paired:
    """``a`` and ``b`` are the same seeds' values; a pair with a NaN on either side is left out."""
    x, y = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    keep = np.isfinite(x) & np.isfinite(y)
    x, y = x[keep], y[keep]
    n = len(x)
    if n == 0:
        nan = math.nan
        return Paired(metric, label or metric, unit, 0, nan, nan, nan, nan, nan, nan, nan)
    d = y - x
    diff = float(d.mean())
    if n > 1:
        half = t_quantile(0.975, n - 1) * float(d.std(ddof=1)) / math.sqrt(n)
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

    @property
    def rate_a(self) -> float:
        return self.a / self.n if self.n else math.nan

    @property
    def rate_b(self) -> float:
        return self.b / self.n if self.n else math.nan

    @property
    def interval_a(self) -> tuple[float, float]:
        return wilson(self.a, self.n)

    @property
    def interval_b(self) -> tuple[float, float]:
        return wilson(self.b, self.n)

    @property
    def p(self) -> float:
        return mcnemar(self.gained, self.lost)


# --- the comparison ------------------------------------------------------------------------------


@dataclass(frozen=True)
class Rule:
    name: str
    holds: bool
    detail: str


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
    # A's didn't
    timeouts: tuple[int, int, int]
    rules: list[Rule]
    trades_time: bool = False
    assumes: tuple[dict, dict] = field(default_factory=lambda: ({}, {}))

    def metric(self, name: str) -> Paired:
        return next(m for m in self.metrics if m.metric == name)

    @property
    def regresses(self) -> bool:
        return not all(rule.holds for rule in self.rules)

    @property
    def improves(self) -> bool:
        """Final error's interval wholly below 0, with McNemar's p under 0.05 (more gained
        than lost) or 5 points more success."""
        error, s = self.metric("final_error_in"), self.success
        significant = s.p < 0.05 and s.gained > s.lost
        return error.high < 0 and (significant or s.rate_b - s.rate_a >= 0.05)

    @property
    def verdict(self) -> str:
        if self.regresses:
            return "regression"
        return "improvement" if self.improves else "no regression"

    def as_dict(self) -> dict:
        s = self.success
        return {
            "a": self.a,
            "b": self.b,
            "seeds": self.seeds,
            "only_a": self.only_a,
            "only_b": self.only_b,
            "metrics": [{**asdict(m), "p95_change": m.p95_change} for m in self.metrics],
            "success": {
                **asdict(s),
                "rate_a": s.rate_a,
                "rate_b": s.rate_b,
                "interval_a": list(s.interval_a),
                "interval_b": list(s.interval_b),
                "mcnemar_p": s.p,
            },
            "timeouts": {"a": self.timeouts[0], "b": self.timeouts[1], "new": self.timeouts[2]},
            "rules": [asdict(r) for r in self.rules],
            "trades_time": self.trades_time,
            "assumes": {"a": self.assumes[0], "b": self.assumes[1]},
            "verdict": self.verdict,
        }


def _flag(value: Any) -> bool:
    return value in (True, "True", "true", "1", 1)


def _value(row: dict, metric: str, ambient: float) -> float:
    if metric == "heat_c":
        return float(row["peak_motor_temp_c"]) - ambient
    value = row.get(metric, "")
    return math.nan if value in ("", None) else float(value)


def compare(
    a_rows: list[dict],
    b_rows: list[dict],
    *,
    a: str = "A",
    b: str = "B",
    trades_time: bool = False,
    ambient: tuple[float, float] = (25.0, 25.0),
    assumes: tuple[dict, dict] = ({}, {}),
) -> Comparison:
    """B's trials against A's, paired by seed: rows as trials.csv has them (or as
    ``TrialResult.row()`` makes them), one combination each."""
    by_a = {int(r["seed"]): r for r in a_rows}
    by_b = {int(r["seed"]): r for r in b_rows}
    if len(by_a) != len(a_rows) or len(by_b) != len(b_rows):
        raise ValueError("a side has a seed twice: pick one combination of each run")
    seeds = sorted(by_a.keys() & by_b.keys())
    if not seeds:
        raise ValueError("the two sides have no seed in common")
    pairs = [(by_a[s], by_b[s]) for s in seeds]
    metrics = []
    for metric, label, unit in METRICS:
        if metric != "heat_c" and metric not in a_rows[0]:
            continue
        x = [_value(ra, metric, ambient[0]) for ra, _ in pairs]
        y = [_value(rb, metric, ambient[1]) for _, rb in pairs]
        if any(math.isfinite(v) and v != 0 for v in (*x, *y)):  # (all 0: nothing to say)
            metrics.append(paired(metric, x, y, label, unit))
    won = [(_flag(ra["success"]), _flag(rb["success"])) for ra, rb in pairs]
    success = Successes(
        n=len(won),
        a=sum(x for x, _ in won),
        b=sum(y for _, y in won),
        gained=sum(not x and y for x, y in won),
        lost=sum(x and not y for x, y in won),
    )
    late = [tuple(_flag(r["timed_out"]) or _flag(r.get("gave_up")) for r in pair) for pair in pairs]
    timeouts = (
        sum(x for x, _ in late),
        sum(y for _, y in late),
        sum(y and not x for x, y in late),
    )
    lost = (
        sum(_value(ra, "loc_error_max_in", 0) > LOST_IN for ra, _ in pairs),
        sum(_value(rb, "loc_error_max_in", 0) > LOST_IN for _, rb in pairs),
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
        rules=[],
        trades_time=trades_time,
        assumes=assumes,
    )
    comparison.rules = _rules(comparison, lost)
    return comparison


def _rules(c: Comparison, lost: tuple[int, int]) -> list[Rule]:
    def get(name: str) -> Paired | None:
        return next((m for m in c.metrics if m.metric == name), None)

    def top(m: Paired | None, limit: float, unit: str) -> tuple[bool, str]:
        if m is None or not math.isfinite(m.high):
            return True, "no numbers to judge"
        return m.high <= limit, f"the difference's interval tops out at {m.high:+.2f} {unit}"

    rules = [Rule("no new timeouts", c.timeouts[2] == 0, f"{c.timeouts[2]} new")]
    error = get("final_error_in")
    holds, detail = top(error, 0.15, "in")
    rules.append(Rule("final error up 0.15 in at most", holds, detail))
    if error is not None and math.isfinite(error.p95_b):
        rules.append(
            Rule(
                "final error's p95 up 0.30 in at most",
                error.p95_change <= 0.30,
                f"{error.p95_a:.2f} to {error.p95_b:.2f} in ({error.p95_change:+.2f})",
            )
        )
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
    holds, detail = top(get("loc_error_final_in"), 0.10, "in")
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
    is ``run_a``, with both named. Raises ValueError (KeyError for rows without a column)."""
    if a or b:
        sides = [(run_a.pick(a), run_b.pick(b))]
    else:
        shared = [f"{loc} / {ctrl}" for loc, ctrl in shared_combinations(run_a, run_b)]
        if not shared:
            raise ValueError("the two runs share no combination: say which of each to compare")
        sides = [(run_a.pick(name), run_b.pick(name)) for name in shared]
    return [
        compare(
            rows_a,
            rows_b,
            a=f"{combo_a[0]} / {combo_a[1]} ({run_a.label})",
            b=f"{combo_b[0]} / {combo_b[1]} ({run_b.label})",
            trades_time=trades_time,
            ambient=(run_a.ambient_c, run_b.ambient_c),
            assumes=(run_a.assumes, run_b.assumes),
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


def describe(c: Comparison) -> str:
    """The comparison as text: the metrics, success, each rule, and the verdict."""
    lines = [f"A: {c.a}", f"B: {c.b}"]
    left_out = f" ({len(c.only_a) + len(c.only_b)} seeds only one side has, left out)"
    lines.append(f"{len(c.seeds)} seeds paired{left_out if c.only_a or c.only_b else ''}")
    if c.assumes[0] != c.assumes[1]:
        lines.append(f"note: the runs assumed differently: A {c.assumes[0]}, B {c.assumes[1]}")
    width = max(len(f"{m.label} ({m.unit})" if m.unit else m.label) for m in c.metrics)
    head = f"{'':<{width}}  {'A mean':>8}  {'B mean':>8}  {'B - A [95% CI]':<24}  p95 A to B"
    lines += ["", head]
    for m in c.metrics:
        name = f"{m.label} ({m.unit})" if m.unit else m.label
        interval = f"{_signed(m.diff)} [{_signed(m.low)}, {_signed(m.high)}]"
        lines.append(
            f"{name:<{width}}  {_number(m.mean_a):>8}  {_number(m.mean_b):>8}  {interval:<24}  "
            f"{_number(m.p95_a)} to {_number(m.p95_b)} ({_signed(m.p95_change)})"
        )
    s = c.success
    (a_low, a_high), (b_low, b_high) = s.interval_a, s.interval_b
    lines += [
        "",
        f"success: A {s.rate_a:.0%} [{a_low:.0%}, {a_high:.0%}], "
        f"B {s.rate_b:.0%} [{b_low:.0%}, {b_high:.0%}] (Wilson 95%); "
        f"{s.gained} gained, {s.lost} lost, McNemar p = {s.p:.2g}",
        f"timeouts (cut off, or gave up): A {c.timeouts[0]}, B {c.timeouts[1]}",
        "",
        "rules, B against A:",
    ]
    for rule in c.rules:
        lines.append(f"  {'holds' if rule.holds else 'FAILS':<5}  {rule.name}: {rule.detail}")
    lines += ["", f"verdict: {c.verdict}"]
    return "\n".join(lines)
