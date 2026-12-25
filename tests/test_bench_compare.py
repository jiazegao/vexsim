"""Phase 19.3: two benchmark runs compared trial by trial, paired by seed, and judged."""

from __future__ import annotations

import csv
import json
import math

import numpy as np
import pytest

from vexsim.bench.compare import (
    ROBOT_CODE,
    Difference,
    compare,
    describe,
    paired,
    read_run,
    successes,
)
from vexsim.bench.report import write_csv
from vexsim.bench.stats import mcnemar, t_quantile, wilson
from vexsim.cli import main

FIELDS = (
    "seed", "localizer", "controller", "success", "timed_out", "final_error_in",
    "completion_time_s", "loc_error_final_in", "loc_error_max_in", "energy_j",
    "peak_motor_temp_c",
)  # fmt: skip


def rows(controller="it", n=40, error=1.5, spread=0.4, **change) -> list[dict]:
    """``n`` made-up trials: each seed's final error ``error`` give or take ``spread``, and so
    on, three in four successes whatever the error; ``change`` adds a number to a metric on
    every seed, or sets it to what a function of (seed, row) gives."""
    made = []
    for seed in range(n):
        wobble = math.sin(seed * 1.7) * spread  # the same per seed on both sides
        row = {
            "seed": seed, "localizer": "loc", "controller": controller,
            "success": seed % 4 != 0, "timed_out": False,
            "final_error_in": error + wobble, "completion_time_s": 4.0 + wobble / 10,
            "loc_error_final_in": 1.0 + wobble / 2, "loc_error_max_in": 1.5 + wobble,
            "energy_j": 70.0 + wobble, "peak_motor_temp_c": 30.0 + wobble,
        }  # fmt: skip
        for key, value in change.items():
            row[key] = value(seed, row) if callable(value) else row[key] + value
        made.append(row)
    return made


# --- the statistics, against ones worked out by hand -------------------------------------------


def test_the_intervals_and_mcnemar_match_hand_worked_ones():
    # Student's t, from tables
    assert t_quantile(0.975, 1) == pytest.approx(12.7062, abs=1e-4)
    assert t_quantile(0.975, 3) == pytest.approx(3.1824, abs=1e-4)
    assert t_quantile(0.975, 99) == pytest.approx(1.9842, abs=1e-4)
    assert t_quantile(0.025, 9) == pytest.approx(-2.2622, abs=1e-4)
    # differences 1, 2, 3, 4: mean 2.5, sd 1.2910, se 0.6455, t(3) 3.1824 -> 2.5 +- 2.0543
    p = paired("x", [0, 0, 0, 0], [1, 2, 3, 4])
    assert (round(p.diff, 2), round(p.low, 2), round(p.high, 2)) == (2.5, 0.45, 4.55)
    assert (p.n, round(p.p95_b, 2)) == (4, 3.85)  # numpy's p95: 3 + 0.85 * (4 - 3)
    # Wilson: 73 of 100 -> 0.6357 to 0.8073; 0 of 10 -> 0 to 0.2775
    assert tuple(round(x, 4) for x in wilson(73, 100)) == (0.6357, 0.8073)
    assert tuple(round(x, 4) for x in wilson(0, 10)) == (0.0, 0.2775)
    # McNemar, exact: 0 gained and 6 lost -> 2 / 2^6; 31 and 6 -> 2 * P(X <= 6), X ~ B(37, 0.5)
    assert mcnemar(0, 6) == 0.03125 and mcnemar(6, 0) == 0.03125 and mcnemar(0, 0) == 1.0
    tail = sum(math.comb(37, k) for k in range(7)) / 2**37
    assert mcnemar(31, 6) == pytest.approx(2 * tail, rel=1e-12)
    assert round(mcnemar(31, 6), 7) == 4.13e-05 and mcnemar(5, 5) == 1.0


def test_pairs_with_a_number_missing_are_left_out():
    p = paired("x", [1.0, math.nan, 3.0], [2.0, 5.0, math.nan])
    assert p.n == 1 and p.diff == 1.0 and math.isnan(p.low)


# --- a grid of robots by runs --------------------------------------------------------------------


def grid_of(robots: int, runs: int) -> tuple[list[int], list[int]]:
    """Each trial's robot and run, a robot's runs together, as the bench has them."""
    each = [(i, j) for i in range(robots) for j in range(10, 10 + runs)]
    return [i for i, _ in each], [j for _, j in each]


def test_a_grids_interval_is_the_widest_of_its_three():
    # 2 robots x 3 runs: the robots' means are 3 and 5, the runs' 2, 3 and 7. By robot: the mean's
    # standard error is 1, on 1 degree of freedom; by run sqrt(7/3) = 1.528, on 2
    d = [1, 2, 6, 3, 4, 8]
    p = paired("x", [0] * 6, d, grid=grid_of(2, 3))
    assert p.diff == 4 and p.high - p.diff == pytest.approx(12.7062, abs=1e-3)
    # the other way round, by run: 3 runs' means, 2 robots' (standard error 1.528, t(2) 4.3027)
    p = paired("x", [0] * 6, [1, 3, 2, 4, 6, 8], grid=grid_of(3, 2))
    assert p.high - p.diff == pytest.approx(12.7062, abs=1e-3)

    # and against the textbook's mean squares of a two-way table with one trial a cell
    r, c = 5, 6
    rng = np.random.default_rng(4)
    table = rng.normal(size=(r, 1)) + rng.normal(size=(1, c)) + rng.normal(size=(r, c))
    mean, rows_, columns = table.mean(), table.mean(1), table.mean(0)
    by_robot = c * ((rows_ - mean) ** 2).sum() / (r - 1)
    by_run = r * ((columns - mean) ** 2).sum() / (c - 1)
    rest = ((table - rows_[:, None] - columns + mean) ** 2).sum() / ((r - 1) * (c - 1))
    both = by_robot + by_run - rest
    dof = both**2 / (by_robot**2 / (r - 1) + by_run**2 / (c - 1) + rest**2 / ((r - 1) * (c - 1)))
    ways = ((by_robot, r - 1), (by_run, c - 1), (both, dof))
    widest = max(t_quantile(0.975, k) * math.sqrt(v / (r * c)) for v, k in ways)
    p = paired("x", [0.0] * (r * c), list(table.ravel()), grid=grid_of(r, c))
    assert p.high - p.diff == pytest.approx(widest, rel=1e-9)


def test_a_grid_with_one_robot_or_one_run_is_a_list_of_seeds():
    d = [0.3, -0.1, 0.4, 0.2]
    plain = paired("x", [0] * 4, d)
    assert paired("x", [0] * 4, d, grid=grid_of(1, 4)) == plain
    assert paired("x", [0] * 4, d, grid=grid_of(4, 1)) == plain
    # one with all of a robot's trials missing too
    missing = paired("x", [0] * 8, [*d, *[math.nan] * 4], grid=grid_of(2, 4))
    assert (missing.n, missing.low, missing.high) == (4, plain.low, plain.high)


# how the trials' numbers vary: with the robot, with the run, and by themselves
SHARES = {"on their own": (0, 0, 1), "by run": (0, 0.97, 0.03), "both": (0.5, 0.45, 0.05)}


@pytest.mark.parametrize(("robots", "runs"), [(10, 10), (2, 3)])
def test_a_grids_intervals_cover_what_they_say(robots, runs):
    """Of 95% intervals on made-up grids whose true difference is 0, about 95% have it in them,
    whether the trials vary by robot, by run, by both or by neither. Taking the trials for
    independent, under half did."""
    rng = np.random.default_rng(1239)
    grid, n = grid_of(robots, runs), robots * runs
    for name, share in SHARES.items():
        by_robot, by_run, rest = np.sqrt(share)
        covered = naive = 0
        for _ in range(200):
            d = by_robot * rng.normal(size=(robots, 1)) + by_run * rng.normal(size=(1, runs))
            d = list((d + rest * rng.normal(size=(robots, runs))).ravel())
            p, q = paired("x", [0.0] * n, d, grid=grid), paired("x", [0.0] * n, d)
            covered += p.low <= 0 <= p.high
            naive += q.low <= 0 <= q.high
        assert covered >= 180, (name, covered)
        if name != "on their own":
            assert naive < (100 if n == 100 else 170), (name, naive)


def test_a_grids_success_counts_its_robots_and_runs_not_its_trials():
    grid = grid_of(10, 10)
    # whether a trial succeeds is its run's doing: 7 of the 10 runs, whatever the robot
    a = [j < 17 for j in grid[1]]
    s = successes(a, [True] * 100, grid)
    assert (s.a, s.b, s.gained, s.lost) == (70, 100, 30, 0)
    # that's 10 trials' worth, not 100: 7 of 10, and 10 of 10
    assert s.interval_a == pytest.approx(wilson(7, 10)) and s.interval_b == wilson(10, 10)
    assert mcnemar(30, 0) < 1e-8 and 0.05 < s.p < 0.12  # three runs changed, no more
    # each trial's its own: nearly 100 trials' worth
    rng = np.random.default_rng(3)
    own = [bool(x) for x in rng.random(100) < 0.7]
    low, high = successes(own, own, grid).interval_a
    flat_low, flat_high = wilson(sum(own), 100)
    assert flat_high - flat_low <= high - low < 1.5 * (flat_high - flat_low)
    # every trial changed: as if that many robots, or runs, had
    assert successes([False] * 6, [True] * 6, grid_of(2, 3)).p == mcnemar(2, 0) == 0.5
    # as many in each robot's row and each run's column: no spread at all, but for rounding
    for size, every in ((4, 4), (5, 5)):
        even = [(i + j) % every == 0 for i, j in zip(*grid_of(size, size), strict=True)]
        s = successes([False] * size**2, even, grid_of(size, size))
        assert s.interval_b == pytest.approx(wilson(1, size)) and s.p == mcnemar(size, 0)
    # a list of seeds: as it was
    s = successes(a, [True] * 100)
    assert s.interval_a == wilson(70, 100) and s.p == mcnemar(30, 0)


def test_a_comparison_of_grids_says_so():
    def grid_rows(**change) -> list[dict]:
        made = rows(n=20, **change)
        for row, robot, run in zip(made, *grid_of(4, 5), strict=True):
            row.update(robot_seed=robot, run_seed=run, seed=-1 - row["seed"])
        return made

    c = compare(grid_rows(), grid_rows(final_error_in=lambda seed, row: row["final_error_in"]))
    assert c.grid == (4, 5) and c.as_dict()["grid"] == {"robots": 4, "runs": 5}
    said = describe(c)
    assert "20 trials paired, 4 robots x 5 runs" in said and "aren't independent" in said
    assert compare(rows(), rows()).as_dict()["grid"] is None
    assert "40 seeds paired" in describe(compare(rows(), rows()))


def test_the_share_of_a_run_that_saturated_is_said_in_percent():
    """In two decimals of a share, a drive at its limit 2.5% of the time read "0.00 to 0.03"."""
    a, b = (rows(sat_share=lambda seed, _, share=share: share) for share in (0.0015, 0.0249))
    c = compare(a, b)
    (line,) = [line for line in describe(c).splitlines() if "saturated" in line]
    assert line.split() == (
        "drive samples saturated (%) 0.15 2.49 +2.34 [+2.34, +2.34] 0.15 to 2.49 (+2.34)".split()
    )
    assert c.metric("sat_share").mean_b == pytest.approx(0.0249)  # (--json: as trials.csv has it)


# --- the verdict, rule by rule -----------------------------------------------------------------


def test_the_same_trials_are_no_regression():
    c = compare(rows(), rows())
    assert c.verdict == "no regression" and all(rule.holds for rule in c.rules)
    assert c.metric("final_error_in").diff == 0.0
    assert c.success.gained == c.success.lost == 0


def test_each_rule_catches_its_regression():
    def failing(**change) -> list[str]:
        c = compare(rows(), rows(**change))
        assert c.verdict == "regression"
        return [rule.name for rule in c.rules if not rule.holds]

    for how in ("timed_out", "gave_up"):  # the time limit's, and its own account's
        assert failing(**{how: lambda seed, row: seed == 3}) == ["no new timeouts or crashes"]
    assert failing(final_error_in=0.2) == ["final error up 0.15 in at most"]
    # the worst seeds alone (1, 12 and 23 are) 0.6 in worse: the mean hardly moves, the p95 does
    worst = failing(
        final_error_in=lambda seed, row: row["final_error_in"] + (0.6 if seed in (1, 12, 23) else 0)
    )
    assert worst == ["final error's p95 up 0.30 in at most"]
    lost = failing(success=lambda seed, row: row["success"] and seed % 3 != 0)
    assert lost == ["success down 5 points at most, with no significant loss"]
    assert failing(completion_time_s=0.2) == ["completion time up 0.10 s at most"]
    assert failing(loc_error_final_in=0.2) == [
        "localization error up 0.10 in at most, with no more trials lost"
    ]
    assert failing(
        loc_error_max_in=lambda seed, row: 7.0 if seed == 0 else row["loc_error_max_in"]
    ) == ["localization error up 0.10 in at most, with no more trials lost"]
    assert failing(energy_j=10.0) == ["energy 10% worse at most"]
    assert failing(peak_motor_temp_c=2.0) == ["motor heat 10% worse at most (and 1 C)"]


def turned(change=0.0, n=40, **more) -> list[dict]:
    """Trials of a task with a heading to end at, each ``change`` degrees further off it (a
    number, or a function of the seed)."""
    made = rows(n=n, **more)
    for row in made:
        off = 1.0 + 0.6 * math.sin(row["seed"] * 2.3)
        off += change(row["seed"]) if callable(change) else change
        row["final_heading_error_deg"] = off
    return made


def test_a_task_with_a_heading_to_end_at_is_judged_on_it():
    """A turn that ended 2 degrees further off than before passed, so long as it was in
    tolerance."""
    said = ["final heading error up 0.5 deg at most", "final heading error's p95 up 1 deg at most"]

    def judged(change):
        c = compare(turned(), turned(change))
        return c.verdict, [rule.name for rule in c.rules if not rule.holds]

    assert judged(0.3) == ("no regression", [])
    assert judged(0.7) == ("regression", said[:1])
    assert judged(2.0) == ("regression", said)
    # the worst seeds alone further off: the mean hardly moves
    assert judged(lambda seed: 2.5 if seed in (0, 5, 14) else 0.0) == ("regression", said[1:])
    # nearer, with more successes, is an improvement, and says in what
    better = compare(turned(), turned(-0.3, success=lambda seed, row: True))
    assert (better.verdict, better.improved) == ("improvement", ["final heading error"])
    # a task with none isn't asked for one
    assert not [rule for rule in compare(rows(), rows()).rules if "heading" in rule.name]
    # and too few trials to say so aren't called worse
    few = compare(turned(n=3), turned(lambda seed: 2.0 if seed == 1 else -1.0, n=3))
    assert "too few trials to tell" in rule(few, said[0]).detail


def test_a_change_that_trades_time_for_accuracy_says_so():
    slower = rows(completion_time_s=0.5)
    assert compare(rows(), slower).verdict == "regression"
    assert compare(rows(), slower, trades_time=True).verdict == "no regression"


def test_an_improvement_needs_the_interval_below_0_and_the_successes_to_show_it():
    # 0.6 in better on every seed: more succeed, McNemar says it's no accident
    better = compare(rows(), rows(final_error_in=-0.6, success=lambda seed, row: True))
    assert better.metric("final_error_in").high < 0 and better.success.p < 0.05
    assert better.verdict == "improvement"
    # better on average, but no more successes: no regression, and no improvement claimed
    same_successes = compare(
        rows(), rows(final_error_in=-0.05, success=lambda s, row: row["success"])
    )
    assert same_successes.verdict == "no regression"


def controlled(control=0.0, *, localization=0.0, own=0.1, n=100, draw=7, **change) -> list[dict]:
    """Trials whose final error is mostly the estimate's: most of that shared by the pair, as two
    controllers on the same sensors share it, and ``own`` each side's (1 in: nearly all of it).
    The controller leaves 0.4 in, and ``control`` on top. ``change`` is added, as in ``rows``."""
    rng, shared = np.random.default_rng(draw if control else 8), np.random.default_rng(1)
    made = rows(n=n)
    for row in made:
        noise = 0.6 * shared.normal() + own * rng.normal()
        row["loc_error_final_in"] = 2.0 + localization + float(noise)
        row["control_error_in"] = 0.4 + control + float(rng.normal(0, 0.05))
        row["final_error_in"] = row["loc_error_final_in"] + 0.3 * row["control_error_in"]
        for key, value in change.items():
            row[key] = value(row) if callable(value) else row[key] + value
    return made


def rule(c, starts: str):
    return next(r for r in c.rules if r.name.startswith(starts))


def test_control_error_tells_a_controller_change_the_true_error_hides():
    """0.22 in of control, with the pair on the same sensors: hardly there in the true error, as
    plain as day in control error."""
    worse = compare(controlled(), controlled(0.22))
    held = rule(worse, "control error")
    assert not held.holds and held.detail == "the difference's interval tops out at +0.22 in"
    assert [r.name for r in worse.rules if not r.holds] == [held.name]  # the only one that saw it
    # as much better, with no more successes to show for it: an improvement, and it says in what
    better = compare(controlled(), controlled(-0.22))
    assert (better.verdict, better.improved) == ("improvement", ["control error"])
    assert describe(better).endswith("verdict: improvement in control error")
    # a gain too small to matter isn't one, however sure
    slight = compare(controlled(), controlled(-0.1))
    assert slight.metric("control_error_in").high < -0.05
    assert (slight.verdict, slight.improved) == ("no regression", [])


def test_control_error_is_judged_beside_the_true_error_not_instead_of_it():
    """Plan 19.3's case: where each side's localization is its own, 100 seeds leave the true
    error's interval too wide to pass, and the rule that fails says that it's for that."""
    c = compare(controlled(own=0.9), controlled(-0.22, own=0.9, draw=4))
    error, control = c.metric("final_error_in"), c.metric("control_error_in")
    assert error.high - error.diff > 0.15 > 0.05 > control.high - control.diff
    held = rule(c, "final error up")
    assert not held.holds and held.detail.endswith(", but has 0 in it: too few trials to tell")
    assert (c.verdict, c.improved) == ("regression", [])


def test_control_error_better_isnt_an_improvement_where_the_robot_does_worse():
    """An estimate that reads long, say, and a controller tuned on the field to stop short of it:
    one that stops on its estimate leaves less by its own account, and is further off."""
    further = compare(controlled(), controlled(-0.25, final_error_in=0.19))
    assert further.metric("final_error_in").low > 0 and all(r.holds for r in further.rules)
    assert (further.verdict, further.improved) == ("no regression", [])
    failed = compare(
        controlled(), controlled(-0.25, success=lambda row: row["success"] and row["seed"] != 1)
    )
    assert failed.success.lost == 1 and all(rule.holds for rule in failed.rules)
    assert (failed.verdict, failed.improved) == ("no regression", [])
    # and one that uses much more energy for it regresses
    costly = compare(controlled(), controlled(-0.25, energy_j=20.0))
    assert (costly.verdict, costly.improved) == ("regression", [])


def test_control_error_isnt_judged_where_the_two_localize_differently():
    """Each side's is measured from its own estimate: with another localizer it isn't the
    controllers' alone, and what counts then is where the robot really ends."""
    # by over 0.10 in, and not by chance
    c = compare(controlled(), controlled(0.22, localization=-0.8))
    held = rule(c, "control error")
    assert held.holds and held.detail.startswith("not judged") and not c.localize_alike
    better = compare(controlled(), controlled(-0.3, localization=-0.8))
    assert "control error" not in better.improved
    # sure, but too small to matter; or large, but maybe chance: they're judged
    small = compare(controlled(), controlled(localization=0.06, own=0.01))
    assert small.metric("loc_error_final_in").low > 0 and small.localize_alike
    chance = compare(controlled(n=8, own=1.0), controlled(0.01, n=8, own=1.0, localization=0.3))
    m = chance.metric("loc_error_final_in")
    assert abs(m.diff) > 0.1 and m.low < 0 < m.high and chance.localize_alike

    # two localizers by name aren't alike, however few trials there are to tell them apart by
    def named(rows_, name):
        return [{**row, "localizer": name} for row in rows_]

    encoders, wheels = "drive encoders + IMU", "tracking wheels + IMU"
    assert not compare(named(controlled(), encoders), named(controlled(), wheels)).localize_alike
    assert compare(named(controlled(), wheels), named(controlled(), wheels)).localize_alike
    # robot code doesn't say how it localizes: by its numbers
    assert compare(named(controlled(), "robot code"), named(controlled(), wheels)).localize_alike


def test_control_error_that_isnt_there_isnt_judged():
    """Results from before it was measured have none."""
    new = controlled(-0.3)
    old = [{k: v for k, v in row.items() if k != "control_error_in"} for row in new]
    for a, b in ((old, new), (new, old), (old, old)):
        held = rule(compare(a, b), "control error")
        assert held.holds and held.detail == "no numbers to judge"
        assert "control error" not in compare(a, b).improved


def test_a_crash_is_a_regression_and_leaves_the_numbers_to_the_others():
    from vexsim.bench.metrics import no_metrics

    def crashing(*seeds) -> list[dict]:
        made = rows(n=20)
        for seed in seeds:
            nothing = {k: v for k, v in no_metrics().as_dict().items() if k in made[seed]}
            made[seed] = {**made[seed], **nothing, "error": "robot code crashed"}
        return made

    c = compare(crashing(1), crashing(1, 5, 6))
    assert c.crashes == (1, 3, 2) and c.metric("final_error_in").n == 17
    assert c.success.lost == 2 and c.verdict == "regression"
    first = c.rules[0]
    assert (first.holds, first.detail) == (False, "0 new timeouts, 2 new crashes")
    assert "stopped with an error: A 1, B 3" in describe(c)
    assert compare(crashing(1), crashing(1)).verdict == "no regression"  # nothing new
    # B isn't marked down for finishing late, or lost, a trial that A crashed in
    b = crashing()
    b[1].update(timed_out=True, loc_error_max_in=7.0)
    c = compare(crashing(1), b)
    assert c.timeouts == (0, 1, 0) and c.crashes == (1, 0, 0) and c.verdict == "no regression"
    assert compare(crashing(2), b).timeouts == (0, 1, 1)
    # a side with nothing left to measure still gets its verdict
    c = compare(crashing(), crashing(*range(20)))
    assert c.verdict == "regression" and c.crashes == (0, 20, 20)
    assert "verdict: regression" in describe(c)


# --- what must be the same on both sides ---------------------------------------------------------


def started(**change) -> list[dict]:
    """Made-up trials with what their seeds drew; ``change`` as ``rows`` has it."""
    made = []
    for row in rows(n=10):
        s = row["seed"]
        row.update(
            true_start_x=0.1 * s, true_start_y=-0.2 * s, true_start_heading=0.5 * s,
            battery_soc=0.6 + 0.04 * s, **{"param:wheel.omni.lateral_mu": 0.15 + 0.01 * s},
        )  # fmt: skip
        for key, value in change.items():
            if callable(value):
                row[key] = value(s)
            else:
                row[key] = value if key not in row or isinstance(value, str) else row[key] + value
        made.append(row)
    return made


def test_a_seed_that_isnt_the_same_trial_on_both_sides_isnt_a_pair():
    assert compare(started(), started()).verdict == "no regression"

    # as trials.csv has them: text, to 4 decimals
    def text(value) -> str:
        return f"{value:.4f}" if isinstance(value, float) else str(value)

    written = [{key: text(value) for key, value in row.items()} for row in started()]
    assert compare(started(), written).verdict == "no regression"
    mu = "wheel.omni.lateral_mu"
    laid_out, elsewhere = ('{"offsets_in":{"goal":[' + x + ",0]}}" for x in ("0.1", "0.2"))
    for change, said in (
        ({"true_start_x": 0.01}, r"starts at \(0.00, -?0.00\) facing 0.0° in A and at \(0.01, "),
        ({"true_start_heading": -1.0}, "facing -1.0° in B"),
        ({"battery_soc": 0.1}, "seed 0 has battery charge 0.6 in A and 0.7 in B"),
        ({f"param:{mu}": 0.02}, f"has {mu} 0.15 in A and 0.17 in B"),
        ({"field_placement": elsewhere}, "has its field laid out differently in A and B"),
    ):
        a, b = started(field_placement=laid_out), started(**{"field_placement": laid_out, **change})
        with pytest.raises(ValueError, match=f"these trials don't pair: .*{said}.*10 of 10"):
            compare(a, b)
    # what one side doesn't record can't be told, and what a scenario assumes isn't a draw
    assert compare(rows(n=10), started()).seeds == list(range(10))
    caps = [started(**{"param:motor.voltage_cap": cap}) for cap in (0.0, 1.0)]
    assert compare(*caps).differs == []
    # a layout on another field is another field's, which is said
    a, b = started(field_placement=laid_out), started(field_placement=elsewhere)
    other = Difference("field", "none", "fields/override.yaml")
    assert compare(a, b, differs=[other]).differs == [other]


def test_a_small_parameter_is_told_from_another(tmp_path):
    """trials.csv kept 4 decimals: a rotor's inertia, drawn around 2e-6 in one benchmark and 4e-5
    in the other, was 0.0000 in both, and the two were taken for the same trials."""
    inertia = "param:motor.rotor_inertia_kgm2"
    sides = []
    for name, size in (("a", 2.123456e-6), ("again", 2.123456e-6), ("b", 4e-5)):
        made = [{**row, inertia: size * (1 + row["seed"])} for row in started()]
        sides.append(read_run(write_csv(tmp_path / f"{name}.csv", made)).rows)
    a, again, b = sides
    assert float(a[0][inertia]) == 2.123456e-6
    assert compare(a, again).verdict == "no regression"
    with pytest.raises(ValueError, match="has motor.rotor_inertia_kgm2 2.123e-06 in A and 4e-05"):
        compare(a, b)
    # written before it was kept whole, it's as good as it can be told
    rounded = [{**row, inertia: "0.0000"} for row in a]
    assert compare(rounded, rounded).verdict == "no regression"


def test_a_battery_each_side_fixes_is_said_not_refused():
    """How does it do on a low battery? The trials pair: it's a condition, as the noise is."""
    full, low = started(battery_soc=lambda s: 1.0), started(battery_soc=lambda s: 0.8)
    (d,) = compare(full, low).differs
    assert (d.what, d.a, d.b) == ("battery charge", "100%", "80%")
    (d,) = compare(full, started()).differs
    assert (d.what, d.a, d.b) == ("battery charge", "100%", "drawn per seed")
    assert compare(full, full).differs == compare(started(), started()).differs == []


def test_a_parameter_only_one_side_draws_is_said():
    plain, more = started(), started(**{"param:motor.coulomb_fraction": 0.05})
    (d,) = compare(plain, more).differs
    assert (d.what, d.a, d.b) == ("motor.coulomb_fraction", "the robot's own", "drawn per seed")


def test_seeds_only_one_side_has_are_left_out():
    c = compare(rows(n=10), rows(n=12))
    assert c.seeds == list(range(10)) and c.only_b == [10, 11] and c.only_a == []
    with pytest.raises(ValueError, match="no seed in common"):
        compare(rows(n=3), [{**r, "seed": r["seed"] + 100} for r in rows(n=3)])


# --- runs on disk, and the command -------------------------------------------------------------


def write_run(folder, *sides, assumes=None, **settings) -> None:
    folder.mkdir()
    with open(folder / "trials.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for side in sides:
            writer.writerows(side)
    if assumes is not None or settings:
        settings = {"assumes": assumes or {}, "ambient_c": 25.0, **settings}
        (folder / "bench.json").write_text(json.dumps(settings), encoding="utf-8")


def test_a_run_picks_a_combination_by_name(tmp_path):
    write_run(tmp_path / "run", rows("pure pursuit"), rows("RAMSETE"))
    run = read_run(tmp_path / "run")
    assert run.combinations() == [("loc", "pure pursuit"), ("loc", "RAMSETE")]
    assert run.pick("loc / RAMSETE")[0] == run.pick("RAMSETE")[0] == ("loc", "RAMSETE")
    with pytest.raises(ValueError, match="names none"):
        run.pick("boomerang")
    with pytest.raises(ValueError, match="has 2 combinations"):
        run.pick(None)
    assert read_run(tmp_path / "run" / "trials.csv").rows == run.rows


def test_bench_compare_compares_two_runs_and_says_its_verdict(tmp_path, capsys):
    same = {"motor.zero_voltage": "brake_mode", "motor.hold_target": "command"}
    write_run(tmp_path / "before", rows("RAMSETE"), assumes=same)
    write_run(tmp_path / "after", rows("RAMSETE", final_error_in=0.3), assumes=same)
    out = tmp_path / "compared.json"
    args = ["bench", "compare", str(tmp_path / "before"), str(tmp_path / "after")]
    assert main([*args, "--json", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "40 seeds paired" in printed and "verdict: regression" in printed
    assert "FAILS  final error up 0.15 in at most" in printed
    assert "assumed differently" not in printed
    [saved] = json.loads(out.read_text())
    assert saved["verdict"] == "regression" and saved["metrics"][0]["diff"] == pytest.approx(0.3)
    # a side with no numbers has null for them: JSON has no NaN
    empty = [{**row, "final_error_in": math.nan} for row in rows("RAMSETE")]
    write_run(tmp_path / "empty", empty, assumes=same)
    sides = ["bench", "compare", str(tmp_path / "before"), str(tmp_path / "empty")]
    assert main([*sides, "--json", str(tmp_path / "empty.json")]) == 0
    [saved] = json.loads((tmp_path / "empty.json").read_text(), parse_constant=pytest.fail)
    assert saved["metrics"][0]["mean_b"] is None
    # and a trials.csv cut short says so, with no traceback
    cut = (tmp_path / "after" / "trials.csv").read_text(encoding="utf-8").splitlines()
    (tmp_path / "after" / "trials.csv").write_text("\n".join([*cut[:-1], cut[-1][:20]]))
    capsys.readouterr()
    assert main(["bench", "compare", str(tmp_path / "before"), str(tmp_path / "after")]) == 1
    assert capsys.readouterr().out.startswith("error: ")
    assert main([*args, "--fail-on-regression"]) == 1

    # two combinations of one run
    write_run(tmp_path / "both", rows("pure pursuit"), rows("RAMSETE", final_error_in=-0.6))
    both = ["bench", "compare", str(tmp_path / "both")]
    assert main([*both, "--a", "pure pursuit", "--b", "RAMSETE"]) == 0
    assert "A: loc / pure pursuit" in capsys.readouterr().out
    assert main(both) == 1
    assert "say which with --a and --b" in capsys.readouterr().out

    # runs that assumed differently are compared, and say so
    write_run(
        tmp_path / "no_hold", rows("RAMSETE"), assumes={**same, "motor.zero_voltage": "no_hold"}
    )
    assert main(["bench", "compare", str(tmp_path / "before"), str(tmp_path / "no_hold")]) == 0
    assert "note: the runs assumed differently" in capsys.readouterr().out
    # one from before the voltage cap was recorded doesn't say: that isn't a difference
    write_run(tmp_path / "newer", rows("RAMSETE"), assumes={**same, "motor.voltage_cap": "none"})
    assert main(["bench", "compare", str(tmp_path / "before"), str(tmp_path / "newer")]) == 0
    assert "assumed differently" not in capsys.readouterr().out


DRIVE = {"type": "drive", "distance_in": 24.0, "tolerance_in": 1.0}
RAN = {
    "task": DRIVE, "rules": None, "sensor_preset": "default (legacy)", "field": None,
    "robot": {"path": "robots/clawbot.yaml", "digest": "aa"}, "time_limit_s": 10.0,
    "disturbances": [], "settle_window_s": 0.5,
}  # fmt: skip


def test_bench_compare_says_what_two_runs_differ_in(tmp_path, capsys):
    """Another robot, rule set or noise is a comparison people make: it's made, and said."""
    write_run(tmp_path / "before", rows("RAMSETE"), **RAN)
    out = tmp_path / "compared.json"

    def compared(name: str, **changed) -> tuple[int, str, list | None]:
        write_run(tmp_path / name, rows("RAMSETE"), **{**RAN, **changed})
        out.unlink(missing_ok=True)
        args = ["bench", "compare", str(tmp_path / "before"), str(tmp_path / name)]
        code = main([*args, "--json", str(out)])
        said = json.loads(out.read_text(encoding="utf-8")) if out.exists() else [None]
        return code, capsys.readouterr().out, said[0]

    code, printed, c = compared("same", robot={"path": "elsewhere/clawbot.yaml", "digest": "aa"})
    assert (code, c["differs"], c["unrecorded"]) == (0, [], []) and "note:" not in printed
    shove = {"type": "push", "at_s": 1.2, "duration_s": 0.3, "force_n": [0, 25]}
    field = {"path": "fields/override.yaml", "digest": "f"}
    code, printed, c = compared(
        "other", robot={"path": "robots/tank.yaml", "digest": "bb"}, rules="override", field=field,
        sensor_preset="ideal", disturbances=[shove], time_limit_s=5.0,
    )  # fmt: skip
    assert code == 0 and c["verdict"] == "no regression"
    assert [(d["what"], d["a"], d["b"]) for d in c["differs"]] == [
        ("robot", "robots/clawbot.yaml", "robots/tank.yaml"),
        ("motor rules", "none", "override"),
        ("field", "none", "fields/override.yaml"),
        ("sensor noise", "default (legacy)", "ideal"),
        ("disturbances", "none", "push (0, 25) N for 0.3 s at 1.2 s"),
        ("time limit", "10 s", "5 s"),
    ]
    said = "note: the two differ in robot: A robots/clawbot.yaml, B robots/tank.yaml\n"
    assert said in printed and "note: the two differ in time limit: A 10 s, B 5 s\n" in printed
    # the same file, edited between the two
    _, printed, _ = compared("edited", robot={**RAN["robot"], "digest": "cc"})
    assert "differ in robot: A robots/clawbot.yaml, B the same file, changed" in printed
    # charged for its CPU time, which only a benchmark that was says
    charged = {"path": "cpu.json", "factor": 25.0, "digest": "ee"}
    _, printed, _ = compared("charged", cpu_charged=charged)
    assert "note: the two differ in CPU time charged: A none, B cpu.json at 25×\n" in printed

    # an older one doesn't say: unknown, which isn't different
    write_run(tmp_path / "old", rows("RAMSETE"), rules=None, sensor_preset="default (legacy)")
    assert main(["bench", "compare", str(tmp_path / "old"), str(tmp_path / "before")]) == 0
    printed = capsys.readouterr().out
    assert "note: not recorded, so not checked: task, robot, field, disturbances, " in printed
    assert "differ in" not in printed

    # another task isn't compared: no verdict, and no file
    code, printed, c = compared("longer", task={**DRIVE, "distance_in": 48.0})
    assert (code, c) == (1, None) and "verdict" not in printed
    assert printed.startswith(
        "error: A and B ran different tasks: A to drive 24 in, tolerance 1 in; B to drive 48 in"
    )


def test_the_comparison_knows_robot_codes_localizer_by_its_name():
    from vexsim.bench import trial

    assert ROBOT_CODE == trial.ROBOT_CODE
