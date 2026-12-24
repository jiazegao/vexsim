"""Phase 19.3: two benchmark runs compared trial by trial, paired by seed, and judged."""

from __future__ import annotations

import csv
import json
import math

import pytest

from vexsim.bench.compare import (
    compare,
    mcnemar,
    paired,
    read_run,
    t_quantile,
    wilson,
)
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

    assert failing(timed_out=lambda seed, row: seed == 3) == ["no new timeouts"]
    assert failing(gave_up=lambda seed, row: seed == 3) == ["no new timeouts"]  # its own account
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


def test_seeds_only_one_side_has_are_left_out():
    c = compare(rows(n=10), rows(n=12))
    assert c.seeds == list(range(10)) and c.only_b == [10, 11] and c.only_a == []
    with pytest.raises(ValueError, match="no seed in common"):
        compare(rows(n=3), [{**r, "seed": r["seed"] + 100} for r in rows(n=3)])


# --- runs on disk, and the command -------------------------------------------------------------


def write_run(folder, *sides, assumes=None) -> None:
    folder.mkdir()
    with open(folder / "trials.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for side in sides:
            writer.writerows(side)
    if assumes is not None:
        settings = {"assumes": assumes, "ambient_c": 25.0}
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
