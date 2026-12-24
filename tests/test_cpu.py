"""Exercise live accounting and deterministic replay in the real robot host."""

import json
from pathlib import Path

import pytest

from vexsim.bridge import cpu
from vexsim.bridge.host import RobotHost
from vexsim.ui.protocol import CpuFront

PROJECT = Path(__file__).parent / "cpp/bridge_test"


@pytest.fixture(scope="module")
def host_exe(build):
    return build(PROJECT).executable


def test_load_and_observer_do_not_move_the_clock(host_exe):
    def run(config):
        host = RobotHost(host_exe, [], cpu=config, env={"VEXSIM_TEST": "cpu_load"})
        try:
            t = 0
            wake = []
            while t is not None:
                wake.append(t)
                t = host.run(t, ["MODE 1 initialize 0"] if t == 0 else []).next_wake_us
            if config:
                profile = cpu.summarize(host.profile(), 1, config)
                assert set(profile["host_kernels_us"]) == set(cpu.KEYS)
                (task,) = profile["tasks"]
                assert task["name"] == "control"
                assert task["period_ms"] == 10
                print(f"Synthetic 2 ms every 10 ms: {task['utilization_pct']:.3f}%")
                assert 18 <= task["utilization_pct"] <= 22
            return wake
        finally:
            host.close()

    assert run(None) == run({"mode": "measure"}) == list(range(0, 1000001, 10000))


def test_charge_clocks_motor_and_relative_delay(host_exe):
    request = {"mode": "charge", "costs": {"1": [2000, 0]}}
    for _ in range(2):
        host = RobotHost(
            host_exe, [(1, "motor", "green")], cpu=request, env={"VEXSIM_TEST": "cpu_clock"}
        )
        try:
            assert not host.run(0, ["MODE 1 initialize 0"]).commands
            assert not host.run(1000).commands
            r = host.run(2000)
            assert "clock 0 2000" in r.console
            assert any(c[0] == "M" and c[1] == "1" for c in r.commands)
            assert r.next_wake_us == 12000
            assert "wake 12" in host.run(12000).console
            result = cpu.summarize(host.profile(), 0.012, request)
            assert not result["host_kernels_us"]
            assert result["tasks"][0]["max_ms"] == 2
        finally:
            host.close()


def test_replay_cannot_spend_time_before_a_phase_starts(host_exe):
    request = {"mode": "charge", "costs": {"1": [500, 0]}}
    host = RobotHost(
        host_exe, [(1, "motor", "green")], cpu=request, env={"VEXSIM_TEST": "cpu_clock"}
    )
    try:
        reply = host.run(7000, ["MODE 1 initialize 0"])
        assert not reply.commands and reply.next_wake_us == 7500
        assert "clock 7000 7500" in host.run(7500).console
    finally:
        host.close()


def test_charged_slices_share_ticks_and_wait_for_high_priority(host_exe):
    request = {
        "mode": "charge",
        "costs": {"1": [0], "2": [3000], "3": [1000], "4": [0], "5": [0, 1000]},
    }
    host = RobotHost(host_exe, [], cpu=request, env={"VEXSIM_TEST": "cpu_priority"})
    try:
        events = []
        for tick in range(7):
            reply = host.run(tick * 1000, ["MODE 1 initialize 0"] if not tick else [])
            events.extend((tick, text) for text in reply.console)
        assert events == [(2, "high"), (3, "b"), (5, "a"), (5, "low")]
        result = cpu.summarize(host.profile(), 0.006, request)
        a = next(t for t in result["tasks"] if t["name"] == "a")
        assert a["approximate"] and a["max_ms"] == 3
    finally:
        host.close()


def test_calibration_band_and_response():
    host = dict.fromkeys(cpu.KEYS, 2)
    brain = dict.fromkeys(cpu.KEYS, 8)
    brain["trig"], brain["rays"] = 4, 16
    k, low, high, ratios, source = cpu.scale(host, brain)
    assert k == pytest.approx(4)
    assert (low, high, len(ratios), source) == (2, 8, 7, "V5 session")
    tasks = [
        dict(priority=p, period_ms=t, brain_p95_ms=c)
        for p, t, c in [(8, 10, 3), (8, 10, 2), (9, 4, 1)]
    ]
    cpu.responses(tasks)
    assert [t["response_ms"] for t in tasks] == [7, 7, 1]
    assert tasks[0]["reading_age_ms"] == 17
    tasks[0]["brain_p95_ms"] = 10
    cpu.responses(tasks)
    assert tasks[0]["overrun"]


def test_front_includes_near_best_and_budget_choice(tmp_path):
    trials = []
    for setting, cost, error in [("a", 20, 1.08), ("b", 35, 1.04), ("c", 65, 1), ("d", 45, 1.1)]:
        t = dict(period_ms=10, name="motion control", response_ms=1, brain_mean_ms=1)
        profile = dict(source="test", total_pct=cost, tasks=[t])
        trials.append(dict(run="A", setting=setting, seed=0, error_in=error, profile=profile))
    report = cpu.write_trials(tmp_path, trials, budget=60, epsilon=0.1, control_ms=2)
    a, b, c, d = report["points"]
    assert a["cheapest_near_best"] and b["best_in_budget"]
    assert c["front"] and not c["within_budget"] and not d["front"]
    assert (
        json.loads((tmp_path / "cpu.json").read_text(encoding="utf8"))["points"] == report["points"]
    )


def test_a_setting_that_lost_seeds_isnt_compared():
    """One that finished 1 seed of 5, its easiest, was called the best."""
    control = dict(name="motion control", period_ms=10, response_ms=1, brain_mean_ms=1)

    def trial(setting, seed, cost, error):
        profile = dict(source="test", total_pct=cost, tasks=[control])
        return dict(run="A", setting=setting, seed=seed, error_in=error, profile=profile)

    whole = [trial("512", seed, 20, 1 + seed / 10) for seed in range(5)]
    crashed = [trial("256", 0, 10, 0.4), trial("256", 1, 10, None)]  # (one never said a pose)
    picks = ("front", "cheapest_near_best", "best_in_budget")
    for seeds in (None, range(5)):
        full, part = cpu.frontier([*whole, *crashed], seeds=seeds)
        assert all(full[pick] for pick in picks) and (full["trials"], full["asked"]) == (5, 5)
        assert not any(part[pick] for pick in picks) and not part["within_budget"]
        assert (part["trials"], part["asked"], part["complete"]) == (1, 5, False)
    # every setting lost the same one: only what was asked for says so
    fewer = [t for t in whole if t["seed"] != 4]
    assert cpu.frontier(fewer)[0]["front"]
    assert not cpu.frontier(fewer, seeds=range(5))[0]["front"]
    # one that crashed every time left nothing here: it's in the table for having been asked for
    limits = dict(budget=60, epsilon=0.1, control_ms=2)
    asked = [("A", "128"), ("A", "512")]
    points = cpu.frontier(fewer, asked=asked, seeds=range(5), **limits)
    assert [(p["setting"], p["trials"], p["p95_in"] is None) for p in points] == [
        ("128", 0, True),
        ("512", 4, False),
    ]
    said = cpu.summary_lines(dict(source="test", points=points, **limits))
    assert said[1] == "  A / 128  not compared: 0 of its 5 seeds gave a result"
    assert said[2].endswith("not compared: 4 of its 5 seeds gave a result")
    assert "every seed's result" in said[3]
    CpuFront(source="test", points=points, advice="", **limits)  # (as the page takes them)


def test_p95_is_the_one_the_benchmarks_have():
    from vexsim.bench.compare import paired

    values = [3.0, 1.0, 2.0, 5.0, 4.0]
    assert cpu.p95(values) == paired("x", values, values).p95_a == 4.8


def test_unknown_control_response_in_one_seed_excludes_the_setting():
    control = dict(name="motion control", period_ms=10, response_ms=1, brain_mean_ms=0.4)

    def trial(seed, tasks):
        profile = dict(total_pct=25, tasks=tasks)
        return dict(run="A", setting="a", seed=seed, error_in=1, profile=profile)

    for unknown in ([], [dict(control, response_ms=None)], [dict(control, name="logging")]):
        (point,) = cpu.frontier([trial(0, [control]), trial(1, unknown)])
        assert point["control_ms"] is None
        assert not point["within_budget"] and not point["best_in_budget"]


def test_replay_rejects_missing_and_malformed_tables(tmp_path):
    import argparse

    parser = argparse.ArgumentParser()
    cpu.options(parser, run=True)
    with pytest.raises(ValueError):
        cpu.config(parser.parse_args(["--cpu", "charge"]))
    f = tmp_path / "bad.json"
    f.write_text('{"costs_us":{"1":[-1]}}')
    with pytest.raises(ValueError):
        cpu.config(parser.parse_args(["--cpu", "charge", "--cpu-costs", str(f)]))


def test_observing_a_cpp_benchmark_leaves_the_trial_file_identical(tmp_path, in_cache):
    from vexsim.bench.report import write_csv, write_report
    from vexsim.bench.runner import run_bench

    path = Path(__file__).parents[1] / "examples/scenarios/s_curve.yaml"
    with in_cache():
        off = run_bench(path, [0], controllers=["RAMSETE"], workers=1)
        measured = run_bench(path, [0], controllers=["RAMSETE"], workers=1, cpu={"mode": "measure"})
    assert (
        write_csv(tmp_path / "off.csv", off.rows).read_bytes()
        == write_csv(tmp_path / "on.csv", measured.rows).read_bytes()
    )
    assert not off.cpu_trials
    (trial,) = measured.cpu_trials
    assert trial["profile"]["costs_us"]
    assert any(task["period_ms"] for task in trial["profile"]["tasks"])
    # the budget's table knows how many seeds were asked for: had another crashed, it would say so
    pytest.importorskip("matplotlib")
    for seeds, complete in (([0], True), ([0, 1], False)):
        measured.seeds = seeds
        write_report(measured, tmp_path / "out", worst_cases=False)
        (point,) = measured.cpu_summary["points"]
        assert (point["complete"], point["asked"]) == (complete, len(seeds))
    measured.cpu_trials = [{**trial, "setting": "another"}]
    assert [p["trials"] for p in measured.write_cpu(tmp_path)["points"]] == [0, 1]
