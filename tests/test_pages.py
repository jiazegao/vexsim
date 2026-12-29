"""The browser app's pages (phase 11.5): jobs with progress, the results they keep, sweeps,
benchmarks, calibration and analysis, through their services and the server."""

import csv
import math
import os
import time
from pathlib import Path

import numpy as np
import pytest

from tests.conftest import ROOT
from vexsim.app import results
from vexsim.app.jobs import JobManager
from vexsim.app.jsonsafe import finite
from vexsim.app.launch import RunConfiguration, read_configurations
from vexsim.app.sweeps import (
    PLACEMENT_STREAM,
    Sweep,
    SweepError,
    as_run,
    expand,
    label,
    log_names,
    measure,
    rank,
    ranking_lines,
    read_sweeps,
    replay_seconds,
    replays,
    run_trial,
    summarize,
    summary_lines,
    trial_count,
    variations,
    waiting_for_logs,
    write_sweeps,
)
from vexsim.cli import main
from vexsim.ui.protocol import (
    BenchResult,
    CalibrationResult,
    Drift,
    MotorCurves,
    Odometry,
    RoutinePlan,
    ScenarioInfo,
    SweepResult,
)

ROBOT_LOG = "examples/logs/full_omni_routine.csv"
TOKEN = "test-token"


@pytest.fixture(autouse=True)
def elsewhere(tmp_path, monkeypatch):
    """Runs and results go to a temporary folder, not the repository's .vexsim (job
    processes inherit the variables)."""
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


# --- jobs ---------------------------------------------------------------------------------


def test_jobs_report_progress_and_parts_of_their_result():
    jobs = JobManager()
    heard = []
    jobs.add_listener(lambda event, job, line: heard.append(event))
    items = [{"trial": 1}, {"trial": 2, "error_in": float("nan")}]
    job = jobs.submit("echo", {"items": items, "result": np.float64(2.5)})
    assert jobs.wait(job, 30) and job.state == "succeeded"
    assert job.items == [{"trial": 1}, {"trial": 2, "error_in": None}]  # JSON can't hold NaN
    assert job.progress == (2, 2) and {"progress", "item"} <= set(heard)
    later = job.to_dict(items_since=1)
    assert later["items"] == [{"trial": 2, "error_in": None}] and later["items_size"] == 2
    brief = job.to_dict(brief=True)  # as GET /api/jobs lists it
    assert brief["log"] == brief["items"] == [] and brief["result"] is None


def test_data_for_browsers_is_plain_json():
    data = {"a": np.float32(1.5), "b": np.array([1, 2]), "c": [math.inf, np.bool_(True)], 3: None}
    assert finite(data) == {"a": 1.5, "b": [1, 2], "c": [None, True], "3": None}


# --- the results the long jobs keep -----------------------------------------------------------


def test_results_are_kept_newest_first_and_pruned(tmp_path):
    root = tmp_path / "bench"
    first, folder = results.new_result(root)
    (folder / "trials.csv").write_text("seed\n0\n")
    results.write_result(folder, "bench", "S-curve", "2 trials", {"rows": [1.5, math.nan]})
    time.sleep(0.1)  # a clock tick apart even on Windows
    second, folder2 = results.new_result(root)
    results.write_result(folder2, "bench", "Pose", "1 trial", {})
    listed = results.list_results(root)
    assert [a["id"] for a in listed] == [second, first] and listed[1]["title"] == "S-curve"
    assert results.read_result(root, first)["rows"] == [1.5, None]
    assert results.result_file(root, first, "trials.csv").read_text() == "seed\n0\n"
    with pytest.raises(ValueError):
        results.result_file(root, first, "../../elsewhere.txt")
    with pytest.raises(FileNotFoundError):
        results.result_file(root, first, "report.html")
    with pytest.raises(ValueError):
        results.read_result(root, "../x")

    abandoned, partial = results.new_result(root)  # a job cancelled partway: no result.json
    os.utime(partial, (time.time() - 2 * results.STALE_S,) * 2)
    assert set(results.prune(root, keep=1)) == {first, abandoned}
    assert [a["id"] for a in results.list_results(root)] == [second]
    results.delete_result(root, second)
    assert results.list_results(root) == []
    assert results.results_root("ws", "sweeps") == Path(os.environ["VEXSIM_RESULTS_DIR"]) / "sweeps"


# --- sweeps ------------------------------------------------------------------------------------


def saved(name, **spec):
    return RunConfiguration(name=name, robot="robot.yaml", **spec)


def test_a_sweep_runs_each_saved_run_per_variation_and_seed():
    configurations = [
        saved("Left", start=(60, 0, 0), env={"AUTON": "Left", "MODE": "saved"}),
        saved("Right", start=(-60, 0, 180), env={"AUTON": "Right"}),
    ]
    sweep = Sweep(
        name="s",
        runs=["Right", "Left"],
        vary={"MODE": ["a", "b"], "SPEED": ["1", "2"]},
        seeds=2,
        first_seed=5,
        placement_sd=(0.5, 0.5, 1),
    )
    assert [label(v) for v in variations(sweep)] == [
        "MODE=a, SPEED=1", "MODE=a, SPEED=2", "MODE=b, SPEED=1", "MODE=b, SPEED=2",
    ]  # fmt: skip
    trials = expand(sweep, configurations)
    assert len(trials) == 2 * 4 * 2 and [t.index for t in trials] == list(range(16))
    first = trials[0]
    assert (first.run, first.variation, first.seed) == ("Right", {"MODE": "a", "SPEED": "1"}, 5)
    assert first.spec.env == {"AUTON": "Right", "MODE": "a", "SPEED": "1"}  # varied over saved
    assert first.spec.seed == 5 and first.spec.robot == "robot.yaml"
    # a seed puts the robot down the same way for every run and variation, as a hand would
    dx, dy, dh = np.random.default_rng([5, PLACEMENT_STREAM]).normal(0.0, (0.5, 0.5, 1))
    for t in trials:
        if t.seed == 5:
            base = (60, 0, 0) if t.run == "Left" else (-60, 0, 180)
            assert t.spec.start == pytest.approx((base[0] + dx, base[1] + dy, base[2] + dh))
    still = expand(Sweep(name="s", runs=["Left"]), configurations)
    assert [label(t.variation) for t in still] == ["as saved"] * 3
    assert all(t.spec.start == (60, 0, 0) for t in still)  # no placement error asked for

    with pytest.raises(SweepError, match="no saved run named 'Up'"):
        expand(Sweep(name="s", runs=["Up"]), configurations)
    with pytest.raises(SweepError, match="listed twice"):
        expand(Sweep(name="s", runs=["Left", "Left"]), configurations)
    with pytest.raises(SweepError, match="at most 5000"):
        expand(
            Sweep(name="s", runs=["Left"], vary={"X": list("abcdefghijk")}, seeds=500),
            configurations,
        )


def test_sweep_values_are_what_a_program_reads_from_its_environment():
    sweep = Sweep.model_validate({"name": "s", "runs": ["r"], "vary": {"X": [1, 2.5, True]}})
    assert sweep.vary == {"X": ["1", "2.5", "true"]}
    with pytest.raises(ValueError):
        Sweep.model_validate({"name": "s", "runs": ["r"], "vary": {"NOT A NAME": ["1"]}})
    with pytest.raises(ValueError):
        Sweep.model_validate({"name": "s", "runs": ["r"], "vary": {"X": []}})


def test_sweeps_round_trip_through_sweeps_yaml(tmp_path):
    assert read_sweeps(tmp_path) == []
    sweeps = [
        Sweep(name="Quick", runs=["A"], seeds=1, max_seconds=5),
        Sweep(name="Full", description="it all", runs=["A", "B"], vary={"T": ["x", "y"]},
              placement_sd=(0.5, 0.5, 1), first_seed=3),
    ]  # fmt: skip
    path = write_sweeps(tmp_path, sweeps)
    text = path.read_text(encoding="utf-8")
    assert text.startswith("# Sweeps for `vexsim ui`") and "T: [x, y]" in text
    assert "placement_sd: [0.5, 0.5, 1]" in text and "\n\n  - name: Full" in text
    assert read_sweeps(tmp_path) == sweeps
    with pytest.raises(SweepError, match="two sweeps are named"):
        write_sweeps(tmp_path, [sweeps[0], sweeps[0]])
    path.write_text("sweeps:\n  - name: x\n    runs: []\n", encoding="utf-8")
    with pytest.raises(SweepError, match=r"sweep 1 \(x\): runs"):
        read_sweeps(tmp_path)


def test_the_six_bars_evaluation_is_saved_as_a_sweep():
    """The repository's sweep: team 1239E's six-bar program on FBLib, each of its saved runs
    with RCL and MCL and with odometry alone, on the robot as its CAD has it (as it plays a
    match, lift motor 20 unplugged, but in Skills)."""
    sweeps = {s.name: s for s in read_sweeps(ROOT)}
    configurations = read_configurations(ROOT)
    trials = expand(sweeps["1239E six-bar on FBLib: RCL + MCL vs odometry"], configurations)
    assert len(trials) == 4 * 2 * 6  # every saved routine, both localizations, 6 seeds
    assert {t.spec.program for t in trials} == {"examples/pros_projects/1239e_six_bar_fblib"}
    skills = {t.spec.robot for t in trials if t.spec.routine == "skills"}
    assert skills == {"examples/robots/1239e_six_bar_cad.yaml"}
    matches = {t.spec.robot for t in trials if t.spec.routine != "skills"}
    assert matches == {"examples/robots/1239e_six_bar_cad_match.yaml"}
    assert {t.variation["FBLIB_TRACKING"] for t in trials} == {"rcl+mcl", "odom"}
    assert len({(t.run, t.seed) for t in trials}) == 4 * 6  # each run and seed, both ways


def test_a_trial_is_measured_while_its_program_runs():
    def row(t, phase, true, estimate):
        return [t, phase, *true, *(estimate or (math.nan,) * 3)]

    rows = [row(0.0, "initialize", (0, 0, 0), None), row(0.01, "initialize", (0, 0, 0), (0, 0, 0))]
    rows += [row(1.0 + k * 0.01, "autonomous", (k, 0, 0), (k, 0.1 * k, 2)) for k in range(25)]
    rows[12] = row(1.1, "autonomous", (10, 0, 0), None)  # no estimate for a moment
    rows.append(row(1.25, "done", (30, 0, 0), (30, 0, 0)))
    m = measure(rows)
    assert m["seconds"] == pytest.approx(0.24) and m["end"] == [24, 0, 0]
    assert m["end_estimate"] == pytest.approx([24, 2.4, 2]) and m["final_in"] == pytest.approx(2.4)
    assert m["max_in"] == pytest.approx(2.4) and m["max_deg"] == pytest.approx(2)
    errors = [0.1 * k for k in range(25) if k != 10]
    assert m["mean_in"] == pytest.approx(sum(errors) / len(errors))
    assert m["trace"] == [0.0, None, 2.0]  # every 0.1 s from the first estimate; none at 1.1 s
    assert measure([])["mean_in"] is None and measure([])["trace"] == []
    assert m["lost"] is False and measure([])["lost"] is None  # never 6 in off
    rows.insert(-1, row(1.245, "autonomous", (24, 0, 0), (24, 7, 0)))
    assert measure(rows)["lost"] is True


def step(number, label, result, end, **more):
    """A step's row, as a trial keeps it (runtime/motions.py's ``Motion.row``)."""
    row = {
        "number": number, "name": label.split()[0], "label": label, "phase": "autonomous",
        "target": {}, "started_s": 0.0, "ended_s": 1.0, "duration_s": 1.0, "result": result,
        "end": end, "pose": None, "estimate": None, "error_in": None, "error_deg": None,
        "believed_in": None, "believed_deg": None, "localization_in": None,
        "exit_speed_in_s": 0.0, "exit_yaw_deg_s": 0.0, "moving": False, "missed": False,
    }  # fmt: skip
    return {**row, **more}


def test_a_sweeps_steps_are_summed_up_over_its_seeds():
    def trial(seed, steps, seconds, gap, lost=False, cut=False):
        period = {
            "name": "autonomous", "limit_s": None, "seconds": seconds, "cut": cut,
            "overran": seconds > 15, "pose": None, "estimate": None, "perimeter_gap_in": gap,
            "perimeter_clear": gap > 0.02,
        }  # fmt: skip
        return {
            "run": "Left", "variation": "as saved", "seed": seed, "finished": True,
            "error": None, "seconds": seconds, "mean_in": 0.5 + seed, "max_in": 1.0 + seed,
            "final_in": 0.25 * (seed + 1), "lost": lost, "steps": steps, "autonomous": period,
        }  # fmt: skip

    drive, turn = "moveToPoint (24, 0)", "turnToHeading 90°"
    rows = [
        trial(0, [step(1, drive, "settled", "settled", error_in=0.5, believed_in=0.25),
                  step(2, turn, "settled", "settled", error_deg=1.0, believed_deg=0.5)], 14.0, 3.0),
        trial(1, [step(1, drive, "timeout", "gave up", error_in=2.5, believed_in=2.0),
                  step(2, turn, "settled", "settled", error_deg=3.0, believed_deg=1.0,
                       moving=True, missed=True)], 15.5, 0.0),
        trial(2, [step(1, drive, "settled", "settled", error_in=0.75, believed_in=0.5),
                  step(2, turn, None, None, ended_s=None, duration_s=None),
                  step(3, "wait", None, None, started_s=None, ended_s=None, duration_s=None)],
              16.0, 5.0, lost=True),
    ]  # fmt: skip
    rows.append({**trial(0, [], 3.0, 9.0), "variation": "odom"})
    first, other = summarize(rows)
    assert (first["run"], first["variation"], first["trials"]) == ("Left", "as saved", 3)
    assert other["variation"] == "odom" and other["steps"] == []
    assert first["late"] == 2 and first["autonomous_limit_s"] == 15  # 15.5 and 16 s
    assert first["perimeter_checked"] == 3 and first["perimeter_clear"] == 2
    assert first["perimeter_gap_in"]["min"] == 0.0 and first["lost"] == 1
    assert first["autonomous_s"]["mean"] == pytest.approx(15.1666, abs=1e-3)
    assert first["final_in"] == {
        "n": 3, "mean": 0.5, "p95": pytest.approx(0.725), "min": 0.25, "max": 0.75,
    }  # fmt: skip
    one, two, three = first["steps"]
    assert one["label"] == drive and one["results"] == {"settled": 2, "timeout": 1}
    assert one["error_in"]["mean"] == pytest.approx(1.25) and one["error_in"]["max"] == 2.5
    assert one["believed_in"]["mean"] == pytest.approx(2.75 / 3) and one["error_deg"] is None
    assert two["results"] == {"settled": 2, "still going": 1} and two["ended"] == 2
    assert two["error_deg"]["n"] == 2 and (two["moving"], two["missed"]) == (1, 1)
    assert three["results"] == {"not reached": 1} and three["ended"] == 0
    text = "\n".join(summary_lines([first]))
    assert "Left, as saved: 3 trials" in text
    assert "2 of 3 past its 15 s" in text
    assert "clear of the perimeter in 2 of 3 (the nearest wall 0.00 in away" in text
    assert "lost (over 6 in off at some point) in 1 of 3" in text
    assert "1.25 / 2.3" in text and "/ 2.50 in" in text and "settled 2, timeout 1" in text
    assert "settled while moving 1; outside its tolerance 1" in text
    assert "not reached 1" in text


MOTIONS_WORKSPACE = """\
version: 1
configurations:
  - name: Motions
    robot: {robot}
    program: {project}
    field: {field}
    env: {{VEXSIM_TEST: motions}}
"""


def test_a_sweep_from_the_command_line_says_how_each_motion_went(tmp_path, in_cache, capsys):
    """`vexsim sweep`: the bridge tests' program, which reports five motions, over two
    seeds: what it prints, and what it keeps."""
    from tests.test_bridge import TEST_PROJECT

    examples = ROOT / "examples"
    workspace = tmp_path / "ws"
    (workspace / ".vexsim").mkdir(parents=True)
    (workspace / ".vexsim" / "launch.yaml").write_text(
        MOTIONS_WORKSPACE.format(
            robot=(examples / "robots" / "full_omni_6m.yaml").as_posix(),
            project=TEST_PROJECT.as_posix(),
            field=(examples / "fields" / "v5rc_empty.yaml").as_posix(),
        ),
        encoding="utf-8",
    )
    out = tmp_path / "kept"
    args = ["sweep", "--root", str(workspace), "--runs", "Motions", "--seeds", "2"]
    args += ["--placement", "0.5,0.5,1", "--workers", "1", "--max-seconds", "20"]
    with in_cache():
        assert main([*args, "--out", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "sweep: 1 run x 1 variation x 2 seeds: 2 trials" in printed
    assert "Motions, as saved: 2 trials" in printed
    assert "all within its 15 s" in printed and "clear of the perimeter in 2 of 2" in printed
    assert "drive (24, 0)" in printed and "settled while moving 2" in printed
    assert "still going 2" in printed  # the fifth, when its autonomous returned
    (kept,) = results.list_results(out)
    result = SweepResult.model_validate(results.read_result(out, kept["id"]))
    assert result.files == ["trials.csv", "steps.csv"]
    assert len(result.summary) == 1 and len(result.summary[0].steps) == 5
    assert [len(trial.steps) for trial in result.trials] == [5, 5]
    assert result.trials[0].autonomous.perimeter_clear and result.trials[0].lost is False
    second = result.summary[0].steps[1]
    assert second.moving == 2 and second.missed == 2 and second.error_in.n == 2
    folder = results.result_dir(out, kept["id"])
    with (folder / "steps.csv").open(newline="", encoding="utf-8") as file:
        steps = list(csv.DictReader(file))
    assert len(steps) == 10 and steps[1]["label"] == "drive (24, 0)"
    assert steps[1]["moving"] == "True"
    with (folder / "trials.csv").open(newline="", encoding="utf-8") as file:
        (first, _) = list(csv.DictReader(file))
    assert (first["lost"], first["late"], first["perimeter_clear"]) == ("False", "False", "True")
    assert float(first["autonomous_s"]) == pytest.approx(result.trials[0].autonomous.seconds)
    # the summary alone, as JSON, and what a sweep can't be
    with in_cache():
        assert main([*args, "--out", str(out), "--json", "--seeds", "1"]) == 0
    assert '"summary"' in capsys.readouterr().out
    assert main(["sweep", "--root", str(workspace), "--list"]) == 0
    assert "has no sweeps" in capsys.readouterr().out
    assert main(["sweep", "--root", str(workspace), "Nope"]) == 1
    assert "no sweep named 'Nope'" in capsys.readouterr().out
    assert main(["sweep", "--root", str(workspace), "--runs", "Nope"]) == 1
    assert "no saved run named 'Nope'" in capsys.readouterr().out
    assert main(["sweep", "--root", str(workspace), "--runs", "Motions", "--vary", "X"]) == 1
    assert "--vary takes NAME=value" in capsys.readouterr().out


def test_a_sweeps_variations_are_ranked_by_the_codes_position_error():
    """Best first, each variation over every run and seed that has an estimate; one with no
    estimate last; nothing to rank with one variation."""

    def row(run, variation, mean, final, worst, lost=False, error=None, seed=0):
        return {
            "run": run, "seed": seed, "variation": variation, "mean_in": mean,
            "final_in": final, "max_in": worst, "lost": lost, "error": error,
        }  # fmt: skip

    rows = [
        row("left", "0", 2.0, 1.0, 5.0), row("right", "0", 4.0, 3.0, 9.0, lost=True),
        row("left", "20", 1.0, 0.5, 3.0), row("right", "20", 2.0, 1.5, 4.0),
        row("left", "40", 1.5, 2.5, 3.5), row("right", "40", 1.5, 0.5, 7.0),
        row("left", "off", None, None, None), row("right", "off", None, None, None, error="x"),
    ]  # fmt: skip
    ranking = rank(rows)
    assert [r["variation"] for r in ranking] == ["20", "40", "0", "off"]  # (1.5, 1.5, 3.0, none)
    best, _, worst, none = ranking
    assert best == {
        "variation": "20", "runs": 2, "trials": 2, "failed": 0, "estimated": 2, "missed": 0,
        "lost": 0, "mean_in": 1.5, "final_in": 1.0, "max_in": 4.0,
    }  # fmt: skip
    assert worst["lost"] == 1 and worst["max_in"] == 9.0
    assert none["mean_in"] is None and none["estimated"] == 0 and none["failed"] == 1
    lines = ranking_lines(ranking, ["LAG_MS"])
    assert lines[0].startswith("ranked by how far the code's position was from the truth")
    assert "each over 2 trials (2 runs)" in lines[0] and "LAG_MS" in lines[1]
    assert lines[2].split()[:4] == ["1", "20", "1.50", "in"] and lines[2].endswith("0 of 2")
    assert lines[-1].split()[:2] == ["-", "off"] and "no estimate" in lines[-1]
    assert rank(rows[:2]) == [] and ranking_lines([]) == []


def test_a_variation_that_failed_on_the_hard_trials_isnt_ranked():
    """One that only got through the easy seed led the ranking. A seed that nothing got through is
    held against none of them."""

    def row(variation, seed, mean):
        error = None if mean else "it stopped"
        return {
            "run": "left", "seed": seed, "variation": variation, "mean_in": mean,
            "final_in": mean, "max_in": mean, "lost": False, "error": error,
        }  # fmt: skip

    means = {"a": (1.0, 3.0, None), "b": (0.8, None, None), "c": (1.2, 3.2, None)}
    ranking = rank([row(v, k, mean) for v in means for k, mean in enumerate(means[v])])
    assert [(r["variation"], r["missed"], r["failed"]) for r in ranking] == [
        ("a", 0, 1), ("c", 0, 1), ("b", 1, 2),
    ]  # fmt: skip
    lines = ranking_lines(ranking)
    assert [line.split()[0] for line in lines[2:]] == ["1", "2", "-"]
    assert lines[-1].endswith("(2 failed; not ranked: no estimate in 1 trial others have)")


@pytest.mark.parametrize(
    ("logs", "names"),
    [
        (["logs/a.1239e", "logs/b.1239e"], ["a.1239e", "b.1239e"]),  # as before
        (["m1/log1", "m2/log1", "m2/log2"], ["m1/log1", "m2/log1", "log2"]),
        (["log1", "m1/log1"], ["log1", "m1/log1"]),  # one at the top
        (["x/a/log1", "y/a/log1", "x/b/log1"], ["x/a/log1", "y/a/log1", "b/log1"]),
        # recorded runs' cards: each by its run
        ([f".vexsim/runs/{run}/sd/log1" for run in ("r1", "r2")], ["r1/sd/log1", "r2/sd/log1"]),
    ],
)  # fmt: skip
def test_logs_of_one_name_are_told_apart_by_as_much_of_their_folders_as_it_takes(logs, names):
    assert log_names(logs) == names


def test_a_sweep_replays_two_logs_of_one_name(tmp_path):
    from tests.test_mcllog import follow_workspace, log_text, straight

    folder = follow_workspace(tmp_path, straight())
    logs = []
    for match, speed in (("match1", 20.0), ("match2", 12.0)):
        log = folder / "logs" / match / "mcl_log1.1239e"
        log.parent.mkdir()
        log.write_text(log_text(straight(speed_in_s=speed)))
        logs.append(log.relative_to(folder).as_posix())
    long = "A run's name that goes on for as long as a saved run's name may, 80 characters, "
    (folder / ".vexsim").mkdir()
    (folder / ".vexsim" / "launch.yaml").write_text(
        "version: 1\nconfigurations:\n"
        + "".join(
            f"  - {{name: {name!r}, robot: robot.yaml, program: tank.py, follow: {{}}}}\n"
            for name in ("Replay", long[:79] + "A", long[:79] + "B")
        ),
        encoding="utf-8",
    )
    runs = read_configurations(folder)
    sweep = Sweep(name="replays", runs=["Replay"], seeds=1)
    replayed, derived = replays(sweep, runs, logs, folder)
    assert replayed.runs == ["Replay: match1/mcl_log1.1239e", "Replay: match2/mcl_log1.1239e"]
    assert [c.follow.log for c in derived] == logs
    assert [t.run for t in expand(replayed, derived)] == replayed.runs
    # names cut to 80 characters are still each run's and log's own
    long_runs = sweep.model_copy(update={"runs": [long[:79] + "A", long[:79] + "B"]})
    replayed, derived = replays(long_runs, runs, logs, folder)
    assert len(set(replayed.runs)) == 4 and all(len(name) <= 80 for name in replayed.runs)
    assert replayed.runs[0].endswith("…: match1/mcl_log1.1239e")
    assert replayed.runs[2] == replayed.runs[0][:76] + " (2)"
    assert len(expand(replayed, derived)) == 4


def test_a_sweep_replays_logs_through_its_runs(tmp_path, in_cache, capsys):
    """`vexsim sweep --follow LOGS`: each run once per log, following it from where it starts
    through the program's driver control, per variation and seed; then the ranking."""
    from tests.test_mcllog import follow_workspace, log_text, straight

    (tmp_path / "ws").mkdir()
    folder = follow_workspace(tmp_path / "ws", straight())  # logs/mcl_log1.1239e, at 20 in/s
    slow = folder / "logs" / "mcl_log2.1239e"
    slow.write_text(log_text(straight(n=60, speed_in_s=12.0)))
    (folder / ".vexsim").mkdir()
    (folder / ".vexsim" / "launch.yaml").write_text(
        "version: 1\nconfigurations:\n  - name: Replay\n    robot: robot.yaml\n"
        "    program: tank.py\n    mode: driver\n    follow: {}\n",
        encoding="utf-8",
    )
    runs = read_configurations(folder)
    sweep = Sweep(name="replays", runs=["Replay"], vary={"NOTHING": ["a", "b"]}, seeds=1)
    logs = [str(folder / "logs" / "mcl_log1.1239e"), str(slow)]
    replayed, derived = replays(sweep, runs, logs, folder)
    assert replayed.runs == ["Replay: mcl_log1.1239e", "Replay: mcl_log2.1239e"]
    assert [c.follow.log for c in derived] == logs and derived[0].start == (-20.0, 10.0, 0.0)
    assert derived[0].mode == "driver" and len(expand(replayed, derived)) == 4
    with pytest.raises(SweepError, match="no saved run named 'Other'"):
        replays(sweep.model_copy(update={"runs": ["Other"]}), runs, logs, folder)
    with pytest.raises(SweepError, match=r"mcl_log1\.1239e is given twice"):
        replays(sweep, runs, [logs[0], logs[0]], folder)
    with pytest.raises(SweepError, match="robot.yaml"):
        replays(sweep, runs, [str(folder / "robot.yaml")], folder)  # not a log

    # a trial's time limit covers the longest log, in whole seconds (3.9 s and 2.67 s here)
    assert replay_seconds(logs) == 60.0 and replay_seconds(logs, at_least=5.0) == 14.0
    long = folder / "logs" / "long.1239e"
    long.write_text(log_text(straight(n=2333)))  # 70.86 s
    assert replay_seconds([str(long)]) == 81.0
    assert replay_seconds([str(folder / "robot.yaml")]) == 60.0  # not a log: nothing to cover

    out = tmp_path / "kept"
    args = ["sweep", "--root", str(folder), "--runs", "Replay", "--follow", *logs]
    args += ["--vary", "NOTHING=a,b", "--seeds", "1", "--workers", "1", "--out", str(out)]
    with in_cache():
        assert main(args) == 0
    printed = capsys.readouterr().out
    assert "sweep: 2 runs x 2 variations x 1 seed: 4 trials" in printed
    assert "Replay: mcl_log1.1239e, a: 1 trial" in printed
    assert "Replay: mcl_log2.1239e, b: 1 trial" in printed
    assert "ranked by how far the code's position was from the truth, each over 2 trials" in printed
    (kept,) = results.list_results(out)
    result = SweepResult.model_validate(results.read_result(out, kept["id"]))
    assert [r.variation for r in result.ranking] in (["a", "b"], ["b", "a"])
    assert all(r.runs == 2 and r.estimated == 2 and r.lost == 0 for r in result.ranking)
    assert all(trial.finished for trial in result.trials)
    # (each as the workspace names it, for the app to play it again)
    named = {f"logs/{Path(log).name}" for log in logs}
    assert {trial.spec.follow.log for trial in result.trials} == named
    by_log = {Path(trial.spec.follow.log).name: trial for trial in result.trials}
    # each ended with its log: the quick one drove 60 in and took 3.9 s, the slow one 21.6 in
    assert by_log["mcl_log1.1239e"].end[0] == pytest.approx(40, abs=2.5)
    assert by_log["mcl_log2.1239e"].end[0] == pytest.approx(1.6, abs=2.5)


REPLAY_RUNS = (
    "version: 1\nconfigurations:\n  - name: Replay\n    robot: robot.yaml\n"
    "    program: tank.py\n    mode: driver\n    follow: {}\n"
    "  - name: Drive\n    robot: robot.yaml\n    program: tank.py\n    mode: driver\n"
)


def replay_workspace(folder: Path) -> Path:
    """A workspace with a run that replays whichever log it's given ("Replay", a tank drive)
    and two MCL logs, a quick one and a slow one (3.9 s and 2.67 s)."""
    from tests.test_mcllog import follow_workspace, log_text, straight

    folder.mkdir()
    follow_workspace(folder, straight())  # logs/mcl_log1.1239e, at 20 in/s
    slow = log_text(straight(n=60, speed_in_s=12.0))
    (folder / "logs" / "mcl_log2.1239e").write_text(slow, encoding="utf-8")
    (folder / ".vexsim").mkdir()
    (folder / ".vexsim" / "launch.yaml").write_text(REPLAY_RUNS, encoding="utf-8")
    return folder


def test_a_saved_sweep_keeps_its_logs_to_replay(tmp_path):
    """A sweep's logs (``follow``) are saved with it, multiply its trials, and make each of
    its runs once per log; a run that replays whichever log it's given, in a sweep with none,
    says so before anything runs."""
    folder = replay_workspace(tmp_path / "ws")
    runs = read_configurations(folder)
    logs = ["logs/mcl_log1.1239e", "logs/mcl_log2.1239e"]
    sweep = Sweep(name="Lag", runs=["Replay"], follow=logs, vary={"LAG": ["0", "20"]}, seeds=2)
    path = write_sweeps(folder, [sweep, Sweep(name="Plain", runs=["Drive"])])
    text = path.read_text(encoding="utf-8")
    assert "    follow:\n      - logs/mcl_log1.1239e\n      - logs/mcl_log2.1239e\n" in text
    assert "follow" not in text.split("name: Plain")[1]  # none, none written
    assert read_sweeps(folder)[0] == sweep
    assert trial_count(sweep) == 1 * 2 * 2 * 2 and trial_count(read_sweeps(folder)[1]) == 3

    replayed, derived = as_run(sweep, runs, folder)  # paths from the workspace, as saved
    assert replayed.runs == ["Replay: mcl_log1.1239e", "Replay: mcl_log2.1239e"]
    assert replayed.follow == [] and [c.follow.log for c in derived] == logs
    assert len(expand(replayed, derived)) == trial_count(sweep)
    assert as_run(Sweep(name="s", runs=["Drive"]), runs, folder)[1] == runs  # nothing to replay

    waiting = Sweep(name="s", runs=["Drive", "Replay"])
    assert waiting_for_logs(waiting, runs) == ["Replay"]
    assert waiting_for_logs(waiting.model_copy(update={"follow": logs}), runs) == []
    with pytest.raises(SweepError, match="'Replay' replays whichever log it's given: give the"):
        as_run(waiting, runs, folder)
    # a trial's time limit covers the longest log, from the workspace too
    assert replay_seconds(logs, 5.0, folder) == 14.0 and replay_seconds(logs, 90, folder) == 90.0


def test_the_app_replays_logs_as_the_command_does(tmp_path, capsys):
    """A sweep over two logs started from the page (``SweepJob``, its logs checked and its
    time limit raised to cover the longest) ranks its variations as `vexsim sweep --follow`
    does; its trials are named for their run and log, live and kept, and it keeps result.json,
    trials.csv and steps.csv; and `vexsim sweep NAME` replays the logs the sweep saved."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    folder = replay_workspace(tmp_path / "ws")
    logs = ["logs/mcl_log1.1239e", "logs/mcl_log2.1239e"]
    vary = {"NOTHING": ["a", "b"]}
    sweep = {"name": "Replays", "runs": ["Replay"], "follow": logs, "vary": vary, "seeds": 1}
    sweep["max_seconds"] = 5  # shorter than the quick log and initialize: raised to 14 s
    out = tmp_path / "kept"
    args = ["sweep", "--root", str(folder), "--runs", "Replay", "--vary", "NOTHING=a,b"]
    args += ["--seeds", "1", "--workers", "1", "--out", str(out)]
    assert main([*args, "--follow", *(str(folder / log) for log in logs)]) == 0
    (kept,) = results.list_results(out)
    command = SweepResult.model_validate(results.read_result(out, kept["id"]))
    # saved with its logs, it replays them from a terminal too (before the server's threads)
    write_sweeps(folder, [Sweep.model_validate(sweep)])
    capsys.readouterr()
    assert main(["sweep", "--root", str(folder), "--list"]) == 0
    assert "Replays: 4 trials, replaying 2 logs" in capsys.readouterr().out
    again = ["sweep", "--root", str(folder), "Replays", "--workers", "1", "--out", str(out)]
    assert main(again) == 0
    assert "Replay: mcl_log2.1239e, b: 1 trial" in capsys.readouterr().out
    assert main([*again, "--follow", str(folder / logs[1])]) == 0  # in place of the saved ones
    printed = capsys.readouterr().out
    assert "Replay: mcl_log2.1239e, a: 1 trial" in printed and "mcl_log1" not in printed

    app = create_app(
        folder, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        job = finished(client, {"kind": "sweep", "sweep": sweep, "workers": 1})
        assert job["state"] == "succeeded", job["error"]
        names = ["Replay: mcl_log1.1239e", "Replay: mcl_log2.1239e"]
        assert job["params"]["runs"] == names  # what the page names the trials as they come
        assert job["params"]["sweep"]["max_seconds"] == 14 and job["params"]["sweep"]["follow"]
        assert sorted({item["run"] for item in job["items"]}) == names
        result_id = job["result"]["id"]
        app_result = SweepResult.model_validate(
            client.get(f"/api/results/sweeps/{result_id}").json()
        )
        assert app_result.sweep.runs == names and app_result.sweep.max_seconds == 14
        assert [t.spec.follow.log for t in app_result.trials] == [logs[0], logs[0], *logs[1:] * 2]
        # ranked as the command ranks them, over both logs
        assert [r.variation for r in app_result.ranking] == [r.variation for r in command.ranking]
        for mine, theirs in zip(app_result.ranking, command.ranking, strict=True):
            assert mine.runs == theirs.runs == 2 and mine.trials == 2
            assert mine.mean_in == pytest.approx(theirs.mean_in)
            assert mine.final_in == pytest.approx(theirs.final_in)
        for name in app_result.files + ["result.json"]:  # what the result's page links
            got = client.get(f"/api/results/sweeps/{result_id}/files/{name}")
            assert got.status_code == 200 and got.content
        # each trial runs again on the field, its log the workspace's
        trial = app_result.trials[0]
        watched = client.post("/api/sessions", json={"spec": trial.spec.model_dump()})
        assert watched.status_code == 200, watched.text
        client.delete(f"/api/sessions/{watched.json()['id']}")

        def refused(**change) -> str:
            started = client.post("/api/jobs", json={"kind": "sweep", "sweep": {**sweep, **change}})
            assert started.status_code == 422
            return started.json()["detail"]

        assert "outside the workspace" in refused(follow=["../elsewhere.1239e"])
        assert refused(follow=["logs/gone.1239e"]) == "logs/gone.1239e doesn't exist"
        assert "robot.yaml" in refused(follow=["robot.yaml"])  # not a log
        assert f"./{logs[0]} is given twice" in refused(follow=[logs[0], f"./{logs[0]}"])
        assert "replays whichever log it's given" in refused(follow=[])

        # the page keeps a sweep's logs with it
        assert client.get("/api/sweeps").json()["sweeps"][0]["follow"] == logs
        second = {**sweep, "name": "Quick one", "follow": logs[1:]}
        put = client.put("/api/sweeps", json={"sweeps": [sweep, second]}).json()
        assert [s["follow"] for s in put["sweeps"]] == [logs, logs[1:]]


def test_a_sweep_runs_as_a_job_and_keeps_its_trials():
    sweep = Sweep(
        name="Tour",
        runs=["Tour (Python)"],
        vary={"TOUR_FLAVOR": ["a", "b"]},
        seeds=2,
        placement_sd=(0.5, 0.5, 1),
        max_seconds=3,
    )
    store = results.results_root(ROOT, "sweeps")
    params = {"sweep": sweep.model_dump(), "root": str(ROOT), "results": str(store), "workers": 2}
    jobs = JobManager()
    job = jobs.submit("sweep", params)
    assert jobs.wait(job, 180), job.log
    assert job.state == "succeeded", job.error
    assert job.progress == (4, 4) and sorted(i["index"] for i in job.items) == [0, 1, 2, 3]
    result = SweepResult.model_validate(results.read_result(store, job.result["id"]))
    assert [v.label for v in result.variations] == ["a", "b"]
    assert [t.index for t in result.trials] == [0, 1, 2, 3]
    trial = result.trials[3]
    assert (trial.variation, trial.seed, trial.error) == ("b", 1, None)
    assert trial.spec.env["TOUR_FLAVOR"] == "b" and len(trial.trace) > 5
    assert trial.mean_in is not None and not trial.finished  # the tour takes longer than 3 s
    # a trial runs again exactly: the same spec gives the same numbers
    again = run_trial(9, trial.spec.model_dump(), str(ROOT), None, 3)
    assert again["mean_in"] == pytest.approx(trial.mean_in) and again["trace"] == trial.trace
    with (store / result.about.id / "trials.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 4 and rows[0]["run"] == "Tour (Python)"


def test_a_failed_trial_is_its_rows_error():
    outcome = run_trial(0, {"robot": "missing.yaml"}, str(ROOT), None, 1)
    assert outcome["error"] == "missing.yaml: invalid robot config"
    assert outcome["finished"] is False and outcome["mean_in"] is None


def test_a_trial_that_kills_its_process_fails_alone(tmp_path, capsys):
    """One process that died lost the whole sweep: the pool breaks for every trial left."""
    robot = (ROOT / "examples" / "robots" / "full_omni_6m.yaml").as_posix()
    (tmp_path / "dies.py").write_text(
        "import os\nimport sys\n\n\ndef autonomous(bot):\n"
        "    if os.environ['HOW'] == 'dies':\n        os._exit(3)\n"
        "    if os.environ['HOW'] == 'quits':\n        sys.exit()\n    yield\n",
        encoding="utf-8",
    )
    (tmp_path / ".vexsim").mkdir()
    run = f"{{name: It, robot: '{robot}', program: dies.py, mode: autonomous}}"
    (tmp_path / ".vexsim" / "launch.yaml").write_text(f"configurations:\n  - {run}\n", "utf-8")
    out = tmp_path / "kept"
    args = ["sweep", "--root", str(tmp_path), "--runs", "It", "--vary", "HOW=lives,dies,quits"]
    args += ["--seeds", "2", "--workers", "2", "--max-seconds", "5", "--out", str(out)]
    assert main(args) == 1  # (a trial failed)
    assert "It, dies, seed 1: its process died" in capsys.readouterr().out
    (kept,) = results.list_results(out)
    result = SweepResult.model_validate(results.read_result(out, kept["id"]))
    died = "its process died: a crash in compiled code, or no memory left"
    quits = "the program called sys.exit()"  # (that ended the sweep, with no word and exit 0)
    assert [t.error for t in result.trials] == [None, None, died, died, quits, quits]
    assert [s.failed for s in result.summary] == [0, 2, 2]


def test_a_sweeps_cpu_table_has_a_variation_that_crashed_every_time(tmp_path, in_cache, capsys):
    """It left no measurement to say it was run: the sweep knows what it asked for."""
    from tests.test_bridge import TEST_PROJECT

    examples = ROOT / "examples"
    (tmp_path / ".vexsim").mkdir()
    (tmp_path / ".vexsim" / "launch.yaml").write_text(
        MOTIONS_WORKSPACE.format(
            robot=(examples / "robots" / "full_omni_6m.yaml").as_posix(),
            project=TEST_PROJECT.as_posix(),
            field=(examples / "fields" / "v5rc_empty.yaml").as_posix(),
        ),
        encoding="utf-8",
    )
    args = ["sweep", "--root", str(tmp_path), "--runs", "Motions", "--seeds", "2", "--cpu"]
    args += ["measure", "--vary", "VEXSIM_TEST=motions,throw", "--max-seconds", "20"]
    with in_cache():
        assert main([*args, "--workers", "2", "--out", str(tmp_path / "kept")]) == 1
    printed = capsys.readouterr().out
    assert "  Motions / throw  not compared: 0 of its 2 seeds gave a result" in printed
    assert "  Motions / motions  " in printed
    (kept,) = results.list_results(tmp_path / "kept")
    result = SweepResult.model_validate(results.read_result(tmp_path / "kept", kept["id"]))
    assert [(p.setting, p.trials, p.complete) for p in result.cpu.points] == [
        ("motions", 2, True),
        ("throw", 0, False),
    ]


# --- through the server ---------------------------------------------------------------------


@pytest.fixture
def client():
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        ROOT, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as test_client:
        test_client.headers["authorization"] = f"Bearer {TOKEN}"
        yield test_client


def finished(client, request: dict, timeout: float = 180) -> dict:
    """Start a job and follow it, as a page does, until it ends; its last JobInfo."""
    started = client.post("/api/jobs", json=request)
    assert started.status_code == 200, started.text
    job, log, items = started.json(), [], []
    deadline = time.monotonic() + timeout
    while job["state"] in ("queued", "running"):
        assert time.monotonic() < deadline, f"{request['kind']} took too long: {log[-20:]}"
        time.sleep(0.2)
        job = client.get(f"/api/jobs/{job['id']}?since={len(log)}&items_since={len(items)}").json()
        log += job["log"]
        items += job["items"]
    return {**job, "log": log, "items": items}


def test_the_server_runs_the_analyses(client):
    curves = MotorCurves.model_validate(finished(client, {"kind": "motor_curves"})["result"])
    assert curves.cartridge == "green" and [c.command for c in curves.curves] == [
        "velocity",
        "voltage",
    ]
    assert curves.current_limit_a == 2.5 and curves.curves[0].speed_rpm[0] == 0
    small = finished(client, {"kind": "motor_curves", "cartridge": "5.5w"})["result"]
    small = MotorCurves.model_validate(small)  # the 5.5 W motor: 200 rpm, free at 300
    assert small.cartridge == "5.5w" and small.current_limit_a == 2.5
    assert max(small.curves[0].speed_rpm) == 200 and max(small.curves[1].speed_rpm) > 295

    robot = "examples/robots/full_omni_6m.yaml"
    job = finished(client, {"kind": "drift", "robot": robot, "lateral_mu": [0.4, 0.1]})
    drift = Drift.model_validate(job["result"])
    assert [r.lateral_mu for r in drift.runs] == [0.4, 0.1]
    assert drift.runs[1].final_error_in > drift.runs[0].final_error_in  # slippier, further off
    assert "roller friction 0.1" in job["log"][1]
    mecanum = finished(client, {"kind": "drift", "robot": "examples/robots/mecanum_4m.yaml"})
    assert mecanum["state"] == "failed" and "differential drivetrain" in mecanum["error"]

    job = finished(client, {"kind": "odometry", "robot": robot, "script": "gentle", "seed": 2})
    odometry = Odometry.model_validate(job["result"])
    names = [e.name for e in odometry.estimates]
    assert "tracking wheels + IMU" in names and len(odometry.time_s) == len(odometry.truth)

    assert client.post("/api/jobs", json={"kind": "nope"}).status_code == 422
    outside = client.post("/api/jobs", json={"kind": "drift", "robot": "../robot.yaml"})
    assert outside.status_code == 422 and "outside the workspace" in outside.json()["detail"]
    listed = client.get("/api/jobs").json()
    assert {j["kind"] for j in listed} >= {"motor_curves", "drift", "odometry"}
    assert all(j["result"] is None and j["log"] == [] for j in listed)


def test_the_server_benchmarks_a_scenario_and_keeps_it(client):
    scenario = "examples/scenarios/s_curve.yaml"
    info = ScenarioInfo.model_validate(client.get(f"/api/bench/scenario?path={scenario}").json())
    assert info.localizers == ["tracking wheels + IMU", "drive encoders + IMU"]
    exported = ["LTV", "LTV on drive encoders", "RAMSETE"]
    names = ["pure pursuit", *exported, "textbook RAMSETE (Python)"]
    assert [c.name for c in info.controllers] == names
    # vexsim's own motions are robot code: one combination each, however many localizers
    assert [c.name for c in info.controllers if c.native] == exported
    assert "→" in info.task and info.disturbances == ["push (0, 25) N for 0.3 s at 1.2 s"]

    request = {"kind": "bench", "scenario": scenario, "seeds": 2, "workers": 1}
    python = ["pure pursuit", "textbook RAMSETE (Python)"]  # (no build needed)
    request |= {"localizers": ["tracking wheels + IMU"], "controllers": python}
    job = finished(client, request)
    assert job["state"] == "succeeded", job["error"]
    assert job["progress"] == [4, 4]  # 2 seeds x 1 localizer x 2 controllers
    listed = client.get("/api/results/bench").json()
    assert [a["id"] for a in listed] == [job["result"]["id"]]
    result_id = listed[0]["id"]
    bench = BenchResult.model_validate(client.get(f"/api/results/bench/{result_id}").json())
    assert len(bench.rows) == 4 and [c.controller for c in bench.combos] == python
    assert bench.summary[0].stats["final_error_in"] is not None
    assert bench.command == (
        f'vexsim bench {scenario} --seeds 2 --localizers "tracking wheels + IMU" '
        '--controllers "pure pursuit,textbook RAMSETE (Python)" --workers 1'
    )
    assert len(bench.worst) == 2 and bench.worst[0].file in bench.files

    files = f"/api/results/bench/{result_id}/files"
    trials = client.get(f"{files}/trials.csv")
    assert trials.status_code == 200 and "attachment" in trials.headers["content-disposition"]
    if bench.report:  # matplotlib draws the report's charts
        report = client.get(f"{files}/report.html")
        assert report.headers["content-security-policy"] == "sandbox" and "<html" in report.text
    assert client.get(f"{files}/../../../pyproject.toml").status_code == 404
    replay = client.post(
        f"/api/results/bench/{result_id}/replay", json={"file": bench.worst[0].file}
    )
    assert replay.status_code == 200
    assert replay.json()["name"].startswith("S-curve under a mid-path shove: the worst of")
    assert client.delete(f"/api/results/bench/{result_id}").status_code == 204
    assert client.get(f"/api/results/bench/{result_id}").status_code == 404
    assert client.get("/api/results/nope").status_code == 404


def test_the_server_says_why_a_benchmark_cant_start(client, tmp_path):
    missing = client.get("/api/bench/scenario?path=examples/robots/full_omni_6m.yaml")
    assert missing.status_code == 422 and missing.json()["issues"]  # not a scenario
    started = client.post("/api/jobs", json={"kind": "bench", "scenario": "nope.yaml"})
    assert started.status_code == 422 and started.json()["error"]


def test_the_server_keeps_sweeps_and_runs_them(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        assert client.get("/api/sweeps").json() == {
            "file": ".vexsim/sweeps.yaml", "sweeps": [], "error": None,
        }  # fmt: skip
        sweep = {"name": "Quick", "runs": ["A"], "seeds": 1}
        saved_ = client.put("/api/sweeps", json={"sweeps": [sweep]}).json()
        assert [s["name"] for s in saved_["sweeps"]] == ["Quick"]
        assert (tmp_path / ".vexsim" / "sweeps.yaml").is_file()
        unknown = client.post("/api/jobs", json={"kind": "sweep", "sweep": sweep})
        assert unknown.status_code == 422 and "no saved run named 'A'" in unknown.json()["detail"]
        (tmp_path / ".vexsim" / "sweeps.yaml").write_text("sweeps: [unclosed\n", encoding="utf-8")
        assert "sweeps.yaml" in client.get("/api/sweeps").json()["error"]
        refused = client.put("/api/sweeps", json={"sweeps": [sweep]})
        assert refused.status_code == 409  # someone's broken file isn't overwritten


def test_the_server_calibrates_with_a_robot_log(client, tmp_path):
    robot = "examples/robots/full_omni_6m.yaml"
    setup = client.get(f"/api/calibrate/parameters?robot={robot}").json()
    assert [p["name"] for p in setup["parameters"]] == [
        "wheel.omni.longitudinal_mu", "wheel.omni.lateral_mu", "wheel.omni.rolling_resistance",
    ]  # fmt: skip
    plan = client.post(
        "/api/calibrate/routine",
        json={"robot": robot, "project": "examples/pros_projects/calibration"},
    )
    plan = RoutinePlan.model_validate(plan.json())
    assert [f.path.rsplit("/", 1)[1] for f in plan.files] == [
        "vexsim_calibration.hpp",
        "vexsim_calibration.cpp",
        "vexsim_log.hpp",  # vexsim's logger, which the routine logs through
        "vexsim_log.cpp",
    ]
    assert plan.seconds > 5 and plan.steps[0].name == "settle"
    assert (
        client.post(
            "/api/calibrate/routine", json={"robot": robot, "project": "examples"}
        ).status_code
        == 422
    )

    compared = finished(
        client, {"kind": "calibrate", "robot": robot, "log": ROBOT_LOG, "compare_only": True}
    )
    assert compared["state"] == "succeeded", compared["error"]
    result = CalibrationResult.model_validate(
        client.get(f"/api/results/calibrations/{compared['result']['id']}").json()
    )
    assert result.compare_only and result.overrides == {} and result.log_facts.rows == 700
    assert {r.group for r in result.rms} == {
        "motor velocity",
        "motor current",
        "tracking wheels",
        "heading rate",
    }
    assert [p.series[0].name for p in result.panels][:1] == ["robot log"]

    request = {
        "kind": "calibrate",
        "robot": robot,
        "log": ROBOT_LOG,
        "fit": ["wheel.omni.lateral_mu"],
    }
    fitted = finished(client, {**request, "max_iterations": 3})
    assert fitted["state"] == "succeeded", fitted["error"]
    result = CalibrationResult.model_validate(
        client.get(f"/api/results/calibrations/{fitted['result']['id']}").json()
    )
    assert [p.name for p in result.parameters] == ["wheel.omni.lateral_mu"]
    assert result.overrides["battery.internal_resistance_ohm"] == pytest.approx(0.15, abs=0.01)
    assert {"overrides.yaml", "simulated.csv"} <= set(result.files)
    text = (ROOT / robot).read_text(encoding="utf-8")
    patched = client.post(
        "/api/config/overrides", json={"text": text, "values": result.overrides}
    ).json()
    assert (
        patched["text"].startswith(text.rstrip("\n"))
        and "\noverrides:\n  wheel.omni.lateral_mu: " in patched["text"]
    )
    assert patched["check"]["issues"] == []
