"""A benchmark goes on when a trial stops with an error: the trial is a row that says why, it
counts as no success, and nothing else changes. One with nothing left to show fails instead."""

from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from multiprocessing.process import BaseProcess
from pathlib import Path

import pytest

from tests.conftest import ROOT
from vexsim.bench import report, runner
from vexsim.bench.report import write_report
from vexsim.bench.runner import BenchError, crash_notes, run_bench
from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import describe_error, run_trial
from vexsim.cli import main
from vexsim.workers import WorkerDied, run_jobs

ROBOT = (ROOT / "examples" / "robots" / "full_omni_6m.yaml").as_posix()
LOCALIZER = "tracking wheels + IMU"

# A controller that breaks on some seeds: those whose gyro reads a turn one way at its 30th step
ALGOS = """\
import os

from vexsim.algorithms.control.motions import MoveToPoint


class Breaks(MoveToPoint):
    def __init__(self, x, y, how):
        super().__init__(x, y)
        self.how, self.steps = how, 0

    def step(self, pose, frame, dt):
        self.steps += 1
        breaks = self.how == "always" or frame.imu[10].gyro_z_deg_s > 0
        if self.steps == 30 and breaks and self.how != "dies the third time":
            if self.how == "dies":
                os._exit(3)  # as a crash in compiled code ends it
            if self.how == "finds nothing":
                next(iter(()))
            if self.how == "says more":
                raise ValueError(f"no path from {pose.x:.4f}\\nlast console lines:\\n  | hello")
            1 / 0
        if self.steps == 40 and self.how == "dies the third time":
            with open(__file__ + ".runs", "a+", encoding="utf-8") as runs:
                runs.write("x")
                runs.seek(0)
                if len(runs.read()) > 2:
                    os._exit(3)
        return super().step(pose, frame, dt)


def make(task, geometry, how="sometimes"):
    return Breaks(task.x, task.y, how)
"""


def line_of(start: str) -> int:
    """The line of ALGOS that starts so."""
    lines = enumerate(ALGOS.splitlines(), start=1)
    return next(i for i, line in lines if line.strip().startswith(start))


LINE = line_of("1 / 0")


def scenario(folder: Path, *controllers: dict, **changes) -> Path:
    (folder / "algos.py").write_text(ALGOS, encoding="utf-8")
    data = {
        "name": "Breaks",
        "robot": ROBOT,
        "time_limit_s": 3,
        "task": {"type": "move_to_point", "x": 24, "y": 0},
        "randomize": {"start_xy_in": 0.5, "battery_soc": [0.6, 1.0]},
        "localizers": [LOCALIZER],
        "controllers": list(controllers),
        **changes,
    }
    path = folder / "breaks.yaml"
    path.write_text(json.dumps(data), encoding="utf-8")  # (JSON is YAML)
    return path


def breaks(how: str = "sometimes") -> dict:
    return {"name": how, "kind": "algos.py:make", "options": {"how": how}}


GOOD = {"name": "good", "kind": "move_to_point"}
SEEDS = range(8)


def same(a: dict, b: dict) -> bool:
    """The same row, but for which controller and why it stopped (NaN is itself here)."""
    return all(
        str(a[key]) == str(b[key])
        for key in a.keys() | b.keys()
        if key not in ("controller", "error")
    )


def test_a_trial_that_raises_is_a_row_and_the_others_run(tmp_path):
    path = scenario(tmp_path, GOOD, breaks())
    loaded = load_scenario(path)
    alone = {}  # the seeds that stop, each run by itself
    for seed in SEEDS:
        try:
            alone[seed] = run_trial(loaded, seed, LOCALIZER, loaded.controllers[1]).row()
        except ZeroDivisionError:
            alone[seed] = None
    crashed = [seed for seed, row in alone.items() if row is None]
    assert 0 < len(crashed) < len(SEEDS)

    heard = []
    result = run_bench(path, SEEDS, workers=1, log=heard.append)
    assert [row["seed"] for row in result.rows if row["error"]] == crashed
    why = f"ZeroDivisionError: division by zero (algos.py, line {LINE})"
    assert heard == [  # as it first happens
        f"{LOCALIZER} / sometimes, seed {crashed[0]}, stopped with an error: {why}"
    ]
    good = result.rows_for(LOCALIZER, "good")
    for row, whole in zip(result.rows_for(LOCALIZER, "sometimes"), good, strict=True):
        assert row["true_start_x"] == whole["true_start_x"]  # where it started is known
        if row["error"]:
            assert row["error"] == why
            assert row["success"] is False and row["timed_out"] is False
            assert math.isnan(row["final_error_in"]) and math.isnan(row["energy_j"])
        else:
            assert same(row, alone[row["seed"]])

    # summed up: a crash is no success, and measures nothing
    ok, broken = result.summary()
    assert (ok["crashed"], ok["success_rate"]) == (0, 1.0)
    assert (broken["trials"], broken["crashed"]) == (len(SEEDS), len(crashed))
    assert broken["success_rate"] == pytest.approx(1 - len(crashed) / len(SEEDS))
    assert broken["timeouts"] == broken["gave_up"] == broken["touching"] == 0
    ran = [
        row["final_error_in"] for row in result.rows_for(LOCALIZER, "sometimes") if not row["error"]
    ]
    assert broken["final_error_in"]["max"] == max(ran)
    assert not result.worst(LOCALIZER, "sometimes")["error"]  # one to watch: it ran
    (note,) = crash_notes(result.rows)
    named = ", ".join(f"seed {seed}" for seed in crashed[:5])
    named += f" and {len(crashed) - 5} more" if len(crashed) > 5 else ""
    trials = f"{len(crashed)} of {len(SEEDS)} trials"
    assert note == f"{LOCALIZER} / sometimes in {trials} ({named}): {why}"


def test_a_trial_that_kills_its_process_is_told_from_the_ones_beside_it(tmp_path):
    """The pool can't say which of the trials under way killed it. The others are run again, and
    come out as they do in one process."""
    inline = run_bench(scenario(tmp_path, GOOD, breaks()), SEEDS, workers=1)
    pooled = run_bench(scenario(tmp_path, GOOD, breaks("dies")), SEEDS, workers=2)
    assert len(pooled.rows) == len(inline.rows) == 2 * len(SEEDS)
    for a, b in zip(inline.rows, pooled.rows, strict=True):
        assert bool(a["error"]) == bool(b["error"]) and same(a, b)
        assert not b["error"] or b["error"].startswith("its process died")


def test_robot_code_that_crashes_says_so_with_its_last_lines(build, tmp_path, monkeypatch):
    project = ROOT / "tests" / "cpp" / "bridge_test"
    exe = build(project).executable
    monkeypatch.setenv("VEXSIM_TEST", "crash")
    loaded = load_scenario(
        scenario(tmp_path, {"name": "crashes", "kind": "pros", "project": project.as_posix()})
    )
    from vexsim.bench.runner import _job

    row = _job((loaded, 0, "robot code", 0, exe, None, None))
    assert row["error"].startswith("robot code crashed in task ") and row["success"] is False
    assert (row["localizer"], row["controller"]) == ("robot code", "crashes")
    monkeypatch.setenv("VEXSIM_TEST", "")  # an autonomous() that does nothing
    row = _job((loaded, 0, "robot code", 0, exe, None, None))
    assert row["error"] == "the robot code's autonomous() returned at once: no task was run"


def test_a_benchmark_with_nothing_to_show_isnt_a_result(tmp_path, capsys):
    path = scenario(tmp_path, breaks("always"))
    said = r"every trial stopped with an error:\n.*in 2 of 2 trials \(seed 0, seed 1\): Zero"
    with pytest.raises(BenchError, match=said):
        run_bench(path, [0, 1], workers=1)
    out = tmp_path / "out"
    assert main(["bench", str(path), "--seeds", "2", "--workers", "1", "--out", str(out)]) == 1
    printed = capsys.readouterr().out
    assert "error: every trial stopped with an error:" in printed and "ZeroDivisionError" in printed
    assert not out.exists()


def test_the_errors_of_many_trials_are_said_once_each(tmp_path):
    """An error with a number in it is another text on every seed, and the same error. The first is
    said whole, as it happens. Robot code's last lines go with the error they belong to."""
    heard = []
    path = scenario(tmp_path, breaks("says more"), breaks("always"), GOOD)
    result = run_bench(path, SEEDS, workers=1, log=heard.append)
    notes = crash_notes(result.rows)
    (more,) = [note for note in notes if "says more" in note]
    crashed = [row["seed"] for row in result.rows_for(LOCALIZER, "says more") if row["error"]]
    assert len(notes) == len(heard) == 2 and len(crashed) > 1
    assert f"in {len(crashed)} of {len(SEEDS)} trials" in more and "hello" not in more
    (whole,) = [line for line in heard if "says more" in line]
    assert f"seed {crashed[0]}, stopped with an error: ValueError: no path from " in whole
    where = f" (algos.py, line {line_of('raise ValueError')})"
    assert whole.endswith(f"{where}\nlast console lines:\n  | hello")
    with pytest.raises(BenchError) as failed:
        run_bench(path, crashed[:1], workers=1, controllers=["says more", "always"])
    _, first, *last, second = str(failed.value).splitlines()
    assert "says more" in first and "always" in second
    assert last == ["last console lines:", "  | hello"]


def test_what_an_error_says_of_itself(tmp_path):
    """vexsim's own errors are sentences. Any other is named, with the line it came from."""
    path = scenario(tmp_path, breaks("finds nothing"))
    errors = {row["error"] for row in run_bench(path, SEEDS, workers=1).rows} - {""}
    line = next(i for i, x in enumerate(ALGOS.splitlines(), 1) if "next(iter" in x)
    assert errors == {f"StopIteration (algos.py, line {line})"}  # (from inside a generator)

    def said(do) -> str:
        try:
            do()
        except Exception as exc:
            return describe_error(exc)
        raise AssertionError

    def own():
        raise ValueError("field placement puts 'goal' outside the walls")

    assert said(own) == "field placement puts 'goal' outside the walls"
    assert said(lambda: int(math.nan)).startswith(
        "ValueError: cannot convert float NaN to integer ("
    )


def test_an_estimate_that_isnt_a_number_isnt_a_crash(tmp_path, capsys):
    (tmp_path / "blind.py").write_text(
        "import math\n\nfrom vexsim.algorithms.localization.base import Pose\n\n\n"
        "class Blind:\n    name = 'blind'\n\n    def reset(self, pose, frame):\n"
        "        self.pose, self.steps = pose, 0\n\n    def update(self, frame):\n"
        "        self.steps += 1\n        lost = Pose(math.nan, math.nan, math.nan)\n"
        "        return self.pose if self.steps < 40 else lost\n\n\n"
        "def make(config):\n    return Blind()\n",
        encoding="utf-8",
    )
    path = scenario(tmp_path, GOOD, localizers=["blind.py:make"])
    args = ["bench", str(path), "--seeds", "1", "--workers", "1", "--no-worst"]
    assert main([*args, "--out", str(tmp_path / "out")]) == 0
    printed = capsys.readouterr().out
    assert "blind.py:make / good" in printed and "crashed" not in printed


def test_a_project_that_doesnt_build_is_the_benchmarks_error(build, in_cache, tmp_path, capsys):
    project = tmp_path / "project"
    (project / "src").mkdir(parents=True)
    (project / "project.pros").write_text("{}", encoding="utf-8")
    (project / "src" / "main.cpp").write_text("void autonomous() { not_a_function(); }\n")
    path = scenario(tmp_path, GOOD, {"name": "mine", "kind": "pros", "project": "project"})
    with in_cache():
        assert main(["bench", str(path), "--seeds", "1", "--workers", "1"]) == 1
    printed = capsys.readouterr().out
    assert "error: controller 'mine' doesn't build: compile errors:" in printed
    assert "not_a_function" in printed and "trials" not in printed  # none ran


def test_the_command_writes_what_ran_says_what_didnt_and_exits_with_1(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    path = scenario(tmp_path, GOOD, breaks(), breaks("always"))
    out = tmp_path / "out"
    args = ["bench", str(path), "--seeds", "4", "--workers", "1", "--out", str(out)]
    assert main(args) == 1
    printed = capsys.readouterr().out
    assert f"note: stopped with an error: {LOCALIZER} / always in 4 of 4 trials" in printed
    line = next(x for x in printed.splitlines() if x.startswith(f"  {LOCALIZER} / always "))
    assert line.split()[-4:] == ["0%", "every", "trial", "crashed"]
    with (out / "trials.csv").open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 12 and sum("ZeroDivisionError" in row["error"] for row in rows) >= 4
    with (out / "summary.csv").open(newline="", encoding="utf-8") as f:
        counted = {row["controller"]: row["crashed"] for row in csv.DictReader(f)}
    assert counted["good"] == "0" and counted["always"] == "4"
    # a worst case of each combination that has one, and the report says the rest
    assert {p.name for p in out.glob("worst_*.csv")} == {
        "worst_tracking_wheels_imu__good.csv",
        "worst_tracking_wheels_imu__sometimes.csv",
    }
    html = (out / "report.html").read_text(encoding="utf-8")
    assert "<th>crashed</th>" in html and "stopped with an error" in html
    # nothing crashed: no word of it
    assert main([*args[:6], "--controllers", "good", "--out", str(out)]) == 0
    assert "stopped with an error" not in capsys.readouterr().out
    assert "crashed" not in (out / "report.html").read_text(encoding="utf-8")


def test_one_worker_is_a_process_of_its_own_for_the_command(tmp_path):
    """What a computer with two cores gets: a trial that kills its process would end the command."""
    path = scenario(tmp_path, GOOD, breaks("dies"))
    args = [str(path), "--seeds", "8", "--workers", "1", "--no-worst", "--out", str(tmp_path / "o")]
    command = [sys.executable, "-m", "vexsim", "bench", *args]
    done = subprocess.run(command, capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert done.returncode == 1, done.stderr
    assert "its process died" in done.stdout and "16 trials in" in done.stdout


def test_a_worst_case_that_doesnt_run_again_costs_only_itself(tmp_path, monkeypatch):
    """Code that crashes now and then, whatever the seed, can do it in the re-run: that lost the
    page's whole benchmark, and the command's report."""
    pytest.importorskip("matplotlib")
    result = run_bench(scenario(tmp_path, GOOD, breaks("sometimes")), SEEDS, workers=1)
    again = report.run_trial

    def flaky(loaded, seed, localizer, controller, **kw):
        if controller.name == "good":
            raise ZeroDivisionError("now and then")
        return again(loaded, seed, localizer, controller, **kw)

    monkeypatch.setattr(report, "run_trial", flaky)
    html = write_report(result, tmp_path / "out").read_text(encoding="utf-8")
    assert [p.name for p in (tmp_path / "out").glob("worst_*")] == [
        "worst_tracking_wheels_imu__sometimes.csv"
    ]
    (note,) = report.rerun_notes(result)
    assert note.startswith(f"the worst trial of {LOCALIZER} / good didn't run again: seed ")
    assert "now and then" in note and "now and then" in html
    # and none did
    monkeypatch.setattr(report, "run_trial", lambda *args, **kw: 1 / 0)
    assert write_report(result, tmp_path / "none").is_file()


def test_a_worst_case_that_kills_its_process_costs_only_itself(tmp_path):
    """It took the command with it: the trials were done, and there was no report."""
    pytest.importorskip("matplotlib")
    path, out = scenario(tmp_path, GOOD, breaks("dies the third time")), tmp_path / "out"
    args = [str(path), "--seeds", "2", "--workers", "2", "--out", str(out)]
    command = [sys.executable, "-m", "vexsim", "bench", *args]
    done = subprocess.run(command, capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert done.returncode == 0, done.stderr
    assert "Traceback" not in done.stderr  # (Python 3.11's own, of the pool it broke)
    said = f"the worst trial of {LOCALIZER} / dies the third time didn't run again: seed "
    assert said in done.stdout and "its process died" in done.stdout
    assert (out / "report.html").is_file() and "4 trials in" in done.stdout
    assert [p.name for p in out.glob("worst_*")] == ["worst_tracking_wheels_imu__good.csv"]


def test_the_reports_curves_count_the_trials_that_crashed(tmp_path, monkeypatch):
    pytest.importorskip("matplotlib")
    path = scenario(tmp_path, GOOD, breaks("sometimes"), breaks("always"))
    result = run_bench(path, SEEDS, workers=1)
    figures = []
    monkeypatch.setattr(report, "_png", lambda fig: figures.append(fig) or b"png")
    report._ecdf_chart(result, "final_error_in", "final error (in)")
    (ax,) = figures[0].axes
    good, sometimes, always = ax.get_lines()
    ran = sum(not row["error"] for row in result.rows_for(LOCALIZER, "sometimes"))
    assert max(good.get_ydata()) == 1.0 and max(sometimes.get_ydata()) == ran / len(SEEDS) < 1
    assert len(always.get_ydata()) == 0
    assert always.get_label() == f"{LOCALIZER} / always (no numbers)"


def test_ctrl_c_says_so_and_exits_as_a_shell_expects(tmp_path, monkeypatch, capsys):
    def stop(*args, **kw):
        raise KeyboardInterrupt

    monkeypatch.setattr(runner, "run_bench", stop)
    assert main(["bench", str(scenario(tmp_path, GOOD)), "--out", str(tmp_path / "out")]) == 130
    assert "stopped: nothing was written" in capsys.readouterr().out
    assert not (tmp_path / "out").exists()


def test_a_grids_crashes_are_named_by_robot_and_run(tmp_path):
    path = scenario(tmp_path, GOOD, breaks("always"), robot_seeds=[2, 5], run_seeds=[7])
    result = run_bench(path, workers=1)
    (note,) = crash_notes(result.rows)
    assert "in 2 of 2 trials (robot 2 run 7, robot 5 run 7): ZeroDivisionError" in note
    assert write_report(result, tmp_path / "out", worst_cases=False).is_file()


def test_the_app_keeps_what_ran_and_fails_a_benchmark_with_nothing_to_show(tmp_path):
    """Its job says each error as it happens; the result counts them, and reads back the same
    from the folder the command would have written."""
    from vexsim.app import results
    from vexsim.app.benchmarks import read_bench_folder, run_benchmark
    from vexsim.ui.protocol import BenchResult

    said = []

    class Report:
        def __call__(self, line):
            said.append(line)

        def progress(self, done, total):
            pass

    path = scenario(tmp_path, GOOD, breaks("always"))
    store = tmp_path / "kept"
    params = {"scenario": str(path), "root": str(tmp_path), "results": str(store), "seeds": 2}
    result_id = run_benchmark({**params, "workers": 1}, Report())["id"]
    result = BenchResult.model_validate(results.read_result(store, result_id))
    why = f"ZeroDivisionError: division by zero (algos.py, line {LINE})"
    assert f"{LOCALIZER} / always, seed 0, stopped with an error: {why}" in said
    assert [s.crashed for s in result.summary] == [0, 2]
    assert [w.controller for w in result.worst] == ["good"]
    assert result.summary[1].stats["final_error_in"] is None
    assert "4 trials (2 crashed) in " in result.about.summary
    assert [row["error"] for row in result.rows] == ["", why, "", why]

    folder = results.result_dir(store, result_id)
    (folder / "result.json").rename(tmp_path / "result.json")
    again = BenchResult.model_validate(read_bench_folder(folder, tmp_path))
    assert [s.crashed for s in again.summary] == [0, 2] and "(2 crashed)" in again.about.summary
    assert [row["error"] for row in again.rows] == ["", why, "", why]

    before = {p.name for p in store.iterdir()}
    with pytest.raises(BenchError, match="every trial stopped with an error"):
        run_benchmark({**params, "workers": 1, "controllers": ["always"]}, Report())
    assert {p.name for p in store.iterdir()} == before  # nothing that looks like a result


# --- the pool ------------------------------------------------------------------------------------


def _touch(path: str) -> str:
    time.sleep(0.25)
    Path(path).write_text("ran", encoding="utf-8")
    return path


def test_stopping_waits_only_for_the_jobs_under_way(tmp_path):
    """Ctrl+C waited for every trial still queued: 23 s of 800 short ones."""
    jobs = [str(tmp_path / f"{i}") for i in range(60)]

    def stop(index, result):
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        run_jobs(_touch, jobs, 2, stop)
    # the first, those the two processes have or have waiting, and any while this one wakes up
    assert 0 < len(list(tmp_path.iterdir())) < 20


def _spoil(how: str) -> str:
    """A job that kills its process: at once, or a little after it's done, as one that spoiled
    its process's memory might."""
    if how == "now":
        os._exit(3)
    if how == "later":
        threading.Timer(0.5, os._exit, args=(3,)).start()  # (its result is back long before)
    else:
        time.sleep(0.8)
    return how


def test_a_process_that_dies_late_isnt_blamed_on_the_job_it_ran_next():
    results = {}
    jobs = ["now", *["fine"] * 3, "later", *["fine"] * 4, "later", *["fine"] * 4]
    run_jobs(_spoil, jobs, 2, results.__setitem__)
    assert len(results) == len(jobs)
    blamed = [i for i, result in results.items() if isinstance(result, WorkerDied)]
    assert blamed == [0]


def test_a_process_that_wont_end_when_asked_is_killed(monkeypatch):
    """A pool one process died in asks the others to end, and waited for good on one that had the
    signal ignored (a benchmark on Linux, with Python 3.13)."""
    monkeypatch.setattr(BaseProcess, "terminate", lambda self: None)
    results = {}
    run_jobs(_spoil, ["now", *["fine"] * 3], 2, results.__setitem__)
    assert isinstance(results.pop(0), WorkerDied) and results == dict.fromkeys((1, 2, 3), "fine")


def test_processes_that_cant_start_are_no_jobs_doing(monkeypatch):
    def broken(workers, context=None):
        return ProcessPoolExecutor(workers, initializer=os._exit, initargs=(3,))

    monkeypatch.setattr("vexsim.workers.process_pool", broken)
    results = {}
    with pytest.raises(BrokenProcessPool):
        run_jobs(_spoil, ["fine"] * 4, 2, results.__setitem__)
    assert results == {}


def _raise(job: int) -> int:
    raise LookupError(f"job {job}")


def test_what_a_job_raises_is_raised():
    assert issubclass(WorkerDied, RuntimeError)
    with pytest.raises(LookupError, match="job "):
        run_jobs(_raise, [1, 2, 3], 2, lambda index, result: None)
