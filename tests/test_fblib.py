"""FBLib in vexsim (PLAN.md section 22, phase 26): the library and its template project,
built and run as they are. FBLib is another repository (github.com/jiazegao/FBLib), so
these run where VEXSIM_FBLIB_DIR names a checkout of it that has its vexsim hooks
(examples/scripts/fetch_fblib.py gets one; CI's FBLib job does that), and are skipped
elsewhere."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from vexsim.algorithms.localization.base import Pose
from vexsim.app.launch import read_configurations
from vexsim.app.sweeps import expand, read_sweeps, run_trial
from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import run_trial as bench_trial
from vexsim.bridge.program import CppProgram
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.config.loader import validate_robot
from vexsim.runtime.motions import GAVE_UP, PASSED, SETTLED, run_to_the_end
from vexsim.runtime.simulation import Simulation

_GIVEN = os.environ.get("VEXSIM_FBLIB_DIR")
FBLIB = Path(_GIVEN).resolve() if _GIVEN else None
pytestmark = pytest.mark.skipif(
    FBLIB is None, reason="VEXSIM_FBLIB_DIR isn't set (examples/scripts/fetch_fblib.py gets FBLib)"
)
LEFT, RIGHT = "Left 5 pin AWP", "Right 5 pin AWP"


@pytest.fixture(scope="module")
def executable(build):
    return build(FBLIB).executable


def run(executable, env: dict[str, str], *, seed: int = 0, start=(62, 6.5, 0)) -> Simulation:
    """The template's autonomous on its own robot and field (FBLib's sim/ folder)."""
    sim = Simulation(
        load_robot(FBLIB / "sim" / "robot.yaml"),
        program=CppProgram(executable, env=env),
        field=load_field(FBLIB / "sim" / "field.yaml"),
        seed=seed,
        start=Pose(*start),
        echo=None,
    )
    sim.start("autonomous")
    try:
        assert run_to_the_end(sim, 40)
    finally:
        sim.close()
    return sim


@pytest.fixture(scope="module")
def left(executable) -> Simulation:
    return run(executable, {"FBLIB_AUTON": LEFT}, seed=3)


def console(sim: Simulation) -> str:
    return "\n".join(sim.console)


def test_it_builds_as_it_is(executable):
    """The whole project: the library, the selector's screen code and the template."""
    assert Path(executable).is_file()


def test_a_run_picks_the_routine_and_fblib_reports_its_pose(left):
    """Nobody taps the simulated screen: FBLIB_AUTON names the routine, and the alliance is
    red unless the run says. FBLib's odometry is the estimate vexsim shows and measures."""
    assert "FBLib: no routine ran" not in console(left)
    assert left.reported_pose is not None
    error = left.recorder.pose_error("autonomous")
    assert error.mean_in < 2.5 and error.final_in < 3.0  # with its MCL, on the robot as logged
    period = left.motions.autonomous.row()
    assert 14.0 < period["seconds"] < 15.2  # the route keeps LemLib's timeline
    assert period["perimeter_clear"] and period["perimeter_gap_in"] > 5


def test_each_motion_is_reported_with_its_target(left):
    rows = left.motions.rows()
    assert len(rows) == 18 and [row["number"] for row in rows] == list(range(1, 19))
    assert rows[0]["label"] == "moveToPoint (35, 14)" and rows[0]["target"]["tolerance_in"] == 1
    assert rows[1]["label"] == "turnToPoint to face (23.5, 23.5), 180° off"
    assert rows[3]["label"] == "turnToHeading 240°" and rows[3]["target"]["tolerance_deg"] == 2
    assert rows[-1]["label"] == "moveToPoint (47.5, -23.5)"
    assert all(row["phase"] == "autonomous" and row["ended_s"] is not None for row in rows)
    assert {row["end"] for row in rows} <= {SETTLED, PASSED, GAVE_UP}
    assert {row["result"] for row in rows} <= {"settled", "stopped", "timeout", "stalled", "passed"}
    for row in rows:  # each against where the robot really was, beside what FBLib believed
        true, believed = (row["error_in"], row["believed_in"])
        if true is None:
            true, believed = row["error_deg"], row["believed_deg"]
        assert true is not None and believed is not None and row["exit_speed_in_s"] is not None
    drives = [row for row in rows if row["error_in"] is not None]
    assert all(abs(r["error_in"] - r["believed_in"]) <= r["localization_in"] + 1e-6 for r in drives)
    assert rows[-1]["error_in"] < 4.0  # the route's last drive gets there


def test_the_field_follows_the_routine(left):
    """The pins it takes leave the simulated field, and the base it scores on gains its
    pins, as FBLib's own map changes: the template names them as its sim/field.yaml does."""
    there = left.arena.obstacles
    on = {name for name, shape in left.arena.changeable.items() if any(o is shape for o in there)}
    assert "scored alliance base 2" in on and "scored alliance base 0" not in on
    assert not {"pin or cup 2", "pin or cup 3"} & on and "pin or cup 0" in on


def test_a_run_repeats_exactly(executable, left):
    """MCL's random numbers come from the run's seed, so a seed gives the same run."""
    again = run(executable, {"FBLIB_AUTON": LEFT}, seed=3)
    assert again.motions.rows() == left.motions.rows()
    other = run(executable, {"FBLIB_AUTON": "1"}, seed=4)  # (a routine's number names it too)
    assert len(other.motions.rows()) == 18 and other.motions.rows() != left.motions.rows()


def test_without_a_choice_no_routine_runs_and_the_console_says_how(executable):
    sim = run(executable, {})
    assert sim.motions.rows() == [] and sim.motions.autonomous.row()["seconds"] < 0.1
    said = console(sim)
    assert "FBLib: no routine ran" in said and "FBLIB_AUTON" in said
    assert f"1  {LEFT}" in said and f"2  {RIGHT}" in said
    wrong = run(executable, {"FBLIB_AUTON": "Skills"})
    assert wrong.motions.rows() == []
    assert 'the routine "Skills", which isn\'t registered, so none will run' in console(wrong)


def test_the_run_can_leave_mcl_off(executable, left):
    """The setting mcl: the route on odometry from its wall reset alone, where the opening's
    sideways slide stays in the estimate."""
    off = run(executable, {"FBLIB_AUTON": LEFT, "FBLIB_MCL": "off"}, seed=3)
    assert "FBLib: MCL is off for this run" in console(off)
    with_mcl = left.recorder.pose_error("autonomous").mean_in
    assert off.recorder.pose_error("autonomous").mean_in > with_mcl + 2.0


def test_its_saved_runs_and_sweeps_read_and_a_trial_runs(executable):
    assert validate_robot(FBLIB / "sim" / "robot.yaml").ok
    runs = {c.name: c for c in read_configurations(FBLIB)}
    assert {LEFT, RIGHT} <= set(runs) and runs[LEFT].program == "."
    sweeps = {s.name: s for s in read_sweeps(FBLIB)}
    trials = expand(sweeps["Routes: MCL on and off"], list(runs.values()))
    assert len(trials) == 2 * 2 * 8
    spec = next(t.spec for t in trials if t.run == RIGHT and t.variation == {"FBLIB_MCL": "on"})
    trial = run_trial(0, spec.model_dump(), str(FBLIB), str(executable), 30.0)
    assert trial["error"] is None and trial["finished"]
    assert len(trial["steps"]) == 18 and trial["steps"][0]["label"] == "moveToPoint (14, 35)"
    assert trial["autonomous"]["perimeter_clear"] and trial["lost"] is False


def test_the_benchmark_runs_fblibs_motions_with_the_scenarios_settings(executable):
    """`vexsim bench` on FBLib's own scenario: the template runs the task with FBLib's
    motion, and each controller's options are settings (here the turning gains)."""
    loaded = load_scenario(FBLIB / "sim" / "scenarios" / "turn_90.yaml")
    by_name = {c.name: c for c in loaded.controllers}
    as_it_is = bench_trial(loaded, 0, "", by_name["FBLib as it is"], executable=executable)
    softer = bench_trial(loaded, 0, "", by_name["FBLib kP 120 kD 8"], executable=executable)
    assert as_it_is.metrics.reported in ("settled", "stopped")
    assert softer.metrics.final_heading_error_deg != as_it_is.metrics.final_heading_error_deg
    assert as_it_is.metrics.final_heading_error_deg < 10 and not as_it_is.metrics.timed_out
    drive = load_scenario(FBLIB / "sim" / "scenarios" / "drive_48.yaml")
    fblib = next(c for c in drive.controllers if c.name == "FBLib as it is")
    went = bench_trial(drive, 0, "", fblib, executable=executable).metrics
    assert went.final_error_in < 3.0 and went.reported == "settled"


def test_the_commands_work_from_its_folder(executable, in_cache, monkeypatch, capsys, tmp_path):
    monkeypatch.chdir(FBLIB)
    with in_cache():
        assert main(["sweep", "--list"]) == 0
        assert "Routes: 16 trials" in capsys.readouterr().out
        args = ["sweep", "--runs", LEFT, "--seeds", "1", "--workers", "1"]
        assert main([*args, "--out", str(tmp_path / "kept")]) == 0
    printed = capsys.readouterr().out
    assert f"{LEFT}, as saved: 1 trial" in printed and "moveToPoint (47.5, -23.5)" in printed
