"""FBLib in vexsim (PLAN.md section 22, phase 26): the library and its template project,
built and run as they are. FBLib is another repository (github.com/jiazegao/FBLib), so
these run where VEXSIM_FBLIB_DIR names a checkout of it (examples/scripts/fetch_fblib.py
gets the commit they are kept in step with; CI's FBLib job does that), and are skipped
elsewhere."""

from __future__ import annotations

import json
import math
import os
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

import pytest

from tests.conftest import ROOT
from vexsim.algorithms.control.trajectory import path_poses
from vexsim.algorithms.localization.base import Pose
from vexsim.app.cppread import read_routine
from vexsim.app.launch import read_configurations
from vexsim.app.runspec import (
    RunSpec,
    check,
    log_start,
    program_factory,
    simulation_factory,
)
from vexsim.app.runspec import build as build_run
from vexsim.app.sweeps import expand, read_sweeps, run_trial
from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import run_trial as bench_trial
from vexsim.bridge import cpu as brain
from vexsim.bridge.fblib_api import read_api
from vexsim.bridge.program import CppProgram
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.config.loader import validate_robot
from vexsim.mcllog import STATS, MclLog
from vexsim.mclstats import stats as mcl_stats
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


def run(
    executable, env: dict[str, str], *, seed: int = 0, start=(62, 6.5, 0), cpu=None
) -> Simulation:
    """The template's autonomous on its own robot and field (FBLib's sim/ folder)."""
    sim = Simulation(
        load_robot(FBLIB / "sim" / "robot.yaml"),
        program=CppProgram(executable, env=env, cpu=cpu),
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
    on = set(left.arena.changeable) - set(left.arena.off_field())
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


def test_it_says_which_settings_it_reads(left):
    """FBLib tells vexsim each setting it reads from its run, with the value its own code has
    for it (simulator::number() and the rest, through vexsim::setting). The app's Settings
    form is made from that: the routine as the selector's own list, each gain and constant
    under its heading with the code's value beside its box."""
    rows = left.settings.rows()
    said = {row["name"]: row for row in rows}
    assert len(said) >= 40
    # the form starts with the routine, then the gains, the exits, the robot and localization
    assert list(dict.fromkeys(row["group"] for row in rows)) == [
        "Routine", "Lateral PID", "Angular PID", "Exits", "Bends and the drive", "MCL",
    ]  # fmt: skip
    auton = said["FBLIB_AUTON"]  # a list of the routines the selector has registered
    assert auton["kind"] == "choice" and auton["choices"][:2] == [LEFT, RIGHT]
    assert auton["value"] == ""  # (the code's: none, whichever the run picked)
    assert said["FBLIB_ALLIANCE"]["choices"] == ["red", "blue", "none"]
    kp = said["FBLIB_LATERAL_KP"]
    assert (kp["kind"], kp["group"], kp["label"]) == ("number", "Lateral PID", "lateral_kp")
    assert float(kp["value"]) == 10
    assert said["FBLIB_ANGULAR_KP"]["value"] == "171.9"  # (a float's, as the code wrote it)
    assert (said["FBLIB_MCL"]["kind"], said["FBLIB_MCL"]["value"]) == ("flag", "on")
    assert said["FBLIB_MCL_SENSOR_LAG_MS"]["group"] == "MCL"
    assert said["FBLIB_LOCALIZE"]["choices"] == ["off", "on", "left", "right"]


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
    assert trial["autonomous"]["perimeter_clear"]
    # MCL keeps FBLib's position by the truth: about an inch off on average (with it off,
    # 6 to 8 in). Its worst moment in a good run is about 6 in, the very distance a sweep
    # counts as lost, so on which side of that a run falls isn't asked here: it differs from
    # one seed to another, and from one platform's arithmetic to another's.
    assert trial["mean_in"] < 2.5 and trial["max_in"] < 12.0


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


# --- localization: its MCL's log, and a log replayed through it (phase 26.4) ---------------------


@pytest.fixture(scope="module")
def logged(executable, tmp_path_factory) -> tuple[Simulation, Path]:
    """The left route with an SD card in: FBLib's MCL logs to it, as on the robot."""
    card = tmp_path_factory.mktemp("card")
    sim = run(executable, {"FBLIB_AUTON": LEFT, "VEXSIM_SD_DIR": str(card)}, seed=3)
    return sim, card


def test_its_mcl_writes_a_log_in_1239es_format(logged, left):
    """With a card in, a numbered log as the team's code numbers them; without one (every
    other run here), none, and the run is the same to the last digit."""
    sim, card = logged
    assert sorted(p.name for p in card.iterdir()) == ["DATA.1239e", "mcl_log1.1239e"]
    assert (card / "DATA.1239e").read_text() == "1"
    assert sim.motions.rows() == left.motions.rows()  # logging changes nothing
    log = MclLog.read(card / "mcl_log1.1239e")
    updates = log.updates
    assert 500 < len(updates) < 700 and log.duration == pytest.approx(15.0, abs=1.0)
    first, last = updates[0], updates[-1]
    assert all(len(u.readings) == 6 and len(u.readings[0]) == 8 for u in updates)
    assert all(len(u.stats) == len(STATS) and len(u.particles) == 1 for u in updates)
    assert not log.stale_pose  # each update has its own estimate, as the team's since 11/28
    x, y, heading = log.start  # where the route's wall reset put it: its start, facing +x
    assert (x, y) == pytest.approx((62, 6.5), abs=1.5) and heading == pytest.approx(0, abs=2)
    # what the routine told its map is in the masks: pins 2 and 3 taken, base 2 scored on
    assert first.stat("pins_off") == 0 and first.stat("bases_scored") == 0
    assert int(last.stat("pins_off")) == 0b1100 and int(last.stat("bases_scored")) == 0b100
    assert last.stat("valid_particles") <= 2048 and last.stat("set_pose_count") >= 1
    # the motion the filter applied adds up to about what the true path's length was
    travelled = sum(abs(u.stat("d_vert")) for u in updates)
    rows = [r for r in sim.recorder.rows if r[1] == "autonomous"]
    true = sum(math.hypot(b[2] - a[2], b[3] - a[3]) for a, b in zip(rows, rows[1:], strict=False))
    assert travelled == pytest.approx(true, rel=0.08)
    # its estimate is the one vexsim measured against the truth
    reported = sim.reported_pose
    assert math.hypot(last.estimate[0] - reported.x, last.estimate[1] - reported.y) < 3


def test_mcl_stats_scores_its_log_as_it_scores_the_teams(logged, capsys):
    """`vexsim mcl-stats` on FBLib's log: the same measures as on a real robot's, in the
    ranges the team's 12/3 logs have them on the robot as logged."""
    _, card = logged
    pooled = mcl_stats([MclLog.read(card / "mcl_log1.1239e")])["pooled"]
    assert pooled["formats"] == [8] and pooled["filter"]["particles"] == 2048
    sensor, filtered = pooled["sensor"], pooled["filter"]
    assert sensor["sample_period_ms"] == pytest.approx(36, abs=2.5)  # the sensors', read at 25-35
    assert sensor["nothing_confidence_0_pct"] == 100 and sensor["nothing_size_minus1_pct"] == 100
    assert 1.5 < filtered["used_per_update"] < 4.0  # the team's logs: 2.5
    assert 10 < filtered["used_off_map_pct"] < 50  # 32%
    assert filtered["collapses"] == 0 and 100 < filtered["ess_median"] < 2048
    assert filtered["period_ms"]["median"] == pytest.approx(25, abs=1)  # driving; 35 stopped
    assert filtered["period_ms"]["max"] == pytest.approx(35, abs=1)
    assert filtered["jitter_rms_in"] < 0.6
    assert pooled["confidence"]["63"]["readings"] > 300
    assert main(["mcl-stats", str(card / "mcl_log1.1239e")]) == 0
    printed = capsys.readouterr().out
    assert "1 log(s)" in printed and "used_per_update" in printed and "back right" in printed


def test_a_charged_runs_log_has_what_its_updates_took(executable, logged, tmp_path):
    """compute_ms, by which a robot's log says how long its Brain took (`vexsim mcl-stats`): 0 in
    a plain run, and in a charged one what an update costs, with the turns that other tasks had."""
    env = {"FBLIB_AUTON": LEFT}
    measured = run(executable, env, seed=3, cpu={"mode": "measure"}).program.cpu_report
    # (all of it by an update's third PROS call that isn't a mutex's: the first after it has looked
    # at the clock)
    cost = {
        t["name"]: [5000, 3, 5000] if t["name"] == "FBLib MCL" else [300] for t in measured["costs"]
    }
    assert sum(len(of) == 3 for of in cost.values()) == 1
    costs = [t | {"slices": [cost[t["name"]]] * len(t["slices"])} for t in measured["costs"]]
    env["VEXSIM_SD_DIR"] = str(tmp_path)
    run(executable, env, seed=3, cpu=brain.charge({**measured, "costs": costs}))
    took = [u.stat("compute_ms") for u in MclLog.read(tmp_path / "mcl_log1.1239e").updates]
    assert len(took) > 400 and min(took) >= 4.99 and max(took) < 9
    assert 5.2 < statistics.mean(took) < 6
    plain = MclLog.read(logged[1] / "mcl_log1.1239e").updates
    assert {u.stat("compute_ms") for u in plain} == {0.0}


def test_a_log_replays_through_its_filter(executable, logged, tmp_path):
    """A robot's MCL log (here the one above) followed in driver control, with FBLib's MCL
    started where the log starts (its saved run "Replay an MCL log"): the simulated robot
    goes where the logged one went, and FBLib localizes along the way, logging again."""
    _, card = logged
    log = card / "mcl_log1.1239e"
    saved = {c.name: c for c in read_configurations(FBLIB)}["Replay an MCL log"]
    assert saved.mode == "driver" and saved.follow.curve == (15, 20, 1.05)
    assert saved.env == {"FBLIB_LOCALIZE": "on"}
    again = tmp_path / "card"
    spec = saved.model_copy(
        update={
            "follow": saved.follow.model_copy(update={"log": str(log)}),
            "start": log_start(log),
            "env": {**saved.env, "VEXSIM_SD_DIR": str(again)},
            "seed": 5,
        }
    )
    prepared = check(spec, FBLIB)
    make, mode = program_factory(prepared, executable)
    sim = simulation_factory(prepared, make, mode, echo=None)()
    try:
        assert sim.run_until_finished(40)
    finally:
        sim.close()
    follower = sim.input_source
    assert follower.done and sorted(follower.following)[len(follower.following) // 2] < 3
    error = sim.recorder.pose_error("opcontrol")
    assert error is not None and error.mean_in < 2.5  # MCL ran: odometry alone ends 4-9 in off
    assert "FBLib: MCL is off" not in console(sim)
    replayed = MclLog.read(again / "mcl_log1.1239e")
    assert replayed.duration == pytest.approx(MclLog.read(log).duration, abs=1.5)
    start = replayed.start
    assert start[:2] == pytest.approx(log_start(log)[:2], abs=1.0)
    # without the setting, driver control localizes nothing (a driver's run is as before)
    plain = spec.model_copy(update={"env": {"VEXSIM_SD_DIR": str(tmp_path / "none")}})
    make, mode = program_factory(check(plain, FBLIB), executable)
    sim = simulation_factory(check(plain, FBLIB), make, mode, echo=None)()
    try:
        sim.run_for(4.0)
    finally:
        sim.close()
    assert not (tmp_path / "none" / "mcl_log1.1239e").exists()


def test_the_commands_work_from_its_folder(executable, in_cache, monkeypatch, capsys, tmp_path):
    monkeypatch.chdir(FBLIB)
    with in_cache():
        assert main(["sweep", "--list"]) == 0
        assert "Routes: 16 trials" in capsys.readouterr().out
        args = ["sweep", "--runs", LEFT, "--seeds", "1", "--workers", "1"]
        assert main([*args, "--out", str(tmp_path / "kept")]) == 0
    printed = capsys.readouterr().out
    assert f"{LEFT}, as saved: 1 trial" in printed and "moveToPoint (47.5, -23.5)" in printed


# --- a routine run step by step: the template's Left 2 pin (PLAN.md section 25) -------------

SAMPLE = "Left 2 pin"  # robot::left2Pin: the template's sample of a routine made in the maker
FB_MOTIONS = {
    "moveToPoint", "moveDistance", "turnToHeading", "turnToPoint", "swingToHeading", "moveArc",
    "moveBoomerang", "moveThrough",
}  # fmt: skip
# A route from before FBLib's routines were C++, with every motion FBLib has, a pause of
# each kind, and two of the template's functions: vexsim route convert writes it as a routine
EVERY = """\
version: 1
name: Every motion
library: fblib
robot: ../sim/robot.yaml
field: ../sim/field.yaml
start: [57, 6.75, 90]
functions: [include/robot/mechanisms.hpp]
steps:
  - {move_to_point: [35, 14], timeout: 1500, forwards: false}
  - {turn_to_point: [23.5, 23.5], timeout: 800, offset: 180}
  - {call: "robot::openClaw", args: {degrees: 150, velocity: 127}}
  - {move_to_point: [23.5, 23.5], timeout: 1200, forwards: false, max_speed: 50}
  - {wait: 200}
  - {turn_to_heading: 240, timeout: 800}
  - {move_distance: -6, timeout: 800}
  - {swing_to_heading: 270, locked_side: left, timeout: 900}
  - {move_arc: [47, 23.5, 20], timeout: 2000}
  - {move_boomerang: [38, 38, 0], timeout: 2500, lead: 0.4, async: true}
  - {wait_until: 6}
  - {call: "robot::closeClaw"}
  - wait_until_done
"""
EVERY_MOTIONS = [
    "moveToPoint", "turnToPoint", "moveToPoint", "turnToHeading", "moveDistance",
    "swingToHeading", "moveArc", "moveBoomerang",
]  # fmt: skip


@pytest.fixture(scope="module")
def sample(executable, in_cache) -> dict:
    from vexsim.app.routes import run_routine

    with in_cache():
        return run_routine(FBLIB, SAMPLE, log=None)


def test_its_sample_routine_runs_step_by_step(sample):
    read = read_routine(FBLIB, "left2Pin")
    assert read.file == AUTONS and read.routine.display == SAMPLE and read.routine.registered
    route = read.route
    assert len(route.steps) == 12
    assert route.steps[-1].kind == "moveThrough" and route.steps[-1].points == [(40, 29), (38, 38)]
    assert sample["error"] is None and sample["started"] and sample["finished"]
    steps = sample["steps"]
    # every step ended, in order, well inside the autonomous period
    ends = [step["ended_s"] for step in steps]
    assert None not in ends and ends == sorted(ends) and 4 < ends[-1] < 13
    # FBLib says how each of its motions ended; a function or a pause has no such word
    for step in steps:
        if step["kind"] in FB_MOTIONS:
            assert step["result"] in ("settled", "stopped", "timeout", "stalled", "passed"), step
            assert step["timed_out"] == (step["result"] == "timeout")
        else:
            assert step["result"] is None and step["timed_out"] is None
    # the routine starts MCL (robot::startLocalizationHere), so FBLib's pose is by the truth
    # when it ends (mid-routine it is up to 5 in off for a moment, as in the template's others)
    last, thought = steps[-1]["pose"], steps[-1]["lemlib"]
    assert math.hypot(last[0] - thought[0], last[1] - thought[1]) < 3
    apart = [math.dist(step["pose"][:2], step["lemlib"][:2]) for step in steps]
    assert max(apart) < 12, apart
    # it scores on the alliance base at (47, 23.5), and ends where its path does, (38, 38)
    base = steps[9]["pose"]
    assert steps[9]["kind"] == "moveToPoint" and math.hypot(base[0] - 47, base[1] - 23.5) < 3
    assert steps[-1]["kind"] == "moveThrough" and math.hypot(last[0] - 38, last[1] - 38) < 3
    assert len(sample["path"]) > 200 and sample["path"][0][1:3] == [57.0, 6.75]


def test_fblibs_own_dry_run_is_the_routines_plan(sample):
    """FBLib previews a routine on its selector's screen by running it against an ideal
    drive, in no time (Chassis::setDryRun). The maker has that of a routine as its plan."""
    plan = sample["plan"]
    assert plan["error"] is None
    by = {step["number"]: step for step in plan["steps"]}
    assert sorted(by) == list(range(1, 13))
    # an ideal drive settles on each target: the first move's (35, 14), the last's (47, 23.5),
    # and the end of the path, (38, 38), facing the way its last stretch goes
    assert by[2]["result"] == by[10]["result"] == by[12]["result"] == "settled"
    assert math.hypot(by[12]["pose"][0] - 38, by[12]["pose"][1] - 38) < 2.05
    assert abs(math.remainder(by[12]["pose"][2] - 347, 360)) < 5.05
    assert math.hypot(by[2]["pose"][0] - 35, by[2]["pose"][1] - 14) < 1.05
    assert math.hypot(by[10]["pose"][0] - 47, by[10]["pose"][1] - 23.5) < 1.05
    assert abs(by[9]["pose"][2] - 240) < 2.05  # turnToHeading(240), within its tolerance
    # a function that starts no motion and a pause take a dry run no time, and move nothing
    assert by[1]["seconds"] is None and by[1]["pose"] == [57.0, 6.75, 90.0]
    assert by[8]["seconds"] is None and by[8]["pose"] == by[7]["pose"]
    assert plan["seconds"] == pytest.approx(sum(s["seconds"] or 0 for s in plan["steps"]))
    assert 2 < plan["seconds"] < 8
    path = plan["path"]
    assert len(path) > 40 and path[0] == [57.0, 6.75]
    assert math.hypot(path[-1][0] - 38, path[-1][1] - 38) < 2.05
    # the robot it's simulated with drives it slower, and ends each step somewhere else
    assert sample["ended_s"] > plan["seconds"]


def copy_of_fblib(folder: Path) -> Path:
    project = folder / "FBLib"
    skip = shutil.ignore_patterns(".git", "bin", ".d", "firmware", "tests", "build")
    shutil.copytree(FBLIB, project, ignore=skip)
    return project


def on_a_tick(project: Path) -> None:
    """Have a copy's autonomous() begin on a multiple of the 20 ms the robot's sensors take. The
    selector's preview makes a run picked on it start a few ms from the run by name, and that
    alone moves where a motion ends by up to half an inch."""
    main = project / "src" / "main.cpp"
    text = main.read_text(encoding="utf-8")
    begins = "void autonomous() {"
    assert text.count(begins) == 1
    waits = f"{begins}\n    pros::delay(20 - pros::millis() % 20);"
    main.write_text(text.replace(begins, waits), encoding="utf-8")


def selector_run(project: Path, routine: str) -> Simulation:
    """``routine`` picked on FBLib's selector (FBLIB_AUTON), as a match runs it, with ideal
    sensors (the selector previews the routine it has selected, which makes a run by name and
    this one start autonomous at different moments, and noisy sensors differ from one moment
    to another). Its robot, field and start are the routine's run by name's."""
    from vexsim.app.routes import routine_defaults

    given = routine_defaults(str(project), routine)
    spec = RunSpec(
        robot=given["robot"], program=str(project), field=given["field"],
        start=given["start"], seed=0, noise="ideal", env={"FBLIB_AUTON": routine},
    )  # fmt: skip
    prepared = check(spec)
    make_program, mode = program_factory(prepared, build_run(prepared, log=None))
    sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
    try:
        assert run_to_the_end(sim, 40)
    finally:
        sim.close()
    return sim


def test_a_converted_route_is_a_routine_its_selector_runs(tmp_path, in_cache):
    """A route with each of FBLib's motions, converted into a copy of FBLib: the project
    builds with it, its selector lists it under the route's name, and run from there it makes
    the routine's motions, each ending where its run by name ended it."""
    from vexsim.app.autons import convert
    from vexsim.app.routes import run_routine

    project = copy_of_fblib(tmp_path)
    route = project / "routes" / "every.yaml"
    route.parent.mkdir(exist_ok=True)
    route.write_text(EVERY)
    done = convert(route)
    on_a_tick(project)
    assert done.name == "everyMotion" and done.file.path == AUTONS
    source = (project / AUTONS).read_bytes().decode("utf-8")
    assert "    chassis.moveArc(47.0f, 23.5f, 20.0f, 2000);" in source
    assert "    chassis.moveBoomerang(38.0f, 38.0f, 0.0f, 2500, {.lead = 0.4f}, true);" in source
    assert 'FBLIB_AUTON("Every motion", everyMotion);' in source
    with in_cache():
        ran = run_routine(project, "Every motion", noise="ideal", log=None)
        assert ran["error"] is None and ran["finished"], ran["error"]
        moved = [step for step in ran["steps"] if step["result"] is not None]
        assert [step["kind"] for step in moved] == EVERY_MOTIONS
        # (the boomerang went on at once: the claw closed while it ran, and the last step
        # waited for it)
        assert ran["steps"][11]["ended_s"] < ran["steps"][9]["ended_s"]
        assert ran["steps"][12]["ended_s"] == ran["steps"][9]["ended_s"]
        assert ran["plan"]["error"] is None and len(ran["plan"]["path"]) > 40
        sim = selector_run(project, "Every motion")
    rows = sim.motions.rows()
    assert [row["name"] for row in rows] == EVERY_MOTIONS
    for row, step in zip(rows, moved, strict=True):
        assert row["result"] == step["result"], (row["name"], row["result"], step["result"])
        x, y = row["pose"][:2]
        assert math.hypot(x - step["pose"][0], y - step["pose"][1]) < 0.01, row["name"]
        assert row["ended_s"] == pytest.approx(step["ended_s"], abs=0.05)


def test_a_converted_route_keeps_the_auton_files_line_endings(tmp_path):
    """A file with Windows' (CRLF) came back with LF: every line of it changed in the team's Git."""
    from vexsim.app.autons import convert

    texts = {}
    for newline in (b"\n", b"\r\n"):
        project = copy_of_fblib(tmp_path / ("lf" if newline == b"\n" else "crlf"))
        autons = project / AUTONS
        lines = autons.read_bytes().replace(b"\r\n", b"\n")
        autons.write_bytes(lines.replace(b"\n", newline))
        route = project / "routes" / "every.yaml"
        route.parent.mkdir(exist_ok=True)
        route.write_text(EVERY)
        done = convert(route)
        texts[newline] = autons.read_bytes()
        assert "\n-" not in done.file.diff().split("\n", 1)[1]  # (nothing goes: it's added)
    assert texts[b"\r\n"] == texts[b"\n"].replace(b"\n", b"\r\n")


def test_a_header_goes_with_the_others_in_a_file_of_mixed_line_endings(tmp_path):
    """One CRLF line among LF ones had it put after that line, inside a routine."""
    from vexsim.app.autons import _with_headers

    (tmp_path / "include").mkdir()
    (tmp_path / "include" / "arm.hpp").write_text("void raiseArm();\n")
    text = '#include "main.h"\n\nvoid left() {\n    one();\r\n    two();\n}\n'
    after = _with_headers(tmp_path, "src/autons.cpp", text, ["include/arm.hpp"])
    assert after == text.replace('"main.h"\n', '"main.h"\n#include "arm.hpp"\n')
    bare = _with_headers(tmp_path, "src/autons.cpp", '#include "main.h"', ["include/arm.hpp"])
    assert bare == '#include "main.h"\n#include "arm.hpp"\n'


# A path through two points, steered harder than FBLib's default for this robot's reluctant
# turns, and with a tolerance it meets where it comes off a bend
A_PATH = """\
version: 1
name: A path
library: fblib
robot: ../sim/robot.yaml
field: ../sim/field.yaml
start: [48, -40, 270]
steps:
  - {move_through: [[24, -28], [0, -44]], timeout: 5000, max_speed: 90, b_bar: 4, tolerance: 2}
  - {turn_to_heading: 0, timeout: 1000}
"""
PATH_CALL = (
    "chassis.moveThrough({{24.0f, -28.0f}, {0.0f, -44.0f}}, 5000, {.bBar = 4.0f, "
    ".maxSpeed = 90.0f, .targetTolerance = 2.0f});"
)


def test_fblib_makes_a_steps_path_where_the_robot_is_and_follows_it(tmp_path, in_cache):
    """A moveThrough step names the points its path goes through. FBLib makes the path when
    the motion starts, from where the robot is then (Chassis::moveThrough), and follows it
    with RAMSETE: the routine's run by name, FBLib's dry run of it (the plan) and its run from
    the selector all make that one call. The path is the curve the maker draws
    (trajectory.path_poses, which FBLib's own tests hold its pathThrough to)."""
    from vexsim.app.autons import convert
    from vexsim.app.routes import run_routine

    project = copy_of_fblib(tmp_path)
    route = project / "routes" / "a_path.yaml"
    route.parent.mkdir(exist_ok=True)
    route.write_text(A_PATH)
    convert(route)
    source = (project / AUTONS).read_bytes().decode("utf-8")
    routine = source[source.index("void aPath() {") :].split("\n}\n")[0]
    assert "    " + PATH_CALL in routine.splitlines()
    assert "std::vector" not in routine  # (no poses written out: the points are the call's)
    # the curve from the start, facing 270 (-x), through the points
    poses = path_poses(48.0, -40.0, math.radians(90 - 270), [(24.0, -28.0), (0.0, -44.0)])
    end_heading = (90 - math.degrees(poses[-1][2])) % 360
    assert poses[-1][:2] == pytest.approx((0.0, -44.0))
    assert end_heading == pytest.approx(236.31, abs=0.01)

    def off_the_path(x: float, y: float) -> float:
        return min(math.hypot(x - px, y - py) for px, py, _ in poses)

    with in_cache():
        ran = run_routine(project, "A path", noise="ideal", log=None)
        assert ran["error"] is None and ran["finished"], ran["error"]
        step, plan = ran["steps"][0], ran["plan"]["steps"][0]
        # FBLib's own dry run settles on the path's end, the way it goes there, along the curve
        assert plan["result"] == "settled"
        assert math.hypot(plan["pose"][0], plan["pose"][1] + 44) < 2.05
        assert abs(plan["pose"][2] - 236.31) < 2.05
        assert max(off_the_path(x, y) for x, y in ran["plan"]["path"][:-40]) < 1.5
        # the simulated robot follows it (wide of it in its tightest bend) to its end
        assert step["result"] == "settled"
        assert math.hypot(step["pose"][0], step["pose"][1] + 44) < 4
        driven = [(x, y) for t, x, y, _ in ran["path"] if t <= step["ended_s"]]
        assert max(off_the_path(x, y) for x, y in driven) < 4
        sim = selector_run(project, "A path")
    rows = sim.motions.rows()
    assert [row["name"] for row in rows] == ["moveThrough", "turnToHeading"]
    # FBLib aims at the path's last pose, the way the path goes there: made on the robot,
    # from the pose the routine set, it is the curve above
    target = rows[0]["target"]
    assert (target["x"], target["y"]) == pytest.approx((0.0, -44.0), abs=0.01)
    assert target["theta"] == pytest.approx(236.31, abs=0.05)
    assert (target["tolerance_in"], target["tolerance_deg"]) == (2.0, 2.0)
    # and the selector's run drives as the run by name did: both settle on the path's end
    assert rows[0]["result"] == "settled" and rows[0]["error_in"] < 4
    x, y = rows[0]["pose"][:2]
    assert math.hypot(x - step["pose"][0], y - step["pose"][1]) < 2


def test_the_routine_commands_show_fblibs_plan(in_cache, capsys, sample, monkeypatch, tmp_path):
    monkeypatch.chdir(FBLIB)
    with in_cache():
        assert main(["routines", "."]) == 0
        said = capsys.readouterr().out
        assert "Left 5 pin AWP" in said and "robot::left5pinAWP() in src/robot/autons.cpp" in said
        assert "Left 2 pin" in said and "robot::left2Pin() in src/robot/autons.cpp" in said
        assert main(["route", "check", ".", "left2Pin"]) == 0
        said = capsys.readouterr().out
        assert "robot::left2Pin() in src/robot/autons.cpp" in said and "12 step(s)" in said
        assert "12  moveThrough (40, 29) (38, 38) timeout 2500" in said and "no problems" in said
        assert main(["route", "run", ".", SAMPLE]) == 0
        said = capsys.readouterr().out
        assert "FBLib (x, y, θ)" in said and "FBLib's plan" in said and "LemLib" not in said
        assert "FBLib's plan is its own dry run of the steps, on an ideal drive" in said
        # its routines are its C++: nothing to export (said of the folder, by its name)
        assert main(["route", "export", ".", "--dry-run"]) != 0
        assert f"{FBLIB.name}'s routines are C++ in its auton file" in capsys.readouterr().out
        out = tmp_path / "motions.json"
        args = ["run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml"]
        args += ["--routine", SAMPLE, "--start", "57,6.75,0", "--headless", "--motions", str(out)]
        assert main(args) == 0

    rows = json.loads(out.read_text())["motions"]
    assert [row["name"] for row in rows] == [
        "moveToPoint", "turnToPoint", "moveToPoint", "turnToHeading", "moveToPoint", "moveThrough",
    ]  # fmt: skip


def test_a_sweeps_trial_of_a_routine_has_its_steps(executable, in_cache):
    """A sweep's trial of a routine picked by its name sums up its steps (the routine's
    statements), as a route's trial does, not the motions FBLib reported."""
    from vexsim.app.sweeps import run_trial

    spec = RunSpec(
        robot="sim/robot.yaml", program=".", field="sim/field.yaml", routine=SAMPLE,
        start=(57, 6.75, 0), seed=0,
    )  # fmt: skip
    with in_cache():
        built = build_run(check(spec, FBLIB), log=None)
        trial = run_trial(0, spec.model_dump(), str(FBLIB), str(built), 30.0)
    assert trial["error"] is None and trial["finished"]
    assert len(trial["steps"]) == 12
    assert trial["steps"][0]["label"].startswith("robot::startLocalizationHere(")
    assert trial["steps"][-1]["label"].startswith("moveThrough (40, 29) (38, 38)")


def test_the_app_runs_its_sample_routine_live(executable, in_cache, monkeypatch, tmp_path):
    """A routine run from the app (the run bar, the maker's Watch, Restart): built as `vexsim
    run --routine` builds it, run by its name, to its end, each step reported as it ends."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN, Messages
    from vexsim.app.routes import routine_defaults
    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "runs"))  # not FBLib's .vexsim
    given = routine_defaults(".", SAMPLE, FBLIB)
    spec = {"robot": given["robot"], "program": ".", "routine": SAMPLE, "field": given["field"]}
    spec["start"] = list(given["start"])
    app = create_app(
        FBLIB, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with in_cache(), TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        started = client.post("/api/sessions", json={"spec": spec})
        assert started.status_code == 200, started.text
        session = started.json()["id"]
        [job] = [j for j in client.get("/api/jobs").json() if j["kind"] == "build"]
        assert job["params"]["routine"]["name"] == "robot::left2Pin"
        assert job["title"].endswith("for robot::left2Pin()")
        with client.websocket_connect(f"/api/sessions/{session}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})

            def ended(m: dict) -> bool:
                assert m["type"] != "error", m["message"]  # (its build failed, say)
                steps = m.get("steps", []) if m["type"] == "motions" else []
                return len(steps) == 12 and all(s["ended_s"] is not None for s in steps)

            motions = messages.until(ended, 600)
        assert motions["route"] and motions["steps"][-1]["label"].startswith("moveThrough")
        client.delete(f"/api/sessions/{session}")


# --- FBLib routines in C++, the routine's file their only copy (PLAN.md section 25) ------------

# Every params struct of FBLib's motions: each field's type and default, in declared order
STRUCTS = {
    "MoveDistanceParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("earlyExitRange", "float", 0.0),
        ("slew", "float", 0.0),
    ],
    "MoveToPointParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("earlyExitRange", "float", 0.0),
        ("lead", "float", 0.0), ("maxLateralAccel", "float", 0.0), ("slew", "float", 0.0),
    ],
    "TurntoHeadingParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0),
        ("earlyExitRange", "float", 0.0),
    ],
    "TurnToPointParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0), ("offset", "float", 0.0),
        ("earlyExitRange", "float", 0.0),
    ],
    "SwingParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0),
        ("earlyExitRange", "float", 0.0),
    ],
    "ArcParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("lead", "float", 0.0),
        ("maxLateralAccel", "float", 0.0), ("headingTolerance", "float", 5.0),
        ("earlyExitRange", "float", 0.0), ("slew", "float", 0.0),
    ],
    "BoomerangParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("headingTolerance", "float", 2.0),
        ("lead", "float", 0.5), ("leadDecay", "float", 0.0), ("maxLateralAccel", "float", 0.0),
        ("earlyExitRange", "float", 0.0), ("slew", "float", 0.0),
    ],
    "RAMSETEParams": [
        ("bBar", "float", 2.0), ("b", "float", 0.0), ("zeta", "float", 0.7),
        ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("headingTolerance", "float", 2.0),
        ("lookaheadDist", "float", 2.0), ("useVelocityProfile", "bool", True),
        ("maxAccel", "float", 100.0), ("settlePush", "float", 100.0),
        ("approachDist", "float", 12.0), ("maxLateralAccel", "float", 0.0),
        ("forwards", "bool", True), ("earlyExitRange", "float", 0.0),
    ],
    "PathParams": [
        ("endHeading", "float", None), ("spacing", "float", 0.5), ("smooth", "bool", False),
    ],
    "PlanParams": [
        ("forwards", "bool", True), ("maxVelocity", "float", 0.0), ("maxAccel", "float", 0.0),
        ("maxLateralAccel", "float", 0.0), ("startVelocity", "float", None),
        ("endVelocity", "float", 0.0), ("maxVolts", "float", 10.5), ("maxJerk", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("headingTolerance", "float", 3.0),
        ("earlyExitRange", "float", 0.0), ("settle", "bool", True), ("timeScaling", "bool", True),
        ("ltv", "bool", True), ("bBar", "float", None), ("zeta", "float", None),
    ],
    "SettleParams": [
        ("targetTolerance", "float", 0.5), ("heading", "float", None),
        ("headingTolerance", "float", 3.0),
    ],
    "PurePursuitParams": [
        ("forwards", "bool", True), ("lookahead", "float", 8.0), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("maxAccel", "float", 100.0),
        ("maxLateralAccel", "float", 0.0), ("targetTolerance", "float", 1.0),
        ("headingTolerance", "float", 2.0), ("earlyExitRange", "float", 0.0),
    ],
}  # fmt: skip
AUTONS = "src/robot/autons.cpp"


def test_its_api_is_read_from_its_own_headers():
    """Every one of FBLib's motions, with every field of its params structs, as FBLib
    declares them: the maker's forms come from these."""
    api = read_api(FBLIB)
    assert list(api.methods) == [
        "moveDistance", "moveToPoint", "turnToHeading", "turnToPoint", "moveArc",
        "moveBoomerang", "moveRAMSETE", "moveThrough", "swingToHeading", "swingToPoint",
        "movePurePursuit", "movePlanned", "movePlannedArc", "movePlannedDistance", "settleAt",
        "runMotion", "backOffFromWall",
    ]  # fmt: skip
    assert api.methods["runMotion"].code_only  # (a std::unique_ptr: only code can give one)
    shapes = {name: m.shape for name, m in api.methods.items()}
    assert shapes["moveToPoint"] == shapes["swingToPoint"] == shapes["settleAt"] == "point"
    assert {shapes[f"move{name}"] for name in ("Through", "PurePursuit", "Planned")} == {"path"}
    assert shapes["moveRAMSETE"] == "poses" and shapes["moveArc"] == "arc_to"
    assert shapes["movePlannedArc"] == "arc" and shapes["movePlannedDistance"] == "distance"
    assert api.methods["settleAt"].motion_kind == "settle"
    assert api.methods["swingToPoint"].motion_kind == "swing"
    for name, fields in STRUCTS.items():
        assert [(f.name, f.type, f.default) for f in api.structs[name].fields] == fields, name
    hidden = {(s.name, f.name) for s in api.structs.values() for f in s.fields if f.hidden}
    assert hidden == {("MoveToPointParams", "lead"), ("ArcParams", "lead"), ("RAMSETEParams", "b")}
    assert api.pause and api.registration  # wait() and FBLIB_AUTON
    assert api.wait_turned and api.drive_model  # waitUntilTurned(), ChassisConfig::driveModel
    assert list(api.method_fields("moveThrough"))[-3:] == ["endHeading", "spacing", "smooth"]


def test_a_field_added_to_its_structs_appears_with_no_change_to_vexsim(tmp_path):
    project = tmp_path / "FBLib"
    shutil.copytree(FBLIB / "include" / "FBLib", project / "include" / "FBLib")
    header = project / "include" / "FBLib" / "Movement_Control" / "TurnToPoint.hpp"
    text = header.read_bytes().decode("utf-8")
    text = text.replace(
        "    float offset{0.0f};",
        "    float settle{0.25f};  // seconds to hold still at the end\n    float offset{0.0f};",
        1,
    )
    header.write_bytes(text.encode("utf-8"))
    fields = read_api(project).structs["TurnToPointParams"].fields
    added = [f for f in fields if f.name == "settle"]
    assert (
        added and added[0].default == 0.25 and added[0].help == "seconds to hold still at the end"
    )
    assert [f.name for f in fields][-3:] == ["settle", "offset", "earlyExitRange"]


# --- the motions of FBLib's that plan, pursue, settle and swing to a point -----------------------

CURVES = ROOT / "frontend" / "tests" / "fixtures" / "fblib_paths.json"


def compiled(folder: Path, sources: list[Path], *options: str) -> Path:
    """A program of ``sources`` and FBLib's headers, compiled with vexsim's compiler."""
    from vexsim.bridge.build import SHIM_INCLUDE, _run, find_toolchain

    exe = folder / ("fblib.exe" if sys.platform == "win32" else "fblib")
    command = [find_toolchain().cxx, "-std=gnu++20", "-O1", *options]
    command += [f"-I{FBLIB / 'include'}", f"-I{SHIM_INCLUDE}", *map(str, sources)]
    if sys.platform == "win32":
        command.append("-static")  # so it needs none of MinGW's DLLs to run
    built = _run([*command, "-o", str(exe)])
    assert built.returncode == 0, f"it didn't compile:\n{built.stdout}{built.stderr}"
    return exe


def fblibs_curves(cases: list[dict], folder: Path) -> list[list[tuple[float, ...]]]:
    """The curve FBLib drives for each of the page's cases (its curveThrough(), asked as its
    motions along a path ask it): each place's s, x, y, heading and curvature."""
    harness = ROOT / "tests" / "cpp" / "fblib_paths" / "main.cpp"
    exe = compiled(folder, [harness, FBLIB / "src" / "FBLib" / "Movement_Control" / "Path.cpp"])
    lines = []
    for case in cases:
        x, y, theta = case["start"]
        round_ = 0 if case["forwards"] else 180  # (its back leads)
        end = case["end_heading"]
        end = "nan" if end is None else repr(math.radians(90 - end + round_))
        points = " ".join(f"{px} {py}" for px, py in case["points"])
        way = math.radians(90 - theta + round_)
        count = len(case["points"])
        lines.append(f"{x} {y} {way!r} {end} {int(case['smooth'])} {count} {points}")
    out = subprocess.run([str(exe)], input="\n".join(lines), capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    curves = out.stdout.split(".\n")[:-1]
    return [[tuple(map(float, row.split())) for row in curve.splitlines()] for curve in curves]


def test_its_paths_are_the_ones_the_maker_draws(cache_dir, tmp_path):
    """The curve FBLib's motions along a path make (its Path.cpp) is the page's drawing of it:
    forwards and backwards, smooth and not, ending facing a way, and with points that nearly
    coincide. The fixture has FBLib's own numbers, to which the page's code is held
    (frontend/tests/route.test.ts), and so is vexsim's Python here."""
    cases = json.loads(CURVES.read_text(encoding="utf-8"))
    for case, curve in zip(cases, fblibs_curves(cases, tmp_path), strict=True):
        assert len(curve) == case["count"], case["name"]
        for k, *expected in case["curve"]:
            assert curve[k] == pytest.approx(expected, abs=1e-6), (case["name"], k)
        x, y, theta = case["start"]
        turned = 0 if case["forwards"] else 180
        end = case["end_heading"]
        poses = path_poses(
            x, y, math.radians(90 - theta + turned), case["points"],
            None if end is None else math.radians(90 - end + turned), smooth=case["smooth"],
        )  # fmt: skip
        assert poses[-1] == pytest.approx(curve[-1][1:4], abs=1e-6), case["name"]
        assert len(poses) == (round(curve[-1][0] / 0.5) + 1 if len(curve) > 1 else 1), case["name"]


# Each motion from where the one before ends, and where the maker draws that it ends: the numbers
# frontend/tests/routine.test.ts has for the same steps
GAINED = [
    ("chassis.movePlannedArc(18.0f, 90.0f, 3000);", (-30, -30, 90)),
    ("chassis.movePlannedArc(18.0f, 90.0f, 3000, {.forwards = false});", (-48, -12, 180)),
    ("chassis.movePlannedDistance(-12.0f, 2000);", (-48, 0, 180)),
    ("chassis.movePlannedDistance(6.0f, 2000, {.forwards = false});", (-48, 6, 180)),
    (
        "chassis.movePlanned({{-30.0f, 12.0f}, {-24.0f, 36.0f}}, 4000, {.forwards = false}, "
        "{.endHeading = 180.0f, .smooth = true});",
        (-24, 36, 180),
    ),
    ("chassis.settleAt(-24.0f, 35.0f, 1500, {.heading = 180.0f});", (-24, 35, 180)),
    ("chassis.movePurePursuit({{-12.0f, 12.0f}, {-12.0f, -12.0f}}, 4000);", (-12, -12, 180)),
    (
        "chassis.moveThrough({{-6.0f, 12.0f}, {12.0f, 24.0f}}, 4000, {.forwards = false}, "
        "{.endHeading = 270.0f});",
        (12, 24, 270),
    ),
]


def run_lines(name: str, start: tuple[float, float, float], lines: list[str]):
    """A routine of ``lines``, started at LemLib's ``start``, in the template's auton file as
    the maker has it before it's saved: read, and run by its name on an empty field."""
    from vexsim.app.cppedit import new_routine
    from vexsim.app.routes import run_routine

    text = (FBLIB / AUTONS).read_bytes().decode("utf-8")
    text = new_routine(FBLIB, AUTONS, text, name, start=start, body=lines).text
    read = read_routine(FBLIB, name, text, file=AUTONS)
    field = ROOT / "examples" / "fields" / "v5rc_empty.yaml"
    ran = run_routine(
        FBLIB, name, text=text, file=AUTONS, robot=str(FBLIB / "sim" / "robot.yaml"),
        field=str(field), start=read.route.start_pose(), noise="ideal",
    )  # fmt: skip
    assert ran["error"] is None and ran["finished"] and ran["plan"]["error"] is None
    return read, ran


def test_the_motions_it_gained_run_by_name_and_end_where_the_maker_draws_them(in_cache):
    """A routine of them, its text as the maker has it: each statement a step, FBLib's dry run
    of it the plan, and each ends where its target's geometry puts it (the maker's drawing
    until a run brings that plan)."""
    with in_cache():
        read, ran = run_lines("Gained", (-48, -48, 0), [line for line, _ in GAINED])
    assert [step.text for step in read.route.steps] == [line for line, _ in GAINED]
    assert all(step.motion is not None for step in read.route.steps)
    for (line, (x, y, theta)), planned, step in zip(
        GAINED, ran["plan"]["steps"], ran["steps"], strict=True
    ):
        assert planned["result"] == "settled", (line, planned)
        px, py, ptheta = planned["pose"]
        assert math.hypot(px - x, py - y) < 1.05, (line, planned)
        assert abs(math.remainder(ptheta - theta, 360)) < 3.05, (line, planned)
        # and the simulated robot, whose motors aren't ideal, gets there too, by the position
        # FBLib steers by (how far it slid in the bends, 4.5 in by the last, odometry can't see:
        # the template sets no bend limit)
        assert step["result"] in ("settled", "stopped"), (line, step)
        assert math.dist(step["lemlib"][:2], (x, y)) < 2.5, (line, step)


def test_it_swings_to_a_point_hands_over_early_and_waits_for_a_turn(in_cache):
    from vexsim.runtime.follow import drive_geometry

    lines = [
        "chassis.swingToPoint(40.0f, 20.0f, SwingSide::Right, 1500);",
        "chassis.turnToHeading(180.0f, 1500, {.maxSpeed = 60.0f}, true);",
        "chassis.waitUntilTurned(45.0f);",
        "chassis.waitUntilSettled();",
        "chassis.turnToHeading(0.0f, 1500, {.earlyExitRange = 20.0f});",
    ]
    with in_cache():
        read, ran = run_lines("Turns", (0, 0, 0), lines)
    kinds = ["swingToPoint", "turnToHeading", "wait_until_turned", "wait_until_done"]
    assert [step.kind for step in read.route.steps] == [*kinds, "turnToHeading"]
    swung, turning, waited, done, early = ran["steps"]
    # it faces the point from where the swing took it, about its right side, which stays: half
    # the robot's track to the right of where it was (as the maker draws it)
    x, y, theta = ran["plan"]["steps"][0]["pose"]
    assert theta == pytest.approx(math.degrees(math.atan2(40 - x, 20 - y)), abs=2.05)
    half = drive_geometry(load_robot(FBLIB / "sim" / "robot.yaml"))[0] / 2
    way = math.radians(theta)
    assert (x, y) == pytest.approx((half * (1 - math.cos(way)), half * math.sin(way)), abs=0.3)
    assert swung["result"] in ("settled", "stopped", "timeout")
    # the wait ends 45 degrees into the turn, well before the turn does
    assert turning["ended_s"] > waited["ended_s"] + 0.2
    assert 44 < abs(math.remainder(waited["pose"][2] - swung["pose"][2], 360)) < 60
    assert early["result"] == "early exit"
    assert abs(math.remainder(early["pose"][2], 360)) < 21


def test_the_drive_model_vexsim_gives_it_is_c_plus_plus_it_takes(cache_dir, tmp_path):
    """What ``vexsim calibrate ROBOT`` prints for its ChassisConfig: in its place among the
    others, after stallTimeoutMs and before slew, its numbers the model's."""
    from vexsim.calibration.feedforward import characterize, drive_cpp

    robot = load_robot(FBLIB / "sim" / "robot.yaml")
    model = characterize(robot)
    source = tmp_path / "main.cpp"
    source.write_text(
        '#include <cstdio>\n#include "FBLib/Chassis.hpp"\n'
        "const FBLIB::ChassisConfig config = {.stallTimeoutMs = 900.0f, "
        f"{drive_cpp(robot, model)} .slew = 600.0f}};\n"
        "int main() {\n    const FBLIB::DriveModel& d = config.driveModel;\n"
        '    std::printf("%g %g %g %g %g %g %g %g", config.maxLateralAccel, d.kS, d.kV, '
        "d.kA, d.kT, d.kP, d.maxVelocity, d.maxAccel);\n}\n",
        encoding="utf-8",
    )
    out = subprocess.run([str(compiled(tmp_path, [source]))], capture_output=True, text=True)
    # (kP is left at 0: FBLib takes four times kV for it, as the model does)
    assert list(map(float, out.stdout.split())) == pytest.approx(
        [
            model.max_lateral_accel, model.kS, model.kV, model.kA, model.kT, 0.0,
            model.max_velocity, model.max_accel,
        ]
    )  # fmt: skip
    assert model.kP == pytest.approx(4 * model.kV, abs=1e-3)


@pytest.mark.parametrize("name", ["left5pinAWP", "right5pinAWP"])
def test_every_statement_of_its_routines_reads(name):
    """The template's routines, as written: each top-level statement a step, the calls of
    its own helpers by their parameters' names, and what isn't one kept word for word."""
    read = read_routine(FBLIB, name)
    assert read.file == AUTONS and read.routine.registered
    statements = [s for s in read.statements if s.kind != "directive"]
    assert len(statements) == len(read.route.steps) == 33
    kinds = {s.kind for s in statements}
    assert kinds <= {"call", "code", "motion", "wait", "wait_until", "wait_until_done"}
    for statement in statements:
        assert statement.step.text == read.text[statement.start : statement.end]
    coded = [s.step.text for s in statements if s.kind == "code"]
    assert coded == ["timeline.finish();"]  # (a member of a file-local object's)
    calls = {s.step.function for s in statements if s.kind == "call"}
    assert {"moveTo", "turnTo", "turnToHeading", "setLift", "openClaw"} <= calls
    assert "wait" in kinds  # FBLib's wait(), the pause its preview skips
    first = read.route.steps[0]
    assert first.function == (
        "leftGeneralStart" if name.startswith("left") else "rightGeneralStart"
    )
    moves = [s.step for s in statements if s.step.function == "moveTo"]
    first_move = (23.5, 47.5) if name.startswith("left") else (47.5, 23.5)
    assert moves[0].args[:2] == (("x", first_move[0]), ("y", first_move[1]))
    assert dict(moves[0].args)["params"] == "{.forwards = false, .maxSpeed = 60.0f}"


def test_a_routines_build_error_is_on_its_files_own_line(in_cache):
    """The maker builds the editor's text: a mistake in it is reported at the line it's on in
    the project's file, not in vexsim's copy of it."""
    from vexsim.app.routes import run_routine
    from vexsim.app.runspec import RunError

    text = (FBLIB / AUTONS).read_bytes().decode("utf-8")
    body = text.index("void left5pinAWP()")
    at = text.index("setPinTaken(2, true);", body)
    line = text.count("\n", 0, at) + 1
    broken = text[:at] + "setPinTakn(2, true);" + text[at + len("setPinTaken(2, true);") :]
    with in_cache(), pytest.raises(RunError) as raised:
        run_routine(FBLIB, LEFT, text=broken)
    message = str(raised.value)
    assert f"{FBLIB / AUTONS}:{line}:" in message, message
    assert "setPinTakn" in message and "generated" not in message


def test_a_routine_runs_by_its_name_where_the_chassis_is_a_global_named_chassis(tmp_path, in_cache):
    """The team's six-bar program declares its chassis at global scope, as ``chassis``. The
    routine runner's step markers reached vexsim_routine::chassis() through a using-directive,
    which that global made ambiguous: the routine build didn't compile."""
    from vexsim.app.routes import run_routine
    from vexsim.bridge.runner import find_chassis

    project = copy_of_fblib(tmp_path)
    config = project / "include" / "robot" / "config.hpp"
    text = config.read_bytes().decode("utf-8")
    declared = "inline FBLIB::Chassis chassis(drivetrain, odomSensors, chassisConfig);"
    assert text.count(declared) == 1
    newline = "\r\n" if "\r\n" in text else "\n"
    global_chassis = newline.join(
        [
            "}  // namespace robot",
            "inline FBLIB::Chassis chassis(robot::drivetrain, robot::odomSensors, "
            "robot::chassisConfig);",
            "namespace robot {",
            "using ::chassis;  // (robot::chassis names it, as the template's code does)",
        ]
    )
    config.write_bytes(text.replace(declared, global_chassis).encode("utf-8"))
    assert find_chassis(project, "fblib").name == "chassis"
    with in_cache():
        ran = run_routine(project, SAMPLE, log=None)
    assert ran["error"] is None and ran["finished"] and len(ran["steps"]) == 12
    assert ran["plan"]["error"] is None


@pytest.fixture(scope="module")
def routine(executable, in_cache) -> dict:
    from vexsim.app.routes import run_routine

    with in_cache():
        return run_routine(FBLIB, LEFT, seed=3)


def test_a_routine_runs_by_its_name_step_by_step(routine):
    """Run by its name (the robot, field and start from its run configuration), not by the
    selector's choice: each top-level statement a step, ended in order, FBLib's own word for
    how each motion a step started ended, and FBLib's dry run of it as its plan."""
    assert routine["error"] is None and routine["started"] and routine["finished"]
    steps = routine["steps"]
    assert len(steps) == 33 and steps[0]["label"] == "leftGeneralStart()"
    assert all(step["ended_s"] is not None for step in steps)
    assert 13 < routine["ended_s"] < 16  # the route keeps LemLib's timeline
    moved = [step for step in steps if step["result"] is not None]
    assert {step["result"] for step in moved} <= {
        "settled",
        "stopped",
        "timeout",
        "stalled",
        "passed",
    }
    assert [step["number"] for step in moved][:3] == [1, 4, 5]  # its start, turnTo, moveTo
    last = steps[29]  # moveTo(47.5, -23.5): onto the neutral base
    assert last["label"].startswith("moveTo(x=47.5, y=-23.5")
    assert math.hypot(last["pose"][0] - 47.5, last["pose"][1] + 23.5) < 4
    plan = routine["plan"]
    assert plan["error"] is None and len(plan["steps"]) == 33 and len(plan["path"]) > 40
    by = {step["number"]: step for step in plan["steps"]}
    assert by[30]["result"] == "settled"
    assert math.hypot(by[30]["pose"][0] - 47.5, by[30]["pose"][1] + 23.5) < 1.5
