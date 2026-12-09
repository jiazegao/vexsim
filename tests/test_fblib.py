"""FBLib in vexsim (PLAN.md section 22, phase 26): the library and its template project,
built and run as they are. FBLib is another repository (github.com/jiazegao/FBLib), so
these run where VEXSIM_FBLIB_DIR names a checkout of it (examples/scripts/fetch_fblib.py
gets the commit they are kept in step with; CI's FBLib job does that), and are skipped
elsewhere."""

from __future__ import annotations

import math
import os
import shutil
from pathlib import Path

import pytest

from vexsim.algorithms.control.trajectory import path_poses
from vexsim.algorithms.localization.base import Pose
from vexsim.app.autons import FBLIB_HEADER, GENERATED, export
from vexsim.app.cppread import read_routine
from vexsim.app.launch import read_configurations
from vexsim.app.routes import FBLIB_MOTIONS, load_route, run_route
from vexsim.app.runspec import (
    RunSpec,
    check,
    log_start,
    program_factory,
    route_defaults,
    simulation_factory,
)
from vexsim.app.runspec import build as build_run
from vexsim.app.sweeps import expand, read_sweeps, run_trial
from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import run_trial as bench_trial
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


def test_it_says_which_settings_it_reads(left):
    """FBLib tells vexsim each setting it reads from its run, with the value its own code has
    for it (simulator::number() and the rest, through vexsim::setting). The app's Settings
    form is made from that: the routine as the selector's own list, each gain and constant
    under its heading with the code's value beside its box."""
    rows = left.settings.rows()
    said = {row["name"]: row for row in rows}
    assert len(said) >= 40
    # the form starts with the routine, then the gains, the exits and localization
    assert list(dict.fromkeys(row["group"] for row in rows)) == [
        "Routine", "Lateral PID", "Angular PID", "Exits", "MCL",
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


# --- the autonomous maker: a route of FBLib's motions (PLAN.md 26.5) ---------------------------

SAMPLE = "routes/left_2_pin.yaml"  # FBLib's own sample of a route made in the maker
# Every motion FBLib has, a pause of each kind, and two of the template's functions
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
    with in_cache():
        return run_route(FBLIB / SAMPLE, log=None)


def test_its_sample_route_runs_step_by_step(sample):
    checked = load_route(FBLIB / SAMPLE)
    assert checked.ok and not checked.issues, checked.issues
    route = checked.route
    assert route.library == "fblib" and len(route.steps) == 12
    assert route.steps[-1].kind == "move_through" and route.steps[-1].points == [(40, 29), (38, 38)]
    assert sample["error"] is None and sample["started"] and sample["finished"]
    steps = sample["steps"]
    # every step ended, in order, well inside the autonomous period
    ends = [step["ended_s"] for step in steps]
    assert None not in ends and ends == sorted(ends) and 4 < ends[-1] < 13
    # FBLib says how each of its motions ended; a function or a pause has no such word
    for step in steps:
        if step["kind"] in FBLIB_MOTIONS:
            assert step["result"] in ("settled", "stopped", "timeout", "stalled", "passed"), step
            assert step["timed_out"] == (step["result"] == "timeout")
        else:
            assert step["result"] is None and step["timed_out"] is None
    # the route starts MCL (robot::startLocalizationHere), so FBLib's pose is by the truth
    # when it ends (mid-route it is up to 5 in off for a moment, as in the template's routes)
    last, thought = steps[-1]["pose"], steps[-1]["lemlib"]
    assert math.hypot(last[0] - thought[0], last[1] - thought[1]) < 3
    apart = [math.dist(step["pose"][:2], step["lemlib"][:2]) for step in steps]
    assert max(apart) < 12, apart
    # it scores on the alliance base at (47, 23.5), and ends where its path does, (38, 38)
    base = steps[9]["pose"]
    assert steps[9]["kind"] == "move_to_point" and math.hypot(base[0] - 47, base[1] - 23.5) < 3
    assert steps[-1]["kind"] == "move_through" and math.hypot(last[0] - 38, last[1] - 38) < 3
    assert len(sample["path"]) > 200 and sample["path"][0][1:3] == [57.0, 6.75]


def test_fblibs_own_dry_run_is_the_routes_plan(sample):
    """FBLib previews a routine on its selector's screen by running it against an ideal
    drive, in no time (Chassis::setDryRun). The maker has that of a route as its plan."""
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
    assert abs(by[9]["pose"][2] - 240) < 2.05  # turn_to_heading 240, within its tolerance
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


def test_a_route_exports_as_a_routine_its_selector_runs(tmp_path, in_cache, sample):
    """A route with each of FBLib's motions, exported into a copy of FBLib: the project
    builds with it, its selector lists it under the route's name, and run from there it makes
    the route's motions, each ending where the route's run ended it (with ideal sensors: the
    selector previews the routine it has selected, which makes the two runs start autonomous
    at different moments, and noisy sensors differ from one moment to another)."""
    project = tmp_path / "FBLib"
    skip = shutil.ignore_patterns(".git", "bin", ".d", "firmware", "tests", "build")
    shutil.copytree(FBLIB, project, ignore=skip)
    route = project / "routes" / "every.yaml"
    route.write_text(EVERY)
    # as FBLib has it, nothing is exported: its selector has its own two routines
    assert "registerAuton" not in (project / GENERATED).read_text()
    with in_cache():
        ran = run_route(route, noise="ideal", log=None)
        assert ran["error"] is None and ran["finished"], ran["error"]
        moved = [step for step in ran["steps"] if step["result"] is not None]
        assert [step["kind"] for step in moved] == [
            "move_to_point", "turn_to_point", "move_to_point", "turn_to_heading",
            "move_distance", "swing_to_heading", "move_arc", "move_boomerang",
        ]  # fmt: skip
        # (the boomerang went on at once: the claw closed while it ran, and the last step
        # waited for it)
        assert ran["steps"][11]["ended_s"] < ran["steps"][9]["ended_s"]
        assert ran["steps"][12]["ended_s"] == ran["steps"][9]["ended_s"]
        assert ran["plan"]["error"] is None and len(ran["plan"]["path"]) > 40

        done = export(project)
        assert [(r.name, r.route) for r in done.routines] == [
            ("every_motion", "routes/every.yaml"), ("left_2_pin", SAMPLE),
        ]  # fmt: skip
        assert [(f.path, f.state) for f in done.files] == [
            (GENERATED, "changed"), (FBLIB_HEADER, "changed"),
        ]  # fmt: skip
        assert done.notes == [] and done.left_out == []  # the template registers them itself
        source = (project / GENERATED).read_text()
        assert "::robot::chassis.moveArc(47, 23.5, 20, 2000);" in source
        assert "::robot::chassis.moveBoomerang(38, 38, 0, 2500, {.lead = 0.4}, true);" in source
        assert 'selector.registerAuton("Every motion", every_motion);' in source

        given = route_defaults(str(route))
        spec = RunSpec(
            robot=given["robot"], program=given["program"], field=given["field"],
            start=given["start"], seed=0, noise="ideal", env={"FBLIB_AUTON": "Every motion"},
        )  # fmt: skip
        prepared = check(spec)
        make_program, mode = program_factory(prepared, build_run(prepared, log=None))
        sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
        try:
            assert run_to_the_end(sim, 40)
        finally:
            sim.close()
        assert not export(project).changes  # exporting the same routes again changes nothing
    rows = sim.motions.rows()
    assert [row["name"] for row in rows] == EVERY_MOTIONS
    for row, step in zip(rows, moved, strict=True):
        assert row["result"] == step["result"], (row["name"], row["result"], step["result"])
        x, y = row["pose"][:2]
        assert math.hypot(x - step["pose"][0], y - step["pose"][1]) < 0.25, row["name"]
        assert row["ended_s"] == pytest.approx(step["ended_s"], abs=0.05)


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
    "::robot::chassis.moveThrough({{24, -28}, {0, -44}}, 5000, {.bBar = 4, .maxSpeed = 90, "
    ".targetTolerance = 2});"
)


def test_fblib_makes_a_steps_path_where_the_robot_is_and_follows_it(tmp_path, in_cache):
    """A route's move_through step names the points its path goes through. FBLib makes the
    path when the motion starts, from where the robot is then (Chassis::moveThrough), and
    follows it with RAMSETE: the route's run, FBLib's dry run of it (the plan) and the
    exported routine all make that one call. The path is the curve the maker draws
    (trajectory.path_poses, which FBLib's own tests hold its pathThrough to)."""
    project = tmp_path / "FBLib"
    skip = shutil.ignore_patterns(".git", "bin", ".d", "firmware", "tests", "build")
    shutil.copytree(FBLIB, project, ignore=skip)
    route = project / "routes" / "a_path.yaml"
    route.write_text(A_PATH)
    checked = load_route(route)
    assert checked.ok and not checked.issues, checked.issues
    # the curve from the start, facing 270 (-x), through the points
    poses = path_poses(48.0, -40.0, math.radians(90 - 270), [(24.0, -28.0), (0.0, -44.0)])
    end_heading = (90 - math.degrees(poses[-1][2])) % 360
    assert poses[-1][:2] == pytest.approx((0.0, -44.0))
    assert end_heading == pytest.approx(236.31, abs=0.01)

    def off_the_path(x: float, y: float) -> float:
        return min(math.hypot(x - px, y - py) for px, py, _ in poses)

    with in_cache():
        ran = run_route(route, noise="ideal", log=None)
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

        done = export(project)
        assert ("a_path", "routes/a_path.yaml") in [(r.name, r.route) for r in done.routines]
        source = (project / GENERATED).read_text()
        assert "    " + PATH_CALL in source.splitlines()
        assert "std::vector" not in source  # (no poses written out: the points are the call's)

        given = route_defaults(str(route))
        spec = RunSpec(
            robot=given["robot"], program=given["program"], field=given["field"],
            start=given["start"], seed=0, noise="ideal", env={"FBLIB_AUTON": "A path"},
        )  # fmt: skip
        prepared = check(spec)
        make_program, mode = program_factory(prepared, build_run(prepared, log=None))
        sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
        try:
            assert run_to_the_end(sim, 40)
        finally:
            sim.close()
    rows = sim.motions.rows()
    assert [row["name"] for row in rows] == ["moveThrough", "turnToHeading"]
    # FBLib aims at the path's last pose, the way the path goes there: made on the robot,
    # from the pose the routine set, it is the curve above
    target = rows[0]["target"]
    assert (target["x"], target["y"]) == pytest.approx((0.0, -44.0), abs=0.01)
    assert target["theta"] == pytest.approx(236.31, abs=0.05)
    assert (target["tolerance_in"], target["tolerance_deg"]) == (2.0, 2.0)
    # and the routine drives as the route did: both settle on the path's end
    assert rows[0]["result"] == "settled" and rows[0]["error_in"] < 4
    x, y = rows[0]["pose"][:2]
    assert math.hypot(x - step["pose"][0], y - step["pose"][1]) < 2


def test_the_route_commands_show_fblibs_plan_and_what_an_export_writes(in_cache, capsys, sample):
    with in_cache():
        assert main(["route", "check", str(FBLIB / SAMPLE)]) == 0
        said = capsys.readouterr().out
        assert "Left 2 pin" in said and "no problems" in said
        assert "move_to_point (35, 14) forwards false" in said
        assert main(["route", "run", str(FBLIB / SAMPLE)]) == 0
        said = capsys.readouterr().out
        assert "FBLib (x, y, θ)" in said and "FBLib's plan" in said and "LemLib" not in said
        assert "FBLib's plan is its own dry run of the steps, on an ideal drive" in said
        assert main(["route", "export", str(FBLIB), "--dry-run"]) == 0
        said = capsys.readouterr().out
        assert "left_2_pin()  from routes/left_2_pin.yaml" in said
        assert f"{GENERATED}: changed" in said and f"{FBLIB_HEADER}: changed" in said
    # (a dry run: FBLib's folder is as it was, with no route exported for its selector)
    assert "registerAuton" not in (FBLIB / GENERATED).read_text()


def test_the_app_runs_its_sample_route_live(executable, in_cache, monkeypatch, tmp_path):
    """A route of FBLib's motions run from the app (the run bar's Routes, the maker's Watch,
    Restart): built with FBLib's runner, as `vexsim run --route` builds it, and run to its
    end, each step reported as it ends."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN, Messages
    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "runs"))  # not FBLib's .vexsim
    given = route_defaults(SAMPLE, FBLIB)
    spec = {"robot": given["robot"], "route": SAMPLE, "field": given["field"]}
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
        assert job["params"]["route_library"] == "fblib" and job["title"].endswith("for a route")
        with client.websocket_connect(f"/api/sessions/{session}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})

            def ended(m: dict) -> bool:
                assert m["type"] != "error", m["message"]  # (its build failed, say)
                steps = m.get("steps", []) if m["type"] == "motions" else []
                return len(steps) == 12 and all(s["ended_s"] is not None for s in steps)

            motions = messages.until(ended, 600)
        assert motions["route"] and motions["steps"][-1]["label"].startswith("move_through")
        client.delete(f"/api/sessions/{session}")


# --- FBLib routines in C++, the routine's file their only copy (PLAN.md section 25) ------------

# Every params struct of FBLib's motions: each field's type and default, in declared order
STRUCTS = {
    "MoveDistanceParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("earlyExitRange", "float", 0.0),
    ],
    "MoveToPointParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("earlyExitRange", "float", 0.0),
        ("lead", "float", 0.0),
    ],
    "TurntoHeadingParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0),
    ],
    "TurnToPointParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0), ("offset", "float", 0.0),
    ],
    "SwingParams": [
        ("direction", "TurnDirection", "SHORTEST"), ("maxSpeed", "float", 127.0),
        ("minSpeed", "float", 0.0), ("targetTolerance", "float", 2.0),
    ],
    "ArcParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("lead", "float", 0.0),
    ],
    "BoomerangParams": [
        ("forwards", "bool", True), ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("headingTolerance", "float", 2.0),
        ("lead", "float", 0.5), ("leadDecay", "float", 0.0),
    ],
    "RAMSETEParams": [
        ("bBar", "float", 2.0), ("b", "float", 0.0), ("zeta", "float", 0.7),
        ("maxSpeed", "float", 127.0), ("minSpeed", "float", 0.0),
        ("targetTolerance", "float", 1.0), ("headingTolerance", "float", 2.0),
        ("lookaheadDist", "float", 2.0), ("useVelocityProfile", "bool", True),
        ("maxAccel", "float", 100.0), ("settlePush", "float", 100.0),
        ("approachDist", "float", 12.0),
    ],
    "PathParams": [("endHeading", "float", None), ("spacing", "float", 0.5)],
}  # fmt: skip
AUTONS = "src/robot/autons.cpp"


def test_its_api_is_read_from_its_own_headers():
    """Every one of FBLib's motions, with every field of its params structs, as FBLib
    declares them: the maker's forms come from these."""
    api = read_api(FBLIB)
    assert list(api.methods) == [
        "moveDistance", "moveToPoint", "turnToHeading", "turnToPoint", "moveArc",
        "moveBoomerang", "moveRAMSETE", "moveThrough", "swingToHeading", "runMotion",
        "backOffFromWall",
    ]  # fmt: skip
    assert api.methods["runMotion"].code_only  # (a std::unique_ptr: only code can give one)
    shapes = {name: m.shape for name, m in api.methods.items()}
    assert shapes["moveToPoint"] == "point" and shapes["moveThrough"] == "path"
    assert shapes["moveRAMSETE"] == "poses" and shapes["moveArc"] == "arc_to"
    for name, fields in STRUCTS.items():
        assert [(f.name, f.type, f.default) for f in api.structs[name].fields] == fields, name
    hidden = {(s.name, f.name) for s in api.structs.values() for f in s.fields if f.hidden}
    assert hidden == {("MoveToPointParams", "lead"), ("ArcParams", "lead"), ("RAMSETEParams", "b")}
    assert api.pause and api.registration  # wait() and FBLIB_AUTON
    assert list(api.method_fields("moveThrough"))[-2:] == ["endHeading", "spacing"]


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
    assert [f.name for f in fields][-2:] == ["settle", "offset"]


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
    assert {"moveTo", "turnTo", "turnToHeading", "setLift", "openClaw", "wait"} <= calls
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


@pytest.fixture(scope="module")
def converted(tmp_path_factory, executable, in_cache) -> tuple[Path, dict, dict]:
    """FBLib's sample route converted into a copy of the template, and both run."""
    from vexsim.app.autons import convert
    from vexsim.app.routes import run_routine

    project = tmp_path_factory.mktemp("convert") / "FBLib"
    skip = shutil.ignore_patterns(".git", "bin", ".d", "firmware", "tests", "build")
    shutil.copytree(FBLIB, project, ignore=skip)
    with in_cache():
        route = run_route(project / SAMPLE, noise="ideal", log=None)
        done = convert(project / SAMPLE)
        assert done.name == "left2Pin" and done.file.path == AUTONS
        made = run_routine(project, "Left 2 pin", noise="ideal")
    return project, route, made


def test_a_route_converts_into_a_routine_that_drives_as_it_did(converted):
    """vexsim route convert: the route appended to the auton file as a routine registered
    under its name, each step FBLib's own call. Run by name, each step ends within 0.25 in of
    where the route's run ended it, and FBLib's dry run settles on every target."""
    project, route, made = converted
    text = (project / AUTONS).read_bytes().decode("utf-8")
    assert 'FBLIB_AUTON("Left 2 pin", left2Pin);' in text
    assert "    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500);" in text
    assert (project / SAMPLE).is_file()  # (left for the team to delete)
    assert made["error"] is None and made["finished"] and route["finished"]
    assert len(made["steps"]) == len(route["steps"]) == 12
    for theirs, ours in zip(route["steps"], made["steps"], strict=True):
        assert math.dist(theirs["pose"][:2], ours["pose"][:2]) < 0.25, (theirs, ours)
        assert ours["result"] == theirs["result"]
    planned = [s["result"] for s in made["plan"]["steps"] if s["result"] is not None]
    assert planned == ["settled"] * 6


def test_the_routine_commands_work_on_its_folder(converted, in_cache, capsys, monkeypatch):
    project, _, _ = converted
    monkeypatch.chdir(project)
    with in_cache():
        assert main(["routines", "."]) == 0
        said = capsys.readouterr().out
        assert "Left 5 pin AWP" in said and "robot::left5pinAWP() in src/robot/autons.cpp" in said
        assert "Left 2 pin" in said and "starts at --start=57,6.75,0" in said
        assert main(["route", "check", ".", "left2Pin"]) == 0
        said = capsys.readouterr().out
        assert "12 step(s)" in said and "moveThrough (40, 29), (38, 38)" not in said
        assert main(["route", "run", ".", "Left 2 pin", "--noise", "ideal"]) == 0
        said = capsys.readouterr().out
        assert "FBLib's plan" in said and "moveThrough" in said
        out = Path("motions.json").resolve()
        args = ["run", "sim/robot.yaml", "--program", ".", "--field", "sim/field.yaml"]
        args += [
            "--routine",
            "Left 2 pin",
            "--start",
            "57,6.75,0",
            "--headless",
            "--motions",
            str(out),
        ]
        assert main(args) == 0
    import json

    rows = json.loads(out.read_text())["motions"]
    assert [row["name"] for row in rows] == [
        "moveToPoint", "turnToPoint", "moveToPoint", "turnToHeading", "moveToPoint", "moveThrough",
    ]  # fmt: skip
