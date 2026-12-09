"""Team 1239E's six-bar program on FBLib (FBLib's six-bar branch), ported: the program builds as
the branch has it with its marked edits, the robot it runs on is the six-bar's, the routines
run and are picked as the LemLib port's are, FBLib reports its pose, MCL's seed and log are the
run's, and its log reads, scores and replays (examples/pros_projects/1239e_six_bar_fblib)."""

import math
import re

import pytest

from tests.conftest import ROOT
from vexsim.algorithms.localization.base import Pose
from vexsim.bridge.program import CppProgram
from vexsim.config import load_field, load_robot
from vexsim.mcllog import MclLog
from vexsim.mclstats import stats as mcl_stats
from vexsim.runtime.simulation import Simulation

PROJECT = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
LEMLIB_PORT = ROOT / "examples" / "pros_projects" / "1239e_six_bar"
PROGRAM = "examples/pros_projects/1239e_six_bar_fblib"
SAVED = "1239E six-bar on FBLib"  # its saved runs' names begin so
ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar.yaml"
# The robot and field as the team's logs show them: the runs here use them, as that field's
# pins and cups follow the routine
AS_LOGGED = ROOT / "examples" / "robots" / "1239e_six_bar_as_logged.yaml"
FIELD_AS_LOGGED = ROOT / "examples" / "fields" / "1239e_six_bar_as_logged.yaml"
CONFIGS = PROJECT / "include" / "custom" / "configs.hpp"
AUTON_SELECTOR = "include/custom/auton_selector.hpp"
SKILLS_ONLY = 20  # the lift's second motor: plugged in for skills only
LEFT_START = (62, 6.5, 0)  # where the team's logs put the robot for the left routines


def _ints(text: str) -> list[int]:
    return [int(v) for v in re.findall(r"-?\d+", text)]


def test_the_edits_are_marked():
    """Every place the simulator reaches into the program is marked, in the files the README
    lists: four of the program's own files and four of FBLib's (its pose, MCL's seed, the
    selector's first preview), each under #ifdef VEXSIM but the clock, which the robot has too."""
    marked = {}
    for path in sorted((PROJECT / "src").rglob("*")) + sorted((PROJECT / "include").rglob("*")):
        if path.suffix in (".cpp", ".hpp", ".h", ".c") and path.is_file():
            text = path.read_text(encoding="utf-8", errors="replace")
            if "vexsim" in text:
                marked[path.relative_to(PROJECT).as_posix()] = text
    assert set(marked) == {
        "include/custom/Tracking_Util.hpp", "src/custom/auton_selector.cpp",
        "src/custom/util_funcs.cpp", "src/main.cpp", "src/FBLib/Chassis.cpp",
        "src/FBLib/Tracking/MCL_Tracking.cpp", "include/FBLib/Auton_Selector/GUI.hpp",
        "src/FBLib/Auton_Selector/GUI.cpp",
    }  # fmt: skip
    for name, text in marked.items():
        if name != "include/custom/Tracking_Util.hpp":
            assert "#ifdef VEXSIM" in text and "// vexsim:" in text, name
    assert "pros::micros()" in marked["include/custom/Tracking_Util.hpp"]
    assert "std::chrono::high_resolution_clock" not in marked["include/custom/Tracking_Util.hpp"]
    # nothing of the PROS SDK, which vexsim supplies
    for sdk in ("include/api.h", "include/pros", "include/liblvgl", "firmware"):
        assert not (PROJECT / sdk).exists(), sdk


def test_the_robot_has_every_device_the_code_uses():
    """The program's ports are the six-bar's, as the LemLib port's are: its robot file fits."""
    text = CONFIGS.read_text()
    groups = dict(re.findall(r"pros::MotorGroup (\w+)\(\{([^}]*)\}", text))
    motors = [int(p) for p in re.findall(r"pros::Motor \w+\((-?\d+)", text)]
    robot = load_robot(ROBOT)
    gearing = robot.drivetrain.gearing
    assert list(gearing["left"].motors) == _ints(groups["leftMotors"]) == [-15, -14, -13]
    assert list(gearing["right"].motors) == _ints(groups["rightMotors"]) == [8, 7, 10]
    assert _ints(groups["liftMotors"]) == [-19, SKILLS_ONLY]
    singles = sorted(m for m in motors if abs(m) != SKILLS_ONLY)
    in_config = sorted(p for m in robot.mechanisms.values() for p in m.motors)
    assert singles == in_config == sorted([-19, 17, 18, -16])
    sensors = {s.port: s for s in robot.sensors}
    (imu,) = (int(p) for p in re.findall(r"FBLIB::ScaledIMU imu\((\d+), 360\.0, 354\.343\)", text))
    assert sensors[imu].type == "imu" and sensors[imu].scale_error == pytest.approx(-0.015714)
    (rotation,) = (int(p) for p in re.findall(r"pros::Rotation \w+\((-?\d+)\)", text))
    assert sensors[abs(rotation)].type == "rotation" and sensors[abs(rotation)].reversed
    distance = [int(p) for p in re.findall(r"pros::Distance \w+\((\d+)\)", text)]
    assert sorted(p for p, s in sensors.items() if s.type == "distance") == sorted(distance)
    # the same ports as the LemLib port's configs.hpp (the team's), line for line
    lemlib = (LEMLIB_PORT / "include" / "custom" / "configs.hpp").read_text()
    for pattern in (r"pros::MotorGroup \w+\(\{[^}]*\}", r"pros::Motor \w+\(-?\d+",
                    r"pros::Distance \w+\(\d+\)", r"pros::Rotation \w+\(-?\d+\)"):  # fmt: skip
        assert re.findall(pattern, text) == re.findall(pattern, lemlib), pattern


def test_the_robot_is_where_the_code_says():
    """FBLib's drivetrain and tracking wheel, and the one list of sensor mounts its MCL and RCL
    share (inches forward and left, radians counter-clockwise), in DISTANCE_COLLECTION's order."""
    text = CONFIGS.read_text()
    track, wheel_in, rpm = re.search(
        r"FBLIB::Drivetrain drivetrain\([^,]+,\s*[^,]+,\s*([\d.]+),\s*([\d.]+),\s*(\d+)", text
    ).groups()
    robot = load_robot(ROBOT)
    wheels = robot.drivetrain.wheels
    assert {w.diameter_in for w in wheels} == {float(wheel_in)}
    assert {w.type for w in wheels} == {"omni"}  # its horizontal drift 2, LemLib's for omnis
    left, right = (w.pos_in[1] for w in wheels if w.name in ("lm", "rm"))
    assert left - right == pytest.approx(float(track))
    assert robot.drivetrain.gearing["left"].wheel_free_rpm == float(rpm)
    pod = re.search(r"FBLIB::TrackingWheel vertPod\(vertRotation, ([\d.]+), ([-\d.]+)\)", text)
    tracking = next(s for s in robot.sensors if s.type == "rotation").tracking_wheel
    assert tracking.diameter_in == float(pod[1]) and tracking.pos_in[1] == float(pod[2])

    names = re.search(r"DISTANCE_COLLECTION = \{([^}]*)\}", text)[1].split(",")
    ports = [int(re.search(rf"pros::Distance {n.strip(' &')}\((\d+)\)", text)[1]) for n in names]
    table = re.search(r"\.sensorMounts = \{\{(.*?)\}\},", text, re.S)[1]
    mounts = re.findall(r"\{\s*([-\d.]+)f?,\s*([-\d.]+)f?,\s*([^}]+?)\s*\}", table)
    assert len(mounts) == len(ports) == 6
    sensors = {s.port: s for s in robot.sensors}
    for port, (forward, leftward, theta) in zip(ports, mounts, strict=True):
        angle = eval(theta.replace("std::numbers::pi", "math.pi"), {"math": math})  # noqa: S307
        sensor = sensors[port]
        assert sensor.pos_in == pytest.approx((float(forward), float(leftward)), abs=1e-6), port
        turn = (sensor.heading_deg - math.degrees(angle) + 180.0) % 360.0 - 180.0
        assert turn == pytest.approx(0.0, abs=1e-9), port


def test_the_routines_and_where_they_start():
    """vexsim reads the routines and their FBLib poses (setPose({x, y, FBLIB::vexToStdRad(theta)}),
    in leftGeneralStart() for the five-pin ones); the selector names them as the LemLib port's
    does; each saved run starts where the team's logs put the robot."""
    from vexsim.app.launch import read_configurations
    from vexsim.bridge.routines import find_routines

    found = find_routines(PROJECT)
    names = {r.name for r in found.routines}
    assert {"left5pin", "left4pinElims", "right5pinAWP", "soloAWP", "skills", "testPid"} <= names
    assert found.named("left5pin").start_pose() == pytest.approx((57, 6.75, 0))
    assert found.named("right5pin").start_pose() == pytest.approx((6.75, 57, 90))
    assert found.named("skills").start_pose() == pytest.approx((57, 6.75, 0))
    assert found.named("testPid").start_pose() == pytest.approx((0, 0, 90))
    entries, lemlib = (
        dict(re.findall(r'\{"([^"]+)",\s*(\w+)\}', (port / AUTON_SELECTOR).read_text()))
        for port in (PROJECT, LEMLIB_PORT)
    )
    assert len(entries) == 10 and entries == lemlib
    saved = {c.name: c for c in read_configurations(ROOT) if c.program == PROGRAM}
    assert set(saved) == {
        f"{SAVED}{kind}" for kind in (
            ": L_5P", ", sensors as logged: L_5P", ": R_5P", ": L_4P_E", ": Skills", ": driver",
            ": replay an MCL log",
        )
    }  # fmt: skip
    for configuration in saved.values():
        if configuration.routine is not None:
            # 5 in nearer the wall than the routines' nominal pose, facing as the routine says
            x, y, heading = found.named(configuration.routine).start_pose()
            start = configuration.start
            assert start[2] == pytest.approx(heading), configuration.name
            assert math.dist(start[:2], (x, y)) == pytest.approx(5.0, abs=0.1), configuration.name
    replay = saved[f"{SAVED}: replay an MCL log"]
    assert replay.mode == "match" and replay.follow.curve == (15, 20, 1.05)  # the throttle curve
    assert replay.env == {"VEXSIM_AUTON": "startMcl", "VEXSIM_BRAKE": "hold"}


def test_the_sweeps_run_every_routine_both_ways_and_beside_lemlib():
    from vexsim.app.launch import read_configurations
    from vexsim.app.sweeps import expand, read_sweeps

    configurations = read_configurations(ROOT)
    sweeps = {s.name: s for s in read_sweeps(ROOT)}
    trials = expand(sweeps["1239E six-bar on FBLib: RCL + MCL vs odometry"], configurations)
    assert len(trials) == 4 * 2 * 6
    assert {t.spec.routine for t in trials} == {"left5pin", "right5pin", "left4pinElims", "skills"}
    assert {t.spec.program for t in trials} == {PROGRAM}
    assert {t.variation["VEXSIM_TRACKING"] for t in trials} == {"rcl+mcl", "odom"}
    trials = expand(sweeps["1239E six-bar: on FBLib vs on LemLib"], configurations)
    assert len(trials) == 2 * 6 and {t.spec.routine for t in trials} == {"left5pin"}
    assert {t.spec.program for t in trials} == {PROGRAM, "examples/pros_projects/1239e_six_bar"}


# --- runs ------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def port_exe(build):
    result = build(PROJECT)  # no LemLib: FBLib is the project's own source
    assert not any("lemlib" in note.lower() for note in result.notes)
    return str(result.executable)


def _run(executable, env, start=LEFT_START, *, seconds=None, seed=1, mode="autonomous"):
    program = CppProgram(executable, env=env)
    sim = Simulation(load_robot(AS_LOGGED), program=program, field=load_field(FIELD_AS_LOGGED),
                     seed=seed, start=Pose(*start), echo=None)  # fmt: skip
    try:
        sim.start(mode)
        if seconds is None:
            assert sim.run_until_finished(30.0)
        else:
            sim.run_for(seconds)
    finally:
        sim.close()
    return sim


@pytest.fixture(scope="module")
def left(port_exe, tmp_path_factory):
    """L_5P with a card in: the team's MCL log goes to it, as on the robot."""
    card = tmp_path_factory.mktemp("card")
    return _run(port_exe, {"VEXSIM_AUTON": "L_5P", "VEXSIM_SD_DIR": str(card)}), card


def test_routines_are_picked_by_name(port_exe):
    """VEXSIM_AUTON names a routine as the selector does, or Skills for its Match/Skills
    button, and it runs as if an alliance color had been picked (FBLib's selector runs nothing
    in Match mode until one is); a name it doesn't know runs the selected one, L_5P."""
    start = "start the simulated robot with --start="
    left = f"startMcl: pose (57, 6.75, 90); {start}57,6.75,0"
    picks = {
        "R_5P": [f"startMcl: pose (6.75, 57, 0); {start}6.75,57,90"],
        "Skills": [left],
        "LEFT 99": ['VEXSIM_AUTON: no routine named "LEFT 99"', left],
    }
    for name, said in picks.items():
        sim = _run(port_exe, {"VEXSIM_AUTON": name}, seconds=2.5)
        for line in said:
            assert any(line in printed for printed in sim.console), (name, line)


def test_left_5_pin_runs_and_fblib_localizes(left):
    """L_5P runs to the end of autonomous; FBLib's pose is the estimate vexsim measures, and
    with its MCL it stays near the truth on the robot as logged; the lift and claw move as the
    code says, and the field loses the pins the routine took and gains the base it scored."""
    sim, _ = left
    rows = [r for r in sim.recorder.rows if r[1] == "autonomous"]
    assert 14 < rows[-1][0] - rows[0][0] < 16
    period = sim.motions.autonomous.row()
    assert 14.0 < period["seconds"] < 15.2 and period["perimeter_clear"]
    assert sim.reported_pose is not None
    error = sim.recorder.pose_error("autonomous")
    assert error.mean_in < 2.5 and error.final_in < 3.0 and error.max_deg < 8.0
    console = "\n".join(sim.console)
    for port in (15, 8):
        assert f"port {port}: a 5.5W motor, which is green (200 rpm) only" in console
    assert f"port {SKILLS_ONLY}: the code uses a motor here" in console
    assert "startMcl: pose (57, 6.75, 90)" in console
    columns = sim.recorder.columns
    lift = [r[columns.index("lift_deg")] for r in rows]
    claw = [r[columns.index("claw_deg")] for r in rows]
    # the opening raises it toward FOURTH_STACK for 0.75 s (the 12/7 routes), then the stacks'
    # heights hold it at their LIFT_HEIGHTS (7 motor degrees a lift degree), below the hard stop
    assert 300 < max(lift) < 4850 / 7
    for height in (1500, 2124):  # FIRST_STACK, SECOND_STACK
        assert any(abs(v - height / 7) < 5 for v in lift), height
    assert min(claw) == pytest.approx(-13, abs=0.5)  # closed against its stop
    there = sim.arena.obstacles
    on = {name for name, shape in sim.arena.changeable.items() if any(o is shape for o in there)}
    assert "scored alliance base 2" in on and "scored alliance base 0" not in on
    assert not {"pin or cup 2", "pin or cup 3"} & on and "pin or cup 0" in on


def test_its_mcl_log_reads_and_scores(left, capsys):
    """The team's MCL log, written after each FBLib MCL update: each sensor's reading,
    confidence, size, velocity and status, the estimate and the filter's numbers, with NaN for
    what FBLib doesn't report (its particles, the odometry step, the set_pose() count, the
    compute time). vexsim reads it, keeping each estimate's own time, and scores it."""
    from vexsim.cli import main

    sim, card = left
    assert sorted(p.name for p in card.iterdir()) == ["DATA.1239e", "mcl_log1.1239e"]
    log = MclLog.read(card / "mcl_log1.1239e")
    updates = log.updates
    assert 400 < len(updates) < 700 and log.duration == pytest.approx(14.7, abs=1.0)
    assert all(len(u.readings) == 6 and len(u.readings[0]) == 8 for u in updates)
    assert not any(u.particles for u in updates) and not log.stale_pose
    last = updates[-1]
    assert math.isnan(last.stat("d_vert")) and math.isnan(last.stat("compute_ms"))
    assert int(last.stat("pins_off")) == 0b1100 and int(last.stat("bases_scored")) == 0b100
    assert {round(u.stat("sync"), 3) for u in updates} <= {0.35, 0.173}
    reported = sim.reported_pose  # its estimate is the one vexsim measured against the truth
    assert math.hypot(last.estimate[0] - reported.x, last.estimate[1] - reported.y) < 3
    pooled = mcl_stats([log])["pooled"]
    assert pooled["formats"] == [8] and pooled["filter"]["particles"] == 2048
    assert 1.5 < pooled["filter"]["used_per_update"] < 4.0 and pooled["filter"]["collapses"] == 0
    assert pooled["filter"]["jitter_rms_in"] is None  # (the odometry step isn't in the log)
    assert pooled["sensor"]["sample_period_ms"] == pytest.approx(36, abs=2.5)
    assert main(["mcl-stats", str(card / "mcl_log1.1239e")]) == 0
    assert "used_per_update" in capsys.readouterr().out


def test_a_seed_repeats_a_run_and_tracking_picks_the_localization(port_exe):
    """MCL's random numbers come from the run's seed (VEXSIM_SEED); VEXSIM_TRACKING=odom leaves
    out the RCL reset (so FBLib keeps the routine's 57, 5 in off the robot) and MCL."""
    first = _run(port_exe, {"VEXSIM_AUTON": "L_5P"}, seconds=6.0, seed=2)
    again = _run(port_exe, {"VEXSIM_AUTON": "L_5P"}, seconds=6.0, seed=2)
    other = _run(port_exe, {"VEXSIM_AUTON": "L_5P"}, seconds=6.0, seed=3)
    assert first.recorder.rows == again.recorder.rows
    assert first.recorder.rows != other.recorder.rows
    reset = _run(port_exe, {"VEXSIM_AUTON": "L_5P"}, seconds=2.3)
    odom = _run(port_exe, {"VEXSIM_AUTON": "L_5P", "VEXSIM_TRACKING": "odom"}, seconds=2.3)
    assert reset.reported_pose.x == pytest.approx(62, abs=1.0)  # where the front sensor put it
    assert odom.reported_pose.x == pytest.approx(57, abs=0.3)


def test_a_log_replays_through_its_mcl(port_exe, left, tmp_path):
    """A robot's MCL log (here the one above) followed in driver control, FBLib's MCL started
    where the log starts (the saved run "replay an MCL log"): the simulated robot goes where the
    logged one went, and FBLib localizes along the way, logging again."""
    from vexsim.app.launch import read_configurations
    from vexsim.app.runspec import check, log_start, program_factory, simulation_factory

    _, card = left
    log = card / "mcl_log1.1239e"
    saved = {c.name: c for c in read_configurations(ROOT)}[f"{SAVED}: replay an MCL log"]
    again = tmp_path / "card"
    spec = saved.model_copy(
        update={
            "follow": saved.follow.model_copy(update={"log": str(log)}),
            "start": log_start(log),
            "env": {**saved.env, "VEXSIM_SD_DIR": str(again)},
            "seed": 5,
        }
    )
    prepared = check(spec, ROOT)
    make, mode = program_factory(prepared, port_exe)
    sim = simulation_factory(prepared, make, mode, echo=None)()
    try:
        assert sim.run_until_finished(40)
    finally:
        sim.close()
    follower = sim.input_source
    assert follower.done and sorted(follower.following)[len(follower.following) // 2] < 3
    assert any("startMcl: pose (" in line for line in sim.console)  # VEXSIM_AUTON=startMcl
    error = sim.recorder.pose_error("opcontrol")
    assert error is not None and error.mean_in < 2.5
    replayed = MclLog.read(again / "mcl_log1.1239e")
    assert replayed.duration == pytest.approx(MclLog.read(log).duration, abs=1.5)
    assert replayed.start[:2] == pytest.approx(log_start(log)[:2], abs=1.0)
