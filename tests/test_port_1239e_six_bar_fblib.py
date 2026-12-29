"""Team 1239E's six-bar program on FBLib, from FBLib's six-bar branch with FBLib's support for the
simulator merged in (its pull request #4) and MCL's use of the sensors shown (#6): the program
builds as the branch has it, with no edits of its own; the robot it runs on is the six-bar's as its
CAD has it, on the game's field (V5RC Override); its routines are FBLib's, listed by the selector's
names, run by the selector or by name step by step, and read by the autonomous maker; FBLib reports
its pose and motions and says its settings; MCL says which sensors it used and draws its disabling
obstacles; a benchmark runs FBLib's motion; MCL's seed and log are the run's, and its log reads,
scores and replays (examples/pros_projects/1239e_six_bar_fblib)."""

import math
import re
import statistics

import pytest

from tests.conftest import ROOT
from vexsim.algorithms.localization.base import Pose
from vexsim.bridge import cpu as brain
from vexsim.bridge.program import CppProgram
from vexsim.config import load_field, load_robot
from vexsim.mcllog import MclLog
from vexsim.mclstats import stats as mcl_stats
from vexsim.runtime.simulation import Simulation

PROJECT = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
PROGRAM = "examples/pros_projects/1239e_six_bar_fblib"
SAVED = "1239E six-bar on FBLib"  # its saved runs' names begin so
# The robot as its CAD has it (both lift motors, the lift's red cartridge), on the game's field,
# whose pins, cups and scored bases follow the routine
ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
# The same robot as it plays a match: lift motor 20 unplugged (the team plugs it in for skills)
MATCH_ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar_cad_match.yaml"
FIELD = ROOT / "examples" / "fields" / "v5rc_override.yaml"
TURN = ROOT / "examples" / "scenarios" / "1239e_six_bar_fblib_turn_90.yaml"
CONFIGS = PROJECT / "include" / "custom" / "configs.hpp"
AUTON_SELECTOR = "include/custom/auton_selector.hpp"
FBLIB_DIRS = ("include/FBLib/", "src/FBLib/")  # FBLib's own source, which the project holds
SKILLS_ONLY = 20  # the lift's second motor: plugged in for skills only (the CAD has it)
# The lift's red cartridge, declared blue: the code's motor degrees are 6 times the real ones,
# and 7 of those a lift degree (12:84)
CODE_DEG = 6 * 7
CLOSE_RANGE = 7.5  # FBLIB::MOTION_CLOSE_RANGE: nearer, the team's moveToPoint() is a moveDistance
LEFT_START = (62, 6.5, 0)  # where the team's logs put the robot for the left routines
RIGHT_START = (6.5, 62, 90)


def _ints(text: str) -> list[int]:
    return [int(v) for v in re.findall(r"-?\d+", text)]


def _table(project) -> dict[str, str]:
    """AutonCollection: each selector name and the routine it runs, in the selector's order."""
    return dict(re.findall(r'\{"([^"]+)",\s*(\w+)\}', (project / AUTON_SELECTOR).read_text()))


def _sources() -> dict[str, str]:
    return {
        path.relative_to(PROJECT).as_posix(): path.read_text(encoding="utf-8", errors="replace")
        for folder in ("src", "include")
        for path in sorted((PROJECT / folder).rglob("*"))
        if path.suffix in (".cpp", ".hpp", ".h", ".c") and path.is_file()
    }


def test_it_is_fblibs_branch_with_no_edits_of_its_own():
    """The program reaches the simulator only through FBLib's support (FBLib/Simulator.hpp),
    whose Simulator.cpp holds the project's one #ifdef VEXSIM. The team's files read no VEXSIM_
    variable and test no VEXSIM: each thing the port used to edit in is a setting or a call of
    FBLib's, which is the robot's value, or nothing, on the robot."""
    sources = _sources()
    assert [n for n, text in sources.items() if "#ifdef VEXSIM" in text] == [
        "src/FBLib/Simulator.cpp"
    ]
    team = {n: text for n, text in sources.items() if not n.startswith(FBLIB_DIRS)}
    assert not [n for n, text in team.items() if "VEXSIM" in text or "getenv" in text]
    util = team["src/custom/util_funcs.cpp"]
    for setting, choices in (
        ("tracking", '{"rcl+mcl", "rcl", "mcl", "odom"}, "rcl+mcl"'),  # the robot's first
        ("localize", '{"off", "on", "left", "right"}, "off"'),
        ("brake", '{"coast", "hold", "brake"}, "coast"'),
    ):
        assert f'FBLIB::simulator::choice("{setting}", {choices})' in util, setting
    assert 'setElement("pin or cup "' in util and 'setElement("scored alliance base "' in util
    main = team["src/main.cpp"]
    autonomous = main[main.index("void autonomous() {") :]
    assert autonomous.index("simulator::runBenchmark(chassis)") < autonomous.index("enableLiftPID")
    timer = team["include/custom/Tracking_Util.hpp"]
    assert "pros::micros()" in timer and "#include <chrono>" not in timer
    # how each of the team's helpers moves the robot, for the maker to draw and drag a call
    header = team["include/custom/util_funcs.hpp"].splitlines()
    for hint, declaration in (
        ("// vexsim: point(x, y)", "void moveToPoint("),
        ("// vexsim: turn_to_point(x, y)", "void turnToPoint("),
        ("// vexsim: turn_to_heading(theta)", "void turnToHeading("),
        ("// vexsim: pause(ms)", "void wait("),
        ("// vexsim: drive(inches)", "void moveForward("),
    ):
        at = next(i for i, line in enumerate(header) if line.startswith(declaration))
        assert header[at - 1].strip() == hint, declaration
    # nothing of the PROS SDK, which vexsim supplies
    for sdk in ("include/api.h", "include/pros", "include/liblvgl", "firmware"):
        assert not (PROJECT / sdk).exists(), sdk


def test_the_robot_has_every_device_the_code_uses():
    """The program's ports are the six-bar's: its robot file has every device the code
    declares, the lift's second motor too (plugged in for skills only, and in the CAD)."""
    text = CONFIGS.read_text()
    groups = dict(re.findall(r"pros::MotorGroup (\w+)\(\{([^}]*)\}", text))
    motors = [int(p) for p in re.findall(r"pros::Motor \w+\((-?\d+)", text)]
    robot = load_robot(ROBOT)
    gearing = robot.drivetrain.gearing
    assert list(gearing["left"].motors) == _ints(groups["leftMotors"]) == [-15, -14, -13]
    assert list(gearing["right"].motors) == _ints(groups["rightMotors"]) == [8, 7, 10]
    lift = robot.mechanisms["lift"]
    assert _ints(groups["liftMotors"]) == list(lift.motors) == [-19, SKILLS_ONLY]
    in_config = sorted(p for m in robot.mechanisms.values() for p in m.motors)
    assert sorted(motors) == in_config == sorted([-19, SKILLS_ONLY, 17, 18, -16])
    # the match robot is this one with the lift's second motor unplugged, and nothing else
    match = load_robot(MATCH_ROBOT)
    assert list(match.mechanisms["lift"].motors) == [-19]
    unplugged = robot.model_dump()
    unplugged["mechanisms"]["lift"]["motors"] = (-19,)
    unplugged["unplugged_motors"] = ({"power_w": 11, "drive": False},)
    assert match.model_dump() | {"name": robot.name} == unplugged
    sensors = {s.port: s for s in robot.sensors}
    (imu,) = (int(p) for p in re.findall(r"FBLIB::ScaledIMU imu\((\d+), 360\.0, 354\.343\)", text))
    # (the code has -1.57%; the calibration session of 12/26 measured -1.68%)
    assert sensors[imu].type == "imu"
    assert sensors[imu].scale_error == pytest.approx(354.343 / 360.0 - 1, abs=0.002)
    (rotation,) = (int(p) for p in re.findall(r"pros::Rotation \w+\((-?\d+)\)", text))
    assert sensors[abs(rotation)].type == "rotation" and sensors[abs(rotation)].reversed
    distance = [int(p) for p in re.findall(r"pros::Distance \w+\((\d+)\)", text)]
    assert sorted(p for p, s in sensors.items() if s.type == "distance") == sorted(distance)


def test_the_robot_is_where_the_code_says():
    """FBLib's drivetrain and tracking wheel, and the one list of sensor mounts its MCL and RCL
    share (inches forward and left, radians counter-clockwise), in DISTANCE_COLLECTION's order."""
    text = CONFIGS.read_text()
    track, wheel_in, rpm = re.search(
        r"FBLIB::Drivetrain drivetrain\([^,]+,\s*[^,]+,\s*([\d.]+),\s*([\d.]+),\s*(\d+)", text
    ).groups()
    robot = load_robot(ROBOT)
    wheels = robot.drivetrain.wheels
    (rolls,) = {w.diameter_in for w in wheels}  # as measured, by its weight pressed into the tiles
    assert rolls == pytest.approx(float(wheel_in), rel=0.02)
    assert {w.type for w in wheels} == {"omni"}  # its horizontal drift 2, LemLib's for omnis
    (left,), (right,) = ({w.pos_in[1] for w in wheels if w.name.startswith(side)} for side in "lr")
    assert left - right == pytest.approx(float(track), abs=1e-3)  # (the CAD's 11.4134)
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


def test_its_routines_are_fblibs_by_the_selectors_names():
    """Its FBLib runs a routine by its name, so vexsim lists FBLib's routines, not
    include/custom/auton.hpp's: each of the ten AutonCollection lists, under its name there
    and registered beside its function too (FBLIB_AUTON), and the rest of src/auton.cpp as
    functions a run can pick by their names. Each starts where its setPose puts it, in
    leftGeneralStart() or rightGeneralStart() for most; each saved run where the team's logs
    put the robot."""
    from vexsim.app.launch import read_configurations
    from vexsim.bridge.routines import find_routines

    found = find_routines(PROJECT)
    assert found.fblib
    table = _table(PROJECT)
    assert len(table) == 10  # the selector's
    registered = {r.display: r.name for r in found.routines if r.registered}
    assert registered == table
    others = {r.name for r in found.routines if not r.registered}
    assert {"skills", "soloAWP", "testPid", "leftGeneralStart"} <= others
    assert found.named("L_5P").start_pose() == pytest.approx((57, 6.75, 0))
    assert found.named("R_5P").start_pose() == pytest.approx((6.75, 57, 90))
    assert found.named("skills").start_pose() == pytest.approx((57, 6.75, 0))
    assert found.named("testPid").start_pose() == pytest.approx((0, 0, 90))
    saved = {c.name: c for c in read_configurations(ROOT) if c.program == PROGRAM}
    assert set(saved) == {
        f"{SAVED}: {kind}"
        for kind in ("L_5P", "R_5P", "L_4P_E", "Skills", "driver", "replay an MCL log")
    }
    # the match runs on the robot as it plays a match (lift motor 20 unplugged), Skills on the
    # robot with both, as the team plays it
    robots = {c.name.removeprefix(f"{SAVED}: "): c.robot for c in saved.values()}
    assert robots.pop("Skills") == "examples/robots/1239e_six_bar_cad.yaml"
    assert set(robots.values()) == {"examples/robots/1239e_six_bar_cad_match.yaml"}
    # the match routines picked on the selector, as on the robot (FBLib's motions reported,
    # autonomous() returning as the routine does); skills, which the selector lists under its
    # Match/Skills button and not by a name, run by its name
    picks = {c.name: c.env.get("FBLIB_AUTON") or c.routine for c in saved.values()}
    assert {pick for pick in picks.values() if pick} == {"L_5P", "R_5P", "L_4P_E", "skills"}
    assert saved[f"{SAVED}: Skills"].routine == "skills"
    for configuration in saved.values():
        if picks[configuration.name]:
            # 5 in nearer the wall than the routines' nominal pose, facing as the routine says
            x, y, heading = found.named(picks[configuration.name]).start_pose()
            start = configuration.start
            assert start[2] == pytest.approx(heading), configuration.name
            assert math.dist(start[:2], (x, y)) == pytest.approx(5.0, abs=0.1), configuration.name
    replay = saved[f"{SAVED}: replay an MCL log"]
    assert replay.mode == "driver" and replay.follow.curve == (15, 20, 1.05)  # the throttle curve
    assert replay.env == {"FBLIB_LOCALIZE": "on", "FBLIB_BRAKE": "hold"}


def test_the_sweep_runs_every_routine_both_ways():
    from vexsim.app.launch import read_configurations
    from vexsim.app.sweeps import expand, read_sweeps

    configurations = read_configurations(ROOT)
    sweeps = {s.name: s for s in read_sweeps(ROOT)}

    def pick(spec):  # a routine picked on the selector, or run by its name
        return spec.env.get("FBLIB_AUTON") or spec.routine

    trials = expand(sweeps["1239E six-bar on FBLib: RCL + MCL vs odometry"], configurations)
    assert len(trials) == 4 * 2 * 6
    assert {pick(t.spec) for t in trials} == {"L_5P", "R_5P", "L_4P_E", "skills"}
    assert {t.spec.program for t in trials} == {PROGRAM}
    assert {t.variation["FBLIB_TRACKING"] for t in trials} == {"rcl+mcl", "odom"}
    robots = {pick(t.spec): t.spec.robot for t in trials}  # (each routine's saved run's)
    assert robots.pop("skills") == "examples/robots/1239e_six_bar_cad.yaml"
    assert set(robots.values()) == {"examples/robots/1239e_six_bar_cad_match.yaml"}
    # and the one of MCL's particles, which examples/scripts/mcl_particles.py reads the results of
    trials = expand(sweeps["1239E six-bar on FBLib: MCL particles"], configurations)
    assert {pick(t.spec) for t in trials} == {"skills"} and len({t.seed for t in trials}) == 160
    particles = [t.variation["FBLIB_MCL_PARTICLES"] for t in trials]
    assert {p: particles.count(p) for p in particles} == dict.fromkeys(
        ("256", "512", "1024", "2048"), 160
    )


def test_the_maker_reads_its_routines_moves_and_pauses():
    """The autonomous maker reads L_5P as its editor shows it: its start where
    leftGeneralStart() puts it (read-only there, as the other left routines call it too), each
    of the team's moveToPoint() calls a move to its point (its // vexsim: point(x, y) comment)
    whose numbers a drag rewrites, and each wait() a pause."""
    from vexsim.app.cppread import functions_of, read_routine
    from vexsim.app.routeplan import _after

    read = read_routine(PROJECT, "L_5P")
    assert read.file == "src/auton.cpp" and read.routine.name == "left5pin"
    assert read.routine.registered
    assert read.route.start == pytest.approx((57, 6.75, 90))  # (setPose's heading: VEX's)
    assert read.start_from == "leftGeneralStart" and read.start is None
    steps = read.route.steps
    assert len(steps) == 33 and steps[0].function == "leftGeneralStart"
    functions = {f.name: f for f in read.functions}
    assert functions["moveToPoint"].hint.motion == "point"
    assert functions["moveToPoint"].hint.args == ("x", "y")
    moves = [s for s in steps if s.kind == "call" and s.function == "moveToPoint"]
    targets = [(dict(s.args)["x"], dict(s.args)["y"]) for s in moves]
    assert targets == [(47.5, 23.5), (47.5, 38), (47, 0), (47.5, -23.5)]
    pauses = [s for s in steps if s.kind == "wait"]
    assert len(pauses) == 9 and pauses[0].target == (700,)
    # its turns are drawn too: to the heading, or to face the point, its back to it where the
    # call says so
    assert functions["turnToPoint"].hint.motion == "turn_to_point"
    assert functions["turnToHeading"].hint.motion == "turn_to_heading"
    turns = [s for s in steps if (s.function or "").startswith("turnTo")]
    ends = [_after(step, (47.5, 38.0, 90.0), functions_of(read)) for step in turns]
    assert [round(theta, 1) for _, _, theta in ends] == [0.0, 308.1, 10, 250, 0.0]
    assert {(x, y) for x, y, _ in ends} == {(47.5, 38.0)}


# --- runs ------------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def selector_project(tmp_path_factory):
    from examples.scripts.calibration_guide_pictures import selector_program

    return selector_program(tmp_path_factory.mktemp("selector"))


@pytest.fixture(scope="module")
def port_exe(build, selector_project):
    result = build(selector_project)  # no LemLib: FBLib is the project's own source
    assert not any("lemlib" in note.lower() for note in result.notes)
    return str(result.executable)


def _run(
    executable, env, start=LEFT_START, *, seconds=None, seed=1, mode="autonomous", robot=ROBOT,
    limit_s=None, cpu=None,
):  # fmt: skip
    program = CppProgram(executable, env=env, cpu=cpu)
    sim = Simulation(load_robot(robot), program=program, field=load_field(FIELD), seed=seed,
                     start=Pose(*start), echo=None)  # fmt: skip
    try:
        sim.start(mode, autonomous_limit_s=limit_s)
        if seconds is None:
            assert sim.run_until_finished(30.0)
        else:
            sim.run_for(seconds)
    finally:
        sim.close()
    return sim


@pytest.fixture(scope="module")
def left(port_exe, tmp_path_factory):
    """L_5P picked on the selector, with a card in: the team's MCL log goes to it, as on the
    robot."""
    card = tmp_path_factory.mktemp("card")
    return _run(port_exe, {"FBLIB_AUTON": "L_5P", "VEXSIM_SD_DIR": str(card)}), card


def _moves_to(motion, x: float, y: float) -> bool:
    """Whether ``motion`` is the team's moveToPoint(x, y): FBLib's moveToPoint to the point or,
    when it starts within CLOSE_RANGE of it, FBLib's moveDistance along the heading, to where the
    robot passes nearest the point (util_funcs.cpp's LemlibMoveToPoint)."""
    at = (motion.target.x, motion.target.y)
    if motion.name == "moveToPoint":
        return at == (x, y)
    return motion.name == "moveDistance" and math.dist(at, (x, y)) < CLOSE_RANGE


def test_the_selector_runs_the_routine_a_run_names(port_exe):
    """FBLIB_AUTON names a routine as the selector does, and FBLib's selector runs it as if an
    alliance color had been picked (on a field it runs nothing in Match mode until one is):
    L_5P's first move is to (35, 17), R_5P's to (14, 35). (The opening's drives, by voltage,
    leave this robot more than 7.5 in from both; nearer, as it is without its middle wheels at
    L_5P's, the team's moveToPoint() is FBLib's moveDistance.) A name the selector doesn't have
    runs nothing, and FBLib says which names it has."""
    firsts = {}
    for name, start in (("L_5P", LEFT_START), ("R_5P", RIGHT_START)):
        sim = _run(port_exe, {"FBLIB_AUTON": name}, start, seconds=6.0)
        firsts[name] = sim.motions.motions[0]
    assert _moves_to(firsts["L_5P"], 35, 17) and _moves_to(firsts["R_5P"], 14, 35)
    unknown = _run(port_exe, {"FBLIB_AUTON": "LEFT 99"}, seconds=6.0)
    assert not unknown.motions.motions
    console = "\n".join(unknown.console)
    assert 'the run asks for the routine "LEFT 99", which isn\'t registered' in console
    assert all(f"  {name}" in console for name in _table(PROJECT))


def test_left_5_pin_runs_and_fblib_localizes(left):
    """L_5P runs to the end of autonomous; FBLib reports its pose and each motion with its
    target (the team's own moveToPoint() too, through its Motion::goal()), and with its MCL
    stays near the truth on the robot as its CAD has it; the lift and claw move as the code
    says, and the field loses the pins the routine took and gains the base it scored."""
    sim, _ = left
    rows = [r for r in sim.recorder.rows if r[1] == "autonomous"]
    assert 14 < rows[-1][0] - rows[0][0] < 16
    period = sim.motions.autonomous.row()
    # (by the team's own timeline: 14.92 s until its changes of 12/8, and past the 15 s since)
    assert period["seconds"] == pytest.approx(15.46, abs=0.05) and period["perimeter_clear"]
    assert sim.reported_pose is not None
    motions = sim.motions.motions
    assert len(motions) == 18
    # (a moveToPoint() that starts within 7.5 in of its point is FBLib's moveDistance, as LemLib
    # drove it: util_funcs.cpp)
    names = {m.name for m in motions}
    assert names == {"moveToPoint", "moveDistance", "turnToPoint", "turnToHeading"}
    assert all(m.target.x is not None or m.target.theta is not None for m in motions)
    error = sim.recorder.pose_error("autonomous")
    assert error.mean_in < 2.5 and error.final_in < 3.0 and error.max_deg < 8.0
    console = "\n".join(sim.console)
    for port in (15, 8):
        assert f"port {port}: a 5.5W motor, which is green (200 rpm) only" in console
    # the lift's two motors: red in the CAD, blue in the code; and both in (the CAD has the
    # second, which the team plugs in for skills), so the code finds no port empty
    for port in (19, SKILLS_ONLY):
        assert (
            f"port {port}: the code declares the blue (600 rpm) cartridge, but the robot config "
            "has red (100 rpm)"
        ) in console
    assert "the code uses a motor here" not in console
    columns = sim.recorder.columns
    lift = [r[columns.index("lift_deg")] for r in rows]
    claw = [r[columns.index("claw_deg")] for r in rows]

    def lift_deg(motor_deg: float) -> float:
        """A height of the code's, in lift degrees: with both lift motors in, the code halves
        each (bothLiftMotorsInstalled(), lift_control.cpp)."""
        return motor_deg * 0.5 / CODE_DEG

    # the opening raises it to FOURTH_STACK for 0.75 s (the 12/7 routes), then the stacks'
    # heights hold it at their LIFT_HEIGHTS, below the hard stop (LIFT_MAX_MOTOR_DEG)
    assert max(lift) == pytest.approx(lift_deg(3652), abs=1.0) and max(lift) < 4850 / CODE_DEG
    # FIRST_STACK, SECOND_STACK: each held half a second or more (50 rows, 10 ms apart)
    for height in (1500, 2124):
        assert sum(abs(v - lift_deg(height)) < 0.5 for v in lift) > 50, height
    assert min(claw) == pytest.approx(-13, abs=0.5)  # closed against its stop
    on = set(sim.arena.changeable) - set(sim.arena.off_field())
    assert "scored alliance base 2" in on and "scored alliance base 0" not in on
    assert not {"pin or cup 2", "pin or cup 3"} & on and "pin or cup 0" in on


def test_on_the_match_robot_the_lift_keeps_its_heights_whole(port_exe):
    """On the robot as it plays a match (lift motor 20 unplugged), the code finds port 20 empty,
    so bothLiftMotorsInstalled() is false and L_5P holds the stacks' heights whole, where the
    robot with both motors holds them halved (above). It runs to the end of autonomous."""
    sim = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, robot=MATCH_ROBOT)
    console = "\n".join(sim.console)
    assert f"port {SKILLS_ONLY}: the code uses a motor here" in console
    period = sim.motions.autonomous.row()
    assert period["seconds"] == pytest.approx(15.46, abs=0.05) and len(sim.motions.motions) == 18
    rows = [r for r in sim.recorder.rows if r[1] == "autonomous"]
    lift = [r[sim.recorder.columns.index("lift_deg")] for r in rows]
    for height in (1500, 2124):  # FIRST_STACK, SECOND_STACK, each held half a second or more
        assert sum(abs(v - height / CODE_DEG) < 0.5 for v in lift) > 50, height
    assert sim.recorder.pose_error("autonomous").mean_in < 2.5


def test_its_mcl_says_which_sensors_it_used_and_draws_its_obstacles(port_exe):
    """On each update FBLib's MCL says which of the six-bar's distance sensors it used, and in a
    word why it left each other one out (vexsim::sensor_use: the app draws those beams faint,
    and its readings say why), and it draws the disabling obstacles the routine sets in red, in
    the drawing layer mcl_obstacles: L_5P's setMclObstacles(&leftAutonObstacles), seven lines
    (FBLib's pull requests #5 and #6). A beam that crosses them is left out as "obstacle"."""
    program = CppProgram(port_exe, env={"FBLIB_AUTON": "L_5P"})
    sim = Simulation(load_robot(ROBOT), program=program, field=load_field(FIELD), seed=1,
                     start=Pose(*LEFT_START), echo=None)  # fmt: skip
    words = set()
    try:
        sim.start("autonomous")
        for _ in range(40):  # 10 s, a look every quarter of a second
            sim.run_for(0.25)
            if sim.sensor_use:
                assert set(sim.sensor_use) == {2, 21, 3, 5, 4, 11}  # configs.hpp's six
                words.update(sim.sensor_use.values())
    finally:
        sim.close()
    assert {"used", "obstacle"} <= words
    assert words <= {"used", "obstacle", "out_of_range", "low_confidence", "wall_angle", "near_cut"}
    lines = sim.drawings.layers["mcl_obstacles"]
    assert len(lines) == 7 and all(shape[0] == "line" and shape[-1] == "red" for shape in lines)
    assert ["line", -72, 72, 30, -30, "red"] in lines  # (configs.hpp's first: the diagonal)


def test_it_says_which_settings_it_reads(left):
    """FBLib says each setting it reads from a run, with the value the code has for it, and so
    does the program for its own three (tracking, localize, brake): the app's Settings form
    and a sweep's Vary are made of them. The routine is the selector's list."""
    sim, _ = left
    rows = sim.settings.rows()
    said = {row["name"]: row for row in rows}
    assert len(said) >= 45
    assert {"Routine", "Localization", "Driver control", "Lateral PID", "Angular PID",
            "Exits", "MCL"} <= {row["group"] for row in rows}  # fmt: skip
    assert said["FBLIB_AUTON"]["choices"] == list(_table(PROJECT))
    tracking = said["FBLIB_TRACKING"]
    assert (tracking["group"], tracking["value"]) == ("Localization", "rcl+mcl")
    assert tracking["choices"] == ["rcl+mcl", "rcl", "mcl", "odom"]
    assert said["FBLIB_LOCALIZE"]["choices"] == ["off", "on", "left", "right"]
    brake = said["FBLIB_BRAKE"]
    assert (brake["group"], brake["value"]) == ("Driver control", "coast")
    assert said["FBLIB_LATERAL_KP"]["group"] == "Lateral PID"
    assert said["FBLIB_MCL"]["value"] == "on"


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
    # its estimate is the pose FBLib reported, which vexsim measured against the truth: each
    # update's lies on the path of FBLib's reported poses. (Not the pose the run ended at: how
    # near the run's end the log's last line is differs, on Linux by 8 in of the last drive.)
    columns = sim.recorder.columns
    ex, ey = columns.index("est_x_in"), columns.index("est_y_in")
    track = [(r[ex], r[ey]) for r in sim.recorder.rows if r[ex] is not None]

    def off_track(u) -> float:
        return min(math.hypot(u.estimate[0] - x, u.estimate[1] - y) for x, y in track)

    assert sorted(off_track(u) for u in updates[::10])[len(updates[::10]) // 2] < 1.0
    assert off_track(last) < 3.0
    pooled = mcl_stats([log])["pooled"]
    assert pooled["formats"] == [8] and pooled["filter"]["particles"] == 2048
    assert 1.5 < pooled["filter"]["used_per_update"] < 4.0 and pooled["filter"]["collapses"] == 0
    assert pooled["filter"]["jitter_rms_in"] is None  # (the odometry step isn't in the log)
    # (the distance sensors' period: vexsim's 33 ms, which the robot's config leaves as it is)
    assert pooled["sensor"]["sample_period_ms"] == pytest.approx(33, abs=2.5)
    assert main(["mcl-stats", str(card / "mcl_log1.1239e")]) == 0
    assert "used_per_update" in capsys.readouterr().out


def test_a_seed_repeats_a_run_and_tracking_picks_the_localization(port_exe):
    """MCL's random numbers come from the run's seed (FBLib's own support); the program's
    setting tracking=odom leaves out the RCL reset (so FBLib keeps the routine's 57, 5 in off
    the robot) and MCL."""
    first = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=6.0, seed=2)
    again = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=6.0, seed=2)
    other = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=6.0, seed=3)
    assert first.recorder.rows == again.recorder.rows
    assert first.recorder.rows != other.recorder.rows
    reset = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=2.3)
    odom = _run(port_exe, {"FBLIB_AUTON": "L_5P", "FBLIB_TRACKING": "odom"}, seconds=2.3)
    assert reset.reported_pose.x == pytest.approx(62, abs=1.0)  # where the front sensor put it
    assert odom.reported_pose.x == pytest.approx(57, abs=0.3)


def test_a_match_is_charged_what_it_was_measured_to_cost(port_exe):
    """Its mutexes, MCL, the change of period and the tasks that ends: measuring it changes
    nothing, every task finds its costs, and a replay is the same each time."""

    def match(cpu=None):
        sim = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=10.0, mode="match", limit_s=5.0,
                   robot=MATCH_ROBOT, cpu=cpu)  # fmt: skip
        return sim.recorder.rows, sim.program.cpu_report

    (rows, _), (measured, profile) = match(), match({"mode": "measure"})
    assert measured == rows
    names = {task["name"] for task in profile["tasks"]}
    assert {"User Autonomous (PROS)", "User Operator Control (PROS)"} <= names
    assert {"FBLib odometry", "FBLib motion", "FBLib MCL"} <= names  # (FBLib names its own)
    request = brain.charge(profile)
    (charged, report), again = match(request), match(request)
    assert (charged, report) == again and charged != rows
    assert report["changed"] == [] and report["total_pct"] > 1
    assert not [task["name"] for task in report["tasks"] if task.get("missing_cost")]


def test_a_charged_mcl_update_takes_its_cost_and_lets_the_others_in(port_exe, monkeypatch):
    """The mark for charging the team's MCL (2,048 particles). By the program's clock an update
    takes what it was recorded to, at the factor asked for, and what the other tasks had to do
    meanwhile, to a tick; and none of those waits until it's over. (How far apart the updates are
    doesn't say: the loop waits for what's left of its 25 or 35 ms.)"""
    monkeypatch.setattr(brain, "summarize", lambda lines, *_: list(lines))

    def slices_of(cpu):
        """Each task's slices, (from when it could begin, when it was done), us."""
        found, name = {}, ""
        run = _run(port_exe, {"FBLIB_AUTON": "L_5P"}, seconds=6.0, cpu=cpu)
        for line in run.program.cpu_report:
            if line.startswith("T "):
                name = line.split(" ", 4)[4]
                found.setdefault(name, [])
            elif not line.startswith("K "):
                found[name].append(tuple(map(int, line.split()[:2])))
        return found

    # A recording made up for the tasks it has: 4 to 12 ms for MCL's updates, 0.6 for the rest
    measured = slices_of({"mode": "measure"})
    mcl = "FBLib MCL"
    updates = [4000 + 2000 * (k % 5) for k in range(len(measured[mcl]))]

    def table(times=1):
        costs = {name: [600] * len(slices) for name, slices in measured.items()} | {mcl: updates}
        costs = [
            {"name": name, "loop": 1, "slices": [[times * c] for c in of]}
            for name, of in costs.items()
        ]
        made_from = brain.built(port_exe)
        return {"costs": costs, "factor": 25, "band": [15, 35], "made_from": made_from}

    def off(found, factor):
        """How far each update's time is from its cost and the work others got done, ms. (Not
        the last one's: the run may end in the middle of it.)"""
        by = factor / 25
        others = [done for name, of in found.items() if name != mcl for _, done in of]
        return [
            (end - at - by * (cost + 600 * sum(at < done <= end for done in others))) / 1000
            for (at, end), cost in zip(found[mcl][:-1], updates, strict=False)
        ]

    for factor in (15, 25, 35):
        found = slices_of(brain.charge(table(), factor))
        assert len(found[mcl]) > 70 and max(map(abs, off(found, factor))) <= 1
        longest = max(end - at for at, end in found[mcl])
        # (but the one that draws the particles for whoever watches, which comes after them all)
        others = [of for name, of in found.items() if name not in (mcl, "FBLib drawing")]
        assert len(others) == len(found) - 2
        assert all(end - at < longest / 2 for of in others for at, end in of)
    # Not so for a run that isn't charged, one charged twice, or one at another factor
    assert statistics.median(off(measured, 25)) == -8
    assert statistics.median(off(slices_of(brain.charge(table(times=2))), 25)) > 8
    assert statistics.median(off(slices_of(brain.charge(table(), 35)), 25)) > 3


def test_a_log_replays_through_its_mcl(port_exe, left, tmp_path):
    """A robot's MCL log (here the one above) followed in driver control, with the program's
    setting localize=on: FBLib's MCL starts where the log starts (the saved run "replay an MCL
    log"), the simulated robot goes where the logged one went, and FBLib localizes along the
    way, logging again."""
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
    error = sim.recorder.pose_error("opcontrol")
    assert error is not None and error.mean_in < 2.5
    replayed = MclLog.read(again / "mcl_log1.1239e")
    assert replayed.duration == pytest.approx(MclLog.read(log).duration, abs=1.5)
    assert replayed.start[:2] == pytest.approx(log_start(log)[:2], abs=1.0)


@pytest.fixture(scope="module")
def by_name(in_cache, selector_project) -> dict:
    """L_5P run by its name, step by step, as the autonomous maker runs it."""
    from vexsim.app.routes import run_routine

    with in_cache():
        return run_routine(
            selector_project, "L_5P", ROOT, robot=str(ROBOT), field=str(FIELD), start=LEFT_START,
            seed=1,
        )  # fmt: skip


def test_a_routine_runs_by_its_name_step_by_step(by_name):
    """Run by its name (the maker's run, and the run bar's Routine), not by the selector's
    choice: each top-level statement of left5pin() a step, each step that starts a motion with
    FBLib's word for how it ended, and FBLib's dry run of the routine as its plan."""
    assert by_name["error"] is None and by_name["started"] and by_name["finished"]
    steps = by_name["steps"]
    assert len(steps) == 33 and steps[0]["label"] == "leftGeneralStart()"
    assert all(step["ended_s"] is not None for step in steps)
    # the routine keeps LemLib's timeline: its last motion, from 14.65 s, ends by its 2 s timeout
    assert 14.65 < by_name["ended_s"] < 16.7
    moved = [step for step in steps if step["result"] is not None]
    words = {"settled", "stopped", "timeout", "stalled", "passed", "early exit"}
    assert moved and {step["result"] for step in moved} <= words
    last = steps[29]  # moveToPoint(47.5, -23.5): back onto the neutral base, neutral goal 3,
    # which is solid: the robot stops with the goal in the V at its back, against the claw's
    # motors (5.06 in behind its middle; the goal's base is 2.81 in from its middle to a side)
    assert last["label"].startswith("moveToPoint(x=47.5, y=-23.5")
    assert math.dist(last["pose"][:2], (47.09, -23.55)) == pytest.approx(5.06 + 2.81, abs=0.5)
    plan = by_name["plan"]
    assert plan["error"] is None and len(plan["steps"]) == 33 and len(plan["path"]) > 40
    by = {step["number"]: step for step in plan["steps"]}
    assert math.hypot(by[30]["pose"][0] - 47.5, by[30]["pose"][1] + 23.5) < 1.5


def test_each_routine_run_by_its_name_has_an_executable_of_its_own(build, selector_project):
    """A routine run by its name is built with its own file's steps marked (a routine build):
    two routines of one project are two executables, so neither overwrites the other's while
    it runs (a sweep's trials, the maker's run beside a run bar's)."""
    from vexsim.app.cppread import read_routine
    from vexsim.app.runspec import routine_build

    left5 = build(
        selector_project, routine=routine_build(read_routine(selector_project, "L_5P"))
    ).executable
    right5 = build(
        selector_project, routine=routine_build(read_routine(selector_project, "R_5P"))
    ).executable
    assert left5 != right5 and left5.exists() and right5.exists()
    again = build(
        selector_project, routine=routine_build(read_routine(selector_project, "L_5P"))
    ).executable
    assert again == left5


class _Report:
    """A job's report (app/jobs.py's Report), kept."""

    def __init__(self) -> None:
        self.lines: list[str] = []
        self.items: list[dict] = []

    def __call__(self, line: str) -> None:
        self.lines.append(str(line))

    def progress(self, done: int, total: int) -> None:
        pass

    def item(self, data: dict) -> None:
        self.items.append(data)


def test_a_sweep_runs_each_routine_by_its_name_as_built_for_it(
    in_cache, tmp_path, selector_project
):
    """A sweep of two routines of one program, each run by its name: each trial runs its own
    routine's build. (With one build for the program, R_5P's trial ran L_5P from R_5P's start,
    and FBLib's position was some 80 in off. Each routine's own build keeps it within an inch or
    so of the truth, on the average.)"""
    from vexsim.app.launch import RunConfiguration, write_configurations
    from vexsim.app.sweeps import run_sweep

    root = tmp_path / "workspace"  # two runs of the program, each a routine run by its name
    runs = ["L_5P by name", "R_5P by name"]
    field = str(FIELD)
    write_configurations(root, [
        RunConfiguration(name=f"{routine} by name", robot=str(ROBOT), program=str(selector_project),
                         routine=routine, field=field, start=start)
        for routine, start in (("L_5P", LEFT_START), ("R_5P", RIGHT_START))
    ])  # fmt: skip
    sweep = {"name": "two routines", "runs": runs, "seeds": 1, "max_seconds": 6.0}
    report = _Report()
    with in_cache():
        run_sweep(
            {"sweep": sweep, "root": str(root), "results": str(tmp_path / "results"),
             "workers": 2},
            report,
        )  # fmt: skip
    trials = {item["run"]: item for item in report.items}
    assert set(trials) == set(runs)
    for run, trial in trials.items():
        assert trial["error"] is None and trial["mean_in"] < 3.0, (run, trial["mean_in"])


def test_a_benchmark_runs_its_turn_with_the_trials_gains(port_exe):
    """`vexsim bench` on the program: its autonomous() runs the benchmark's task with FBLib's
    turnToHeading (FBLIB::simulator::runBenchmark), and each controller's options are FBLib's
    settings for its trials."""
    from vexsim.bench.scenario import load_scenario
    from vexsim.bench.trial import run_trial

    loaded = load_scenario(TURN)
    by_name = {c.name: c for c in loaded.controllers}
    as_it_is = run_trial(loaded, 0, "", by_name["FBLib as it is"], executable=port_exe).metrics
    softer = run_trial(loaded, 0, "", by_name["FBLib kD 8"], executable=port_exe).metrics
    assert as_it_is.reported in ("settled", "stopped") and not as_it_is.timed_out
    assert as_it_is.final_heading_error_deg < 10
    assert softer.final_heading_error_deg != as_it_is.final_heading_error_deg
