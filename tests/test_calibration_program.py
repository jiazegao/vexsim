"""Phase 14.3: the calibration program (bridge/cpp/calibration/main.cpp, and the header
calibration/program.py writes for a robot), run in vexsim from its menu by a simulated
student (calibration/student.py), on team 1239E's six-bar as its CAD has it, on an empty field
(as a session's field is: on the game's, its pins and cups leave the plan no room).

The program's tests build it, so they need g++."""

import re
from pathlib import Path
from typing import NamedTuple

import numpy as np
import pytest

from tests.conftest import ROOT
from vexsim.bridge.program import CppProgram
from vexsim.calibration import plan as planning
from vexsim.calibration.log import RobotLog
from vexsim.calibration.plan import MARGIN_IN, PUSH_MARGIN_IN, make_plan, shape_samples
from vexsim.calibration.program import (
    PROGRAM,
    ProgramError,
    _devices,
    check_folder,
    header_text,
    write_program,
)
from vexsim.calibration.routine import schedule
from vexsim.calibration.student import Student
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.runtime.simulation import Simulation

# Six drive motors, -15 and 8 of them 5.5 W ones; a tracking wheel; six distance sensors
ROBOT = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
FIELD = ROOT / "examples" / "fields" / "v5rc_empty.yaml"
CONFIG = load_robot(ROBOT)
FIELD_CONFIG = load_field(FIELD)
DRIVE = (15, 14, 13, 8, 7, 10)  # its drive motors' ports, as the program lists them
SESSION = [
    "device_check",
    "free_spin",
    "imu_still",
    "imu_turns",
    "push",
    "straight",
    "spin",
    "arc",
    "slow_spin",
    "sweep_1",
    "sweep_2",
    "drive",
]
RUNS = {
    "device_check": 1,
    "free_spin": 1,
    "imu_still": 1,
    "imu_turns": 2,
    "push": 2,
    "straight": 3,
    "spin": 3,
    "arc": 3,
    "slow_spin": 1,
    "sweep_1": 1,
    "sweep_2": 1,
}


class Built(NamedTuple):
    folder: Path
    executable: Path


@pytest.fixture(scope="module")
def plan():
    return make_plan(CONFIG, FIELD_CONFIG, workers=4)


@pytest.fixture(scope="module")
def program(plan, build, tmp_path_factory):
    folder = tmp_path_factory.mktemp("calibration") / "program"
    write_program(CONFIG, plan, folder)
    return Built(folder, build(folder).executable)


def run_session(plan, program, tests, sd, real=CONFIG, **options):
    """The program on a robot (``real``: the config it was made for, unless the robot
    differs), the student running ``tests`` from its menu; the student and the simulation."""
    student = Student(plan, CONFIG, tests, **options)
    sim = Simulation(
        real,
        program=CppProgram(program.executable, env={"VEXSIM_SD_DIR": str(sd)}),
        field=FIELD_CONFIG,
        input_source=student,
        start=student.start,
        echo=None,
    )
    student.attach(sim)
    sim.start("driver")
    try:
        assert sim.run_until_finished(900.0)
    finally:
        sim.close()
    assert student.error is None
    return student, sim


@pytest.fixture(scope="module")
def full(plan, program, tmp_path_factory):
    """The whole session, every test from the menu in order."""
    sd = tmp_path_factory.mktemp("sd")
    student, sim = run_session(plan, program, SESSION, sd)
    return student, sim, sd


def logs(sd: Path) -> list[RobotLog]:
    return [RobotLog.read(p) for p in sorted(sd.glob("vexsim_*.csv"))]


def clearance(config, poses) -> float:
    """The least room between the robot's edge, at each pose (in, in, deg), and anything."""
    _, edge = shape_samples(config)
    fmap = planning.FieldMap(FIELD_CONFIG)
    points = np.concatenate([planning._moved(edge, p) for p in poses])
    return float(fmap.distances(points).min())


def miswired():
    """The six-bar as the config says, but with motor 7 the other way round and the distance
    sensors on ports 3 and 5 (left and right) plugged into each other's ports."""
    gearing = dict(CONFIG.drivetrain.gearing)
    gearing["right"] = gearing["right"].model_copy(update={"motors": (8, -7, 10)})
    sensors = tuple(
        s.model_copy(update={"port": {3: 5, 5: 3}[s.port]})
        if s.type == "distance" and s.port in (3, 5)
        else s
        for s in CONFIG.sensors
    )
    drivetrain = CONFIG.drivetrain.model_copy(update={"gearing": gearing})
    return CONFIG.model_copy(update={"drivetrain": drivetrain, "sensors": sensors})


# --- the header --------------------------------------------------------------------------------


def test_the_header_holds_the_robot_and_the_plan(plan):
    header = header_text(CONFIG, plan)
    for line in (
        'constexpr const char* ROBOT = "1239E six-bar (CAD)";',
        "\t{14, -1, 0, 600, 6.47953, 0.0179987},  // left",  # (2.75 in wheels, 36:48)
        "\t{7, 1, 1, 600, 6.47953, 0.0179987},  // right",
        # the 5.5 W ones, geared to turn the wheels as fast at their 200 rpm: 3 times as far
        "\t{15, -1, 0, 200, 19.4386, 0.0539961},  // left",
        "\t{8, 1, 1, 200, 19.4386, 0.0539961},  // right",
        '\t{"left", "front"},',
        "\t{-12000, 0, 12000},  // 14",  # forward, sideways, turning
        "\t{12000, 0, 12000},  // 7",
        "constexpr int IMU_PORT = 6;  // 0: none",
        '\t{2, "front left, facing forward"},',
        '\t{3, "left, facing left"},',
        "constexpr int TRACKING_COUNT = 1;",
        "\t{9, -1, 0},",  # its tracking wheel, reversed: counts down pushed forward
        "constexpr double PUSH_IN = 96.0;",
        "constexpr int MENU_COUNT = 11;",
        '\t{"straight", "Straight (3 runs)", 3},',
        '\t{"slow_spin", "Slow spin, 5 turns (tracking wheels)", 1},',
    ):
        assert line in header
    straight = next(t for t in plan.drive if t.key == "straight")
    rows = schedule(CONFIG, straight.steps)
    for (start, step, mv), (end, _, _) in zip(rows, rows[1:], strict=False):
        volts = ", ".join(str(mv.get(p, 0)) for p in DRIVE)
        brake = int(step.brake == "brake")
        assert f'\t{{"{step.name}", {end - start}, {brake}, {{{volts}}}}},' in header
    assert "{-29.45, -0.11, 0.0, {" in header  # the straight test's spot


def test_tracking_wheels_count_the_way_their_config_says():
    omni = load_robot(ROOT / "examples" / "robots" / "full_omni_6m.yaml")
    lines = _devices(omni)
    assert "\t{11, 1, 0}," in lines  # forward-tracking: counts up pushed forward
    assert "\t{12, 0, 1}," in lines  # sideways: counts up pushed left
    reversed_wheel = omni.model_copy(
        update={
            "sensors": tuple(
                s.model_copy(update={"reversed": True}) if s.port == 11 else s for s in omni.sensors
            )
        }
    )
    assert "\t{11, -1, 0}," in _devices(reversed_wheel)


def test_the_program_goes_in_a_project_of_its_own(plan, tmp_path):
    folder = tmp_path / "calibration"
    check_folder(folder)  # nothing there yet
    (folder / "src").mkdir(parents=True)
    main_cpp = folder / "src" / "main.cpp"
    main_cpp.write_text('void initialize() { pros::lcd::set_text(1, "Hello PROS User!"); }')
    check_folder(folder)  # a new PROS project's
    written = write_program(CONFIG, plan, folder)
    assert [(p.relative_to(folder).as_posix(), s) for p, s in written] == [
        ("src/main.cpp", "updated"),
        ("include/vexsim_calibration_tests.hpp", "new"),
        ("include/vexsim_log.hpp", "new"),
        ("src/vexsim_log.cpp", "new"),
        ("include/main.h", "new"),
    ]
    assert main_cpp.read_text() == PROGRAM.read_text()
    assert {s for _, s in write_program(CONFIG, plan, folder)} == {"same"}
    main_cpp.write_text("void opcontrol() { drive(); }")  # the team's own
    with pytest.raises(ProgramError, match="--force"):
        check_folder(folder)
    check_folder(folder, force=True)
    (folder / "src" / "autons.cpp").write_text("")
    with pytest.raises(ProgramError, match=r"code of its own \(src/autons.cpp\)"):
        check_folder(folder, force=True)


# --- the session, in vexsim ---------------------------------------------------------------------


def test_cpu_test_logs_seven_kernels_and_identifies_a_simulation(plan, program, tmp_path):
    from vexsim.bridge.cpu import KEYS, brain_times
    from vexsim.calibration.session import Session, add

    run_session(plan, program, ["cpu"], tmp_path)
    (log,) = logs(tmp_path)
    assert log.info["cpu_source"] == "simulator"
    assert log.info["ended"] == "finished"
    assert all(float(log.info["cpu_" + k]) > 0 for k in KEYS)
    folder = tmp_path / "test-session"
    session = Session.open(folder)
    data = next(tmp_path.glob("vexsim_*.csv")).read_bytes()
    add(session, log, data, "host.csv")
    session.save()
    with pytest.raises(ValueError, match="V5 Brain"):
        brain_times(folder)
    # Exercise the hardware log format with a synthetic fixture inside the test only.
    fixture = tmp_path / "fixture.csv"
    fixture.write_bytes(data.replace(b"simulator", b"v5"))
    add(session, RobotLog.read(fixture), fixture.read_bytes(), fixture.name)
    session.save()
    assert brain_times(folder) == {k: float(log.info["cpu_" + k]) for k in KEYS}


def test_lifted_latency_test_recovers_hidden_delay(plan, program, tmp_path):
    from vexsim.calibration.hardware import latency

    robot = CONFIG.model_copy(
        update={"overrides": {**CONFIG.overrides, "motor.command_latency_ms": 12}}
    )
    run_session(plan, program, ["latency"], tmp_path, real=robot)
    (log,) = logs(tmp_path)
    assert log.info["ended"] == "finished"
    assert np.median(np.diff(log.time_ms)) == 2
    assert latency([log], 10)["motor.command_latency_ms"] == pytest.approx(12, abs=2)


def test_stop_comparison_keeps_field_mode_separate(plan, program, tmp_path):
    run_session(plan, program, ["stops", "stops"], tmp_path)
    first, second = logs(tmp_path)
    for log, action in [(first, "zero"), (second, "brake")]:
        assert log.info["mode"] == "driver"
        assert log.info["stop_mode"] == "coast" and log.info["action"] == action
        assert log.info["ended"] == "finished"
        assert {name for _, name in log.marks} >= {"push", "stop"}
        at = next(t for t, name in log.marks if name == "stop")
        for port in DRIVE:  # stopped either way; its velocity command says which
            stopped = log.time_ms > at
            assert np.all(log[f"m{port}_cmd_mv"][stopped] == 0)
            rpm = log[f"m{port}_cmd_rpm"]
            assert np.all(rpm[stopped] == 0) if action == "brake" else np.isnan(rpm[stopped]).all()


def test_tape_survey_records_every_range_without_motion(plan, program, tmp_path):
    run_session(plan, program, ["tape"], tmp_path)
    (log,) = logs(tmp_path)
    assert log.info["test"] == "tape" and log.info["ended"] == "finished"
    assert len(log.ports("d")) == 6
    assert log.time_ms[-1] >= 3000
    for port in DRIVE:
        assert np.all(log[f"m{port}_cmd_mv"] == 0)


def test_heat_log_requires_manual_input_and_stops_on_cancel(plan, program, tmp_path):
    run_session(plan, program, ["heat"], tmp_path, press_during={"heat": 0.5})
    (log,) = logs(tmp_path)
    assert log.info["test"] == "heat" and log.info["ended"] == "stopped: controller"
    assert log.info["port"] == "14" and float(log.info["initial_c"]) == 25
    for port in DRIVE:
        assert np.all(log[f"m{port}_cmd_mv"] == 0)


def test_every_test_runs_from_the_menu_and_logs(full):
    student, sim, sd = full
    found = logs(sd)
    tests = [log.info["test"] for log in found]
    assert tests == [key for key, n in RUNS.items() for _ in range(n)]
    for log in found:
        assert log.info["ended"] == "finished"
        assert log.info["robot"] == CONFIG.name == "1239E six-bar (CAD)"
        assert log.info["program"] == "vexsim calibration"
    check = found[0]
    assert check.info["check"] == "passed" and student.problems == []
    assert [s[1] for s in student.screens if s[1].startswith("done")] == ["done passed"]
    by_name = {log.info["name"]: log for log in found}
    assert set(by_name) >= {"imu_turns_left", "imu_turns_right", "push_forward", "push_back"}
    assert by_name["straight"].info["spot"] == "-29.45 -0.11 0.0"
    assert sim.lcd[1].startswith("Battery") and sim.lcd[1].rstrip().endswith(f"{len(found)} saved")


def test_each_driving_test_stays_clear_of_the_walls(full):
    # (all the empty field has: test_calibration_plan.py has a plan keep clear of elements)
    student, _, _ = full
    tests = ("straight", "spin", "arc", "slow_spin", "sweep_1", "sweep_2")
    driving = [r for r in student.runs if r.test in tests]
    assert len(driving) == 12
    for run in driving:
        assert clearance(CONFIG, run.poses[::2]) >= MARGIN_IN
    pushed = [r for r in student.runs if r.test == "push"]
    for run in pushed:
        assert clearance(CONFIG, run.poses[::2]) >= PUSH_MARGIN_IN


def test_on_its_side_the_wheels_spin_up_and_the_robot_stays_put(full):
    student, _, sd = full
    spin = next(log for log in logs(sd) if log.info["test"] == "free_spin")
    k = [text for _, text in spin.marks].index("12 V")
    (begin, _), (end, _) = spin.marks[k], spin.marks[k + 1]
    at_12v = (spin.time_ms > begin + 1000) & (spin.time_ms < end)
    for port in (14, 13, 7, 10):
        assert np.abs(spin[f"m{port}_rpm"][at_12v]).min() > 550  # near a blue motor's free speed
    for port in (15, 8):  # the 5.5 W ones, geared to turn the wheels as fast at their 200 rpm
        assert np.abs(spin[f"m{port}_rpm"][at_12v]).min() > 550 / 3
    # by velocity, at half and at full speed: each motor told its share of its own rated speed
    # (the 5.5 W ones a third of the blue ones'), so none fights the others for the wheels
    steps = [(at, text) for at, text in spin.marks if text.startswith("velocity")]
    assert [text for _, text in steps] == ["velocity 50%", "velocity 100%"]
    for (at, text), share in zip(steps, (0.5, 1.0), strict=True):
        steady = (spin.time_ms > at + 1000) & (spin.time_ms < at + 1500)
        for port in DRIVE:
            rated = 200 if port in (15, 8) else 600
            assert np.abs(spin[f"m{port}_cmd_rpm"][steady]) == pytest.approx(rated * share), text
            assert np.abs(spin[f"m{port}_ma"][steady]).max() < 500, (text, port)
    run = next(r for r in student.runs if r.test == "free_spin")
    xs, ys, _ = np.array(run.poses).T
    assert np.ptp(xs) < 1e-6 and np.ptp(ys) < 1e-6


def test_the_push_counts_each_motors_turns_by_its_own_gearing(full):
    """The push's screen: how far the wheels say the robot went, from each drive motor's turns,
    a 5.5 W one's 3 times as far as a blue one's (the robot's wheels are the config's, so a
    little short: coasting wheels creep)."""
    student, _, _ = full
    said = [lines[3] for _, ask, lines in student.screens if lines[3].startswith("The wheels say")]
    assert len(said) == 2  # pushed forward, then back
    for line in said:
        found = re.fullmatch(r"The wheels say ([\d.]+) in for 96 in:", line)
        assert found and float(found[1]) == pytest.approx(96, abs=3), line


def test_the_imu_turns_show_the_imus_scale(full):
    _, _, sd = full
    for log in logs(sd):
        if log.info["test"] == "imu_turns":
            turned = log["imu6_deg"][-1] - log["imu6_deg"][0]
            way = -1 if log.info["direction"] == "left" else 1  # PROS: clockwise is +
            assert way * turned == pytest.approx(3600 * (1 - 0.015714), abs=4.0)


def test_a_press_stops_the_motors_at_once(plan, program, tmp_path):
    student, _ = run_session(plan, program, ["straight"], tmp_path, press_during={"straight": 0.8})
    stopped, *finished = [r for r in student.runs if r.test == "straight"]
    assert stopped.how == "stopped: a button or stick"
    assert [r.how for r in finished] == ["finished"] * 3  # a stopped run doesn't count
    pressed = next(t for t, b in student.pressed if b == "B" and t > stopped.began)
    log = logs(tmp_path)[0]
    assert log.info["ended"] == "stopped: a button or stick"
    t = log.time_ms - (pressed * 1000 - float(log.info["started_ms"]))  # ms after the press
    for port in DRIVE:
        assert np.all(log[f"m{port}_cmd_mv"][(t > -100) & (t < 0)] != 0)  # driving, pressed
        assert np.all(log[f"m{port}_cmd_mv"][t >= 20] == 0)  # told to stop within 20 ms
        assert np.all(log[f"m{port}_mv"][t >= 30] == 0)  # and stopped
    assert t[-1] > 400  # the log goes on, to see the robot stop


def test_the_device_check_catches_a_reversed_motor_and_swapped_sensors(plan, program, tmp_path):
    student, _ = run_session(plan, program, ["device_check"], tmp_path, real=miswired())
    assert student.problems == ["motor 7 runs backward: make it -7", "ports 3 and 5 are swapped"]
    check = logs(tmp_path)[0]
    assert check.info["check"] == "failed"
    assert check.info["check_right"] == "motor 7 runs backward: make it -7"
    assert check.info["check_left"] == "ok" and check.info["check_imu"] == "ok"
    assert check.info["check_tracking"] == "ok"
    assert check.info["check_distance"] == "ports 3 and 5 are swapped"


def test_the_device_check_shows_each_problem_whole(plan, program, tmp_path):
    # three distance sensors' cables moved round in a ring: three problems too long for a
    # line of the brain's screen, and more than its page holds
    ring = {2: 5, 5: 3, 3: 2}
    sensors = tuple(
        s.model_copy(update={"port": ring[s.port]})
        if s.type == "distance" and s.port in ring
        else s
        for s in CONFIG.sensors
    )
    real = CONFIG.model_copy(update={"sensors": sensors})
    student, _ = run_session(plan, program, ["device_check"], tmp_path, real=real)
    first = "the sensor at the front left, facing forward is on port 5, not 2"
    assert student.problems == [
        first,
        "the sensor at the left, facing left is on port 2, not 3",
        "the sensor at the right, facing right is on port 3, not 5",
    ]
    (screen,) = [lines for _, ask, lines in student.screens if ask == "done failed"]
    assert screen[2] == "Device check: 3 to fix"
    assert screen[3:5] == ["the sensor at the front left, facing forward is", "on port 5, not 2"]
    assert screen[5:7] == ["", "...and 2 more (see the log)"]


def test_going_further_than_the_plan_stops_the_robot(plan, program, tmp_path):
    rolls = {"wheel.omni.rolling_resistance": 0.015, "motor.natural_free_rpm": 140.0}
    overrides = {**CONFIG.overrides, **rolls}  # far past the plan's spread
    real = CONFIG.model_copy(update={"overrides": overrides})
    student, _ = run_session(plan, program, ["straight"], tmp_path, real=real)
    runs = [r for r in student.runs if r.test == "straight"]
    assert [r.how for r in runs] == ["stopped: went further than planned"] * 2  # then gives up
    for run in runs:
        assert clearance(real, run.poses) > MARGIN_IN / 2  # stopped before reaching anything


def test_the_cli_writes_the_program_and_its_plan(plan, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(planning, "make_plan", lambda *args, **kwargs: plan)
    folder = tmp_path / "program"
    assert main(["calibration", "program", str(ROBOT), str(FIELD), str(folder)]) == 0
    out = capsys.readouterr().out
    assert f"{folder / 'src' / 'main.cpp'}: new" in out
    assert "6. Straight (3 runs)" in out and "isn't a PROS project yet" in out
    assert (folder / "plan" / "map_6_straight.png").is_file() or "map_" not in out
    (folder / "src" / "autons.cpp").write_text("")
    assert main(["calibration", "program", str(ROBOT), str(FIELD), str(folder)]) == 1
    assert "code of its own" in capsys.readouterr().out
