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

from tests.conftest import ROOT, as_drawn, on_four_wheels
from vexsim.bridge.program import CppProgram
from vexsim.calibration import plan as planning
from vexsim.calibration.log import RobotLog
from vexsim.calibration.plan import MARGIN_IN, PUSH_MARGIN_IN, make_plan, shape_samples
from vexsim.calibration.program import (
    HEADER,
    PROGRAM,
    ProgramError,
    _devices,
    check_folder,
    header_text,
    why_again,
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
CONFIG = as_drawn(load_robot(ROBOT))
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


def other_cartridges(config):
    """The robot with cartridges in its drive's 11 W motors that its config doesn't say: green for
    blue, blue for the others. (Its 5.5 W motors are as they are.)"""
    gearing = {
        name: gear.model_copy(update={"cartridge": "green" if gear.cartridge == "blue" else "blue"})
        for name, gear in config.drivetrain.gearing.items()
    }
    drivetrain = config.drivetrain.model_copy(update={"gearing": gearing})
    return config.model_copy(update={"drivetrain": drivetrain})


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
        "constexpr int MENU_COUNT = 17;",
        '\t{"straight", "Straight (3 runs)", 3},',
        '\t{"slow_spin", "Slow spin, 5 turns (tracking wheels)", 1},',
        # then Drive mode and the optional tests, on their numbers too
        '\t{"drive", "Drive mode (move it between spots)", 0},',
        '\t{"stops", "Stop comparison (6 runs)", 6},',
        '\t{"heat", "Heat log (by hand, fixed load)", 2},',
        '\t{"sweep_1", "Distance sweep 1", 1.0, 60.0, true, ',  # there and back
        '\t{"slow_spin", "Slow spin", 5.0, 120.0, false, ',
    ):
        assert line in header
    straight = next(t for t in plan.drive if t.key == "straight")
    rows = schedule(CONFIG, straight.steps)
    for (start, step, mv), (end, _, _) in zip(rows, rows[1:], strict=False):
        volts = ", ".join(str(mv.get(p, 0)) for p in DRIVE)
        brake = int(step.brake == "brake")
        assert f'\t{{"{step.name}", {end - start}, {brake}, {{{volts}}}}},' in header
    # the straight test's spot, measured from the -x and -y walls, on a field of this size
    assert '{-29.45, -0.11, 0.0, {-1.0, -1.0}, {"facing the +x wall", ' in header
    assert "constexpr double FIELD_IN[2] = {144.0, 144.0};" in header


def test_the_stop_comparison_has_a_lane_and_an_envelope_of_its_own(plan):
    """It launches at 30 in/s and rolls as far as 35 in: simulated over the plan's spread, placed
    clear of everything, and stopped if it goes further. Its screen only said to clear a lane."""
    stops = plan.stops
    far = max(np.max(np.hypot(*t.poses[:, :2].T)) for t in stops.paths)
    assert 25 < far < 45 and stops.scale == 1.0
    assert stops.spot.clearance_in > MARGIN_IN
    inches = 6.47953 / 360  # a blue motor's degrees, in inches of its wheels
    assert far < stops.max_motor_deg * inches < 1.3 * far
    header = header_text(CONFIG, plan)
    lane = f"constexpr StopLane STOPS = {{30.0, {stops.max_motor_deg:.0f}.0, 15.0, {{"
    assert lane in header
    assert "Optional, for vexsim calibration hardware:" in plan.text()
    assert "15. Stop comparison (6 runs)" in plan.text()  # as the menu numbers it


def test_a_field_with_no_room_for_the_stop_comparison_leaves_it_out_of_the_menu():
    box = load_field({"size_in": [40, 40]})
    small = make_plan(CONFIG, box, workers=4)
    assert small.stops.spot is None and small.optional == []
    assert "stops" not in [key for key, _, _ in small.menu()]
    assert '"stops"' not in header_text(CONFIG, small)
    assert "Left out: Stop comparison (6 runs)" in small.text()
    order = planning.session_order(small)  # (the app's: it says so too)
    assert order["optional"] == []
    assert [t["title"] for t in order["optional_missing"]] == ["Stop comparison (6 runs)"]


def test_a_spin_keeps_room_for_how_far_the_robot_wanders(plan):
    """On its corner wheels alone the six-bar turns about a point 3.4 in behind its middle in a
    sweep, and with its weight a little forward, as far ahead: its middle goes 7 in or more, where
    the plan allowed 3. That's enough for a robot whose middle wheels hold it there."""
    four = on_four_wheels(CONFIG)
    assert 7 < planning.wander(four) < 10
    omni = load_robot(ROOT / "examples" / "robots" / "full_omni_6m.yaml")
    assert planning.wander(CONFIG) < 2 and planning.wander(omni) < 2
    for made, room in ((make_plan(four, FIELD_CONFIG, workers=4), 7), (plan, 2)):
        for test in [made.slow_spin, *made.sweeps]:
            covered = np.max(np.hypot(*test.points.T))
            assert covered > CONFIG.body.outline.reach() + room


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


def test_an_old_program_or_another_robots_is_to_be_written_again(plan, tmp_path):
    """Before a session, not after it: the fit refuses what an old one logs."""
    folder = tmp_path / "calibration"
    write_program(CONFIG, plan, folder)
    main_cpp, header = folder / "src" / "main.cpp", folder / HEADER
    assert why_again(folder, CONFIG) is None and why_again(folder) is None
    # what a fit changes in the config leaves the program as good as it was
    drivetrain = CONFIG.drivetrain
    wheels = tuple(w.model_copy(update={"diameter_in": 2.7}) for w in drivetrain.wheels)
    fitted = drivetrain.model_copy(update={"wheels": wheels})
    assert why_again(folder, CONFIG.model_copy(update={"drivetrain": fitted})) is None
    main_cpp.write_text(
        main_cpp.read_text().replace("\n", "\r\n"), newline=""
    )  # as git may have it
    assert why_again(folder, CONFIG) is None
    # another robot, or this one wired otherwise: a cartridge, a port, a sensor turned round
    other = CONFIG.model_copy(update={"name": "15 in bot"})
    assert why_again(folder, other) == (
        "It was written for 1239E six-bar (CAD), and the robot picked here is 15 in bot."
    )
    wired = "other ports, directions or cartridges"
    assert wired in why_again(folder, other_cartridges(CONFIG))
    for change in (lambda s: {"port": 21}, lambda s: {"reversed": not s.reversed}):
        sensors = tuple(
            s.model_copy(update=change(s)) if s.type == "rotation" else s for s in CONFIG.sensors
        )
        assert wired in why_again(folder, CONFIG.model_copy(update={"sensors": sensors}))
    # another version's: any of its files, but not the header, which is this robot's
    log_cpp = folder / "src" / "vexsim_log.cpp"
    log_cpp.write_text(log_cpp.read_text() + "// a line this version hasn't\n")
    assert "Another version of vexsim wrote it: this one's src/vexsim_log.cpp" in why_again(folder)
    write_program(CONFIG, plan, folder)
    assert why_again(folder, CONFIG) is None
    header.unlink()
    assert "It was written without a robot" in why_again(folder, CONFIG)
    # and one from before it told the brain the cartridges
    old = "\n".join(
        line for line in PROGRAM.read_text().splitlines() if "motor_set_gearing" not in line
    )
    main_cpp.write_text(old)
    assert "reads blue motors at a third of their speed" in why_again(folder, CONFIG)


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


@pytest.mark.parametrize(
    ("zero", "hold"), [("brake_mode", "command"), ("coast", "rest"), ("short", "command")]
)
def test_the_stop_comparison_tells_what_0_v_does(plan, program, tmp_path, zero, hold):
    """Its six runs from the plan's spot, one after another, a student pushing when it says so."""
    from vexsim.calibration.hardware import stops

    firmware = {"motor.zero_voltage": zero, "motor.hold_target": hold}
    real = CONFIG.model_copy(update={"overrides": {**CONFIG.overrides, **firmware}})
    student, _ = run_session(plan, program, ["stops"], tmp_path, real=real)
    found = logs(tmp_path)
    ways = [(log.info["stop_mode"], log.info["action"]) for log in found]
    assert ways == [(m, a) for m in ("coast", "brake", "hold") for a in ("zero", "brake")]
    for log in found:
        assert log.info["mode"] == "driver" and log.info["ended"] == "finished"
        assert [name for _, name in log.marks] == ["stop", "push"]
        assert log.info["spot"].startswith(f"{plan.stops.spot.pose[0]:.2f} ")
        assert log.info["field_in"] == "144.00 144.00" and len(log.info["spot_from"].split()) == 2
        at = next(t for t, name in log.marks if name == "stop")
        for port in DRIVE:  # stopped either way; its velocity command says which
            assert np.all(log[f"m{port}_cmd_mv"][log.time_ms > at] == 0)
            rpm = log[f"m{port}_cmd_rpm"][log.time_ms > at]
            assert np.all(rpm == 0) if log.info["action"] == "brake" else np.isnan(rpm).all()
    assert stops(found) == (firmware, "")
    for run in student.runs:
        assert clearance(CONFIG, run.poses[::5]) >= MARGIN_IN
    # the push is asked for on both screens
    asked = [text for _, text in student.events if text == "push"]
    assert len(asked) == 6
    assert stops(found[:-1])[1] == "no whole run of hold with brake()"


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


MOVING = {  # when each test that turns the wheels is turning them (s into its log)
    "device_check": 3.7,
    "free_spin": 3.0,
    "straight": 0.8,
    "slow_spin": 5.0,
    "sweep_1": 9.0,  # on its way back
    "latency": 0.45,
    "stops": 0.5,
}


@pytest.mark.parametrize("test", MOVING)
def test_a_controller_that_disconnects_stops_every_test_that_moves(plan, program, tmp_path, test):
    """A controller that isn't connected reads as one nobody touches: "any button stops it" can't
    be true then."""
    gone = {test: (MOVING[test], 1.0)}
    student, _ = run_session(plan, program, [test], tmp_path, gone_during=gone)
    log, run = logs(tmp_path)[0], student.runs[0]
    says = "cancelled" if test == "device_check" else "the controller disconnected"
    assert log.info["ended"] == run.how == f"stopped: {says}"
    left, connected = student.dropouts[0]
    assert not connected
    t = log.time_ms - (left * 1000 - float(log.info["started_ms"]))  # ms after it went
    driven = np.zeros(len(t), dtype=bool)
    for port in DRIVE:
        for what in ("cmd_mv", "cmd_rpm"):
            driven |= np.nan_to_num(log[f"m{port}_{what}"]) != 0
    assert driven[(t > -30) & (t < 0)].any()  # it was driving
    assert not driven[t >= 30].any()  # and was told to stop within 30 ms
    # Why is on the brain's screen until the student has read it
    screen = next(s for at, what, s in student.screens if what in ("next", "flat") and at > left)
    assert "Stopped: the controller disconnected." in screen


def simulated(program, student, sd) -> Simulation:
    """The program on the robot its config describes, with this student, about to begin."""
    sim = Simulation(
        CONFIG,
        program=CppProgram(program.executable, env={"VEXSIM_SD_DIR": str(sd)}),
        field=FIELD_CONFIG,
        input_source=student,
        start=student.start,
        echo=None,
    )
    student.attach(sim)
    sim.start("driver")
    return sim


def test_a_controller_that_comes_back_shows_what_the_brain_does(plan, program, tmp_path):
    """What's sent to one that's gone is lost: it went on saying "Starting in 1"."""
    student = Student(plan, CONFIG, ["straight"], gone_during={"straight": (0.8, 1.0)})
    sim = simulated(program, student, tmp_path)
    shown = []
    sim.world.every(10, lambda w: shown.append((w.time, sim.controller_screen.get(1, "").strip())))
    try:
        assert sim.world.run_until(lambda w: len(student.dropouts) == 2, timeout_s=60)
        sim.run_for(0.25)
    finally:
        sim.close()
    (left, _), (back, _) = student.dropouts
    assert {text for t, text in shown if left < t < back} == {"Starting in 1"}
    assert shown[-1][1] == "Stopped"


def test_a_button_between_a_sweeps_two_turns_stops_it_there(plan, program, tmp_path):
    student = Student(plan, CONFIG, ["sweep_1"])
    sim = simulated(program, student, tmp_path)
    motor = sim.robot.motors[14]
    try:
        assert sim.world.run_until(lambda w: bool(student.runs), timeout_s=60)
        sim.run_for(3.0)
        assert abs(motor.velocity) > 1  # on its first turn, and then it's over
        assert sim.world.run_until(lambda w: abs(motor.velocity) < 0.02, timeout_s=10)
        student._hold("B", sim.world.time)
        sim.run_for(3.0)
        assert abs(motor.velocity) < 0.1  # it didn't turn back
    finally:
        sim.close()
    (log,) = logs(tmp_path)
    assert log.info["ended"] == student.runs[0].how == "stopped: a button or stick"


def test_a_turn_without_its_imu_stops(plan, program, tmp_path):
    """It's the IMU that says when to stop, and how fast it turns."""
    student = Student(plan, CONFIG, ["slow_spin"])
    sim = simulated(program, student, tmp_path)
    try:
        assert sim.world.run_until(lambda w: bool(student.runs), timeout_s=60)
        sim.run_for(3.0)
        imu = next(d for d in sim.sensors.devices.values() if d.kind == "imu")
        imu.calibrate(sim.world.clock.us)
        imu._calibration_end_us = 10**12  # (no reading, as with its cable out)
        sim.run_for(0.3)
        assert all(abs(m.velocity) < 0.1 for m in sim.robot.motors.values())
        sim.run_for(0.7)
        assert student.runs[0].how == "stopped: the IMU stopped answering"
    finally:
        sim.close()


@pytest.mark.parametrize("test", ["slow_spin", "straight", "stops"])
def test_a_test_that_goes_by_the_imu_wants_its_answer_first(plan, program, tmp_path, test):
    """An IMU in its port that reads nothing: a turn by it was over before it began, and saved as
    finished; a driving test had no limit to how far it may turn."""
    student = Student(plan, CONFIG, [test])
    sim = simulated(program, student, tmp_path)
    try:
        assert sim.world.run_until(lambda w: student._current == test, timeout_s=60)
        imu = next(d for d in sim.sensors.devices.values() if d.kind == "imu")
        imu.calibrate(sim.world.clock.us)
        imu._calibration_end_us = 10**12
        assert sim.run_until_finished(60.0)
    finally:
        sim.close()
    assert student.problems == ["port 6: the device doesn't answer"]
    assert not student.runs and not logs(tmp_path)


def test_an_imu_that_goes_between_a_sweeps_turns_ends_it(plan, program, tmp_path):
    student = Student(plan, CONFIG, ["sweep_1"])
    sim = simulated(program, student, tmp_path)
    motor = sim.robot.motors[14]
    try:
        assert sim.world.run_until(lambda w: bool(student.runs), timeout_s=60)
        sim.run_for(3.0)
        assert sim.world.run_until(lambda w: abs(motor.velocity) < 0.02, timeout_s=10)
        imu = next(d for d in sim.sensors.devices.values() if d.kind == "imu")
        imu.calibrate(sim.world.clock.us)
        imu._calibration_end_us = 10**12
        sim.run_for(3.0)
        assert abs(motor.velocity) < 0.1
        assert student.runs[0].how == "stopped: the IMU stopped answering"
    finally:
        sim.close()


def test_the_brain_is_told_each_drive_motors_cartridge(program):
    """A brain takes a motor for a green one until the code says otherwise. The program didn't, so
    1239E's first session on the robot logged a third of what its four blue motors turned, and ran
    them three times as fast as a test asked. vexsim goes by the robot config's cartridge where
    the code says nothing, which hid it: so here the robot has others than the code should say."""
    said = []
    sim = Simulation(
        other_cartridges(CONFIG),
        program=CppProgram(program.executable),
        field=FIELD_CONFIG,
        echo=said.append,
    )
    sim.start("driver")
    try:
        sim.run_until_finished(0.5)
    finally:
        sim.close()
    told = {
        int(found[1])
        for line in said
        if (found := re.search(r"port (\d+): the code declares the blue \(600 rpm\)", line))
    }
    assert told == {14, 13, 7, 10}  # its 11 W motors; 15 and 8 are 5.5 W ones, green always
    assert not [line for line in said if "5.5W motor" in line]  # (nor told they're blue)


def test_a_finished_test_can_be_run_again(plan, program, tmp_path):
    student, _ = run_session(plan, program, ["push", "push"], tmp_path)
    assert [log.info["run"] for log in logs(tmp_path)] == ["1", "2", "1", "2"]
    assert [text for _, text in student.events if text == "ask again"] == ["ask again"]


@pytest.mark.parametrize(
    ("phase", "why"),
    [
        ("disabled", "the robot was disabled"),
        ("autonomous", "autonomous began"),
        ("competition_initialize", "a competition switch was plugged in"),
    ],
)
def test_a_test_ends_as_another_mode_of_the_match_begins(plan, program, tmp_path, phase, why):
    """Field control, or a competition switch, half a second into a run; then driver control
    starts again. The next test merged into the first one's log, as finished. A switch that goes
    straight to autonomous left the motors running, up to the wall."""
    student = Student(plan, CONFIG, ["straight", "tape"])
    sim = simulated(program, student, tmp_path)
    try:
        assert sim.world.run_until(lambda w: bool(student.runs), timeout_s=60)
        sim.run_for(0.9)
        motor = sim.robot.motors[14]
        assert abs(motor.velocity) > 10
        # the program's task is deleted, and the mode's function called
        if phase == "disabled":
            sim._current.stop()
            sim._disable()
        sim._current = None
        if phase != "disabled":
            sim._phases = [(phase, None, False)]
        sim.run_for(1.0)
        assert abs(motor.velocity) < 0.1
        (cut,) = logs(tmp_path)
        assert cut.info["test"] == "straight"
        assert cut.info["ended"] == f"stopped: {why}"
        student.todo, student._current = ["tape"], None  # back at the menu
        sim._phases = [("opcontrol", None, False)]
        assert sim.run_until_finished(120.0)
        assert abs(motor.velocity) < 0.1
    finally:
        sim.close()
    first, second = logs(tmp_path)
    assert len(first) == len(cut) and second.info["test"] == "tape"
    assert second.info["ended"] == "finished"
    assert np.all(second["m14_cmd_mv"] == 0)


def test_the_stop_comparison_stops_past_its_lane(plan, program, tmp_path):
    rolls = {"wheel.omni.rolling_resistance": 0.01, "motor.coulomb_fraction": 0.02}
    real = CONFIG.model_copy(update={"overrides": {**CONFIG.overrides, **rolls}})
    student, _ = run_session(plan, program, ["stops"], tmp_path, real=real)
    assert [r.how for r in student.runs] == ["stopped: went further than planned"] * 2
    for run in student.runs:
        assert clearance(real, run.poses[::5]) > MARGIN_IN / 2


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
