"""Phase 10: robot logs, the calibration routine, replays, and fitting parameters to logs.

The "real" robot here is the simulator with changed parameters and default
sensor noise: the fit must recover the parameters, and the fitted model must
reproduce a different run, which it never saw, within tolerance.
"""

import json
import math
import re

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.algorithms.localization.base import Pose
from vexsim.bridge.program import CppProgram
from vexsim.calibration.cpp import generate
from vexsim.calibration.feedforward import G_IN_S2, drive_cpp, fit_log
from vexsim.calibration.fit import (
    BODY,
    MASS,
    battery_resistance,
    compare,
    current_value,
    fit,
    fit_logs,
    with_values,
)
from vexsim.calibration.log import BEGIN, END, RobotLog, columns_for
from vexsim.calibration.replay import replay
from vexsim.calibration.routine import (
    Step,
    motor_millivolts,
    run_routine,
    schedule,
    standard_routine,
)
from vexsim.cli import main
from vexsim.config import load_robot
from vexsim.runtime.simulation import Simulation

CONFIG = load_robot(EXAMPLE_ROBOT)
ROBOTS = ROOT / "examples" / "robots"
PROJECT = ROOT / "examples" / "pros_projects" / "calibration"
TRUTH = {  # the "real" robot: slippier, draggier, grippier sideways than the defaults
    "wheel.omni.longitudinal_mu": 0.75,
    "wheel.omni.lateral_mu": 0.28,
    "wheel.omni.rolling_resistance": 0.14,
    "battery.internal_resistance_ohm": 0.15,
}
SHORT = [  # the routine's informative steps, for speed
    Step("settle", 0.3),
    Step("launch", 0.5, forward=0.6),
    Step("coast", 0.8),
    Step("reverse", 0.8, forward=-0.5),
    Step("brake", 0.4, brake="brake"),
    Step("spin", 0.8, turn=0.6),
    Step("arc", 0.8, forward=0.55, turn=-0.3),
    Step("coast", 0.6),
]
HELD_OUT = [  # a different drive the fit never sees
    Step("settle", 0.3),
    Step("forward", 0.9, forward=0.4),
    Step("arc left", 1.0, forward=0.5, turn=0.25),
    Step("arc right", 1.0, forward=0.5, turn=-0.25),
    Step("coast", 0.7),
    Step("back", 0.8, forward=-0.4, turn=0.1),
    Step("brake", 0.4, brake="brake"),
]


@pytest.fixture(scope="module")
def real_log():
    return run_routine(CONFIG, SHORT, overrides=TRUTH, seed=1)


@pytest.fixture(scope="module")
def fitted(real_log):
    return fit(CONFIG, real_log)


def travel(log: RobotLog) -> tuple[float, float, float]:
    """End-of-run totals: the IMU's heading change and both tracking wheels' rotation."""
    return (
        log["imu10_deg"][-1] - log["imu10_deg"][0],
        (log["r11_cdeg"][-1] - log["r11_cdeg"][0]) / 100,
        (log["r12_cdeg"][-1] - log["r12_cdeg"][0]) / 100,
    )


# --- the log format ---------------------------------------------------------------------


def test_columns_follow_the_config():
    columns = columns_for(CONFIG)
    assert columns[:3] == ["time_ms", "battery_mv", "battery_ma"]
    assert columns[3:11] == [
        "m1_cmd_mv", "m1_cmd_rpm", "m1_brake", "m1_deg", "m1_rpm", "m1_ma", "m1_mv", "m1_temp",
    ]  # fmt: skip
    assert columns[-6:] == ["imu10_deg", "r11_cdeg", "r12_cdeg", "d13_mm", "d13_conf", "d13_size"]


def test_log_round_trip_and_extraction(real_log, tmp_path):
    again = RobotLog.read(real_log.write(tmp_path / "log.csv"))
    assert list(again.columns) == list(real_log.columns)
    for name, values in real_log.columns.items():
        np.testing.assert_allclose(again[name], values, rtol=1e-5, equal_nan=True)
    # Cut out of console output: timestamps, other prints and a garbled line around it.
    lines = real_log.to_csv().splitlines()
    console = ["[   0.10] starting", "[   9.90] " + BEGIN]
    console += [f"[   9.90] {line}" for line in lines[:50]]
    console += ["[   9.91] 12,garbled", f"[   9.91] {END}", "[   9.95] done"]
    cut = RobotLog.parse("\n".join(console))
    assert len(cut) == 49 and cut.skipped_lines == 1
    assert cut.ports("m") == [1, 2, 3, 4, 5, 6] and cut.ports("imu") == [10]
    with pytest.raises(ValueError, match="no robot log"):
        RobotLog.parse("nothing here")
    # Captured with Windows PowerShell's `>`: UTF-16 with a byte-order mark.
    (tmp_path / "ps.txt").write_text("\r\n".join(console), encoding="utf-16")
    assert len(RobotLog.read(tmp_path / "ps.txt")) == 49


# --- the routine ------------------------------------------------------------------------


def test_routine_voltages_follow_the_kinematics():
    launch = Step("launch", 1.0, forward=1.0)
    mv = motor_millivolts(CONFIG, launch)
    assert mv == {1: 12000, 2: 12000, 3: 12000, 4: -12000, 5: -12000, 6: -12000}  # raw
    spin = motor_millivolts(CONFIG, Step("spin", 1.0, turn=0.5))
    assert spin[1] == -6000 and spin[4] == -6000  # left back, right forward (raw reversed)
    plan = schedule(CONFIG, SHORT)
    assert [t for t, _, _ in plan][:3] == [0, 300, 800]
    assert plan[-1][1].name == "end" and plan[-1][0] == 5000


def test_routine_adds_strafing_for_holonomic_robots():
    xdrive = load_robot(ROBOTS / "xdrive_4m.yaml")
    assert "strafe" in [s.name for s in standard_routine(xdrive)]
    assert "strafe" not in [s.name for s in standard_routine(CONFIG)]


@pytest.mark.parametrize("name", ["full_omni_6m", "mecanum_4m", "xdrive_4m"])
def test_routine_stays_near_its_start(name):
    path = []
    run_routine(load_robot(ROBOTS / f"{name}.yaml"), truth=path)
    assert max(math.hypot(x, y) for x, y, _ in path) < 50  # in: fits a field from its center


# --- replays ------------------------------------------------------------------------------


def test_replay_reproduces_a_log_with_the_same_parameters(real_log):
    rms, sim = compare(CONFIG, real_log, TRUTH)
    assert rms["motor velocity"] < 5  # rpm: the log's own sensor noise
    assert rms["motor current"] < 0.01  # A
    assert rms["heading rate"] < 1.5  # deg/s
    assert rms["tracking wheels"] < 20  # deg/s (scrub and per-device errors in the "real" log)
    wrong, _ = compare(CONFIG, real_log)
    assert wrong["heading rate"] > 5 * rms["heading rate"]


def test_replay_without_logged_commands_uses_measured_voltages(real_log):
    blind = RobotLog({k: v.copy() for k, v in real_log.columns.items()})
    for port in blind.ports("m"):  # e.g. the background logger, told nothing
        blind.columns[f"m{port}_cmd_mv"][:] = blind.columns[f"m{port}_cmd_rpm"][:] = np.nan
    rms, _ = compare(CONFIG, blind, TRUTH)
    assert rms["motor velocity"] < 6 and rms["heading rate"] < 2


def test_battery_resistance_comes_from_the_log(real_log):
    assert battery_resistance(real_log) == pytest.approx(0.15, rel=0.03)


# --- fitting --------------------------------------------------------------------------------


def test_fit_recovers_the_real_parameters(fitted):
    for name in ("wheel.omni.longitudinal_mu", "wheel.omni.lateral_mu"):
        assert fitted.after[name] == pytest.approx(TRUTH[name], rel=0.04), name
    assert fitted.after["wheel.omni.rolling_resistance"] == pytest.approx(0.14, rel=0.06)
    assert fitted.direct["battery.internal_resistance_ohm"] == pytest.approx(0.15, rel=0.03)
    assert fitted.age_ms == 10  # the routine logs readings published 5 ms after a 10 ms sample
    assert fitted.rms_after["heading rate"] < fitted.rms_before["heading rate"] / 5


def test_fitted_model_reproduces_a_run_it_never_saw(fitted):
    held_out = run_routine(CONFIG, HELD_OUT, overrides=TRUTH, seed=2)
    real = travel(held_out)
    default = travel(replay(CONFIG, held_out))
    calibrated = travel(replay(CONFIG, held_out, fitted.overrides))
    heading, vertical, horizontal = (abs(a - b) for a, b in zip(calibrated, real, strict=True))
    assert heading < 3.0  # degrees of total turn
    assert vertical < 10.0 and horizontal < 10.0  # degrees of tracking wheel rotation (~0.2 in)
    assert abs(default[0] - real[0]) > 3 * heading  # the defaults were clearly off


def test_the_fit_finds_the_readings_ages_as_it_goes(fitted):
    """How old the readings were, and what the robot is like, are found together. Judged by
    turns, each held the other back: this fit took twelve steps and 59 replays."""
    assert fitted.iterations <= 6 and fitted.replays <= 26


BALANCED = (BODY[0], BODY[1], BODY[3])  # how far ahead and to the left, and the inertia


def test_a_fit_finds_where_a_robot_balances_and_how_hard_it_is_to_turn():
    """Tipping a robot tells its balance point to half an inch or so, and nothing measures its
    inertia. The way it drives tells both."""
    inertia = 1.15 * CONFIG.body.yaw_inertia_kgm2()
    real = with_values(CONFIG, {BODY[0]: 0.5, BODY[1]: -0.3, BODY[3]: inertia})
    log = run_routine(real, SHORT, overrides=TRUTH, noise="ideal")
    config = with_values(CONFIG, TRUTH)  # (the wheels' friction known already, for speed)
    found = fit_logs(config, [log], [], body=BALANCED)
    assert found.after[BODY[0]] == pytest.approx(0.5, abs=0.03)
    assert found.after[BODY[1]] == pytest.approx(-0.3, abs=0.03)
    assert found.after[BODY[3]] == pytest.approx(inertia, rel=0.01)
    assert found.before == {k: current_value(CONFIG, k) for k in BALANCED}
    # A robot weighed 5% wrong is found to balance elsewhere: how far off the weight may be, given,
    # counts in how certain the values are
    light = with_values(config, {MASS: 0.95 * CONFIG.body.mass_kg})
    alone = fit_logs(light, [log], [], body=BALANCED, max_iterations=4)
    fair = fit_logs(light, [log], [], body=BALANCED, max_iterations=4, doubts={MASS: 1.05})
    assert fair.after == alone.after
    for key in BALANCED:
        assert fair.uncertainty[key] > 1.2 * alone.uncertainty[key]


def test_fit_rejects_unknown_parameters(real_log):
    with pytest.raises(ValueError, match="unknown"):
        fit(CONFIG, real_log, ["wheel.omni.grip"])
    with pytest.raises(ValueError, match="only physics"):
        fit(CONFIG, real_log, ["sensor.imu.scale_error"])


# --- the C++ routine --------------------------------------------------------------------------


def test_example_project_matches_the_generator():
    header, source = generate(CONFIG)
    assert (PROJECT / "include" / "vexsim_calibration.hpp").read_text() == header
    assert (PROJECT / "src" / "vexsim_calibration.cpp").read_text() == source


def test_cpp_routine_logs_what_the_python_routine_logs(build, tmp_path):
    exe = build(PROJECT).executable
    lines = []
    sim = Simulation(CONFIG, program=CppProgram(exe), start=Pose(0, 0, 0), echo=lines.append)
    sim.start("autonomous")
    try:
        assert sim.run_until_finished(20.0)
    finally:
        sim.close()
    log = RobotLog.parse("\n".join(lines))
    assert list(log.columns) == columns_for(CONFIG)
    expected = run_routine(CONFIG)
    assert len(log) == len(expected)
    np.testing.assert_array_equal(log["m1_cmd_mv"], expected["m1_cmd_mv"])
    np.testing.assert_array_equal(log["m1_cmd_rpm"], expected["m1_cmd_rpm"])  # 0: its brake()s
    np.testing.assert_array_equal(log["m4_brake"], expected["m4_brake"])
    rms, _ = compare(CONFIG, log)  # the C++ code ran on the default model
    assert rms["motor velocity"] < 5 and rms["motor current"] < 0.01
    assert rms["heading rate"] < 1.5


def test_the_routine_tells_the_brain_each_motors_cartridge(build):
    """Until the code says, a brain takes a motor for a green one: a blue one's speed and travel
    read a third of what they are. vexsim goes by the robot config's cartridge there, so the robot
    here has others than the code should say, and vexsim says so."""
    gearing = {
        name: gear.model_copy(update={"cartridge": "green"})
        for name, gear in CONFIG.drivetrain.gearing.items()
    }
    drivetrain = CONFIG.drivetrain.model_copy(update={"gearing": gearing})
    other, said = CONFIG.model_copy(update={"drivetrain": drivetrain}), []
    sim = Simulation(other, program=CppProgram(build(PROJECT).executable), echo=said.append)
    sim.start("autonomous")
    try:
        sim.run_until_finished(0.5)
    finally:
        sim.close()
    blue = [line for line in said if "the code declares the blue (600 rpm)" in line]
    motors = [p for g in CONFIG.drivetrain.gearing.values() for p in g.motors]
    assert len(blue) == len(motors) == 6

    # a 5.5 W motor among blue ones is a green one
    _, source = generate(load_robot(ROBOTS / "1239e_six_bar_cad.yaml"))
    ports = re.search(r"MOTORS\[MOTOR_COUNT\] = \{([^}]*)\}", source)[1].split(", ")
    cartridges = re.search(r"CARTRIDGES\[MOTOR_COUNT\] = \{([^}]*)\}", source)[1]
    colors = [c.rsplit("_", 1)[1] for c in re.split(r",\s*", cartridges.strip().strip(","))]
    assert dict(zip(ports, colors, strict=True)) == {
        "7": "BLUE", "8": "GREEN", "10": "BLUE", "13": "BLUE", "14": "BLUE", "15": "GREEN",
    }  # fmt: skip


# --- the command line -----------------------------------------------------------------------


def test_calibration_commands(real_log, tmp_path, capsys):
    project = tmp_path / "project"
    assert main(["calibration-routine", str(ROBOTS / "xdrive_4m.yaml"), str(project)]) == 0
    source = (project / "src" / "vexsim_calibration.cpp").read_text()
    assert '{"strafe", 600, 0,' in source and "imu_reset_blocking(10)" in source
    capsys.readouterr()

    path = real_log.write(tmp_path / "log.csv")
    assert main(["calibrate", str(EXAMPLE_ROBOT), str(path), "--fit", "none"]) == 0
    out = capsys.readouterr().out
    assert "Robot log: 500 rows (5.0 s): 6 motors, 2 rotation sensors, 1 IMU" in out
    assert re.search(r"heading rate \(deg/s\): [\d.]+", out)

    args = ["calibrate", str(EXAMPLE_ROBOT), str(path), "--fit", "wheel.omni.lateral_mu"]
    out_dir = tmp_path / "out"
    assert main([*args, "--max-iterations", "2", "--workers", "1", "--out", str(out_dir)]) == 0
    out = capsys.readouterr().out
    assert "wheel.omni.lateral_mu" in out and "battery.internal_resistance_ohm: 0.15" in out
    overrides = (out_dir / "overrides.yaml").read_text()
    assert re.match(r"overrides:\n  wheel.omni.lateral_mu: 0\.\d+\n  battery", overrides)
    assert (tmp_path / "out" / "simulated.csv").exists()

    assert main(["calibrate", str(EXAMPLE_ROBOT), str(tmp_path / "missing.csv")]) == 1


def test_the_drive_lines_are_the_robots_as_the_fit_found_it(real_log, tmp_path, capsys):
    """How hard an FBLib robot may go round a bend follows from its wheels' sideways grip, which
    the same fit finds: the lines come from the config with that in it, on the command line and in
    the app. Where the fit doesn't find it, they say the limit isn't the robot's."""
    from vexsim.app.calibrate import calibrate

    text = EXAMPLE_ROBOT.read_text(encoding="utf-8")
    robot = tmp_path / "robot.yaml"  # (a robot with no limit of its own)
    robot.write_text(re.sub(r"\n  max_lateral_accel:.*", "", text), encoding="utf-8")
    config = load_robot(robot)
    log = real_log.write(tmp_path / "log.csv")
    grip = "wheel.omni.lateral_mu"
    theirs = "its maxLateralAccel is the config's, not measured on the robot"

    def app(**params) -> dict:
        given = {"robot": str(robot), "log": str(log), "results": str(tmp_path / "results")}
        found = calibrate({**given, "workers": 1, **params}, lambda _: None)
        folder = tmp_path / "results" / found["id"]
        return json.loads((folder / "result.json").read_text(encoding="utf-8"))

    args = ["calibrate", str(robot), str(log), "--workers", "1", "--fit"]
    assert main([*args, grip, "--max-iterations", "3"]) == 0
    out = capsys.readouterr().out
    mu = float(re.search(rf"\n  {re.escape(grip)}: ([\d.]+)", out)[1])
    assert mu == pytest.approx(TRUTH[grip], rel=0.2)  # (the friction it isn't given is off)
    known = with_values(config, {grip: mu, "battery.internal_resistance_ohm": 0.15})
    drive = fit_log(known, real_log)
    assert drive.max_lateral_accel == round(0.5 * mu * 2 / 6 * G_IN_S2, 1)  # two in its middle
    assert f"in place of its own:\n  {drive_cpp(known, drive)}\n" in out and theirs not in out
    fitted = app(fit=[grip], max_iterations=3)["drive"]
    assert fitted["cpp"] == drive_cpp(known, drive) and not fitted["cpp_note"]
    assert fitted["section"] in out

    plain = drive_cpp(config, fit_log(config, real_log))
    assert plain.startswith(".maxLateralAccel = 12.9f,")
    assert main([*args, "none"]) == 0
    assert f"in place of its own:\n  {plain}\n  ({theirs})\n" in capsys.readouterr().out
    compared = app(compare_only=True)["drive"]
    assert (compared["cpp"], compared["cpp_note"]) == (plain, theirs)


def test_a_drive_the_config_says_is_too_weak_doesnt_lose_a_finished_fit(tmp_path):
    """The log doesn't turn the robot, so kT would be the config's, whose robot doesn't move:
    it's left out, as FBLib takes it for 0."""
    from vexsim.app.calibrate import calibrate

    straight = [Step("settle", 0.3), Step("a", 0.8, forward=0.3), Step("b", 0.8, forward=0.7)]
    log = run_routine(CONFIG, straight, noise="ideal").write(tmp_path / "log.csv")
    text = EXAMPLE_ROBOT.read_text(encoding="utf-8")
    robot = tmp_path / "robot.yaml"
    dragged = "overrides:\n  wheel.omni.rolling_resistance: 3.0\n"
    robot.write_text(re.sub(r"\noverrides:.*", "", text) + dragged, encoding="utf-8")
    params = {"robot": str(robot), "log": str(log), "results": str(tmp_path), "compare_only": True}
    found = calibrate(params, lambda _: None)
    drive = json.loads((tmp_path / found["id"] / "result.json").read_text(encoding="utf-8"))[
        "drive"
    ]
    assert not drive["turned"] and ".kA = " in drive["cpp"] and ".kT" not in drive["cpp"]
    assert "kT" not in drive["cpp_note"]


def test_run_writes_a_robot_log(tmp_path, capsys):
    out = tmp_path / "robot.csv"
    program = ROOT / "examples" / "programs" / "tour.py"
    args = ["run", str(EXAMPLE_ROBOT), "--program", str(program), "--headless", "--seconds", "3"]
    assert main([*args, "--robot-log", str(out)]) == 0
    log = RobotLog.read(out)
    assert len(log) == 300 and log.ports("r") == [11, 12]
    assert np.isfinite(log["m1_cmd_mv"]).any()  # the chassis' voltage commands were recorded
