"""Phases 14.4 and 14.5: whole calibration sessions of simulated "real" robots, fitted, and
the team's autonomous checked against the calibrated simulator.

Each "real" robot is a robot config with changes the fit isn't told about (PLAN.md section
16): wheels a little smaller than sold, an IMU 0.25% further off than its config says, omni
friction 0.75, voltage commands capped at rated speed, and the real distance sensors' noise,
range, misses at glancing angles and confidence. The calibration program runs on it in
vexsim, a simulated student working through its menu with the logs going to a stand-in SD
card; ``vexsim calibration collect`` takes them, ``calibrate`` fits them, and every changed
value must come back within its tolerance, the held-out run must match within the sensors'
noise, and ``--apply`` must write the robot config with its comments kept. The robot is team
1239E's six-bar as its CAD has it (examples/robots/1239e_six_bar_cad.yaml: four omni wheels,
two of its six drive motors 5.5 W ones, a tracking wheel, six distance sensors), on the empty
field (examples/fields/v5rc_empty.yaml), as the calibration guide's session is; its distance
sweeps can't tell its sensors' glancing misses yet, as the robot doesn't turn in place
(SWEEPS_TURN_IN_PLACE). The same for ``full_omni_6m`` with its two tracking wheels, on a
practice field with game elements. A robot wired other than its config says stops at the
device check.

Then the autonomous check (14.5): the real six-bar runs L_5P twice on the game's field, from
the team's program (examples/pros_projects/1239e_six_bar_fblib, copied, with vexsim's logger
added as the guide's section 8.1 adds it) and a card, its end measured with tape as a team
would; ``vexsim calibration check-auton`` passes the calibrated config and fails the default
one, at the marks the team sets in its .vexsim/calibration.yaml.

These take minutes (each session is about 5 minutes of the robot's time, then the fit):
they're marked ``session``, which pytest leaves out unless asked (pytest -m session); CI
runs them in a job of their own.
"""

import math
import shutil
from pathlib import Path
from typing import NamedTuple

import pytest

from tests.conftest import ROOT, practice_field
from vexsim.bridge.program import CppProgram
from vexsim.calibration import session_fit
from vexsim.calibration.plan import make_plan
from vexsim.calibration.program import write_program
from vexsim.calibration.report import STAMP
from vexsim.calibration.session import Session
from vexsim.calibration.session_fit import SessionError, calibrate
from vexsim.calibration.student import Student
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.config.loader import validate_robot
from vexsim.runtime.simulation import Simulation

pytestmark = pytest.mark.session

ROBOTS = ROOT / "examples" / "robots"
FIELDS = ROOT / "examples" / "fields"
EMPTY = FIELDS / "v5rc_empty.yaml"
REAL = {  # what the real robots are like, and the fit isn't told
    "wheel.omni.longitudinal_mu": 0.75,
    "wheel.omni.lateral_mu": 0.25,
    "wheel.omni.rolling_resistance": 0.13,
    "motor.voltage_cap": 1.0,
    # the real distance sensors (PLAN.md section 16, phase 14.4): quieter than vexsim's default,
    # further, and missing beams that glance off far away, less sure with distance and angle
    "sensor.distance.long_noise_fraction": 0.003,
    "sensor.distance.short_noise_mm": 1.5,
    "sensor.distance.max_range_mm": 2300.0,
    "sensor.distance.glancing_miss": 0.9,
    "sensor.distance.glancing_deg": 45.0,
    "sensor.distance.glancing_mm": 1500.0,
    "sensor.distance.confidence_per_m": 8.0,
    "sensor.distance.confidence_per_deg": 0.25,
}
UNCHANGED = {  # vexsim's own values, which the real robots share: the fit must keep them
    "motor.natural_free_rpm": 121.0,
    "motor.free_current_a": 0.15,
    "motor.coulomb_fraction": 0.3,
    "motor.velocity_kp": 2.0,
    "battery.internal_resistance_ohm": 0.10,
    "sensor.imu.heading_noise_deg": 0.01,
    "sensor.motor.velocity_noise": 0.005,
}


class Recorded(NamedTuple):
    config: object  # the robot config the team has
    real: object  # the robot as it is
    field: object
    field_path: Path
    session: Path
    truth: dict  # the real devices' tracking wheels, as built (with their own small errors)


def real_robot(config, diameter: float, imu_scale: float, tracking: dict | None = None):
    """``config`` as the robot really is: its wheels ``diameter``, its IMU this far off, its
    tracking wheels where ``tracking`` says, and REAL."""
    wheels = tuple(w.model_copy(update={"diameter_in": diameter}) for w in config.drivetrain.wheels)
    sensors = []
    for s in config.sensors:
        if s.type == "imu":
            s = s.model_copy(update={"scale_error": imu_scale})
        if s.type == "rotation" and tracking and s.port in tracking:
            s = s.model_copy(
                update={"tracking_wheel": s.tracking_wheel.model_copy(update=tracking[s.port])}
            )
        sensors.append(s)
    return config.model_copy(
        update={
            "drivetrain": config.drivetrain.model_copy(update={"wheels": wheels}),
            "sensors": tuple(sensors),
            "overrides": {**config.overrides, **REAL},
        }
    )


def without_pieces(field):
    """The field as the session runs on it: the plan says to clear the game pieces off."""
    return field.model_copy(
        update={"elements": tuple(e for e in field.elements if e.type != "piece")}
    )


def record(build, folder: Path, config, real, field, tests=None, problems=()) -> tuple[Path, dict]:
    """The calibration program on the real robot, a student running ``tests`` (all of the
    session's, by default) and finding the ``problems`` it should; the card's folder, and
    the real tracking wheels as built."""
    plan = make_plan(config, field, workers=4)
    program = folder / "program"
    write_program(config, plan, program)
    executable = build(program).executable
    sd = folder / "card"
    student = Student(plan, config, tests or [k for k, _, _ in plan.session()])
    sim = Simulation(
        real,
        program=CppProgram(executable, env={"VEXSIM_SD_DIR": str(sd)}),
        field=field,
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
    assert student.error is None and student.problems == list(problems)
    truth = {}
    for port, device in sim.sensors.devices.items():
        if device.kind == "rotation" and device.tracking:
            mount = (device.rel + sim.robot.cg_offset) / 0.0254
            truth[port] = {"diameter_in": 2 * device.radius / 0.0254, "pos_in": tuple(mount)}
    return sd, truth


def recorded(
    build, tmp_path_factory, name, robot_file, field_path, diameter, imu_scale, tracking=None
):
    folder = tmp_path_factory.mktemp(name)
    config = load_robot(ROBOTS / robot_file)
    field = without_pieces(load_field(field_path))
    real = real_robot(config, diameter, imu_scale, tracking)
    sd, truth = record(build, folder, config, real, field)
    session = folder / "session"
    assert main(["calibration", "collect", str(session), "--from", str(sd)]) == 0
    return Recorded(config, real, field, field_path, session, truth)


SIX_BAR = "1239e_six_bar_cad.yaml"
SIX_BAR_WHEELS = 2.70  # its wheels' real size: sold as 2.75 in
SIX_BAR_IMU = -0.0182  # its IMU's real scale error: its config says -0.015714 (the code's 354.343)


@pytest.fixture(scope="module")
def six_bar(build, tmp_path_factory):
    return recorded(build, tmp_path_factory, "six_bar", SIX_BAR, EMPTY, SIX_BAR_WHEELS, SIX_BAR_IMU)


@pytest.fixture(scope="module")
def omni(build, tmp_path_factory):
    tracking = {11: {"diameter_in": 2.03, "pos_in": (0.0, -1.75)}, 12: {"pos_in": (-3.3, 0.0)}}
    return recorded(
        build,
        tmp_path_factory,
        "omni",
        "full_omni_6m.yaml",
        practice_field(tmp_path_factory.mktemp("fields")),
        3.21,
        0.004,
        tracking,
    )


def fitted(robot: Recorded):
    return calibrate(robot.config, Session.open(robot.session), robot.field, workers=4)


@pytest.fixture(scope="module")
def fit_six_bar(six_bar):
    return fitted(six_bar)


@pytest.fixture(scope="module")
def fit_omni(omni):
    return fitted(omni)


def found(calibration) -> dict:
    return {v.key: v for v in calibration.values()}


def check_values(calibration, expected: dict) -> None:
    values = found(calibration)
    wrong = []
    for key, truth in expected.items():
        v = values[key]
        if not (v.pinned and abs(v.after - truth) <= v.tolerance):
            wrong.append(
                f"{key}: {v.after:g} +/- {v.uncertainty:.3g} for {truth:g} (tol {v.tolerance:.3g})"
            )
    assert not wrong, "\n".join(wrong)


def common(config, diameter: float, imu_scale: float) -> dict:
    imu = next(s.port for s in config.sensors if s.type == "imu")
    return {
        **{f"wheels.{g}.diameter_in": diameter for g in config.drivetrain.gearing},
        f"sensors.{imu}.scale_error": imu_scale,
        "wheel.omni.longitudinal_mu": 0.75,
        "wheel.omni.lateral_mu": 0.25,
        "wheel.omni.rolling_resistance": 0.13,
        "motor.voltage_cap": 1.0,
        **UNCHANGED,
    }


DISTANCE = {
    key: REAL[key]
    for key in (
        "sensor.distance.long_noise_fraction",
        "sensor.distance.max_range_mm",
        "sensor.distance.glancing_miss",
        "sensor.distance.glancing_deg",
        "sensor.distance.glancing_mm",
        "sensor.distance.confidence_per_m",
        "sensor.distance.confidence_per_deg",
    )
}


# --- 1239E's six-bar ---------------------------------------------------------------------------

# What the session can't yet tell of this robot. The distance sweeps' fit takes the robot to
# turn on its spot, but the six-bar, on four omni wheels with its weight 0.19 in behind their
# middle, turns slowly about a point some 3 in behind its middle (with its weight on the middle,
# it turns in place): what each sensor should have read is off by up to inches, its glancing
# misses come out at 0.68 for 0.9, and the report says the sensor on port 4 reads 9% off, where
# it is just where the config says. The plan allows for the wander (plan.SPIN_DRIFT_IN); the
# sweeps' fit doesn't follow it.
SWEEPS_TURN_IN_PLACE = (
    "the sweeps' fit takes the robot to turn on its spot, where the six-bar's middle wanders 3 in"
)


def test_six_bar_session_recovers_each_hidden_value(fit_six_bar, six_bar):
    """Every value but the glancing misses (above): those the next test checks."""
    tracking = six_bar.truth[9]  # its one tracking wheel, forward: its size, and how far across
    distance = {k: v for k, v in DISTANCE.items() if k != "sensor.distance.glancing_miss"}
    check_values(
        fit_six_bar,
        {
            **common(six_bar.config, SIX_BAR_WHEELS, SIX_BAR_IMU),
            **distance,
            "sensors.9.tracking_wheel.diameter_in": tracking["diameter_in"],
            "sensors.9.tracking_wheel.pos_in": tracking["pos_in"][1],  # across its wheel: y
        },
    )
    assert [w for w in fit_six_bar.warnings if "distance sensor on port 4 " not in w] == []


@pytest.mark.xfail(strict=True, reason=SWEEPS_TURN_IN_PLACE)
def test_six_bar_sweeps_recover_the_glancing_misses_and_every_sensor_reads_true(fit_six_bar):
    glancing = "sensor.distance.glancing_miss"
    check_values(fit_six_bar, {glancing: REAL[glancing]})
    assert not fit_six_bar.warnings


def test_six_bar_held_out_run_matches_within_the_sensors_noise(fit_six_bar):
    held = fit_six_bar.held_out
    assert held is not None and held.run.endswith("arc.csv")
    assert held.matches, (held.rms, held.noise)


def test_six_bar_apply_writes_the_config_with_its_comments(
    fit_six_bar, six_bar, tmp_path, monkeypatch, capsys
):
    robot = tmp_path / SIX_BAR
    shutil.copy(ROBOTS / SIX_BAR, robot)
    before = robot.read_text(encoding="utf-8")
    monkeypatch.setattr(session_fit, "calibrate", lambda *args, **kwargs: fit_six_bar)
    args = ["calibrate", str(robot), str(six_bar.session), "--field", str(six_bar.field_path)]
    assert main([*args, "--apply"]) == 0
    out = capsys.readouterr().out
    assert "matches within the sensors' noise" in out and "drive: {kS:" in out
    after = robot.read_text(encoding="utf-8")
    for line in before.splitlines():
        if line.strip().startswith("#"):
            assert line.strip() in after
    assert f"{STAMP}session on" in after
    report = validate_robot(str(robot))
    assert report.ok, report.issues
    config = report.config
    values = found(fit_six_bar)
    for side, gear in config.drivetrain.gearing.items():  # each side's wheels, its own size
        wheels = {w.diameter_in for w in config.drivetrain.wheels if w.name in gear.wheels}
        assert wheels == {values[f"wheels.{side}.diameter_in"].after}, side
    assert config.overrides["motor.voltage_cap"] == 1.0
    assert config.overrides["wheel.omni.longitudinal_mu"] == pytest.approx(0.75, rel=0.05)
    assert config.overrides["sensor.distance.beam"] == "cone"  # its own override, kept
    imu = next(s for s in config.sensors if s.type == "imu")
    assert imu.scale_error == pytest.approx(SIX_BAR_IMU, abs=0.0005)
    folder = six_bar.session / "report"
    assert {"report.md", "changes.yaml"} <= {p.name for p in folder.iterdir()}
    assert "matches" in (folder / "report.md").read_text(encoding="utf-8")


# --- full_omni_6m, with two tracking wheels -------------------------------------------------


def test_omni_session_recovers_each_hidden_value(fit_omni, omni):
    forward, sideways = omni.truth[11], omni.truth[12]
    check_values(
        fit_omni,
        {
            **common(omni.config, 3.21, 0.004),
            **DISTANCE,
            "sensors.11.tracking_wheel.diameter_in": forward["diameter_in"],
            "sensors.11.tracking_wheel.pos_in": forward["pos_in"][1],  # across its wheel: y
            "sensors.12.tracking_wheel.pos_in": sideways["pos_in"][0],  # x
        },
    )
    assert fit_omni.tracking[11]["pos_in"][1] == pytest.approx(forward["pos_in"][1], abs=0.1)
    assert fit_omni.tracking[12]["pos_in"][0] == pytest.approx(sideways["pos_in"][0], abs=0.1)


def test_omni_held_out_run_matches_within_the_sensors_noise(fit_omni):
    held = fit_omni.held_out
    assert held is not None and held.matches, (held.rms, held.noise)
    assert "tracking wheels" in held.rms


# --- a robot wired other than its config says ---------------------------------------------------


def test_a_free_spin_with_5_5w_motors_fits_the_11w_ones(build, tmp_path):
    """Phase 17.3: 1239E's six-bar robot, two of whose six drive motors are 5.5 W ones, on its
    side for the free spin. The fit takes the 11 W motors' readings alone (a 5.5 W motor's
    numbers are another group's): it finds the cap the real robot's firmware puts on their
    voltage commands, keeps vexsim's own motor values, which the real robot shares, and says
    it left the 5.5 W motors out. Their 8 V drive would otherwise read as a cap."""
    config = load_robot(ROBOTS / SIX_BAR)
    field = load_field(EMPTY)
    real = config.model_copy(update={"overrides": {**config.overrides, "motor.voltage_cap": 1.0}})
    sd, _ = record(build, tmp_path, config, real, field, tests=["device_check", "free_spin"])
    folder = tmp_path / "session"
    assert main(["calibration", "collect", str(folder), "--from", str(sd)]) == 0
    run, log = Session.open(folder).logs("free_spin")[-1]
    group, rated = session_fit.spun_motors(config)
    assert group == "motor" and sorted(rated) == [7, 10, 13, 14]  # 15 and 8 are the 5.5 W ones
    found, step = session_fit.fit_free_spin(config, log, run=run, workers=4)
    assert found["motor.voltage_cap"] == pytest.approx(1.0, abs=0.02)
    values = {v.key: v for v in step.values}
    for key in ("motor.natural_free_rpm", "motor.free_current_a", "motor.coulomb_fraction"):
        value = values[key]
        assert abs(value.after - UNCHANGED[key]) <= value.tolerance, (key, value)
    assert not any(key.startswith("motor_5_5w.") for key in found)
    assert any("5.5W motors are left out" in note for note in step.notes)


def test_a_miswired_robot_stops_at_the_device_check(build, tmp_path):
    config = load_robot(ROBOTS / SIX_BAR)
    field = load_field(EMPTY)
    gearing = dict(config.drivetrain.gearing)
    gearing["right"] = gearing["right"].model_copy(update={"motors": (8, -7, 10)})  # 7 reversed
    sensors = tuple(  # the left and right distance sensors, ports 3 and 5, in each other's ports
        s.model_copy(update={"port": {3: 5, 5: 3}[s.port]})
        if s.type == "distance" and s.port in (3, 5)
        else s
        for s in config.sensors
    )
    wired = config.model_copy(
        update={
            "drivetrain": config.drivetrain.model_copy(update={"gearing": gearing}),
            "sensors": sensors,
        }
    )
    found = ["motor 7 runs backward: make it -7", "ports 3 and 5 are swapped"]
    sd, _ = record(build, tmp_path, config, wired, field, tests=["device_check"], problems=found)
    session = tmp_path / "session"
    assert main(["calibration", "collect", str(session), "--from", str(sd)]) == 0
    with pytest.raises(SessionError) as caught:
        calibrate(config, Session.open(session), field)
    problems = str(caught.value)
    assert "motor 7 runs backward" in problems and "ports 3 and 5 are swapped" in problems


def test_tolerances_are_finite_for_every_value(fit_six_bar):
    for v in fit_six_bar.values():
        assert math.isfinite(v.tolerance), v.key


# --- 14.5: the autonomous check ----------------------------------------------------------------

PROGRAM = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"  # never edited: copied
GAME_FIELD = FIELDS / "v5rc_override.yaml"  # the routine's: it scores on the goals
ROUTINE = "L_5P"  # left5pin(), as the selector lists it
# About one run of L_5P in fourteen, real or simulated, goes the other way round one of the
# routine's turns and ends 5 or 6 degrees off. Among the check's default three simulated runs one
# such run can fail a 2 degree mark on its own (two of eight fits within a few parts in 10^4 of
# this session's did), and so can a real one (seed 13 does on Linux). So the check simulates
# seeds 0 to 11, and the team's heading mark is 4 degrees; the real robot's two runs are seeds
# the check doesn't simulate. The default config still fails, through the run.
CHECK_SEEDS = 12
REAL_SEEDS = (12, 13)
# vexsim's logger in the team's src/main.cpp, as the calibration guide's section 8.1 adds it:
# each addition after the line it follows. FBLib's pose is logged as LemLib has poses
# (degrees clockwise from +y); the log is named as the selector names the routine it picked.
LOGGER_LINES = (
    ('#include "main.h"\n', '#include "vexsim_log.hpp"\n'),
    (
        '\tFBLIB::simulator::group("");\n',
        "\n"
        "\t// vexsim's logger: FBLib's pose, logged with everything else\n"
        '\tvexsim_log::pose("fblib", [] {\n'
        "\t\tFBLIB::Pose p = chassis.getPose();\n"
        "\t\treturn vexsim_log::Pose{p.x, p.y, FBLIB::stdRadToVexDeg(p.theta)};\n"
        "\t});\n",
    ),
    (
        "\tif (FBLIB::simulator::runBenchmark(chassis)) return;\n",
        "\n"
        "\t// vexsim's logger: a log of the routine picked, named as the selector lists it\n"
        '\tvexsim_log::start(selector.isSkills() ? "skills" : '
        "selector.getSelected().name.c_str());\n",
    ),
    ("\t runAuton();\n", "\tvexsim_log::stop();  // saves the routine's log\n"),
)


def logged_program(folder: Path) -> Path:
    """The team's program with vexsim's logger in it, as a team adds it (``vexsim logger add``,
    then its src/main.cpp): a copy, in ``folder``."""
    from vexsim.bridge.logger import add_logger, starts_a_log

    project = folder / PROGRAM.name
    shutil.copytree(PROGRAM, project)
    add_logger(project)
    main_cpp = project / "src" / "main.cpp"
    text = main_cpp.read_text(encoding="utf-8")
    for line, added in LOGGER_LINES:
        assert text.count(line) == 1, line
        text = text.replace(line, line + added)
    main_cpp.write_text(text, encoding="utf-8", newline="\n")
    assert starts_a_log(project)
    return project


def run_routine(real, project: Path, seed: int, card: Path, in_cache) -> tuple[float, float, float]:
    """The team's L_5P on the real robot, picked on its selector as at a match, logging to
    ``card``: where it came to rest."""
    from vexsim.app.runspec import (
        RunSpec,
        build,
        check,
        program_factory,
        routine_start,
        simulation_factory,
    )
    from vexsim.calibration.auton import _pose, settle

    spec = RunSpec(
        robot=str(ROBOTS / SIX_BAR),
        program=str(project),
        field=str(GAME_FIELD),
        mode="autonomous",
        start=routine_start(str(project), ROUTINE),  # where its setPose says: placed with care
        env={"FBLIB_AUTON": ROUTINE},  # the selector's pick
        seed=seed,
        sd=str(card),
    )
    prepared = check(spec)
    prepared.config = real  # the robot as it is, not as its config says
    with in_cache():
        executable = build(prepared, log=None)
    make, mode = program_factory(prepared, executable)
    sim = simulation_factory(prepared, make, mode, echo=None)()
    try:
        assert sim.run_until_finished(60.0)
        settle(sim)  # a person measures it once it has stopped
        return _pose(sim)
    finally:
        sim.close()


def test_six_bar_l_5p_passes_with_the_calibrated_config_and_fails_with_the_default(
    fit_six_bar, six_bar, in_cache, tmp_path, monkeypatch, capsys
):
    from vexsim.calibration.auton import tape_marks
    from vexsim.calibration.report import apply_changes, changes

    team = tmp_path / "team"  # the team's workspace, with its pass marks
    (team / ".vexsim").mkdir(parents=True)
    (team / ".vexsim" / "calibration.yaml").write_text(
        "# L_5P ends against a goal, but now and then goes the other way round a turn and ends\n"
        "# 5 degrees off: our heading mark is 4\n"
        "max_distance_in: 2\nmax_heading_deg: 4\n"
    )
    monkeypatch.chdir(team)
    project = logged_program(team)
    default = ROBOTS / SIX_BAR
    calibrated = team / "1239e_six_bar_calibrated.yaml"
    writes = changes(six_bar.config, fit_six_bar)
    text = apply_changes(default.read_text(encoding="utf-8"), writes, "session", "2026-11-01")
    calibrated.write_text(text, encoding="utf-8")
    field = load_field(GAME_FIELD)
    logs, ends = [], []
    for seed in REAL_SEEDS:  # two runs of the real robot
        card = team / f"card_{seed}"
        end = run_routine(six_bar.real, project, seed, card, in_cache)
        (log,) = card.glob("vexsim_*_l_5p.csv")
        logs.append(str(log))
        ends += ["--end", tape_marks(six_bar.config, field, end)]  # to the quarter inch
    args = [*logs, "--program", str(project), "--field", str(GAME_FIELD), *ends]
    args += ["--seeds", str(CHECK_SEEDS)]
    capsys.readouterr()
    with in_cache():
        assert main(["calibration", "check-auton", str(calibrated), *args, "--out", "ok"]) == 0
        passed = capsys.readouterr().out
        assert main(["calibration", "check-auton", str(default), *args, "--out", "not"]) != 0
        failed = capsys.readouterr().out
    marks = team / ".vexsim" / "calibration.yaml"
    assert f"Pass marks: 2 in, 4 degrees ({marks.resolve()})" in passed and "PASSED" in passed
    # uncalibrated, L_5P gets there differently (its wheels, their grip and the motors' cap
    # aren't the real ones, which its open-loop pivot at the start shows): the run fails. Its
    # end is close either way: it backs into a goal, and FBLib's MCL corrects the position.
    assert "FAILED" in failed and "through the run" in failed
    report = (team / "ok" / "report.md").read_text(encoding="utf-8")
    assert "**passes**" in report and f"card_{REAL_SEEDS[0]}/vexsim_0001_l_5p.csv" in report
    assert {"paths.png", "apart.png", "readings.png"} <= {p.name for p in (team / "ok").iterdir()}
