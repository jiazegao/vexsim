"""Phases 14.4 and 14.5: whole calibration sessions of simulated "real" robots, fitted, and
the team's autonomous checked against the calibrated simulator.

Each "real" robot is a robot config with changes the fit isn't told about (PLAN.md section
16): wheels a little smaller than sold, an IMU 0.25% further off than its config says, omni
friction 0.75, a balance point 0.4 in from where its config has it, 10 to 15% more or less yaw
inertia than a uniform plate, rollers that slide faster before they grip, voltage commands capped
at rated speed, and the real distance sensors' noise, range, misses at glancing angles and
confidence. The calibration program runs on it in
vexsim, a simulated student working through its menu with the logs going to a stand-in SD
card; ``vexsim calibration collect`` takes them, ``calibrate`` fits them, and every changed
value must come back within its tolerance, the held-out run must match within the sensors'
noise, and ``--apply`` must write the robot config with its comments kept. The robot is team
1239E's six-bar as its CAD has it (examples/robots/1239e_six_bar_cad.yaml: six omni wheels,
two of its six drive motors 5.5 W ones, a tracking wheel, six distance sensors), on the empty
field (examples/fields/v5rc_empty.yaml), as the calibration guide's session is. The same goes for
that robot on its four corner wheels alone, which nothing holds in its middle: in its sweeps it
turns about a point near its front axle, where one that balanced as its config says would turn
near its back one, and the fit finds that from what the sensors read. With other friction,
another balance point or put down by hand it turns about others. The same tests
cover ``full_omni_6m`` with its two tracking wheels, on a practice field with game elements. A
robot wired other than its config says stops at the device check.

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
import re
import shutil
from pathlib import Path
from types import SimpleNamespace
from typing import NamedTuple

import numpy as np
import pytest

from tests.conftest import ROOT, drawn_six_bar, on_four_wheels, practice_field
from vexsim.bridge.program import CppProgram
from vexsim.calibration import hardware, session_fit
from vexsim.calibration.fit import BODY, with_values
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
    "wheel.omni.lateral_velocity_m_s": 0.03,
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


def real_robot(config, diameter: float, imu_scale: float, tracking=None, body=None):
    """``config`` as the robot really is: its wheels ``diameter``, its IMU this far off, its
    tracking wheels where ``tracking`` says, its ``body`` (how far from where its config has it
    it balances, ahead and to its left, in; and how many times as hard it is to turn), and REAL."""
    if body is not None:
        ahead, left, factor = body
        x, y, height = config.body.cg_in
        inertia = factor * config.body.yaw_inertia_kgm2()
        changed = {"cg_in": (x + ahead, y + left, height), "inertia_kgm2": inertia}
        config = config.model_copy(update={"body": config.body.model_copy(update=changed)})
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


def written(build, folder: Path, config, field):
    """The calibration program for a robot and a field: its plan, and the program built."""
    plan = make_plan(config, field, workers=4)
    write_program(config, plan, folder / "program")
    return plan, build(folder / "program").executable


def record(
    program, folder: Path, config, real, field, tests=None, problems=(), seed=0, put=None
) -> tuple[Path, dict]:
    """The calibration program (``written``) on the real robot, a student running ``tests`` (all
    of the session's, by default) and finding the ``problems`` it should; the card's folder, and
    the real tracking wheels as built. ``put``: how far from each test's spot the student puts
    the robot (in, in, deg)."""
    plan, executable = program
    sd = folder / "card"
    student = Student(plan, config, tests or [k for k, _, _ in plan.session()])
    if put is not None:
        exactly = student._spot
        student._spot = lambda key: SimpleNamespace(
            pose=tuple(a + b for a, b in zip(exactly(key).pose, put, strict=True))
        )
    sim = Simulation(
        real,
        program=CppProgram(executable, env={"VEXSIM_SD_DIR": str(sd)}),
        field=field,
        seed=seed,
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


def recorded(program, folder, config, field_path, diameter, imu_scale, tracking=None, body=None):
    field = without_pieces(load_field(field_path))
    real = real_robot(config, diameter, imu_scale, tracking, body)
    sd, truth = record(program, folder, config, real, field)
    session = folder / "session"
    assert main(["calibration", "collect", str(session), "--from", str(sd)]) == 0
    return Recorded(config, real, field, field_path, session, truth)


SIX_BAR_WHEELS = 2.70  # its wheels' real size: sold as 2.75 in
SIX_BAR_IMU = -0.0182  # its IMU's real scale error: its config says -0.015714 (the code's 354.343)
SIX_BAR_BODY = (0.4, 0.15, 1.15)


@pytest.fixture(scope="module")
def six_bar_file(tmp_path_factory) -> Path:
    """Its robot config before anyone has calibrated it."""
    return drawn_six_bar(tmp_path_factory.mktemp("robots"))


@pytest.fixture(scope="module")
def six_bar_program(build, six_bar_file, tmp_path_factory):
    config = load_robot(six_bar_file)
    return written(build, tmp_path_factory.mktemp("six_bar_program"), config, load_field(EMPTY))


@pytest.fixture(scope="module")
def six_bar(six_bar_program, six_bar_file, tmp_path_factory):
    folder, config = tmp_path_factory.mktemp("six_bar"), load_robot(six_bar_file)
    return recorded(
        six_bar_program, folder, config, EMPTY, SIX_BAR_WHEELS, SIX_BAR_IMU, body=SIX_BAR_BODY
    )


@pytest.fixture(scope="module")
def four_wheels(six_bar_file):
    """The six-bar on its corner wheels alone: it turns about a point inches from its middle."""
    return on_four_wheels(load_robot(six_bar_file))


@pytest.fixture(scope="module")
def four_wheel_program(build, four_wheels, tmp_path_factory):
    folder = tmp_path_factory.mktemp("four_wheel_program")
    return written(build, folder, four_wheels, load_field(EMPTY))


@pytest.fixture(scope="module")
def omni(build, tmp_path_factory):
    tracking = {11: {"diameter_in": 2.03, "pos_in": (0.0, -1.75)}, 12: {"pos_in": (-3.3, 0.0)}}
    folder, config = tmp_path_factory.mktemp("omni"), load_robot(ROBOTS / "full_omni_6m.yaml")
    field_path = practice_field(tmp_path_factory.mktemp("fields"))
    field = without_pieces(load_field(field_path))
    program = written(build, folder, config, field)
    body = (0.4, -0.2, 0.9)
    return recorded(program, folder, config, field_path, 3.21, 0.004, tracking, body)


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


def common(robot: Recorded, diameter: float, imu_scale: float) -> dict:
    config, body = robot.config, robot.real.body
    imu = next(s.port for s in config.sensors if s.type == "imu")
    return {
        "body.cg_in[0]": body.cg_in[0],
        "body.cg_in[1]": body.cg_in[1],
        "body.inertia_kgm2": body.inertia_kgm2,
        "wheel.omni.lateral_velocity_m_s": 0.03,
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


def hidden_in(robot: Recorded) -> dict:
    """What a six-bar's session has to find."""
    tracking = robot.truth[9]  # its one tracking wheel, forward: its size, and how far across
    return {
        **common(robot, SIX_BAR_WHEELS, SIX_BAR_IMU),
        **DISTANCE,
        "sensors.9.tracking_wheel.diameter_in": tracking["diameter_in"],
        "sensors.9.tracking_wheel.pos_in": tracking["pos_in"][1],  # across its wheel: y
    }


def middle_moved(step) -> list[float]:
    """How far the robot's middle moved in each sweep, by the report (in)."""
    moved = [re.search(r"center moved up to ([\d.]+) in", note) for note in step.notes]
    return [float(m[1]) for m in moved if m]


def test_six_bar_session_recovers_each_hidden_value(fit_six_bar, six_bar):
    check_values(fit_six_bar, hidden_in(six_bar))
    assert not fit_six_bar.warnings


def test_a_session_on_four_omni_wheels_recovers_them_too(four_wheel_program, four_wheels, tmp_path):
    """Nothing holds its middle, so it turns about its front axle in its sweeps, 5.5 in from where
    it began, and its config, which balances 0.4 in further back, would have it turn about the
    other one."""
    size = SIX_BAR_WHEELS, SIX_BAR_IMU
    robot = recorded(four_wheel_program, tmp_path, four_wheels, EMPTY, *size, body=SIX_BAR_BODY)
    calibrated = fitted(robot)
    check_values(calibrated, hidden_in(robot))
    step = next(s for s in calibrated.steps if s.readings)
    assert middle_moved(step) == pytest.approx([5.5, 5.5], abs=1)
    assert calibrated.held_out.matches and not calibrated.warnings


def test_six_bar_sweeps_recover_the_glancing_misses_and_every_sensor_reads_true(fit_six_bar):
    step = next(s for s in fit_six_bar.steps if s.readings)
    assert middle_moved(step) == pytest.approx([0.4, 0.4], abs=0.3)  # (its middle wheels hold it)
    assert len(step.runs) == 2
    assert set(step.readings) == {2, 3, 4, 5, 11, 21}
    for port, beam in step.readings.items():
        use = beam.new & np.isfinite(beam.reading) & (beam.angle < session_fit.SQUARE_DEG)
        assert use.sum() >= session_fit.FEW
        assert np.median(abs(beam.reading[use] / beam.true_mm[use] - 1)) < 0.01, port
        # The logger can write both the initial state and first command at t=0.
        # This used to silently skip all six timing and scale estimates.
        assert abs(step.value(f"sensors.{port}.scale").after) < 0.003
        late = step.value(f"sensors.{port}.latency_ms")
        assert late.pinned and abs(late.after - 10) <= 5  # vexsim's own delay
    assert not fit_six_bar.warnings


BEAMS = {
    2: (0.021, 27),
    21: (-0.017, 12),
    3: (0.004, 34),
    5: (0.012, 7),
    4: (-0.024, 19),
    11: (0, 15),
}
WAYS = {  # real robots that turn about other points than the one the fitted drive would
    "slides more": {"wheel.omni.lateral_mu": 0.225, "wheel.omni.rolling_resistance": 0.117},
    "grips more": {"wheel.omni.lateral_mu": 0.275, "wheel.omni.rolling_resistance": 0.143},
    "nose heavy": {"cg_in": (0.25, -0.07, 5.55)},
    "put by hand": {"put": (0.4, -0.5, 0.9)},
}


@pytest.mark.parametrize("way", WAYS)
def test_the_sweeps_need_no_drive_to_say_where_the_robot_was(
    way, four_wheel_program, four_wheels, tmp_path
):
    """Each sensor's own scale and delay come back whatever the friction and balance point of a
    robot on four omni wheels, which nothing here is told: a replay of the drive went wrong with
    friction 2% off, and turned about the other axle with the balance point 0.2 in off."""
    config, field = four_wheels, load_field(EMPTY)
    change = dict(WAYS[way])
    put, cg = change.pop("put", None), change.pop("cg_in", config.body.cg_in)
    real = real_robot(config, SIX_BAR_WHEELS, SIX_BAR_IMU)
    real = real.model_copy(
        update={
            "overrides": {**real.overrides, **change},
            "body": real.body.model_copy(update={"cg_in": cg}),
            "sensors": tuple(
                s.model_copy(update=dict(zip(("scale", "latency_ms"), BEAMS[s.port], strict=True)))
                if s.type == "distance"
                else s
                for s in real.sensors
            ),
        }
    )
    seed = list(WAYS).index(way)
    tests = ["push", "sweep_1", "sweep_2"]
    program = four_wheel_program
    sd, _ = record(program, tmp_path, config, real, field, tests=tests, seed=seed, put=put)
    folder = tmp_path / "session"
    assert main(["calibration", "collect", str(folder), "--from", str(sd)]) == 0
    session = Session.open(folder)
    sweeps = [run for test in tests[1:] for run in session.logs(test)]
    pushes = session.logs("push")  # (which says the field is the size its config says)
    found, step = session_fit.fit_distance(config, field, sweeps, pushes=pushes)
    assert not step.warnings and min(middle_moved(step)) > 4
    for port, (scale, late) in BEAMS.items():
        value, delay = step.value(f"sensors.{port}.scale"), step.value(f"sensors.{port}.latency_ms")
        assert value.pinned and abs(value.after - scale) <= 0.004, (port, value)
        assert delay.pinned and abs(delay.after - late) <= 6, (port, delay)
    for key, truth in DISTANCE.items():
        assert abs(found[key] - truth) <= step.value(key).tolerance, (key, found[key])


def test_the_hardware_fit_needs_no_calibrated_drive_for_the_distance_sensors(six_bar):
    """``vexsim calibration hardware`` on the same session, with the robot's config as it was
    before any fit: it found nothing of the distance sensors there, or, with an IMU's scale off,
    delays of 30 to 54 ms for 18, all certain."""
    session = Session.open(six_bar.session)
    report, robot = hardware.identify(six_bar.config, session, field=six_bar.field)
    assert report["tests"]["T7"] == {6: {"scale_error": pytest.approx(SIX_BAR_IMU, abs=0.0005)}}
    found = report["tests"]["T8"]
    assert set(found) == {2, 3, 4, 5, 11, 21} and "T8" not in report["notes"]
    for port, beam in found.items():
        assert abs(beam["scale"]) <= 0.003 and abs(beam["latency_ms"] - 10) <= 5, port
    imu = next(s for s in robot.sensors if s.port == 6)
    assert imu.scale_error == report["tests"]["T7"][6]["scale_error"]


def test_six_bar_held_out_run_matches_within_the_sensors_noise(fit_six_bar):
    held = fit_six_bar.held_out
    assert held is not None and held.run.endswith("arc.csv")
    assert held.matches, (held.rms, held.noise)


def test_six_bar_apply_writes_the_config_with_its_comments(
    fit_six_bar, six_bar, six_bar_file, tmp_path, monkeypatch, capsys
):
    robot = tmp_path / six_bar_file.name
    shutil.copy(six_bar_file, robot)
    before = robot.read_text(encoding="utf-8")
    monkeypatch.setattr(session_fit, "calibrate", lambda *args, **kwargs: fit_six_bar)
    args = ["calibrate", str(robot), str(six_bar.session), "--field", str(six_bar.field_path)]
    assert main([*args, "--apply"]) == 0
    out = capsys.readouterr().out
    assert "matches within the sensors' noise" in out and "drive: {kS:" in out
    assert (
        "ChassisConfig after any stallTimeoutMs, in place of its own:\n  .maxLateralAccel = " in out
    )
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
    # Its one distance sensor, in one sweep, has few readings to tell its noise by, and meets few
    # glancing beams, and its free spin says little of the motors' velocity loop: these are given
    # for what they are, and pinned down only if that's enough
    few = {
        "sensor.distance.glancing_miss": 0.9,
        "sensor.distance.long_noise_fraction": 0.003,
        "motor.velocity_kp": 2.0,
    }
    for key, truth in few.items():
        value = found(fit_omni)[key]
        assert abs(value.after - truth) < 3 * value.uncertainty, value
    # Nor does one sensor say well how far ahead of its middle the robot turned, which the
    # sideways wheel's place hangs on. The driving runs tell where it balances, and so that too.
    place = found(fit_omni)["sensors.12.tracking_wheel.pos_in"]  # x
    assert "slow spin" in place.note
    expected = {**common(omni, 3.21, 0.004), **DISTANCE}
    check_values(
        fit_omni,
        {
            **{k: v for k, v in expected.items() if k not in few},
            "sensors.11.tracking_wheel.diameter_in": forward["diameter_in"],
            "sensors.11.tracking_wheel.pos_in": forward["pos_in"][1],  # across its wheel: y
            place.key: sideways["pos_in"][0],
        },
    )
    assert fit_omni.tracking[11]["pos_in"][1] == pytest.approx(forward["pos_in"][1], abs=0.1)


def test_the_omni_robot_is_found_from_a_config_that_balances_on_its_other_side(omni):
    """1.7 in behind where the robot balances, on the other side of its middle, so that the fit
    begins with the wrong axle carrying more. It ended 2.2 in behind, certain, and the sideways
    tracking wheel an inch out with it."""
    behind = with_values(omni.config, {BODY[0]: omni.real.body.cg_in[0] - 1.7})
    calibrated = fitted(omni._replace(config=behind))
    values = found(calibrated)
    ahead, left = (values[key] for key in BODY[:2])
    assert ahead.pinned and ahead.after == pytest.approx(omni.real.body.cg_in[0], abs=0.1)
    assert left.pinned and left.after == pytest.approx(omni.real.body.cg_in[1], abs=0.1)
    assert calibrated.held_out.matches


def test_omni_held_out_run_matches_within_the_sensors_noise(fit_omni):
    held = fit_omni.held_out
    assert held is not None and held.matches, (held.rms, held.noise)
    assert "tracking wheels" in held.rms


# --- a robot wired other than its config says ---------------------------------------------------


def test_a_free_spin_with_5_5w_motors_fits_the_11w_ones(six_bar_program, six_bar_file, tmp_path):
    """Phase 17.3: 1239E's six-bar robot, two of whose six drive motors are 5.5 W ones, on its
    side for the free spin. The fit takes the 11 W motors' readings alone (a 5.5 W motor's
    numbers are another group's): it finds the cap the real robot's firmware puts on their
    voltage commands, keeps vexsim's own motor values, which the real robot shares, and says
    it left the 5.5 W motors out. Their 8 V drive would otherwise read as a cap."""
    config = load_robot(six_bar_file)
    field = load_field(EMPTY)
    real = config.model_copy(update={"overrides": {**config.overrides, "motor.voltage_cap": 1.0}})
    tests = ["device_check", "free_spin"]
    sd, _ = record(six_bar_program, tmp_path, config, real, field, tests=tests)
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


def test_a_miswired_robot_stops_at_the_device_check(six_bar_program, six_bar_file, tmp_path):
    config = load_robot(six_bar_file)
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
    tests = ["device_check"]
    sd, _ = record(six_bar_program, tmp_path, config, wired, field, tests=tests, problems=found)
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

GAME_FIELD = FIELDS / "v5rc_override.yaml"  # the routine's: it scores on the goals
ROUTINE = "L_5P"  # left5pin(), as the selector lists it
# L_5P backs into its last goal and comes to rest against it at 90 to 93.5 degrees, by how squarely
# it came in (48 seeds): one run, taped to the quarter inch, can be more than 2 degrees from the
# others' average, so the team's heading mark is 4. And about one run in eight takes a shorter way
# to its second pin, up to 8 in from the others' for two seconds. One of those among the check's
# default three simulated runs would shift their average. So the check simulates seeds 0 to 11;
# the real robot's runs are four seeds it doesn't. The default config fails, through the run.
CHECK_SEEDS = 12
REAL_SEEDS = (12, 13, 14, 15)


def run_routine(
    real, file: Path, project: Path, seed: int, card: Path, in_cache
) -> tuple[float, float, float]:
    """The team's L_5P on the real robot (its config's ``file``), picked on its selector as at a
    match, logging to ``card``: where it came to rest."""
    from vexsim.app.runspec import RunSpec, build, check, program_factory, routine_start
    from vexsim.calibration.auton import _pose, settle
    from vexsim.runtime.simulation import Pose

    spec = RunSpec(
        robot=str(file),
        program=str(project),
        field=str(GAME_FIELD),
        mode="autonomous",
        start=routine_start(str(project), ROUTINE),  # where its setPose says: placed with care
        env={"FBLIB_AUTON": ROUTINE},  # the selector's pick
        seed=seed,
        sd=str(card),
    )
    prepared = check(spec)
    with in_cache():
        executable = build(prepared, log=None)
    make, mode = program_factory(prepared, executable)
    # The robot as it is, not as its config says, and the one that ran the session (its seed: 0).
    # With its sensors' own errors drawn again each run, it ran on another tracking wheel than the
    # one the session measured.
    sim = Simulation(
        real,
        program=make(),
        field=prepared.field,
        seed=seed,
        robot_seed=0,
        start=Pose(*spec.start),
        echo=None,
    )
    sim.start(mode)
    try:
        assert sim.run_until_finished(60.0)
        settle(sim)  # a person measures it once it has stopped
        return _pose(sim)
    finally:
        sim.close()


def test_six_bar_l_5p_passes_with_the_calibrated_config_and_fails_with_the_default(
    fit_six_bar, six_bar, six_bar_file, in_cache, tmp_path, monkeypatch, capsys
):
    from examples.scripts.calibration_guide_pictures import logged_program
    from vexsim.bridge.logger import starts_a_log
    from vexsim.calibration.auton import tape_marks
    from vexsim.calibration.report import apply_changes, changes

    team = tmp_path / "team"  # the team's workspace, with its pass marks
    (team / ".vexsim").mkdir(parents=True)
    (team / ".vexsim" / "calibration.yaml").write_text(
        "# L_5P ends against a goal, at 90 to 93.5 degrees by how squarely it came in:\n"
        "# our heading mark is 4\n"
        "max_distance_in: 2\nmax_heading_deg: 4\n"
    )
    monkeypatch.chdir(team)
    project = logged_program(team)
    assert starts_a_log(project)
    default = six_bar_file
    calibrated = team / "1239e_six_bar_calibrated.yaml"
    writes = changes(six_bar.config, fit_six_bar)
    text = apply_changes(default.read_text(encoding="utf-8"), writes, "session", "2026-11-01")
    calibrated.write_text(text, encoding="utf-8")
    field = load_field(GAME_FIELD)
    logs, ends = [], []
    for seed in REAL_SEEDS:  # the real robot's runs
        card = team / f"card_{seed}"
        end = run_routine(six_bar.real, default, project, seed, card, in_cache)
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
