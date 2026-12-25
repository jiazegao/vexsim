"""Phase 21.1: what 0 V does to a motor (``motor.zero_voltage``), and where HOLD holds
(``motor.hold_target``). Nobody has measured either, so both are settings, their defaults
what vexsim always did; every run and bench says which it used."""

from __future__ import annotations

import json
import os

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT
from vexsim.algorithms.localization.base import Pose
from vexsim.api.devices import Motor
from vexsim.calibration.log import RobotLog
from vexsim.calibration.record import RobotLogger
from vexsim.calibration.replay import replay
from vexsim.cli import main
from vexsim.config import load_robot
from vexsim.physics import compiled
from vexsim.physics.motor import HOLD_TARGET, ZERO_VOLTAGE, BrakeMode, Motor55Spec, MotorSpec
from vexsim.physics.params import assumptions, check_overrides, config_assumptions, resolve_params
from vexsim.runtime.simulation import Simulation

ROBOT = load_robot(EXAMPLE_ROBOT)
DEFAULTS = {"motor.zero_voltage": "brake_mode", "motor.hold_target": "command"}
HEADER = {**DEFAULTS, "motor.voltage_cap": "none"}
COAST, BRAKE, HOLD = BrakeMode.COAST, BrakeMode.BRAKE, BrakeMode.HOLD


def sim_of(overrides: dict | None = None) -> Simulation:
    config = ROBOT.model_copy(update={"overrides": {**ROBOT.overrides, **(overrides or {})}})
    return Simulation(
        config, noise="ideal", record=False, echo=None, drawings=False, start=Pose(-60, 0, 0)
    )


def stop(mode, how, overrides=None, *, push_n=0.0, step="auto"):
    """The example robot at 25 in/s stopped by 0 V or by brake() in ``mode``: how far it rolled
    at most and where it came to rest (in), and, pushed back with ``push_n`` newtons for a
    second after, how far that moved it."""
    with compiled.use(step):
        sim = sim_of(overrides)
        for group in sim.robot.groups:
            group.set_velocity(25 / (3.25 / 2) / group.ratio)
        sim.run_for(0.6)
        x0 = Pose.from_si(sim.robot.pose).x
        for group in sim.robot.groups:
            group.brake_mode = mode
            group.set_voltage(0.0) if how == "0 V" else group.stop()
        furthest = x0
        for _ in range(150):
            sim.run_for(0.01)
            furthest = max(furthest, Pose.from_si(sim.robot.pose).x)
        rest = Pose.from_si(sim.robot.pose).x
        pushed = 0.0
        for _ in range(100 if push_n else 0):
            sim.robot.external_force[:] = (-push_n, 0.0)
            sim.run_for(0.01)
            pushed = max(pushed, rest - Pose.from_si(sim.robot.pose).x)
    return furthest - x0, rest - x0, pushed


# --- the defaults: what vexsim always did -------------------------------------------------------


def test_by_default_0_v_stops_as_the_brake_mode_says_holding_in_hold():
    for mode in BrakeMode:
        assert stop(mode, "0 V") == stop(mode, "brake()") == stop(mode, "0 V", DEFAULTS)
    rolled, rest, _ = stop(HOLD, "0 V")
    assert rest < rolled - 0.3  # pulled back to where it was told
    assert rest < stop(BRAKE, "0 V")[1] - 1.0 < stop(COAST, "0 V")[1] - 3.0


# --- the other settings -------------------------------------------------------------------------


def test_no_hold_brakes_on_0_v_in_hold_while_brake_still_holds():
    no_hold = {"motor.zero_voltage": "no_hold"}
    braked = stop(BRAKE, "0 V")[1]
    assert abs(stop(HOLD, "0 V", no_hold)[1] - braked) < 0.05
    assert stop(COAST, "0 V", no_hold) == stop(COAST, "0 V")  # the other modes as they were
    held = stop(HOLD, "brake()", no_hold, push_n=30)[2]
    assert held < 1.0 < 10.0 < stop(BRAKE, "brake()", no_hold, push_n=30)[2]


def test_short_brakes_and_coast_coasts_whatever_the_mode():
    braked, coasted = stop(BRAKE, "0 V")[1], stop(COAST, "0 V")[1]
    for mode in BrakeMode:
        assert stop(mode, "0 V", {"motor.zero_voltage": "short"})[1] == braked
        assert stop(mode, "0 V", {"motor.zero_voltage": "coast"})[1] == coasted
    # brake() still stops as the brake mode says
    assert stop(COAST, "brake()", {"motor.zero_voltage": "short"})[1] == coasted
    assert stop(BRAKE, "brake()", {"motor.zero_voltage": "coast"})[1] == braked


def test_hold_at_rest_brakes_then_holds_where_it_stopped():
    rolled, rest, _ = stop(HOLD, "brake()", {"motor.hold_target": "rest"})
    assert rolled - rest < 0.05  # no pull back
    assert abs(rest - stop(BRAKE, "brake()")[1]) < 0.1
    # and it holds there
    assert stop(HOLD, "brake()", {"motor.hold_target": "rest"}, push_n=30)[2] < 1.0


def test_hold_starts_when_a_stop_that_holds_follows_one_that_didnt():
    """brake() in HOLD after a 0 V that didn't hold holds from where the robot is then, not
    from where the 0 V found it."""
    with compiled.use("auto"):
        sim = sim_of({"motor.zero_voltage": "no_hold"})
        for group in sim.robot.groups:
            group.set_velocity(25 / (3.25 / 2) / group.ratio)
        sim.run_for(0.6)
        told = Pose.from_si(sim.robot.pose).x
        for group in sim.robot.groups:
            group.brake_mode = HOLD
            group.set_voltage(0.0)
        sim.run_for(0.1)
        braked = Pose.from_si(sim.robot.pose).x  # rolling on, braking
        for group in sim.robot.groups:
            group.stop()
        sim.run_for(1.5)
        rest = Pose.from_si(sim.robot.pose).x
    assert braked > told + 1.0
    assert abs(rest - braked) < 0.5  # held about there, not pulled back to where it was told


# --- both physics steps -------------------------------------------------------------------------


@pytest.fixture(scope="module")
def library():
    found = compiled.library()
    if found is None:
        if os.environ.get("VEXSIM_REQUIRE_CXX"):
            pytest.fail(f"no compiled step: {compiled.reason()}")
        pytest.skip(f"no compiled step: {compiled.reason()}")
    return found


@pytest.mark.parametrize("hold_target", HOLD_TARGET)
@pytest.mark.parametrize("zero_voltage", ZERO_VOLTAGE)
def test_both_steps_agree_on_every_setting(library, zero_voltage, hold_target):
    """Each step of a run taken by both steps from the same state, and compared: 0 V on one
    side and brake() on the other, then brake() after the 0 V, then the modes changed."""
    overrides = {"motor.zero_voltage": zero_voltage, "motor.hold_target": hold_target}
    with compiled.use("check"):
        sim = sim_of(overrides)
        left, right = sim.robot.groups
        for group in (left, right):
            group.set_velocity(20.0)
        sim.run_for(0.3)
        left.brake_mode = right.brake_mode = HOLD
        left.set_voltage(0.0)
        right.stop()
        sim.run_for(0.3)
        left.stop()
        right.set_voltage(0.0)
        sim.run_for(0.2)
        left.brake_mode, right.brake_mode = COAST, BRAKE
        sim.run_for(0.1)
        left.brake_mode = right.brake_mode = HOLD
        sim.run_for(0.2)
        assert sim.robot.step_name == "compiled"


# --- the settings ------------------------------------------------------------------------------


def test_the_settings_are_words_and_the_5_5w_motor_shares_them():
    assert check_overrides({"motor.zero_voltage": "no_hold", "motor.hold_target": "rest"}) == []
    problems = check_overrides({"motor.zero_voltage": "maybe", "motor_5_5w.hold_target": 1})
    assert [key for _, key, _ in problems] == ["motor.zero_voltage", "motor_5_5w.hold_target"]
    assert "must be one of brake_mode, no_hold, short, coast" in problems[0][2]
    assert "zero_voltage" in check_overrides({"motor.zero_volts": "short"})[0][2]  # listed
    with pytest.raises(ValueError, match="motor.zero_voltage must be one of"):
        MotorSpec(zero_voltage="sometimes")
    assert Motor55Spec().zero_voltage == "brake_mode"

    params = resolve_params({"motor.zero_voltage": "no_hold", "motor_5_5w.hold_target": "rest"})
    assert params.motor.zero_voltage == params.motor_5_5w.zero_voltage == "no_hold"
    assert (params.motor.hold_target, params.motor_5_5w.hold_target) == ("command", "rest")
    assert assumptions(params) == {**HEADER, "motor.zero_voltage": "no_hold"}
    assert assumptions(params, {"blue", "5.5w"}) == {
        "motor.zero_voltage": "no_hold",
        "motor.hold_target": "command",
        "motor_5_5w.hold_target": "rest",
        "motor.voltage_cap": "none",
    }
    assert config_assumptions(ROBOT) == HEADER


def test_what_the_firmware_does_goes_for_both_motors():
    """A robot file with only ``motor.voltage_cap``, as a calibration writes it, left its 5.5W
    motors uncapped. The rest is each motor's own."""
    both = {"motor.voltage_cap": 1.0, "motor.command_latency_ms": 12, "motor.velocity_kp": 3.0}
    params = resolve_params(both)
    small, default = params.motor_5_5w, Motor55Spec()
    assert (small.voltage_cap, small.command_latency_ms) == (1.0, 12)
    assert small.velocity_kp == default.velocity_kp != params.motor.velocity_kp
    said = assumptions(params, {"blue", "5.5w"})
    assert said["motor.voltage_cap"] == "rated" and "motor_5_5w.voltage_cap" not in said

    apart = resolve_params(
        {**both, "motor_5_5w.voltage_cap": 0, "motor_5_5w.command_latency_ms": 5}
    )
    assert (apart.motor.voltage_cap, apart.motor_5_5w.voltage_cap) == (1.0, 0)
    assert apart.motor_5_5w.command_latency_ms == 5
    assert assumptions(apart, {"blue", "5.5w"})["motor_5_5w.voltage_cap"] == "none"
    assert resolve_params({"motor_5_5w.voltage_cap": 1.0}).motor.voltage_cap == 0


# --- in a robot log -------------------------------------------------------------------------------


def logged(how, overrides):
    """A log of the example robot at 8 V for 0.6 s and then stopped, in BRAKE, and its config."""
    sim = sim_of(overrides)
    logger = RobotLogger(sim.robot, sim.sensors).attach(sim.world)
    for group in sim.robot.groups:
        group.brake_mode = BRAKE
        group.set_voltage(8.0)
    sim.run_for(0.6)
    for group in sim.robot.groups:
        group.set_voltage(0.0) if how == "0 V" else group.stop()
    sim.run_for(1.0)
    return RobotLog.parse(logger.log().to_csv()), sim.config


@pytest.mark.parametrize("latency", [0, 12])
def test_a_log_tells_brake_from_0_v_and_its_replay_stops_the_same_way(latency):
    """Both were logged as 0 mV, and a replay took either for 0 V: here, coasting."""
    overrides = {"motor.zero_voltage": "coast", "motor.command_latency_ms": latency}
    rolled = {}
    for how in ("0 V", "brake()"):
        log, config = logged(how, overrides)
        driven, stopped = log.time_ms < 600, log.time_ms >= 600
        assert set(log["m1_cmd_mv"][driven]) == {8000} and set(log["m1_cmd_mv"][stopped]) == {0}
        rpm = log["m1_cmd_rpm"]
        assert np.isnan(rpm[driven]).all()
        assert set(rpm[stopped]) == {0} if how == "brake()" else np.isnan(rpm[stopped]).all()
        again = replay(config, log)
        rolled[how] = log["m1_deg"][-1]
        assert again["m1_deg"][-1] == pytest.approx(rolled[how], rel=0.01)
    assert rolled["brake()"] < 0.8 * rolled["0 V"]
    # a log from before says only that it stopped: 0 V, as it was read then
    for port in range(1, 7):
        log.columns[f"m{port}_cmd_rpm"][:] = np.nan
    assert replay(config, log)["m1_deg"][-1] == pytest.approx(rolled["0 V"], rel=0.01)


# --- saying so ------------------------------------------------------------------------------------


def test_the_console_says_once_what_0_v_in_hold_does():
    sim = sim_of()
    assert sim.assumptions == {**HEADER, "sensor.preset": "ideal"}
    first, second, third = Motor(sim, 1), Motor(sim, 2), Motor(sim, 3)
    third.set_brake_mode("brake")
    third.move_voltage(0)
    assert sim.console == []  # only HOLD's is in question enough to say so
    for motor in (first, second):
        motor.set_brake_mode("hold")
        motor.move_voltage(0)
    first.move(0)
    [note] = sim.console
    assert "port 1 told 0 V in HOLD: vexsim holds it where it was when told" in note
    assert "motor.zero_voltage: brake_mode" in note and "docs/models.md" in note

    sim = sim_of({"motor.zero_voltage": "coast"})
    motor = Motor(sim, 4)
    motor.set_brake_mode("hold")
    motor.move_voltage(0)
    [note] = sim.console
    assert "port 4 told 0 V in HOLD: vexsim lets it coast (motor.zero_voltage: coast)" in note


def test_every_run_says_what_it_assumed(capsys):
    assert main(["run", str(EXAMPLE_ROBOT), "--headless", "--seconds", "0.05"]) == 0
    out = capsys.readouterr().out
    assert "assuming motor.zero_voltage: brake_mode, motor.hold_target: command" in out


def test_a_run_record_keeps_what_it_assumed(tmp_path):
    from vexsim.app import runs

    record = runs.RunRecord.model_validate(
        {
            "id": "20261204-120000-abcd", "name": "a run", "created": 0.0,
            "spec": {"robot": "r.yaml"}, "command": "vexsim run r.yaml", "mode": "autonomous",
            "robot": "r", "field": "empty", "duration": 1.0, "ended": "finished",
            "message": None, "pose_error": None, "samples": 1, "assumes": HEADER,
        }
    )  # fmt: skip
    assert json.loads(record.model_dump_json())["assumes"] == HEADER
