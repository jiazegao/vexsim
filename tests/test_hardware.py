"""Motor, device-clock, benchmark and held-out hardware checks for Phase 21."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from examples.scripts import hardware_checks as checks
from examples.scripts.hardware_session import FIELD, collect, hidden
from tests.conftest import EXAMPLE_ROBOT
from vexsim.bridge import cpu
from vexsim.calibration import hardware
from vexsim.calibration.log import RobotLog
from vexsim.calibration.session import Session
from vexsim.config import load_field, load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics import compiled
from vexsim.physics.motor import BrakeMode, ControlMode, MotorSpec, V5Motor
from vexsim.physics.robot import Robot
from vexsim.physics.world import World


@pytest.mark.parametrize("delay", [0, 1, 12, 30])
def test_step_current_and_queued_stop(delay):
    motor = V5Motor("blue", spec=MotorSpec(command_latency_ms=delay))
    motor.set_voltage(6)
    current = []
    for ms in range(delay + 5):
        if ms == 3:
            motor.stop()
        motor.update(0, 0.001)
        current.append(abs(motor.current) > 0)
    assert current == [False] * delay + [True] * 3 + [False] * 2


def test_stop_clears_delayed_motion():
    if compiled.library() is None:
        pytest.skip(compiled.reason())
    with compiled.use("check"):
        r = checks.plant(**{"motor.command_latency_ms": 12, "thermal.initial_c": 54})
        for g in r.groups:
            g.set_voltage(8)
        r.run(0.012)
        assert all(m.current == 0 for m in r.motors.values())
        r.advance(0.001)
        assert all(m.current != 0 for m in r.motors.values())
        for m in r.motors.values():
            m.set_velocity(10)
            m.set_position(5)
            m.disable()
        r.run(0.050)
        assert all(m.command == 0 for m in r.motors.values())


def test_brake_mode_and_current_limit_wait_their_turn_too():
    """They acted at once, ahead of commands sent before them: here the limit, 5 ms after the
    stop, cut the current 7 ms before the motor stopped."""
    motor = V5Motor("blue", spec=MotorSpec(command_latency_ms=12))
    motor.set_voltage(12)
    current = []
    for ms in range(45):
        if ms == 20:
            motor.brake_mode = BrakeMode.HOLD
            motor.stop()
        if ms == 25:
            motor.current_limit_a = 0.5
            assert (motor.brake_mode, motor.current_limit_a) == (BrakeMode.HOLD, 0.5)  # as set
        motor.update(0.1 if ms >= 36 else 0, 0.001)  # pushed off its hold
        current.append(round(abs(motor.current), 6))
    assert current[:12] == [0] * 12 and current[12:32] == [2.5] * 20  # to the stop, 12 ms on
    assert current[32:36] == [0] * 4 and 0 < current[-1] <= 0.5  # held, within its limit


def test_a_disabled_robot_keeps_the_settings_on_their_way():
    motor = V5Motor("blue", spec=MotorSpec(command_latency_ms=12))
    motor.set_voltage(12)
    motor.brake_mode = BrakeMode.BRAKE
    motor.current_limit_a = 1.0
    motor.disable()
    assert motor.requested == (ControlMode.STOPPED, 0.0)
    for _ in range(13):
        assert motor.stopping is BrakeMode.COAST
        motor.update(0, 0.001)
    assert motor.stopping is BrakeMode.BRAKE and motor.effective_current_limit_a == 1.0
    assert motor.current == 0


def test_seeded_phases_do_not_share_a_clock():
    def sample(seed):
        w = World(seed=seed)
        kinds = ("imu", "gps", "distance", "rotation", "motor")
        robot = w.add_system(checks.plant(**{f"sensor.{kind}.phase": "random" for kind in kinds}))
        devices = SensorSuite(robot, w.rng).attach(w)
        w.run_for(0.050)
        return [devices.device(p).published_at_us for p in (1, 2, 3, 4, 5, 6, 11, 12, 13)]

    assert sample(8) == sample(8) != sample(9)
    assert len(set(sample(8)[:6])) > 1


def test_rate_rounds_to_five_but_copies_only_every_ten():
    world = World()
    robot = world.add_system(Robot(load_robot(EXAMPLE_ROBOT)))
    device = SensorSuite(robot, world.rng, noise="ideal").attach(world).device(11)
    times = []
    measure = device.measure

    def record(us):
        times.append(us)
        return measure(us)

    device.measure = record
    device.set_data_rate(7)
    world.run_for(0.009)
    assert times == [5000] and device.value is None
    world.run_for(0.01)
    assert times == [5000, 10000, 15000] and device.published_at_us == 10000
    device.set_data_rate(18)
    assert device.period_ms == 15
    world.run_for(0.016)
    assert times[-1] == 34000 and len(times) == 4


def test_cpp_device_rate_messages(build):
    from vexsim.bridge.host import RobotHost

    exe = build(Path(__file__).parent / "cpp/bridge_test").executable
    host = RobotHost(
        exe, [(10, "imu", ""), (11, "rotation", ""), (12, "gps", "")], env={"VEXSIM_TEST": "rates"}
    )
    try:
        reply = host.run(0, ["MODE 1 initialize 0"])
        assert [x for x in reply.commands if x[0] == "RATE"] == [
            ["RATE", "10", "5"],
            ["RATE", "11", "15"],
            ["RATE", "12", "25"],
        ]
    finally:
        host.close()


def test_seeded_heat_and_temperature_resolution():
    config = load_robot(EXAMPLE_ROBOT)
    r = Robot(config.model_copy(update={"overrides": {"thermal.initial_c": 54.9}}))
    d = SensorSuite(r, World().rng, noise="ideal").device(1)
    assert d.motor.temperature_c == 54.9
    assert d.measure(0).temperature_c == 50
    assert not d.motor.over_temp
    d.motor.thermal.housing_c = 55
    assert d.measure(0).temperature_c == 55 and d.motor.over_temp
    from examples.scripts.hardware_session import nominal

    mixed = Robot(
        nominal().model_copy(
            update={"overrides": {"thermal.initial_c": 40, "thermal_5_5w.initial_c": 56}}
        )
    )
    assert mixed.motors[1].temperature_c == 40
    assert mixed.motors[3].over_temp
    mixed.run(0.12)
    assert mixed.derated_s == pytest.approx(0.12)


def test_documented_replacement_turn_and_shuttle():
    assert [checks.turn(d) for d in (0, 10, 20, 30)] == pytest.approx(
        [5.5, 8.3, 12.7, 18.3], abs=0.5
    )
    assert checks.shuttle(54)[0] == pytest.approx(59.5, abs=0.1)
    assert checks.shuttle(50)[1] == 0


@pytest.fixture(scope="module")
def practice(tmp_path_factory):
    config, session = collect(tmp_path_factory.mktemp("hw") / "session")
    report, robot = hardware.identify(config, Session.open(session.folder), field=load_field(FIELD))
    return config, report, robot


@pytest.mark.session
@pytest.mark.parametrize("test", range(1, 9))
def test_hidden_hardware(practice, test):
    config, report, robot = practice
    expected = hidden(config)
    found = report["tests"][f"T{test}"]
    assert found
    if test == 7:
        assert found[10] == pytest.approx(
            {"scale_error_cw": -0.009, "scale_error_ccw": -0.007}, abs=0.0005
        )
        assert len(report["imu_by_condition"]) == 4
    elif test == 8:
        assert found[13]["latency_ms"] == pytest.approx(18, abs=5)
        assert found[13]["scale"] == pytest.approx(0.022, abs=0.003)
        sensor = next(s for s in robot.sensors if s.port == 13)
        assert sensor.latency_ms == found[13]["latency_ms"]
        assert sensor.scale == found[13]["scale"]
    else:
        for key, value in found.items():
            target = expected.overrides[key]
            if isinstance(value, str):
                assert value == target
            elif test == 4:
                assert value == pytest.approx(target, abs=2)
            else:
                assert value == pytest.approx(target, rel=0.15 if test == 3 else 0.03)
    assert report["missing"] == ["T9", "T10"]


@pytest.mark.session
def test_t9_separate_localization_check():
    profile = {
        "host_kernels_us": dict.fromkeys(cpu.KEYS, 2.0),
        "tasks": [dict(name="FBLib MCL", mean_ms=0.2)],
    }
    info = {"cpu_" + k: "40" for k in cpu.KEYS}
    log = RobotLog(info=dict(info, cpu_source="simulator", localization_us="4200"))
    assert not hardware.processor([log], profile)
    log.info["cpu_source"] = "v5"  # synthetic in-memory protocol fixture only
    team = RobotLog(info=dict(localization_source="v5", localization_us="4200"))
    result = hardware.processor([log], profile, team)
    assert result["factor"] == pytest.approx(20)
    assert result["predicted_localization_us"] == pytest.approx(4000)
    assert result["localization_ratio"] == 21


def held_out(config, curve):
    r = Robot(config)
    left, right = r.group("left"), r.group("right")
    result = []
    for v, w in [(8, 8), (10, 5 if curve else 10), (5, 10 if curve else 5), (0, 0)]:
        left.set_voltage(v)
        right.set_voltage(w)
        for _ in range(45):
            r.run(0.01)
            result.append(r.pose)
    return np.asarray(result)


@pytest.mark.session
@pytest.mark.parametrize("curve", [True, False])
def test_held_out_maneuver_and_position(practice, curve):
    config, _, calibrated = practice
    truth = held_out(hidden(config), curve)

    def errors(c):
        path = held_out(c, curve)
        offset = np.linalg.norm(path[:, :2] - truth[:, :2], axis=1) / 0.0254
        return (
            float(np.max(offset)),
            float(offset[-1]),
            math.degrees(abs(path[-1, 2] - truth[-1, 2])),
        )

    baseline, fit = errors(config), errors(calibrated)
    print(f"Held out {curve=}: peak, end (in) and heading (deg): {baseline} -> {fit}")
    assert fit[0] < 0.25 and fit[1] < baseline[1] and fit[2] < 0.5


def test_cap_comparison_identifies_a_ranking_change():
    from vexsim.bench.runner import BenchResult
    from vexsim.bench.scenario import load_scenario

    path = Path("examples/scenarios/s_curve_caps.yaml")
    loaded = load_scenario(path)
    rows = []
    names = []
    for cap in ("none", "rated"):
        for name in ("A", "B"):
            label = f"{name} [cap={cap}]"
            names.append(label)
            rows.append(
                dict(
                    localizer="encoders",
                    controller=label,
                    success=(name == "A") == (cap == "none"),
                    final_error_in=1.0,
                    completion_time_s=1.0,
                )
            )
    result = BenchResult(path, loaded, [0], ["encoders"], names, rows=rows)
    assert "Ranking flips" in result.cap_ranking()
    rows[2]["success"], rows[3]["success"] = True, False
    assert "Ranking unchanged" in result.cap_ranking()


def test_request_log_precedes_the_actual_current():
    from vexsim.calibration.record import RobotLogger

    world = World()
    robot = world.add_system(checks.plant(**{"motor.command_latency_ms": 12}))
    sensors = SensorSuite(robot, world.rng, noise="replay").attach(world)
    logger = RobotLogger(robot, sensors)
    motor = robot.motors[1]
    motor.set_voltage(8)
    assert motor.command == 0
    assert logger.row(0)[logger.names.index("m1_cmd_mv")] == 8000
    world.run_for(0.012)
    assert motor.current == 0
    world.run_for(0.001)
    assert motor.current != 0


def test_small_samples_cannot_set_latency_or_heat():
    from vexsim.physics.thermal import ThermalSpec

    log = RobotLog.from_rows(
        ["time_ms", "m1_cmd_mv", "m1_ma"], [[0, 0, 0], [10, 6000, 1000], [20, 6000, 1000]]
    )
    assert hardware.latency([log], 5) == {}
    assert hardware.heat([log], ThermalSpec(), MotorSpec()) == {}


def test_temperature_draw_is_stable_across_paired_trials(tmp_path):
    from vexsim.bench.scenario import load_scenario
    from vexsim.bench.trial import _setup

    path = tmp_path / "hot.yaml"
    path.write_text(
        f"""version: 1
name: Hot start
robot: '{Path(EXAMPLE_ROBOT).absolute().as_posix()}'
task: {{type: turn_to_heading, heading: 90}}
randomize:
  params: {{thermal.initial_c: [40, 50]}}
""",
        encoding="utf8",
    )
    loaded = load_scenario(path)

    def draw(seed):
        return Robot(_setup(loaded, seed).config).motors[1].temperature_c

    assert 40 <= draw(1) == draw(1) <= 50
    assert draw(1) != draw(2)


@pytest.mark.session
def test_t10_tape_separates_field_size_and_all_six_beam_biases(tmp_path):
    from examples.scripts.hardware_session import collect_survey

    config, session, tape, hidden_values = collect_survey(tmp_path / "tape")
    report, robot = hardware.identify(config, Session.open(session.folder), tape=tape)
    survey = report["tests"]["T10"]
    assert survey["size_in"] == pytest.approx([143.7, 143.2], abs=0.03)
    assert not survey["missing_ports"]
    assert len(survey["sensors"]) == 6
    for s in robot.sensors:
        if s.port in hidden_values:
            gain, offset = hidden_values[s.port]
            assert s.scale == pytest.approx(gain, abs=0.003)
            assert s.offset_in == pytest.approx(offset, abs=0.08)
            assert survey["sensors"][s.port]["holdout_max_mm"] < 2
