"""Motor, device-clock, benchmark and held-out hardware checks for Phase 21."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

from examples.scripts import hardware_checks as checks
from examples.scripts.hardware_session import FIELD, ROOM_C, STARTS_C, collect, hidden
from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.bench.runner import BenchResult, run_bench
from vexsim.bench.scenario import load_scenario
from vexsim.bridge import cpu
from vexsim.calibration import hardware, session_fit
from vexsim.calibration.log import RobotLog
from vexsim.calibration.session import PROGRAM, Session, add
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics import compiled
from vexsim.physics.motor import BrakeMode, ControlMode, MotorSpec, V5Motor
from vexsim.physics.params import resolve_params
from vexsim.physics.robot import Robot
from vexsim.physics.thermal import MotorThermal, ThermalSpec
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


RATED = (10, 11, 12)  # the example robot's IMU and rotation sensors


def rated(rates=None, ms=80, noise=None, **overrides):
    """Each of ``RATED``'s readings over ``ms``, the code calling ``set_data_rate`` on each as
    ``rates`` has it, by the ms: when they were taken, and what it had after each ms, with when
    it got that."""
    config = load_robot(EXAMPLE_ROBOT).model_copy(update={"overrides": overrides})
    world = World(seed=3)
    robot = world.add_system(Robot(config))
    for group in robot.groups:
        group.set_voltage(8.0)
    suite = SensorSuite(robot, world.rng, noise=noise).attach(world)
    taken, had = {p: [] for p in RATED}, {p: [] for p in RATED}
    for port in RATED:
        device = suite.device(port)

        def measure(us, port=port, measure=device.measure):
            taken[port].append(us // 1000)
            return measure(us)

        device.measure = measure
    for k in range(ms):
        for port in RATED:
            if k in (rates or {}):
                suite.device(port).set_data_rate(rates[k])
        world.run_for(0.001)
        for port in RATED:
            had[port].append((suite.device(port).published_at_us, suite.device(port).value))
    return taken, had


APART = {"sensor.imu.phase": "random", "sensor.rotation.phase": "random"}


@pytest.mark.parametrize("phases", [{}, APART], ids=["together", "random"])
def test_a_data_rate_a_sensor_already_has_changes_nothing(phases):
    """PROS's default is 10 ms. Asked for, it put every sensor in step, and made each reading
    10 ms old when the code got it, not 5."""
    assert rated({23: 10}, **phases) == rated(**phases)


def test_a_data_rate_keeps_each_sensors_own_clock():
    before = rated(**APART)[0]
    phases = {port: taken[0] for port, taken in before.items()}
    assert len(set(phases.values())) > 1
    for rate, period in ((3, 5), (18, 15), (20, 20)):  # in steps of 5 ms, 5 at least
        taken, had = rated({33: rate}, ms=200, **APART)
        for port, phase in phases.items():
            assert [t for t in taken[port] if t < 33] == [t for t in before[port] if t < 33]
            after = [t for t in taken[port] if t >= 33]
            assert set(np.diff(after)) == {period}  # at whole periods from its first reading...
            assert (after[0] - phase) % period == 0 and after[0] - 33 < period
            # ...and the code gets them when it did: every 10 ms, 5 ms after the sensor's own
            got = {us // 1000 for us, _ in had[port][40:] if us}
            assert {t % 10 for t in got} == {(phase + 5) % 10}
            assert min(np.diff(sorted(got))) == (10 if period < 20 else 20)


def test_a_sensor_given_its_old_rate_back_reads_when_it_did():
    """Back at 10 ms on the other 5 ms step, each reading reached the code 5 ms later for good."""
    steady, had = rated(ms=200, **APART)
    for rate in (5, 20):
        for back in range(100, 110):
            taken, got = rated({33: rate, back: 10}, ms=200, **APART)
            for port in RATED:
                assert taken[port][-9:] == steady[port][-9:]
                arrived = [[us for us, _ in reads[port][120:]] for reads in (got, had)]
                assert arrived[0] == arrived[1]


def test_a_reading_is_no_older_than_its_rate_and_latency_make_it():
    for rate, most in ((5, 14), (10, 14), (20, 24)):
        taken, had = rated({0: rate}, ms=100)
        for port in RATED:
            arrivals = sorted({us // 1000 for us, _ in had[port] if us is not None})
            oldest = 0
            for ms in range(40, 100):
                got = max(t for t in arrivals if t <= ms)
                oldest = max(oldest, ms - max(t for t in taken[port] if t + 5 <= got))
            assert oldest == most


def test_a_speed_is_over_the_time_between_its_readings():
    """The first reading after a change of rate can be longer after the last than the new rate."""
    steady = rated(noise="ideal", ms=300)[1][11]
    changed = rated({207: 5}, noise="ideal", ms=300)[1][11]
    for ms in range(200, 300):
        a, b = steady[ms][1].velocity_cdeg_s, changed[ms][1].velocity_cdeg_s
        assert b == pytest.approx(a, rel=0.05)


def test_the_gps_data_rate_is_its_gyros():
    """PROS: it "only applies to IMU on GPS". Its position comes as often as before."""
    from tests.test_gps import STRIP, robot_with_gps

    def positions(rate):
        world = World(seed=3)
        robot = world.add_system(Robot(robot_with_gps()))
        device = SensorSuite(robot, world.rng, field=STRIP).attach(world).device(15)
        if rate:
            device.set_data_rate(rate)
        found = []
        for _ in range(100):
            world.run_for(0.001)
            found.append(device.value)
        return found

    assert positions(5) == positions(None)


def test_cpp_device_rate_messages(build):
    from vexsim.bridge.host import RobotHost

    exe = build(Path(__file__).parent / "cpp/bridge_test").executable
    devices = [(10, "imu", ""), (11, "rotation", ""), (12, "gps", "")]
    rates = [["RATE", "10", "5"], ["RATE", "11", "15"], ["RATE", "12", "25"]]
    # (an IMU has no reading while it calibrates, when PROS refuses it a rate)
    for readings, expected in ((["i 10 0 0"], rates), ([], rates[1:])):
        host = RobotHost(exe, devices, env={"VEXSIM_TEST": "rates"})
        try:
            reply = host.run(0, [*readings, "MODE 1 initialize 0"])
            assert [x for x in reply.commands if x[0] == "RATE"] == expected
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
    report, robot = hardware.identify(
        config, Session.open(session.folder), field=load_field(FIELD), room_c=ROOM_C
    )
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
                assert value == pytest.approx(target, rel=0.03)
    if test == 3:
        assert report["heat"]["starts_c"] == pytest.approx(STARTS_C, abs=0.5)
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


def cap_ranking(succeeds, errors=None, seeds=20):
    """What a benchmark of controllers A and B under both caps says of their ranking.
    ``succeeds(name, cap, seed)``; ``errors``: each controller's final error under each cap."""
    path = ROOT / "examples/scenarios/straight_caps.yaml"
    rows, names = [], []
    for cap in ("none", "rated"):
        for name in "AB":
            names.append(f"{name} [cap={cap}]")
            for seed in range(seeds):
                wobble = 0.3 * math.sin(1.7 * seed + (name == "A"))
                rows.append(
                    dict(
                        seed=seed,
                        localizer="encoders",
                        controller=names[-1],
                        success=succeeds(name, cap, seed),
                        timed_out=False,
                        final_error_in=(errors or {}).get((name, cap), 1.0) + wobble,
                        completion_time_s=2.0 + wobble / 10,
                        loc_error_max_in=1.0,
                        peak_motor_temp_c=30.0,
                    )
                )
    result = BenchResult(path, load_scenario(path), [*range(seeds)], ["encoders"], names, rows=rows)
    return result.cap_ranking()


def test_a_ranking_that_hangs_on_the_cap_says_so():
    said = cap_ranking(lambda name, cap, seed: (name == "A") == (cap == "none"))
    assert "Ranking flips" in said and "encoders / A and encoders / B change places. " in said
    assert said.endswith("none: encoders / A > encoders / B | rated: encoders / B > encoders / A")
    assert "Ranking unchanged by" in cap_ranking(lambda name, cap, seed: name == "A")
    # As many successes, and one is surely nearer under one cap and further off under the other
    errors = {("A", "none"): 0.5, ("A", "rated"): 1.5}
    assert "Ranking flips" in cap_ranking(lambda *_: True, errors)


def test_two_controllers_as_good_as_each_other_dont_flip_a_ranking():
    """With the caps telling, a seed won or lost puts one of two like controllers first: of the
    Override twin's 200 seeds, two in ten batches of 20 "flipped" its ranking, and none of 40."""

    def a_seed_apart(name, cap, seed):
        return seed % 2 == 0 or (seed == 1 and (name == "A") == (cap == "none"))

    said = cap_ranking(a_seed_apart)
    assert "Ranking flips" not in said
    assert "Ranking unchanged but for chance" in said
    assert "encoders / A and encoders / B change places, by no more than chance. " in said


def test_the_straight_run_tells_the_caps_apart():
    """The S-curve never gets near the motors' rated speed, so its trials are the same under both
    caps. Full power across the field is held back by one, and 10 V isn't."""
    straight = run_bench(
        ROOT / "examples/scenarios/straight_caps.yaml",
        [0, 1],
        controllers=[f"Python at {v} V [cap={cap}]" for v in (12, 10) for cap in ("none", "rated")],
        workers=1,
    )
    free, held, *ten = (straight.rows_for("tracking wheels + IMU", c) for c in straight.controllers)
    for a, b in zip(free, held, strict=True):
        assert 0.04 < b["completion_time_s"] - a["completion_time_s"] < 0.12
    numbers = ("completion_time_s", "final_error_in", "energy_j")
    for a, b in zip(*ten, strict=True):
        assert [a[key] for key in numbers] == [b[key] for key in numbers]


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
    log = RobotLog.from_rows(
        ["time_ms", "m1_cmd_mv", "m1_ma"], [[0, 0, 0], [10, 6000, 1000], [20, 6000, 1000]]
    )
    assert hardware.latency([log], 5) == {}
    assert hardware.heat([log], ThermalSpec(), MotorSpec(), 25.0) == ({}, {})


def test_temperature_draw_is_stable_across_paired_trials(tmp_path):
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


def warming(start_c: float, room_c: float, factor: float = 1.0) -> RobotLog:
    """A held motor at 6 V from ``start_c``, as the Heat log records it: the thermal model's
    constants times ``factor``, its temperature read in 5 degree steps, until it reads 55."""
    base, motor = ThermalSpec(), MotorSpec()
    scaled = {k: factor * getattr(base, k) for k in hardware.THERMAL}
    held = MotorThermal(dataclasses.replace(base, ambient_c=room_c, initial_c=start_c, **scaled))
    amps = 6.0 / 12.0 * motor.natural_stall_current_a
    heat_w = amps**2 * motor.reference_voltage_v / motor.natural_stall_current_a
    rows = []
    for ms in range(0, 300_000, 100):
        rows.append([ms, 1000 * amps, 5 * math.floor(held.housing_c / 5)])
        if held.housing_c >= 55:
            break
        for _ in range(10):
            held.step(heat_w, 0.01)
    info = {"port": "1", "initial_c": str(rows[0][2])}
    return RobotLog.from_rows(["time_ms", "m1_ma", "m1_temp"], rows, info)


@pytest.mark.parametrize("factor", [0.6, 1.0])
@pytest.mark.parametrize(
    ("starts", "room"), [((27, 42), 25), ((29.9, 44.9), 25), ((21, 39.9), 20), ((25, 45), 20)]
)
def test_the_heat_fit_finds_where_in_its_step_each_log_started(starts, room, factor):
    """A motor at 27 C reads 25, as one at 29.9 does: taken as where it starts, a true factor of
    1.0 came back as 0.87, or as nothing."""
    logs = [warming(start, room, factor) for start in starts]
    found, about = hardware.heat(logs, ThermalSpec(), MotorSpec(), room)
    assert found, about
    assert about["factor"] == pytest.approx(factor, abs=2 * about["sd"])
    assert about["factor"] == pytest.approx(factor, rel=0.02)
    assert about["starts_c"] == pytest.approx(starts, abs=0.5)
    for key in hardware.THERMAL:
        assert found[f"thermal.{key}"] == pytest.approx(factor * getattr(ThermalSpec(), key), 0.02)


def test_the_heat_fit_is_the_same_on_a_numpy_whose_eigenvalues_are_complex(monkeypatch):
    """NumPy 2.5's eig gives complex numbers, real or not, and the fit stopped with an error."""
    logs = [warming(start, 22.0) for start in (27.3, 42.6)]
    found = hardware.heat(logs, ThermalSpec(), MotorSpec(), 22.0)
    eig = np.linalg.eig
    monkeypatch.setattr(np.linalg, "eig", lambda a: tuple(np.asarray(p, complex) for p in eig(a)))
    assert found[0] and hardware.heat(logs, ThermalSpec(), MotorSpec(), 22.0) == found


def test_the_heat_fit_needs_the_rooms_temperature():
    """In a 20 C room, motors taken to be in one of 25 seem to have 1.2 times the heat constants."""
    logs = [warming(start, 20.0) for start in (25, 45)]
    found, about = hardware.heat(logs, ThermalSpec(), MotorSpec(), None)
    assert not found and "room's temperature" in about["note"]
    _, wrong = hardware.heat(logs, ThermalSpec(), MotorSpec(), 25.0)
    assert wrong["factor"] > 1.15
    assert wrong["sd"] > 0.03  # a degree of room is 4 or 5% of the factor


def checked(tmp_path, *logs, check="passed", config=None):
    """A session with a device check (none, if ``check`` is) and these logs."""
    config = config or load_robot(EXAMPLE_ROBOT)
    session = Session(tmp_path / "session")
    if check:
        info = {"test": "device_check", "check": check}
        first = RobotLog.from_rows(["time_ms", "m1_deg"], [[0, 0], [10, 0]], info)
        if check == "failed":
            first.marks.append((0.0, "to fix: ports 1 and 8 are swapped"))
        logs = (first, *logs)
    for k, log in enumerate(logs):
        log.info = {"program": PROGRAM, "robot": config.name, "ended": "finished", **log.info}
        assert add(session, log, log.to_csv().encode(), f"{k:02}_{log.info['test']}.csv")
    session.save()
    return config, session


@pytest.mark.parametrize(("check", "says"), [("failed", "are swapped"), (None, "no device check")])
def test_a_session_whose_device_check_didnt_pass_is_refused(tmp_path, capsys, check, says):
    """Swapped sensors, or a motor wired backward, would be fitted as if they were right."""
    log = warming(27, 25)
    log.info["test"] = "heat"
    _, session = checked(tmp_path, log, check=check)
    args = ["calibration", "hardware", str(EXAMPLE_ROBOT), str(session.folder), "--room-c", "25"]
    out = tmp_path / "out"
    assert main([*args, "--out", str(out)]) == 1
    said = capsys.readouterr().out
    assert says in said and "T3" not in said and not out.exists()


def turns(port: int, cw: float, ccw: float) -> list[RobotLog]:
    """Ten turns by hand each way, an IMU reading each way this much more than it turned."""
    return [
        RobotLog.from_rows(
            ["time_ms", f"imu{port}_deg"],
            [[0, 0], [5000, way * 3600 * (1 + error)]],
            {"test": "imu_turns", "turns": "10", "condition": "cold"},
        )
        for way, error in ((1, cw), (-1, ccw))
    ]


@pytest.mark.parametrize(
    ("cw", "ccw", "split"), [(-0.0085, -0.0080, False), (-0.009, -0.007, True)]
)
def test_both_commands_split_an_imus_scale_by_the_same_rule(tmp_path, cw, ccw, split):
    """Lining the robot up again is good to about a degree, 0.03% of ten turns: two ways 0.05%
    apart are one scale. (``hardware`` wrote each its own however near, and ``calibrate`` when
    they were one standard deviation apart.)"""
    config, session = checked(tmp_path, *turns(10, cw, ccw))
    report, robot = hardware.identify(config, session)
    runs = session.logs("imu_turns")
    _, _, step = session_fit.fit_imu(config, [], runs)
    fitted = session_fit.with_sensor_values(config, step)
    for one in (robot, fitted):
        imu = next(s for s in one.sensors if s.port == 10)
        ways = (imu.scale_error_cw, imu.scale_error_ccw)
        if split:
            assert ways == pytest.approx((cw, ccw), abs=1e-6)
        else:
            assert ways == (None, None)
            assert imu.scale_error == pytest.approx((cw + ccw) / 2, abs=1e-6)
    assert set(report["imu_by_condition"]) == {"10.cw.cold", "10.ccw.cold"}


def test_an_imus_scale_that_isnt_known_well_isnt_written(tmp_path):
    """Turns that didn't repeat to 0.05%: ``calibrate`` leaves each way open, and ``hardware``
    wrote them, and read the sweeps by them."""
    logs = [log for by in (-0.002, 0.002) for log in turns(10, -0.012 + by, 0.0015 + by)]
    config, session = checked(tmp_path, *logs)
    report, robot = hardware.identify(config, session)
    assert report["tests"]["T7"] == {} and robot == config
    _, _, step = session_fit.fit_imu(config, [], session.logs("imu_turns"))
    assert not any(v.pinned for v in step.values)


def test_what_the_file_says_already_isnt_written_again():
    """A value goes into the file to six digits, and was compared with all of its own."""
    config = load_robot(EXAMPLE_ROBOT)
    found = {
        "T2": {"battery.internal_resistance_ohm": 0.16012345678},
        "T6": {"motor_5_5w.natural_free_rpm": 265.12345678},
    }
    writes = hardware.changes(config, found)
    assert len(writes) == 2
    data = config.model_dump(mode="json", exclude_unset=True)
    for write in writes:
        write.into(data)
    assert hardware.changes(load_robot(data), found) == []


def test_what_is_as_near_the_configs_as_a_test_can_tell_isnt_written():
    """A free speed of 200.2 rpm over the config's 200, and a resistance 1% off, went into the
    file as if something had been found."""
    config = load_robot(EXAMPLE_ROBOT)
    params = resolve_params(config.overrides)
    ohm, small = params.battery.internal_resistance_ohm, params.motor_5_5w
    near = {
        "T2": {"battery.internal_resistance_ohm": 1.02 * ohm},
        "T4": {"motor.command_latency_ms": params.motor.command_latency_ms + 1},
        "T6": {
            "motor_5_5w.natural_free_rpm": 1.005 * small.natural_free_rpm,
            "motor_5_5w.natural_stall_current_a": 0.99 * small.natural_stall_current_a,
        },
    }
    assert hardware.changes(config, near) == []
    assert [f.same for f in hardware.values(config, near)] == [True] * 4  # (the page shows them)
    far = {
        "T2": {"battery.internal_resistance_ohm": 1.2 * ohm},
        "T4": {"motor.command_latency_ms": params.motor.command_latency_ms + 12},
        "T5": {"motor.voltage_cap": 1.0},
        "T6": {"motor_5_5w.natural_free_rpm": 1.03 * small.natural_free_rpm},
    }
    assert len(hardware.changes(config, far)) == 4


def test_what_nobody_measured_stays_unsaid(tmp_path):
    """The six-bar's distance sensors have no scale or offset in its file, so a preset that
    draws each device's error draws theirs. The fitted robot said 0 for each: measured, and
    perfect."""
    config = load_robot(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml")
    config, session = checked(tmp_path, *turns(6, -0.018, -0.018), config=config)
    _, robot = hardware.identify(config, session)
    assert next(s for s in robot.sensors if s.type == "imu").scale_error == -0.018
    before, after = (
        {s.port: s.model_fields_set for s in c.sensors if s.type == "distance"}
        for c in (config, robot)
    )
    assert before == after and not any("scale" in said for said in after.values())
    drawn = [
        SensorSuite(Robot(c), World(seed=3).rng, noise="uncalibrated").device(2).scale
        for c in (config, robot)
    ]
    assert drawn[0] == drawn[1] != 0


def test_apply_writes_what_was_found_and_keeps_every_comment(tmp_path, capsys):
    robot = tmp_path / "robot.yaml"
    robot.write_text(EXAMPLE_ROBOT.read_text(encoding="utf-8"), encoding="utf-8")
    comments = [line for line in robot.read_text(encoding="utf-8").splitlines() if "#" in line]
    _, session = checked(tmp_path, *turns(10, -0.009, -0.007))
    args = ["calibration", "hardware", str(robot), str(session.folder)]
    assert main(args) == 0
    assert "2 change(s) to write" in capsys.readouterr().out
    assert "scale_error_cw" not in robot.read_text(encoding="utf-8")
    assert main([*args, "--out", str(tmp_path / "out"), "--apply"]) == 0
    text = robot.read_text(encoding="utf-8")
    assert all(line in text for line in comments) and hardware.STAMP + "session on" in text
    assert (tmp_path / "out" / "robot.yaml").read_text(encoding="utf-8") == text
    imu = next(s for s in load_robot(robot).sensors if s.type == "imu")
    assert (imu.scale_error_cw, imu.scale_error_ccw) == (-0.009, -0.007)
    capsys.readouterr()
    assert main([*args, "--apply"]) == 0  # again: it says so already
    assert "Nothing to write" in capsys.readouterr().out
    assert robot.read_text(encoding="utf-8") == text


def test_a_session_that_tells_nothing_isnt_a_success(tmp_path, capsys):
    _, session = checked(tmp_path)
    assert main(["calibration", "hardware", str(EXAMPLE_ROBOT), str(session.folder)]) == 1
    assert "none of the tests" in capsys.readouterr().out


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
