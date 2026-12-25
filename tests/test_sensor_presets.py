"""Phase 22. Static draws belong to the robot, sample noise to the run."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from examples.scripts.hardware_session import FIELD, collect
from examples.scripts.sensor_checks import ROUTES, along_one_line, drifts
from tests.conftest import EXAMPLE_ROBOT
from tests.test_gps import robot_with_gps
from vexsim.calibration import session_fit as sf
from vexsim.calibration.log import RobotLog
from vexsim.calibration.report import apply_changes, changes
from vexsim.config import load_field, load_robot
from vexsim.config.field import FieldConfig
from vexsim.core.rng import RngStreams
from vexsim.devices.specs import preset_label, sensor_spec
from vexsim.devices.suite import SensorSuite
from vexsim.physics.robot import Robot
from vexsim.runtime.simulation import Simulation


def configured(**settings):
    base = load_robot(EXAMPLE_ROBOT)
    return base.model_copy(update={"overrides": {**base.overrides, **settings}})


def test_static_errors_use_the_robot_seed_and_preserve_explicit_values():
    config = configured()
    beam = next(s for s in config.sensors if s.type == "distance")
    config = config.model_copy(
        update={
            "sensors": (
                *config.sensors,
                beam.model_copy(update={"port": 14}),
                beam.model_copy(update={"port": 15, "scale": 0.0, "offset_in": 0.25}),
            )
        }
    )

    def sample(robot_seed, run_seed):
        streams = RngStreams(run_seed, robot_seed=robot_seed)
        suite = SensorSuite(Robot(config), streams, noise="uncalibrated")
        a, b, c = map(suite.device, (13, 14, 15))
        assert (a.scale, a.offset_mm) != (b.scale, b.offset_mm)
        assert (c.scale, c.offset_mm) == (0, 6.35)
        wheel = suite.device(11)
        return (wheel.radius, wheel.heading, suite.device(10).scale, a.scale, a.offset_mm)

    assert sample(4, 1) == sample(4, 2) != sample(5, 2)
    mixed = config.model_copy(update={"sensors": (beam.model_copy(update={"noise": "measured"}),)})
    assert "distance 13 measured" in preset_label(mixed, None)
    assert preset_label(config, None) == "default (legacy)"
    assert preset_label(config, "calibrated") == "calibrated"


def test_sensor_noise_only_replay_removes_static_errors():
    config = configured()
    suite = SensorSuite(Robot(config), RngStreams(8), noise="uncalibrated", noise_only=True)
    assert suite.device(11).spec.liftoff_rate_hz == 0
    assert suite.device(10).scale == 1
    beam = suite.device(13)
    assert beam.scale == 0 and beam.offset_mm == 0
    assert beam.period_ms == 1 and not beam.spec.own_clock


def test_signed_diameter_and_scrub_bias():
    config = configured(
        **{"sensor.rotation.diameter_bias": -0.01, "sensor.rotation.scrub_bias": -0.02}
    )
    r = Robot(config)
    wheel = SensorSuite(r, RngStreams(0), noise="ideal").device(11)
    r.qdot[:3] = (1.0, 0.5, 0)
    wheel.integrate(r, 1)
    assert wheel.radius == pytest.approx(0.0254 * 0.99)
    assert wheel.angle == pytest.approx(0.99 / wheel.radius)


def test_liftoff_only_when_a_present_low_element_is_under_the_wheel():
    cfg = configured(**{"sensor.rotation.liftoff_over_elements": "on"})
    field = load_field(
        {
            "elements": [
                dict(
                    type="obstacle",
                    shape="rect",
                    size_in=[1, 1],
                    pos_in=[0, -1.5],
                    solid=False,
                    height_in=0.5,
                    changes=True,
                    name="base",
                )
            ]
        }
    )
    sim = Simulation(cfg, field=field, noise="ideal", echo=None)
    wheel = sim.sensors.device(11)
    sim.robot.qdot[0] = 1
    wheel.integrate(sim.robot, 0.001)
    assert wheel.angle == 0
    sim.arena.set_present("base", False)
    sim.robot.time = 0.1
    wheel.integrate(sim.robot, 0.001)
    assert wheel.angle > 0


def test_imu_temperature_gain_is_optional():
    r = Robot(configured(**{"thermal.initial_c": 45, "sensor.imu.scale_temp_per_c": -0.0001}))
    imu = SensorSuite(r, RngStreams(0), noise="ideal").device(10)
    imu.finish_boot_calibration(0)
    r.heading = math.pi
    assert imu.measure(10000).rotation_deg == pytest.approx(-180 * 0.998)


def test_directional_scale_needs_a_resolved_split():
    c = configured()

    def trace(turn):
        g = RobotLog.from_rows(["time_ms", "imu10_deg"], [[0, 0], [5000, turn]], {"turns": "10"})
        return SimpleNamespace(file="turn.csv"), g

    means, _, step = sf.fit_imu(c, [], [trace(3571.2), trace(-3571.4)])
    assert means[10] == pytest.approx(-0.008, abs=0.0005)
    assert len(step.values) == 1
    means, _, step = sf.fit_imu(c, [], [trace(3567.6), trace(-3574.8)])
    imu = sf.with_sensor_values(c, step).sensors[0]
    assert imu.scale_error_cw == pytest.approx(-0.009)
    assert imu.scale_error_ccw == pytest.approx(-0.007)
    previous = sf.with_sensor_values(c, step)
    _, _, common = sf.fit_imu(previous, [], [trace(3571.2), trace(-3571.2)])
    updated = sf.with_sensor_values(previous, common).sensors[0]
    assert updated.scale_error_ccw == updated.scale_error_cw == -0.008
    np.testing.assert_allclose(
        sf._corrected_turn(np.array([0.0, 3567.6, -7.2]), imu, means[10]), [0, 3600, 0], atol=1e-8
    )


def test_measured_timing_and_explicit_percent_scale():
    cfg = configured()
    sensors = tuple(
        s.model_copy(update={"scale": 0.02, "offset_in": 0}) if s.port == 13 else s
        for s in cfg.sensors
    )
    cfg = cfg.model_copy(update={"sensors": sensors})
    r = Robot(cfg)
    r.place(((72 - 7) * 0.0254 - 1.5, 0, 0))
    sensor = SensorSuite(r, RngStreams(1), noise="measured").device(13)
    assert sensor.spec.period_ms == 36 and sensor.spec.latency_ms == 4
    assert sensor.spec.phase == "random" and sensor.spec.period_jitter_ms == 1
    assert sensor_spec("distance", "spec").long_noise_fraction == 0.025
    values = [sensor.measure(i * 36000) for i in range(1000)]
    assert np.mean(values) == pytest.approx(1530, abs=5)
    assert np.std(values) == pytest.approx(4.5, abs=0.4)


@pytest.mark.parametrize(
    ("mode", "strip", "fix"),
    [
        ("skills", None, True),
        ("autonomous", None, False),
        ("skills", False, False),
        ("autonomous", True, True),
        ("match", None, False),
    ],
)
def test_strip_required_even_for_ideal_gps(mode, strip, fix):
    sim = Simulation(
        robot_with_gps(),
        field=FieldConfig(gps_strip=strip),
        noise="ideal",
        program=SimpleNamespace(autonomous=lambda bot: None),
        echo=None,
    )
    sim.start(mode)
    sim.run_for(0.1)
    value = sim.sensors.device(15).value
    assert bool(value and value.fix) == fix


def test_gps_dead_zone_and_motion_noise():
    r = Robot(robot_with_gps(pos=(0, 0), yaw=0))
    gps = SensorSuite(
        r, RngStreams(3), field=FieldConfig(gps_strip=True), noise="uncalibrated"
    ).device(15)

    def sample(distance, v=0, w=0):
        r.place(((72 - distance) * 0.0254, 0, 0))
        r.qdot[:3] = (v, 0, w)
        return gps.measure(20000)

    assert sample(13.49) is None
    assert sample(13.5).fix
    near = sample(14).error_m
    still = sample(20).error_m
    assert near > sample(17).error_m > still
    assert sample(20, v=1).error_m > still
    assert sample(20, w=-2).error_m > still
    assert not sample(10).fix


@pytest.mark.session
def test_session_fit_writes_resolved_per_port_values(tmp_path):
    config, session = collect(tmp_path / "input")
    field = load_field(FIELD)
    means, _, turn = sf.fit_imu(config, [], session.logs("imu_turns"))
    pushes = session.logs("push")
    _, sweep = sf.fit_distance(config, field, session.logs("sweep_1"), pushes=pushes)
    candidate = sf.with_sensor_values(sf.with_sensor_values(config, turn), sweep)
    result = sf.Calibration(
        config.name, session.folder, [turn, sweep], candidate, {}, {}, {}, means
    )
    raw = (session.folder / "nominal.yaml").read_text(encoding="utf8")
    text = apply_changes(raw, changes(config, result), "phase22", "2026-12-21")
    out = tmp_path / "robot.yaml"
    out.write_text(text, encoding="utf8")
    for robot in (candidate, load_robot(out)):
        by_port = {s.port: s for s in robot.sensors}
        assert by_port[10].scale_error == pytest.approx(-0.008, abs=0.0005)
        assert by_port[10].scale_error_cw == pytest.approx(-0.009, abs=0.0005)
        assert by_port[10].scale_error_ccw == pytest.approx(-0.007, abs=0.0005)
        assert by_port[13].scale == pytest.approx(0.022, abs=0.003)
        assert by_port[13].latency_ms == pytest.approx(18, abs=5)


def test_a_drift_along_a_diagonal_is_along_one_line():
    """x's share and y's can't tell a line at 45 degrees from no line at all: 50% either way."""
    away = np.linspace(-3, 3, 41)
    slanted = np.column_stack([away, -away])
    share, way = along_one_line(slanted)
    assert share == pytest.approx(1) and way == pytest.approx(135)
    even = [(math.cos(a), math.sin(a)) for a in np.linspace(0, 2 * math.pi, 40, endpoint=False)]
    assert along_one_line(even)[0] == pytest.approx(0.5)
    # Along x in some runs and along y in as many: each of them is on an axis, all of them aren't
    crossed = [(3, 0), (-3, 0), (0, 3), (0, -3)] * 10
    assert along_one_line(crossed)[0] == pytest.approx(0.5)


@pytest.fixture(scope="module")
def drift():
    return drifts(range(40), workers=2)


@pytest.mark.session
@pytest.mark.parametrize("name", ROUTES)
def test_40_seed_drift_and_heading(drift, name):
    median, heading = np.median(drift["uncalibrated", name][:, 2:], axis=0)
    assert 1.2 <= median <= 1.8
    assert 0.7 <= heading <= 1
    assert np.median(drift["calibrated", name][:, 2]) < 0.3


@pytest.mark.session
@pytest.mark.parametrize("name", ROUTES)
def test_the_drift_a_device_repeats_is_along_one_line(drift, name):
    """Round a closed path the wheels' own errors cancel, and the IMU's scale error is left: one
    line for every robot. What a lift-off loses is along whichever leg it comes on."""

    def share(case):
        return along_one_line(drift[case, name][:, :2])[0]

    assert share("uncalibrated, no lift-offs") > 0.95 and share("calibrated") > 0.95
    assert share("uncalibrated, random errors only") < 0.8


@pytest.mark.session
@pytest.mark.xfail(strict=True, reason="22.1's mark isn't met: the lift-offs outweigh the IMU")
@pytest.mark.parametrize("name", ROUTES)
def test_the_uncalibrated_drift_is_mostly_along_one_line(drift, name):
    assert along_one_line(drift["uncalibrated", name][:, :2])[0] >= 0.8
