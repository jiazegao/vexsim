"""Phase 4: simulated V5 sensors."""

import copy
import math

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT
from vexsim.config import load_robot
from vexsim.config.yaml_io import load_yaml_file
from vexsim.devices.devices import ray_to_walls
from vexsim.devices.specs import PRESETS, ImuSpec, sensor_spec
from vexsim.devices.suite import SensorSuite
from vexsim.physics.robot import Robot
from vexsim.physics.world import PRIORITY_SENSOR, World
from vexsim.units import in_to_m

ROBOT_DATA = load_yaml_file(EXAMPLE_ROBOT)
IMU, VERTICAL, HORIZONTAL, DISTANCE = 10, 11, 12, 13


def setup(noise="ideal", seed=0, data=None, pose=(0.0, 0.0, 0.0)):
    world = World(seed=seed)
    robot = world.add_system(Robot(load_robot(data or ROBOT_DATA), pose=pose))
    sensors = SensorSuite(robot, world.rng, noise=noise).attach(world)
    return world, robot, sensors


def truth_at_samples(world, robot):
    """Ground truth captured right after each 10 ms sensor sample, so it lines up with
    ideal (zero-latency) readings: a reading is up to one period older than "now"."""
    log = {}

    def capture(w):
        log["pose"] = robot.pose
        log["motor_position"] = {p: m.position for p, m in robot.motors.items()}

    world.every(10, capture, priority=PRIORITY_SENSOR + 1)
    return log


def drive(robot, left, right):
    for name, fraction in (("left", left), ("right", right)):
        group = robot.group(name)
        group.set_velocity(fraction * group.rated_speed)


# --- specs and presets --------------------------------------------------------------------


def test_presets_cover_every_sensor_type():
    from vexsim.config.robot import NOISE_PRESETS

    assert set(PRESETS) == {*NOISE_PRESETS, "replay"}
    assert PRESETS["default"] is PRESETS["legacy"]
    for preset in PRESETS.values():
        assert set(preset) == {"motor", "rotation", "imu", "distance", "gps"}
    ideal = PRESETS["ideal"]
    assert ideal["imu"].scale_error == 0 and ideal["rotation"].diameter_error == 0
    assert PRESETS["harsh"]["imu"].scale_error > PRESETS["default"]["imu"].scale_error


def test_spec_overrides_and_validation():
    assert sensor_spec("imu", "ideal", {"scale_error": 0.02}).scale_error == 0.02
    with pytest.raises(ValueError):
        ImuSpec(period_ms=2.5)
    with pytest.raises(ValueError):
        ImuSpec(scale_error=-0.1)


def test_suite_builds_one_device_per_port():
    _, _, sensors = setup()
    kinds = {port: d.kind for port, d in sensors.devices.items()}
    assert kinds == {
        1: "motor", 2: "motor", 3: "motor", 4: "motor", 5: "motor", 6: "motor",
        IMU: "imu", VERTICAL: "rotation", HORIZONTAL: "rotation", DISTANCE: "distance",
    }  # fmt: skip


def test_robot_config_overrides_reach_the_devices():
    data = copy.deepcopy(ROBOT_DATA)
    data["overrides"] = {"sensor.imu.calibration_s": 3.0, "sensor.rotation.period_ms": 5}
    _, _, sensors = setup("default", data=data)
    assert sensors.device(IMU).spec.calibration_s == 3.0
    assert sensors.device(VERTICAL).period_ms == 5


# --- timing ----------------------------------------------------------------------------------


def test_readings_appear_after_period_and_latency():
    world, _, sensors = setup("default")
    motor = sensors.device(1)  # 10 ms period, 5 ms latency
    assert motor.value is None
    world.run_for(0.004)
    assert motor.value is None  # sampled at t=0, not yet published
    world.run_for(0.002)
    assert motor.value is not None and motor.published_at_us == 5_000


def test_frame_lists_every_device():
    world, _, sensors = setup()
    world.run_for(2.1)
    frame = sensors.frame(world.time)
    assert sorted(frame.motors) == [1, 2, 3, 4, 5, 6]
    assert set(frame.rotation) == {VERTICAL, HORIZONTAL}
    assert frame.imu[IMU] is not None and isinstance(frame.distance[DISTANCE], int)


# --- motor encoders --------------------------------------------------------------------------


def test_motor_encoder_quantization_and_raw_direction():
    world, robot, sensors = setup("default")
    drive(robot, 0.5, 0.5)
    world.run_for(1.0)
    left, right = sensors.device(1).value, sensors.device(4).value
    step = 360 / 300  # blue cartridge: 300 counts per output revolution
    assert left.position_deg / step == pytest.approx(round(left.position_deg / step))
    assert left.position_deg > 0 > right.position_deg  # right motors are reversed (ports -4..-6)
    assert left.velocity_rpm == pytest.approx(300, rel=0.05)
    assert left.current_ma > 0 and left.voltage_mv > 0


def test_motor_encoders_count_wheel_spin_not_ground_travel():
    world, robot, sensors = setup()
    truth = truth_at_samples(world, robot)
    drive(robot, 1.0, 1.0)
    world.run_for(0.1)  # launch: the wheels spin on the tiles
    wheel_travel = math.radians(sensors.device(1).value.position_deg) * 0.75 * in_to_m(3.25) / 2
    assert wheel_travel > 1.1 * truth["pose"][0]


# --- rotation sensors / tracking wheels --------------------------------------------------------


def test_ideal_tracking_wheel_measures_ground_travel():
    world, robot, sensors = setup()
    truth = truth_at_samples(world, robot)
    drive(robot, 0.6, 0.6)
    world.run_for(1.0)
    vertical = sensors.device(VERTICAL)
    travelled = vertical.value.position_cdeg / 36000 * math.pi * in_to_m(2.0)
    assert travelled == pytest.approx(truth["pose"][0], abs=in_to_m(0.01))
    assert abs(sensors.device(HORIZONTAL).value.position_cdeg) < 5  # no sideways motion


def test_horizontal_wheel_sees_sideways_slide():
    world, robot, sensors = setup()
    truth = truth_at_samples(world, robot)
    robot.external_force = np.array([0.0, 30.0])  # shove the robot left
    world.run_for(0.5)
    slide = sensors.device(HORIZONTAL).value.position_cdeg / 36000 * math.pi * in_to_m(2.0)
    assert slide == pytest.approx(truth["pose"][1], rel=0.01)
    assert truth["pose"][1] > 0.05


def test_reversed_rotation_sensor_reads_backwards():
    data = copy.deepcopy(ROBOT_DATA)
    data["sensors"][1]["reversed"] = True
    world, robot, sensors = setup(data=data)
    drive(robot, 0.5, 0.5)
    world.run_for(0.5)
    assert sensors.device(VERTICAL).value.position_cdeg < 0


def test_diameter_error_scales_the_reading():
    world, robot, sensors = setup("ideal", seed=4)
    device = sensors.device(VERTICAL)
    nominal = in_to_m(2.0) / 2
    device.radius = nominal * 1.02  # the real wheel is 2% bigger than configured
    truth = truth_at_samples(world, robot)
    drive(robot, 0.6, 0.6)
    world.run_for(1.0)
    measured = math.radians(device.value.position_cdeg / 100) * nominal
    assert measured / truth["pose"][0] == pytest.approx(1 / 1.02, rel=1e-3)
    assert setup("default", seed=4)[2].device(VERTICAL).radius != nominal  # drawn per device


def test_liftoff_loses_distance():
    data = copy.deepcopy(ROBOT_DATA)
    data["overrides"] = {"sensor.rotation.liftoff_rate_hz": 20.0}
    world, robot, sensors = setup("ideal", data=data)  # overrides apply on top of the preset
    assert sensors.device(VERTICAL).spec.liftoff_rate_hz == 20.0
    drive(robot, 0.6, 0.6)
    world.run_for(1.0)
    travelled = sensors.device(VERTICAL).value.position_cdeg / 36000 * math.pi * in_to_m(2.0)
    assert travelled < 0.8 * robot.pose[0]


@pytest.mark.parametrize("seconds", [0.005, 0.02, 0.15])
def test_a_liftoff_lasts_as_long_as_it_says(seconds):
    """Its end was two times compared for being equal, so half of them took a step more: a fifth
    more of a 5 ms one."""
    data = copy.deepcopy(ROBOT_DATA)
    data["overrides"] = {
        "sensor.rotation.liftoff_rate_hz": 1.0,
        "sensor.rotation.liftoff_duration_s": seconds,
    }
    world, robot, sensors = setup("ideal", data=data)
    wheel, lengths, still, before = sensors.device(VERTICAL), [], 0, 0.0

    def moved(world):
        nonlocal still, before
        if wheel.angle == before:
            still += 1
        elif still:
            lengths.append(still)
            still = 0
        before = wheel.angle

    drive(robot, 0.6, 0.6)
    world.run_for(0.2)
    world.every(1, moved)
    world.run_for(20.0)
    steps = round(seconds * 1000)
    assert len(lengths) > 10 and set(lengths) <= {steps, 2 * steps}  # (twice: another at once)


def test_a_scenarios_liftoff_lasts_as_long_as_it_says():
    data = copy.deepcopy(ROBOT_DATA)
    for start in range(40):
        world, robot, sensors = setup("ideal", data=data)
        drive(robot, 0.6, 0.6)
        world.run_for(0.2 + start / 1000)
        wheel = sensors.device(VERTICAL)
        wheel.lift(robot.time, 0.02)
        before, still = wheel.angle, 0
        for _ in range(30):
            world.run_for(0.001)
            still += wheel.angle == before
        assert still == 20


# --- IMU ----------------------------------------------------------------------------------------


def test_imu_reads_nothing_while_calibrating():
    world, _, sensors = setup("default")
    imu = sensors.device(IMU)
    world.run_for(1.9)
    assert imu.calibrating and imu.value is None
    world.run_for(0.2)
    assert not imu.calibrating and imu.value.rotation_deg == pytest.approx(0.0, abs=0.1)


def test_imu_heading_is_clockwise_positive():
    world, robot, sensors = setup()
    truth = truth_at_samples(world, robot)
    world.run_for(2.1)
    drive(robot, -0.3, 0.3)  # turn left (counter-clockwise)
    world.run_for(1.0)
    reading = sensors.device(IMU).value
    true_ccw = math.degrees(truth["pose"][2])
    assert true_ccw > 30
    assert reading.rotation_deg == pytest.approx(-true_ccw, abs=1e-6)
    assert reading.heading_deg == pytest.approx(360 - true_ccw, abs=1e-6)
    assert reading.gyro_z_deg_s < 0


class StillRobot:
    heading = 0.0


def test_imu_drift_while_still_is_a_few_tenths_per_minute():
    from vexsim.config.robot import ImuConfig
    from vexsim.core.rng import RngStreams
    from vexsim.devices.devices import ImuDevice

    drifts = []
    for seed in range(20):
        rng = RngStreams(seed)
        imu = ImuDevice(
            ImuConfig(type="imu", port=IMU),
            StillRobot(),
            sensor_spec("imu", "default"),
            rng.stream("imu"),
            rng.stream("imu.static"),
        )
        for k in range(6200):  # calibrate for 2 s, then sit still for a minute
            reading = imu.measure(k * 10_000)
        drifts.append(abs(reading.rotation_deg))
    # VEX forum: a few tenths of a degree per minute is normal, under 1 deg/min is good.
    assert max(drifts) < 1.0
    assert np.mean(drifts) > 0.02


def test_moving_during_calibration_ruins_the_heading():
    world, robot, sensors = setup("ideal")
    drive(robot, -0.2, 0.2)  # spinning while the IMU calibrates
    world.run_for(2.0)
    drive(robot, 0, 0)
    world.run_for(1.0)
    still_since = robot.pose[2]
    world.run_for(10.0)
    assert abs(robot.pose[2] - still_since) < 1e-3  # really standing still...
    assert abs(sensors.device(IMU).value.gyro_z_deg_s) > 10  # ...but the IMU "sees" a turn


def test_imu_scale_error_survives_calibration():
    data = copy.deepcopy(ROBOT_DATA)
    data["overrides"] = {"sensor.imu.scale_error": 0.02}
    world, robot, sensors = setup("ideal", seed=2, data=data)
    imu = sensors.device(IMU)
    truth = truth_at_samples(world, robot)
    world.run_for(2.1)
    drive(robot, -0.3, 0.3)
    world.run_for(3.0)
    ratio = -imu.value.rotation_deg / math.degrees(truth["pose"][2])
    assert ratio == pytest.approx(imu.scale, rel=1e-3)
    assert abs(imu.scale - 1) > 0.001


def test_a_measured_imu_scale_error_replaces_the_random_one():
    data = copy.deepcopy(ROBOT_DATA)
    data["sensors"][0]["scale_error"] = 0.002528  # reads 360.91 deg per real turn
    for preset in ("ideal", "harsh"):  # the device's own error, whatever the noise preset
        world, robot, sensors = setup(preset, seed=2, data=data)
        assert sensors.device(IMU).scale == pytest.approx(1.002528)
    world, robot, sensors = setup("ideal", seed=2, data=data)
    truth = truth_at_samples(world, robot)
    world.run_for(2.1)
    drive(robot, -0.3, 0.3)
    world.run_for(3.0)
    turned = math.degrees(truth["pose"][2])
    assert -sensors.device(IMU).value.rotation_deg == pytest.approx(turned * 1.002528, rel=1e-4)


# --- distance sensor ------------------------------------------------------------------------------


def test_ray_to_walls():
    assert ray_to_walls(0, 0, 0, 1.0, 2.0) == pytest.approx(1000)
    assert ray_to_walls(0.5, 0, math.pi, 1.0, 2.0) == pytest.approx(1500)
    assert ray_to_walls(0, 0, math.pi / 4, 1.0, 1.0) == pytest.approx(1000 * math.sqrt(2))
    assert ray_to_walls(2.0, 0, 0, 1.0, 1.0) is None


def test_distance_sensor_measures_the_wall_ahead():
    # Facing +x from 1 m left of the far wall: the sensor sits 7 in ahead of the center.
    half = in_to_m(72)
    world, robot, sensors = setup(pose=(half - 1.0, 0.0, 0.0))
    world.run_for(0.04)
    expected = (1.0 - in_to_m(7)) * 1000
    assert sensors.device(DISTANCE).value == pytest.approx(expected, abs=1)


def test_distance_sensor_range_and_noise():
    world, robot, sensors = setup("default", pose=(0.0, 0.0, 0.0))  # ~1.65 m to the wall
    device = sensors.device(DISTANCE)
    true = device.true_distance_mm()
    readings = [device.measure(0) for _ in range(2000)]
    assert np.mean(readings) == pytest.approx(true, rel=0.005)
    assert np.std(readings) == pytest.approx(0.025 * true, rel=0.1)

    far = setup("default", pose=(-in_to_m(60), 0.0, 0.0))[2].device(DISTANCE)
    assert far.true_distance_mm() > 2000 and far.measure(0) is None


# --- readings that don't come from the field (phase 25.1) --------------------------------------


def with_distance(**settings):
    data = copy.deepcopy(ROBOT_DATA)
    sensor = next(s for s in data["sensors"] if s["type"] == "distance")
    sensor.update(settings)
    data["mechanisms"] = {"lift": {"motors": [7], "cartridge": "red", "range_deg": [0, 720]}}
    return data


def test_occlusion_episodes_have_their_share_and_length():
    occlusion = {"share": 0.3, "samples": 10, "fraction": [0.5, 0.5]}
    world, robot, sensors = setup(data=with_distance(occlusion=occlusion))
    device = sensors.device(DISTANCE)
    true = device.true_distance_mm()
    readings = np.array([device.measure(0) for _ in range(40000)], dtype=float)
    short = np.abs(readings - 0.5 * true) < 1
    assert np.all(short | (np.abs(readings - true) < 1))
    assert short.mean() == pytest.approx(0.3, abs=0.02)
    starts = np.flatnonzero(np.diff(short.astype(int)) == 1)
    assert short.sum() / len(starts) == pytest.approx(10, rel=0.1)  # samples an episode


def test_outside_its_episodes_a_sensor_reads_what_it_would_without_them():
    """The episodes draw from a stream of their own: the readings' noise is the same with
    them as without, so a run with them and one without differ only where they are."""

    def readings(**settings):
        world, robot, sensors = setup("default", seed=3, data=with_distance(**settings))
        device = sensors.device(DISTANCE)
        return np.array([device.measure(0) for _ in range(3000)], dtype=float)

    plain = readings()
    assert np.array_equal(readings(occlusion={"share": 0.0}), plain)
    occluded = readings(occlusion={"share": 0.2})
    differ = occluded != plain
    assert 0.1 < differ.mean() < 0.3
    assert np.all(occluded[differ] < 0.96 * plain[differ] + 60)  # short (up to the noise)


def test_a_mechanism_in_front_of_a_sensor_is_what_it_reads():
    occluder = {"when": {"lift": [100, 200]}, "mm": 140, "size": [10, 12], "confidence": 11}
    world, robot, sensors = setup(data=with_distance(occluders=[occluder]))
    device, lift = sensors.device(DISTANCE), robot.mechanisms["lift"]
    world.run_for(0.1)
    wall = device.value
    assert wall > 1000 and (device.confidence, device.object_size) == (63, 400)
    lift.angle = math.radians(150) / lift.ratio  # raised in front of it
    world.run_for(0.1)
    assert device.value == 140 and device.confidence == 11 and 10 <= device.object_size <= 12
    sizes = set()
    for _ in range(60):
        world.run_for(0.04)
        sizes.add(device.object_size)
    assert sizes == {10, 11, 12}
    lift.angle = math.radians(250) / lift.ratio  # above it again
    world.run_for(0.1)
    assert device.value == wall and (device.confidence, device.object_size) == (63, 400)


def test_glancing_walls_read_short():
    """Past 50 degrees off square a wall reads grazing_50 of its distance, past 60 grazing_60;
    at 35-50 a sensor's glancing_short is the chance it reads it short (phase 25.2)."""
    data = with_distance(glancing_short=[1.0, 0.0])
    data["overrides"] = {"sensor.distance.grazing_50": 0.9, "sensor.distance.grazing_60": 0.72}

    def reading(heading_deg, settings=data):
        # from near the bottom wall, the beam meets the right wall this far off square
        pose = (in_to_m(40), in_to_m(-60), math.radians(heading_deg))
        world, robot, sensors = setup(data=settings, pose=pose)
        device = sensors.device(DISTANCE)
        assert device.incidence_deg(device.true_distance_mm()) == pytest.approx(heading_deg)
        return device.measure(0), device.true_distance_mm()

    for heading, fraction in ((30, 1.0), (55, 0.9), (65, 0.72)):
        mm, true = reading(heading)
        assert mm == pytest.approx(fraction * true, abs=1), heading
    shorts = [reading(40) for _ in range(20)]  # 35-45 degrees: always short here
    assert all(0.5 * true - 1 <= mm <= 0.95 * true + 1 for mm, true in shorts)
    assert reading(47)[0] == pytest.approx(reading(47)[1], abs=1)  # 45-50: never here
    mm, true = reading(65, with_distance())  # without the settings, as far as it is
    assert mm == pytest.approx(true, abs=1)


def test_grazing_fractions_are_checked():
    for value in (0.0, 1.5):
        with pytest.raises(ValueError, match="grazing_50 is a fraction"):
            sensor_spec("distance", overrides={"grazing_50": value})


def test_distance_sensors_on_clocks_of_their_own():
    """With jitter or a phase of their own (phase 25.3) each distance sensor samples every
    period_ms give or take period_jitter_ms, from its own random start; the clocks draw from a
    stream of their own, so a still robot's readings are what they'd be without them."""
    timing = {"sensor.distance.period_ms": 36, "sensor.distance.period_jitter_ms": 1,
              "sensor.distance.phase": "random", "sensor.distance.latency_ms": 4}  # fmt: skip

    def run(overrides):
        data = with_distance()
        data["sensors"].append({"type": "distance", "port": 14, "pos_in": [-7, 0],
                                "heading_deg": 180})  # fmt: skip
        data["overrides"] = overrides
        world, robot, sensors = setup("default", seed=2, data=data)
        times, values = {13: [], 14: []}, {13: [], 14: []}
        for port in times:
            device = sensors.device(port)
            sample, measure = device.sample, device.measure

            def sampled(now_us, port=port, sample=sample):
                times[port].append(now_us // 1000)
                sample(now_us)

            def measured(now_us, port=port, measure=measure):
                values[port].append(measure(now_us))
                return values[port][-1]

            device.sample, device.measure = sampled, measured
        world.run_for(4.0)
        return times, values

    together, plain = run({})
    assert together[13] == together[14] == list(range(0, 4000, 33))  # today's: at once
    own, values = run(timing)
    for port in (13, 14):
        gaps = np.diff(own[port])
        assert set(gaps) <= {35, 36, 37} and np.mean(gaps) == pytest.approx(36, abs=0.3)
        assert own[port][0] < 36
        assert values[port][:100] == plain[port][:100]  # the same noise, sample by sample
    assert own[13][0] != own[14][0]  # each at its own phase


def test_confidence_from_the_logs_table():
    """With confidence: table (phase 25.4) a reading's confidence is drawn from 1239E's logs'
    table by its distance and how far it's off, 10 at 200 mm or less; gross_errors: table then
    puts each bucket's share of gross errors in the readings' place."""

    def readings(x_in, **overrides):
        data = with_distance()
        data["overrides"] = {f"sensor.distance.{k}": v for k, v in overrides.items()}
        device = setup(data=data, pose=(in_to_m(x_in), 0.0, 0.0))[2].device(DISTANCE)
        true = device.true_distance_mm()
        found = []
        for _ in range(4000):
            mm = device.measure(0)
            found.append((mm, device._besides[-1][0]))
        return true, np.array(found, dtype=float)

    true, found = readings(50, confidence="table")  # 15 in from the wall, read exactly
    assert true == pytest.approx(15 * 25.4, abs=1) and np.all(found[:, 0] == round(true))
    assert np.mean(found[:, 1] == 63) == pytest.approx(0.959, abs=0.015)  # the table's
    assert set(found[:, 1]) - {63} <= set(range(0, 63))
    true, close = readings(60, confidence="table")  # 5 in: 10 whatever it reads
    assert true < 200 and np.all(close[:, 1] == 10)
    true, gross = readings(50, confidence="table", gross_errors="table")
    wrong = gross[:, 0] != round(true)
    assert wrong.mean() == pytest.approx(0.109, abs=0.015)  # each bucket's share, weighted
    assert np.mean(gross[wrong, 0] < true) == pytest.approx(0.75, abs=0.07)  # mostly short
    with pytest.raises(ValueError, match="gross_errors needs confidence: table"):
        sensor_spec("distance", overrides={"gross_errors": "table"})


def test_many_rays_at_once_are_the_single_rays():
    from vexsim.config import load_field
    from vexsim.physics.arena import Arena

    # the game's field: polygons, bands off the floor, and many kinds of object to read
    arena = Arena.of(load_field(EXAMPLE_ROBOT.parents[1] / "fields" / "v5rc_override.yaml"))
    rng = np.random.default_rng(0)
    for _ in range(60):
        origin = rng.uniform(-1.6, 1.6, 2)
        angles = rng.uniform(-math.pi, math.pi, 20)
        height = rng.choice([None, 0.05, 0.14])
        meters, cos_inc, wall, reflect = arena.rays(origin, angles, height=height)
        assert np.all(reflect > 0)
        assert np.all((cos_inc >= 0) & (cos_inc <= 1 + 1e-12))
        for k, angle in enumerate(angles):
            assert meters[k] == pytest.approx(arena.ray(origin, angle, height=height), abs=1e-9)


def test_a_cone_reads_a_pin_near_its_axis_and_walls_along_it():
    """With beam: cone (phase 25.5) a pin near the axis wins the reading over the wall behind
    it, one well off it doesn't, and a wall reads along the axis, at any angle."""
    from vexsim.config.field import FieldConfig
    from vexsim.core.rng import RngStreams
    from vexsim.physics.arena import Arena

    def reading(off_deg, beam="cone", heading_deg=0.0, pin_in=30.0):
        # the sensor 7 in ahead of the robot faces the +x wall 70 in away; a 4 in pin between
        x0 = -70.2 + 7
        pin = (x0 + 7 + pin_in * math.cos(math.radians(off_deg)),
               pin_in * math.sin(math.radians(off_deg)))  # fmt: skip
        field = FieldConfig(size_in=(140.4, 140.4), elements=[
            {"type": "obstacle", "shape": "circle", "pos_in": list(pin), "diameter_in": 4,
             "solid": False}])  # fmt: skip
        data = copy.deepcopy(ROBOT_DATA)
        data["overrides"] = {"sensor.distance.beam": beam}
        robot = Robot(load_robot(data), pose=(in_to_m(x0), 0.0, math.radians(heading_deg)))
        suite = SensorSuite(robot, RngStreams(0), field=field, noise="ideal",
                            arena=Arena.of(field))  # fmt: skip
        return suite.device(DISTANCE).true_distance_mm() / 25.4

    assert reading(0, "ray") == pytest.approx(28, abs=0.1)  # the pin's near side
    assert reading(5, "ray") == pytest.approx(140.4 - 7 - 7, abs=0.1)  # past it: the wall
    assert reading(5) == pytest.approx(28, abs=0.5)  # the cone: the pin, 5 degrees off
    assert reading(15) == pytest.approx(140.4 - 14, abs=0.1)  # well off it: the wall
    for heading in (10, 30, 45):  # a wall along the axis, as one ray reads it (the pin aside)
        assert reading(-60, heading_deg=heading) == pytest.approx(
            reading(-60, "ray", heading_deg=heading), abs=1e-6
        )


def test_a_cone_outside_the_walls_reads_nothing():
    """A robot driven open-loop with no walls to stop it (the drive's characterization) leaves
    the field: its sensor's rays then start outside the walls, which are behind it, and it
    reads nothing (it raised, counting returns at negative distances)."""
    from vexsim.core.rng import RngStreams

    data = copy.deepcopy(ROBOT_DATA)
    data["overrides"] = {"sensor.distance.beam": "cone"}
    for x_in in (60.0, 80.0, 400.0):  # inside, just outside, and far outside the +x wall
        robot = Robot(load_robot(data), pose=(in_to_m(x_in), 0.0, 0.0))
        device = SensorSuite(robot, RngStreams(0), noise="ideal").device(DISTANCE)
        reading = device.true_distance_mm()
        assert (reading is None) == (x_in > 72 - 7), x_in


def test_elements_seen_only_close_and_ones_the_code_changes():
    """An element with seen_within_in is seen only that close (phase 25.6), and one the field
    lets change can be taken off and put back."""
    from vexsim.config.field import FieldConfig
    from vexsim.core.rng import RngStreams
    from vexsim.physics.arena import Arena

    stack = {"type": "obstacle", "name": "stack", "shape": "rect", "pos_in": [68.65, 0],
             "size_in": [3.1, 11], "seen_within_in": 18, "solid": False}  # fmt: skip
    pin = {"type": "obstacle", "name": "pin", "shape": "rect", "pos_in": [68.9, 0],
           "size_in": [2.6, 1], "solid": False, "changes": True}  # fmt: skip
    field = FieldConfig(size_in=(140.4, 140.4), elements=[stack, pin])
    arena = Arena.of(field)

    def reading(from_wall_in, beam):
        data = copy.deepcopy(ROBOT_DATA)
        data["overrides"] = {"sensor.distance.beam": beam}
        robot = Robot(load_robot(data), pose=(in_to_m(70.2 - from_wall_in - 7), 0.0, 0.0))
        suite = SensorSuite(robot, RngStreams(0), field=field, noise="ideal", arena=arena)
        return suite.device(DISTANCE).true_distance_mm()

    for beam in ("ray", "cone"):  # the review's bench: 210-223 mm at 12 in, 547-558 at 24
        assert reading(12, beam) == pytest.approx((12 - 3.1) * 25.4, abs=0.5)  # the cups
        assert reading(24, beam) == pytest.approx((24 - 2.6) * 25.4, abs=0.5)  # the pin
    assert arena.set_present("pin", False) and not arena.set_present("pin", False)
    assert not arena.set_present("stack", False)  # it doesn't change
    assert reading(24, "ray") == pytest.approx(24 * 25.4, abs=0.5)  # the wall, the pin gone
    assert arena.set_present("pin", True) and "pin" in {o.name for o in arena.obstacles}


def test_object_size_as_the_logs_give_it():
    """With object_size: model (phase 25.7) a reading's object size is -1 as often as the logs'
    for its confidence, otherwise a wall's 97 square on, by distance, angle, reflectivity and the
    sensor's gain, with the logs' spread; without it, 400 for anything."""
    from vexsim.devices.confidence import object_size

    rng = np.random.default_rng(1)

    def sizes(confidence, mm=600, angle=0.0, reflectivity=1.0, gain=1.0):
        return np.array([object_size(mm, confidence, angle, reflectivity, gain, rng)
                         for _ in range(4000)])  # fmt: skip

    wall = sizes(63)
    assert np.mean(wall == -1) == pytest.approx(0.01, abs=0.005)
    assert np.median(wall[wall >= 0]) == pytest.approx(97 * 0.943, rel=0.04)
    assert np.mean(sizes(15) == -1) == pytest.approx(0.509, abs=0.03)
    assert np.all(sizes(5) == -1)
    pin = sizes(63, reflectivity=0.42)
    assert np.median(pin[pin >= 0]) == pytest.approx(0.42 * np.median(wall[wall >= 0]), rel=0.06)
    glancing = sizes(63, angle=50, gain=1.15)
    assert np.median(glancing[glancing >= 0]) == pytest.approx(
        0.73 * 1.15 * np.median(wall[wall >= 0]), rel=0.06
    )
    data = with_distance()
    data["overrides"] = {"sensor.distance.object_size": "model"}
    world, robot, sensors = setup(data=data)
    device = sensors.device(DISTANCE)
    seen = {device.measure(0) and device._besides[-1][1] for _ in range(50)}
    assert seen and all(-1 <= s <= 400 for s in seen) and seen != {400}
    world, robot, sensors = setup(data=with_distance())
    sensors.device(DISTANCE).measure(0)
    assert sensors.device(DISTANCE)._besides[-1][1] == 400  # today's


def test_a_sensors_own_bias_and_its_noise():
    """A distance sensor reads (1 + scale) times the distance plus offset_in (phase 25.9), and
    its noise past 200 mm is at least noise_floor_mm."""
    biased = with_distance(scale=0.05, offset_in=1.0)
    world, robot, sensors = setup(data=biased)
    device = sensors.device(DISTANCE)
    true = device.true_distance_mm()
    assert device.measure(0) == round(1.05 * true + 25.4)
    data = with_distance()
    data["overrides"] = {"sensor.distance.long_noise_fraction": 0.003,
                         "sensor.distance.noise_floor_mm": 1.5}  # fmt: skip
    for x_in, sigma in ((50, 1.5), (0, 0.003 * (72 - 7) * 25.4)):  # 15 in and 65 in away
        world, robot, sensors = setup("default", data=data, pose=(in_to_m(x_in), 0.0, 0.0))
        device = sensors.device(DISTANCE)
        readings = [device.measure(0) for _ in range(3000)]
        assert np.std(readings) == pytest.approx(sigma, rel=0.1), x_in


# --- determinism ----


def test_same_seed_same_readings_and_streams_are_independent():
    def readings(seed, data=None):
        world, robot, sensors = setup("harsh", seed=seed, data=data)
        drive(robot, 0.7, 0.4)
        world.run_for(3.0)
        return sensors.device(IMU).value.rotation_deg, sensors.device(VERTICAL).value

    assert readings(5) == readings(5)
    assert readings(5) != readings(6)
    # Removing the distance sensor must not change any other sensor's noise.
    data = copy.deepcopy(ROBOT_DATA)
    data["sensors"] = data["sensors"][:3]
    assert readings(5, data) == readings(5)


def test_claw_distance_sweeps_between_its_two_angular_limits():
    from vexsim.config.robot import OccluderConfig

    occluder = {"when": {"lift": [100, 200]}, "mm": [130, 16], "size": [0, 2], "confidence": 10}
    world, robot, sensors = setup(data=with_distance(occluders=[occluder]))
    lift = robot.mechanisms["lift"]
    device = sensors.device(DISTANCE)
    for angle, mm in ((125, 102), (150, 73), (175, 44)):
        lift.angle = math.radians(angle) / lift.ratio
        world.run_for(0.1)
        assert device.value == pytest.approx(mm, abs=1)
        assert device.confidence == 10 and device.object_size in range(3)
    lift.angle = math.radians(210) / lift.ratio
    world.run_for(0.1)
    assert device.value > 1000
    for gates in ({"lift": [2, 2]}, {"lift": [1, 2], "claw": [2, 3]}):
        with pytest.raises(ValueError):
            OccluderConfig(when=gates, mm=[15, 130])


def test_six_bar_claw_can_block_the_back_sensor_only_with_the_lift_down():
    data = load_yaml_file(EXAMPLE_ROBOT.parent / "1239e_six_bar_cad.yaml")
    back = next(s for s in data["sensors"] if s["port"] == 21)
    back["occluders"] = [
        {"when": {"lift": [0, 10], "claw": [45, 55]}, "mm": 15, "size": [0, 2], "confidence": 10}
    ]
    world, robot, sensors = setup(data=data)
    claw, lift = robot.mechanisms["claw"], robot.mechanisms["lift"]
    sensor = sensors.device(21)
    claw.angle = math.radians(50) / claw.ratio
    world.run_for(0.05)
    assert sensor.value == 15 and sensor.confidence == 10 and 0 <= sensor.object_size <= 2
    lift.angle = math.radians(40) / lift.ratio
    world.run_for(0.05)
    assert sensor.value > 200
