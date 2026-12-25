"""Simulated V5 smart devices: sample the physics, add errors, publish after a latency.

Each device is sampled by a world event every ``period_ms`` (at sensor
priority, before controllers run in the same tick). A sample becomes visible
``latency_ms`` later. Readings follow PROS units and conventions (see frame.py).
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any

import numpy as np

from vexsim.config.field import FieldConfig
from vexsim.config.robot import DistanceConfig, GpsConfig, ImuConfig, RotationConfig
from vexsim.devices.confidence import (
    CLOSE_CONFIDENCE,
    CLOSE_MM,
    GROSS,
    UNMAPPED_REFLECTIVITY,
    gross_error,
    object_size,
    table_confidence,
)
from vexsim.devices.frame import GpsReading, ImuReading, MotorReading, RotationReading
from vexsim.devices.specs import (
    DistanceSensorSpec,
    GpsSpec,
    ImuSpec,
    MotorSensorSpec,
    RotationSensorSpec,
)
from vexsim.physics.arena import cast_rays
from vexsim.physics.motor import V5Motor
from vexsim.physics.robot import Robot
from vexsim.units import in_to_m, rad_s_to_rpm

RATE_STEP_MS = 5  # a sensor's data rate is in steps of this, and at least one (PROS)
COPY_US = 10_000  # the brain copies the sensors' latest readings for the code this often (PROS)


class Device:
    """Latency queue shared by all devices."""

    kind = "device"

    def __init__(self, port: int, period_ms: float, latency_ms: float):
        self.port = port
        self.period_ms = period_ms
        self._latency_us = round(latency_ms * 1000)
        self._pending: deque[tuple[int, Any]] = deque()
        self.value: Any = None
        self.published_at_us: int | None = None
        self.dt = period_ms / 1000.0  # s from the reading before to the one being taken
        self._sampled_us: int | None = None
        # when the brain copies its readings, of every COPY_US (None: as each arrives)
        self._copied_at_us: int | None = None
        self._event = None

    def attach(self, world, offset_ms: float) -> None:
        self._world = world
        self._first_us = world.clock.us + round(offset_ms * 1000)
        self._sample_every_period(offset_ms)

    def _sample_every_period(self, offset_ms: float) -> None:
        from vexsim.physics.world import PRIORITY_SENSOR

        self._event = self._world.every(
            self.period_ms,
            lambda w: self.sample(w.clock.us),
            offset_ms=offset_ms,
            priority=PRIORITY_SENSOR,
            name=f"{self.kind}.{self.port}",
        )

    def set_data_rate(self, ms: int) -> None:
        """How often the sensor takes a reading, as PROS sets it: by its own clock still, a
        whole number of the new periods from its first, so that the rate it had gives it back the
        times it had. The code gets a copy every 10 ms, when it got them before, so a rate under
        10 ms gives it no more readings, nor newer ones than ``latency_ms`` allows."""
        period = max(RATE_STEP_MS, int(ms) // RATE_STEP_MS * RATE_STEP_MS)
        if period == self.period_ms:
            return
        self.period_ms = period
        if self._sampled_us is None:
            self.dt = period / 1000.0
        if self._event is None:  # not at work yet
            return
        if self._copied_at_us is None:
            self._copied_at_us = (self._first_us + self._latency_us) % COPY_US
        now, step = self._world.clock.us, period * 1000
        after = now if self._sampled_us is None else max(now, self._sampled_us + 1)
        next_us = self._first_us + max(0, math.ceil((after - self._first_us) / step)) * step
        self._event.cancel()
        self._sample_every_period((next_us - now) / 1000)

    def sample(self, now_us: int) -> None:
        if self._sampled_us is not None:
            self.dt = (now_us - self._sampled_us) / 1e6
        self._sampled_us = now_us
        due = now_us + self._latency_us
        if self._copied_at_us is not None:
            due += (self._copied_at_us - due) % COPY_US
        self._pending.append((due, self.measure(now_us)))
        self.publish(now_us)

    def publish(self, now_us: int) -> None:
        while self._pending and self._pending[0][0] <= now_us:
            self.published_at_us, self.value = self._pending.popleft()

    def measure(self, now_us: int) -> Any:
        raise NotImplementedError

    # Whether ``integrate`` does anything: the suite calls it after every physics step
    # only on the devices that say so (a tracking wheel).
    integrates = False

    def integrate(self, robot: Robot, dt: float) -> None:
        """Called after every physics step, for sensors that accumulate motion."""


def _quantize(value: float, step: float) -> float:
    return round(value / step) * step if step > 0 else value


class MotorDevice(Device):
    kind = "motor"

    def __init__(self, port: int, motor: V5Motor, spec: MotorSensorSpec, rng: np.random.Generator):
        super().__init__(port, spec.period_ms, spec.latency_ms)
        self.motor, self.spec, self.rng = motor, spec, rng
        counts = spec.counts_per_core_rev * motor.ratio
        self.degrees_per_count = 360.0 / counts if counts > 0 else 0.0
        self.zero_deg = 0.0  # the motor's encoder zero (PROS set_zero_position), raw degrees
        self.rated_rpm = rad_s_to_rpm(motor.rated_speed)

    def measure(self, now_us: int) -> MotorReading:
        m = self.motor
        sigma = self.spec.velocity_noise * self.rated_rpm
        noise = self.rng.normal(0.0, sigma) if sigma else 0.0
        return MotorReading(
            position_deg=_quantize(math.degrees(m.position), self.degrees_per_count),
            velocity_rpm=rad_s_to_rpm(m.velocity_estimate) + noise,
            current_ma=round(abs(m.current) * 1000),
            voltage_mv=round(m.voltage * 1000),
            temperature_c=5.0 * math.floor(m.temperature_c / 5.0),
            torque_nm=m.torque,
            power_w=m.power_out,
            over_temp=m.over_temp,
            over_current=m.current_limited,
        )


class RotationDevice(Device):
    """A V5 Rotation Sensor; when the config gives it a tracking wheel, it measures one.

    The wheel's travel is integrated every physics step from the true contact
    velocity at its true mounting point, with its true diameter. Localizers
    only know the configured geometry, so the per-device errors show up as
    odometry error.
    """

    kind = "rotation"

    def __init__(
        self,
        cfg: RotationConfig,
        robot: Robot,
        spec: RotationSensorSpec,
        rng: np.random.Generator,
        static_rng: np.random.Generator,
    ):
        super().__init__(cfg.port, spec.period_ms, spec.latency_ms)
        self.spec, self.rng = spec, rng
        self.sign = -1.0 if cfg.reversed else 1.0  # raw direction; the code reverses it back
        self.angle = 0.0  # true wheel rotation, rad
        self._last_angle_deg = 0.0
        self._lifted_until = -1.0
        self.arena = None
        self.tracking = self.integrates = cfg.tracking_wheel is not None
        if self.tracking:
            tw = cfg.tracking_wheel
            offset = static_rng.normal(0.0, in_to_m(spec.offset_error_in), size=2)
            mount = np.array([in_to_m(tw.pos_in[0]), in_to_m(tw.pos_in[1])]) + offset
            self.rel = mount - robot.cg_offset
            self.heading = math.radians(tw.heading_deg)
            self.radius = (
                in_to_m(tw.diameter_in)
                / 2
                * (1 + static_rng.normal(spec.diameter_bias, spec.diameter_error))
            )

            if self.radius <= 0:
                raise ValueError("tracking wheel diameter must be positive after static errors")
            if spec.yaw_error_deg:
                self.heading += math.radians(static_rng.normal(0, spec.yaw_error_deg))

    def lift(self, now_s: float, seconds: float) -> None:
        """Off the floor from ``now_s`` on, for ``seconds``: it doesn't turn in the steps that end
        in them."""
        self._lifted_until = now_s + seconds

    def integrate(self, robot: Robot, dt: float) -> None:
        if not self.tracking:
            return
        if self.arena is not None:
            # Use the actual wheel contact point. A raised base that the chassis
            # passes over can lift a wheel. An absent or hanging part cannot.
            point = robot.cg_position + robot._rotate(self.rel, robot.heading)
            if any(
                not o.solid and o.bottom == 0 and o.height and o.signed_distance(point)[0] <= 0
                for o in self.arena.obstacles
            ):
                self.lift(robot.time, self.spec.liftoff_duration_s)
                return
        # (half a step's room: which of two equal times came out the later made one a step longer)
        if robot.time < self._lifted_until + dt / 2:
            return
        spec = self.spec
        if spec.liftoff_rate_hz > 0 and self.rng.random() < spec.liftoff_rate_hz * dt:
            self.lift(robot.time - dt, spec.liftoff_duration_s)  # (this step is its first)
            return
        # The wheel's contact velocity, as robot.point_velocity(self.rel) gives it, and the
        # noise as rng.normal(0.0, sigma) does: the same arithmetic on plain floats (this
        # runs every millisecond, and NumPy's scalars are slow one at a time).
        px, py = self.rel.tolist()
        u, v, w = robot.qdot[:3].tolist()
        vx, vy = u - w * py, v + w * px
        c, s = math.cos(self.heading), math.sin(self.heading)
        along, across = c * vx + s * vy, -s * vx + c * vy
        self.angle += (along + spec.scrub_bias * across) * dt / self.radius
        if spec.scrub > 0:
            # Drawn every step, sideways travel or none. Drawn only when there is some, which
            # numbers the noise got hung on whether a speed came out exactly zero or a
            # rounding error away from it, and so on which physics step ran.
            sigma = spec.scrub * abs(across) * dt / self.radius
            self.angle += sigma * self.rng.standard_normal()

    def measure(self, now_us: int) -> RotationReading:
        spec = self.spec
        degrees = _quantize(self.sign * math.degrees(self.angle), spec.resolution_deg)
        degrees += self.rng.normal(0.0, spec.noise_deg) if spec.noise_deg else 0.0
        velocity = (degrees - self._last_angle_deg) / self.dt
        self._last_angle_deg = degrees
        return RotationReading(position_cdeg=round(degrees * 100), velocity_cdeg_s=velocity * 100)


class ImuDevice(Device):
    """V5 Inertial Sensor heading.

    The gyro has a per-device bias, scale error and white noise. Calibration
    (``calibrate()``, automatic at start) averages the gyro for ``calibration_s``
    and subtracts that average from then on, so the robot must stand still:
    any motion during calibration becomes a heading drift. Scale error is not
    calibrated out, matching VEX's documentation.
    """

    kind = "imu"

    def __init__(
        self,
        cfg: ImuConfig,
        robot: Robot,
        spec: ImuSpec,
        rng: np.random.Generator,
        static_rng: np.random.Generator,
    ):
        super().__init__(cfg.port, spec.period_ms, spec.latency_ms)
        self.spec, self.rng, self.robot = spec, rng, robot
        drawn = static_rng.normal(spec.scale_error_mean, spec.scale_error)
        self.scale = 1.0 + (drawn if cfg.scale_error is None else cfg.scale_error)
        self.cw = cfg.scale_error_cw
        self.ccw = cfg.scale_error_ccw
        self.bias = math.radians(static_rng.normal(0.0, spec.raw_bias_deg_s))  # rad/s
        self._last_true = robot.heading
        self._heading = 0.0  # integrated, CCW, rad
        self._bias_estimate = 0.0
        self._calibration: list[float] | None = None
        self._calibration_end_us = 0
        self.calibrate(0)

    @property
    def calibrating(self) -> bool:
        return self._calibration is not None

    def calibrate(self, now_us: int) -> None:
        """Start calibration (PROS ``reset()``); heading is 0 when it finishes."""
        self._calibration = []
        self._calibration_end_us = now_us + round(self.spec.calibration_s * 1e6)

    def finish_boot_calibration(self, now_us: int) -> None:
        """Complete calibration at once, as if the robot stood still through it.

        On the V5 the IMU calibrates when the brain powers on, long before a
        program starts. The estimate gets the error an average of the still
        samples would have.
        """
        samples = max(1, round(self.spec.calibration_s * 1000.0 / self.period_ms))
        sigma = math.radians(self.spec.rate_noise_deg_s) / math.sqrt(samples)
        self._bias_estimate = self.bias + (self.rng.normal(0.0, sigma) if sigma else 0.0)
        self._calibration = None
        self._heading = 0.0
        self._last_true = self.robot.heading
        self._pending.clear()
        self.value = ImuReading(rotation_deg=0.0, gyro_z_deg_s=0.0)
        self.published_at_us = now_us

    def measure(self, now_us: int) -> ImuReading | None:
        spec, dt = self.spec, self.dt
        true = self.robot.heading
        true_rate = (true - self._last_true) / dt
        self._last_true = true
        self.bias += math.radians(self.rng.normal(0.0, spec.bias_walk_deg_s * math.sqrt(dt)))
        noise = (
            math.radians(self.rng.normal(0.0, spec.rate_noise_deg_s))
            if spec.rate_noise_deg_s
            else 0.0
        )
        directional = self.cw if true_rate < 0 else self.ccw
        scale = self.scale if directional is None else 1 + directional
        if spec.scale_temp_per_c:
            # IMU temperature is not simulated. Use mean motor housing temperature as a proxy.
            motors = self.robot.motors.values()
            temp = sum(m.temperature_c for m in motors) / len(motors)
            scale += spec.scale_temp_per_c * (temp - 25.0)
        rate = scale * true_rate + self.bias + noise

        if self._calibration is not None:
            self._calibration.append(rate)
            if now_us < self._calibration_end_us:
                return None
            self._bias_estimate = float(np.mean(self._calibration))
            self._calibration = None
            self._heading = 0.0
            return ImuReading(rotation_deg=0.0, gyro_z_deg_s=0.0)

        corrected = rate - self._bias_estimate
        self._heading += corrected * dt
        heading_noise = (
            self.rng.normal(0.0, spec.heading_noise_deg) if spec.heading_noise_deg else 0.0
        )
        return ImuReading(
            rotation_deg=-math.degrees(self._heading) + heading_noise,
            gyro_z_deg_s=-math.degrees(corrected),
        )


# What a V5 Distance Sensor gives besides the distance, as 1239E's logs measured it: with
# nothing in range (9999 mm), confidence 0, object size -1 and velocity 0; with something, an
# object size of 0 to 400 (vexsim's is SEEN_OBJECT_SIZE until phase 25.7 models it) and the
# object's velocity in m/s (vexsim's is 0).
NO_OBJECT_SIZE = -1
SEEN_OBJECT_SIZE = 400


class DistanceDevice(Device):
    """V5 Distance Sensor: a ray from the sensor to the nearest field wall, or to a game
    element when the field has an arena of them."""

    kind = "distance"

    def __init__(
        self,
        cfg: DistanceConfig,
        robot: Robot,
        field: FieldConfig,
        spec: DistanceSensorSpec,
        rng: np.random.Generator,
        arena=None,
        unmapped: np.random.Generator | None = None,
        static_rng: np.random.Generator | None = None,
    ):
        super().__init__(cfg.port, spec.period_ms, spec.latency_ms)
        self.spec, self.rng, self.robot, self.arena = spec, rng, robot, arena
        # What it reads that isn't on the field (phase 25.1), drawn from a stream of its own
        # (``unmapped``) so that the readings' noise is the same with it as without
        self.occlusion, self.occluders = cfg.occlusion, cfg.occluders
        self.glancing_short = cfg.glancing_short  # (phase 25.2)
        self._unmapped = unmapped
        self.size_gain = cfg.size_gain  # (phase 25.7)
        self.scale, self.offset_mm = cfg.scale, cfg.offset_in * 25.4  # (phase 25.9)
        if static_rng is not None and (spec.scale_error or spec.offset_error_in):
            # Always draw both to keep one parameter stable when the other is measured.
            gain, offset = static_rng.standard_normal(2)
            if "scale" not in cfg.model_fields_set:
                self.scale = float(gain) * spec.scale_error
            if "offset_in" not in cfg.model_fields_set:
                self.offset_mm = float(offset) * spec.offset_error_in * 25.4
        drawn = self.occlusion or self.occluders or self.glancing_short
        modeled = spec.confidence != "linear" or spec.object_size != "fixed"
        if (drawn or modeled) and unmapped is None:
            raise ValueError(f"distance sensor {cfg.port}: its occlusions need a random stream")
        self._episode: float | None = None  # in an occlusion episode: the fraction it reads
        # the cone's last reading (phase 25.5): mm, degrees off square, whether a wall, and
        # the reflectivity of what it read
        self._cone_hit: tuple[float, float, bool, float] | None = None
        self.mount = (in_to_m(cfg.pos_in[0]), in_to_m(cfg.pos_in[1]))
        self.heading = math.radians(cfg.heading_deg)
        self.height = None if cfg.height_in is None else in_to_m(cfg.height_in)
        self.half_size = (in_to_m(field.size_in[0]) / 2, in_to_m(field.size_in[1]) / 2)
        self.blocked_mm: float | None = None  # something held in front of it (a hand): this far
        # the published reading's confidence (0 to 63), object size and velocity (m/s), as
        # PROS gives them; with nothing in range, 0, -1 and 0
        self.confidence, self.object_size, self.object_velocity = 0, NO_OBJECT_SIZE, 0.0
        self._besides: deque[tuple[int, int, float]] = deque()  # each pending reading's

    def _beam(self) -> tuple[float, float, float]:
        """Where the sensor is (m, field frame) and which way it points (rad)."""
        x, y, heading = self.robot.pose
        c, s = math.cos(heading), math.sin(heading)
        ox = x + c * self.mount[0] - s * self.mount[1]
        oy = y + s * self.mount[0] + c * self.mount[1]
        return ox, oy, heading + self.heading

    def true_distance_mm(self) -> float | None:
        if self.blocked_mm is not None:
            return self.blocked_mm
        if self.spec.beam == "cone":
            return self._cone_mm()
        ox, oy, angle = self._beam()
        if self.arena is not None:
            meters = self.arena.ray((ox, oy), angle, height=self.height)
            return None if meters is None else meters * 1000.0
        return ray_to_walls(ox, oy, angle, *self.half_size)

    def incidence_deg(self, mm: float) -> float:
        """How far off square the beam meets what it hits ``mm`` away: the angle between the
        beam and the surface's normal, by the wall, element or piece nearest the hit."""
        return self._surface(mm)[0]

    def _cone_mm(self) -> float | None:
        """What a cone of rays reads (phase 25.5): the strongest return, not an average."""
        spec = self.spec
        ox, oy, angle = self._beam()
        off = np.radians(np.linspace(-spec.beam_half_deg, spec.beam_half_deg, int(spec.beam_rays)))
        if self.arena is not None:
            meters, cos_inc, wall, reflect = self.arena.rays(
                (ox, oy), angle + off, height=self.height
            )
        else:
            meters, cos_inc, wall, reflect = cast_rays((ox, oy), angle + off, self.half_size)
        # (a sensor that has left the field, as a robot driven open-loop with no walls does,
        # has the walls behind it: nothing in front to see)
        hit = np.isfinite(meters) & (meters >= 0.0)
        if not hit.any():
            self._cone_hit = None
            return None
        inches = np.where(hit, meters, 0.0) / 0.0254
        weight = np.exp(-0.5 * (off / math.radians(spec.beam_sigma_deg)) ** 2) * cos_inc
        weight = np.where(hit, weight / np.maximum(inches, 0.1) ** spec.beam_power, 0.0)
        bins = np.floor(inches / spec.beam_bin_in).astype(int)
        heaviest = int(np.argmax(np.bincount(bins[hit], weights=weight[hit])))
        members = np.flatnonzero(hit & (bins == heaviest))
        top = members[np.argmax(weight[members])]
        if wall[top]:
            # where a wall is what it sees most, it reads along the axis, as one ray would: how
            # glancing walls read is 25.2's, as measured (a cone's near edge would read every
            # one short), and a narrow thing on the axis, a stack's pin, still reads (the bench)
            axis = np.array([angle])
            if self.arena is not None:
                meters, cos_inc, wall, reflect = self.arena.rays((ox, oy), axis, height=self.height)
            else:
                meters, cos_inc, wall, reflect = cast_rays((ox, oy), axis, self.half_size)
            top = 0
        mm = float(meters[top]) * 1000.0
        angle_deg = math.degrees(math.acos(min(1.0, float(cos_inc[top]))))
        self._cone_hit = (mm, angle_deg, bool(wall[top]), float(reflect[top]))
        return mm

    def _surface(self, mm: float) -> tuple[float, bool, float]:
        """How far off square the beam meets what it hits ``mm`` away, whether that's a
        field wall (rather than an element or a piece), and how well it reflects."""
        if self.blocked_mm is not None:
            return 0.0, False, 1.0
        if self._cone_hit is not None and self._cone_hit[0] == mm:  # the cone's last reading
            return self._cone_hit[1], self._cone_hit[2], self._cone_hit[3]
        ox, oy, angle = self._beam()
        beam = np.array([math.cos(angle), math.sin(angle)])
        hit = np.array([ox, oy]) + beam * (mm / 1000.0)
        hx, hy = self.half_size
        if hx - abs(hit[0]) < hy - abs(hit[1]):
            nearest, normal = hx - abs(hit[0]), np.array([1.0, 0.0])
        else:
            nearest, normal = hy - abs(hit[1]), np.array([0.0, 1.0])
        wall, reflect = True, 1.0
        if self.arena is not None:
            # (those the beam's height meets, not those it passes over or under, and only
            # those whose circle comes nearer the hit than the walls do)
            for shape in self.arena.seen_near(hit, abs(nearest), self.height):
                if shape.seen_within is not None and mm / 1000.0 > shape.seen_within:
                    continue  # too far to be seen
                gap, out, _ = shape.signed_distance(hit)
                if abs(gap) < abs(nearest):
                    nearest, normal, wall, reflect = gap, out, False, shape.reflectivity
            for center, radius in zip(
                self.arena.pieces.position, self.arena.pieces.radius, strict=True
            ):
                offset = hit - center
                gap = math.hypot(*offset) - radius
                if abs(gap) < abs(nearest) and gap > -radius:
                    nearest, normal = gap, offset / max(math.hypot(*offset), 1e-12)
                    wall, reflect = False, 1.0
        return math.degrees(math.acos(min(1.0, abs(float(beam @ normal))))), wall, reflect

    def _occluded(self) -> float | None:
        """The next sample's occlusion episode, if it's in one: the fraction of the distance
        it reads. Each sample, an episode ends with probability 1/samples, and one starts so
        that ``share`` of the samples are in one."""
        occlusion = self.occlusion
        if occlusion is None:
            return None
        end = 1.0 / max(occlusion.samples, 1.0)
        if self._episode is not None:
            if self._unmapped.random() < end:
                self._episode = None
        elif self._unmapped.random() < end * occlusion.share / (1.0 - occlusion.share):
            self._episode = float(self._unmapped.uniform(*occlusion.fraction))
        return self._episode

    def _occluder(self):
        """The part of the robot in front of the sensor now, if one is."""
        mechanisms = self.robot.mechanisms
        for occluder in self.occluders:
            if all(
                low <= mechanisms[name].position_deg <= high
                for name, (low, high) in occluder.when.items()
            ):
                return occluder
        return None

    def _grazing(self, angle: float) -> float:
        """The fraction of its distance a field wall met ``angle`` degrees off square reads:
        past 50 degrees the spec's ``grazing_50`` and ``grazing_60``; at 35-50, short now and
        then, as each sensor's ``glancing_short`` says."""
        spec = self.spec
        if angle > 60:
            return spec.grazing_60
        if angle > 50:
            return spec.grazing_50
        if self.glancing_short and self._unmapped.random() < self.glancing_short[angle >= 45]:
            return float(self._unmapped.uniform(0.5, 0.95))
        return 1.0

    def _from_table(self, reading: float, field_mm: float | None, occluder) -> tuple:
        """The reading and its confidence by 1239E's logs' table (phase 25.4): 10 at 200 mm or
        less; otherwise drawn by the field's distance and how far the reading is off it, and
        then, with ``gross_errors``, perhaps a gross error in the reading's place (None: out of
        range)."""
        if reading <= CLOSE_MM:
            return reading, CLOSE_CONFIDENCE
        if field_mm is None:
            field_mm = self.true_distance_mm() if occluder is not None else None
        if field_mm is None:
            field_mm = reading
        confidence, bucket = table_confidence(field_mm, abs(reading - field_mm), self._unmapped)
        if self.spec.gross_errors == "table" and self._unmapped.random() < GROSS[bucket]:
            reading = gross_error(reading, self._unmapped)
            if not self.spec.min_range_mm <= reading <= self.spec.max_range_mm:
                return None, 0
        return reading, confidence

    def measure(self, now_us: int) -> int | None:
        spec = self.spec
        episode = self._occluded()  # (the episodes go on whatever the sensor sees)
        occluder = self._occluder() if self.occluders else None
        field_mm = None  # what it would read of the field alone (phase 25.4's confidence)
        if occluder is not None:
            true, unmapped = occluder.mm, True
            if isinstance(true, tuple):
                name, (low, high) = next(iter(occluder.when.items()))
                angle_deg = self.robot.mechanisms[name].position_deg
                true = true[0] + (true[1] - true[0]) * (angle_deg - low) / (high - low)
        else:
            true = field_mm = self.true_distance_mm()
            unmapped = episode is not None and true is not None and self.blocked_mm is None
            if unmapped:
                true *= episode
        # An explicit close return from the robot itself can be below the
        # field sensor's nominal minimum (15 mm in the claw observations).
        minimum = 0.0 if occluder is not None else spec.min_range_mm
        if true is None or not minimum <= true <= spec.max_range_mm:
            self._besides.append((0, NO_OBJECT_SIZE, 0.0))
            return None
        shaped = spec.glancing_miss or spec.confidence_per_m or spec.confidence_per_deg
        grazing = self.glancing_short or spec.grazing_50 < 1 or spec.grazing_60 < 1
        sized = spec.object_size == "model"
        # what isn't on the field meets the beam square on, as far as anyone knows
        if (shaped or grazing or sized) and not unmapped:
            angle, wall, reflect = self._surface(true)
        else:
            angle, wall, reflect = 0.0, False, UNMAPPED_REFLECTIVITY
        if grazing and wall and angle >= 35:  # glancing field walls read short (phase 25.2)
            true *= self._grazing(angle)
        glancing = angle > spec.glancing_deg and true > spec.glancing_mm
        if spec.glancing_miss and glancing and self.rng.random() < spec.glancing_miss:
            self._besides.append((0, NO_OBJECT_SIZE, 0.0))
            return None
        sigma = (
            spec.short_noise_mm
            if true < 200.0
            else max(spec.noise_floor_mm, spec.long_noise_fraction * true)
        )
        biased = true * (1.0 + self.scale) + self.offset_mm  # the sensor's own (phase 25.9)
        reading = biased + (self.rng.normal(0.0, sigma) if sigma else 0.0)
        lost = (
            spec.confidence_per_m * max(true / 1000.0 - 0.2, 0.0) + spec.confidence_per_deg * angle
        )
        confidence = int(min(max(round(63 - lost), 0), 63))
        if spec.confidence == "table":
            reading, confidence = self._from_table(reading, field_mm, occluder)
            if reading is None:
                self._besides.append((0, NO_OBJECT_SIZE, 0.0))
                return None
        size = SEEN_OBJECT_SIZE
        if occluder is not None:
            if occluder.confidence is not None:
                confidence = occluder.confidence
            low, high = occluder.size
            size = int(self._unmapped.integers(low, high + 1)) if high > low else low
        elif sized:  # (phase 25.7)
            size = object_size(reading, confidence, angle, reflect, self.size_gain, self._unmapped)
        self._besides.append((confidence, size, 0.0))
        return max(round(reading), 0)

    def publish(self, now_us: int) -> None:
        while self._pending and self._pending[0][0] <= now_us:
            self.published_at_us, self.value = self._pending.popleft()
            self.confidence, self.object_size, self.object_velocity = self._besides.popleft()


# The middle of the code strip, above the tiles: its two rows of blocks are drawn from 9.16 to
# 11.40 in up the walls on the manual's Toggle sheet ([A8], docs/research/v5rc_override_field.md)
STRIP_HEIGHT_M = in_to_m(10.28)


class GpsDevice(Device):
    """V5 GPS Sensor: a camera that reads the code strip around the field perimeter.

    It has a fix while its camera ray meets a wall between ``min_range_m`` and
    ``max_range_m`` away; position noise grows with that distance. Without a fix
    its internal gyro carries the heading, the position holds, and the error it
    reports grows. Field elements (obstacles, not pieces) as high as the strip block
    its view: the camera is taken to be in line with it, as VEX says to mount it.
    Readings are for the sensor itself: the robot code applies its offset
    (``set_offset``), as PROS does.
    """

    kind = "gps"

    def __init__(
        self,
        cfg: GpsConfig,
        robot: Robot,
        field: FieldConfig,
        spec: GpsSpec,
        rng: np.random.Generator,
        arena=None,
    ):
        super().__init__(cfg.port, spec.period_ms, spec.latency_ms)
        self.spec, self.rng, self.robot, self.arena = spec, rng, robot, arena
        self.strip = field.has_strip()  # until a run says its mode
        self.mount = (in_to_m(cfg.pos_in[0]), in_to_m(cfg.pos_in[1]))
        self.yaw = math.radians(cfg.mount_yaw_deg)
        self.half_size = (in_to_m(field.size_in[0]) / 2, in_to_m(field.size_in[1]) / 2)
        self.offset = (0.0, 0.0)  # set by the robot code: sensor relative to the robot (m)
        self.initial: tuple[float, float, float] | None = None  # pose the code says it starts at
        self._last_true = robot.heading
        self._heading: float | None = None  # clockwise from +y, degrees, unwrapped
        self._position = (0.0, 0.0)
        self._error = 0.0
        self._since_fix = 0.0

    def set_data_rate(self, ms: int) -> None:
        """Nothing: PROS's is only for the gyro inside, which is read with the camera here."""

    def sensor_pose(self) -> tuple[float, float, float]:
        """(x m, y m, camera direction rad CCW) of the sensor in the field frame."""
        x, y, heading = self.robot.pose
        c, s = math.cos(heading), math.sin(heading)
        mx, my = self.mount
        return x + c * mx - s * my, y + s * mx + c * my, heading + self.yaw

    def range_m(self) -> float | None:
        """Distance along the camera's line of sight to the code strip (m)."""
        if not self.strip:
            return None
        x, y, yaw = self.sensor_pose()
        mm = ray_to_walls(x, y, yaw, *self.half_size)
        if mm is None:
            return None
        if self.arena is not None and self.arena.obstacles:
            seen = self.arena.ray((x, y), yaw, pieces=False, height=STRIP_HEIGHT_M)
            if seen is not None and seen < mm / 1000.0 - 1e-6:
                return None  # an obstacle hides the strip
        return mm / 1000.0

    def measure(self, now_us: int) -> GpsReading | None:
        spec, rng = self.spec, self.rng
        dt = self.period_ms / 1000.0
        true = self.robot.heading
        rate = -math.degrees(true - self._last_true) / dt  # clockwise
        self._last_true = true
        rate += rng.normal(0.0, spec.gyro_noise_deg_s) if spec.gyro_noise_deg_s else 0.0
        distance = self.range_m()
        fix = distance is not None and spec.min_range_m - 1e-12 <= distance <= spec.max_range_m
        if fix:
            x, y, yaw = self.sensor_pose()
            multiplier = 1.0
            if spec.speed_noise or spec.turn_noise:
                vx, vy = self.robot.point_velocity(self.mount - self.robot.cg_offset)
                multiplier += spec.speed_noise * math.hypot(vx, vy)
                multiplier += spec.turn_noise * abs(self.robot.qdot[2])
            if distance < spec.near_range_m and spec.near_range_m > spec.min_range_m:
                multiplier *= 1 + 2 * (spec.near_range_m - distance) / (
                    spec.near_range_m - spec.min_range_m
                )
            sigma = (spec.position_noise_m + spec.range_noise * distance) * multiplier
            if sigma:
                x, y = x + rng.normal(0.0, sigma), y + rng.normal(0.0, sigma)
            heading = 90.0 - math.degrees(yaw)
            if spec.heading_noise_deg:
                heading += rng.normal(0.0, spec.heading_noise_deg * multiplier)
            if self._heading is not None:  # keep the cumulative count continuous
                heading = self._heading + (heading - self._heading + 180.0) % 360.0 - 180.0
            self._heading, self._position = heading, (x, y)
            self._error, self._since_fix = sigma, 0.0
        elif self._heading is None:
            return None  # no fix yet
        else:
            self._heading += rate * dt
            self._since_fix += dt
        error = self._error + spec.error_growth_m_s * self._since_fix
        return GpsReading(
            x_m=self._position[0],
            y_m=self._position[1],
            heading_deg=self._heading % 360.0,
            rotation_deg=self._heading,
            error_m=error,
            gyro_z_deg_s=rate,
            fix=fix,
        )


def ray_to_walls(x: float, y: float, angle: float, half_w: float, half_h: float) -> float | None:
    """Distance (mm) from (x, y) along ``angle`` to the inside of a centered rectangle."""
    if abs(x) >= half_w or abs(y) >= half_h:
        return None  # sensor outside the field
    dx, dy = math.cos(angle), math.sin(angle)
    hits = []
    if dx > 1e-12:
        hits.append((half_w - x) / dx)
    elif dx < -1e-12:
        hits.append((-half_w - x) / dx)
    if dy > 1e-12:
        hits.append((half_h - y) / dy)
    elif dy < -1e-12:
        hits.append((-half_h - y) / dy)
    return min(hits) * 1000.0
