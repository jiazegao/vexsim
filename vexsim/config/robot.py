"""Robot definition schema: the structure and per-field rules of a robot YAML file.

Values stay in VEX-facing units (inches, degrees, rpm). Cross-field rules
(port conflicts, footprint containment, drivetrain layout) live in
``vexsim.config.checks``. Frames and sign conventions are documented in
docs/conventions.md.
"""

from __future__ import annotations

import math
from functools import lru_cache
from typing import Annotated, Literal, get_args

from pydantic import (
    AfterValidator,
    BaseModel,
    BeforeValidator,
    ConfigDict,
    Field,
    FiniteFloat,
    StrictBool,
    StrictInt,
    field_validator,
    model_validator,
)

from vexsim.geometry import Circle, Outline, Polygon, polygon_problem
from vexsim.units import in_to_m
from vexsim.v5 import (
    CARTRIDGE_FREE_RPM,
    MOTOR_5_5W_POWER_W,
    MOTOR_11W_POWER_W,
    SMART_PORT_COUNT,
)

PositiveFloat = Annotated[float, Field(gt=0, allow_inf_nan=False)]
Vec2 = tuple[FiniteFloat, FiniteFloat]
Name = Annotated[str, Field(pattern=r"^[A-Za-z_][A-Za-z0-9_]*$")]

# An 11W motor's gear cartridge, or "5.5w": the 5.5W motor, which has none (its fixed
# gearing gives 200 rpm)
Cartridge = Literal["red", "green", "blue", "5.5w"]
WheelType = Literal["omni", "traction", "mecanum"]
DrivetrainType = Literal["differential", "xdrive", "mecanum", "hdrive"]
Rules = Literal["override", "pinnacle"]
RULES = get_args(Rules)
NoisePreset = Literal[
    "ideal", "default", "legacy", "uncalibrated", "calibrated", "harsh", "measured", "spec"
]
NOISE_PRESETS = get_args(NoisePreset)
BatteryPreset = Literal["v5_default"]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


def _check_motor_port(port: int) -> int:
    if port == 0 or abs(port) > SMART_PORT_COUNT:
        raise ValueError(
            f"motor port must be 1..{SMART_PORT_COUNT} (negative = reversed), got {port}"
        )
    return port


MotorPort = Annotated[StrictInt, AfterValidator(_check_motor_port)]
SensorPort = Annotated[StrictInt, Field(ge=1, le=SMART_PORT_COUNT)]


def ratio_value(ratio: str | float) -> float:
    """Wheel-side speed divided by motor-side speed.

    ``"36:48"`` means a 36-tooth gear on the motor driving a 48-tooth gear on
    the wheel, so the wheel turns at 36/48 = 0.75x motor speed.
    """
    if isinstance(ratio, str):
        parts = ratio.split(":")
        if len(parts) != 2:
            raise ValueError(
                f"gear ratio {ratio!r} must be 'driving:driven' teeth (e.g. \"36:48\") or a number"
            )
        try:
            driving, driven = float(parts[0]), float(parts[1])
        except ValueError:
            raise ValueError(f"gear ratio {ratio!r} must contain two numbers") from None
        value = driving / driven if driven else math.inf
    else:
        value = float(ratio)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"gear ratio {ratio!r} must be positive and finite")
    return value


def _normalize_ratio(value: object) -> str | float:
    if isinstance(value, bool) or not isinstance(value, int | float | str):
        raise ValueError("gear ratio must be a number or 'driving:driven' teeth, e.g. \"36:48\"")
    normalized = value.strip() if isinstance(value, str) else float(value)
    ratio_value(normalized)
    return normalized


def _normalize_inertia(value: object) -> str | float:
    if value == "auto":
        return "auto"
    if isinstance(value, bool) or not isinstance(value, int | float):
        raise ValueError("inertia_kgm2 must be 'auto' or a positive number")
    if not math.isfinite(value) or value <= 0:
        raise ValueError("inertia_kgm2 must be positive and finite")
    return float(value)


GearRatio = Annotated[str | float, BeforeValidator(_normalize_ratio)]
Inertia = Annotated[Literal["auto"] | float, BeforeValidator(_normalize_inertia)]


class RectPart(_Model):
    """A rectangle in the robot's shape."""

    type: Literal["rect"]
    pos_in: Vec2 = (0.0, 0.0)  # center
    size_in: tuple[PositiveFloat, PositiveFloat]  # length (along its heading) by width
    heading_deg: FiniteFloat = 0.0  # rotation of its length axis, CCW from robot +x


class CirclePart(_Model):
    """A circle in the robot's shape."""

    type: Literal["circle"]
    pos_in: Vec2 = (0.0, 0.0)  # center
    diameter_in: PositiveFloat


class OutlinePart(_Model):
    """A closed outline in the robot's shape: straight edges from point to point, and from
    the last point back to the first. Its edges mustn't cross."""

    type: Literal["outline"]
    points_in: Annotated[tuple[Vec2, ...], Field(min_length=3)]

    @model_validator(mode="after")
    def _simple(self) -> OutlinePart:
        problem = polygon_problem(self.points_in)
        if problem:
            raise ValueError(
                f"the outline's points (numbered from 0) don't make a shape: {problem}"
            )
        return self


ShapePart = Annotated[RectPart | CirclePart | OutlinePart, Field(discriminator="type")]
SHAPE_TYPES = ("rect", "circle", "outline")


class BodyConfig(_Model):
    mass_kg: PositiveFloat
    inertia_kgm2: Inertia = "auto"
    # The robot seen from above, in the robot frame: either a rectangle centered on the
    # origin, length (x) by width (y), or a shape made of rectangles, circles and outlines
    # (where they overlap they merge: only the outside edge touches anything).
    footprint_in: tuple[PositiveFloat, PositiveFloat] | None = None
    shape: tuple[ShapePart, ...] | None = None
    cg_in: tuple[FiniteFloat, FiniteFloat, PositiveFloat]  # x, y, height above the floor
    battery: BatteryPreset = "v5_default"

    @model_validator(mode="after")
    def _one_shape(self) -> BodyConfig:
        if self.footprint_in is None and self.shape is None:
            raise ValueError(
                "the body needs footprint_in: [length, width] (a rectangle centered on the "
                "robot's origin) or shape: (rectangles, circles and outlines)"
            )
        if self.footprint_in is not None and self.shape is not None:
            raise ValueError("the body has both footprint_in and shape; keep one")
        if self.shape == ():
            raise ValueError("the body's shape needs a part: a rect, a circle or an outline")
        return self

    @property
    def outline(self) -> Outline:
        """The robot seen from above, in inches, robot frame."""
        return _outline(self.footprint_in, self.shape)

    @property
    def size_in(self) -> tuple[float, float]:
        """Length (x) by width (y) of the box around the robot, in its own frame."""
        if self.shape is None:
            return self.footprint_in
        x0, y0, x1, y1 = self.outline.bounds
        return x1 - x0, y1 - y0

    def yaw_inertia_kgm2(self) -> float:
        """Explicit inertia, or a uniform plate over the robot's shape when set to 'auto'
        (a uniform box over the footprint: m(L^2 + W^2)/12)."""
        if self.inertia_kgm2 != "auto":
            return self.inertia_kgm2
        if self.shape is None:
            length, width = (in_to_m(v) for v in self.footprint_in)
            return self.mass_kg * (length**2 + width**2) / 12.0
        area, _, polar = self.outline.moments  # inches
        return self.mass_kg * in_to_m(1.0) ** 2 * polar / area


@lru_cache(maxsize=64)
def _outline(footprint: tuple[float, float] | None, shape: tuple | None) -> Outline:
    if shape is None:
        return Outline([Polygon.rect((0.0, 0.0), footprint)])
    parts = []
    for part in shape:
        if part.type == "rect":
            parts.append(Polygon.rect(part.pos_in, part.size_in, math.radians(part.heading_deg)))
        elif part.type == "circle":
            parts.append(Circle(tuple(part.pos_in), part.diameter_in / 2))
        else:
            parts.append(Polygon.of(part.points_in))
    return Outline(parts)


class WheelConfig(_Model):
    name: Name
    pos_in: Vec2
    heading_deg: FiniteFloat = 0.0  # rolling direction, CCW from robot +x
    type: WheelType
    diameter_in: PositiveFloat
    drop_in: Annotated[float, Field(ge=0, le=0.5)] = 0.0  # lowered by this much (drop center)
    # Mecanum only: axis of the rollers touching the ground, CCW from the rolling
    # direction, seen from above. The usual layout is -45 front-left and back-right,
    # +45 front-right and back-left.
    roller_angle_deg: Annotated[float, Field(gt=-90, lt=90, allow_inf_nan=False)] | None = None

    @property
    def roller_angle(self) -> float:
        """Roller angle in degrees (0 for omni and traction wheels)."""
        return self.roller_angle_deg or 0.0


def _check_5_5w(motors: tuple[int, ...], cartridge: str, small: tuple[int, ...]) -> None:
    """``motors_5_5w`` names some of ``motors``, among an 11W cartridge's."""
    if not small:
        return
    if cartridge == "5.5w":
        raise ValueError("cartridge 5.5w makes every motor a 5.5W one already: drop motors_5_5w")
    ports, seen = {abs(p) for p in motors}, set()
    for port in small:
        if abs(port) not in ports:
            raise ValueError(f"motors_5_5w names port {abs(port)}, which isn't among the motors")
        if abs(port) in seen:
            raise ValueError(f"motors_5_5w names port {abs(port)} twice")
        seen.add(abs(port))
    if seen == ports:
        raise ValueError("every motor is in motors_5_5w: write cartridge: 5.5w instead")


class _MotorSet:
    """What a drive group and a mechanism say of their motors, beyond their ports."""

    motors: tuple[int, ...]
    cartridge: str
    motors_5_5w: tuple[int, ...]

    def motor_cartridge(self, port: int) -> str:
        """The cartridge of the motor on ``port``, or "5.5w" for a 5.5W motor."""
        if self.cartridge == "5.5w" or abs(port) in {abs(p) for p in self.motors_5_5w}:
            return "5.5w"
        return self.cartridge

    def motor_gear(self, port: int) -> float:
        """The speed of the motor on ``port`` for a unit of its cartridge motors' (the
        group's or mechanism's own): 1, or for a 5.5W motor among an 11W cartridge's motors,
        geared to turn it as fast at its rated 200 rpm as they do at theirs (1/3 among blue)."""
        if self.cartridge != "5.5w" and self.motor_cartridge(port) == "5.5w":
            return CARTRIDGE_FREE_RPM["5.5w"] / CARTRIDGE_FREE_RPM[self.cartridge]
        return 1.0

    @property
    def power_w(self) -> float:
        """Its motors' power together, as the V5RC motor rule counts it."""
        return sum(
            MOTOR_5_5W_POWER_W if self.motor_cartridge(p) == "5.5w" else MOTOR_11W_POWER_W
            for p in self.motors
        )


class GearGroupConfig(_MotorSet, _Model):
    motors: Annotated[tuple[MotorPort, ...], Field(min_length=1)]
    cartridge: Cartridge
    ratio: GearRatio = 1.0
    wheels: Annotated[tuple[Name, ...], Field(min_length=1)]
    # The 5.5W motors among an 11W cartridge's motors (by port): geared to turn the wheels as
    # fast at their 200 rpm as the cartridge's motors do at their rated speed
    motors_5_5w: tuple[MotorPort, ...] = ()

    @model_validator(mode="after")
    def _small_motors(self) -> GearGroupConfig:
        _check_5_5w(self.motors, self.cartridge, self.motors_5_5w)
        return self

    @property
    def speed_ratio(self) -> float:
        return ratio_value(self.ratio)

    @property
    def motor_free_rpm(self) -> float:
        return CARTRIDGE_FREE_RPM[self.cartridge]

    @property
    def wheel_free_rpm(self) -> float:
        return self.motor_free_rpm * self.speed_ratio


class DrivetrainConfig(_Model):
    type: DrivetrainType
    max_lateral_accel: PositiveFloat | None = None  # motion planning only, in/s²
    wheels: Annotated[tuple[WheelConfig, ...], Field(min_length=1)]
    gearing: Annotated[dict[Name, GearGroupConfig], Field(min_length=1)]

    def wheel(self, name: str) -> WheelConfig:
        for wheel in self.wheels:
            if wheel.name == name:
                return wheel
        raise KeyError(name)


class MechanismConfig(_MotorSet, _Model):
    """Motors that drive something other than the wheels: a lift, an intake, an arm.

    The mechanism is one rotating output (a lift's spool, a roller, an arm's
    pivot) geared to its motors. Load values are at that output; positions are
    output degrees from where it starts, positive in its motors' positive
    direction (a negative port is reversed, as in the drive's gearing groups).
    ``ratio`` gears its cartridge's motors; 5.5W motors among them (``motors_5_5w``)
    are geared to turn it as fast at their 200 rpm as those do at their rated speed.
    """

    motors: Annotated[tuple[MotorPort, ...], Field(min_length=1)]
    cartridge: Cartridge
    powered_by_drive: StrictBool = False  # mechanical link to the base, for rule R11b
    ratio: GearRatio = 1.0  # output speed / motor speed, e.g. "12:48" (a 4:1 reduction)
    inertia_kgm2: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 0.0  # load, at the output
    # Constant torque pulling the output toward negative angles: a lift's weight
    # times its spool radius. Negative pulls the other way.
    load_torque_nm: FiniteFloat = 0.0
    friction_nm: Annotated[float, Field(ge=0, allow_inf_nan=False)] = 0.0  # Coulomb, at the output
    # Hard stops, in output degrees from the starting position (so low <= 0 <= high)
    range_deg: tuple[FiniteFloat, FiniteFloat] | None = None
    motors_5_5w: tuple[MotorPort, ...] = ()  # the 5.5W motors among the cartridge's (by port)

    @property
    def speed_ratio(self) -> float:
        return ratio_value(self.ratio)

    @model_validator(mode="after")
    def _small_motors(self) -> MechanismConfig:
        _check_5_5w(self.motors, self.cartridge, self.motors_5_5w)
        return self

    @model_validator(mode="after")
    def _range_contains_start(self) -> MechanismConfig:
        if self.range_deg is not None:
            low, high = self.range_deg
            if not low <= 0.0 <= high or low == high:
                raise ValueError(
                    "range_deg must be [low, high] with low <= 0 <= high: the mechanism starts "
                    "at 0, between its hard stops"
                )
        return self


class TrackingWheelConfig(_Model):
    pos_in: Vec2
    heading_deg: FiniteFloat = 0.0
    diameter_in: PositiveFloat


class ImuConfig(_Model):
    type: Literal["imu"]
    port: SensorPort
    pos_in: Vec2 = (0.0, 0.0)
    mount_yaw_deg: FiniteFloat = 0.0
    noise: NoisePreset = "default"
    # This IMU's own scale error, if measured: (reading - true) / true for a full turn, e.g.
    # 0.0025 for an IMU that reads 360.91 deg per real 360. Without it each simulated IMU
    # draws a random one (sensor.imu.scale_error).
    scale_error: Annotated[float, Field(gt=-0.5, lt=0.5, allow_inf_nan=False)] | None = None
    scale_error_cw: Annotated[float, Field(gt=-0.5, lt=0.5, allow_inf_nan=False)] | None = None
    scale_error_ccw: Annotated[float, Field(gt=-0.5, lt=0.5, allow_inf_nan=False)] | None = None


class RotationConfig(_Model):
    type: Literal["rotation"]
    port: SensorPort
    reversed: StrictBool = False
    tracking_wheel: TrackingWheelConfig | None = None
    noise: NoisePreset = "default"


Share = Annotated[float, Field(ge=0, lt=1, allow_inf_nan=False)]
Fraction = Annotated[float, Field(ge=0, le=1, allow_inf_nan=False)]


class OcclusionConfig(_Model):
    """Episodes in which something that isn't on the field stands in front of a distance
    sensor (phase 25.1): ``share`` of its samples, in episodes of ``samples`` samples on
    average, read short, each episode at its own fraction (from ``fraction``) of the
    distance to what the sensor would have seen."""

    share: Share
    samples: PositiveFloat = 30.0
    fraction: tuple[Fraction, Fraction] = (0.15, 0.95)

    @model_validator(mode="after")
    def _ordered(self) -> OcclusionConfig:
        if self.fraction[0] > self.fraction[1]:
            raise ValueError("fraction is [lowest, highest]")
        return self


class OccluderConfig(_Model):
    """Part of the robot that comes in front of a distance sensor (phase 25.1): while each
    mechanism ``when`` names is within its range of output angles (degrees from the start),
    the sensor reads ``mm`` away, with an object size from ``size`` (each reading's drawn
    between the two) and, if given, this ``confidence``."""

    when: dict[Name, tuple[FiniteFloat, FiniteFloat]] = Field(min_length=1)
    # A pair gives the distances at the two ends of a single mechanism's angle range.
    mm: PositiveFloat | tuple[PositiveFloat, PositiveFloat]
    size: tuple[Annotated[int, Field(ge=-1, le=400)], Annotated[int, Field(ge=-1, le=400)]] = (
        400,
        400,
    )
    confidence: Annotated[int, Field(ge=0, le=63)] | None = None

    @model_validator(mode="after")
    def _ordered(self) -> OccluderConfig:
        for name, (low, high) in self.when.items():
            if low > high:
                raise ValueError(f"when.{name} is [lowest, highest] degrees")
        if isinstance(self.mm, tuple):
            if len(self.when) != 1 or any(a == b for a, b in self.when.values()):
                raise ValueError("paired mm needs one mechanism with a nonzero angular range")
        if self.size[0] > self.size[1]:
            raise ValueError("size is [smallest, largest]")
        return self


class DistanceConfig(_Model):
    type: Literal["distance"]
    port: SensorPort
    pos_in: Vec2
    heading_deg: FiniteFloat = 0.0
    # Height of the beam above the floor. Field elements with a height_in at or below it
    # pass under the beam; without it the sensor sees every element.
    height_in: PositiveFloat | None = None
    noise: NoisePreset = "default"
    # What it reads that isn't on the field (phase 25.1): none unless given.
    occlusion: OcclusionConfig | None = None
    occluders: tuple[OccluderConfig, ...] = ()
    # The chance a field wall met 35-45 and 45-50 degrees off square reads short, 0.5 to 0.95
    # of the way (phase 25.2; never unless given).
    glancing_short: tuple[Fraction, Fraction] | None = None
    # Its object sizes against the other sensors', for the same target (phase 25.7)
    size_gain: PositiveFloat = 1.0
    latency_ms: Annotated[float, Field(ge=0, allow_inf_nan=False)] | None = None
    # Its own bias (phase 25.9): it reads (1 + scale) times the distance, plus offset_in
    scale: Annotated[float, Field(gt=-0.5, lt=0.5, allow_inf_nan=False)] = 0.0
    offset_in: Annotated[float, Field(ge=-12, le=12, allow_inf_nan=False)] = 0.0


class GpsConfig(_Model):
    type: Literal["gps"]
    port: SensorPort
    pos_in: Vec2  # where the sensor sits
    mount_yaw_deg: FiniteFloat = 0.0  # direction its camera faces, CCW from robot +x
    noise: NoisePreset = "default"


SensorConfig = Annotated[
    ImuConfig | RotationConfig | DistanceConfig | GpsConfig, Field(discriminator="type")
]
SENSOR_TYPES = ("imu", "rotation", "distance", "gps")

OverrideKey = Annotated[str, Field(pattern=r"^[a-z][a-z0-9_]*(\.[a-z0-9_]+)+$")]


class UnpluggedMotor(_Model):
    """A motor still mounted, with no active port or torque in the simulation."""

    power_w: Literal[5.5, 11]
    drive: StrictBool = False


class RobotConfig(_Model):
    rules: Rules | None = None
    unplugged_motors: tuple[UnpluggedMotor, ...] = ()
    version: Literal[1] = 1
    name: str | None = None
    body: BodyConfig
    drivetrain: DrivetrainConfig
    mechanisms: dict[Name, MechanismConfig] = Field(default_factory=dict)
    sensors: tuple[SensorConfig, ...] = ()
    # Dotted model-parameter overrides, e.g. "wheel.omni.lateral_mu" (docs/models.md).
    overrides: dict[OverrideKey, bool | int | float | str] = Field(default_factory=dict)

    @field_validator("overrides")
    @classmethod
    def _on_and_off_are_words(cls, overrides: dict) -> dict:
        # Imported here: vexsim.physics.params imports vexsim.config
        from vexsim.physics.params import as_word

        return {key: as_word(key, value) for key, value in overrides.items()}

    @property
    def drive_w(self) -> float:
        active = sum(g.power_w for g in self.drivetrain.gearing.values())
        return active + sum(m.power_w for m in self.unplugged_motors if m.drive)

    @property
    def total_w(self) -> float:
        mechanisms = sum(m.power_w for m in self.mechanisms.values())
        return (
            self.drive_w + mechanisms + sum(m.power_w for m in self.unplugged_motors if not m.drive)
        )


ROBOT_MODELS: tuple[type[BaseModel], ...] = (
    UnpluggedMotor,
    RobotConfig,
    BodyConfig,
    RectPart,
    CirclePart,
    OutlinePart,
    DrivetrainConfig,
    WheelConfig,
    GearGroupConfig,
    MechanismConfig,
    TrackingWheelConfig,
    ImuConfig,
    RotationConfig,
    DistanceConfig,
    OcclusionConfig,
    OccluderConfig,
    GpsConfig,
)
