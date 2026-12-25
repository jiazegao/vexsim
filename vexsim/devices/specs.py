"""Sensor timing and error parameters, with named presets.

Every sensor in a robot config picks a preset (``noise: uncalibrated`` for example);
``overrides`` such as ``sensor.imu.scale_error: 0.01`` then adjust one field for
every sensor of that type. "Static" errors (diameter, mounting, scale factor)
are drawn once per device from a named static stream; the rest are drawn every sample.

Sources and estimates are listed in docs/models.md.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace
from typing import Any, ClassVar


def _check(spec: Any, prefix: str) -> None:
    choices = getattr(spec, "choices", {})
    for f in fields(spec):
        value = getattr(spec, f.name)
        if f.name in choices:
            if value not in choices[f.name]:
                words = ", ".join(choices[f.name])
                raise ValueError(f"{prefix}.{f.name} must be one of {words}, got {value!r}")
            continue
        if f.name in {"diameter_bias", "scrub_bias", "scale_error_mean", "scale_temp_per_c"}:
            if not math.isfinite(value) or abs(value) >= 0.5:
                raise ValueError(f"{prefix}.{f.name} must be between -0.5 and 0.5")
            continue
        if not (math.isfinite(value) and value >= 0):
            raise ValueError(f"{prefix}.{f.name} must be >= 0, got {value}")
    period = getattr(spec, "period_ms", 1.0)
    if period <= 0 or period != round(period):
        raise ValueError(f"{prefix}.period_ms must be a positive whole number of ms, got {period}")


@dataclass(frozen=True)
class MotorSensorSpec:
    phase: str = "together"
    choices: ClassVar[dict[str, tuple[str, ...]]] = {"phase": ("random", "together")}
    whole: ClassVar[tuple[str, ...]] = ("period_ms",)  # its settings that are whole numbers
    period_ms: float = 10.0  # motors report every 10 ms
    latency_ms: float = 5.0  # estimate
    counts_per_core_rev: float = (
        50.0  # 1800/900/300 counts per output rev (red/green/blue); 0 = exact
    )
    velocity_noise: float = 0.005  # std. dev. as a fraction of rated speed (estimate)

    def __post_init__(self) -> None:
        _check(self, "sensor.motor")


@dataclass(frozen=True)
class RotationSensorSpec:
    phase: str = "together"
    liftoff_over_elements: str = "off"  # ignore wheel travel across low field elements
    choices: ClassVar[dict[str, tuple[str, ...]]] = {
        "phase": ("random", "together"),
        "liftoff_over_elements": ("off", "on"),
    }
    whole: ClassVar[tuple[str, ...]] = ("period_ms",)
    period_ms: float = 10.0  # PROS default data rate
    latency_ms: float = 5.0  # estimate
    resolution_deg: float = 0.088  # 4096 counts/rev; 0 = exact
    noise_deg: float = 0.02  # white noise on each reading (estimate)
    diameter_bias: float = 0.0  # signed mean fractional change in rolling diameter
    yaw_error_deg: float = 0.0  # per-device standard deviation of mounting yaw
    scrub_bias: float = 0.0  # signed fraction of sideways travel counted as forward
    diameter_error: float = 0.005  # per device, fraction of diameter (estimate)
    offset_error_in: float = 0.05  # per device and axis, mounting position error (estimate)
    scrub: float = 0.01  # wheel rotation picked up per unit of sideways travel (estimate)
    liftoff_rate_hz: float = 0.0  # random moments when the wheel loses contact
    liftoff_duration_s: float = 0.05

    def __post_init__(self) -> None:
        _check(self, "sensor.rotation")


@dataclass(frozen=True)
class ImuSpec:
    phase: str = "together"
    choices: ClassVar[dict[str, tuple[str, ...]]] = {"phase": ("random", "together")}
    whole: ClassVar[tuple[str, ...]] = ("period_ms",)
    period_ms: float = 10.0
    latency_ms: float = 5.0  # estimate
    calibration_s: float = 2.0  # robot must stay still; heading reads PROS_ERR meanwhile
    raw_bias_deg_s: float = 0.3  # per device gyro bias before calibration removes it (estimate)
    rate_noise_deg_s: float = 0.05  # white noise per sample; sets post-calibration drift
    bias_walk_deg_s: float = 0.0005  # bias random walk per sqrt(second) (estimate)
    scale_error_mean: float = 0.0  # mean fractional gyro gain error
    scale_temp_per_c: float = 0.0  # fractional gain change per °C above 25 °C
    scale_error: float = 0.005  # per device, fraction; calibration does NOT remove it
    heading_noise_deg: float = 0.01  # white noise on each heading reading

    def __post_init__(self) -> None:
        _check(self, "sensor.imu")


@dataclass(frozen=True)
class DistanceSensorSpec:
    period_ms: float = 33.0  # ~30 Hz (community-reported)
    latency_ms: float = 10.0  # estimate
    min_range_mm: float = 20.0
    max_range_mm: float = 2000.0
    scale_error: float = 0.0  # per-device fractional standard deviation
    offset_error_in: float = 0.0  # per-device offset standard deviation in inches
    short_noise_mm: float = 7.5  # std. dev. below 200 mm (VEX: about +/-15 mm)
    long_noise_fraction: float = 0.025  # std. dev. above 200 mm (VEX: about +/-5%)
    noise_floor_mm: float = 0.0  # above 200 mm, the std. dev. is at least this (phase 25.9)
    # Real sensors miss surfaces met at a glancing angle far away: past glancing_deg off
    # square and glancing_mm, a reading is missed this often (0: never).
    glancing_miss: float = 0.0
    glancing_deg: float = 45.0
    glancing_mm: float = 1500.0
    # The confidence (0 to 63) a reading comes with: 63, less this per meter past 0.2 m and
    # per degree off square.
    confidence_per_m: float = 0.0
    confidence_per_deg: float = 0.0
    # A field wall met more than 50 degrees off square reads this fraction of the distance,
    # and more than 60 degrees off, grazing_60 (phase 25.2; 1: as far as it is).
    grazing_50: float = 1.0
    grazing_60: float = 1.0
    # Timing (phase 25.3): each period this many ms longer or shorter, uniformly (in whole
    # ms), and whether every distance sensor samples at once from the start ("together") or
    # each at its own random phase ("random").
    period_jitter_ms: float = 0.0
    phase: str = "together"
    # Confidence (phase 25.4): "linear" (above) or "table", drawn from 1239E's logs' table by
    # the distance and how far the reading is off it, 10 at 200 mm or less; and with "table",
    # gross_errors "table" adds each confidence bucket's share of gross errors, as the logs'.
    confidence: str = "linear"
    gross_errors: str = "none"
    # The beam (phase 25.5): "ray", one ray along the axis (today's), or "cone": beam_rays
    # rays across +/- beam_half_deg, each weighted by a Gaussian of beam_sigma_deg off the
    # axis and cos(incidence) / distance^beam_power, their distances put in bins of
    # beam_bin_in; the heaviest ray of the heaviest bin is what it reads (one surface, never
    # between two). The cone's numbers are fitted to how often the logs read a pin by its
    # angle off the axis (docs/models.md).
    beam: str = "ray"
    # Object size (phase 25.7): "fixed", 400 for anything (today's), or "model", from 1239E's
    # logs by the reading's confidence, its distance and angle, the target's reflectivity and
    # the sensor's size_gain, -1 as often as a weak return gives none (devices/confidence.py)
    object_size: str = "fixed"
    beam_rays: float = 25.0
    beam_half_deg: float = 8.0
    beam_sigma_deg: float = 7.0
    beam_power: float = 1.0
    beam_bin_in: float = 1.5

    choices: ClassVar[dict[str, tuple[str, ...]]] = {
        "phase": ("together", "random"),
        "confidence": ("linear", "table"),
        "gross_errors": ("none", "table"),
        "beam": ("ray", "cone"),
        "object_size": ("fixed", "model"),
    }
    whole: ClassVar[tuple[str, ...]] = ("period_ms", "beam_rays")

    @property
    def own_clock(self) -> bool:
        """Whether each sensor samples on a clock of its own (jitter, or its own phase)."""
        return self.period_jitter_ms > 0 or self.phase != "together"

    def __post_init__(self) -> None:
        _check(self, "sensor.distance")
        if self.period_jitter_ms >= self.period_ms:
            raise ValueError("sensor.distance.period_jitter_ms must be less than period_ms")
        if self.gross_errors != "none" and self.confidence != "table":
            raise ValueError("sensor.distance.gross_errors needs confidence: table")
        if self.beam_rays < 2 or self.beam_rays != round(self.beam_rays):
            raise ValueError("sensor.distance.beam_rays must be a whole number, 2 or more")
        if self.beam_sigma_deg <= 0 or self.beam_bin_in <= 0:
            raise ValueError("sensor.distance.beam_sigma_deg and beam_bin_in must be positive")
        if self.glancing_miss > 1:
            raise ValueError("sensor.distance.glancing_miss is a probability: 0 to 1")
        for name in ("grazing_50", "grazing_60"):
            if not 0 < getattr(self, name) <= 1:
                raise ValueError(f"sensor.distance.{name} is a fraction of the distance: 0 to 1")


@dataclass(frozen=True)
class GpsSpec:
    phase: str = "together"
    choices: ClassVar[dict[str, tuple[str, ...]]] = {"phase": ("random", "together")}
    whole: ClassVar[tuple[str, ...]] = ("period_ms",)
    period_ms: float = 20.0  # PROS's default data rate (estimate)
    latency_ms: float = 20.0  # camera exposure and processing (estimate)
    position_noise_m: float = 0.005  # std. dev. close to the code strip (estimate)
    range_noise: float = 0.004  # extra std. dev. per meter to the strip it reads (estimate)
    heading_noise_deg: float = 0.3  # (estimate)
    min_range_m: float = 0.3  # minimum visible strip distance
    near_range_m: float = 0.0  # extra uncertainty fades out here
    speed_noise: float = 0.0  # fractional increase per m/s
    turn_noise: float = 0.0  # fractional increase per rad/s
    max_range_m: float = 4.0  # farther than this the strip is too small to read (estimate)
    gyro_noise_deg_s: float = 0.1  # the internal gyro that carries heading between fixes
    error_growth_m_s: float = 0.05  # reported error growth while it has no fix (estimate)

    def __post_init__(self) -> None:
        _check(self, "sensor.gps")


SPEC_TYPES: dict[str, type] = {
    "motor": MotorSensorSpec,
    "rotation": RotationSensorSpec,
    "imu": ImuSpec,
    "distance": DistanceSensorSpec,
    "gps": GpsSpec,
}

_IDEAL = {
    "motor": MotorSensorSpec(latency_ms=0, counts_per_core_rev=0, velocity_noise=0),
    "rotation": RotationSensorSpec(
        latency_ms=0, resolution_deg=0, noise_deg=0, diameter_error=0, offset_error_in=0, scrub=0
    ),
    "imu": ImuSpec(
        latency_ms=0,
        raw_bias_deg_s=0,
        rate_noise_deg_s=0,
        bias_walk_deg_s=0,
        scale_error=0,
        heading_noise_deg=0,
    ),
    "distance": DistanceSensorSpec(latency_ms=0, short_noise_mm=0, long_noise_fraction=0),
    "gps": GpsSpec(
        latency_ms=0,
        position_noise_m=0,
        range_noise=0,
        heading_noise_deg=0,
        min_range_m=0,
        max_range_m=100,
        gyro_noise_deg_s=0,
    ),
}
_HARSH = {
    "motor": MotorSensorSpec(latency_ms=10, velocity_noise=0.02),
    "rotation": RotationSensorSpec(
        latency_ms=10,
        noise_deg=0.05,
        diameter_error=0.015,
        offset_error_in=0.15,
        scrub=0.03,
        liftoff_rate_hz=0.2,
    ),
    "imu": ImuSpec(
        latency_ms=10,
        raw_bias_deg_s=1.0,
        rate_noise_deg_s=0.15,
        bias_walk_deg_s=0.002,
        scale_error=0.015,
        heading_noise_deg=0.03,
    ),
    "distance": DistanceSensorSpec(latency_ms=20, short_noise_mm=15, long_noise_fraction=0.05),
    "gps": GpsSpec(
        latency_ms=40,
        position_noise_m=0.015,
        range_noise=0.01,
        heading_noise_deg=1.0,
        min_range_m=0.5,
        max_range_m=3.0,
        gyro_noise_deg_s=0.3,
    ),
}
# Default keeps the pre-22 estimates until real-robot measurements justify a switch.
_LEGACY = {kind: cls() for kind, cls in SPEC_TYPES.items()}
_MEASURED = DistanceSensorSpec(
    period_ms=36,
    period_jitter_ms=1,
    phase="random",
    latency_ms=4,
    short_noise_mm=1.5,
    long_noise_fraction=0.003,
    noise_floor_mm=1.5,
    confidence="table",
    object_size="model",
)
_GPS = GpsSpec(
    min_range_m=13.5 * 0.0254, near_range_m=20 * 0.0254, speed_noise=0.6, turn_noise=0.15
)
_UNCALIBRATED = {
    **_LEGACY,
    "rotation": RotationSensorSpec(
        diameter_bias=-0.01,
        diameter_error=0.01,
        offset_error_in=0.08,
        yaw_error_deg=1.0,
        scrub_bias=-0.008,
        liftoff_rate_hz=0.1,
        liftoff_duration_s=0.15,
    ),
    "imu": ImuSpec(scale_error_mean=-0.0085, scale_error=0.005),
    "distance": replace(_MEASURED, scale_error=0.025, offset_error_in=0.45),
    "gps": _GPS,
}
_CALIBRATED = {
    **_LEGACY,
    "rotation": RotationSensorSpec(
        diameter_error=0.001, offset_error_in=0.01, yaw_error_deg=0.1, scrub=0.003
    ),
    "imu": ImuSpec(scale_error=0.001),
    "distance": _MEASURED,
    "gps": _GPS,
}
PRESETS: dict[str, dict[str, Any]] = {
    "ideal": _IDEAL,
    "default": _LEGACY,
    "legacy": _LEGACY,
    "uncalibrated": _UNCALIBRATED,
    "calibrated": _CALIBRATED,
    "measured": {**_LEGACY, "distance": _MEASURED},
    "spec": _LEGACY,
    "harsh": _HARSH,
    # Replaying a robot log (vexsim.calibration): the state every millisecond, no errors.
    "replay": {kind: replace(spec, period_ms=1.0) for kind, spec in _IDEAL.items()},
}


def preset_label(config, noise: str | None) -> str:
    """Name a global preset or the individual presets used by a mixed robot."""

    def label(name):
        return "default (legacy)" if name == "default" else name

    if noise is not None:
        return label(noise)
    if all(s.noise == "default" for s in config.sensors):
        return label("default")
    ports = [f"{s.type} {s.port} {label(s.noise)}" for s in config.sensors]
    return "motors default (legacy), " + ", ".join(ports)


def sensor_spec(
    kind: str, preset: str = "default", overrides: dict[str, float | str] | None = None
):
    """The spec for one sensor type under a preset, with per-field overrides applied."""
    return replace(PRESETS[preset][kind], **(overrides or {}))
