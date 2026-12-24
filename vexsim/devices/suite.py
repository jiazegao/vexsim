"""All of a robot's devices, wired into the world loop."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace

import numpy as np

from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.core.rng import RngStreams
from vexsim.devices.devices import (
    Device,
    DistanceDevice,
    GpsDevice,
    ImuDevice,
    MotorDevice,
    RotationDevice,
)
from vexsim.devices.frame import SensorFrame
from vexsim.devices.specs import sensor_spec
from vexsim.physics.robot import Robot
from vexsim.physics.world import PRIORITY_SENSOR, World

STATIC = {  # each device's own errors, drawn once: not noise
    "rotation": {
        "diameter_error": 0.0,
        "offset_error_in": 0.0,
        "diameter_bias": 0.0,
        "scrub_bias": 0.0,
        "yaw_error_deg": 0.0,
        "liftoff_over_elements": "off",
        "liftoff_rate_hz": 0.0,
    },
    "distance": {"scale_error": 0.0, "offset_error_in": 0.0, "period_jitter_ms": 0.0},
    "imu": {
        "scale_error": 0.0,
        "scale_error_mean": 0.0,
        "scale_temp_per_c": 0.0,
        "raw_bias_deg_s": 0.0,
    },
}


def gps_note(
    robot: RobotConfig, field: FieldConfig, mode: str | None = None, remedy: str | None = None
) -> str | None:
    """What to say of a robot's GPS that can't work in this mode on this field, and how it could
    (None: it can, or the robot has none)."""
    ports = [str(sensor.port) for sensor in robot.sensors if sensor.type == "gps"]
    if not ports or field.has_strip(mode):
        return None
    if remedy is None:
        remedy = (
            "only Skills has one, unless the field's file says gps_strip: true"
            if field.gps_strip is None
            else "its file says gps_strip: false"
        )
    return (
        f"the GPS on port {' and '.join(ports)} gets no fix, with no code strip on the field's "
        f"walls for it to read: {remedy}"
    )


class SensorSuite:
    """Builds one device per port from the robot config and samples them.

    Add the robot to the world first, then ``attach`` the suite, so each tick
    runs: sample sensors -> controllers -> robot physics -> sensor integration.

    ``noise`` overrides every sensor's configured preset.
    Robot-config overrides like ``sensor.imu.scale_error`` apply
    on top of the preset. ``noise_only`` reads every sensor every millisecond with no
    latency, as a replay does, and without per-device errors: only its noise.
    """

    def __init__(
        self,
        robot: Robot,
        rng: RngStreams,
        *,
        field: FieldConfig | None = None,
        noise: str | None = None,
        arena=None,
        noise_only: bool = False,
    ):
        self.robot = robot
        field = field or FieldConfig()
        overrides: Mapping[str, dict[str, float | str]] = robot.params.sensor_overrides
        self.devices: dict[int, Device] = {}
        self._clocks: dict[int, np.random.Generator] = {}  # sensors on clocks of their own

        def spec(kind: str, preset: str):
            found = sensor_spec(kind, noise or preset, overrides.get(kind))
            if noise_only:  # a replay's timing and no per-device errors: the noise alone
                found = replace(
                    found, period_ms=1.0, latency_ms=0.0, phase="together", **STATIC.get(kind, {})
                )
            return found

        def streams(kind: str, port: int):
            return rng.stream(f"sensor.{kind}.{port}"), rng.stream(f"sensor.{kind}.{port}.static")

        for port, motor in sorted(robot.motors.items()):
            noisy, _ = streams("motor", port)
            self.devices[port] = MotorDevice(port, motor, spec("motor", "default"), noisy)
        for cfg in robot.config.sensors:
            noisy, static = streams(cfg.type, cfg.port)
            if cfg.type == "rotation":
                device = RotationDevice(cfg, robot, spec("rotation", cfg.noise), noisy, static)
                if device.spec.liftoff_over_elements == "on":
                    if arena is None and field.obstacles:
                        from vexsim.physics.arena import Arena

                        arena = Arena.of(field)
                    device.arena = arena
            elif cfg.type == "imu":
                device = ImuDevice(cfg, robot, spec("imu", cfg.noise), noisy, static)
            elif cfg.type == "gps":
                device = GpsDevice(cfg, robot, field, spec("gps", cfg.noise), noisy, arena)
            else:
                distance_spec = spec("distance", cfg.noise)
                if cfg.latency_ms is not None and not noise_only and noise != "replay":
                    distance_spec = replace(distance_spec, latency_ms=cfg.latency_ms)
                unmapped = (  # (a stream only for a sensor that reads things off the field)
                    rng.stream(f"sensor.distance.{cfg.port}.unmapped")
                    if cfg.occlusion
                    or cfg.occluders
                    or cfg.glancing_short
                    or distance_spec.confidence != "linear"
                    or distance_spec.object_size != "fixed"
                    else None
                )
                device = DistanceDevice(
                    cfg, robot, field, distance_spec, noisy, arena, unmapped, static
                )
                if distance_spec.own_clock:  # (phase 25.3: drawn from a stream of its own)
                    self._clocks[cfg.port] = rng.stream(f"sensor.distance.{cfg.port}.timing")
            self.devices[cfg.port] = device
        for port, device in self.devices.items():
            if device.spec.phase == "random" and port not in self._clocks:
                self._clocks[port] = rng.stream(f"sensor.{device.kind}.{port}.timing")

    def attach(self, world: World) -> SensorSuite:
        world.add_system(self)
        for port, device in self.devices.items():
            if device.kind == "distance" and port in self._clocks:
                self._on_its_own_clock(world, device, self._clocks[port])
                continue
            offset = (
                int(self._clocks[port].integers(round(device.period_ms)))
                if port in self._clocks
                else 0
            )
            device.attach(world, offset)
        return self

    @staticmethod
    def _on_its_own_clock(world: World, device: Device, clock: np.random.Generator) -> None:
        """Sample ``device`` every period give or take its jitter, from its own phase."""
        spec, name = device.spec, f"{device.kind}.{device.port}"
        period, jitter = spec.period_ms, spec.period_jitter_ms

        def sample(w: World) -> None:
            device.sample(w.clock.us)
            wait = round(period + clock.uniform(-jitter, jitter)) if jitter else period
            w.after(max(wait, 1), sample, priority=PRIORITY_SENSOR, name=name)

        first = int(clock.integers(0, round(period))) if spec.phase == "random" else 0
        world.after(first, sample, priority=PRIORITY_SENSOR, name=name)

    def step(self, world: World, dt: float) -> None:
        # Every millisecond, so only what has something to do is asked: the devices that
        # add up motion, and the ones with a reading waiting out its latency.
        robot, devices = self.robot, self.devices.values()
        for device in devices:
            if device.integrates:
                device.integrate(robot, dt)
        end_us = world.clock.us + world.dt_us
        for device in devices:
            if device._pending:
                device.publish(end_us)

    def frame(self, time: float) -> SensorFrame:
        groups: dict[str, dict] = {k: {} for k in ("motor", "rotation", "imu", "distance", "gps")}
        for port, device in self.devices.items():
            groups[device.kind][port] = device.value
        return SensorFrame(
            time=time,
            motors=groups["motor"],
            rotation=groups["rotation"],
            imu=groups["imu"],
            distance=groups["distance"],
            gps=groups["gps"],
        )

    def device(self, port: int) -> Device:
        return self.devices[port]
