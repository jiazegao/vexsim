"""What controllers produce, and the drivetrain facts they need."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Protocol

import numpy as np

from vexsim.algorithms.localization.base import Pose
from vexsim.config.robot import RobotConfig
from vexsim.devices.frame import SensorFrame
from vexsim.units import M_PER_IN
from vexsim.v5 import CARTRIDGE_FREE_RPM


@dataclass(frozen=True)
class DriveCommand:
    """Left/right drive output: volts (-12..12), or wheel surface speed in in/s."""

    left: float
    right: float
    mode: Literal["voltage", "velocity"] = "voltage"

    @classmethod
    def stop(cls) -> DriveCommand:
        return cls(0.0, 0.0)


@dataclass(frozen=True)
class ChassisGeometry:
    """Facts about the left and right sides a controller needs (inches)."""

    track_width_in: float
    wheel_diameter_in: float
    max_speed_in_s: float  # wheel surface speed at rated motor speed
    # Each wheel, from the back: how far ahead of the robot's middle it is, and how hard it can
    # push the robot sideways (in/s²). None: it's not known
    grip: tuple[tuple[float, float], ...] = ()

    @classmethod
    def from_config(cls, config: RobotConfig) -> ChassisGeometry:
        dt = config.drivetrain
        if dt.type not in ("differential", "hdrive"):
            raise ValueError(
                "chassis motions drive the left and right sides of a differential drive or "
                f"H-drive; an {dt.type} needs its own controller (e.g. in C++, kind: pros)"
            )
        left, right = dt.gearing["left"], dt.gearing["right"]

        def side_y(group) -> float:
            return sum(dt.wheel(w).pos_in[1] for w in group.wheels) / len(group.wheels)

        wheels = [dt.wheel(w) for w in (*left.wheels, *right.wheels)]
        diameter = sum(w.diameter_in for w in wheels) / len(wheels)
        rpm = CARTRIDGE_FREE_RPM[left.cartridge] * left.speed_ratio
        return cls(
            track_width_in=side_y(left) - side_y(right),
            wheel_diameter_in=diameter,
            max_speed_in_s=rpm / 60.0 * math.pi * diameter,
            grip=_sideways_grip(config),
        )

    @property
    def limits(self):
        """Shared trajectory limits for built-ins unless explicitly overridden."""
        from vexsim.algorithms.control.trajectory import Limits

        return Limits(0.7 * self.max_speed_in_s, 100.0, 40.0, self.track_width_in)

    def steer_point(self, lateral_accel: float) -> float:
        """How far ahead of its middle (in) the point of a robot is that goes the way it faces,
        on a bend as hard as ``lateral_accel`` (in/s²): the one to steer it by. The rest of the
        robot swings about that point, and what's behind it goes the wrong way first.

        The wheels hold a robot on a bend by sliding a little: those behind the point slide
        outwards, so they push inwards, and those ahead of it push outwards. It's where what's
        left of that is enough for the bend. Omni wheels all round need most of theirs for a hard
        one, so it's between the front ones. Grippy wheels hold it where they are.

        Never behind the middle: a point there answers too late to steer by.
        """
        inwards = -sum(push for _, push in self.grip)
        for ahead, push in self.grip:
            inwards += 2 * push
            if inwards >= lateral_accel:
                return max(0.0, ahead)
        return max(0.0, self.grip[-1][0]) if self.grip else 0.0

    def wheel_speeds(self, linear_in_s: float, angular_rad_s: float) -> tuple[float, float]:
        """Left/right surface speeds for a body speed and yaw rate (CCW positive)."""
        half = self.track_width_in / 2.0
        return linear_in_s - angular_rad_s * half, linear_in_s + angular_rad_s * half


def _sideways_grip(config: RobotConfig) -> tuple[tuple[float, float], ...]:
    """``ChassisGeometry.grip`` of a robot, from its wheels, their tread and its balance."""
    from vexsim.physics.chassis import NormalLoads
    from vexsim.physics.params import resolve_params

    params, body = resolve_params(config.overrides), config.body
    wheels, (x, y, height) = config.drivetrain.wheels, body.cg_in
    loads = NormalLoads(
        M_PER_IN * np.array([(w.pos_in[0] - x, w.pos_in[1] - y) for w in wheels]),
        M_PER_IN * np.array([w.drop_in for w in wheels]),
        params.chassis.wheel_stiffness_n_per_m,
        body.mass_kg * params.chassis.gravity_m_s2,
        M_PER_IN * height,
    )()
    force = 1 / (body.mass_kg * M_PER_IN)
    grip = [
        (w.pos_in[0], float(load) * params.wheel(w.type).channel_coefficients()[0][1] * force)
        for w, load in zip(wheels, loads, strict=True)
        if w.heading_deg % 180 == 0  # (an H-drive's strafing wheel rolls that way)
    ]
    return tuple(sorted(grip))


class Controller(Protocol):
    """A one-shot motion: built with its target, stepped every control tick until done."""

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand: ...

    def done(self) -> bool: ...


def wrap_degrees(angle: float) -> float:
    """Angle in (-180, 180]."""
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def scale_to_limit(left: float, right: float, limit: float) -> tuple[float, float]:
    """Scale both sides down together (keeping their ratio) so neither exceeds ``limit``."""
    biggest = max(abs(left), abs(right))
    if biggest <= limit or biggest == 0:
        return left, right
    k = limit / biggest
    return left * k, right * k
