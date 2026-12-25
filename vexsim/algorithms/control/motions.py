"""Point-to-point motions for differential drives (LemLib-style), on the estimated pose.

Every motion is a one-shot controller: build it with its target, call
``step(pose, frame, dt)`` every control tick, stop when ``done()``. Gains are
in volts per inch / per degree, like LemLib's.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from vexsim.algorithms.control.arrival import HEADING_TOLERANCE, Arrival, aim, faces, go
from vexsim.algorithms.control.base import (
    ChassisGeometry,
    DriveCommand,
    scale_to_limit,
    wrap_degrees,
)
from vexsim.algorithms.control.pid import PID, ExitCondition
from vexsim.algorithms.control.profiles import SCurveProfile, TrapezoidProfile
from vexsim.algorithms.localization.base import Pose
from vexsim.devices.frame import SensorFrame


def default_lateral() -> PID:
    return PID(kp=0.9, kd=0.06, ki=0.0)


def default_angular() -> PID:
    return PID(kp=0.25, kd=0.015, ki=0.0)


# What friction takes before the robot moves at all: about 1.7 V to turn the example robot on
# the spot (rollers drag sideways), of which a turn gets this much beyond its PID, and 0.9 V to
# drive it straight
STATIC_VOLTS = 1.5
ROLL_VOLTS = 1.0
HOLD_VOLTS = 0.3  # for each in/s a robot creeps forward as it turns on the spot


@dataclass
class TurnToHeading(Arrival):
    """Turn in place to a field heading (degrees, counter-clockwise).

    ``static_volts`` is added in the direction of the error while it's larger
    than the tolerance. Turning in place has to overcome roller and rolling
    friction first; without it a P-only turn stalls a few degrees short.
    """

    heading: float
    max_volts: float = 12.0
    static_volts: float = STATIC_VOLTS
    pid: PID = field(default_factory=lambda: PID(kp=0.35, kd=0.03, ki=0.05, integral_zone=5))
    exit: ExitCondition = field(default_factory=lambda: ExitCondition(tolerance=1.0, hold_s=0.06))

    def __post_init__(self) -> None:
        super().__post_init__()

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        error = wrap_degrees(self.heading - pose.heading)
        inside = abs(error) <= self.exit.tolerance
        if self.check(pose, dt, 0, ready=inside, heading_ok=inside, hold_s=self.exit.hold_s):
            return DriveCommand.stop()
        out = self.pid.update(error, dt)
        if abs(error) > self.exit.tolerance:
            out += math.copysign(self.static_volts, error)
        out = max(-self.max_volts, min(self.max_volts, out))
        return self.told(DriveCommand(-out, out))


def _prioritize_turning(lateral: float, angular: float, max_volts: float) -> tuple[float, float]:
    """Give up forward output before turning output (LemLib), then limit both sides."""
    lateral = max(-max_volts, min(max_volts, lateral))
    over = abs(lateral) + abs(angular) - max_volts
    if over > 0:
        lateral -= math.copysign(min(over, abs(lateral)), lateral)
    return scale_to_limit(lateral - angular, lateral + angular, max_volts)


class _Slew:
    """Limit how fast the forward output may rise (volts per second); falls are free."""

    def __init__(self, rate: float):
        self.rate = rate
        self.value = 0.0

    def __call__(self, target: float, dt: float) -> float:
        if abs(target) > abs(self.value) and target * self.value >= 0:
            step = self.rate * dt
            target = max(self.value - step, min(self.value + step, target))
        self.value = target
        return target


@dataclass
class MoveToPoint(Arrival):
    """Drive to (x, y) without caring about the final heading (LemLib ``moveToPoint``).

    Lateral output follows the signed distance along the robot's heading;
    angular output points the robot at the target and takes priority over
    lateral. Within ``settle_radius_in`` it may back up, and it turns only as far as
    it must to end inside the tolerance (``aim``), so it doesn't spin around the point.
    The PIDs' outputs for a few degrees or the last inch are under the drive's
    friction, so both get help: without it the robot passes the point to a side, or
    stops short of it.
    """

    x: float
    y: float
    forwards: bool = True
    max_volts: float = 12.0
    slew_volts_per_s: float = 60.0
    lateral: PID = field(default_factory=default_lateral)
    angular: PID = field(default_factory=default_angular)
    exit: ExitCondition = field(default_factory=lambda: ExitCondition(tolerance=0.5, hold_s=0.06))
    settle_radius_in: float = 7.5

    def __post_init__(self) -> None:
        super().__post_init__()
        self._close = False
        self._slew = _Slew(self.slew_volts_per_s)

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        dx, dy = self.x - pose.x, self.y - pose.y
        distance = math.hypot(dx, dy)
        if self.check(
            pose,
            dt,
            distance,
            ready=distance < 1.5,
            tolerance=self.exit.tolerance,
            hold_s=self.exit.hold_s,
        ):
            return DriveCommand.stop()
        facing = math.radians(pose.heading) + (0.0 if self.forwards else math.pi)
        along = dx * math.cos(facing) + dy * math.sin(facing)  # signed, in the driving direction
        self._close = self._close or distance < self.settle_radius_in
        lateral = self.lateral.update(along, dt)
        angular = 0.0
        if self._close:
            _, turn = aim(pose, self.x, self.y, self.exit.tolerance, self.ahead)
        else:
            lateral = max(lateral, 0.0)  # keep driving towards it; turning does the rest
            turn = wrap_degrees(math.degrees(math.atan2(dy, dx) - facing))
        if turn:
            angular = self.angular.update(turn, dt)
            angular += STATIC_VOLTS * max(-1.0, min(1.0, turn))  # (all of it from 1 degree)
        if self._close:
            # A hard turn on the spot slides the robot off the point
            angular = max(-self.max_volts / 2, min(self.max_volts / 2, angular))
            if abs(turn) > 30:
                lateral = 0.0
            elif not turn and distance > self.exit.tolerance and lateral * along > 0:
                # Lined up: enough volts to get there, or it stops just short
                lateral = math.copysign(max(ROLL_VOLTS, abs(lateral)), along)
        lateral = self._slew(lateral, dt)
        if not self.forwards:
            lateral = -lateral
        left, right = _prioritize_turning(lateral, angular, self.max_volts)
        return self.told(DriveCommand(left, right))


@dataclass
class Boomerang(Arrival):
    """Drive to a pose (x, y, heading) by chasing a "carrot" point (LemLib ``moveToPose``).

    The carrot sits ``lead`` x distance behind the target along the target
    heading, so the robot curves in and arrives already facing the right way.
    Within ``settle_radius_in`` the carrot locks onto the target and the
    angular output squares up to the target heading. Once level with the target, a robot
    that came in to the side of it turns to it, drives there and turns back (``approach``).

    What chases it is the point of the robot that goes the way it faces in a hard bend
    (``ChassisGeometry.steer_point``), to where that is once the robot is at its pose. The
    middle of a robot that turns about its front wheels goes the wrong way first: chased with
    that, the carrot stays out of reach, and the robot spins round it.
    """

    x: float
    y: float
    heading: float
    lead: float = 0.6
    max_volts: float = 9.0  # full-speed curves slide on omni wheels and miss the pose
    slew_volts_per_s: float = 60.0
    lateral: PID = field(default_factory=default_lateral)
    angular: PID = field(default_factory=default_angular)
    settle_radius_in: float = 4.0
    position_tolerance_in: float = 1.5
    heading_tolerance_deg: float = HEADING_TOLERANCE
    geometry: ChassisGeometry | None = None  # (none: it steers the robot's middle)

    def __post_init__(self) -> None:
        super().__post_init__()
        self._close = False
        self._slew = _Slew(self.slew_volts_per_s)
        known = self.geometry
        self._steer = known.steer_point(known.limits.max_lateral_accel) if known else 0.0

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        heading_error = wrap_degrees(self.heading - pose.heading)
        h, facing = math.radians(self.heading), math.radians(pose.heading)
        # the point it steers, and where that has to end
        x = pose.x + self._steer * math.cos(facing)
        y = pose.y + self._steer * math.sin(facing)
        end_x = self.x + self._steer * math.cos(h)
        end_y = self.y + self._steer * math.sin(h)
        dx, dy = end_x - x, end_y - y
        distance = math.hypot(dx, dy)
        self._close = self._close or distance < self.settle_radius_in
        tolerance = min(0.5, self.position_tolerance_in)
        # Level with the target it has nothing left to chase. Until it has slowed down as well, it
        # slides, which looks like a robot that turns about a point off its middle
        level = abs(dx * math.cos(h) + dy * math.sin(h)) < self.position_tolerance_in
        ready = self._close and level and self.speed < 10
        if ready or self._arriving:
            along, turn = self.approach(
                pose, self.x, self.y, self.heading, tolerance,
                self.position_tolerance_in, self.heading_tolerance_deg,
            )  # fmt: skip
        if self.check(
            pose,
            dt,
            math.hypot(self.x - pose.x, self.y - pose.y),
            ready=ready,
            heading_ok=faces(pose, self.heading, self.heading_tolerance_deg),
            tolerance=tolerance,
            large=self.position_tolerance_in,
        ):
            return DriveCommand.stop()
        if self._arriving:
            if self.resting:
                self.lateral.update(along, dt)
                return self.told(DriveCommand.stop())
            return self._settle(along, turn, dt)

        if not self._close:
            dx -= self.lead * distance * math.cos(h)
            dy -= self.lead * distance * math.sin(h)
        to_carrot = math.degrees(math.atan2(dy, dx))
        # Signed distance along the robot's heading: negative means the carrot is behind.
        along = dx * math.cos(facing) + dy * math.sin(facing)
        lateral = self.lateral.update(along, dt)
        if self._close:
            angular = self.angular.update(heading_error, dt)
        else:
            lateral = max(lateral, 0.0)
            angular = self.angular.update(wrap_degrees(to_carrot - pose.heading), dt)
        lateral = self._slew(lateral, dt)
        left, right = _prioritize_turning(lateral, angular, self.max_volts)
        return self.told(DriveCommand(left, right))

    def _settle(self, along: float, turn: float, dt: float) -> DriveCommand:
        """Drive ``along`` inches and turn ``turn`` degrees, the turn first, with what friction
        takes on top of the PIDs: without it the robot creeps the last inch.

        Turning, it's held where it is: a robot that turns about a point off its middle, on
        nothing but opposite volts to its sides, creeps ahead, and ends beside its target again.
        """
        lateral, angular = self.lateral.update(along, dt), 0.0
        lateral += ROLL_VOLTS * max(-1.0, min(1.0, 4 * along))
        driving = math.cos(math.radians(3 * turn)) if abs(turn) < 30 else 0.0
        lateral = driving * lateral - (1 - driving) * HOLD_VOLTS * self.forward
        if turn:  # (what it turns to changes: the robot's own spin is what's to be damped)
            angular = self.angular.kp * turn - self.angular.kd * math.degrees(self.spin)
            angular += STATIC_VOLTS * max(-1.0, min(1.0, turn))
        most = min(self.max_volts, max(4.5, self.max_volts / 2))  # (less hardly turns a robot)
        angular = max(-most, min(most, angular))
        lateral = self._slew(lateral, dt)
        return self.told(DriveCommand(*_prioritize_turning(lateral, angular, self.max_volts)))


@dataclass
class ProfiledDrive(Arrival):
    """Drive straight a distance (in) along a motion profile, with heading hold: it ends
    facing the way it started.

    Velocity mode: wheel speed = profile velocity + kp * position error; the
    motors' own velocity loops track it. ``profile`` is "trapezoid" or "scurve".
    """

    distance: float
    geometry: ChassisGeometry
    max_speed_fraction: float | None = None
    max_accel_in_s2: float | None = None
    max_jerk_in_s3: float = 1200.0
    profile: str = "trapezoid"
    kp: float = 4.0  # in/s per inch of lag
    heading_kp: float = 0.05  # rad/s per degree
    tolerance_in: float = 0.5

    def __post_init__(self) -> None:
        limits = self.geometry.limits
        v = (
            limits.max_velocity
            if self.max_speed_fraction is None
            else (self.max_speed_fraction * self.geometry.max_speed_in_s)
        )
        if self.max_accel_in_s2 is None:
            self.max_accel_in_s2 = limits.max_accel
        if self.profile == "scurve":
            self._profile = SCurveProfile(
                self.distance, v, self.max_accel_in_s2, self.max_jerk_in_s3
            )
        elif self.profile == "trapezoid":
            self._profile = TrapezoidProfile(self.distance, v, self.max_accel_in_s2)
        else:
            raise ValueError("profile must be 'trapezoid' or 'scurve'")
        self._t = 0.0
        self._start: Pose | None = None
        super().__post_init__()

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        if self._start is None:
            self._start = pose
        start = self._start
        h = math.radians(start.heading)
        travelled = (pose.x - start.x) * math.cos(h) + (pose.y - start.y) * math.sin(h)
        target = self._profile.sample(self._t)
        self.reference = (
            start.x + target.position * math.cos(h),
            start.y + target.position * math.sin(h),
        )
        self._t += dt
        speed = target.velocity + self.kp * (target.position - travelled)
        turn = self.heading_kp * wrap_degrees(start.heading - pose.heading)
        x = start.x + self.distance * math.cos(h)
        y = start.y + self.distance * math.sin(h)
        finished = self._t - dt >= self._profile.duration
        if finished:
            along, to_turn = self.approach(pose, x, y, start.heading, self.tolerance_in)
        if self.check(
            pose,
            dt,
            math.hypot(x - pose.x, y - pose.y),
            ready=finished,
            heading_ok=faces(pose, start.heading),
            tolerance=self.tolerance_in,
        ):
            return DriveCommand.stop()
        if finished:
            return self.told(go(along, to_turn, self.geometry, self.tolerance_in, self.spin))
        left, right = self.geometry.wheel_speeds(speed, turn)
        return self.told(DriveCommand(left, right, mode="velocity"))
