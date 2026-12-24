"""Common odometry-only stop test for the Python controllers."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from vexsim.algorithms.control.base import ChassisGeometry, DriveCommand, wrap_degrees
from vexsim.algorithms.localization.base import Pose


@dataclass(kw_only=True)
class Arrival:
    """Measure travel (including reversals) and absolute rotation over the last 30 ms.

    Call every tick, with ready=False while tracking. The final correction has
    its own budget within the caller's overall timeout: the time since the robot last
    came nearer to its target.

    It also measures how far ahead of the point the robot turns about its pose is, which
    turning on the spot shows: that point has to line up with the target, not the pose.
    """

    stop_speed_in_s: float = 2.0
    stop_yaw_deg_s: float = 10.0
    settle_timeout_s: float = 0.75
    result: str | None = field(default=None, init=False)
    reference: tuple[float, float] | None = field(default=None, init=False)

    def __post_init__(self) -> None:
        self._samples: deque[tuple[float, float, float]] = deque()
        self._elapsed = self._travel = self._rotation = 0.0
        self._last: Pose | None = None
        self._since: float | None = None
        self._small: float | None = None
        self._large: float | None = None
        self._arriving = False  # ready has been true: only the target is left
        self._nearest = math.inf  # how near it has come since it was last carried off
        self._off, self._carried = False, 0  # whether it's being carried off now, and how often
        self.ahead = 0.0  # in
        self._swing = self._turning = 0.0  # sideways travel by rotation, and rotation squared

    def done(self) -> bool:
        return self.result is not None

    def check(
        self,
        pose: Pose,
        dt: float,
        error: float,
        *,
        ready: bool = True,
        heading_ok: bool = True,
        tolerance: float = 0.5,
        large: float = 1.5,
        hold_s: float = 0.06,
    ) -> bool:
        if self.done():
            return True
        if self._last is not None:
            dx, dy = pose.x - self._last.x, pose.y - self._last.y
            turned = wrap_degrees(pose.heading - self._last.heading)
            self._elapsed += dt
            self._travel += math.hypot(dx, dy)
            self._rotation += abs(turned)
            self._measure_ahead(dx, dy, turned, dt)
        self._last = pose
        t = self._elapsed
        self._samples.append((t, self._travel, self._rotation))
        start = t - 0.03
        while len(self._samples) > 1 and self._samples[1][0] <= start + 1e-10:
            self._samples.popleft()
        a, distance, yaw = self._samples[0]
        quiet = False
        if a <= start + 1e-10 and len(self._samples) >= 2:
            b, d, y = self._samples[1]
            f = max(0.0, (start - a) / (b - a))
            quiet = (
                self._travel - distance - f * (d - distance) < self.stop_speed_in_s * 0.03
                and self._rotation - yaw - f * (y - yaw) < self.stop_yaw_deg_s * 0.03
            )
        self._arriving = self._arriving or ready
        if not self._arriving:  # tracking
            return False
        if self._since is None:
            self._since = t
        if error < self._nearest - 0.05:  # on its way in
            self._nearest, self._since, self._off = error, t, False
        elif self._off and error > self._nearest:
            self._nearest, self._since = error, t
        elif not self._off and error > self._nearest + 0.25 and self._carried < 3:
            # Carried off, as by another robot: until that's over it can't come nearer
            self._carried += 1
            self._nearest, self._since, self._off = error, t, True
        if quiet and heading_ok and error <= tolerance:
            if self._small is None:
                self._small = t
        else:
            self._small = None
        if quiet and heading_ok and error < large:
            if self._large is None:
                self._large = t
        else:
            self._large = None
        if t - self._since >= self.settle_timeout_s - 1e-10:
            self.result = "TIMEOUT"
        elif (self._small is not None and t - self._small >= hold_s - 1e-10) or (
            self._large is not None and t - self._large >= max(hold_s, 0.2) - 1e-10
        ):
            self.result = "SETTLED"
        return self.done()

    def _measure_ahead(self, dx: float, dy: float, turned: float, dt: float) -> None:
        """Turning on the spot, how far the pose goes sideways for each radian: over the last
        tenth of a second, the fastest turning counting most."""
        facing = math.radians(self._last.heading + turned / 2)
        forward = dx * math.cos(facing) + dy * math.sin(facing)
        sideways = dy * math.cos(facing) - dx * math.sin(facing)
        if abs(turned) > 60 * dt and abs(forward) < 4 * dt:  # (deg/s, in/s)
            angle, keep = math.radians(turned), math.exp(-dt / 0.1)
            self._swing = keep * self._swing + sideways * angle
            self._turning = keep * self._turning + angle * angle
            self.ahead = max(-8.0, min(8.0, self._swing / self._turning))


def aim(
    pose: Pose, x: float, y: float, tolerance: float, ahead: float = 0.0
) -> tuple[float, float]:
    """What gets a robot at ``pose`` within ``tolerance`` of a point: how far to drive along its
    heading (in, signed), and how far to turn first (degrees), in whichever gear is nearer.
    It turns about the point ``ahead`` inches behind its pose, which has to line up with the
    target: near it, the pose itself swings round, or away.

    Nothing to turn once it's inside, and outside only until driving straight passes half the
    tolerance from the point. So near it, the bearing to the point itself swings with every
    tenth of an inch: a robot that follows it turns on the spot until its time is up.
    """
    dx, dy = x - pose.x, y - pose.y
    facing = math.radians(pose.heading)
    along = dx * math.cos(facing) + dy * math.sin(facing)
    if math.hypot(dx, dy) <= tolerance:
        return along, 0.0
    dx, dy = dx + ahead * math.cos(facing), dy + ahead * math.sin(facing)
    angle = wrap_degrees(math.degrees(math.atan2(dy, dx)) - pose.heading)
    if abs(angle) > 90:
        angle -= math.copysign(180, angle)
    enough = math.degrees(math.asin(min(1.0, 0.5 * tolerance / max(1e-9, math.hypot(dx, dy)))))
    return along, math.copysign(max(0.0, abs(angle) - enough), angle)


def correct(
    pose: Pose,
    x: float,
    y: float,
    geometry: ChassisGeometry,
    tolerance: float,
    ahead: float = 0.0,
) -> DriveCommand:
    """Finish a path at its end point, turning first for a sideways miss."""
    along, turn = aim(pose, x, y, tolerance, ahead)
    bearing = math.radians(turn)
    w = max(-6.0, min(6.0, 12 * bearing))
    v = 0.0
    if abs(turn) < 30 and abs(along) > 0.1 * tolerance:  # (then it's at rest, not creeping)
        v = max(-24.0, min(24.0, 8 * along)) * math.cos(3 * bearing)
    return DriveCommand(*geometry.wheel_speeds(v, w), mode="velocity")
