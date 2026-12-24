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
    its own budget within the caller's overall timeout.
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
            self._elapsed += dt
            self._travel += math.hypot(pose.x - self._last.x, pose.y - self._last.y)
            self._rotation += abs(wrap_degrees(pose.heading - self._last.heading))
        self._last = pose
        t = self._elapsed
        self._samples.append((t, self._travel, self._rotation))
        start = t - 0.03
        while len(self._samples) > 1 and self._samples[1][0] <= start + 1e-10:
            self._samples.popleft()
        if self._since is None:
            if not ready:
                return False
            self._since = t
        a, distance, yaw = self._samples[0]
        quiet = False
        if a <= start + 1e-10 and len(self._samples) >= 2:
            b, d, y = self._samples[1]
            f = max(0.0, (start - a) / (b - a))
            quiet = (
                self._travel - distance - f * (d - distance) < self.stop_speed_in_s * 0.03
                and self._rotation - yaw - f * (y - yaw) < self.stop_yaw_deg_s * 0.03
            )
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


def correct(pose: Pose, x: float, y: float, geometry: ChassisGeometry) -> DriveCommand:
    """Finish a path on signed point distance, turning first for a sideways miss."""
    dx, dy = x - pose.x, y - pose.y
    distance = math.hypot(dx, dy)
    v = w = 0.0
    if distance > 0.35:
        angle = wrap_degrees(math.degrees(math.atan2(dy, dx)) - pose.heading)
        reverse = abs(angle) > 90
        if reverse:
            angle -= math.copysign(180, angle)
        bearing = math.radians(angle)
        w = max(-4.0, min(4.0, 8 * bearing))
        if abs(angle) < 30:
            v = min(24.0, 8 * distance) * math.cos(3 * bearing) * (-1 if reverse else 1)
    return DriveCommand(*geometry.wheel_speeds(v, w), mode="velocity")
