"""Path following: pure pursuit on waypoints, and RAMSETE on a time-parameterized trajectory."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from vexsim.algorithms.control.arrival import Arrival, faces, go
from vexsim.algorithms.control.base import ChassisGeometry, DriveCommand, scale_to_limit
from vexsim.algorithms.control.trajectory import MERGE
from vexsim.algorithms.localization.base import Pose
from vexsim.devices.frame import SensorFrame
from vexsim.units import M_PER_IN

Point = tuple[float, float]


def ahead_of(heading: float, inches: float) -> np.ndarray:
    """The way to a point that far ahead of a robot's middle, facing ``heading`` (degrees)."""
    h = math.radians(heading)
    return np.array([inches * math.cos(h), inches * math.sin(h)])


def densify(waypoints: Sequence[Point], spacing_in: float = 1.0) -> np.ndarray:
    """Points every ``spacing_in`` along the polyline through ``waypoints``."""
    pts = np.asarray(waypoints, dtype=float)
    if len(pts) < 2:
        raise ValueError("a path needs at least two waypoints")
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:], strict=True):
        n = max(1, int(math.ceil(np.hypot(*(b - a)) / spacing_in)))
        out.extend(a + (b - a) * k / n for k in range(1, n + 1))
    return np.array(out)


def smooth(points: np.ndarray, weight: float = 0.25, iterations: int = 200) -> np.ndarray:
    """Gradient smoothing (keeps the end points), rounding the corners of a polyline."""
    p = points.copy()
    for _ in range(iterations):
        p[1:-1] += weight * (p[:-2] + p[2:] - 2 * p[1:-1])
    return p


def end_heading(points: np.ndarray) -> float | None:
    """The way a path (its points) goes at its end, in degrees: from the last of them that isn't
    where it ends. None for one that goes nowhere."""
    way = points[-1] - points
    apart = np.nonzero(np.hypot(*way.T) > 0.1)[0]
    return math.degrees(math.atan2(*way[apart[-1]][::-1])) if len(apart) else None


def merged(waypoints: Sequence[Point]) -> np.ndarray:
    """``waypoints`` without those that all but coincide with the one before, as vexsim's own
    motions merge them (trajectory.py): a curve between two such points is a loop, and the way
    it ends is chance. The first and the last always stay."""
    pts = np.asarray(waypoints, dtype=float)
    if len(pts) < 2:
        raise ValueError("a path needs at least two waypoints")
    kept = [pts[0]]
    for p in pts[1:-1]:
        if np.hypot(*(p - kept[-1])) >= MERGE:
            kept.append(p)
    while len(kept) > 1 and np.hypot(*(pts[-1] - kept[-1])) < MERGE:
        kept.pop()
    return np.array([*kept, pts[-1]])


def spline(waypoints: Sequence[Point], spacing_in: float = 0.5) -> np.ndarray:
    """A centripetal Catmull-Rom spline through every waypoint, sampled about every ``spacing_in``.

    Unlike corner smoothing, the curve bends gradually between waypoints, so
    its curvature stays within what a drivetrain can actually turn.
    """
    pts = merged(waypoints)
    if len(pts) == 2:
        return densify(pts, spacing_in)
    ext = np.vstack([2 * pts[0] - pts[1], pts, 2 * pts[-1] - pts[-2]])
    out = [pts[0]]
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        t0 = 0.0
        t1 = t0 + max(np.hypot(*(p1 - p0)), 1e-9) ** 0.5
        t2 = t1 + max(np.hypot(*(p2 - p1)), 1e-9) ** 0.5
        t3 = t2 + max(np.hypot(*(p3 - p2)), 1e-9) ** 0.5
        n = max(2, int(math.ceil(np.hypot(*(p2 - p1)) / spacing_in)))
        for t in np.linspace(t1, t2, n + 1)[1:]:
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
    return np.array(out)


@dataclass
class PurePursuit(Arrival):
    """Chase a point ``lookahead_in`` ahead on the path; slow down for curvature and the end,
    and end facing the way the path does.

    What follows the path is the point of the robot that goes the way it faces in a bend of
    its (``ChassisGeometry.steer_point``), to as far past the path's end as it is ahead of the
    robot's middle. With a pair of wheels there that hold it, that's the middle itself, unless
    its weight or its grip is at the front."""

    waypoints: Sequence[Point]
    geometry: ChassisGeometry
    lookahead_in: float = 12.0
    max_speed_fraction: float | None = None
    max_accel_in_s2: float | None = None
    turn_slowdown: float = 3.0  # higher = slower on tight curves
    end_tolerance_in: float = 1.5

    def __post_init__(self) -> None:
        self.path = spline(self.waypoints, 1.0)
        self.heading = end_heading(self.path)  # the way it ends facing
        self._index = 0
        self._speed = 0.0
        self._nearest_end = math.inf
        super().__post_init__()
        if self.max_accel_in_s2 is None:
            self.max_accel_in_s2 = self.geometry.limits.max_accel
        self._v_max = (
            self.geometry.limits.max_velocity
            if self.max_speed_fraction is None
            else (self.max_speed_fraction * self.geometry.max_speed_in_s)
        )
        self._steer, self._way = 0.0, self.path
        if self.heading is not None:
            bend = 1 / max(1.0, self.lookahead_in)  # a usual one, as hard as it drives that
            self._steer = self.geometry.steer_point(self._speed_in(bend) ** 2 * bend)
        if self._steer:
            past = self.path[-1] + ahead_of(self.heading, self._steer)
            self._way = np.vstack([self.path, densify([self.path[-1], past])[1:]])

    def _speed_in(self, curvature: float) -> float:
        """How fast it drives a bend (radians per inch)."""
        bend = abs(curvature) * self.geometry.track_width_in
        return self._v_max / (1.0 + self.turn_slowdown * bend)

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        p = np.array([pose.x, pose.y]) + ahead_of(pose.heading, self._steer)
        # Never search backwards: the closest point only moves forward along the path.
        window = self._way[self._index : self._index + 50]
        self._index += int(np.argmin(np.hypot(*(window - p).T)))
        remaining = self._way[self._index :]
        end_distance = float(np.hypot(*(self._way[-1] - p)))
        tolerance = min(0.5, self.end_tolerance_in)
        near_end = self._index >= len(self._way) - 3
        if near_end:
            self._nearest_end = min(self._nearest_end, end_distance)
        # Gone past its end, it has nothing left to pursue: it would go round it for ever
        passed = end_distance > self._nearest_end + 0.1
        ready = near_end and (passed or end_distance < self.end_tolerance_in)
        if ready or self._arriving:
            along, turn = self.approach(
                pose, *self.path[-1], self.heading, tolerance, self.end_tolerance_in
            )
        if self.check(
            pose,
            dt,
            float(np.hypot(*(self.path[-1] - (pose.x, pose.y)))),
            ready=ready,
            heading_ok=faces(pose, self.heading),
            tolerance=tolerance,
            large=self.end_tolerance_in,
        ):
            return DriveCommand.stop()
        if self._arriving:
            return self.told(go(along, turn, self.geometry, tolerance, self.spin))

        ahead = np.hypot(*(remaining - p).T)
        beyond = np.nonzero(ahead >= self.lookahead_in)[0]
        goal = remaining[beyond[0]] if len(beyond) else self._way[-1]
        h = math.radians(pose.heading)
        dx, dy = goal - p
        local_y = -math.sin(h) * dx + math.cos(h) * dy  # lateral offset of the goal (+left)
        chord2 = dx * dx + dy * dy
        if math.cos(h) * dx + math.sin(h) * dy < 0:  # behind: as hard round as for one beside it
            local_y = math.copysign(math.sqrt(chord2), local_y)
        curvature = 2.0 * local_y / chord2 if chord2 > 1e-9 else 0.0

        target = min(self._speed_in(curvature), math.sqrt(2 * self.max_accel_in_s2 * end_distance))
        self._speed = min(target, self._speed + self.max_accel_in_s2 * dt)
        left, right = self.geometry.wheel_speeds(self._speed, self._speed * curvature)
        left, right = scale_to_limit(left, right, self.geometry.max_speed_in_s)
        return self.told(DriveCommand(left, right, mode="velocity"))


@dataclass(frozen=True)
class Trajectory:
    """Samples every ``dt`` seconds: x, y (in), heading (rad), v (in/s), omega (rad/s)."""

    dt: float
    states: np.ndarray  # (n, 5)

    @property
    def duration(self) -> float:
        return (len(self.states) - 1) * self.dt

    def sample(self, t: float) -> np.ndarray:
        i = min(max(int(round(t / self.dt)), 0), len(self.states) - 1)
        return self.states[i]


def generate_trajectory(
    waypoints: Sequence[Point],
    geometry: ChassisGeometry,
    *,
    max_speed_fraction: float | None = None,
    max_accel_in_s2: float | None = None,
    max_lateral_accel_in_s2: float | None = None,
    dt: float = 0.01,
) -> Trajectory:
    """Time-parameterize a smoothed path under speed, acceleration and curvature limits.

    The curvature limit keeps the needed sideways acceleration within what the
    wheels can hold (``max_lateral_accel_in_s2``), which matters a lot on omni drives,
    and the outer wheel never has to exceed the drivetrain's top speed.
    """
    pts = spline(waypoints, 0.5)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-9:  # it goes nowhere
        return Trajectory(dt, np.array([[*pts[-1], 0.0, 0.0, 0.0]]))
    heading = np.unwrap(np.arctan2(*np.gradient(pts, s, axis=0)[:, ::-1].T))
    curvature = np.gradient(heading, s)
    limits = geometry.limits
    v_max = (
        limits.max_velocity
        if max_speed_fraction is None
        else max_speed_fraction * geometry.max_speed_in_s
    )
    if max_accel_in_s2 is None:
        max_accel_in_s2 = limits.max_accel
    if max_lateral_accel_in_s2 is None:
        max_lateral_accel_in_s2 = limits.max_lateral_accel
    with np.errstate(divide="ignore"):
        v_limit = np.minimum(v_max, np.sqrt(max_lateral_accel_in_s2 / np.abs(curvature)))
    # Outer wheel speed v * (1 + |k| * track/2) must stay within the top speed.
    wheel_limit = geometry.max_speed_in_s / (1.0 + np.abs(curvature) * geometry.track_width_in / 2)
    v_limit = np.minimum(v_limit, wheel_limit)
    v = v_limit.copy()
    v[0] = v[-1] = 0.0
    for i in range(1, len(v)):  # forward pass: acceleration limit
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * max_accel_in_s2 * seg[i - 1]))
    for i in range(len(v) - 2, -1, -1):  # backward pass: deceleration limit
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * max_accel_in_s2 * seg[i]))
    v_mid = np.maximum((v[1:] + v[:-1]) / 2, 1e-6)
    t = np.concatenate([[0.0], np.cumsum(seg / v_mid)])
    times = np.arange(0.0, t[-1] + dt, dt)
    states = np.column_stack(
        [
            np.interp(times, t, pts[:, 0]),
            np.interp(times, t, pts[:, 1]),
            np.interp(times, t, heading),
            np.interp(times, t, v),
            np.interp(times, t, v * curvature),
        ]
    )
    return Trajectory(dt, states)


@dataclass
class Ramsete(Arrival):
    """RAMSETE trajectory tracking: a nonlinear feedback law around the planned speeds.

    The dimensionless b_bar is divided by the squared track width in metres.
    Explicit b (1/m²) is the deprecated absolute override. Output is wheel speed.
    It ends facing the way the trajectory does.
    """

    trajectory: Trajectory
    geometry: ChassisGeometry
    b: float | None = None
    zeta: float = 0.7
    lead_s: float = 0.04  # feed forward speeds this far ahead, to cover the motors' velocity lag
    # Cap on speed x yaw rate (in/s^2). RAMSETE assumes wheels never slide sideways; on omni
    # wheels, catching up faster than this through a turn makes the robot slide out and spiral.
    max_lateral_accel_in_s2: float | None = None
    b_bar: float = 2.0

    def __post_init__(self) -> None:
        super().__post_init__()
        if self.max_lateral_accel_in_s2 is None:
            self.max_lateral_accel_in_s2 = self.geometry.limits.max_lateral_accel
        if self.b is None:
            self.b = self.b_bar / (self.geometry.track_width_in * M_PER_IN) ** 2
        if not all(math.isfinite(x) and x > 0 for x in (self.b, self.zeta)):
            raise ValueError("RAMSETE gains must be finite and positive")
        self._t = 0.0
        self.heading = end_heading(self.trajectory.states[:, :2])  # the way it ends facing

    def step(self, pose: Pose, frame: SensorFrame, dt: float) -> DriveCommand:
        x, y = self.trajectory.states[-1, :2]
        finished = self._t >= self.trajectory.duration
        if finished:
            along, turn = self.approach(pose, x, y, self.heading)
        if self.check(
            pose,
            dt,
            math.hypot(x - pose.x, y - pose.y),
            ready=finished,
            heading_ok=faces(pose, self.heading),
        ):
            return DriveCommand.stop()
        if finished:
            return self.told(go(along, turn, self.geometry, 0.5, self.spin))
        xd, yd, hd, _, _ = self.trajectory.sample(self._t)
        self.reference = (xd, yd)
        _, _, _, vd, wd = self.trajectory.sample(self._t + self.lead_s)
        self._t += dt
        m = M_PER_IN
        x, y, h = pose.x * m, pose.y * m, math.radians(pose.heading)
        ex_f, ey_f = xd * m - x, yd * m - y
        ex = math.cos(h) * ex_f + math.sin(h) * ey_f
        ey = -math.sin(h) * ex_f + math.cos(h) * ey_f
        eh = math.atan2(math.sin(hd - h), math.cos(hd - h))
        v_ref = vd * m
        k = 2 * self.zeta * math.sqrt(wd * wd + self.b * v_ref * v_ref)
        sinc = math.sin(eh) / eh if abs(eh) > 1e-6 else 1.0
        v = v_ref * math.cos(eh) + k * ex
        w = wd + k * eh + self.b * v_ref * sinc * ey
        limit = self.max_lateral_accel_in_s2 * m
        if abs(v * w) > limit:  # keep the turn, give up speed
            v = math.copysign(limit / abs(w), v)
        left, right = self.geometry.wheel_speeds(v / m, w)
        left, right = scale_to_limit(left, right, self.geometry.max_speed_in_s)
        return self.told(DriveCommand(left, right, mode="velocity"))


def make_ramsete(waypoints: Sequence[Point], geometry: ChassisGeometry, **options) -> Ramsete:
    """The API and bench use the same planner and follower, including shared limits."""
    plan = {
        key: options.pop(key)
        for key in ("max_speed_fraction", "max_accel_in_s2", "dt")
        if key in options
    }
    if "max_lateral_accel_in_s2" in options:
        plan["max_lateral_accel_in_s2"] = options["max_lateral_accel_in_s2"]
    return Ramsete(generate_trajectory(waypoints, geometry, **plan), geometry, **options)
