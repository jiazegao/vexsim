"""Common odometry-only stop test for the Python controllers."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from vexsim.algorithms.control.base import ChassisGeometry, DriveCommand, wrap_degrees
from vexsim.algorithms.localization.base import Pose

HEADING_TOLERANCE = 3.0  # degrees: how near the way it has to end facing a motion ends
TURN_IN = 0.07  # in: what a degree left to turn counts for beside an inch left to drive
# A turn on the spot faster than this, or not held back as it ends, slides a robot past the
# heading it turns to, most of all one whose grippy wheels are at one end
MAX_TURN, TURN_GAIN, SPIN_DAMPING = 3.5, 12.0, 0.3  # rad/s, (rad/s)/rad, (rad/s)/(rad/s)
TRIES = 4  # how often it turns aside to its target before it goes for the point alone
# degrees: having turned aside, it turns back this near its heading before it does so again. Until
# then, where the last turn leaves it hangs on how well it knows the point it turns about
TURNED_BACK = 30.0
# Omni wheels at the corners, with none in the middle, don't stop a robot that slides while it
# turns on the spot: those in front push one way and those behind the other. Where less than this
# share of the wheels' grip is left to stop it, the robot comes to rest (in/s) before it turns by
# more than this (degrees), but waits no longer than this (s)
HOLDS, AT_REST, ON_THE_SPOT, REST_S = 0.3, 3.0, 30.0, 0.8
# And how steadily such a robot's pose goes sideways (in/s²) where that's from turning, not from a
# slide
STEADY = 20.0
# A robot is stuck if it's as good as stopped while its wheels are told to go this fast (in/s),
# or get volts that drive it faster than this (a volt: more than 3 in/s)
DRIVEN, IN_S_PER_VOLT = 10.0, 3.3


@dataclass(kw_only=True)
class Arrival:
    """Measure travel (including reversals) and absolute rotation over the last 30 ms.

    Call every tick, with ready=False while tracking. The final correction has
    its own budget within the caller's overall timeout: the time since the robot last
    came nearer to its target, or with a heading to end at (``approach``) had less left to
    drive and to turn.

    On its way, what's nearer is hard to say: a path may lead away from its end first. There a
    robot is stuck, at a wall or against another robot, once it has been as good as stopped for
    twice as long: a robot that only got in its way is mostly gone by then.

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
        self._place: tuple[Pose, float] | None = None  # where it is, and since when
        self._pace = 0.0  # how fast its wheels were last told to go (in/s)
        self._elapsed = self._travel = self._rotation = 0.0
        self._last: Pose | None = None
        self._since: float | None = None
        self._small: float | None = None
        self._large: float | None = None
        self._arriving = False  # ready has been true: only the target is left
        self._nearest = math.inf  # how near it has come since it was last carried off
        self._off, self._carried = False, 0  # whether it's being carried off now, and how often
        self.ahead = 0.0  # in
        # It turns about a point among its wheels: where that looks further off, it slides
        grip = getattr(getattr(self, "geometry", None), "grip", ())
        self._reach = max(abs(at) for at, _ in grip) + 1 if grip else 8.0
        # What stops a slide as it turns: the wheels in the middle, and what one end has more
        middle = sum(push for at, push in grip if abs(at) < 2)
        ends = sum(math.copysign(push, at) for at, push in grip if abs(at) >= 2)
        self._holds = middle + abs(ends) >= HOLDS * sum(push for _, push in grip)
        # rad/s, in/s, and in/s along its heading, over the last 30 ms or so
        self.spin = self.speed = self.forward = 0.0
        # Ending at a heading (``approach``)
        self._goal = (0.0, 0.0, 0.0)
        self._before: Pose | None = None
        self._left: float | None = None  # what's left to drive and to turn (in)
        self._aside, self._tries = False, 0  # on its way to a point beside it, and how often it was
        self._reverse = False  # ...backwards
        self._astray = False  # its tries were in vain: it goes for the point alone
        self._quiet = False
        self._swing = self._turning = 0.0  # sideways travel by rotation, and rotation squared
        self._sideways = 0.0  # in/s, as ``forward``
        self._sideways_rate = self._spin_rate = 0.0  # in/s², rad/s²: how fast those change
        # Turning on the spot now, or since when it has been coming to rest for that
        self._pivoting, self._waits, self.resting, self._tick = False, None, False, 0.0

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
            self._elapsed, self._tick = self._elapsed + dt, dt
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
        self._quiet = quiet = False
        if a <= start + 1e-10 and len(self._samples) >= 2:
            b, d, y = self._samples[1]
            f = max(0.0, (start - a) / (b - a))
            quiet = (
                self._travel - distance - f * (d - distance) < self.stop_speed_in_s * 0.03
                and self._rotation - yaw - f * (y - yaw) < self.stop_yaw_deg_s * 0.03
            )
        self._quiet = quiet
        self._arriving = self._arriving or ready
        if self._arriving and self._since is None:
            self._since, self._place = t, None
        stuck = self._stuck(pose, t, error)
        if not self._arriving:  # tracking
            self.result = "TIMEOUT" if stuck else None
            return self.done()
        left = error if self._left is None else self._left
        if left < self._nearest - 0.05:  # on its way in
            self._nearest, self._since, self._off = left, t, False
        elif self._off and left > self._nearest:
            self._nearest, self._since = left, t
        elif not self._off and left > self._nearest + 0.25 and self._carried < 3:
            # Carried off, as by another robot: until that's over it can't come nearer
            self._carried += 1
            self._nearest, self._since, self._off = left, t, True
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
        if (self._small is not None and t - self._small >= hold_s - 1e-10) or (
            self._large is not None and t - self._large >= max(hold_s, 0.2) - 1e-10
        ):
            self.result = "SETTLED"
        elif self._large is None and (stuck or t - self._since >= self.settle_timeout_s - 1e-10):
            self.result = "TIMEOUT"
        return self.done()

    def _stuck(self, pose: Pose, t: float, error: float) -> bool:
        """Whether the robot has got nowhere for twice ``settle_timeout_s``, away from its
        target: no further than at the speeds that count as stopped (it creeps along a wall), or
        less where it's told to go slowly. One that isn't told to go anywhere isn't stuck."""
        window = 2 * self.settle_timeout_s
        far = window * min(1.0, self._pace / DRIVEN)
        if (
            self._place is None
            or not self._pace
            or math.hypot(pose.x - self._place[0].x, pose.y - self._place[0].y)
            > self.stop_speed_in_s * far
            or abs(wrap_degrees(pose.heading - self._place[0].heading)) > self.stop_yaw_deg_s * far
        ):
            self._place = pose, t
        there = self._arriving and error <= self.stop_speed_in_s * window
        return not there and t - self._place[1] >= window - 1e-10

    def told(self, command: DriveCommand) -> DriveCommand:
        """``command``, which a motion gives its robot: what it's told tells whether it's stuck."""
        most = max(abs(command.left), abs(command.right))
        self._pace = most if command.mode == "velocity" else IN_S_PER_VOLT * most
        return command

    def _measure_ahead(self, dx: float, dy: float, turned: float, dt: float) -> None:
        """Turning on the spot, how far the pose goes sideways for each radian: over the last
        tenth of a second, the fastest turning counting most. A robot that's shoved aside as it
        turns isn't turning on the spot."""
        facing = math.radians(self._last.heading + turned / 2)
        forward = dx * math.cos(facing) + dy * math.sin(facing)
        sideways = dy * math.cos(facing) - dx * math.sin(facing)
        weight = 1 - math.exp(-dt / 0.03)
        spin, slide = self.spin, self._sideways
        self.spin += weight * (math.radians(turned) / dt - self.spin)
        self.speed += weight * (math.hypot(dx, dy) / dt - self.speed)
        self.forward += weight * (forward / dt - self.forward)
        self._sideways += weight * (sideways / dt - self._sideways)
        self._spin_rate += weight * ((self.spin - spin) / dt - self._spin_rate)
        self._sideways_rate += weight * ((self._sideways - slide) / dt - self._sideways_rate)
        angle, keep = math.radians(turned), math.exp(-dt / 0.1)
        slides = abs(sideways) > self._reach * abs(angle)
        if not self._holds:
            change = self._sideways_rate * self.spin - self._sideways * self._spin_rate
            slides = slides or abs(change) > STEADY * abs(self.spin)
        if abs(turned) > 60 * dt and abs(forward) < 4 * dt and not slides:  # (deg/s, in/s)
            self._swing = keep * self._swing + sideways * angle
            self._turning = keep * self._turning + angle * angle
            self.ahead = self._swing / self._turning

    def approach(
        self,
        pose: Pose,
        x: float,
        y: float,
        heading: float | None,
        tolerance: float = 0.5,
        large: float = 1.5,
        heading_tolerance: float = HEADING_TOLERANCE,
    ) -> tuple[float, float]:
        """What gets a robot at ``pose`` to (x, y), facing ``heading``: how far to drive along
        its own heading (in, signed), and how far to turn (degrees). Once there's only that
        left to do, call it every tick, before ``check``, whose tolerances it's given.

        A miss to the side of the line it has to end along can't be driven out. One of up to 1.5
        times the tolerance (and well inside what ``check`` takes) is left; for a larger one the
        robot turns to the point, drives there and turns back, four times at most. One that still
        isn't there, as with another robot leaning on it, goes for the point alone.
        """
        if heading is None:  # (a path that goes nowhere)
            return aim(pose, x, y, tolerance, self.ahead)
        self._goal = x, y, heading
        dx, dy, first, last = self._to_go(pose)
        away, was, enough = math.hypot(dx, dy), self._aside, max(tolerance, large)
        if self._tries == TRIES and not was and not self._astray and away > enough:
            self._astray, self._left = True, None  # (what's left is its distance now)
            self._nearest, self._since = math.inf, self._elapsed
        if self._astray:
            return aim(pose, x, y, tolerance, self.ahead)
        if was and (away < 0.6 * tolerance or (away <= tolerance and self._quiet)):
            self._aside = False
        elif not was and self._tries < TRIES and (not self._tries or abs(last) < TURNED_BACK):
            end = math.radians(heading)
            beside = abs(dy * math.cos(end) - dx * math.sin(end))
            self._aside = beside > min(1.5 * tolerance, 0.8 * enough)
            self._tries += self._aside
        other = wrap_degrees(first + 180)  # to turn there in the other gear, and then face
        more = [abs(turn) + abs(wrap_degrees(last - turn)) for turn in (first, other)]
        if self._aside and more[1] + 20 * was < more[0]:
            self._reverse, first = not self._reverse, other

        # What's left goes by how it moved since the last tick, so that a better idea of
        # where it turns about doesn't count as moving
        if self._left is None or self._aside != was:
            self._left, self._nearest, self._off = self._to_do(pose), math.inf, False
            self._since = self._elapsed
        elif self._before is not None:
            self._left += self._to_do(pose) - self._to_do(self._before)
        self._before = pose

        facing = math.radians(pose.heading)
        along = dx * math.cos(facing) + dy * math.sin(facing)
        if self._aside:
            return self._from_rest(along, first if away > tolerance else 0.0)
        if away <= 0.3 * tolerance:
            along = 0.0
        # (Half a degree is left, but not while it still drives: it can turn that on the way)
        turn = last if along or abs(last) > heading_tolerance / 6 else 0.0
        return self._from_rest(along, turn)

    def _from_rest(self, along: float, turn: float) -> tuple[float, float]:
        """``along`` and ``turn``, or nothing while the robot still has to come to rest for that
        turn (``resting``)."""
        if self._holds:
            return along, turn
        if abs(turn) < ON_THE_SPOT:
            self._pivoting, self._waits = False, None
        elif not self._pivoting:
            if self._waits is None:
                self._waits = self._elapsed
            waited = self._elapsed - self._waits >= REST_S
            self._pivoting = self.speed < AT_REST or waited
            if not self._pivoting and self._since is not None:
                self._since += self._tick  # (meanwhile it can't come any nearer)
        self.resting = abs(turn) >= ON_THE_SPOT and not self._pivoting
        return (0.0, 0.0) if self.resting else (along, turn)

    def _to_go(self, pose: Pose) -> tuple[float, float, float, float]:
        """The way the point the robot turns about has yet to go (in), to where the last turn
        leaves the pose on its target; and how far to turn to drive there, and to face the way
        it has to end (degrees)."""
        x, y, heading = self._goal
        facing, end = math.radians(pose.heading), math.radians(heading)
        dx = x - pose.x + self.ahead * (math.cos(facing) - math.cos(end))
        dy = y - pose.y + self.ahead * (math.sin(facing) - math.sin(end))
        there = math.degrees(math.atan2(dy, dx)) + 180 * self._reverse
        return dx, dy, wrap_degrees(there - pose.heading), wrap_degrees(heading - pose.heading)

    def _to_do(self, pose: Pose) -> float:
        """What's left to drive and to turn from ``pose``, as inches."""
        dx, dy, first, last = self._to_go(pose)
        if self._aside:
            return math.hypot(dx, dy) + TURN_IN * (abs(first) + abs(wrap_degrees(last - first)))
        facing = math.radians(pose.heading)
        return abs(dx * math.cos(facing) + dy * math.sin(facing)) + TURN_IN * abs(last)


def faces(pose: Pose, heading: float | None, tolerance: float = HEADING_TOLERANCE) -> bool:
    """Whether a robot at ``pose`` faces ``heading`` (None: any way does)."""
    return heading is None or abs(wrap_degrees(heading - pose.heading)) < tolerance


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


def go(
    along: float, turn: float, geometry: ChassisGeometry, tolerance: float, spin: float = 0.0
) -> DriveCommand:
    """The wheels' speeds to drive ``along`` inches and turn ``turn`` degrees, the turn first,
    for a robot that turns at ``spin`` (rad/s) now."""
    bearing = math.radians(turn)
    w = 0.0
    if turn:
        w = max(-MAX_TURN, min(MAX_TURN, TURN_GAIN * bearing - SPIN_DAMPING * spin))
    v = 0.0
    if abs(turn) < 30 and abs(along) > 0.1 * tolerance:  # (then it's at rest, not creeping)
        v = max(-24.0, min(24.0, 8 * along)) * math.cos(3 * bearing)
    return DriveCommand(*geometry.wheel_speeds(v, w), mode="velocity")
