"""How a run's motions went, and how its autonomous period ended.

Robot code says when a motion starts, with what it aims for, and how it ended
(``vexsim::motion_started`` and ``motion_ended``, sim.hpp; a Python program's chassis says it
of each of its motions, and ``bot.motion_started`` and ``motion_ended`` of the program's
own); a ``MotionLog`` notes where the
robot really was at both moments, where the code thought it was, and how fast it was still
moving. So a run can say of each motion how far the robot really ended from its target, apart
from how far the code believed it was: the first is what the routine got, the second what
the controller did with the position it was given, and the gap between them the position's
own error.

Targets are in the frame of the pose the code reports, LemLib's: inches, theta in degrees
clockwise from +y. A run's rows keep poses that way too, as the code's numbers are.

A ``Period`` is one competition period as it went: when it ended, and for the autonomous
period how far the robot's outline was from the field's walls when it did (or 15 s in, if the
routine was still going then): the autonomous win point wants the robot off the perimeter.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

from vexsim.algorithms.localization.base import Pose
from vexsim.physics.world import PRIORITY_RECORD
from vexsim.units import m_to_in

if TYPE_CHECKING:
    from vexsim.runtime.simulation import Simulation

SETTLED, PASSED, GAVE_UP = "settled", "passed", "gave up"  # how the code says a motion ended
ENDS = (SETTLED, PASSED, GAVE_UP)  # as vexsim::MotionEnd numbers them
# What the word a motion of vexsim's own ends with means, where the word alone doesn't say
SAYS = {"IMPOSSIBLE": "its voltage limit leaves nothing to drive with"}
# The words (whatever their capitals) that say a motion ended as it was asked to, on its target or
# past it where it's told to pass: a list of a route's steps gives the others alone
AS_ASKED = ("settled", "passed", "early exit")
MOVING_IN_S = 2.0  # a robot "settled" faster than this, or turning faster than
MOVING_DEG_S = 10.0  # this, is still moving
SPEED_WINDOW_MS = 30  # speeds are the travel over this long, as motion libraries measure them
SAMPLE_MS = 10
TOUCHING_IN = 0.02  # an outline this near a wall is touching it
AUTONOMOUS_S = 15.0  # the autonomous period, where field control doesn't end it
LOST_IN = 6.0  # an estimate further off than this at some point lost the robot


def _number(value: float) -> float | None:
    return value if math.isfinite(value) else None


def _turn(a: float, b: float) -> float:
    """The angle between two headings (degrees), unsigned."""
    return abs((a - b + 180.0) % 360.0 - 180.0)


def theta_of(pose: Pose) -> float:
    """A pose's heading as LemLib has it: degrees clockwise from +y, in [0, 360)."""
    return (90.0 - pose.heading) % 360.0


def lemlib(pose: Pose | None) -> list[float] | None:
    """A pose as a row keeps it: x, y (in) and LemLib's theta."""
    if pose is None:
        return None
    return [round(pose.x, 3), round(pose.y, 3), round(theta_of(pose), 3)]


@dataclass(frozen=True)
class Target:
    """What a motion aims for, as the code has it."""

    x: float | None = None
    y: float | None = None
    theta: float | None = None  # the heading to end at, or with ``facing`` the angle off the point
    facing: bool = False  # end facing (x, y), not there
    tolerance_in: float | None = None
    tolerance_deg: float | None = None
    # the target as the code wrote it, where that isn't these numbers (a Python program's
    # headings are counter-clockwise from +x; a drive's target is a distance)
    shown: str | None = None

    @property
    def point(self) -> tuple[float, float] | None:
        return None if self.x is None or self.y is None else (self.x, self.y)

    def distance(self, pose: Pose | None) -> float | None:
        """How far ``pose`` is from where the motion should end (None: it has no such place)."""
        if pose is None or self.facing or self.point is None:
            return None
        return math.hypot(pose.x - self.x, pose.y - self.y)

    def turn(self, pose: Pose | None) -> float | None:
        """How far ``pose`` is from the heading the motion should end at (degrees)."""
        if pose is None:
            return None
        if self.facing:
            if self.point is None:
                return None
            bearing = math.degrees(math.atan2(self.x - pose.x, self.y - pose.y))
            return _turn(theta_of(pose), bearing + (self.theta or 0.0))
        return None if self.theta is None else _turn(theta_of(pose), self.theta)

    def label(self) -> str:
        """The target in a few characters: "(35, 14)", "240°", "to face (23.5, 23.5)"."""
        if self.shown is not None:
            return self.shown
        point = None if self.point is None else f"({self.x:g}, {self.y:g})"
        if self.facing:
            away = f", {self.theta:g}° off" if self.theta else ""
            return f"to face {point}{away}" if point else ""
        if point and self.theta is not None:
            return f"{point} at {self.theta:g}°"
        return point or ("" if self.theta is None else f"{self.theta:g}°")

    def row(self) -> dict[str, Any]:
        return {
            "x": self.x, "y": self.y, "theta": self.theta, "facing": self.facing,
            "tolerance_in": self.tolerance_in, "tolerance_deg": self.tolerance_deg,
        }  # fmt: skip


@dataclass(frozen=True)
class Moment:
    """The robot at one moment of a run."""

    time_s: float
    true: Pose  # where it really was
    estimate: Pose | None  # where its code thought it was
    speed_in_s: float  # how fast it really moved, over the last SPEED_WINDOW_MS
    yaw_deg_s: float
    gap_in: float | None = None  # from its outline to the nearest wall (a period's end)


@dataclass
class Motion:
    """One motion, as the code reported it and as it really went."""

    number: int  # 1, 2, 3... as they started
    id: int  # the code's own number for it
    name: str
    target: Target
    phase: str  # the period it started in
    period_started_s: float  # when that period began
    started: Moment
    ended: Moment | None = None  # None: still going when its period (or the run) ended
    result: str | None = None  # the code's word for how it ended
    end: str | None = None  # SETTLED, PASSED or GAVE_UP

    @property
    def label(self) -> str:
        return f"{self.name} {self.target.label()}".rstrip()

    @property
    def error_in(self) -> float | None:
        """How far the robot really ended from the target."""
        return self.target.distance(self.ended.true) if self.ended else None

    @property
    def error_deg(self) -> float | None:
        return self.target.turn(self.ended.true) if self.ended else None

    @property
    def believed_in(self) -> float | None:
        """How far the code thought it ended from the target: what its controller left."""
        return self.target.distance(self.ended.estimate) if self.ended else None

    @property
    def believed_deg(self) -> float | None:
        return self.target.turn(self.ended.estimate) if self.ended else None

    @property
    def localization_in(self) -> float | None:
        """How far the code's position was from the truth when the motion ended."""
        if self.ended is None or self.ended.estimate is None:
            return None
        return self.ended.true.distance_to(self.ended.estimate)

    @property
    def moving(self) -> bool:
        """The code called it settled while the robot was still moving."""
        if self.end != SETTLED or self.ended is None:
            return False
        return self.ended.speed_in_s > MOVING_IN_S or self.ended.yaw_deg_s > MOVING_DEG_S

    @property
    def missed(self) -> bool:
        """The code called it settled or passed with the robot really outside its tolerance."""
        if self.end not in (SETTLED, PASSED):
            return False
        target, far, turned = self.target, self.error_in, self.error_deg
        return bool(
            (target.tolerance_in is not None and far is not None and far > target.tolerance_in)
            or (
                target.tolerance_deg is not None
                and turned is not None
                and turned > target.tolerance_deg
            )
        )

    def row(self) -> dict[str, Any]:
        """The motion as a result keeps it: times in seconds into its period."""

        def at(moment: Moment | None) -> float | None:
            return None if moment is None else round(moment.time_s - self.period_started_s, 3)

        def rounded(value: float | None, digits: int = 3) -> float | None:
            return None if value is None else round(value, digits)

        ended = self.ended
        return {
            "number": self.number,
            "name": self.name,
            "label": self.label,
            "phase": self.phase,
            "target": self.target.row(),
            "started_s": at(self.started),
            "ended_s": at(ended),
            # the run's own clock then: where a recording of the run has it
            "time_s": None if ended is None else round(ended.time_s, 3),
            "duration_s": None if ended is None else round(ended.time_s - self.started.time_s, 3),
            "result": self.result,
            "end": self.end,
            "pose": lemlib(ended.true) if ended else None,
            "estimate": lemlib(ended.estimate) if ended else None,
            "error_in": rounded(self.error_in),
            "error_deg": rounded(self.error_deg),
            "believed_in": rounded(self.believed_in),
            "believed_deg": rounded(self.believed_deg),
            "localization_in": rounded(self.localization_in),
            "exit_speed_in_s": rounded(ended.speed_in_s, 2) if ended else None,
            "exit_yaw_deg_s": rounded(ended.yaw_deg_s, 1) if ended else None,
            "moving": self.moving,
            "missed": self.missed,
        }


@dataclass
class Period:
    """A competition period as it went."""

    name: str
    started_s: float
    limit_s: float | None  # field control's (a match's 15 s); None: the code decides
    held: bool = False  # field control holds it to that time, whenever its function returns
    ended: Moment | None = None  # when its function returned, or field control ended it
    cut: bool = False  # field control ended it
    at_limit: Moment | None = None  # the robot when its time was up, if it was still going

    awp_gap_in: float | None = None  # only from a real sample 15 s into autonomous
    contacts: set[str] = field(default_factory=set)
    line_crossed: bool | None = None  # None on a field without a divider

    def field_result(self) -> dict[str, Any]:
        words = {
            part
            for name in self.contacts
            for part in name.casefold().replace("_", " ").replace("-", " ").split()
        }
        gap = self.awp_gap_in
        return {
            "awp_perimeter_gap_in": None if gap is None else round(gap, 4),
            "awp_perimeter_clear": None if gap is None else gap > TOUCHING_IN,
            "line_crossed": self.line_crossed,
            "contacts": sorted(self.contacts),
            "toggle_contact": "toggle" in words,
            "loader_contact": "loader" in words,
        }

    @property
    def decides(self) -> Moment | None:
        """The moment that counts at the period's end: when its time was up, or when its
        code finished before that."""
        return self.at_limit or self.ended

    @property
    def overran(self) -> bool:
        """With no field control to end it, its code was still going when its time was up."""
        if self.at_limit is None or self.cut:
            return False
        return self.ended is None or self.ended.time_s > self.at_limit.time_s

    def row(self) -> dict[str, Any]:
        moment = self.decides
        gap = None if moment is None else moment.gap_in
        return {
            "name": self.name,
            "limit_s": self.limit_s,
            "held": self.held,
            "seconds": None if self.ended is None else round(self.ended.time_s - self.started_s, 3),
            "cut": self.cut,
            "overran": self.overran,
            "at_s": None if moment is None else round(moment.time_s - self.started_s, 3),
            "pose": lemlib(moment.true) if moment else None,
            "estimate": lemlib(moment.estimate) if moment else None,
            "perimeter_gap_in": None if gap is None else round(gap, 3),
            "perimeter_clear": None if gap is None else gap > TOUCHING_IN,
            **self.field_result(),
        }


class MotionLog:
    """A simulation's motions and periods (``Simulation.motions``)."""

    def __init__(self, sim: Simulation):
        self.sim = sim
        self.motions: list[Motion] = []
        self.plan: list[tuple[float, float, float]] = []
        self.saturated = False  # the code said it held its drive back, since last asked
        self.periods: list[Period] = []
        self.version = 0  # goes up whenever a motion or a period starts or ends
        self._open: dict[int, Motion] = {}
        self._made = 0  # the motions ``begin`` has numbered
        self._recent: deque[tuple[int, float, float, float]] = deque(maxlen=8)
        sim.world.every(SAMPLE_MS, self._sample, priority=PRIORITY_RECORD, name="motions")

    # --- where the robot is ----------------------------------------------------------------

    def _sample(self, world) -> None:
        x, y, heading = self.sim.robot.pose
        self._recent.append((world.clock.us, x, y, heading))

    def moment(self, *, gap: bool = False) -> Moment:
        """The robot now: its speeds are its travel over the last SPEED_WINDOW_MS."""
        sim = self.sim
        now = sim.world.clock.us
        x, y, heading = sim.robot.pose
        speed = yaw = 0.0
        before = [s for s in self._recent if now - s[0] >= SPEED_WINDOW_MS * 1000]
        past = before[-1] if before else (self._recent[0] if self._recent else None)
        if past is not None and now > past[0]:
            seconds = (now - past[0]) / 1e6
            speed = m_to_in(math.hypot(x - past[1], y - past[2])) / seconds
            yaw = abs(math.degrees(heading - past[3])) / seconds
        estimate = sim.estimated_pose if sim.localizer_ready or sim.reported_pose else None
        return Moment(
            sim.world.time, Pose.from_si((x, y, heading)), estimate, speed, yaw,
            perimeter_gap_in(sim) if gap else None,
        )  # fmt: skip

    # --- what the robot code says ----------------------------------------------------------

    def take_saturated(self) -> bool:
        """Whether the code said (``vexsim::report_saturated``) that it held its drive to a
        limit of its own since this was last asked."""
        said, self.saturated = self.saturated, False
        return said

    def read(self, event: str) -> None:
        """One ``vexsim::motion_started`` or ``motion_ended``, as the robot host passes it
        on: ``start <id> <facing> <x> <y> <theta> <tol in> <tol deg> <name>`` or
        ``end <id> <end> <result>``; ``plan <t> <x> <y>`` (``report_plan``) or ``saturated``
        (``report_saturated``). One that doesn't read is left out."""
        words = event.split(" ", 8)
        try:
            if words[0] == "saturated":
                self.saturated = True
            elif words[0] == "plan" and len(words) == 4:
                t, x, y = map(float, words[1:])
                if t >= 0 and all(math.isfinite(n) for n in (t, x, y)):
                    if self.plan and t < self.plan[-1][0]:
                        self.plan.clear()
                    if self.plan and t == self.plan[-1][0]:
                        self.plan.pop()
                    self.plan.append((t, x, y))
            elif words[0] == "start" and len(words) >= 8:
                x, y, theta, tol_in, tol_deg = (_number(float(w)) for w in words[3:8])
                target = Target(x, y, theta, words[2] == "1", tol_in, tol_deg)
                self.started(int(words[1]), words[8] if len(words) > 8 else "motion", target)
            elif words[0] == "end" and len(words) >= 3:
                kind = int(words[2])
                result = event.split(" ", 3)[3] if len(words) > 3 else ""
                self.ended(int(words[1]), result, ENDS[kind] if 0 <= kind < len(ENDS) else GAVE_UP)
        except ValueError:
            return

    def started(self, id: int, name: str, target: Target | None = None) -> Motion:
        period = self.period
        motion = Motion(
            len(self.motions) + 1, id, name, target or Target(), self.sim.phase,
            period.started_s if period else 0.0, self.moment(),
        )  # fmt: skip
        self.motions.append(motion)
        self._open[id] = motion
        self.version += 1
        return motion

    def begin(self, name: str, target: Target | None = None) -> int:
        """A motion starts, numbered here (a Python program's, which has no numbers of its
        own): its id, for ``ended``."""
        self._made += 1
        self.started(self._made, name, target)
        return self._made

    def ended(self, id: int, result: str, end: str = SETTLED) -> None:
        motion = self._open.pop(id, None)
        if motion is None:  # (one the log never saw start)
            return
        motion.ended, motion.result, motion.end = self.moment(), result, end
        self.version += 1

    @property
    def going(self) -> bool:
        """Whether a motion the code started hasn't ended yet."""
        return bool(self._open)

    # --- the periods -----------------------------------------------------------------------

    @property
    def period(self) -> Period | None:
        """The period under way (the last one, once the run is over)."""
        return self.periods[-1] if self.periods else None

    @property
    def autonomous(self) -> Period | None:
        return next((p for p in self.periods if p.name == "autonomous"), None)

    def period_started(self, name: str, limit_s: float | None, held: bool = False) -> None:
        period = Period(name, self.sim.world.time, limit_s, held)
        self.periods.append(period)
        self.version += 1
        self.sim.robot.contact_names.clear()
        if name == "autonomous":
            self.plan.clear()
            lines = [
                e
                for e in self.sim.field.elements
                if e.type == "autonomous_line" and e.role == "divider"
            ]
            if lines:
                period.line_crossed = False
                robot = self.sim.robot
                dividers = []
                for line in lines:
                    heading = math.radians(line.heading_deg)
                    nx, ny = -math.sin(heading), math.cos(heading)
                    offset = (nx * line.pos_in[0] + ny * line.pos_in[1]) * 0.0254
                    x, y, _ = robot.pose
                    sign = 1 if x * nx + y * ny >= offset else -1
                    center = sign * (-ny * line.pos_in[0] + nx * line.pos_in[1]) * 0.0254
                    half = line.length_in * 0.0127 if line.length_in else None
                    far_edge = sign * offset - (line.width_in or 0) * 0.0127
                    dividers.append((sign * nx, sign * ny, far_edge, center, half))

                def observe(world):
                    if self.period is not period or world.time > period.started_s + AUTONOMOUS_S:
                        handle.cancel()
                    elif any(_across(robot, *line) for line in dividers):
                        period.line_crossed = True
                        handle.cancel()

                handle = self.sim.world.every(1, observe, priority=PRIORITY_RECORD)
            self.sim.world.after(15_000, lambda w: self._awp(period))
            after = limit_s if limit_s is not None else AUTONOMOUS_S
            self.sim.world.after(round(after * 1000), lambda w: self._time_up(period))

    def _awp(self, period: Period) -> None:
        if self.period is period:
            period.awp_gap_in = perimeter_gap_in(self.sim)
            period.contacts.update(self.sim.robot.contact_names)
            self.version += 1

    def observe_awp(self, until_s: float) -> None:
        """For autonomous trials that returned early, watch until the 15 s check."""
        period = self.autonomous
        if period is None or self.period is not period or period.awp_gap_in is not None:
            return
        target = period.started_s + AUTONOMOUS_S
        remaining = round((target - self.sim.world.time) * 1000)
        if remaining >= 0 and target <= until_s:
            self.sim.run_for(remaining / 1000)
            self._awp(period)

    def _time_up(self, period: Period) -> None:
        # Where the robot is as the period's time ends: if its code is still going, and under
        # field control whether or not it is, since the period (and the robot) went on
        if period.ended is None or period.held:
            period.at_limit = self.moment(gap=True)
            self.version += 1

    def period_ended(self, name: str, timed_out: bool) -> None:
        period = self.period
        if period is None or period.name != name or period.ended is not None:
            return
        period.ended, period.cut = self.moment(gap=True), timed_out
        if period.awp_gap_in is None:
            period.contacts.update(self.sim.robot.contact_names)
        if timed_out and period.at_limit is None:
            period.at_limit = period.ended
        self.version += 1

    # --- what a run says of them ------------------------------------------------------------

    def rows(self) -> list[dict[str, Any]]:
        return [motion.row() for motion in self.motions]

    def lines(self) -> list[str]:
        """The motions as a table, for the terminal."""
        return motion_lines(self.rows())


LAST_MOTION_S = 5.0  # how long a run waits, once its program is over, for a motion still going


def run_to_the_end(sim: Simulation, max_seconds: float) -> bool:
    """Run ``sim`` until its program finishes (False if ``max_seconds`` pass first), and then
    a little longer if what it started is still going: a route's last motion, or a motion
    its code reported and hasn't ended, since autonomous() may return while one goes on."""
    began = sim.world.time
    if not sim.run_until_finished(max_seconds):
        return False
    record = getattr(sim.program, "route_record", None)

    def over(world) -> bool:
        return not sim.motions.going and (record is None or record.done)

    left = min(LAST_MOTION_S, max_seconds - (sim.world.time - began))
    if left > 0 and not over(sim.world):
        sim.world.run_until(over, timeout_s=left)
    return True


def _past_segment(robot, u, v, gap, along, half):
    """Clip each footprint part to the strip between a finite divider's endpoints."""
    from vexsim.geometry import Circle

    def project(point):
        a, b = point
        return along - v * a + u * b, gap + u * a + v * b

    for part in robot.outline.parts if robot.outline else (None,):
        if isinstance(part, Circle):
            t, distance = project(part.center)
            beyond = max(abs(t) - half, 0.0)
            if beyond <= part.radius and distance < math.sqrt(part.radius**2 - beyond**2) - 1e-9:
                return True
            continue
        points = robot.footprint_corners if part is None else part.points
        prev, h = project(points[-1])
        for point in points:
            t, distance = project(point)
            if abs(t) <= half and distance < -1e-9:
                return True
            # Even if both vertices lie outside, the edge may span an endpoint.
            for limit in (-half, half):
                if min(prev, t) < limit < max(prev, t):
                    if h + (distance - h) * (limit - prev) / (t - prev) < -1e-9:
                        return True
            prev, h = t, distance
    return False


def _across(robot, nx, ny, offset, center=0.0, half=None) -> bool:
    """Any point of the true outline strictly over the starting half's boundary."""
    x, y = robot.cg_position
    gap = x * nx + y * ny - offset
    if gap >= robot.footprint_radius:
        return False
    c, s = math.cos(robot.heading), math.sin(robot.heading)
    u, v = nx * c + ny * s, ny * c - nx * s
    if half is not None:
        along = -ny * x + nx * y - center
        if abs(along) > half + robot.footprint_radius:
            return False
        return _past_segment(robot, u, v, gap, along, half)
    if any(gap + u * a + v * b < -1e-9 for a, b in robot.footprint_corners):
        return True
    angle = math.atan2(-v, -u)
    return any(
        arc.covers(angle) and gap + u * arc.center[0] + v * arc.center[1] < arc.radius - 1e-9
        for arc in robot.footprint_arcs
    )


def awp_thresholds_met(
    event: str, pin_halves: int, goals_with_two: int, perimeter_clear: tuple[bool, bool]
) -> bool:
    """Whether an alliance meets the autonomous win point's thresholds: a helper for your own
    scripts, which nothing in vexsim calls, since it doesn't score the field. ``event`` is
    "standard" or "worlds_qualifier" (one that qualifies directly to Worlds); you count the
    alliance's pin halves and its goals with at least two of them; ``perimeter_clear`` is what
    ``awp_perimeter_clear`` says of each of its two robots at 15 s. (Override's rule SC8, as
    PLAN.md 19.2 has it.)"""
    thresholds = {"standard": (6, 2), "worlds_qualifier": (7, 3)}
    if event not in thresholds:
        raise ValueError("event must be standard or worlds_qualifier")
    if len(perimeter_clear) != 2 or any(type(v) is not bool for v in perimeter_clear):
        raise ValueError("both robots need a measured perimeter result")
    halves, goals = thresholds[event]
    return all(perimeter_clear) and pin_halves >= halves and goals_with_two >= goals


def perimeter_gap_in(sim: Simulation) -> float | None:
    """How far the robot's outline is from the nearest of the field's walls (in); None on a
    field without walls."""
    walls = getattr(sim.arena, "walls", None) or getattr(sim.robot, "walls", None)
    gap = getattr(walls, "gap", None)
    return None if gap is None else m_to_in(gap(sim.robot))


# --- as text ------------------------------------------------------------------------------------


def _off(distance: float | None, turn: float | None) -> str:
    parts = []
    if distance is not None:
        parts.append(f"{distance:.2f} in")
    if turn is not None:
        parts.append(f"{turn:.1f}°")
    return ", ".join(parts) or "-"


def motion_lines(rows: list[dict[str, Any]]) -> list[str]:
    """Motion rows (``Motion.row``) as a table: when each ended (seconds into its period),
    how long it took, how the code says it ended, how far the robot really was from its
    target, how far the code thought it was, and how fast the robot was still moving."""
    if not rows:
        return []
    width = max(len(row["label"]) for row in rows)
    width = max(6, min(width, 44))
    results = max(12, *(len(row["result"] or "still going") for row in rows))
    head = (
        f"  {'#':>3}  {'ended':>7}  {'took':>6}  {'motion':<{width}}  {'how it ended':<{results}}  "
        f"{'really off':<16}  {'it thought':<16}  still moving"
    )
    lines = [head]
    for row in rows:
        ended = "-" if row["ended_s"] is None else f"{row['ended_s']:.2f}"
        took = "-" if row["duration_s"] is None else f"{row['duration_s']:.2f}"
        speed, yaw = row["exit_speed_in_s"], row["exit_yaw_deg_s"]
        moving = "-" if speed is None else f"{speed:.1f} in/s, {yaw:.0f}°/s"
        notes = []
        if row["moving"]:
            notes.append("called settled while moving")
        if row["missed"]:
            notes.append("outside its tolerance")
        if row["result"] in SAYS:
            notes.append(SAYS[row["result"]])
        lines.append(
            f"  {row['number']:>3}  {ended:>7}  {took:>6}  {row['label'][:width]:<{width}}  "
            f"{(row['result'] or 'still going'):<{results}}  "
            f"{_off(row['error_in'], row['error_deg']):<16}  "
            f"{_off(row['believed_in'], row['believed_deg']):<16}  {moving}"
            + (f"  ({'; '.join(notes)})" if notes else "")
        )
    return lines


def period_line(row: dict[str, Any]) -> str:
    """An autonomous period's row (``Period.row``) as a line: how long it took, how far the
    robot was from the walls when it counted (and 15 s in, for the autonomous win point, where
    that's another moment), whether it crossed the autonomous line, and what it touched."""
    limit = row["limit_s"] or AUTONOMOUS_S
    at = row.get("at_s")
    # under field control the period lasts its time: the robot is judged when it is up
    waited = bool(row.get("held")) and at is not None and at >= limit - 1e-3
    if row["seconds"] is None:
        text = "autonomous was still going when the run stopped"
    else:
        text = f"autonomous took {row['seconds']:.2f} s"
        if row["cut"]:
            text += " (field control ended it)"
        elif row["overran"]:
            text += f", {row['seconds'] - limit:.2f} s past its time"
        elif waited:
            text += f" of its {limit:g} s"
    gap = row["perimeter_gap_in"]
    if gap is not None:
        time_up = row["overran"] or row["cut"] or waited
        when = "when its time was up" if time_up else "when it ended"
        text += f"; {when} the robot was {_from_the_walls(gap, row['perimeter_clear'])}"
    early = row.get("awp_perimeter_gap_in")
    if early is not None and (at is None or abs(at - AUTONOMOUS_S) > 1e-3):
        where = _from_the_walls(early, row["awp_perimeter_clear"])
        text += f"; {AUTONOMOUS_S:g} s in it was {where}"
    if row.get("line_crossed") is not None:
        text += "; it " + ("crossed" if row["line_crossed"] else "didn't cross")
        text += " the autonomous line"
    if row.get("contacts"):
        text += "; it touched " + ", ".join(row["contacts"])
    return text


def _from_the_walls(gap: float, clear: bool) -> str:
    state = "clear of" if clear else "touching"
    return f"{gap:.2f} in from the nearest wall ({state} the perimeter)"
