"""How vexsim's own C++ motions plan (vexsim/bridge/cpp/motions/include/vexsim/trajectory.hpp),
step for step: an arc, or a smooth path through points, timed on a speed profile within the
limits of each side's wheel speed, of speeding up and slowing down, and of turning at speed.
The C++ is tested against this, and the autonomous maker draws plans made the same way.

Inches, seconds, and headings in radians counter-clockwise from +x. (Square roots, not
``math.hypot``, so the three agree to the last digit.)
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

PI = 3.14159265358979323846
STEP = 0.25  # inches between the samples a path is timed at
MERGE = 0.5  # inches: a point nearer than this to the one before is the same point
MERGE_START = 1.5  # ...and one nearer than this to where the robot stands: it's there
EASE = 1.0  # inches either way that a path's bend is averaged over
MOST_STATES = 6000  # a minute's: a longer plan has them further apart
SAME_TIME = 1e-9  # s: a state this near the end is the end, however the last bit rounds
TURNING = 0.15  # rad/s: turning faster than this, the scrub is all there


@dataclass(frozen=True)
class State:
    """A moment of a plan: when (s), how far along (in), where (in, and the robot's heading),
    forward speed (in/s, negative backwards) and turning (rad/s), and their rates of change."""

    t: float = 0.0
    s: float = 0.0
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    v: float = 0.0
    omega: float = 0.0
    a: float = 0.0
    alpha: float = 0.0


@dataclass(frozen=True)
class Limits:
    """The fastest either side's wheels may go (in/s), how fast the robot may speed up and
    slow down along its way (in/s^2), how hard it may turn at speed (speed squared times
    curvature, in/s^2), and how far apart its wheels are (in). With a drive model, the volts a
    side may get, and those of them that may be over its motors' back EMF (they drive its
    current)."""

    max_velocity: float = 60.0
    max_accel: float = 120.0
    max_lateral_accel: float = 60.0
    track_width: float = 12.0
    max_volts: float = 10.5
    kS: float = 0.0
    kV: float = 0.0
    kA: float = 0.0
    kT: float = 0.0
    start_velocity: float = 0.0
    end_velocity: float = 0.0
    c2: bool = False
    max_drop: float = 5.0


@dataclass(frozen=True)
class _Sample:
    s: float
    x: float
    y: float
    heading: float  # which way the path goes
    curvature: float  # radians per inch, counter-clockwise positive


def _wrap(angle: float) -> float:
    angle = math.fmod(angle + PI, 2 * PI)
    if angle <= 0:
        angle += 2 * PI
    return angle - PI


def _distance(x0: float, y0: float, x1: float, y1: float) -> float:
    return math.sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0))


def _eased(path: list[_Sample]) -> list[_Sample]:
    """The path's samples, with how it bends averaged over ``EASE`` either way. Where two of its
    pieces join, the bend jumps from one sample to the next. No robot's turning can, and a plan
    that keeps its wheels within their volts would all but stop there."""
    n = len(path)
    if n < 3:
        return path
    turned = [0.0] * n  # up to each sample (radians)
    for j in range(1, n):
        p, q = path[j - 1], path[j]
        turned[j] = turned[j - 1] + (q.curvature + p.curvature) / 2 * (q.s - p.s)

    def up_to(s: float, j: int) -> tuple[float, int]:
        """How far it has turned by ``s``; and the sample just past that, from ``j`` on."""
        while j < n - 1 and path[j].s <= s:
            j += 1
        p, q = path[j - 1], path[j]
        ds = q.s - p.s
        f = (s - p.s) / ds if ds > 1e-12 else 0.0
        there = p.curvature + f * (q.curvature - p.curvature)
        return turned[j - 1] + (p.curvature + there) / 2 * (s - p.s), j

    out, i, k = list(path), 1, 1  # (the samples just past either end of the stretch)
    for j in range(1, n - 1):
        s = path[j].s
        reach = min(EASE, min(s - path[0].s, path[n - 1].s - s))
        if reach > 1e-9:
            start, i = up_to(s - reach, i)
            end, k = up_to(s + reach, k)
            out[j] = replace(path[j], curvature=(end - start) / (2 * reach))
    return out


def _profile(
    path: list[_Sample], forwards: bool, speed: float, limits: Limits, dt: float
) -> list[State]:
    n = len(path)
    side = 1.0 if forwards else -1.0
    if n < 2:
        if n == 0:
            return [State()]
        p = path[0]
        return [State(x=p.x, y=p.y, heading=p.heading - (0.0 if forwards else PI))]
    v = [0.0] * n
    for j, p in enumerate(path):
        bend = abs(p.curvature)
        cap = min(speed, limits.max_velocity / (1 + bend * limits.track_width / 2))
        if bend > 1e-9:
            cap = min(cap, math.sqrt(limits.max_lateral_accel / bend))
        v[j] = cap
    budget = limits.max_volts - limits.kS - limits.kT
    if budget <= 0:
        raise ValueError("max_volts must exceed kS + kT")
    half = limits.track_width / 2

    def reach(j: int, u: float | None = None) -> float:
        # Bound both wheels throughout this interval using the larger endpoint
        # speed w. |wheel acceleration| <= G |a| + half |dk/ds| w².
        left, right = path[j - 1], path[j]
        ds = right.s - left.s
        if ds <= 1e-12:
            return math.inf if u is None else u
        bend = max(abs(left.curvature), abs(right.curvature))
        g = 1 + half * bend
        a = limits.kA * half * abs(right.curvature - left.curvature) / ds
        b = limits.kV * g
        # Friction takes its share of what's over the back EMF too, scrub only in a bend. A
        # drive that scrubs hard always keeps a volt to go with.
        scrub = limits.kT * math.tanh(bend * max(v[j - 1], v[j]) / TURNING)
        c, d = budget, max(1.0, limits.max_drop - limits.kS - scrub)
        cap = math.inf
        if u is not None:
            # |a| = (w² - u²)/(2 ds). Solve A w² + B w <= C, and A w² <= D over the back EMF.
            q = limits.kA * g / (2 * ds)
            a += q
            c += q * u * u
            d += q * u * u
            cap = math.sqrt(u * u + 2 * limits.max_accel * ds)
        if a > 0 or b > 0:
            cap = min(cap, 2 * c / (b + math.sqrt(b * b + 4 * a * c)))
        if a > 0:
            cap = min(cap, math.sqrt(d / a))
        return cap

    v[0] = min(v[0], max(0.0, limits.start_velocity))
    v[-1] = min(v[-1], max(0.0, limits.end_velocity))
    for j in range(1, n):
        cap = reach(j)  # coasting must be feasible on both adjacent intervals
        v[j - 1], v[j] = min(v[j - 1], cap), min(v[j], cap)
    for j in range(1, n):
        v[j] = min(v[j], reach(j, v[j - 1]))
    for j in range(n - 1, 0, -1):
        v[j - 1] = min(v[j - 1], reach(j, v[j]))
    t = [0.0] * n
    accel = [0.0] * n
    for j in range(1, n):
        ds = path[j].s - path[j - 1].s
        total = v[j] + v[j - 1]
        t[j] = t[j - 1] + (2 * ds / total if total > 1e-12 else 0.0)
        accel[j] = (v[j] * v[j] - v[j - 1] * v[j - 1]) / (2 * ds) if ds > 1e-12 else 0.0
    states: list[State] = []
    end = t[n - 1]
    dt = max(dt, end / MOST_STATES)
    j = 1
    k = 0
    while True:
        time = k * dt
        if time > end - SAME_TIME:
            time = end
        while j < n - 1 and t[j] < time + SAME_TIME:  # (at a sample, what comes after it)
            j += 1
        tau = time - t[j - 1]
        s = path[j - 1].s + v[j - 1] * tau + 0.5 * accel[j] * tau * tau
        s = max(path[j - 1].s, min(path[j].s, s))
        speed_now = max(0.0, v[j - 1] + accel[j] * tau)
        ds = path[j].s - path[j - 1].s
        f = (s - path[j - 1].s) / ds if ds > 1e-12 else 0.0
        p, q = path[j - 1], path[j]
        curvature = p.curvature + f * (q.curvature - p.curvature)
        stopped = time >= end
        if stopped:
            speed_now = v[-1]
        slope = (q.curvature - p.curvature) / ds if ds > 1e-12 else 0.0
        a = 0.0 if stopped else accel[j]
        states.append(
            State(
                t=time,
                s=s,
                x=p.x + f * (q.x - p.x),
                y=p.y + f * (q.y - p.y),
                heading=p.heading + f * (q.heading - p.heading) - (0.0 if forwards else PI),
                v=side * speed_now,
                omega=curvature * speed_now,
                a=side * a,
                alpha=curvature * a + slope * speed_now * speed_now,
            )
        )
        if stopped:
            return states
        k += 1


def plan_arc(
    x: float,
    y: float,
    heading: float,
    radius: float,
    turn: float,
    forwards: bool,
    speed: float,
    limits: Limits,
    dt: float = 0.01,
) -> list[State]:
    """An arc from (x, y), facing ``heading``: ``radius`` inches, turning the robot ``turn``
    radians (counter-clockwise positive), forwards or backwards, at most ``speed`` in/s."""
    length = abs(radius * turn)
    count = max(2, int(math.ceil(length / STEP)))
    travel = heading + (0.0 if forwards else PI)
    bend = turn / length if length > 1e-12 else 0.0
    path = []
    for i in range(count + 1):
        s = length * i / count
        h = travel + bend * s
        px, py = x + s * math.cos(travel), y + s * math.sin(travel)
        if abs(bend) > 1e-12:
            px = x + (math.sin(h) - math.sin(travel)) / bend
            py = y - (math.cos(h) - math.cos(travel)) / bend
        path.append(_Sample(s, px, py, h, bend))
    return _profile(path, forwards, speed, limits, dt)


def plan_path(
    x: float,
    y: float,
    heading: float,
    points: Sequence[tuple[float, float]],
    forwards: bool,
    end_heading: float | None,
    speed: float,
    limits: Limits,
    dt: float = 0.01,
) -> list[State]:
    """A smooth path from (x, y), facing ``heading``, through ``points``: it sets off the way
    the robot faces (backwards: the way it faces away from), bends through each point as a
    Catmull-Rom curve does, and ends facing ``end_heading`` (the robot's, radians) or, if
    None, the way the last stretch goes. At most ``speed`` in/s.

    Points that all but coincide are one point (``merged``): a curve between two of them would be
    a tight little loop, driven at a crawl. The path always ends at its last point."""
    kept = merged(x, y, points)
    if points and not kept:  # nowhere to go but the last fraction of an inch: no curve for that
        tx, ty = points[-1]
        way = heading if end_heading is None else end_heading
        return [State(x=float(tx), y=float(ty), heading=way)]
    path = _path(x, y, heading, kept, forwards, end_heading, limits.c2)
    return _profile(_eased(path), forwards, speed, limits, dt)


def merged(x: float, y: float, points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """The points a path from (x, y) goes through: those of ``points`` that aren't as good as at
    the one before (``MERGE``) or, at the start, where the robot stands already
    (``MERGE_START``). Its last point always counts: the ones just before it go instead. None
    are left if that's as good as where the robot stands."""

    def apart(p) -> float:
        return _distance(q[-1][0], q[-1][1], p[0], p[1])

    q = [(x, y)]
    for p in points[:-1]:
        if apart(p) >= (MERGE_START if len(q) < 2 else MERGE):
            q.append(p)
    if points:
        while len(q) > 1 and apart(points[-1]) < MERGE:
            q.pop()
        if apart(points[-1]) >= MERGE:
            q.append(points[-1])
    return q[1:]


def path_poses(
    x: float,
    y: float,
    heading: float,
    points: Sequence[tuple[float, float]],
    end_heading: float | None = None,
    spacing: float = 0.5,
    smooth: bool = False,
) -> list[tuple[float, float, float]]:
    """The same path (``plan_path``'s, driven forwards; ``smooth``: its C² one) as poses a
    fixed way apart along it: x, y and the way the path goes there (radians counter-clockwise
    from +x), about every ``spacing`` inches, the first where it starts and the last where it
    ends. It is the path FBLib's ``pathThrough`` makes for ``Chassis::moveThrough`` and its
    other motions along a path (its tests hold it to these numbers), which is how a routine's
    path is the one the maker draws. With nowhere to go it is the start alone."""
    path = _path(x, y, heading, merged(x, y, points), True, end_heading, smooth)
    total = path[-1].s
    count = max(1, int(round(total / spacing))) if total > 1e-9 else 0
    poses = []
    j = 1
    for k in range(count + 1):
        s = total * k / count if count else 0.0
        while j < len(path) - 1 and path[j].s < s:
            j += 1
        p, q = (path[j - 1], path[j]) if len(path) > 1 else (path[0], path[0])
        ds = q.s - p.s
        f = (s - p.s) / ds if ds > 1e-12 else 0.0
        f = max(0.0, min(1.0, f))
        poses.append(
            (p.x + f * (q.x - p.x), p.y + f * (q.y - p.y), p.heading + f * (q.heading - p.heading))
        )
    return poses


def _path(
    x: float,
    y: float,
    heading: float,
    points: Sequence[tuple[float, float]],
    forwards: bool,
    end_heading: float | None,
    c2: bool = False,
) -> list[_Sample]:
    """The path's samples, about STEP inches apart (see ``plan_path``)."""
    q = [(x, y)]
    for p in points:
        if _distance(q[-1][0], q[-1][1], p[0], p[1]) > 1e-6:
            q.append((float(p[0]), float(p[1])))
    travel = heading + (0.0 if forwards else PI)
    if len(q) < 2:
        return [_Sample(0.0, x, y, travel, 0.0)]
    m = len(q) - 1
    first = _distance(q[0][0], q[0][1], q[1][0], q[1][1])
    tangent = [(math.cos(travel) * first, math.sin(travel) * first)]
    for i in range(1, m):
        tangent.append(((q[i + 1][0] - q[i - 1][0]) / 2, (q[i + 1][1] - q[i - 1][1]) / 2))
    if end_heading is None:
        tangent.append((q[m][0] - q[m - 1][0], q[m][1] - q[m - 1][1]))
    else:
        last = _distance(q[m - 1][0], q[m - 1][1], q[m][0], q[m][1])
        end = end_heading + (0.0 if forwards else PI)
        tangent.append((math.cos(end) * last, math.sin(end) * last))
    length = [1.0] * m  # what each piece's tangents are per: C²'s are per inch
    if c2:
        # Match second derivatives at the knots, over the straight distance between the points
        # (over their number, a short piece between long ones would loop). Eliminate the lower
        # diagonal of the system, retaining the two prescribed end tangents.
        length = [_distance(*q[i], *q[i + 1]) for i in range(m)]
        tangent[0] = tuple(v / length[0] for v in tangent[0])
        tangent[m] = tuple(v / length[m - 1] for v in tangent[m])
        upper = [0.0] * m
        for i in range(1, m):
            before, after = length[i - 1], length[i]
            scale = 1 / (2 * (before + after) - after * upper[i - 1])
            upper[i] = before * scale
            tangent[i] = tuple(
                (
                    3
                    * (
                        after / before * (q[i][j] - q[i - 1][j])
                        + before / after * (q[i + 1][j] - q[i][j])
                    )
                    - after * tangent[i - 1][j]
                )
                * scale
                for j in (0, 1)
            )
        for i in range(m - 1, 0, -1):
            tangent[i] = tuple(tangent[i][j] - upper[i] * tangent[i + 1][j] for j in (0, 1))
    path: list[_Sample] = []
    s, previous = 0.0, travel
    for i in range(m):
        (p0x, p0y), (p1x, p1y) = q[i], q[i + 1]
        m0x, m0y = (v * length[i] for v in tangent[i])
        m1x, m1y = (v * length[i] for v in tangent[i + 1])
        count = max(4, int(math.ceil(_distance(p0x, p0y, p1x, p1y) / STEP)))
        for k in range(0 if i == 0 else 1, count + 1):
            u = k / count
            u2 = u * u
            u3 = u2 * u
            h00, h10, h01, h11 = 2 * u3 - 3 * u2 + 1, u3 - 2 * u2 + u, -2 * u3 + 3 * u2, u3 - u2
            d00, d10, d01, d11 = 6 * u2 - 6 * u, 3 * u2 - 4 * u + 1, -6 * u2 + 6 * u, 3 * u2 - 2 * u
            e00, e10, e01, e11 = 12 * u - 6, 6 * u - 4, -12 * u + 6, 6 * u - 2
            px = h00 * p0x + h10 * m0x + h01 * p1x + h11 * m1x
            py = h00 * p0y + h10 * m0y + h01 * p1y + h11 * m1y
            dx = d00 * p0x + d10 * m0x + d01 * p1x + d11 * m1x
            dy = d00 * p0y + d10 * m0y + d01 * p1y + d11 * m1y
            ex = e00 * p0x + e10 * m0x + e01 * p1x + e11 * m1x
            ey = e00 * p0y + e10 * m0y + e01 * p1y + e11 * m1y
            rate = math.sqrt(dx * dx + dy * dy)
            h = previous + _wrap(math.atan2(dy, dx) - previous) if rate > 1e-12 else previous
            bend = (dx * ey - dy * ex) / (rate * rate * rate) if rate > 1e-12 else 0.0
            if path:
                s += _distance(path[-1].x, path[-1].y, px, py)
            path.append(_Sample(s, px, py, h, bend))
            previous = h
    return path
