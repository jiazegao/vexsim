"""What ``vexsim route check`` works out from vexsim's own motions' plans: a timeout that ends
before the robot has settled, points of a path that are planned as one, and gains that aren't
the tracker's that was asked for.

A plan starts where the robot is. ``poses_before`` follows the route's targets, as the
autonomous maker's plan does (frontend/src/route.ts), and says None where it can't tell: after a
swing, a motion that passes its target, or a function that doesn't say where it goes. Nothing is
said that needs a place that isn't known. The maker shows these warnings on their steps, and
gives the same ones itself where it knows more (where the last run's robot was).
"""

from __future__ import annotations

import math

from vexsim.algorithms.control.trajectory import (
    MERGE,
    MERGE_START,
    Limits,
    State,
    plan_arc,
    plan_path,
)
from vexsim.app.routes import LEMLIB, CheckedRoute, Route, Step, call_away, is_number

SETTLE_S = 0.75  # how long a motion may settle once it's there (vexsim::SettleParams)
LONGEST = 2000.0  # in: further than a route can drive, so a typing slip isn't planned
_WHOLE = 1e9  # s: a plan's states so far apart that it has two, its start and its end

Place = tuple[float | None, float | None, float | None]  # x, y, theta as LemLib has them


def warnings(checked: CheckedRoute) -> list[tuple[str, str]]:
    """A checked route's warnings of this kind: each one's place in the route, and its words."""
    from vexsim.runtime.follow import drive_geometry

    route, copy = checked.route, checked.library
    if checked.robot is None or checked.drive is None:
        return []
    track = drive_geometry(checked.robot)[0]
    found = []
    places = poses_before(route, checked.functions)
    for k, (step, at) in enumerate(zip(route.steps, places, strict=True)):
        if step.motion is None or not step.motion.own:
            continue
        gains = [name for name in ("b_bar", "zeta") if step.option(name) is not None]
        if gains and step.option("ltv") is True and copy.gains_pick_ramsete:
            found.append(
                (
                    f"steps[{k}].ltv",
                    f"{' and '.join(gains)} {'is' if len(gains) == 1 else 'are'} RAMSETE's, so "
                    "RAMSETE tracks this motion in place of LTV: leave out one or the other",
                )
            )
        if step.motion.shape == "path":
            for i, why in merged_points(step.points, at[:2], copy.merges).items():
                found.append((f"steps[{k}].{step.kind}[{i}]", why))
        before = route.steps[k - 1] if k else None
        if not settles(step) or not copy.has(step.motion.params, "settle"):
            continue  # its end is its plan's: a short timeout is meant
        plan = own_plan(step, at, limits(step, checked.drive, track, before))
        if plan is not None and (why := short_timeout(plan.t, step.timeout)):
            found.append((f"steps[{k}].timeout", why))
    return found


def settles(step: Step) -> bool:
    """Whether one of vexsim's own motions settles on its target once its plan is over."""
    return bool(step.option("settle", True)) and not step.option("end_velocity", 0)


def enough_ms(seconds: float) -> int:
    """A timeout that covers a plan of so long, the robot falling behind it and the settling
    after it (ms): the maker's for a new step (frontend/src/route.ts, ``timeoutFor``)."""
    return math.ceil((seconds * 1250 + 750) / 100) * 100


def short_timeout(seconds: float, timeout: int) -> str | None:
    """What's wrong with the ``timeout`` (ms) of a motion that settles after a plan of
    ``seconds``, if it doesn't cover both."""
    if timeout >= (seconds + SETTLE_S) * 1000:
        return None
    if timeout < seconds * 1000:
        what = f"the plan takes {seconds:.2f} s, so this stops the robot before it's there"
    else:
        what = (
            f"the plan takes {seconds:.2f} s, and settling up to {SETTLE_S:g} s more, so the "
            "step can end as a TIMEOUT though the robot got there"
        )
    return f"{what}: {enough_ms(seconds)} ms would do"


def merged_points(points, start=(None, None), merges: bool = True) -> dict[int, str]:
    """The points of a path that aren't planned on their own, by their place in it, and why.
    ``start``: where the robot is then, if that's known. ``merges``: False for a copy of the
    motion library from before points were merged."""

    def apart(a, b) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    found: dict[int, str] = {}
    first, last = 0, len(points) - 1
    out = "so it's left out" if merges else _OLD
    while start[0] is not None and first < last and apart(points[first], start) < MERGE_START:
        gap = apart(points[first], start)
        found[first] = (
            f"{gap:.1f} in from where the robot is then (less than {MERGE_START:g}), {out}"
        )
        first += 1

    def one(k: int, other: int) -> None:  # point k, which goes for its neighbour's sake
        gap = apart(points[k], points[other])
        out = f"so point {other + 1} stands for both" if merges else _OLD
        found[k] = f"{gap:.1f} in from point {other + 1} (less than {MERGE:g}), {out}"

    kept = [first]
    for k in range(first + 1, last):
        if apart(points[k], points[kept[-1]]) < MERGE:
            one(k, kept[-1])
        else:
            kept.append(k)
    while first < last and kept and apart(points[last], points[kept[-1]]) < MERGE:
        one(kept.pop(), last)  # (the path always ends at its last point)
    return dict(sorted(found.items()))


_OLD = (
    "and the project's copy of vexsim's motion library is from before such points were left out: "
    "the robot slows to a crawl there, so take the point out"
)


def limits(step: Step, drive, track: float, before: Step | None = None) -> Limits:
    """What one of vexsim's own motions plans within: the ``drive`` model's limits and its
    options', from the speed the step ``before`` leaves it."""
    entry = before.option("end_velocity", 0) if before is not None else 0
    return Limits(
        drive.max_velocity,
        step.option("max_accel", drive.max_accel),
        step.option("max_lateral_accel", drive.max_lateral_accel),
        track,
        step.option("max_volts", LEMLIB.options["max_volts"].default),
        drive.kS, drive.kV, drive.kA, drive.kT,
        start_velocity=step.option("start_velocity", entry),
        end_velocity=step.option("end_velocity", 0),
        c2=step.option("c2", False),
    )  # fmt: skip


def own_plan(step: Step, at: Place, within: Limits) -> State | None:
    """Where, and when, the plan of one of vexsim's own motions ends (None: that depends on
    where the robot is, which isn't known, or it can't be planned)."""
    speed = step.option("max_velocity", within.max_velocity)
    forwards = step.option("forwards", True)
    x, y, theta = at
    try:
        if step.motion.shape == "arc":  # it takes as long from anywhere
            radius, degrees = abs(step.target[0]), step.target[1]
            if abs(radius * math.radians(degrees)) > LONGEST:
                return None
            heading = math.radians(90 - (theta or 0.0))
            turn = -math.radians(degrees)
            return plan_arc(
                x or 0.0, y or 0.0, heading, radius, turn, forwards, speed, within, _WHOLE
            )[-1]
        if None in at:
            return None
        left_out = merged_points(step.points, (x, y))
        points = [p for k, p in enumerate(step.points) if k not in left_out]
        way = [(x, y), *points]
        if sum(math.dist(a, b) for a, b in zip(way, way[1:], strict=False)) > LONGEST:
            return None
        end = step.option("end_heading")
        end = None if end is None else math.radians(90 - end)
        heading = math.radians(90 - theta)
        return plan_path(x, y, heading, points, forwards, end, speed, within, _WHOLE)[-1]
    except ValueError:  # (a voltage budget that leaves nothing: an error of its own)
        return None


# --- where the robot is before each step ----------------------------------------------------------


def poses_before(route: Route, functions=None) -> list[Place]:
    """Where the robot is before each of ``route``'s steps, by the targets of those before it:
    x, y and theta as LemLib has them, each None where the route doesn't say."""
    at: Place = tuple(route.start)
    places = []
    for step in route.steps:
        places.append(at)
        at = _after(step, at, functions)
    return places


def _bearing(at: Place, to, away: float = 0.0) -> float | None:
    if at[0] is None:
        return None
    dx, dy = to[0] - at[0], to[1] - at[1]
    if math.hypot(dx, dy) < 1e-6:
        return at[2]
    return (math.degrees(math.atan2(dx, dy)) + away) % 360


def _after(step: Step, at: Place, functions) -> Place:
    """Where the robot is after ``step``, which it started ``at``."""
    x, y, theta = at
    if step.motion is None:
        return _after_call(step, at, functions) if step.kind == "call" else _still(step, at)
    away = 0.0 if step.option("forwards", True) else 180.0
    target, shape = step.target, step.motion.shape
    if step.motion.own:
        if shape == "arc":
            return _arc(at, target[0], target[1], away == 0.0)
        end = step.option("end_heading")
        if end is None:  # the way the last stretch goes
            left_out = merged_points(step.points, at[:2])
            way = [at[:2], *(p for k, p in enumerate(step.points) if k not in left_out)]
            end = _bearing((*way[-2], theta), way[-1], away)
        return (*step.points[-1], end)
    passes = step.option("min_speed", 0) or step.option("early_exit", 0)
    if passes or step.motion.swing:  # somewhere short of its target, or round a side
        return (None, None, None)
    if shape == "point" and step.kind == "turn_to_point":
        return (x, y, _bearing(at, target, away))
    if shape == "point":
        return (*target, _bearing(at, target, away))
    return (x, y, target[0]) if shape == "heading" else tuple(target)


def _still(step: Step, at: Place) -> Place:
    return at if step.kind in ("wait", "wait_until", "wait_until_done") else (None, None, None)


def _arc(at: Place, radius: float, degrees: float, forwards: bool = True) -> Place:
    x, y, theta = at
    if x is None or theta is None:
        return (None, None, None if theta is None else theta + degrees)
    way = math.radians(90 - theta + (0 if forwards else 180))  # counter-clockwise from +x
    turn = -math.radians(degrees)
    r = math.copysign(1.0, turn) * radius
    x += r * (math.sin(way + turn) - math.sin(way))
    y -= r * (math.cos(way + turn) - math.cos(way))
    return (x, y, theta + degrees)


def _after_call(step: Step, at: Place, functions) -> Place:
    """After one of the team's functions, as its ``// vexsim:`` comment says."""
    unknown: Place = (None, None, None)
    fn = functions.named(step.function) if functions is not None else None
    hint = fn.hint if fn is not None else None
    if hint is None:
        return unknown
    if hint.motion in ("none", "pause"):
        return at
    given = dict(step.args)
    values = []
    for arg in hint.args:
        if isinstance(arg, str):
            param = fn.param(arg)
            arg = given.get(arg, param.literal() if param is not None else None)
        if not is_number(arg):
            return unknown
        values.append(float(arg))
    x, y, theta = at
    if hint.motion == "drive" and None not in at:
        way = math.radians(theta)
        return (x + math.sin(way) * values[0], y + math.cos(way) * values[0], theta)
    if hint.motion == "turn_by" and theta is not None:
        return (x, y, theta + values[0])
    if hint.motion == "turn_to_heading":
        return (x, y, values[0])
    if hint.motion == "arc":
        return _arc(at, *values[:2])
    if hint.motion in ("point", "turn_to_point"):
        away = call_away(step)
        facing = None if away is None else _bearing(at, values, away)
        return (*(values[:2] if hint.motion == "point" else (x, y)), facing)
    return tuple(values[:3]) if hint.motion == "pose" else unknown
