"""Where each step of a route is planned to end, as its targets' geometry says: the plan the
autonomous maker draws as a route is edited (frontend/src/route.ts, step for step), here for
what has to be written out before a route runs.

FBLib's ``moveRAMSETE`` follows a list of poses, so a route's ``move_ramsete`` step, which
names only the points its path goes through, is written out as that list
(``route_paths``): a smooth path from where the step before is planned to end, setting off
the way the robot is planned to face there. The route's run and its exported routine follow
the same poses, the ones the maker draws.

Poses are LemLib's, as a route's numbers are: x, y (inches) and theta, degrees clockwise from
+y. A path's poses are FBLib's: x, y and the way the path goes there, radians counter-clockwise
from +x.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

from vexsim.algorithms.control.trajectory import path_poses
from vexsim.app.routes import FBLIB, INVALID, Route, Step

Pose = tuple[float, float, float]
NEAR = 1e-6
PATH_SPACING_IN = 0.5  # between a written-out path's poses, as FBLib's own tests space theirs
DEFAULT_TRACK_IN = 12.0  # for a swing's pivot, where no robot says


def wrap360(degrees: float) -> float:
    wrapped = math.fmod(math.fmod(degrees, 360.0) + 360.0, 360.0)
    return 0.0 if abs(wrapped - 360.0) < 1e-9 else wrapped


def shortest(degrees: float) -> float:
    """An angle in (-180, 180]."""
    wrapped = wrap360(degrees)
    return wrapped - 360.0 if wrapped > 180.0 else wrapped


def bearing(here: Sequence[float], to: Sequence[float]) -> float:
    """The direction from ``here`` to ``to`` as LemLib's theta."""
    return wrap360(math.degrees(math.atan2(to[0] - here[0], to[1] - here[1])))


def turn_amount(start: float, end: float, direction: str) -> float:
    """How far a turn from ``start`` to ``end`` goes (clockwise positive), the way it's told
    to: the short way unless it says cw or ccw."""
    delta = wrap360(end - start)
    if direction == "cw":
        return delta
    if direction == "ccw":
        return 0.0 if delta == 0 else delta - 360.0
    return shortest(end - start)


def rotate_about(
    point: Sequence[float], center: Sequence[float], clockwise: float
) -> tuple[float, float]:
    c, s = math.cos(math.radians(clockwise)), math.sin(math.radians(clockwise))
    dx, dy = point[0] - center[0], point[1] - center[1]
    return (center[0] + c * dx + s * dy, center[1] - s * dx + c * dy)


def ahead(theta: float) -> tuple[float, float]:
    return (math.sin(math.radians(theta)), math.cos(math.radians(theta)))


def right_of(theta: float) -> tuple[float, float]:
    return (math.cos(math.radians(theta)), -math.sin(math.radians(theta)))


def _away(at: Pose, x: float, y: float) -> bool:
    return math.hypot(x - at[0], y - at[1]) >= NEAR


def path_of(step: Step, at: Pose, spacing: float = PATH_SPACING_IN) -> list[Pose]:
    """A path step's poses from ``at`` (see the module): FBLib's, x, y and radians."""
    end = step.option("end_heading")
    return path_poses(
        at[0], at[1], math.radians(90.0 - at[2]), step.points,
        None if end is None else math.radians(90.0 - float(end)), spacing,
    )  # fmt: skip


def plan_step(at: Pose, step: Step, functions: Any = None, track: float = DEFAULT_TRACK_IN) -> Pose:
    """Where one step of an FBLib route ends, from ``at``. One the planner can't place (a
    function of the team's that doesn't say how it moves the robot) stays put."""
    here = (at[0], at[1])
    forwards = step.option("forwards", True) is not False
    target = step.target
    shape = step.motion.shape if step.motion is not None else ""
    kind = step.kind
    if kind == INVALID or step.motion is None and kind != "call":
        return at  # a pause, or a step that doesn't read
    if kind == "call":
        return _hinted(at, step, functions)
    if shape == "path":
        poses = path_of(step, at)
        x, y, heading = poses[-1]
        return (x, y, wrap360(90.0 - math.degrees(heading)))
    if shape == "distance":
        travel = target[0] * (1.0 if forwards else -1.0)
        dx, dy = ahead(at[2])
        return (at[0] + dx * travel, at[1] + dy * travel, at[2])
    if shape == "heading" and step.motion.swing:
        side = 1.0 if step.side == "right" else -1.0
        rx, ry = right_of(at[2])
        pivot = (at[0] + side * rx * track / 2, at[1] + side * ry * track / 2)
        turn = turn_amount(at[2], target[0], str(step.option("direction", "shortest")))
        x, y = rotate_about(here, pivot, turn)
        return (x, y, wrap360(at[2] + turn))
    if shape == "heading":
        return (at[0], at[1], wrap360(target[0]))
    if kind == "turn_to_point":
        if not _away(at, target[0], target[1]):
            return at
        offset = float(step.option("offset", 0.0))
        return (at[0], at[1], wrap360(bearing(here, target) + offset))
    if shape == "pose":
        return (target[0], target[1], wrap360(target[2]))
    if shape == "arc_to":
        return _arc_to(at, step, forwards)
    if shape == "point":
        return _to_point(at, target[0], target[1], forwards)
    return at


def _to_point(at: Pose, x: float, y: float, forwards: bool) -> Pose:
    if not _away(at, x, y):
        return (x, y, at[2])
    return (x, y, wrap360(bearing(at, (x, y)) + (0.0 if forwards else 180.0)))


def _arc_to(at: Pose, step: Step, forwards: bool) -> Pose:
    """FBLib's arc: to its point round a circle of its radius through both ends (the shorter
    way; counter-clockwise for a positive radius), ending along the circle."""
    x, y, radius = step.target
    chord = math.hypot(x - at[0], y - at[1])
    if chord < NEAR:
        return at
    if abs(radius) < 1e-3:  # no radius: a straight move
        return _to_point(at, x, y, forwards)
    half = chord / 2
    r = max(abs(radius), half)
    high = math.sqrt(max(r * r - half * half, 0.0))
    side = 1.0 if radius >= 0 else -1.0  # counter-clockwise: the center is left of the way there
    ux, uy = (x - at[0]) / chord, (y - at[1]) / chord
    center = ((at[0] + x) / 2 - side * high * uy, (at[1] + y) / 2 + side * high * ux)
    out = math.degrees(math.atan2(y - center[1], x - center[0]))
    along = out + side * 90.0 + (0.0 if forwards else 180.0)  # counter-clockwise from +x
    return (x, y, wrap360(90.0 - along))


def _hinted(at: Pose, step: Step, functions: Any) -> Pose:
    """A call's motion, as its function's ``// vexsim:`` comment says (it stays put if none
    does, or an argument the comment names has no number)."""
    fn = functions.named(step.function) if functions is not None else None
    hint = fn.hint if fn is not None else None
    if hint is None:
        return at
    given = dict(step.args)
    values: list[float] = []
    for arg in hint.args:
        value: Any = arg
        if isinstance(arg, str):
            value = given.get(arg)
            if value is None:
                param = fn.param(arg)
                enum = functions.enums[param.enum].values if param and param.enum else ()
                value = param.literal(tuple(enum)) if param is not None else None
        if isinstance(value, bool) or not isinstance(value, int | float):
            return at
        values.append(float(value))
    here = (at[0], at[1])
    a, b, c = (*values, 0.0, 0.0, 0.0)[:3]
    if hint.motion == "drive":
        dx, dy = ahead(at[2])
        return (at[0] + dx * a, at[1] + dy * a, at[2])
    if hint.motion == "turn_by":
        return (at[0], at[1], wrap360(at[2] + a))
    if hint.motion == "arc":  # a radius a, turning b degrees clockwise
        side = 1.0 if b >= 0 else -1.0
        rx, ry = right_of(at[2])
        center = (at[0] + side * rx * a, at[1] + side * ry * a)
        x, y = rotate_about(here, center, b)
        return (x, y, wrap360(at[2] + b))
    if hint.motion == "point":
        return (a, b, at[2] if not _away(at, a, b) else bearing(here, (a, b)))
    if hint.motion == "pose":
        return (a, b, wrap360(c))
    return at  # none: it doesn't move the robot


def plan(route: Route, functions: Any = None, track: float = DEFAULT_TRACK_IN) -> list[Pose]:
    """Where each step of an FBLib ``route`` is planned to end."""
    at: Pose = tuple(float(v) for v in route.start)
    ends = []
    for step in route.steps:
        at = plan_step(at, step, functions, track)
        ends.append(at)
    return ends


def route_paths(
    route: Route, functions: Any = None, track: float | None = None
) -> dict[int, list[Pose]]:
    """Each of an FBLib route's path steps (by its place, from 0) written out: the poses its
    library follows (``path_of``), rounded as a run and an export both write them (inches to
    the hundredth, radians to four places, in (-pi, pi])."""
    if route.library != FBLIB.key:
        return {}
    paths: dict[int, list[Pose]] = {}
    at: Pose = tuple(float(v) for v in route.start)
    width = DEFAULT_TRACK_IN if track is None else track
    for k, step in enumerate(route.steps):
        if step.motion is not None and step.motion.shape == "path":
            paths[k] = [
                (round(x, 2) + 0.0, round(y, 2) + 0.0, round(_wrap(theta), 4) + 0.0)
                for x, y, theta in path_of(step, at)
            ]
        at = plan_step(at, step, functions, width)
    return paths


def _wrap(angle: float) -> float:
    wrapped = math.fmod(angle + math.pi, 2 * math.pi)
    if wrapped <= 0:
        wrapped += 2 * math.pi
    return wrapped - math.pi


def pose_words(paths: Mapping[int, Sequence[Pose]], index: int) -> list[str]:
    """A written-out path's numbers as text, x y theta one pose after another: what the
    route's runner reads, and (with an f after each) what an export writes."""
    return [text for pose in paths[index] for text in pose_text(pose)]


def pose_text(pose: Pose) -> tuple[str, str, str]:
    return (f"{pose[0]:.2f}", f"{pose[1]:.2f}", f"{pose[2]:.4f}")
