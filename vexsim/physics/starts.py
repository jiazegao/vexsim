"""What a robot would start on top of, or how far outside the walls: said before a run or a
benchmark, which moves it clear first (physics/arena.py)."""

from __future__ import annotations

import math

import numpy as np

from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.geometry import Polygon
from vexsim.physics.arena import Arena
from vexsim.physics.params import resolve_params
from vexsim.units import in_to_m

WALLS = "the walls"


def start_blocked(
    config: RobotConfig, field: FieldConfig | None, start: tuple[float, float, float]
) -> list[str]:
    """What the robot would start on top of: solid field elements its footprint overlaps
    (each name once, of an element of several parts), and the walls if it sticks out past
    them. The run moves it off them (physics/arena.py)."""
    field = field or FieldConfig()
    x, y, heading = in_to_m(start[0]), in_to_m(start[1]), math.radians(start[2])
    if config.body.shape is not None:
        return _shape_blocked(config, field, (x, y, heading))
    length, width = (in_to_m(v) / 2 for v in config.body.footprint_in)
    c, s = math.cos(heading), math.sin(heading)
    box = [(length, width), (-length, width), (-length, -width), (length, -width)]
    corners = [(x + c * u - s * v, y + s * u + c * v) for u, v in box]
    blocked = []
    room_x, room_y = (in_to_m(v) / 2 for v in field.size_in)
    if any(abs(px) > room_x + 1e-4 or abs(py) > room_y + 1e-4 for px, py in corners):
        blocked.append(WALLS)
    if field.elements:
        for shape in Arena.of(field, resolve_params(config.overrides).field).obstacles:
            if shape.solid and _overlaps(corners, (x, y, heading, length, width), shape):
                blocked.append(shape.name)
    return list(dict.fromkeys(blocked))


def _shape_blocked(
    config: RobotConfig, field: FieldConfig, pose: tuple[float, float, float]
) -> list[str]:
    """``start_blocked`` for a robot with a ``body.shape``: in its own frame, meters."""
    tolerance = 1e-4  # touching isn't overlapping
    outline = config.body.outline.mapped(in_to_m(1.0))
    x, y, heading = pose
    c, s = math.cos(heading), math.sin(heading)
    blocked = []
    room = [in_to_m(v) / 2 for v in field.size_in]
    for axis, sign in ((0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)):
        # how far the robot reaches toward this wall: the wall's direction in its frame
        toward = (sign * c, -sign * s) if axis == 0 else (sign * s, sign * c)
        if sign * (x, y)[axis] + outline.extreme(toward) > room[axis] + tolerance:
            blocked.append(WALLS)
            break
    if field.elements:
        for shape in Arena.of(field, resolve_params(config.overrides).field).obstacles:
            if not shape.solid:
                continue
            dx, dy = shape.center[0] - x, shape.center[1] - y
            center = (c * dx + s * dy, -s * dx + c * dy)
            if shape.circle:
                inside = outline.signed_distance(center)[0] < shape.half[0] - tolerance
            elif shape.polygon:  # its corners in the robot's frame, each moved in a little
                rel = shape.corners() - (x, y)
                local = rel @ np.array([[c, -s], [s, c]])
                middle = local.mean(axis=0)
                away = np.hypot(*(local - middle).T)
                shrunk = middle + (local - middle) * np.maximum(1 - tolerance / away, 0)[:, None]
                inside = outline.overlaps(Polygon.of(shrunk.tolist()))
            else:
                half = (shape.half[0] - tolerance, shape.half[1] - tolerance)
                inside = min(half) > 0 and outline.overlaps(
                    Polygon.rect(center, (2 * half[0], 2 * half[1]), shape.heading - heading)
                )
            if inside:
                blocked.append(shape.name)
    return list(dict.fromkeys(blocked))


def _overlaps(corners, box, shape, tolerance: float = 1e-4) -> bool:
    """Whether a rectangle (its corners, and center, heading, half sizes) overlaps a field
    obstacle by more than ``tolerance`` meters (touching isn't overlapping)."""
    x, y, heading, half_x, half_y = box
    if shape.circle:  # the circle's center, in the box's frame, to the box's nearest point
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = shape.center[0] - x, shape.center[1] - y
        u, v = c * dx + s * dy, -s * dx + c * dy
        nearest = math.hypot(u - max(-half_x, min(half_x, u)), v - max(-half_y, min(half_y, v)))
        return nearest < shape.half[0] - tolerance
    other = [tuple(p) for p in shape.corners()]
    angles = [heading, heading + math.pi / 2]
    if shape.polygon:  # (each of its edges' directions; a rectangle's are its two)
        edges = zip(other, other[1:] + other[:1], strict=True)
        angles += [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in edges]
    else:
        angles += [shape.heading, shape.heading + math.pi / 2]
    for angle in angles:
        axis = (math.cos(angle), math.sin(angle))  # separating axis test
        a = [px * axis[0] + py * axis[1] for px, py in corners]
        b = [px * axis[0] + py * axis[1] for px, py in other]
        if min(max(a), max(b)) - max(min(a), min(b)) <= tolerance:
            return False
    return True
