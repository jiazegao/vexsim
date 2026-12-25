"""Field definition schema: the perimeter, and the game elements on the field.

Elements are fixed obstacles (goals, barriers: rectangles, circles or convex
polygons in plan, each between a bottom and a top above the floor) and movable
game pieces (discs: balls, rings and cylinders by their outer diameter).
Positions are field-frame inches from the center, angles degrees
counter-clockwise from +x (docs/conventions.md).
"""

from __future__ import annotations

import math
from collections import Counter
from collections.abc import Sequence
from typing import Annotated, Literal

from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    FiniteFloat,
    StrictBool,
    StrictInt,
    model_validator,
)

from vexsim.config.issues import ConfigIssue
from vexsim.geometry import polygon_problem, signed_area

PositiveFloat = Annotated[float, Field(gt=0, allow_inf_nan=False)]
Fraction = Annotated[float, Field(ge=0, le=1, allow_inf_nan=False)]
NonNegative = Annotated[float, Field(ge=0, allow_inf_nan=False)]
Vec2 = tuple[FiniteFloat, FiniteFloat]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class ObstacleConfig(_Model):
    """A fixed field element. The robot and pieces can't pass through it unless it's
    low enough to drive over (``solid: false``); a distance sensor sees it unless the
    sensor's beam is above its ``height_in`` or below its ``bottom_in``.

    A real object of several shapes (a goal's tiers, a cup with a pin in it) is several
    obstacles, each a band between its bottom and its top; those the robot code takes away
    or puts back together (``changes``) share a name."""

    type: Literal["obstacle"]
    placement: Literal["element", "piece"] = "element"
    placement_group: str | None = None  # several objects attached to the same support
    wall: Literal["top", "bottom", "left", "right"] | None = None
    name: str | None = None
    shape: Literal["rect", "circle", "polygon"]
    pos_in: Vec2  # center (a polygon's: the point its corners are given from, and turn about)
    size_in: tuple[PositiveFloat, PositiveFloat] | None = None  # rect: length (x) by width (y)
    diameter_in: PositiveFloat | None = None  # circle
    # polygon: its corners, in order either way round, from pos_in before heading_deg turns
    # them; the shape they make must be convex
    points_in: tuple[Vec2, ...] | None = None
    heading_deg: FiniteFloat = 0.0  # rect: rotation of its length axis; polygon: of its corners
    height_in: PositiveFloat | None = None  # top above the floor; omitted = taller than sensors
    # where it starts above the floor (0: on it): a beam lower than this passes under it, as
    # under a loader's tube or a pin standing on a goal
    bottom_in: NonNegative = 0.0
    solid: StrictBool = True  # false: robots and pieces pass over it (a low base, a line)
    color: str | None = None  # for the viewer, e.g. "#808080"
    # As the sensors see it (phase 25.6): a distance sensor sees it only this close (a low
    # cup is lost at range); whether it's there at the start; and whether the robot code
    # may take it away or put it back (vexsim::set_element, by its name).
    seen_within_in: PositiveFloat | None = None
    present: StrictBool = True
    changes: StrictBool = False
    # Scripted sensor targets. Interpolate from pos_in at simulation time zero.
    trajectory: tuple[tuple[PositiveFloat, FiniteFloat, FiniteFloat], ...] = ()
    # How strongly it returns a distance sensor's light, against a field wall's (phase 25.7:
    # the object size the sensor reports)
    reflectivity: PositiveFloat = 1.0

    @model_validator(mode="after")
    def _shape_size(self) -> ObstacleConfig:
        if self.shape == "rect" and self.size_in is None:
            raise ValueError("a rect obstacle needs size_in: [length, width]")
        if self.shape == "circle" and self.diameter_in is None:
            raise ValueError("a circle obstacle needs diameter_in")
        if self.shape == "polygon":
            problem = convex_problem(self.points_in)
            if problem:
                raise ValueError(f"a polygon obstacle's points_in: {problem}")
        if self.height_in is not None and self.bottom_in >= self.height_in:
            raise ValueError("an obstacle's bottom_in must be below its height_in (its top)")
        if self.trajectory:
            if self.solid:
                raise ValueError("a scripted obstacle needs solid: false")
            if any(
                b[0] <= a[0] for a, b in zip(self.trajectory, self.trajectory[1:], strict=False)
            ):
                raise ValueError("trajectory times must increase strictly")
        if not self.present and not self.changes:
            raise ValueError("an obstacle that isn't there at the start needs changes: true")
        if self.changes and not self.name:
            raise ValueError("an obstacle the robot code changes needs a name")
        return self

    @property
    def radius_in(self) -> float:
        """Radius of the circle about ``pos_in`` that contains it."""
        if self.shape == "circle":
            return self.diameter_in / 2
        if self.shape == "polygon":
            return max(math.hypot(x, y) for x, y in self.points_in)
        return math.hypot(*self.size_in) / 2

    def corners_in(self) -> list[tuple[float, float]]:
        """A rect's or a polygon's corners on the field (inches), counter-clockwise."""
        h = math.radians(self.heading_deg)
        c, s = math.cos(h), math.sin(h)
        if self.shape == "polygon":
            local = list(self.points_in)
            if signed_area(local) < 0:
                local.reverse()
        else:
            hx, hy = self.size_in[0] / 2, self.size_in[1] / 2
            local = [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
        x, y = self.pos_in
        return [(x + c * u - s * v, y + s * u + c * v) for u, v in local]


def convex_problem(points: Sequence[Sequence[float]] | None) -> str | None:
    """Why ``points`` aren't a convex polygon's corners in order (either way round), or None
    if they are."""
    if points is None or len(points) < 3:
        return "at least three corners are needed, [[x, y], ...]"
    problem = polygon_problem(points)
    if problem:
        return problem
    size = max(abs(v) for p in points for v in p)
    sign = math.copysign(1.0, signed_area(points))
    n = len(points)
    for k in range(n):
        (ax, ay), (bx, by), (cx, cy) = points[k - 1], points[k], points[(k + 1) % n]
        if ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) * sign < -1e-9 * size * size:
            return f"it isn't convex: it turns inward at point {k}"
    return None


class PieceConfig(_Model):
    """A movable game piece, modeled as a disc that slides on the tiles."""

    type: Literal["piece"]
    name: str | None = None
    pos_in: Vec2
    diameter_in: PositiveFloat
    mass_kg: PositiveFloat
    friction: NonNegative = 0.4  # ground friction coefficient (sliding plastic on foam)
    restitution: Fraction = 0.3  # bounce off walls, obstacles, robots and other pieces
    color: str | None = None


class AutonomousLine(_Model):
    """Nonphysical field divider through pos_in, directed along heading_deg."""

    type: Literal["autonomous_line"]
    name: str | None = None
    pos_in: Vec2
    heading_deg: FiniteFloat = 90.0
    role: Literal["divider", "midfield", "load_zone"] = "divider"
    length_in: PositiveFloat | None = None
    width_in: PositiveFloat | None = None
    color: str | None = None


ElementConfig = Annotated[
    ObstacleConfig | PieceConfig | AutonomousLine, Field(discriminator="type")
]
ELEMENT_TYPES = ("obstacle", "piece", "autonomous_line")


class PushesConfig(_Model):
    """Other robots shoving yours (phase 25.10): ``count`` times, at random moments between
    ``after_s`` and ``after_s + within_s`` into the run, it moves ``distance_in`` sideways, to
    its left or right, at once, and keeps going: nothing on board feels it but the sensors.
    Walls, obstacles and pinned pieces stop it on its way."""

    count: Annotated[StrictInt, Field(ge=1, le=100)]
    distance_in: PositiveFloat = 4.0
    after_s: NonNegative = 3.0
    within_s: PositiveFloat = 12.0


class FieldConfig(_Model):
    version: Literal[1] = 1
    name: str = "V5RC field (empty)"
    # Inside-wall dimensions. 144 in is the nominal 6x6 tile grid; real fields
    # measure slightly less between the walls, so measure yours for wall resets.
    size_in: tuple[PositiveFloat, PositiveFloat] = (144.0, 144.0)
    placement_tolerance_in: NonNegative = 0.0  # default radius for benchmark offsets
    gps_strip: StrictBool | None = None  # auto follows Skills mode, absent elsewhere
    elements: tuple[ElementConfig, ...] = ()
    pushes: PushesConfig | None = None  # other robots shoving yours (phase 25.10)

    def has_strip(self, mode: str | None = None) -> bool:
        """Whether its walls carry the code strip a GPS reads: as ``gps_strip`` says, or where it
        doesn't, in Skills only, whose rules ask for one."""
        return mode == "skills" if self.gps_strip is None else self.gps_strip

    @property
    def obstacles(self) -> list[ObstacleConfig]:
        return [e for e in self.elements if e.type == "obstacle"]

    @property
    def pieces(self) -> list[PieceConfig]:
        return [e for e in self.elements if e.type == "piece"]


FIELD_MODELS: tuple[type[BaseModel], ...] = (
    FieldConfig,
    ObstacleConfig,
    PieceConfig,
    AutonomousLine,
    PushesConfig,
)


def check_field(cfg: FieldConfig) -> list[ConfigIssue]:
    """Elements must be inside the walls; pieces shouldn't start inside anything; a name the
    robot code changes obstacles by is theirs alone, and they start alike."""
    issues = []
    half_x, half_y = cfg.size_in[0] / 2, cfg.size_in[1] / 2
    for i, element in enumerate(cfg.elements):
        x, y = element.pos_in
        if abs(x) >= half_x or abs(y) >= half_y:
            issues.append(
                ConfigIssue(
                    "error", f"elements[{i}].pos_in", f"({x:g}, {y:g}) is outside the walls"
                )
            )
        if element.type == "obstacle":
            for j, (_, x, y) in enumerate(element.trajectory):
                if abs(x) >= half_x or abs(y) >= half_y:
                    issues.append(
                        ConfigIssue(
                            "error",
                            f"elements[{i}].trajectory[{j}]",
                            f"({x:g}, {y:g}) is outside the walls",
                        )
                    )
    issues += _changing_names(cfg)
    pieces = [(i, e) for i, e in enumerate(cfg.elements) if e.type == "piece"]
    for i, piece in pieces:
        x, y = piece.pos_in
        r = piece.diameter_in / 2
        if abs(x) + r > half_x or abs(y) + r > half_y:
            issues.append(
                ConfigIssue("warning", f"elements[{i}].pos_in", "the piece overlaps a wall")
            )
        for j, other in enumerate(cfg.elements):
            if j == i or (other.type == "piece" and j < i):
                continue
            if other.type == "piece":
                gap = math.dist((x, y), other.pos_in) - other.diameter_in / 2
            elif other.type == "autonomous_line" or not other.solid:
                continue  # a piece may sit on a low element
            else:
                gap = _distance_to(other, (x, y))
            if gap < r - 1e-9:
                what = "piece" if other.type == "piece" else "obstacle"
                issues.append(
                    ConfigIssue(
                        "warning",
                        f"elements[{i}].pos_in",
                        f"the piece starts overlapping {what} elements[{j}]",
                    )
                )
    return issues


def _changing_names(cfg: FieldConfig) -> list[ConfigIssue]:
    """vexsim::set_element changes every obstacle of a name together (a cup and the pin in it,
    say), and the app draws the field so: a name it changes is shared by no obstacle that
    stays, and its obstacles start alike (all there at the start, or all away), so that
    they're always all on the field or all off it. An unnamed obstacle is "obstacle <n>", its
    place among the obstacles, as the physics names it (physics/arena.py)."""
    obstacles = [(i, e) for i, e in enumerate(cfg.elements) if e.type == "obstacle"]
    named = [(i, e, e.name or f"obstacle {n}") for n, (i, e) in enumerate(obstacles)]
    fixed = Counter(name for _, e, name in named if not e.changes)
    first: dict[str, ObstacleConfig] = {}
    issues = []
    for i, element, name in named:
        if not element.changes:
            continue
        if fixed[name]:
            issues.append(
                ConfigIssue(
                    "error",
                    f"elements[{i}].name",
                    f"another obstacle is called {name!r} too, which the robot code doesn't "
                    "change: the obstacles of a name it changes (changes: true) all change",
                )
            )
            continue
        like = first.setdefault(name, element)
        if element.present != like.present:
            start = "away at the start" if element.present else "there at the start"
            issues.append(
                ConfigIssue(
                    "error",
                    f"elements[{i}].present",
                    f"another obstacle called {name!r} is {start}: the obstacles of a name the "
                    "robot code changes leave and come back together, so they start alike",
                )
            )
    return issues


def _distance_to(obstacle: ObstacleConfig, point: tuple[float, float]) -> float:
    """Distance (inches) from a point to an obstacle's edge; negative inside."""
    dx, dy = point[0] - obstacle.pos_in[0], point[1] - obstacle.pos_in[1]
    if obstacle.shape == "circle":
        return math.hypot(dx, dy) - obstacle.diameter_in / 2
    if obstacle.shape == "polygon":
        return polygon_distance(obstacle.corners_in(), point)
    h = math.radians(obstacle.heading_deg)
    along = abs(dx * math.cos(h) + dy * math.sin(h)) - obstacle.size_in[0] / 2
    across = abs(-dx * math.sin(h) + dy * math.cos(h)) - obstacle.size_in[1] / 2
    if along <= 0 and across <= 0:
        return max(along, across)
    return math.hypot(max(along, 0.0), max(across, 0.0))


def polygon_distance(corners: Sequence[Sequence[float]], point: Sequence[float]) -> float:
    """Distance from a point to a convex polygon's edge (its corners counter-clockwise);
    negative inside."""
    x, y = point
    inside, nearest = -math.inf, math.inf
    n = len(corners)
    for k in range(n):
        (ax, ay), (bx, by) = corners[k], corners[(k + 1) % n]
        ex, ey = bx - ax, by - ay
        length = math.hypot(ex, ey)
        inside = max(inside, ((x - ax) * ey - (y - ay) * ex) / length)  # past this edge's line
        t = min(max(((x - ax) * ex + (y - ay) * ey) / (length * length), 0.0), 1.0)
        nearest = min(nearest, math.hypot(x - ax - t * ex, y - ay - t * ey))
    return inside if inside <= 0 else nearest
