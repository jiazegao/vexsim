"""Game elements: fixed obstacles and movable pieces, and everything they collide with.

Obstacles are fixed rectangles, circles and convex polygons (goals, barriers),
each a band between its bottom and its top above the floor. The robot's
footprint collides with them in plan, as with the walls (field.py): a contact is
a footprint corner inside an obstacle, an obstacle corner inside the footprint,
or the point of the footprint nearest a circle, and the same impulses resolve
them (``field.wall_restitution`` and ``field.wall_friction``). A robot with a
``body.shape`` collides by its outside edge (vexsim.geometry): its corners and
the deepest point of each round piece of its edge, obstacle corners inside it,
and the nearest point of each piece of its edge that a circle reaches, so a
goal or a piece in a notch touches both sides. An obstacle inside another in
plan (a goal's upper tiers, inside its base) touches nothing the other doesn't
first, so only the outer one is checked.

A corner inside an obstacle goes back out by its nearest side. Of one thinner than
two steps' travel (``THIN_M``) that may be the far side, or the corner may be right
through it. Those remember where the robot was the step before, and a corner goes
back out by the side it came in by (``_Thin``), before the walls are looked at: the
robot may have reached the one behind. A side that lies along a wall is no way out.

Corners and nearest sides are right for all but a few meetings, corner against corner
mostly. So a step ends with the robot no more than ``DEEP_M`` in anything solid: where
the contacts leave it deeper, they're found again from its convex parts, each of which
goes back out the way it was clear of the obstacle a step before (``_again``). A robot
that starts on top of something is set down beside it (``_set_down``), and one that's
shoved goes there in small steps, so what's in the way stops it (``shove``).

Distance sensors see the obstacles their beam's height passes through. Those
are kept for each height a beam has, until the field changes, with the circle
around each, so that a ray is only tested against the few whose circle it meets.

Pieces are discs (balls, rings, cylinders by their outer diameter) that slide
on the tiles. Each physics step, after the robot moves:

1. Ground friction slows each piece (Coulomb, ``friction * g``) and it moves.
2. Contacts are found: piece-wall, piece-obstacle, piece-piece, robot-piece.
3. Sequential impulses settle them, with the piece's restitution and the
   field's wall friction. A piece pinned against a wall or an obstacle counts as
   fixed while the robot pushes it into that, so the robot stalls there.
4. Nothing may overlap: pieces move out of the robot, then out of walls,
   obstacles and each other; whatever still overlaps the robot pushes it back.

Pieces don't spin, and they all lie flat on the tiles: robots can't drive over
them or pick them up.
"""

from __future__ import annotations

import math
from bisect import bisect_left
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from vexsim.config.field import FieldConfig, ObstacleConfig
from vexsim.geometry import Circle, signed_area
from vexsim.physics.field import (
    BOUNCE_SPEED_M_S,
    ITERATIONS,
    UNHINDERED_M,
    FieldSpec,
    WallContact,
    Walls,
    robot_impulses,
)
from vexsim.units import in_to_m, m_to_in

if TYPE_CHECKING:
    from vexsim.physics.robot import Robot

G = 9.81
PINNED = -0.5  # a fixed contact opposing the robot's push this much (cosine) pins a piece
ROOM_SLACK_M = 1e-9  # taken off a robot's room, so rounding can't skip a check that'd find one
# An obstacle this thick or thicker is never crossed to its middle in a step: that takes a
# corner moving at 250 in/s, twice what the fastest drives do
THIN_M = in_to_m(0.5)
# The most of an overlap that a step's contacts may leave: more, and they went the wrong way
DEEP_M = in_to_m(0.05)
SHOVE_STEP_M = in_to_m(0.1)  # a shove is taken this far at a time, as driving would
EVEN_M = in_to_m(0.01)  # ways off an obstacle are as short as each other within this
LIFTED_M = in_to_m(0.5)  # contacts that move a robot this far in a step took it off something


@dataclass
class Shape:
    """A fixed rectangle (``half`` = half length, half width), circle (``half`` = (r, r)) or
    convex polygon (``points``: its corners counter-clockwise, about ``center`` before
    ``heading`` turns them; ``half`` = (r, r), r its circle's)."""

    circle: bool
    center: np.ndarray  # field frame, m
    heading: float  # rad
    half: tuple[float, float]
    name: str = ""
    color: str | None = None
    height: float | None = None  # m above the floor; None = taller than any sensor
    solid: bool = True  # False: robots and pieces pass over it; only sensors see it
    seen_within: float | None = None  # m: distance sensors see it only this close
    reflectivity: float = 1.0  # against a field wall's (a distance sensor's object size)
    bottom: float = 0.0  # m above the floor: a beam below it passes under
    points: np.ndarray | None = None  # a polygon's corners (m, (n, 2)); None for the others

    trajectory: tuple[tuple[float, float, float], ...] = ()  # (s, m, m), including start

    def __post_init__(self) -> None:
        self._polygon_geometry()

    def _polygon_geometry(self) -> None:
        if self.points is not None:
            c, s = math.cos(self.heading), math.sin(self.heading)
            corners = self.center + self.points @ np.array([[c, s], [-s, c]])
            edges = np.roll(corners, -1, axis=0) - corners
            lengths = np.hypot(edges[:, 0], edges[:, 1])
            self._normals = np.column_stack((edges[:, 1], -edges[:, 0])) / lengths[:, None]
            self._offsets = np.einsum("ij,ij->i", self._normals, corners)  # n . p on each edge
            self._corners, self._edges = corners, edges

    def move_to_time(self, t: float) -> bool:
        """Interpolate a scripted target from its original waypoints, even while hidden."""
        path = self.trajectory
        if not path:
            return False
        i = min(bisect_left(path, (t,)), len(path) - 1)
        a, x, y = path[max(i - 1, 0)]
        b, u, v = path[i]
        fraction = min(1.0, (t - a) / (b - a)) if i else 0
        px, py = x + fraction * (u - x), y + fraction * (v - y)
        if px == self.center[0] and py == self.center[1]:
            return False
        self.center[:] = px, py
        self._polygon_geometry()
        return True

    @property
    def polygon(self) -> bool:
        return self.points is not None

    @property
    def radius(self) -> float:
        """Radius of the circle that contains it."""
        return self.half[0] if self.circle or self.polygon else math.hypot(*self.half)

    def seen_at(self, height: float | None) -> bool:
        """Whether a beam ``height`` m above the floor meets it (None: a beam of no known
        height meets everything)."""
        if height is None:
            return True
        return self.bottom <= height and (self.height is None or self.height > height)

    def sides(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """A rectangle's or a polygon's sides, counter-clockwise: the corner each starts at, its
        outward normal n, and n . p for a point p on it."""
        if self.points is not None:
            return self._corners, self._normals, self._offsets
        corners = self.corners()
        c, s = math.cos(self.heading), math.sin(self.heading)
        normals = np.array([[-s, c], [-c, -s], [s, -c], [c, s]])  # (in corners()'s order)
        return corners, normals, np.einsum("ij,ij->i", normals, corners)

    @property
    def thickness(self) -> float:
        """Where it's thinnest, in plan."""
        if self.circle:
            return 2 * self.half[0]
        corners, normals, offsets = self.sides()
        return float((offsets - (corners @ normals.T).min(axis=0)).min())

    def corners(self) -> np.ndarray:
        if self.points is not None:
            return self._corners
        c, s = math.cos(self.heading), math.sin(self.heading)
        hx, hy = self.half
        local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
        return self.center + local @ np.array([[c, s], [-s, c]])

    def covers(self, other: Shape) -> bool:
        """Whether ``other`` lies inside this shape in plan (so whatever reaches it reaches
        this one first)."""
        if math.dist(self.center, other.center) - other.radius > self.radius:
            return False  # (their circles don't meet)
        if other.circle:
            return self.signed_distance(other.center)[0] <= -other.half[0]
        corners = other.corners()
        if self.polygon:
            return bool((corners @ self._normals.T - self._offsets).max() <= 0.0)
        return all(self.signed_distance(p)[0] <= 0.0 for p in corners)

    def signed_distance(self, p: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        """(distance, outward normal, nearest boundary point) for a point; negative inside."""
        if self.polygon:
            return self._polygon_distance(p)
        if self.circle:
            d = p - self.center
            length = math.hypot(d[0], d[1])
            normal = d / length if length > 1e-12 else np.array([1.0, 0.0])
            return length - self.half[0], normal, self.center + normal * self.half[0]
        c, s = math.cos(self.heading), math.sin(self.heading)
        dx, dy = p[0] - self.center[0], p[1] - self.center[1]
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        hx, hy = self.half
        if abs(lx) <= hx and abs(ly) <= hy:  # inside: the nearest face
            if hx - abs(lx) < hy - abs(ly):
                nl, distance = (math.copysign(1.0, lx), 0.0), abs(lx) - hx
                qx, qy = math.copysign(hx, lx), ly
            else:
                nl, distance = (0.0, math.copysign(1.0, ly)), abs(ly) - hy
                qx, qy = lx, math.copysign(hy, ly)
        else:
            qx, qy = min(max(lx, -hx), hx), min(max(ly, -hy), hy)
            ex, ey = lx - qx, ly - qy
            distance = math.hypot(ex, ey)
            nl = (ex / distance, ey / distance)
        normal = np.array([c * nl[0] - s * nl[1], s * nl[0] + c * nl[1]])
        point = self.center + np.array([c * qx - s * qy, s * qx + c * qy])
        return distance, normal, point

    def _polygon_distance(self, p: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        past = self._normals @ p - self._offsets  # how far past each edge's line
        k = int(np.argmax(past))
        if past[k] <= 0.0:  # inside: the nearest edge
            return float(past[k]), self._normals[k].copy(), p - self._normals[k] * past[k]
        corners, edges = self._corners, self._edges
        t = np.einsum("ij,ij->i", p - corners, edges) / np.einsum("ij,ij->i", edges, edges)
        nearest = corners + edges * np.clip(t, 0.0, 1.0)[:, None]
        gaps = np.hypot(p[0] - nearest[:, 0], p[1] - nearest[:, 1])
        j = int(np.argmin(gaps))
        normal = (p - nearest[j]) / gaps[j] if gaps[j] > 1e-12 else self._normals[j]
        return float(gaps[j]), normal, nearest[j]

    def ray(self, origin: np.ndarray, direction: np.ndarray) -> float | None:
        """Distance along a unit ray to where it enters the shape, if it does."""
        if self.polygon:
            inside = self._offsets - self._normals @ origin  # >= 0: on the inner side of an edge
            facing = self._normals @ direction
            parallel = np.abs(facing) < 1e-12
            if (parallel & (inside < 0)).any():
                return None
            with np.errstate(divide="ignore", invalid="ignore"):
                t = inside / facing
            entering, leaving = ~parallel & (facing < 0), ~parallel & (facing > 0)
            near = float(t[entering].max()) if entering.any() else -math.inf
            far = float(t[leaving].min()) if leaving.any() else math.inf
            if near > far or far < 0:
                return None
            return max(near, 0.0)
        if self.circle:
            d = origin - self.center
            b = d @ direction
            disc = b * b - (d @ d - self.half[0] ** 2)
            if disc < 0:
                return None
            t = -b - math.sqrt(disc)
            return t if t >= 0 else None
        c, s = math.cos(self.heading), math.sin(self.heading)
        rot = np.array([[c, s], [-s, c]])
        o, d = rot @ (origin - self.center), rot @ direction
        near, far = -math.inf, math.inf
        for axis in (0, 1):
            h = self.half[axis]
            if abs(d[axis]) < 1e-12:
                if abs(o[axis]) > h:
                    return None
                continue
            t1, t2 = (-h - o[axis]) / d[axis], (h - o[axis]) / d[axis]
            near, far = max(near, min(t1, t2)), min(far, max(t1, t2))
        if near > far or far < 0:
            return None
        return max(near, 0.0)


@dataclass
class Pieces:
    """Every movable piece's state, as arrays (field frame, SI)."""

    position: np.ndarray  # (n, 2)
    velocity: np.ndarray  # (n, 2)
    radius: np.ndarray
    mass: np.ndarray
    friction: np.ndarray
    restitution: np.ndarray
    names: list[str]
    colors: list[str | None]

    def __len__(self) -> int:
        return len(self.radius)


@dataclass
class _Contact:
    """One contact for the impulse solver. ``a`` is a piece; ``b`` is a piece, the robot
    (-1) or something fixed (None). ``normal`` pushes ``a`` away from ``b``."""

    a: int
    b: int | None
    normal: np.ndarray
    depth: float
    point: np.ndarray
    target: float = 0.0
    impulse: float = 0.0
    friction: float = 0.0
    inv_mass: float = 0.0  # of a, as this contact sees it (0 when pinned)
    robot: Robot | None = None  # when b is a robot


@dataclass
class _Seen:
    """The obstacles a distance sensor's beam meets at one height (at every height, for a
    beam of no known height), in the field's order, and the circle around each: a ray that
    misses a circle, or meets it beyond the wall, can't see what's in it."""

    shapes: list[Shape]
    centers: np.ndarray  # (n, 2), m
    radii: np.ndarray  # (n,), m, a little over each circle's

    @classmethod
    def of(cls, shapes: list[Shape]) -> _Seen:
        centers = np.array([s.center for s in shapes], dtype=float).reshape(-1, 2)
        radii = np.array([s.radius for s in shapes], dtype=float) * (1 + 1e-9) + 1e-9
        return cls(shapes, centers, radii)


class _Thin:
    """A solid rectangle or polygon thinner than ``THIN_M``: by which side a point of the robot
    that got into it, or right through it, goes back out."""

    def __init__(self, shape: Shape, half_size: tuple[float, float]):
        self.shape = shape
        self.half = shape.thickness / 2
        corners, self.normals, self.offsets = shape.sides()
        self.opposite = (self.normals @ self.normals.T < 0.0).tolist()  # sides facing away
        closed = np.zeros(len(corners), dtype=bool)  # no way out: they lie along a wall
        ends = np.stack((corners, np.roll(corners, -1, axis=0)))
        for axis in (0, 1):
            for sign in (1.0, -1.0):
                gap = half_size[axis] - (sign * ends[..., axis]).min(axis=0)
                closed |= (gap < THIN_M) & (sign * self.normals[:, axis] > 0.7)
        self.open = [k for k in range(len(corners)) if closed.all() or not closed[k]]

    def past(self, points: np.ndarray) -> np.ndarray:
        """How far each point is past each side's line, outward: (points, sides)."""
        return points @ self.normals.T - self.offsets

    def way_out(self, now: list[float], before: list[float] | None) -> int | None:
        """The side a point goes back out by, or None if it's neither in it nor right through.
        ``now``: how far it's past each side; ``before``: how far it was once the last step was
        settled (None: it wasn't in the field then)."""

        def nearest(past: list[float]) -> int:
            return max(self.open, key=lambda k: past[k])

        inside = max(now) < 0.0
        came = left = None  # the sides it came in by, and went out by again, in this step
        if before is not None:
            enters, leaves, beside = (-math.inf, 0), (math.inf, 0), False
            for k, (is_, was) in enumerate(zip(now, before, strict=True)):
                if is_ == was:
                    beside |= was > 0.0
                    continue
                when = was / (was - is_)  # when it was on that side's line: 0 before, 1 now
                if is_ < was:
                    enters = max(enters, (when, k))
                else:
                    leaves = min(leaves, (when, k))
            if max(before) <= 0.0:  # in it, or up against it
                came = nearest(before)
            elif not beside and 0.0 <= leaves[0] and enters[0] <= min(leaves[0], 1.0):
                came = enters[1]
                if came not in self.open:  # out from between it and the wall
                    came = nearest(now)
            if came is not None and not inside and leaves[0] <= 1.0:
                left = leaves[1]
        if inside:
            by = max(range(len(now)), key=now.__getitem__)
            if by in self.open and (came is None or not self.opposite[came][by]):
                return by
            return nearest(now) if came is None else came
        if left is not None and (left not in self.open or self.opposite[came][left]):
            return came  # right through
        return None


@dataclass
class _Convex:
    """A convex polygon on the field, or a circle (its center, and how far ``round`` it)."""

    points: np.ndarray  # (n, 2), m
    normals: np.ndarray  # its sides', outward; a circle has none
    round: float = 0.0

    @classmethod
    def of(cls, shape: Shape) -> _Convex:
        if shape.circle:
            return cls(shape.center[None], np.zeros((0, 2)), shape.half[0])
        return cls(*shape.sides()[:2])

    def gaps(self, other: _Convex, ways: np.ndarray) -> np.ndarray:
        """How far apart they are along each of ``ways`` (unit vectors from this one to the
        other), negative where they overlap: moved that much, they're apart."""
        ahead = (ways @ other.points.T).min(axis=1) - (ways @ self.points.T).max(axis=1)
        return ahead - self.round - other.round

    def ways(self, other: _Convex) -> np.ndarray:
        """The directions that can part them: square to a side of either, this one's first,
        and with a circle, from corner to corner."""
        ways = [self.normals, -other.normals]
        if self.round or other.round:
            between = (other.points[None] - self.points[:, None]).reshape(-1, 2)
            length = np.hypot(between[:, 0], between[:, 1])
            ways.append(between[length > 0] / length[length > 0, None])
        return np.concatenate(ways)

    def shared(self, other: _Convex, way: np.ndarray) -> np.ndarray:
        """The middle of what they share, where they're pushed apart along ``way``."""
        if other.round:
            return other.points[0] - way * other.round
        if self.round:
            return self.points[0] + way * self.round
        corners = list(self.points)
        for start, normal in zip(other.points, other.normals, strict=True):
            past = [float(normal @ (p - start)) for p in corners]
            kept = []
            for k, p in enumerate(corners):
                if past[k - 1] * past[k] < 0:
                    before = corners[k - 1]
                    kept.append(before + (p - before) * past[k - 1] / (past[k - 1] - past[k]))
                if past[k] <= 0:
                    kept.append(p)
            corners = kept
        return np.mean(corners, axis=0) if corners else other.points[(other.points @ way).argmin()]


class _Parts:
    """The convex parts a robot is made of in plan (a footprint is one), about its CG."""

    def __init__(self, robot: Robot):
        polygons, circles = [robot.footprint_corners], []
        if robot.outline is not None:
            parts = robot.outline.parts
            circles = [p for p in parts if isinstance(p, Circle)]
            polygons = [c for p in parts if not isinstance(p, Circle) for c in p.convex_parts()]
        self.parts = [_convex_polygon(p) for p in polygons]
        for c in circles:
            self.parts.append(_Convex(np.array([c.center]), np.zeros((0, 2)), c.radius))
        self.middles = np.array([p.points.mean(axis=0) for p in self.parts])
        self.reaches = np.array(
            [
                float(np.hypot(*(p.points - m).T).max()) + p.round
                for p, m in zip(self.parts, self.middles, strict=True)
            ]
        )

    def at(self, x: float, y: float, heading: float) -> tuple[list[_Convex], np.ndarray]:
        """The parts, and the middle of each, with the CG at (x, y)."""
        rotate, cg = _rotation(heading), np.array([x, y])
        moved = [_Convex(cg + p.points @ rotate, p.normals @ rotate, p.round) for p in self.parts]
        return moved, cg + self.middles @ rotate


class Arena:
    """The field the robot drives in: perimeter walls, obstacles and pieces.

    Robots resolve their own contacts with walls and obstacles every step
    (``resolve``); pieces are a physics system of their own (``step``) that
    runs after the robots.
    """

    def __init__(
        self,
        walls: Walls,
        obstacles: list[Shape] | None = None,
        pieces: Pieces | None = None,
    ):
        self.walls = walls
        self.spec: FieldSpec = walls.spec
        self.obstacles = obstacles or []
        self._clock = 0.0
        self._scripted: list[Shape] = []
        # by name, every part of an element the robot code may take away or put back
        self.changeable: dict[str, list[Shape]] = {}
        self.pieces = pieces or _no_pieces()
        self.robots: list[Robot] = []
        self.piece_contacts: list[tuple[np.ndarray, int]] = []  # (point, piece) this step
        # each robot's room at its last check that found no obstacle in reach: where its CG
        # was, and how far it can move before one could be (see _robot_obstacles)
        self._room: dict[Robot, tuple[float, float, float]] = {}
        # the same for one among obstacles, touching none: where it was and its heading, and how
        # far any of it can move; and for one touching some, before it could be too deep in one
        self._clear: dict[Robot, tuple[float, float, float, float]] = {}
        self._sound: dict[Robot, tuple[float, float, float, float]] = {}
        self._parts: dict[Robot, _Parts] = {}
        self.say: Callable[[str], None] = lambda text: None  # tells the run's console
        self._changed()

    @classmethod
    def of(cls, field: FieldConfig, spec: FieldSpec | None = None) -> Arena:
        shapes = [_shape(o, o.name or f"obstacle {i}") for i, o in enumerate(field.obstacles)]
        obstacles = [s for s, o in zip(shapes, field.obstacles, strict=True) if o.present]
        cfgs = field.pieces
        positions = [[in_to_m(p.pos_in[0]), in_to_m(p.pos_in[1])] for p in cfgs]
        pieces = Pieces(
            position=np.array(positions, dtype=float).reshape(-1, 2),
            velocity=np.zeros((len(cfgs), 2)),
            radius=np.array([in_to_m(p.diameter_in) / 2 for p in cfgs]),
            mass=np.array([p.mass_kg for p in cfgs]),
            friction=np.array([p.friction for p in cfgs]),
            restitution=np.array([p.restitution for p in cfgs]),
            names=[p.name or f"piece {i}" for i, p in enumerate(cfgs)],
            colors=[p.color for p in cfgs],
        )
        arena = cls(Walls.of(field, spec), obstacles, pieces)
        arena._scripted = [s for s in shapes if s.trajectory]
        for shape, o in zip(shapes, field.obstacles, strict=True):
            if o.changes:
                arena.changeable.setdefault(shape.name, []).append(shape)
        return arena

    def set_present(self, name: str, present: bool) -> bool:
        """Put an element the field lets change (``changes: true``) on the field or take it
        off, every part of that name (the robot code's vexsim::set_element); whether that
        changed anything."""
        parts = self.changeable.get(name)
        if not parts or self.on_field(name) == present:
            return False
        if present:
            on = {id(o) for o in self.obstacles}
            self.obstacles += [part for part in parts if id(part) not in on]
        else:
            gone = {id(part) for part in parts}
            self.obstacles = [o for o in self.obstacles if id(o) not in gone]
        self._changed(solid=any(part.solid for part in parts))
        return True

    def on_field(self, name: str) -> bool:
        """Whether an element the robot code can change is on the field now (all its parts)."""
        on = {id(o) for o in self.obstacles}
        return all(id(part) in on for part in self.changeable.get(name, ()))

    def off_field(self) -> list[str]:
        """The names of the elements the robot code can change that are off the field now."""
        on = {id(o) for o in self.obstacles}  # (once: the frames ask, of a field of hundreds)
        return [n for n, parts in self.changeable.items() if not all(id(p) in on for p in parts)]

    def _changed(self, solid: bool = True) -> None:
        """The obstacles on the field changed: what each beam's height sees is found again
        when next asked, and, if a solid one came or went, what robots and pieces hit: the
        solid obstacles but those inside another in plan, which nothing reaches first."""
        self._seen: dict[float | None, _Seen] = {}
        if not solid:
            return
        solid_ones = [o for o in self.obstacles if o.solid]
        biggest = sorted(range(len(solid_ones)), key=lambda k: -solid_ones[k].radius)
        kept: list[int] = []
        for k in biggest:
            if not any(solid_ones[j].covers(solid_ones[k]) for j in kept):
                kept.append(k)
        self.solid = [solid_ones[k] for k in sorted(kept)]  # what robots and pieces hit
        # (the circle around each, to find those within reach of a robot all at once)
        self._solid_centers = np.array([o.center for o in self.solid], dtype=float).reshape(-1, 2)
        self._solid_radii = np.array([o.radius for o in self.solid], dtype=float)
        self._thin = {
            id(o): _Thin(o, self.half_size)
            for o in self.solid
            if not o.circle and o.thickness < THIN_M
        }
        self._convex = [_Convex.of(o) for o in self.solid]
        self._room.clear()  # (what's in reach of each robot changed)
        self._clear.clear()
        self._sound.clear()

    def seen(self, height: float | None) -> _Seen:
        """The obstacles a beam ``height`` m above the floor meets (None: all of them)."""
        seen = self._seen.get(height)
        if seen is None:
            seen = self._seen[height] = _Seen.of([o for o in self.obstacles if o.seen_at(height)])
        return seen

    def seen_near(self, point, within: float, height: float | None) -> list[Shape]:
        """The obstacles a beam at ``height`` meets whose circle comes within ``within`` m of
        ``point``, in the field's order."""
        seen = self.seen(height)
        if not seen.shapes:
            return []
        gap = np.hypot(seen.centers[:, 0] - point[0], seen.centers[:, 1] - point[1])
        return [seen.shapes[k] for k in np.flatnonzero(gap - seen.radii < within)]

    @property
    def half_size(self) -> tuple[float, float]:
        return self.walls.half_size

    # --- the robot's fixed contacts (called by Robot.advance) ---------------------------------

    def resolve(self, robot: Robot) -> list[WallContact]:
        came = None
        if self.solid and not self._has_room(robot):
            came = robot.cg_position.copy(), robot.qdot.copy()
        contacts = self._crossed_obstacles(robot) if self._thin and came else []
        contacts += self.walls.resolve(robot)
        if self.solid and not self._has_room(robot):
            if came is None:  # (a wall moved it nearer to one)
                came = robot.cg_position.copy(), robot.qdot.copy()
            contacts += self._robot_obstacles(robot)
            if not self._has_room(robot) and self._too_deep(robot):
                contacts = self._again(robot, *came)
            if math.dist(came[0], robot.cg_position) > LIFTED_M:
                self._say_moved(robot, came[0])
        robot.settled = _place(robot)
        return contacts

    def _has_room(self, robot: Robot) -> bool:
        """The obstacles stand still, so none can be touched until the robot has moved as far
        as it had room at its last check. Within that, the check would find nothing: most
        steps of most runs, skipped for the price of one distance."""
        room = self._room.get(robot)
        if room is not None:
            x, y = robot.cg_position.tolist()
            return math.hypot(x - room[0], y - room[1]) < room[2]
        return self._still_has(robot, self._clear.get(robot))

    @staticmethod
    def _still_has(robot: Robot, last: tuple[float, float, float, float] | None) -> bool:
        """Whether some is left of the room it had at a check (where it was, its heading, and
        how far any of it could move)."""
        if last is None:
            return False
        x, y = robot.cg_position.tolist()
        turned = abs(robot.heading - last[2]) * robot.footprint_radius
        return math.hypot(x - last[0], y - last[1]) + turned < last[3]

    def _crossed_obstacles(self, robot: Robot) -> list[WallContact]:
        """The contacts with each thin obstacle that the robot is past the middle of, or right
        through. They come before the walls: the robot met them first."""
        found = []
        for shape in self._within(robot.cg_position, robot.footprint_radius):
            thin = self._thin.get(id(shape))
            if thin is None:
                continue
            # by the robot's own corners, or if none of them met it, by the obstacle's: those can
            # be so deep in a robot moved inches at once that they'd leave it by another side
            own, its = self._thin_contacts(robot, thin)
            hits = own or its
            if any(depth > thin.half for _, _, depth, _ in hits):
                found += hits
        return self._settle(robot, found) if found else []

    def _robot_obstacles(self, robot: Robot) -> list[WallContact]:
        if robot.outline is None:
            found = self._footprint_obstacles(robot)
        else:
            found = self._shape_obstacles(robot)
        if not found:
            self._remember_room(robot)
            return []
        return self._settle(robot, found)

    def _settle(self, robot: Robot, found: list) -> list[WallContact]:
        """Push the robot out of what it touches: its contacts' impulses, then its position."""
        self._room.pop(robot, None)
        self._clear.pop(robot, None)
        c, s = math.cos(robot.heading), math.sin(robot.heading)
        points = []
        for point, normal, _, _ in found:
            d = point - robot.cg_position
            points.append((c * d[0] + s * d[1], -s * d[0] + c * d[1], normal[0], normal[1]))
        impulses = robot_impulses(robot, points, self.spec)
        shift = np.zeros(2)
        for _, normal, depth, _ in found:
            remaining = depth - shift @ normal
            if remaining > 0:
                shift += normal * remaining
        robot.cg_position += shift
        return [
            WallContact((float(p[0]), float(p[1])), (float(n[0]), float(n[1])), d, float(j), name)
            for (p, n, d, name), j in zip(found, impulses, strict=True)
        ]

    def _remember_room(self, robot: Robot) -> None:
        """How far the robot's CG can move before any obstacle's circle could reach the
        circle around its body: until then ``_footprint_obstacles`` and ``_shape_obstacles``
        pass every obstacle by, as too far. Where circles meet and the robot touches nothing,
        how far it is from the nearest of them: until any of it has moved that far, they'd
        find nothing either."""
        cg = robot.cg_position
        reach = robot.footprint_radius  # a shape's, about its CG
        if robot.outline is None:  # a footprint's circle is about its own center
            footprint = _footprint(robot)
            reach = footprint.radius + math.dist(footprint.center, cg)
        gaps = self._gaps(cg) - self._solid_radii
        room = float(gaps.min()) - reach - ROOM_SLACK_M
        self._room.pop(robot, None)
        self._clear.pop(robot, None)
        if room > 0.0:
            self._room[robot] = (float(cg[0]), float(cg[1]), room)
            return
        x, y, heading = _place(robot)
        pairs, room = self._near_pairs(robot, x, y, heading)
        room = min([room, *(gap for gap, *_ in pairs)]) - ROOM_SLACK_M
        if room > 0.0:
            self._clear[robot] = (x, y, heading, room)

    def _gaps(self, point) -> np.ndarray:
        """How far each solid obstacle's center is from ``point``."""
        centers = self._solid_centers
        return np.hypot(centers[:, 0] - point[0], centers[:, 1] - point[1])

    def _within(self, center, radius: float) -> list[Shape]:
        """The solid obstacles whose circle meets the circle of ``radius`` about ``center``, in
        the field's order: all at once, as a field of many has them."""
        near = self._gaps(center) <= self._solid_radii + radius + 1e-12
        return [self.solid[k] for k in np.flatnonzero(near)]

    # What the contacts below find goes by corners and nearest sides, which is right for all but
    # a few: a corner of the robot that meets an obstacle's corner can go in by one side and be
    # sent out by another, right through, and one set down astride a barrier has no corner in
    # it at all. So where they've left the robot in something, it's done again by its parts.

    def _near_pairs(
        self, robot: Robot, x: float, y: float, heading: float
    ) -> tuple[list[tuple[float, np.ndarray, bool, _Convex, int, int]], float]:
        """With the robot's CG at (x, y): for each part of it and solid obstacle whose circles
        meet, how far apart they are (negative: how deep), the way that parts them the most,
        whether that's square to a side of the robot's, the part, its number and the
        obstacle's; and how far the nearest of the others are at least."""
        parts = self._parts.get(robot)
        if parts is None:
            parts = self._parts[robot] = _Parts(robot)
        apart = self._gaps((x, y)) - self._solid_radii - robot.footprint_radius
        near = np.flatnonzero(apart <= 0.0)
        room = float(apart[apart > 0.0].min(initial=math.inf))
        pairs: list[tuple[float, np.ndarray, bool, _Convex, int, int]] = []
        if not len(near):
            return pairs, room
        placed, middles = parts.at(x, y, heading)
        for k in near.tolist():
            center = self._solid_centers[k]
            apart = np.hypot(middles[:, 0] - center[0], middles[:, 1] - center[1])
            apart -= parts.reaches + self._solid_radii[k]
            for i, circles in enumerate(apart.tolist()):
                if circles > 0.0:
                    room = min(room, circles)
                    continue
                ways = placed[i].ways(self._convex[k])
                gaps = placed[i].gaps(self._convex[k], ways)
                best = int(gaps.argmax())
                own = best < len(placed[i].normals)
                pairs.append((float(gaps[best]), ways[best], own, placed[i], i, k))
        return pairs, room

    def _depth(self, robot: Robot, x: float, y: float, heading: float) -> float:
        """How deep the robot is in a solid obstacle or past a wall, there."""
        pairs, _ = self._near_pairs(robot, x, y, heading)
        return max([self.walls.past(robot, x, y, heading), *(-gap for gap, *_ in pairs)])

    def _too_deep(self, robot: Robot) -> bool:
        """Whether the robot is in something by more than a step's contacts may leave it."""
        if self._still_has(robot, self._sound.get(robot)):
            return False  # (it's no deeper than it was by more than it has moved)
        place = _place(robot)
        left = DEEP_M - self._depth(robot, *place)
        if left >= 0.0:
            self._sound[robot] = (*place, left)
        return left < 0.0

    def _again(self, robot: Robot, came: np.ndarray, speed: np.ndarray) -> list[WallContact]:
        """The step's contacts found again, from where it left the robot (its CG and speed),
        after they put it in something. Each part goes back out by the way it was apart from
        that obstacle when the last step was settled."""
        settled = robot.settled
        if settled is None or self._depth(robot, *settled) > DEEP_M:
            self._set_down(robot, came, speed)
            return []
        robot.cg_position[:], robot.qdot[:] = came, speed
        ways = {}
        for _, way, own, _, part, k in self._near_pairs(robot, *settled)[0]:
            ways[part, k] = way @ _rotation(robot.heading - settled[2]) if own else way
        contacts: list[WallContact] = []
        for _ in range(ITERATIONS):
            contacts += self.walls.resolve(robot)
            found = []
            for gap, way, _, part, i, k in self._near_pairs(robot, *_place(robot))[0]:
                if gap > -ROOM_SLACK_M:
                    continue
                way = ways.get((i, k), way)
                obstacle = self._convex[k]
                depth = -float(part.gaps(obstacle, way[None])[0])
                found.append((part.shared(obstacle, way), -way, depth, self.solid[k].name))
            if not found:
                return contacts
            contacts += self._settle(robot, found)
        if self._too_deep(robot):  # wedged: it stays where it was
            robot.cg_position[:], robot.heading = settled[:2], settled[2]
        return contacts

    def _say_moved(self, robot: Robot, came: np.ndarray) -> None:
        """Say that the robot was on top of something at ``came``, and isn't where it was put."""
        far = m_to_in(math.dist(came, robot.cg_position))
        pairs, _ = self._near_pairs(robot, *came.tolist(), robot.heading)
        under = sorted({self.solid[k].name for gap, *_, k in pairs if gap < -DEEP_M})
        if under:
            names = " and ".join(under)
            self.say(f"The robot was on top of {names}: it's been moved {far:.1f} in, clear of it")

    def _set_down(self, robot: Robot, came: np.ndarray, speed: np.ndarray) -> None:
        """The robot is on top of something solid: it starts there, was put there, or the robot
        code put the thing back under it. Nothing it touches can say which way it should go, so
        it's moved the shortest way to where it's clear, as a person would set it down beside
        the thing."""
        left = robot.cg_position.copy()  # (where the contacts have it, if it fits nowhere)
        robot.cg_position[:], robot.qdot[:] = came, speed
        self.walls.resolve(robot)
        robot.qdot[:] = speed
        x, y, heading = _place(robot)
        around = heading + np.radians(np.arange(0, 360, 5))  # (of equally short ways, ahead)
        ways = np.column_stack((np.cos(around), np.sin(around)))
        placed, _ = self._parts[robot].at(x, y, heading)
        square = [ways, *(p.normals for p in placed)]
        square += [s * c.normals for c in self._convex for s in (1.0, -1.0)]
        toward = np.concatenate(square)
        blocked = []  # (from how far on, to how far on) each way, by each part and obstacle
        for part in placed:
            for obstacle in self._convex:
                sides = part.ways(obstacle)
                if part.round or obstacle.round:
                    sides = np.concatenate((sides, ways))  # (a circle, by its tangents)
                gaps = part.gaps(obstacle, sides)[:, None]
                speeds = sides @ toward.T
                with np.errstate(divide="ignore", invalid="ignore"):
                    when = gaps / speeds
                into = np.where(speeds > 1e-9, when, -math.inf).max(axis=0)
                out = np.where(speeds < -1e-9, when, math.inf).min(axis=0)
                never = ((np.abs(speeds) <= 1e-9) & (gaps >= 0.0)).any(axis=0)
                blocked.append((np.where(never, math.inf, into), out))
        fits = []
        for j, way in enumerate(toward):
            far = 0.0
            for into, out in sorted((float(a[j]), float(b[j])) for a, b in blocked):
                if into < out and into <= far < out:
                    far = out + ROOM_SLACK_M
            there = robot.cg_position + way * far
            if self.walls.past(robot, *there.tolist(), heading) <= ROOM_SLACK_M:
                fits.append((far, there))
        nearest = min((far for far, _ in fits), default=0.0) + EVEN_M
        robot.cg_position[:] = next((there for far, there in fits if far <= nearest), left)
        self._room.pop(robot, None)
        self._clear.pop(robot, None)

    # --- a shove ------------------------------------------------------------------------------

    def shove(self, robot: Robot, by: np.ndarray) -> list[WallContact]:
        """Move the robot ``by`` (m) at once, at the speed it had, unless something's in the
        way. Then it goes a little at a time, each settled as a step of driving is, so walls
        and obstacles stop it, or it slides along them. Pieces go ahead of it, at the speed
        they had; one that has nowhere to go stops it too. Returns what it met."""
        there, speed = robot.cg_position + by, robot.qdot.copy()
        contacts: list[WallContact] = []
        steps = math.ceil(math.hypot(*by) / SHOVE_STEP_M)
        if not self._in_the_way(robot, by):
            robot.cg_position, steps = there.copy(), 0
        for _ in range(steps):
            here = robot.cg_position.copy()
            robot.cg_position += by / steps
            contacts += self.resolve(robot)
            if self._carry(robot):
                contacts += self.resolve(robot)
            if math.dist(here, robot.cg_position) < ROOM_SLACK_M:
                break  # square against it: so would the rest be
        robot.qdot[:] = speed
        if math.dist(robot.cg_position, there) < UNHINDERED_M:  # as if nothing were there
            robot.cg_position, contacts = there, []
            if robot.settled is not None:
                robot.settled = _place(robot)
        return contacts

    def _in_the_way(self, robot: Robot, by: np.ndarray) -> bool:
        """Whether the circle around the robot meets a wall, or the circle around an obstacle
        or a piece, on its way."""
        start, reach = robot.cg_position, robot.footprint_radius
        if any(
            abs(v) + reach >= half
            for v, half in zip((start + by).tolist(), self.half_size, strict=True)
        ):
            return True
        centers = np.concatenate((self._solid_centers, self.pieces.position)) - start
        radii = np.concatenate((self._solid_radii, self.pieces.radius))
        along = np.clip(centers @ by / max(float(by @ by), 1e-30), 0.0, 1.0)
        gaps = np.hypot(*(centers - along[:, None] * by).T)
        return bool((gaps <= radii + reach).any())

    def _carry(self, robot: Robot) -> bool:
        """The pieces the robot was shoved into go ahead of it, or stop it. Whether any did."""
        touched = self._robot_pieces(robot) if len(self.pieces) else []
        if touched:
            robot.contact_names.update(self.pieces.names[c.a] for c in touched)
            self._separate(self._fixed_contacts(), self._piece_pairs(), touched)
        return bool(touched)

    def _footprint_obstacles(self, robot: Robot) -> list[tuple[np.ndarray, np.ndarray, float, str]]:
        """A footprint rectangle's contacts: (point, normal pushing the robot, depth, name)."""
        footprint = _footprint(robot)
        found = []
        for shape in self._within(footprint.center, footprint.radius):
            if id(shape) in self._thin:
                found += sum(self._thin_contacts(robot, self._thin[id(shape)]), [])
                continue
            if shape.circle:
                distance, normal, point = footprint.signed_distance(shape.center)
                if distance < shape.half[0]:
                    found.append((point, -normal, shape.half[0] - distance, shape.name))
                continue
            if shape.polygon:
                found.extend((*hit, shape.name) for hit in _polygon_footprint(shape, footprint))
                continue
            for corner in footprint.corners():
                distance, normal, _ = shape.signed_distance(corner)
                if distance < 0:
                    found.append((corner, normal, -distance, shape.name))
            for corner in shape.corners():
                distance, normal, _ = footprint.signed_distance(corner)
                if distance < 0:
                    found.append((corner, -normal, -distance, shape.name))
        return found

    def _shape_obstacles(self, robot: Robot) -> list[tuple[np.ndarray, np.ndarray, float, str]]:
        """A ``body.shape``'s contacts, as for the footprint: its corners inside an obstacle
        (and the deepest point of each round piece of its edge), obstacle corners inside the
        shape, and each piece of its edge a circle reaches into."""
        outline, cg = robot.outline, robot.cg_position
        c, s = math.cos(robot.heading), math.sin(robot.heading)
        rotate = np.array([[c, s], [-s, c]])  # body frame (from the CG) @ rotate: field frame
        corners = None
        found = []
        for shape in self._within(cg, robot.footprint_radius):
            if id(shape) in self._thin:
                found += sum(self._thin_contacts(robot, self._thin[id(shape)]), [])
                continue
            if shape.circle:
                local = (shape.center - cg) @ rotate.T
                for _, depth, normal, point in outline.discs(local, shape.half[0]):
                    found.append((cg + point @ rotate, -(normal @ rotate), depth, shape.name))
                continue
            if corners is None:
                corners = cg + outline.corners @ rotate
            for corner in corners[_maybe_inside(shape, corners)] if shape.polygon else corners:
                distance, normal, _ = shape.signed_distance(corner)
                if distance < 0:
                    found.append((corner, normal, -distance, shape.name))
            for arc in robot.footprint_arcs:
                center = cg + np.array(arc.center) @ rotate
                distance, normal, _ = shape.signed_distance(center)
                facing = -normal @ rotate.T  # body frame: from the arc's center to the obstacle
                if distance < arc.radius and arc.covers(math.atan2(facing[1], facing[0])):
                    found.append(
                        (center - normal * arc.radius, normal, arc.radius - distance, shape.name)
                    )
            inside = outline.discs((shape.corners() - cg) @ rotate.T, 0.0)
            for k, depth, normal, _ in inside:
                found.append((shape.corners()[k], -(normal @ rotate), depth, shape.name))
        return found

    def _thin_contacts(self, robot: Robot, thin: _Thin) -> tuple[list[tuple], list[tuple]]:
        """The robot's contacts with a thin obstacle, as with any other but for the side its
        corners go back out by: those of its own corners and the round pieces of its edge, and
        those of the obstacle's corners."""
        shape, name, cg = thin.shape, thin.shape.name, robot.cg_position
        rotate, corners = _rotation(robot.heading), robot.footprint_corners
        points, reach = corners, 0.0
        if robot.footprint_arcs:
            points = np.vstack((corners, [arc.center for arc in robot.footprint_arcs]))
            reach = np.array([[0.0]] * len(corners) + [[a.radius] for a in robot.footprint_arcs])
        now_at = cg + points @ rotate
        now = thin.past(now_at)
        outside = now >= reach
        before = None
        if robot.settled is not None:
            x, y, heading = robot.settled
            before = thin.past(np.array([x, y]) + points @ _rotation(heading))
            outside &= before >= 0.0
        if outside.all(axis=0).any():
            return [], []  # one side's line has kept them apart (the usual case)

        own = []
        for k in np.flatnonzero(~outside.any(axis=1)):
            past = now[k].tolist()
            side = thin.way_out(past, None if before is None else before[k].tolist())
            if k < len(corners):
                if side is not None:
                    own.append((now_at[k], thin.normals[side], -past[side], name))
                continue
            arc = robot.footprint_arcs[k - len(corners)]
            if side is None:
                distance, normal, _ = shape.signed_distance(now_at[k])
            else:
                distance, normal = past[side], thin.normals[side]
            facing = -normal @ rotate.T  # body frame: from the arc's center to the obstacle
            if distance < arc.radius and arc.covers(math.atan2(facing[1], facing[0])):
                own.append((now_at[k] - normal * arc.radius, normal, arc.radius - distance, name))
        its = []
        if robot.outline is None:
            footprint = _footprint(robot)
            for corner in shape.corners():
                distance, normal, _ = footprint.signed_distance(corner)
                if distance < 0:
                    its.append((corner, -normal, -distance, name))
        else:
            for k, depth, normal, _ in robot.outline.discs((shape.corners() - cg) @ rotate.T, 0.0):
                its.append((shape.corners()[k], -(normal @ rotate), depth, name))
        return own, its

    # --- pieces (a physics system, stepped after the robots) ----------------------------------

    def step(self, world, dt: float) -> None:
        self.advance(dt)

    def advance(self, dt: float) -> None:
        if self._scripted:
            self._clock += dt
            moved = False
            for shape in self._scripted:
                moved |= shape.move_to_time(self._clock)
            if moved:
                self._changed(solid=False)
        pieces = self.pieces
        self.piece_contacts = []
        if not len(pieces):
            return
        speed = np.hypot(*pieces.velocity.T)
        moving = speed > 0
        if not moving.any() and not any(self._near(robot) for robot in self.robots):
            return  # all at rest and nothing to push them: no contacts can change
        # 1. ground friction, then move
        if moving.any():
            slow = np.minimum(speed[moving], pieces.friction[moving] * G * dt)
            pieces.velocity[moving] *= ((speed[moving] - slow) / speed[moving])[:, None]
            pieces.position += pieces.velocity * dt
        # 2. contacts
        fixed = self._fixed_contacts()
        pairs = self._piece_pairs()
        robot_contacts = [c for robot in self.robots for c in self._robot_pieces(robot)]
        contacts = fixed + pairs + robot_contacts
        if not contacts:
            return
        # 3. impulses
        pinned = {}  # piece -> normals of its fixed contacts
        for c in fixed:
            pinned.setdefault(c.a, []).append(c.normal)
        for c in contacts:
            c.inv_mass = 1.0 / pieces.mass[c.a]
            if c.b == -1 and any(n @ c.normal < PINNED for n in pinned.get(c.a, ())):
                c.inv_mass = 0.0  # pushed into a wall or obstacle: as good as fixed
            vn = self._relative_velocity(c) @ c.normal
            e = pieces.restitution[c.a]
            c.target = -e * vn if vn < -BOUNCE_SPEED_M_S else 0.0
        for _ in range(ITERATIONS):
            for c in contacts:
                self._solve(c)
        # 4. positions
        for c in robot_contacts:
            self.piece_contacts.append((c.point, c.a))
            if c.robot is not None:
                c.robot.contact_names.add(pieces.names[c.a])
        self._separate(fixed, pairs, robot_contacts)

    def _near(self, robot: Robot) -> bool:
        """Whether any piece is within reach of the robot's footprint."""
        x, y = robot.pose[:2] if robot.outline is None else robot.cg_position
        gap = np.hypot(self.pieces.position[:, 0] - x, self.pieces.position[:, 1] - y)
        return bool((gap < robot.footprint_radius + self.pieces.radius).any())

    def _fixed_contacts(self) -> list[_Contact]:
        pieces, out = self.pieces, []
        position, radius = pieces.position, pieces.radius
        half = self.half_size
        for axis in (0, 1):
            for sign in (1.0, -1.0):
                depth = sign * position[:, axis] + radius - half[axis]
                for i in np.flatnonzero(depth > 0):
                    normal = np.zeros(2)
                    normal[axis] = -sign
                    point = position[i] - normal * radius[i]
                    out.append(_Contact(int(i), None, normal, float(depth[i]), point))
        for shape in self.solid:
            gap = np.hypot(position[:, 0] - shape.center[0], position[:, 1] - shape.center[1])
            for i in np.flatnonzero(gap < shape.radius + radius):
                distance, normal, point = shape.signed_distance(position[i])
                if distance < radius[i]:
                    out.append(_Contact(int(i), None, normal, radius[i] - distance, point))
        return out

    def _piece_pairs(self) -> list[_Contact]:
        pieces = self.pieces
        if len(pieces) < 2:
            return []
        diff = pieces.position[:, None, :] - pieces.position[None, :, :]
        dist = np.hypot(diff[..., 0], diff[..., 1])
        reach = pieces.radius[:, None] + pieces.radius[None, :]
        out = []
        for a, b in zip(*np.nonzero(np.triu(dist < reach, k=1)), strict=True):
            d = dist[a, b]
            normal = diff[a, b] / d if d > 1e-12 else np.array([1.0, 0.0])
            point = pieces.position[b] + normal * pieces.radius[b]
            out.append(_Contact(int(a), int(b), normal, reach[a, b] - d, point))
        return out

    def _robot_pieces(self, robot: Robot) -> list[_Contact]:
        if robot.outline is not None:
            return self._shape_pieces(robot)
        pieces, out = self.pieces, []
        footprint = _footprint(robot)
        near = np.hypot(*(pieces.position - footprint.center).T) < footprint.radius + pieces.radius
        for i in np.flatnonzero(near):
            r = pieces.radius[i]
            distance, normal, point = footprint.signed_distance(pieces.position[i])
            if distance < r:
                out.append(_Contact(int(i), -1, normal, r - distance, point, robot=robot))
        return out

    def _shape_pieces(self, robot: Robot) -> list[_Contact]:
        """A ``body.shape``'s contacts with pieces: each piece of its edge a piece reaches
        into (two, a piece in a notch)."""
        pieces, cg = self.pieces, robot.cg_position
        gap = np.hypot(*(pieces.position - cg).T)
        near = np.flatnonzero(gap < robot.footprint_radius + pieces.radius)
        if not len(near):
            return []
        c, s = math.cos(robot.heading), math.sin(robot.heading)
        rotate = np.array([[c, s], [-s, c]])
        local = (pieces.position[near] - cg) @ rotate.T
        return [
            _Contact(int(near[k]), -1, normal @ rotate, depth, cg + point @ rotate, robot=robot)
            for k, depth, normal, point in robot.outline.discs(local, pieces.radius[near])
        ]

    def _relative_velocity(self, c: _Contact) -> np.ndarray:
        v = self.pieces.velocity[c.a]
        if c.b is None:
            return v
        if c.b == -1:
            return v - _point_velocity(c.robot, c.point)
        return v - self.pieces.velocity[c.b]

    def _solve(self, c: _Contact) -> None:
        pieces = self.pieces
        n = c.normal
        t = np.array([-n[1], n[0]])
        k_n = c.inv_mass
        k_t = c.inv_mass
        if c.b is not None and c.b >= 0:
            k_n += 1.0 / pieces.mass[c.b]
            k_t = k_n
        elif c.b == -1:
            k_n += _robot_inverse_mass(c.robot, c.point, n)
            k_t += _robot_inverse_mass(c.robot, c.point, t)
        if k_n <= 0:
            return
        vrel = self._relative_velocity(c)
        total = max(c.impulse + (c.target - vrel @ n) / k_n, 0.0)
        self._apply(c, n, total - c.impulse)
        c.impulse = total
        if k_t <= 0:
            return
        bound = self.spec.wall_friction * total
        friction = min(max(c.friction - (self._relative_velocity(c) @ t) / k_t, -bound), bound)
        self._apply(c, t, friction - c.friction)
        c.friction = friction

    def _apply(self, c: _Contact, direction: np.ndarray, amount: float) -> None:
        """An impulse ``amount`` along ``direction`` on piece a, and its reaction on b."""
        if not amount:
            return
        pieces = self.pieces
        pieces.velocity[c.a] += direction * amount * c.inv_mass
        if c.b is None:
            return
        if c.b == -1:
            _push_robot(c.robot, c.point, -direction * amount)
        else:
            pieces.velocity[c.b] -= direction * amount / pieces.mass[c.b]

    def _separate(self, fixed, pairs, robot_contacts) -> None:
        pieces = self.pieces
        for c in fixed:
            pieces.position[c.a] += c.normal * c.depth
        for c in pairs:
            ma, mb = pieces.mass[c.a], pieces.mass[c.b]
            pieces.position[c.a] += c.normal * c.depth * mb / (ma + mb)
            pieces.position[c.b] -= c.normal * c.depth * ma / (ma + mb)
        moved: dict[int, np.ndarray] = {}  # piece: out of the robot (a shape may touch it twice)
        for c in robot_contacts:
            shift = moved.get(c.a)
            if shift is None:
                moved[c.a] = c.normal * c.depth
            elif (remaining := c.depth - shift @ c.normal) > 0:
                moved[c.a] = shift + c.normal * remaining
        for i, shift in moved.items():
            pieces.position[i] += shift
        if robot_contacts:
            again = self._fixed_contacts()  # pieces pushed into walls or obstacles go back...
            for c in again:
                pieces.position[c.a] += c.normal * c.depth
            for robot in self.robots:  # ...and push the robot back instead
                shift = np.zeros(2)
                for c in self._robot_pieces(robot):
                    remaining = c.depth - shift @ (-c.normal)
                    if remaining > 0:
                        shift -= c.normal * remaining
                robot.cg_position += shift
                if shift.any() and not self._has_room(robot) and self._too_deep(robot):
                    # something solid is behind it: it goes no further back than that lets it
                    self._again(robot, robot.cg_position.copy(), robot.qdot.copy())

    # --- sensing ----------------------------------------------------------------------------

    def rays(
        self, origin, angles: np.ndarray, *, height: float | None = None
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """``cast_rays`` on the field's walls, the obstacles a ray ``height`` m above the floor
        meets (not those it passes over or under), and its pieces. Only the obstacles whose
        circle some ray meets before the walls are tested."""
        seen = self.seen(height)
        shapes = []
        if seen.shapes:
            ox, oy = float(origin[0]), float(origin[1])
            dx, dy = np.cos(angles), np.sin(angles)
            walls = _wall_distances(ox, oy, dx, dy, self.half_size)
            rx, ry = seen.centers[:, 0, None] - ox, seen.centers[:, 1, None] - oy
            along, across = rx * dx + ry * dy, np.abs(rx * dy - ry * dx)
            r = seen.radii[:, None]
            reach = (across <= r) & (along + r >= 0) & (along - r < walls)
            shapes = [seen.shapes[k] for k in np.flatnonzero(reach.any(axis=1))]
        shapes += [
            Shape(True, center, 0.0, (r, r))
            for center, r in zip(self.pieces.position, self.pieces.radius, strict=True)
        ]
        return cast_rays(origin, angles, self.half_size, shapes)

    def ray(
        self, origin, angle: float, *, pieces: bool = True, height: float | None = None
    ) -> float | None:
        """Distance (m) along a ray to the first wall, obstacle or (optionally) piece.
        A ray ``height`` m above the floor passes over obstacles no taller than that, and
        under those that start above it."""
        from vexsim.devices.devices import ray_to_walls

        hit = ray_to_walls(origin[0], origin[1], angle, *self.half_size)
        if hit is None:
            return None
        best = hit / 1000.0
        o = np.asarray(origin, dtype=float)
        d = np.array([math.cos(angle), math.sin(angle)])
        seen = self.seen(height)
        if seen.shapes:
            rx, ry = seen.centers[:, 0] - o[0], seen.centers[:, 1] - o[1]
            along = rx * d[0] + ry * d[1]
            r = seen.radii
            near = (np.abs(rx * d[1] - ry * d[0]) <= r) & (along + r >= 0) & (along - r < best)
            for k in np.flatnonzero(near):
                shape = seen.shapes[k]
                t = shape.ray(o, d)
                if (
                    t is not None
                    and t < best
                    and (shape.seen_within is None or t <= shape.seen_within)
                ):
                    best = t
        if pieces:
            for center, r in zip(self.pieces.position, self.pieces.radius, strict=True):
                t = Shape(True, center, 0.0, (r, r)).ray(o, d)
                if t is not None and t < best:
                    best = t
        return best


def _wall_distances(ox: float, oy: float, dx, dy, half_size) -> np.ndarray:
    """How far rays from (ox, oy) go, in directions (dx, dy), to the field's walls."""
    hx, hy = half_size
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.where(dx > 0, (hx - ox) / dx, np.where(dx < 0, (-hx - ox) / dx, np.inf))
        ty = np.where(dy > 0, (hy - oy) / dy, np.where(dy < 0, (-hy - oy) / dy, np.inf))
    return np.minimum(tx, ty)


def cast_rays(
    origin, angles: np.ndarray, half_size: tuple[float, float], shapes=()
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Many rays from one point at once (a distance sensor's cone, phase 25.5): for each
    angle, the distance (m) to the first of the field's walls and ``shapes``, the cosine of
    the angle it meets that surface at (1: square on), whether that's a wall, and its
    reflectivity (a wall's: 1)."""
    ox, oy = float(origin[0]), float(origin[1])
    dx, dy = np.cos(angles), np.sin(angles)
    hx, hy = half_size
    with np.errstate(divide="ignore", invalid="ignore"):
        tx = np.where(dx > 0, (hx - ox) / dx, np.where(dx < 0, (-hx - ox) / dx, np.inf))
        ty = np.where(dy > 0, (hy - oy) / dy, np.where(dy < 0, (-hy - oy) / dy, np.inf))
    best = np.minimum(tx, ty)
    cos_inc = np.where(tx <= ty, np.abs(dx), np.abs(dy))
    wall = np.ones(len(angles), dtype=bool)
    reflect = np.ones(len(angles))
    for shape in shapes:
        if shape.polygon:
            t, facing = _polygon_rays(shape, ox, oy, dx, dy)
            hit = np.isfinite(t) & (t < best)
            if shape.seen_within is not None:
                hit &= t <= shape.seen_within
            if hit.any():
                best = np.where(hit, t, best)
                cos_inc = np.where(hit, facing, cos_inc)
                wall &= ~hit
                reflect = np.where(hit, shape.reflectivity, reflect)
            continue
        if shape.circle:
            cx, cy = ox - shape.center[0], oy - shape.center[1]
            b = cx * dx + cy * dy
            disc = b * b - (cx * cx + cy * cy - shape.half[0] ** 2)
            with np.errstate(invalid="ignore"):
                t = -b - np.sqrt(disc)
            hit = (disc >= 0) & (t >= 0) & (t < best)
            if shape.seen_within is not None:
                hit &= t <= shape.seen_within
            if hit.any():
                nx, ny = (cx + t * dx) / shape.half[0], (cy + t * dy) / shape.half[0]
                best = np.where(hit, t, best)
                cos_inc = np.where(hit, np.abs(nx * dx + ny * dy), cos_inc)
                wall &= ~hit
                reflect = np.where(hit, shape.reflectivity, reflect)
            continue
        c, s = math.cos(shape.heading), math.sin(shape.heading)
        lx, ly = (
            c * (ox - shape.center[0]) + s * (oy - shape.center[1]),
            -s * (ox - shape.center[0]) + c * (oy - shape.center[1]),
        )
        ldx, ldy = c * dx + s * dy, -s * dx + c * dy
        near, far = np.full(len(angles), -np.inf), np.full(len(angles), np.inf)
        axis = np.zeros(len(angles), dtype=int)
        inside = np.ones(len(angles), dtype=bool)
        for k, (o, d, h) in enumerate(((lx, ldx, shape.half[0]), (ly, ldy, shape.half[1]))):
            flat = np.abs(d) < 1e-12
            inside &= ~(flat & (abs(o) > h))
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (-h - o) / d, (h - o) / d
            lo, hi = (
                np.where(flat, -np.inf, np.minimum(t1, t2)),
                np.where(flat, np.inf, np.maximum(t1, t2)),
            )
            axis = np.where(lo > near, k, axis)
            near, far = np.maximum(near, lo), np.minimum(far, hi)
        t = np.maximum(near, 0.0)
        hit = inside & (near <= far) & (far >= 0) & (t < best)
        if shape.seen_within is not None:
            hit &= t <= shape.seen_within
        if hit.any():
            best = np.where(hit, t, best)
            cos_inc = np.where(hit, np.where(axis == 0, np.abs(ldx), np.abs(ldy)), cos_inc)
            wall &= ~hit
            reflect = np.where(hit, shape.reflectivity, reflect)
    return best, cos_inc, wall, reflect


def _polygon_rays(shape: Shape, ox: float, oy: float, dx, dy) -> tuple[np.ndarray, np.ndarray]:
    """Where rays from (ox, oy) in directions (dx, dy) enter a convex polygon (inf where they
    miss it; 0 from inside it), and the cosine of the angle each meets its edge at."""
    normals, offsets = shape._normals, shape._offsets
    inside = offsets - (normals[:, 0] * ox + normals[:, 1] * oy)  # (edges,): >= 0 inside each
    facing = dx[:, None] * normals[None, :, 0] + dy[:, None] * normals[None, :, 1]  # (rays, edges)
    parallel = np.abs(facing) < 1e-12
    with np.errstate(divide="ignore", invalid="ignore"):
        t = inside[None, :] / facing
    near = np.where(~parallel & (facing < 0), t, -np.inf)
    far = np.where(~parallel & (facing > 0), t, np.inf)
    k = np.argmax(near, axis=1)
    rows = np.arange(len(dx))
    enter, leave = near[rows, k], far.min(axis=1)
    missed = (parallel & (inside[None, :] < 0)).any(axis=1) | (enter > leave) | (leave < 0)
    t = np.where(missed, np.inf, np.maximum(enter, 0.0))
    return t, np.abs(facing[rows, k])


def _maybe_inside(polygon: Shape, points: np.ndarray) -> np.ndarray:
    """Which of ``points`` (n, 2) may be inside a convex polygon: all of them at once, a little
    loosely, so that the exact test (``signed_distance``) need only look at those."""
    return (points @ polygon._normals.T - polygon._offsets).max(axis=1) < 1e-9


def _polygon_footprint(polygon: Shape, footprint: Shape) -> list[tuple]:
    """A footprint rectangle's contacts with a convex polygon, as with a rectangle: its corners
    inside the polygon, and the polygon's inside it. A goal's polygon has 16 corners, so they're
    tested all at once first, and exactly only where that finds one inside or on the edge: the
    same contacts, in the same order, for a fraction of the time."""
    if footprint.signed_distance(polygon.center)[0] > polygon.radius:
        return []  # (the circle around the polygon doesn't reach the footprint)
    found = []
    corners = footprint.corners()
    for corner in corners[_maybe_inside(polygon, corners)]:
        distance, normal, _ = polygon.signed_distance(corner)
        if distance < 0:
            found.append((corner, normal, -distance))
    c, s = math.cos(footprint.heading), math.sin(footprint.heading)
    offset = polygon.corners() - footprint.center
    along, across = offset @ np.array([c, s]), offset @ np.array([-s, c])
    hx, hy = footprint.half
    maybe = (np.abs(along) <= hx + 1e-9) & (np.abs(across) <= hy + 1e-9)
    for corner in polygon.corners()[maybe]:
        distance, normal, _ = footprint.signed_distance(corner)
        if distance < 0:
            found.append((corner, -normal, -distance))
    return found


def _no_pieces() -> Pieces:
    empty = np.zeros(0)
    return Pieces(np.zeros((0, 2)), np.zeros((0, 2)), empty, empty, empty, empty, [], [])


def _shape(o: ObstacleConfig, name: str) -> Shape:
    """A field config's obstacle as the physics has it (meters, radians)."""
    if o.shape == "circle":
        half = (in_to_m(o.diameter_in) / 2,) * 2
    elif o.shape == "polygon":
        half = (in_to_m(o.radius_in),) * 2
    else:
        half = (in_to_m(o.size_in[0]) / 2, in_to_m(o.size_in[1]) / 2)
    points = None
    if o.shape == "polygon":
        points = np.array([[in_to_m(x), in_to_m(y)] for x, y in o.points_in])
        if signed_area(points) < 0:
            points = points[::-1].copy()
    return Shape(
        circle=o.shape == "circle",
        center=np.array([in_to_m(o.pos_in[0]), in_to_m(o.pos_in[1])]),
        heading=math.radians(o.heading_deg),
        half=half,
        name=name,
        color=o.color,
        height=None if o.height_in is None else in_to_m(o.height_in),
        solid=o.solid,
        seen_within=None if o.seen_within_in is None else in_to_m(o.seen_within_in),
        reflectivity=o.reflectivity,
        bottom=in_to_m(o.bottom_in),
        trajectory=tuple(
            (t, in_to_m(x), in_to_m(y)) for t, x, y in ((0.0, *o.pos_in), *o.trajectory)
        )
        if o.trajectory
        else (),
        points=points,
    )


def _convex_polygon(points) -> _Convex:
    points = np.array(points, dtype=float)
    edges = np.roll(points, -1, axis=0) - points
    lengths = np.hypot(edges[:, 0], edges[:, 1])
    return _Convex(points, np.column_stack((edges[:, 1], -edges[:, 0])) / lengths[:, None])


def _place(robot: Robot) -> tuple[float, float, float]:
    """Where its CG is, and its heading."""
    x, y = robot.cg_position.tolist()
    return x, y, robot.heading


def _rotation(heading: float) -> np.ndarray:
    """Body frame @ this: field frame."""
    c, s = math.cos(heading), math.sin(heading)
    return np.array([[c, s], [-s, c]])


def _footprint(robot: Robot) -> Shape:
    x, y, heading = robot.pose
    length, width = (in_to_m(v) for v in robot.config.body.footprint_in)
    return Shape(False, np.array([x, y]), heading, (length / 2, width / 2))


def _point_velocity(robot: Robot, point: np.ndarray) -> np.ndarray:
    """Field-frame velocity of a point (field frame) on the robot."""
    c, s = math.cos(robot.heading), math.sin(robot.heading)
    d = point - robot.cg_position
    rx, ry = c * d[0] + s * d[1], -s * d[0] + c * d[1]
    u, v, w = robot.qdot[:3]
    bu, bv = u - w * ry, v + w * rx
    return np.array([c * bu - s * bv, s * bu + c * bv])


def _robot_inverse_mass(robot: Robot, point: np.ndarray, direction: np.ndarray) -> float:
    d = point - robot.cg_position
    moment = d[0] * direction[1] - d[1] * direction[0]
    return 1.0 / robot.mass + moment * moment / robot.yaw_inertia


def _push_robot(robot: Robot, point: np.ndarray, impulse: np.ndarray) -> None:
    """Apply a field-frame impulse at a field-frame point to the robot's body velocity."""
    c, s = math.cos(robot.heading), math.sin(robot.heading)
    jx, jy = c * impulse[0] + s * impulse[1], -s * impulse[0] + c * impulse[1]
    d = point - robot.cg_position
    rx, ry = c * d[0] + s * d[1], -s * d[0] + c * d[1]
    robot.qdot[0] += jx / robot.mass
    robot.qdot[1] += jy / robot.mass
    robot.qdot[2] += (rx * jy - ry * jx) / robot.yaw_inertia
