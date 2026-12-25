"""Seeded field construction for a benchmark trial, in inches."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from vexsim.bench.scenario import Randomize, StartPose
from vexsim.config.field import FieldConfig, _distance_to
from vexsim.config.issues import ConfigIssue
from vexsim.config.robot import RobotConfig
from vexsim.core.rng import RngStreams

AT_WALL_IN = 0.1  # an obstacle whose edge comes this near a wall is against it
WALLS = "(wall: left, right, top or bottom)"  # what an object on one says in the field


@dataclass(frozen=True)
class _Part:
    """An object whose place varies. Those that share a placement_group, or else a name, are one
    assembly, which moves as one: as far as its first part can be off, a game piece or a fixed
    element, and if some part is on a wall, along that."""

    obj: Any
    key: str  # its assembly
    piece: bool  # whether that's a game piece
    slides: str | None  # the wall that slides along
    wall: str | None  # the wall it follows: the one it's on, or else its assembly's


def _radii(field: FieldConfig, r: Randomize) -> tuple[float, float]:
    """How far an element, and a game piece, can be from its place."""
    tolerance = field.placement_tolerance_in
    return (
        tolerance if r.element_offset_in is None else r.element_offset_in,
        tolerance if r.piece_offset_in is None else r.piece_offset_in,
    )


def _placed(field: FieldConfig) -> list[_Part]:
    found, pieces, walls = [], {}, {}
    for i, obj in enumerate(field.elements):
        if obj.type == "autonomous_line":
            continue
        obstacle = obj.type == "obstacle"
        key = (obj.placement_group if obstacle else None) or obj.name or f"#{i}"
        wall = obj.wall if obstacle else None
        pieces.setdefault(key, not obstacle or obj.placement == "piece")
        if wall:
            walls.setdefault(key, wall)
        found.append((obj, key, wall))
    return [
        _Part(obj, key, pieces[key], walls.get(key), wall or walls.get(key))
        for obj, key, wall in found
    ]


def _on_wall(at, wall: str | None, field: FieldConfig, size) -> tuple[float, float]:
    """A place as it is once the walls are ``size`` apart: what's on one follows it."""
    x, y = at
    if wall in ("left", "right"):
        x += (size[0] - field.size_in[0]) / 2 * (1 if wall == "right" else -1)
    elif wall:
        y += (size[1] - field.size_in[1]) / 2 * (1 if wall == "top" else -1)
    return x, y


def place_field(
    field: FieldConfig | None, r: Randomize, seed: int, robot_seed: int | None
) -> tuple[FieldConfig | None, dict]:
    """Move each named assembly once, independently of the order of other objects, a scripted
    one with its whole path.

    Wall-mounted assemblies follow a resized perimeter. Their placement error is
    along the wall. The log separates wall resizing from placement error.
    """
    if field is None and r.field_size_in is None:
        return None, {}
    field = field or FieldConfig()
    placement = _draw(field, r, seed, robot_seed)
    if not placement:
        return field, {}
    placed = lay_out(field, placement)
    if not r.field_xy_in and (key := _outside_walls(placed)):
        raise ValueError(f"field placement puts {key!r} outside the walls")
    return placed, placement


def _draw(field: FieldConfig, r: Randomize, seed: int, robot_seed: int | None) -> dict:
    """Where a seed puts things, as a trial's row says it (``field_placement``): how far apart the
    walls are, and how far each assembly is off, besides moving with its wall. {}: nothing
    varies."""
    streams = RngStreams(seed, robot_seed=robot_seed)
    suffix = ".static" if r.fix_field_offsets else ""
    size = r.field_size_in
    if isinstance(size, tuple):
        size = float(streams.stream("field.size" + suffix).uniform(*size))
    element_radius, piece_radius = _radii(field, r)
    if not (size or r.field_xy_in or element_radius or piece_radius):
        return {}

    offsets: dict[str, tuple[float, float]] = {}
    for part in _placed(field):
        if part.key in offsets:
            continue
        radius = piece_radius if part.piece else element_radius
        rng = streams.stream(f"field.offset.{part.key}{suffix}")
        if r.field_xy_in:
            # Preserve the original Gaussian model as a separate experiment.
            dx, dy = map(float, rng.normal(0, r.field_xy_in, size=2))
        elif part.slides in ("left", "right"):
            dx, dy = 0.0, float(rng.uniform(-radius, radius))
        elif part.slides:
            dx, dy = float(rng.uniform(-radius, radius)), 0.0
        else:
            # Uniform in area, so even the diagonal displacement is bounded.
            angle = rng.uniform(0, math.tau)
            distance = radius * math.sqrt(rng.random())
            dx, dy = distance * math.cos(angle), distance * math.sin(angle)
        offsets[part.key] = (dx, dy)
    return {"size_in": field.size_in if size is None else (size, size), "offsets_in": offsets}


def lay_out(field: FieldConfig, placement: dict) -> FieldConfig:
    """The field as a trial had it, from what its row says of it (``field_placement``)."""
    size, offsets = tuple(placement["size_in"]), placement["offsets_in"]
    moved = {}
    for part in _placed(field):
        obj, (dx, dy) = part.obj, offsets.get(part.key, (0.0, 0.0))

        def place(at, wall=part.wall, dx=dx, dy=dy) -> tuple[float, float]:
            x, y = _on_wall(at, wall, field, size)
            return x + dx, y + dy

        update = {"pos_in": place(obj.pos_in)}
        if path := getattr(obj, "trajectory", ()):
            update["trajectory"] = tuple((t, *place((x, y))) for t, x, y in path)
        moved[id(obj)] = obj.model_copy(update=update)
    elements = tuple(moved.get(id(obj), obj) for obj in field.elements)
    return field.model_copy(update={"size_in": size, "elements": elements})


def _outside_walls(field: FieldConfig) -> str | None:
    """The first assembly with a part, or a point of its path, outside the walls."""
    for part in _placed(field):
        path = (point[1:] for point in getattr(part.obj, "trajectory", ()))
        if any(
            abs(v) >= side / 2
            for at in (part.obj.pos_in, *path)
            for v, side in zip(at, field.size_in, strict=True)
        ):
            return part.key
    return None


def placement_problems(field: FieldConfig | None, r: Randomize) -> list[ConfigIssue]:
    """What's wrong with varying this field so, before any seed is drawn. An error: some seed
    could put something outside the walls. A warning: something would come away from the wall or
    the object it's on, since the field doesn't say it's on it."""
    if field is None or r.field_xy_in:  # (the Gaussian has no bound to check)
        return []
    if r.field_size_in is None:
        sizes = [field.size_in]
    else:
        sides = r.field_size_in if isinstance(r.field_size_in, tuple) else (r.field_size_in,)
        sizes = [(side, side) for side in sides]
    radii = _radii(field, r)
    resized = any(size != field.size_in for size in sizes)
    if not (resized or any(radii)):
        return []

    issues = []

    def said(severity, location: str, message: str) -> None:
        issues.append(ConfigIssue(severity, location, message))

    outside = _outside(field, sizes, radii)
    for option, parts in outside.items():
        names, where = _some(parts), f"randomize.{option}"
        unsaid = any(not (part.wall or part.piece) for part in parts.values())
        on_wall = f", or say in the field which wall a fixed object is on {WALLS}, and it "
        if option == "field_size_in":
            what = f"with the walls {min(size[0] for size in sizes):g} in apart, {names} would be"
            what += " outside them: make it larger" + (on_wall + "moves with it") * unsaid
        else:
            what = f"an offset of up to {radii[option == 'piece_offset_in']:g} in"
            if getattr(r, option) is None:  # the field's own tolerance
                where, what = "field", f"its placement_tolerance_in, {what},"
            what += f" can put {names} outside the walls: make it smaller"
            what += (on_wall + "only slides along that") * unsaid
            if any(_across(part) for part in parts.values()):
                what += ", or give what's on each wall its own name: those alike move as one"
        said("error", where, what)
    blamed = {name for parts in outside.values() for name in parts}
    if loose := [key for key in _against_walls(field, radii, resized) if key not in blamed]:
        said(
            "warning",
            "field",
            f"{_some(loose)} will come away from the wall they're against: say in the field which "
            f"one each is on {WALLS}",
        )
    if standing := _standing(field, radii):
        above, under = next(iter(standing.items()))
        said(
            "warning",
            "field",
            f"{_some(standing)} will move apart from what they stand on: give each the "
            f"placement_group of that ({under!r}, for {above!r})",
        )
    return issues


def start_problems(
    config: RobotConfig, field: FieldConfig | None, start: StartPose
) -> list[ConfigIssue]:
    """A warning where a scenario starts its robot on top of something, or part outside the walls:
    each trial moves it clear first, so it starts from somewhere else."""
    from vexsim.physics.starts import WALLS as OUTSIDE
    from vexsim.physics.starts import start_blocked

    found = []
    for on in start_blocked(config, field, (start.x, start.y, start.heading)):
        where = "partly outside the walls" if on == OUTSIDE else f"on top of {on}"
        message = f"the robot starts {where}, and each trial moves it clear first: move its start"
        found.append(ConfigIssue("warning", "start", message))
    return found


def _upright(wall: str | None) -> bool:
    """Whether what's on this wall slides in y."""
    return wall in ("left", "right")


def _across(part: _Part) -> bool:
    """Whether its assembly's offset takes it off its own wall: that's along another."""
    return part.wall is not None and _upright(part.wall) != _upright(part.slides)


def _outside(field: FieldConfig, sizes: list, radii: tuple) -> dict[str, dict[str, _Part]]:
    """The assemblies some seed could put outside the walls, by the option that would: of each,
    the first part that would be."""
    found: dict[str, dict[str, _Part]] = {}
    for part in _placed(field):
        obj, slides = part.obj, part.slides
        option = "piece_offset_in" if part.piece else "element_offset_in"
        moves = (not _upright(slides), slides is None or _upright(slides))  # in x, in y
        for size in sizes:
            for at in (obj.pos_in, *(point[1:] for point in getattr(obj, "trajectory", ()))):
                x, y = _on_wall(at, part.wall, field, size)
                room = size[0] / 2 - abs(x), size[1] / 2 - abs(y)
                by = None
                if min(room) <= 0:
                    by = "field_size_in"
                elif any(r <= radii[part.piece] for r, way in zip(room, moves, strict=True) if way):
                    by = option
                if by:
                    found.setdefault(by, {}).setdefault(part.key, part)
    return found


def _against_walls(field: FieldConfig, radii: tuple, resized: bool) -> list[str]:
    """The assemblies with an edge up against a wall that the field doesn't say they're on, of
    those that move, or whose wall does."""
    half_x, half_y = field.size_in[0] / 2, field.size_in[1] / 2
    found: list[str] = []
    for part in _placed(field):
        obj = part.obj
        if obj.type != "obstacle" or part.wall or part.key in found:
            continue
        if not (resized or radii[part.piece]):
            continue
        x, y = obj.pos_in
        out = obj.radius_in
        ends = (
            [(x - out, y - out), (x + out, y + out)] if obj.shape == "circle" else obj.corners_in()
        )
        if any(abs(u) > half_x - AT_WALL_IN or abs(v) > half_y - AT_WALL_IN for u, v in ends):
            found.append(part.key)
    return found


def _standing(field: FieldConfig, radii: tuple) -> dict[str, str]:
    """Each assembly with a part above the floor that's over another's, if either moves: that
    other one."""
    placed = [
        (part.obj, part.key, part.obj.radius_in, radii[part.piece])
        for part in _placed(field)
        if part.obj.type == "obstacle"
    ]
    found: dict[str, str] = {}
    for above, key, _, moves in placed:
        if not above.bottom_in or key in found:
            continue
        for under, other, radius, under_moves in placed:
            if (
                other != key
                and (moves or under_moves)
                and under.bottom_in < above.bottom_in
                and math.dist(under.pos_in, above.pos_in) < radius
                and _distance_to(under, above.pos_in) < 0
            ):
                found[key] = other
                break
    return found


def _some(names) -> str:
    """The first few of some names, as a sentence has them: "'a', 'b' and 3 more"."""
    quoted = [repr(name) for name in names]
    if len(quoted) > 4:
        return f"{', '.join(quoted[:3])} and {len(quoted) - 3} more"
    return " and ".join(filter(None, [", ".join(quoted[:-1]), quoted[-1]]))
