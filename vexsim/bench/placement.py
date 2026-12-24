"""Seeded field construction for a benchmark trial, in inches."""

from __future__ import annotations

import math
from collections.abc import Iterator

from vexsim.bench.scenario import Randomize
from vexsim.config.field import FieldConfig, _distance_to
from vexsim.config.issues import ConfigIssue
from vexsim.core.rng import RngStreams

AT_WALL_IN = 0.1  # an obstacle whose edge comes this near a wall is against it


def _radii(field: FieldConfig, r: Randomize) -> tuple[float, float]:
    """How far an element, and a game piece, can be from its place."""
    tolerance = field.placement_tolerance_in
    return (
        tolerance if r.element_offset_in is None else r.element_offset_in,
        tolerance if r.piece_offset_in is None else r.piece_offset_in,
    )


def _placed(field: FieldConfig) -> Iterator[tuple]:
    """What has a place that varies: (element, the assembly it moves with, whether it's a game
    piece, the wall it's on)."""
    for i, obj in enumerate(field.elements):
        if obj.type == "autonomous_line":
            continue
        obstacle = obj.type == "obstacle"
        key = (obj.placement_group if obstacle else None) or obj.name or f"#{i}"
        yield obj, key, not obstacle or obj.placement == "piece", obj.wall if obstacle else None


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
    streams = RngStreams(seed, robot_seed=robot_seed)
    suffix = ".static" if r.fix_field_offsets else ""
    size = r.field_size_in
    if isinstance(size, tuple):
        size = float(streams.stream("field.size" + suffix).uniform(*size))
    dimensions = field.size_in if size is None else (size, size)
    element_radius, piece_radius = _radii(field, r)
    if not (size or r.field_xy_in or element_radius or piece_radius):
        return field, {}

    offsets, moved = {}, {}
    for obj, key, piece, wall in _placed(field):
        radius = piece_radius if piece else element_radius
        if key not in offsets:
            rng = streams.stream(f"field.offset.{key}{suffix}")
            if r.field_xy_in:
                # Preserve the original Gaussian model as a separate experiment.
                dx, dy = map(float, rng.normal(0, r.field_xy_in, size=2))
            elif wall in ("left", "right"):
                dx, dy = 0.0, float(rng.uniform(-radius, radius))
            elif wall:
                dx, dy = float(rng.uniform(-radius, radius)), 0.0
            else:
                # Uniform in area, so even the diagonal displacement is bounded.
                angle = rng.uniform(0, math.tau)
                distance = radius * math.sqrt(rng.random())
                dx, dy = distance * math.cos(angle), distance * math.sin(angle)
            offsets[key] = (dx, dy)
        dx, dy = offsets[key]

        def place(at, wall=wall, dx=dx, dy=dy) -> tuple[float, float]:
            x, y = _on_wall(at, wall, field, dimensions)
            return x + dx, y + dy

        update = {"pos_in": place(obj.pos_in)}
        if path := getattr(obj, "trajectory", ()):
            update["trajectory"] = tuple((t, *place((x, y))) for t, x, y in path)
        if not r.field_xy_in and any(
            abs(v) >= side / 2
            for at in (update["pos_in"], *(p[1:] for p in update.get("trajectory", ())))
            for v, side in zip(at, dimensions, strict=True)
        ):
            raise ValueError(f"field placement puts {key!r} outside the walls")
        moved[id(obj)] = obj.model_copy(update=update)

    elements = tuple(moved.get(id(obj), obj) for obj in field.elements)
    result = field.model_copy(update={"size_in": dimensions, "elements": elements})
    return result, {"size_in": dimensions, "offsets_in": offsets}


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

    walls = "(wall: left, right, top or bottom)"
    outside = _outside(field, sizes, radii)
    if names := outside.pop("field_size_in", None):
        said(
            "error",
            "randomize.field_size_in",
            f"with the walls {min(size[0] for size in sizes):g} in apart, {_some(names)} would be "
            f"outside them: say in the field which wall each is on {walls}, and it moves with it",
        )
    for option, names in outside.items():
        radius = radii[option == "piece_offset_in"]
        written = getattr(r, option) is not None  # or it's the field's own tolerance
        what = f"an offset of up to {radius:g} in"
        said(
            "error",
            f"randomize.{option}" if written else "field",
            f"{what if written else f'its placement_tolerance_in, {what},'} can put {_some(names)} "
            "outside the walls: make it smaller, or for a fixed object say in the field which "
            f"wall it's on {walls}, and it only slides along that wall",
        )
    blamed = {name for names in outside.values() for name in names}
    if loose := [key for key in _against_walls(field, radii, resized) if key not in blamed]:
        said(
            "warning",
            "field",
            f"{_some(loose)} will come away from the wall they're against: say in the field which "
            f"one each is on {walls}",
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


def _outside(field: FieldConfig, sizes: list, radii: tuple) -> dict[str, list[str]]:
    """The assemblies some seed could put outside the walls, by the option that would."""
    found: dict[str, list[str]] = {}
    for obj, key, piece, wall in _placed(field):
        option = "piece_offset_in" if piece else "element_offset_in"
        along = {"top": (1, 0), "bottom": (1, 0), "left": (0, 1), "right": (0, 1)}.get(wall, (1, 1))
        for size in sizes:
            for at in (obj.pos_in, *(point[1:] for point in getattr(obj, "trajectory", ()))):
                x, y = _on_wall(at, wall, field, size)
                room = size[0] / 2 - abs(x), size[1] / 2 - abs(y)
                by = None
                if min(room) <= 0:
                    by = "field_size_in"
                elif any(r <= radii[piece] for r, way in zip(room, along, strict=True) if way):
                    by = option
                if by and key not in found.setdefault(by, []):
                    found[by].append(key)
    return found


def _against_walls(field: FieldConfig, radii: tuple, resized: bool) -> list[str]:
    """The assemblies with an edge up against a wall that the field doesn't say they're on, of
    those that move, or whose wall does."""
    half_x, half_y = field.size_in[0] / 2, field.size_in[1] / 2
    found: list[str] = []
    for obj, key, piece, wall in _placed(field):
        if obj.type != "obstacle" or wall or key in found or not (resized or radii[piece]):
            continue
        x, y = obj.pos_in
        out = obj.radius_in
        ends = (
            [(x - out, y - out), (x + out, y + out)] if obj.shape == "circle" else obj.corners_in()
        )
        if any(abs(u) > half_x - AT_WALL_IN or abs(v) > half_y - AT_WALL_IN for u, v in ends):
            found.append(key)
    return found


def _standing(field: FieldConfig, radii: tuple) -> dict[str, str]:
    """Each assembly with a part above the floor that's over another's, if either moves: that
    other one."""
    placed = [
        (obj, key, obj.radius_in, radii[piece])
        for obj, key, piece, _ in _placed(field)
        if obj.type == "obstacle"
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
