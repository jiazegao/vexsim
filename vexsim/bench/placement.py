"""Seeded field construction for a benchmark trial, in inches."""

from __future__ import annotations

import math

from vexsim.bench.scenario import Randomize
from vexsim.config.field import FieldConfig
from vexsim.core.rng import RngStreams


def place_field(
    field: FieldConfig | None, r: Randomize, seed: int, robot_seed: int | None
) -> tuple[FieldConfig | None, dict]:
    """Move each named assembly once, independently of the order of other objects.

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
    element_radius = (
        field.placement_tolerance_in if r.element_offset_in is None else r.element_offset_in
    )
    piece_radius = field.placement_tolerance_in if r.piece_offset_in is None else r.piece_offset_in
    if not (size or r.field_xy_in or element_radius or piece_radius):
        return field, {}

    offsets = {}
    elements = []
    for i, obj in enumerate(field.elements):
        if obj.type == "autonomous_line":
            elements.append(obj)
            continue
        obstacle = obj.type == "obstacle"
        piece = not obstacle or obj.placement == "piece"
        wall = obj.wall if obstacle else None
        key = (obj.placement_group if obstacle else None) or obj.name or f"#{i}"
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
        x, y = obj.pos_in
        if wall in ("left", "right"):
            x += (dimensions[0] - field.size_in[0]) / 2 * (1 if wall == "right" else -1)
        elif wall:
            y += (dimensions[1] - field.size_in[1]) / 2 * (1 if wall == "top" else -1)
        pos = x + dx, y + dy
        if not r.field_xy_in and any(
            abs(v) >= side / 2 for v, side in zip(pos, dimensions, strict=True)
        ):
            raise ValueError(f"field placement puts {key!r} outside the walls at seed {seed}")
        elements.append(obj.model_copy(update={"pos_in": pos}))

    result = field.model_copy(update={"size_in": dimensions, "elements": tuple(elements)})
    return result, {"size_in": dimensions, "offsets_in": offsets}
