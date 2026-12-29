"""The V5RC Override (2026-27) field as the game's drawings and its field CAD have it:
examples/fields/v5rc_override.yaml, the head-to-head starting setup; v5rc_override_skills.yaml,
the same with no pins in the goals, as a Skills run starts; override_2026-27.yaml, head to head
with the toggles and the tape; and override_2026-27_no_pieces.yaml, that one with its pins, cups
and wall stacks off, to calibrate a robot on.

    python examples/scripts/make_override_field.py           writes them
    python examples/scripts/make_override_field.py --check   says whether they're as it writes them

Its numbers are the research's, docs/research/v5rc_override_field.md, each beside the section
of it that has it (section 2 is "Goals") and the source given there: [A7] and the like, a
sheet of the game manual's Appendix A ("ALL DIMENSIONS ARE IN INCHES"); [CAD], the official
field CAD, measured part by part; [GL], the manual's glossary. Positions are field-frame
inches from the center, +x toward the blue alliance's wall, +y toward the top wall
(docs/conventions.md), the frame 1239E's code uses.

What isn't one outline of one height is a few obstacles, each a band between its bottom_in
and its height_in (a distance sensor's beam sees a band only between the two), whose outline
is within TOLERANCE of the real one at every height in it: a goal's stand and base, and the
tiers of its frustum; a cup's rims and waist; a pin's ends, cones and flange. Collisions are in
plan: the robot meets each object's widest band.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

FIELDS = Path(__file__).resolve().parents[1] / "fields"
HEAD_TO_HEAD = FIELDS / "v5rc_override.yaml"
COMPETITION = FIELDS / "override_2026-27.yaml"
NO_PIECES = FIELDS / "override_2026-27_no_pieces.yaml"
SKILLS = FIELDS / "v5rc_override_skills.yaml"

TOLERANCE = 0.15  # in: a band's outline from the real one, at any height in it, at most
STEP = 0.01  # in: the heights bands are cut at (every profile's corners are on it)

# --- the field ---------------------------------------------------------------------------------

# Section 1: the portable perimeter, "~140.40" inside, wall to wall [A13]; the CAD's inside faces
# are at +-70.205. 1239E measured their field so, and their MCL map has it (FIELD_HALF_LENGTH).
SIZE = 140.4
WALL = SIZE / 2
# Section 1: the tile seams, 0, +-23.55 and +-47.09 [CAD: a pitch of 23.546]. The goals and most
# game objects stand on them.
T1, T2 = 23.55, 47.09

# --- goals (section 2) --------------------------------------------------------------------------

# In plan a square 2.808 from its center to each side, its corners cut by a circle of radius
# 3.225 about it [CAD; A7: 5.61 across, R3.22]: the base plate, 0.40 thick, and the stands under
# the neutral goals. Above the plate, an octagonal frustum 5.17 across its sides and 5.88 across
# its corners at the plate (2.586 and 2.939 from the center), narrowing 0.317 and 0.349 per inch
# up [CAD] for 2.60 in, to 3.52 and 4.06 across, then straight up 0.25 in to the goal's top: an
# alliance goal 3.25 tall [GL, A7], a short neutral one on a 2.52 stand (5.77), the center goal on
# a 5.52 stand (8.77).
BASE = (2.808, 3.225)  # side, corner: from the center
PLATE = 0.40
FRUSTUM = (2.586, 2.939)  # side, corner, at the plate's top
NARROWING = (0.317, 0.349)  # side, corner: per inch up
SLOPE, LIP = 2.60, 0.25  # the frustum's height, and the straight part above it
ARC_SEGMENTS = 3  # each cut corner as straight pieces, their ends on the arc: 0.013 in inside it
GOAL_TOLERANCE = TOLERANCE - 0.015  # (and so the straight pieces' 0.013 in with it)
RED, BLUE, BLACK = "#d50032", "#00a3e0", "#2b2b2b"  # PMS 199c and 299c [section 2]; black
# Section 2: the nine, each on a seam crossing, and its stand's height
GOALS = [
    ("red goal 1", (-T2, -T1), RED, 0.0),
    ("red goal 2", (-T1, -T2), RED, 0.0),
    ("blue goal 1", (T2, T1), BLUE, 0.0),
    ("blue goal 2", (T1, T2), BLUE, 0.0),
    ("neutral goal 1", (-T2, T1), BLACK, 2.52),
    ("neutral goal 2", (-T1, T2), BLACK, 2.52),
    ("neutral goal 3", (T2, -T1), BLACK, 2.52),
    ("neutral goal 4", (T1, -T2), BLACK, 2.52),
    ("center goal", (0.0, 0.0), BLACK, 5.52),
]

# --- pins and cups (sections 5 and 6) -----------------------------------------------------------

# Section 6 [A5, CAD]: a pin is 6.50 long and round, its radius from one end 0.70 for 0.64 in, a
# cone out to 1.175 at 2.87, its flange out to 1.58 at 3.20 to 3.30 and back to 1.175 at 3.63,
# then the same the other way. Its halves meet in the middle.
PIN_LENGTH = 6.50
PIN = [(0.0, 0.70), (0.64, 0.70), (2.87, 1.175), (3.20, 1.58), (3.30, 1.58), (3.63, 1.175),
       (5.86, 0.70), (6.50, 0.70)]  # fmt: skip
# Section 5 [A6, CAD]: a cup is 6.50 tall and round: 1.579 at each end, a flared lip in to 1.42
# by 0.37 from the end, then straight in to 1.16 at mid-height, where its two halves meet: one
# clear, one dark grey (PMS 425c).
CUP_HEIGHT, CUP_JOINT = 6.50, 3.24
CUP = [(0.0, 1.579), (0.37, 1.42), (3.24, 1.16), (6.13, 1.42), (6.50, 1.579)]
YELLOW, GREY, CLEAR = "#e8b90f", "#54585a", "#c5d1da"  # a pin's yellow half; a cup's halves
# Section 2: a pin standing in a goal goes from 3.17 below the goal's top; section 7, one
# standing in a cup from 3.36 up (its flange in the cup's lip).
PIN_IN_GOAL, PIN_IN_CUP = 3.17, 3.36
# Section 7 [CAD]: a cluster's four pins lie on the floor, pointing away from its cup along +-x
# and +-y, from 1.33 in from its center (their flanges 4.58 out), 0 to 2.94 in up; so their
# cones, round their axis halfway up, from 0.30 to 2.65.
LYING_FROM, LYING_TOP = 1.33, 2.94
CONE_BOTTOM, CONE_TOP = 0.30, 2.65

# --- loaders (section 3) ------------------------------------------------------------------------

# Two at each alliance's wall (red -x, blue +x), their centerlines 58.76 from the x axis [A10],
# lowered, as the CAD and Q&A 3205 have them at the start [CAD, A9]: a black channel bracket on
# the wall, 1.30 out from its face and 4.66 wide, 0.16 to 12.56 up; the body's bottom piece, 0.30
# to 3.40 up, out to 2.5 from the wall, 4.2 wide there narrowing to 3.5; and its clear tube above,
# 3.40 to 14.70 up, a trapezoid 4.24 wide 0.64 from the wall narrowing to 2.69 at 3.74 from it.
# The tube's corners are given from the footprint's middle, 1.87 from the wall (toward it, along
# it), as on the +x wall.
LOADER_Y = 58.76
LOADER_MIDDLE = 1.87
BRACKET = (0.65, (1.30, 4.66), 0.16, 12.56)  # its middle from the wall, its size, bottom, top
BOTTOM_PIECE = ([(1.87, -2.1), (1.87, 2.1), (-0.63, 1.75), (-0.63, -1.75)], 0.30, 3.40)
TUBE = ([(1.23, -2.12), (1.23, 2.12), (-1.87, 1.345), (-1.87, -1.345)], 3.40, 14.70)

# --- the game objects' places (section 7) -------------------------------------------------------

# The 12 inside the field, in the order 1239E's MCL map lists its pins and cups (pins_and_cups in
# include/custom/configs.hpp), the order its code names them in to vexsim ("pin or cup i"), each
# the real one nearest the map's: a cluster (a clear-up cup with four pins lying round it), a
# clear-up cup with a yellow pin standing in it, or one with a red and blue pin.
INTERIOR = [
    ("cluster", (-T2, T2)),  # the map's (-47.5, 47.5)
    ("cluster", (-T1, T1)),  # (-23.5, 23.5)
    ("yellow pin", (T2, T2)),  # (47.5, 47.5)
    ("yellow pin", (T1, T1)),  # (23.5, 23.5)
    ("yellow pin", (-T2, -T2)),  # (-47.5, -47.5)
    ("yellow pin", (-T1, -T1)),  # (-23.5, -23.5)
    ("cluster", (T2, -T2)),  # (47.5, -47.5)
    ("cluster", (T1, -T1)),  # (23.5, -23.5)
    ("red and blue pin", (0.0, T1)),  # (0, 23.5)
    ("red and blue pin", (0.0, -T1)),  # (0, -23.5)
    ("red and blue pin", (T1, 0.0)),  # (23.5, 0)
    ("red and blue pin", (-T1, 0.0)),  # (-23.5, 0)
]
# The eight wall stacks: three grey-up cups in a row along a wall, touching, their centers 68.63
# from the field's center (1.58 from the wall), the middle one at +-23.55 along it and the others
# 3.16 to each side, and a yellow pin standing in the middle one.
STACK_OUT, STACK_SPACING = 68.63, 3.16
# The alliance goals, by the order of MCL's alliance_bases (0 leftmost, 1 downmost, 2 rightmost,
# 3 upmost), the order the code names a pin scored on one in ("scored alliance base i")
SCORED = [(-T2, -T1), (-T1, -T2), (T2, T1), (T1, T2)]
ALLIANCE_TOP = PLATE + SLOPE + LIP

# --- as 1239E's sensors see them (PLAN.md section 21, phases 25.6 and 25.7) ----------------------

# Phase 25.7: each kind of object's reflectivity, against a wall's, from the median object sizes
# the team's logs have for it (walls 89, wall stacks 58, loaders 49, pins and cups 37, alliance
# bases 20); the neutral and center goals weren't measured, and are a wall's.
REFLECTIVITY = {"wall stack": 0.65, "loader": 0.55, "pin or cup": 0.42, "alliance goal": 0.22}
# Phase 25.6: on the team's bench a wall stack's cups read at 12 in and were lost at 24 in
SEEN_WITHIN = 18.0


# --- shapes ------------------------------------------------------------------------------------


def along(knots: list[tuple[float, float]], z: float) -> float:
    """The value at ``z`` of a profile through ``knots`` ((z, value), z rising), straight
    between them."""
    for (z0, v0), (z1, v1) in zip(knots, knots[1:], strict=False):
        if z <= z1 + 1e-9:
            return v1 if z1 == z0 else v0 + (v1 - v0) * (z - z0) / (z1 - z0)
    return knots[-1][1]


def bands(profile, low: float, high: float, tolerance: float = TOLERANCE):
    """Heights ``low`` to ``high`` cut into as few bands as can be, each as long as it can be from
    the one below, in which every value of ``profile`` (a tuple, by height) stays within
    ``tolerance`` of the band's own: halfway between the least and the most it is there.
    (bottom, top, values) for each, lowest first. The profiles are straight between corners on
    the STEP grid, so their least and most are at its heights."""
    steps = round((high - low) / STEP)
    heights = [round(low + k * STEP, 6) for k in range(steps + 1)]
    values = [profile(h) for h in heights]
    out, i = [], 0
    while i < steps:
        least, most, j = values[i], values[i], i
        while j < steps:
            low_, high_ = (tuple(f(a, b) for a, b in zip(m, values[j + 1], strict=True))
                           for f, m in ((min, least), (max, most)))  # fmt: skip
            if any(b - a > 2 * tolerance + 1e-9 for a, b in zip(low_, high_, strict=True)):
                break
            least, most, j = low_, high_, j + 1
        if j == i:
            raise ValueError(f"the profile changes by more than {2 * tolerance} in one step")
        middle = tuple((a + b) / 2 for a, b in zip(least, most, strict=True))
        out.append((heights[i], heights[j], middle))
        i = j
    return out


def cut_square(side: float, corner: float) -> list[tuple[float, float]]:
    """A square ``side`` from its center to each side, its corners cut by a circle of radius
    ``corner`` about the center: its corners, counter-clockwise from the +x side's lower end, each
    cut corner ARC_SEGMENTS straight pieces whose ends are on the circle."""
    start = math.atan2(math.sqrt(corner**2 - side**2), side)  # where the +x side meets the circle
    points = []
    for quarter in range(4):
        for k in range(ARC_SEGMENTS + 1):
            angle = quarter * math.pi / 2 + start + (math.pi / 2 - 2 * start) * k / ARC_SEGMENTS
            points.append((corner * math.cos(angle), corner * math.sin(angle)))
    return [points[-1], *points[:-1]]  # (the +x side's lower end first)


def element(name: str, at, **keys) -> dict:
    """An obstacle, its keys in the order they're written."""
    return {"type": "obstacle", "name": name, "pos_in": at, **keys}


def circle(name, at, radius, bottom, top, color, **more) -> dict:
    return element(name, at, shape="circle", diameter_in=2 * radius, bottom_in=bottom,
                   height_in=top, color=color, **more)  # fmt: skip


def polygon(name, at, points, bottom, top, color, heading=0.0, **more) -> dict:
    return element(name, at, shape="polygon", points_in=points, heading_deg=heading,
                   bottom_in=bottom, height_in=top, color=color, **more)  # fmt: skip


# --- objects -----------------------------------------------------------------------------------


def goal(name, at, color, stand, **more) -> list[dict]:
    """A goal: its stand and base plate (one outline, so one band), then its frustum's tiers to
    its top."""
    plate_top = stand + PLATE
    top = plate_top + SLOPE + LIP

    def frustum(height: float) -> tuple[float, float]:
        rise = min(height - plate_top, SLOPE)
        return tuple(start - per * rise for start, per in zip(FRUSTUM, NARROWING, strict=True))

    parts = [polygon(name, at, cut_square(*BASE), 0.0, plate_top, color, **more)]
    for bottom, high, (side, corner) in bands(frustum, plate_top, top, GOAL_TOLERANCE):
        parts.append(polygon(name, at, cut_square(side, corner), bottom, high, color, **more))
    return parts


def pin(name, at, bottom, colors, seen_from=0.0, **more) -> list[dict]:
    """A pin standing upright from ``bottom`` up, in bands from ``seen_from`` up (what's lower is
    inside a goal, which hides it); ``colors``: its lower half's and its upper half's."""
    start = max(0.0, round(seen_from - bottom, 6))
    parts = []
    for low, high, (radius,) in bands(lambda z: (along(PIN, z),), start, PIN_LENGTH):
        color = colors[(low + high) / 2 >= PIN_LENGTH / 2]
        parts.append(circle(name, at, radius, bottom + low, bottom + high, color, **more))
    return parts


def cup(name, at, lower, upper, **more) -> list[dict]:
    """A cup on the floor, each half in its bands: ``lower`` and ``upper``, their colors."""
    parts = []
    for low, high, color in ((0.0, CUP_JOINT, lower), (CUP_JOINT, CUP_HEIGHT, upper)):
        for bottom, top, (radius,) in bands(lambda z: (along(CUP, z),), low, high):
            parts.append(circle(name, at, radius, bottom, top, color, **more))
    return parts


def lying_pin(name, center, heading, **more) -> list[dict]:
    """A pin lying on the floor, pointing away from ``center`` (``heading`` degrees), from
    LYING_FROM out. In plan its side, which a cone, the flange and a cone make: convex each, the
    three together not (the flange stands out between the cones). A cone's straight edge runs to
    its end, where the pin is a little narrower for 0.64 in (0.11 in at most)."""
    pieces = [
        ([(0.0, 0.70), (2.87, 1.175)], CONE_BOTTOM, CONE_TOP),
        ([(2.87, 1.175), (3.20, 1.58), (3.30, 1.58), (3.63, 1.175)], 0.0, LYING_TOP),
        ([(3.63, 1.175), (6.50, 0.70)], CONE_BOTTOM, CONE_TOP),
    ]
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    parts = []
    for edge, bottom, top in pieces:
        middle = (edge[0][0] + edge[-1][0]) / 2
        out = LYING_FROM + middle  # its middle, from the cluster's center
        at = (center[0] + c * out, center[1] + s * out)
        points = [(z - middle, -w) for z, w in edge] + [(z - middle, w) for z, w in edge[::-1]]
        parts.append(polygon(name, at, points, bottom, top, YELLOW, heading, **more))
    return parts


def loader(name, side, y, color, **more) -> list[dict]:
    """A loader, lowered, on the -x wall (``side`` -1) or the +x one (+1): its bracket, its
    bottom piece and its tube, ``color`` (its alliance's: its cap, as it looks from above)."""
    out, size, bottom, top = BRACKET
    at = (side * (WALL - out), y)
    parts = [element(name, at, shape="rect", size_in=size, bottom_in=bottom, height_in=top,
                     color=BLACK, **more)]  # fmt: skip
    middle = (side * (WALL - LOADER_MIDDLE), y)
    heading = 0.0 if side > 0 else 180.0
    for (points, low, high), fill in ((BOTTOM_PIECE, GREY), (TUBE, color)):
        parts.append(polygon(name, middle, points, low, high, fill, heading, **more))
    return parts


# --- the field ---------------------------------------------------------------------------------


def interior(index: int, kind: str, at) -> list[dict]:
    """One of the 12 objects inside the field: a cup with what's in it or round it, which the
    robot code takes away by its name, "pin or cup <index>"."""
    name = f"pin or cup {index}"
    common = {"solid": False, "changes": True, "reflectivity": REFLECTIVITY["pin or cup"]}
    parts = cup(name, at, GREY, CLEAR, **common)  # clear side up
    if kind == "cluster":
        for heading in (0.0, 90.0, 180.0, 270.0):
            parts += lying_pin(name, at, heading, **common)
    else:
        # (lower half, upper half): a red and blue pin has its blue half up at (0, 23.55) and
        # (23.55, 0), its red half up at (0, -23.55) and (-23.55, 0) [section 7, FO-2]
        if kind == "yellow pin":
            colors = (YELLOW, YELLOW)
        else:
            colors = (RED, BLUE) if at[0] + at[1] > 0 else (BLUE, RED)
        parts += pin(name, at, PIN_IN_CUP, colors, **common)
    return parts


def stack(wall: str, offset: float) -> list[dict]:
    """A wall stack: three grey-up cups along ``wall`` (top, bottom, right or left), the middle one
    ``offset`` along it, which a yellow pin stands in."""
    name = f"{wall} wall stack at {offset:+g}".replace("+", "")
    sign = 1.0 if wall in ("top", "right") else -1.0

    def place(along_wall: float) -> tuple[float, float]:
        if wall in ("top", "bottom"):
            return (along_wall, sign * STACK_OUT)
        return (sign * STACK_OUT, along_wall)

    cups = {"solid": False, "seen_within_in": SEEN_WITHIN,
            "reflectivity": REFLECTIVITY["wall stack"]}  # fmt: skip
    parts = []
    for k in (-1, 0, 1):
        parts += cup(name, place(offset + k * STACK_SPACING), CLEAR, GREY, **cups)  # grey side up
    pin_keys = {"solid": False, "reflectivity": REFLECTIVITY["pin or cup"]}
    return parts + pin(name, place(offset), PIN_IN_CUP, (YELLOW, YELLOW), **pin_keys)


def elements(skills: bool) -> list[tuple[str | None, list[dict]]]:
    """The field's elements, in sections (a comment, then its elements). For skills, no pins
    stand in the goals at the start [section 7]."""
    sections = []
    goals = []
    for name, at, color, stand in GOALS:
        more = {"reflectivity": REFLECTIVITY["alliance goal"]} if stand == 0 else {}
        goals += goal(name, at, color, stand, **more)
    sections.append(("Goals [section 2]: each one's stand and base plate, then the tiers of its "
                     "frustum up to its top; solid", goals))  # fmt: skip
    if not skills:
        pins = []
        for name, at, _, stand in GOALS[4:]:
            goal_top = stand + PLATE + SLOPE + LIP
            pins += pin(f"pin on {name}", at, goal_top - PIN_IN_GOAL, (YELLOW, YELLOW),
                        seen_from=goal_top, solid=False,
                        reflectivity=REFLECTIVITY["pin or cup"])  # fmt: skip
        sections.append(("A yellow pin standing in each neutral goal, above its top [section 7]",
                         pins))  # fmt: skip
    loaders = []
    for name, side, color in (("red loader", -1.0, RED), ("blue loader", 1.0, BLUE)):
        for k, y in enumerate((-LOADER_Y, LOADER_Y), start=1):
            loaders += loader(f"{name} {k}", side, y, color, reflectivity=REFLECTIVITY["loader"])
    sections.append(("Loaders, lowered [section 3]: the bracket, the bottom piece, the tube; solid",
                     loaders))  # fmt: skip
    sections.append(("The 12 game objects inside the field [section 7], by the names 1239E's code "
                     "takes them away by, in its MCL map's order", []))  # fmt: skip
    for index, (kind, at) in enumerate(INTERIOR):
        sections.append((f"pin or cup {index}: a {_kind(kind)} at ({at[0]:g}, {at[1]:g})",
                         interior(index, kind, at)))  # fmt: skip
    stacks = []
    for wall in ("top", "bottom", "right", "left"):
        for offset in (-T1, T1):
            stacks += stack(wall, offset)
    sections.append(("Wall stacks [section 7]: three grey-up cups, seen within 18 in, and the "
                     "pin in the middle one", stacks))  # fmt: skip
    scored = []
    for index, at in enumerate(SCORED):
        scored += pin(f"scored alliance base {index}", at, ALLIANCE_TOP - PIN_IN_GOAL,
                      (YELLOW, YELLOW), seen_from=ALLIANCE_TOP, solid=False, present=False,
                      changes=True, reflectivity=REFLECTIVITY["alliance goal"])  # fmt: skip
    sections.append(("A pin scored on each alliance goal, once the code says so: by MCL's "
                     "alliance_bases' order (0 leftmost, 1 downmost, 2 rightmost, 3 upmost)",
                     scored))  # fmt: skip
    for _, parts in sections:
        for part in parts:
            part.update(moves_with(part["name"]))
    return sections


def moves_with(name: str) -> dict:
    """What an object moves with when a benchmark varies the layout (docs/override.md): the wall
    it's on, the goal it stands on, or its own as a game object."""
    supports = {at: goal_name for goal_name, at, _, _ in GOALS}
    if name.startswith("pin on "):
        return {"placement_group": name.removeprefix("pin on ")}
    if name.startswith("scored alliance base "):
        return {"placement_group": supports[SCORED[int(name.split()[-1])]]}
    if name.startswith("pin or cup "):
        return {"placement": "piece"}
    if "wall stack" in name:
        return {"placement": "piece", "wall": name.split()[0]}
    if "loader" in name:
        return {"wall": "left" if name.startswith("red") else "right"}
    return {}


def _kind(kind: str) -> str:
    return {
        "cluster": "cluster, a clear-up cup with four pins lying round it",
        "yellow pin": "clear-up cup with a yellow pin standing in it",
        "red and blue pin": "clear-up cup with a red and blue pin standing in it",
    }[kind]


# --- the YAML ----------------------------------------------------------------------------------

DEFAULTS = {"heading_deg": 0.0, "bottom_in": 0.0, "solid": True, "present": True,
            "changes": False, "reflectivity": 1.0}  # fmt: skip
ORDER = ("type", "name", "shape", "pos_in", "size_in", "diameter_in", "points_in", "heading_deg",
         "bottom_in", "height_in", "solid", "present", "changes", "seen_within_in", "color",
         "reflectivity", "placement", "placement_group", "wall", "role", "length_in",
         "width_in")  # fmt: skip


def number(value: float) -> str:
    text = f"{round(value, 3) + 0.0:.3f}".rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


def written(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return number(value)
    if isinstance(value, (list, tuple)):
        return "[" + ", ".join(written(v) for v in value) + "]"
    if value.startswith("#"):
        return f'"{value}"'
    return value


def line(obstacle: dict) -> str:
    defaults = {} if obstacle["type"] == "autonomous_line" else DEFAULTS
    keys = [k for k in ORDER if k in obstacle and obstacle[k] != defaults.get(k, object())]
    return "  - {" + ", ".join(f"{k}: {written(obstacle[k])}" for k in keys) + "}"


HEADER = """\
{title}
# Written by examples/scripts/make_override_field.py: change that and run it, not this file.
# Its numbers are the game manual's drawings (Appendix A) and the official field CAD's, as
# docs/research/v5rc_override_field.md has them; the script says where each one comes from.
#
# Each real object is a few obstacles, each a band between its bottom_in and its height_in,
# within 0.15 in of the real outline at every height in it: a goal's stand or base and the tiers
# of its octagonal frustum (its cut corners three straight pieces each), a cup's rims and waist,
# a pin's ends, cones and flange. A distance sensor's beam sees a band only between its bottom and
# its top; the robot meets an object's widest band, in plan.
#
# - 140.4 in between the walls: the portable perimeter, as 1239E measured theirs and their MCL
#   map has it.
# - The 9 goals, solid (fixed, and far too tall to drive over): red, blue, and black for the
#   neutral ones and the center's.
{pins}
# - The 4 loaders, lowered, as the CAD and the Q&A have them at the start (the manual doesn't
#   say): the bracket on the wall, the bottom piece and the tube above it, solid. A tube is drawn
#   in its alliance's color, as its cap shows from above.
# - The 12 game objects inside the field and the 8 wall stacks: the real robot picks them up and
#   pushes them, which vexsim's mechanisms can't, so each is fixed and not solid: the sensors see
#   it and the robot drives through it. The 12 are named as 1239E's code takes them away, "pin or
#   cup <i>" in its MCL map's order, each the real object nearest the map's, every part of it of
#   that name (changes: true).
# - A pin on each alliance goal once the code says it scored there ("scored alliance base <i>",
#   by MCL's order; not there at the start).
# - Left out: the 4 toggles, which are above 10.6 in and outside the walls' inside face; the
#   tape lines; the match loads and preloads, which start outside the field.
#
# As 1239E's distance sensors see them (PLAN.md section 21, phases 25.6 and 25.7): each kind of
# object's reflectivity, from the median object size the team's logs have for it (wall stacks 0.65,
# loaders 0.55, pins and cups 0.42, alliance goals and the pins scored on them 0.22; the neutral and
# center goals weren't measured, and are a wall's); and the wall stacks' cups seen only within 18
# in. That cutoff is kept: on the team's bench the cups read at 12 in and were lost at 24, which
# their shapes alone don't do, and past it a beam reaches the pin in the middle cup where the pin is
# at its height (from 3.36 in up: 2.4 in from the wall at the bench's 5.0 in, 2.7 at the six-bar's
# 5.5, where the bench read 2.6), and the wall below.
#
# Not known, as the research says: whether the loaders start lowered; how lying pins lie (flat,
# here); and the heights of parts inside one another, from the CAD (molded parts may differ by
# 0.1 in). A red and blue pin has its blue half up on the blue side of the field's diagonal, at
# (0, 23.55) and (23.55, 0), and its red half up at (0, -23.55) and (-23.55, 0) (section 7).
#
version: 1
name: {name}
size_in: [{size}, {size}]
elements:
"""


NO_PIECES_HEADER = """\
# The V5RC Override (2026-27) field with its pins, cups and wall stacks taken off: for calibrating
# a robot on (vexsim calibration program). The real field has to match: take every pin and cup off
# it, those on the goals and along the walls too, and leave the goals, loaders and toggles.
# Written by examples/scripts/make_override_field.py: change that and run it, not this file.
#
# On the field as a match starts (override_2026-27.yaml) the pieces are obstacles to the plan. For
# 1239E's six-bar it finds no spot there for the push or the distance sweeps, and one for the
# straight and the arc only at 55% of their speed. Here every test fits, at full speed.
#
# Everything here is as in override_2026-27.yaml, whose notes say where its numbers come from.
version: 1
name: Override 2026-27 without pins and cups
size_in: [{size}, {size}]
"""


def field_text(skills: bool) -> str:
    pins = (
        "# - No pin stands in a goal: a Skills run starts with none there."
        if skills
        else "# - A yellow pin standing in each neutral goal: its part above the goal's top."
    )
    title = (
        "# The V5RC Override (2026-27) field for Skills: as head to head (v5rc_override.yaml),\n"
        "# but with no pins in the goals at the start, as the game's Skills rules have it."
        if skills
        else "# The V5RC Override (2026-27) field, head to head, as it starts."
    )
    text = HEADER.format(
        title=title,
        pins=pins,
        name="V5RC Override (2026-27), skills" if skills else "V5RC Override (2026-27)",
        size=number(SIZE),
    )
    for comment, parts in elements(skills):
        text += f"  # {comment}\n"
        text += "".join(line(part) + "\n" for part in parts)
    return text


def competition_text() -> str:
    """The match CAD with the Appendix A8/A11 perimeter and floor markings.

    See docs/override.md for the plan-view approximations and placement model.
    """
    text = field_text(False).split("elements:\n", 1)[0]
    before, after = text.split("# - Left out:", 1)
    text = (
        before
        + (
            "# - Four wall toggles and the tape markings are included. Match loads and preloads\n"
            "#   start outside the field. See docs/override.md for the approximations.\n"
        )
        + after.split("\n", 2)[2]
    )
    text = text.replace(
        "name: V5RC Override (2026-27)", "name: Override 2026-27 with tape and toggles"
    )
    return text + competition_elements()


def no_pieces_text() -> str:
    """The competition field without its pins, cups and wall stacks, for a calibration session."""
    return NO_PIECES_HEADER.format(size=number(SIZE)) + competition_elements(pieces=False)


def competition_elements(pieces: bool = True) -> str:
    """The competition field from its placement tolerance down, with or without its pieces."""
    text = (
        "# GPS strip follows Skills mode unless gps_strip is set explicitly.\n"
        "placement_tolerance_in: 1.0\n"
        "elements:\n"
    )
    for comment, parts in elements(False):
        # The goals and loaders are solid; the pieces, which the robot drives through, aren't.
        if not pieces and not any(part.get("solid", True) for part in parts):
            continue
        text += f"  # {comment}\n"
        text += "".join(line(part) + "\n" for part in parts)

    # Represent the innermost 0.10 in of the brackets along the bar, above low sensors.
    text += "  # Mid-wall toggles, including their end brackets [A8, CAD]\n"
    for wall, x, y, angle in (
        ("left", -1, 0, 90),
        ("right", 1, 0, 90),
        ("bottom", 0, -1, 0),
        ("top", 0, 1, 0),
    ):
        pos = (x * (WALL - 0.05), y * (WALL - 0.05))
        text += (
            line(
                dict(
                    type="obstacle",
                    name=f"{wall} toggle",
                    wall=wall,
                    shape="rect",
                    pos_in=pos,
                    size_in=(26, 0.10),
                    heading_deg=angle,
                    bottom_in=10.67,
                    height_in=14.35,
                    color=YELLOW,
                )
            )
            + "\n"
        )

    def tape(name, role, a, b, color="#ffffff", width=1.0):
        dx, dy = b[0] - a[0], b[1] - a[1]
        segment = dict(
            type="autonomous_line",
            name=name,
            role=role,
            pos_in=((a[0] + b[0]) / 2, (a[1] + b[1]) / 2),
            heading_deg=math.degrees(math.atan2(dy, dx)),
            length_in=math.hypot(dx, dy),
            width_in=width,
            color=color,
        )
        # Obstacle headings default to zero, line headings to 90.
        return line(segment) + "\n"

    text += "  # Autonomous Line and Midfield [A11]. The divider runs to the diamond.\n"
    for side, name in ((1, "SE"), (-1, "NW")):
        text += tape(
            "autonomous line " + name,
            "divider",
            (side * T1 / 2, -side * T1 / 2),
            (side * WALL, -side * WALL),
            width=2.5,
        )
    corners = [(0, T1), (T1, 0), (0, -T1), (-T1, 0)]
    for i, a in enumerate(corners):
        text += tape(f"midfield {i + 1}", "midfield", a, corners[(i + 1) % 4])
    text += "  # Load Zone tape at each loader, two legs per corner [A11]\n"
    for side, alliance, color in ((-1, "red", RED), (1, "blue", BLUE)):
        for i, end in enumerate((-1, 1), start=1):
            name = f"{alliance} load zone {i}"
            x, y = side * T2, end * (T1 + T2) / 2
            text += tape(name + " vertical", "load_zone", (x, y), (x, end * WALL), color)
            text += tape(name + " horizontal", "load_zone", (x, y), (side * WALL, y), color)
    return text


def fields() -> dict[Path, str]:
    """Each field file and the text this writes for it."""
    return {
        HEAD_TO_HEAD: field_text(False),
        SKILLS: field_text(True),
        COMPETITION: competition_text(),
        NO_PIECES: no_pieces_text(),
    }


def main(argv: list[str]) -> int:
    if "--check" in argv:
        stale = [
            p for p, text in fields().items() if not p.is_file() or p.read_text("utf-8") != text
        ]
        for path in stale:
            print(f"{path.name} isn't as make_override_field.py writes it: run it")
        return 1 if stale else 0
    for path, text in fields().items():
        path.write_text(text, encoding="utf-8", newline="\n")
        print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
