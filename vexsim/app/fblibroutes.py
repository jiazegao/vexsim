"""FBLib's YAML routes, from before FBLib's routines were C++: what their steps were, which
only ``vexsim route convert`` (app/autons.py) reads, to write each as a routine.

A route with ``library: fblib`` had FBLib's motions under snake_case names (``move_to_point``),
their options under names of their own (``tolerance`` for ``targetTolerance``), and FBLib's
calls waited for their motions unless they said ``async: true``.
"""

from __future__ import annotations

from vexsim.app.routes import FBLIB, LEMLIB, Library, Motion, Option

# An FBLib route's options (``library: fblib``), in the
# order its params structs declare them, and its motions. Speeds are its drive commands (0 to
# 127), a tolerance is inches for a move and degrees for a turn, and a turn_to_point's offset
# is degrees clockwise of the point (180: its back to it). A path's (moveThrough's, which
# follows it with RAMSETE): how hard it steers back onto the path (b_bar) and how damped
# (zeta), how far ahead along the path its reference is (lookahead, in), whether its speed is
# profiled along the path and how fast that speeds up, slows down and corners (max_accel,
# in/s^2), how fast its output grows while the robot sits short of where it should be
# (settle_push, motor units a second), how much of the path's end is steered with the angular
# PID at the path ahead (approach, in; 0: RAMSETE's steering to the end), and the heading the
# path ends at.
FBLIB_OPTIONS: dict[str, Option] = {
    "forwards": Option("forwards", "bool", True),
    "direction": Option("direction", "direction", "shortest"),
    "b_bar": Option("bBar", "positive", 2),
    "zeta": Option("zeta", "ratio", 0.7),
    "max_speed": Option("maxSpeed", "speed", 127),
    "min_speed": Option("minSpeed", "speed", 0),
    "tolerance": Option("targetTolerance", "positive", None),
    "heading_tolerance": Option("headingTolerance", "positive", 2),
    "lookahead": Option("lookaheadDist", "positive", 2),
    "velocity_profile": Option("useVelocityProfile", "bool", True),
    "max_accel": Option("maxAccel", "positive", 100),
    "settle_push": Option("settlePush", "number", 100),
    "approach": Option("approachDist", "number", 12),
    "early_exit": Option("earlyExitRange", "number", 0),
    "lead": Option("lead", "number", 0.5),
    "lead_decay": Option("leadDecay", "number", 0),
    "offset": Option("offset", "angle", 0),
    "end_heading": Option("endHeading", "angle", None, second=True),
}
_FB_SPEEDS = ("max_speed", "min_speed", "tolerance")
FBLIB_MOTIONS: dict[str, Motion] = {
    "move_to_point": Motion(
        "moveToPoint", ("x", "y"), ("forwards", *_FB_SPEEDS, "early_exit"),
        params="MoveToPointParams",
    ),
    "move_distance": Motion(
        "moveDistance", ("inches",), ("forwards", *_FB_SPEEDS, "early_exit"),
        params="MoveDistanceParams",
    ),
    "turn_to_heading": Motion(
        "turnToHeading", ("theta",), ("direction", *_FB_SPEEDS), params="TurntoHeadingParams"
    ),
    "turn_to_point": Motion(
        "turnToPoint", ("x", "y"), ("direction", *_FB_SPEEDS, "offset"),
        params="TurnToPointParams",
    ),
    "swing_to_heading": Motion(
        "swingToHeading", ("theta",), ("direction", *_FB_SPEEDS), swing=True, params="SwingParams"
    ),
    "move_arc": Motion(
        "moveArc", ("x", "y", "radius"), ("forwards", *_FB_SPEEDS), params="ArcParams"
    ),
    "move_boomerang": Motion(
        "moveBoomerang", ("x", "y", "theta"),
        ("forwards", *_FB_SPEEDS, "heading_tolerance", "lead", "lead_decay"),
        params="BoomerangParams",
    ),
    # along a smooth path through points ([[x, y], ...], kept as x1, y1, x2, y2...), which
    # FBLib makes from where the robot is when the motion starts, and follows with RAMSETE
    "move_through": Motion(
        "moveThrough", ("points",),
        ("b_bar", "zeta", *_FB_SPEEDS, "heading_tolerance", "lookahead", "velocity_profile",
         "max_accel", "settle_push", "approach", "end_heading"),
        params="RAMSETEParams",
    ),
}  # fmt: skip


ROUTES = Library(
    FBLIB.key, FBLIB.title, FBLIB_MOTIONS, FBLIB_OPTIONS, FBLIB.directions, FBLIB.sides, False
)
READABLE = {LEMLIB.key: LEMLIB, ROUTES.key: ROUTES}  # what convert reads a route with
