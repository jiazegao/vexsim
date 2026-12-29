"""Autonomous routes (phase 13): a route file, read and checked, and what its runner reads.

A route is a YAML file in a PROS project's ``routes/`` folder (PLAN.md section 15): its
name, the robot and field it's drawn and simulated with (paths relative to the file), its
start pose (the routine's ``chassis.setPose``), the headers its functions come from, and
its steps. Numbers are in LemLib's convention, as the robot's code has them: inches, and
theta in degrees clockwise from +y.

```yaml
version: 1
name: Left start
robot: ../../../robots/lemlib_example.yaml
start: [60, 0, 90]
functions: [include/custom/util_funcs.hpp]
steps:
  - {call: moveForward, args: {inches: -10, timeout: 800}}
  - {turn_to_heading: 270, timeout: 800, max_speed: 100, async: true}
  - {move_to_point: [14, 0], timeout: 1000, max_speed: 60}
  - {call: startIntake}
  - {wait: 100}
```

A step is a LemLib 0.5 motion (``MOTIONS``, with its timeout, ``OPTIONS`` and ``async``), one
of vexsim's own (bridge/cpp/motions: ``move_arc`` and ``ramsete``, which drive with a model of
the drive that the route's ``drive:`` section may give, else vexsim's for the robot), a
pause (``wait`` ms, ``wait_until`` inches or degrees along the motion before it,
``wait_until_done``) or a ``call`` of one of the team's functions (bridge/functions.py),
its arguments by parameter name.

```yaml
  - {move_arc: [18, 90], timeout: 3200}           # 90 degrees clockwise, on an 18 in radius
  - {ramsete: [[24, 24], [48, 0]], timeout: 5000, end_heading: 90, max_velocity: 50}
```

A route's motions are LemLib's. In a project that holds FBLib a routine is C++, read into
this same model from its project's auton file (app/cppread.py: a ``Route`` whose steps carry
FBLib's API as its headers declare it) and run by its name (``run_routine``). A route that
says ``library: fblib`` is one from before that: reading it says so, and vexsim route
convert writes it into its project as a routine (app/autons.py's ``convert``).

``read_route`` reads a route's data, each problem at its place (a dotted location, as
configs have them: ``steps[2].timeout``); ``check_route`` checks it against its project,
robot and field; ``check_text`` does both for the browser's editor, each issue at its line;
``runner_input`` writes the steps as vexsim's route runner reads them (bridge/runner.py).
"""

from __future__ import annotations

import dataclasses
import difflib
import json
import math
import os
import re
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from vexsim.config.issues import ConfigIssue

if TYPE_CHECKING:
    from vexsim.app.runspec import RunSpec

VERSION = 1
FOLDER = "routes"  # a project's routes are in <project>/routes/*.yaml
AUTONOMOUS_S = 15.0  # a match's autonomous period, which a route's time is measured against
PATH_MS = 20  # how often a route's run notes where the robot is
LAG_IN = 2.0  # how far behind its plan a motion of vexsim's is once the plan slows (Drive::maxLead)


class Code(str):
    """A value kept as the C++ text it is written as (``BACK_TO``, ``ms + 50``): a routine
    read from C++ has one where an argument isn't a number, a bool or an enum's value. It can
    be edited as text, but not dragged."""

    __slots__ = ()

    def __repr__(self) -> str:
        return f"Code({str.__repr__(self)})"


Value = int | float | bool | str


def is_number(value: object) -> bool:
    """A number a step can draw or compute with (not a bool, and not ``Code``)."""
    return isinstance(value, int | float) and not isinstance(value, bool)


@dataclass(frozen=True)
class Option:
    field: str  # the field of the library's params struct (vexsim's, for its own motions)
    kind: str  # "bool", "number", "speed", "direction", "positive", "ratio" or "angle"
    default: Value | None  # the library's; None: its motion's own, or the drive model's
    # it is a field of the motion's second struct (FBLib's moveThrough takes RAMSETEParams,
    # then PathParams: how its path is shaped)
    second: bool = False


# A motion's options, in the order LemLib's params structs declare them (an export writes
# them as designated initializers, which must keep that order)
OPTIONS: dict[str, Option] = {
    "forwards": Option("forwards", "bool", True),
    "horizontal_drift": Option("horizontalDrift", "number", 0),
    "lead": Option("lead", "number", 0.6),
    "direction": Option("direction", "direction", "auto"),
    "max_speed": Option("maxSpeed", "speed", 127),
    "min_speed": Option("minSpeed", "speed", 0),
    "early_exit": Option("earlyExitRange", "number", 0),
    # vexsim's own motions': the speed (in/s) and acceleration (in/s^2) they plan within, and
    # the heading a path ends at (degrees)
    "max_velocity": Option("maxVelocity", "positive", None),
    "max_accel": Option("maxAccel", "positive", None),
    "end_heading": Option("endHeading", "angle", None),
    "b_bar": Option("bBar", "positive", 2),
    "zeta": Option("zeta", "positive", 0.7),
    "settle": Option("settle", "bool", True),
    "time_scaling": Option("timeScaling", "bool", True),
    "max_lateral_accel": Option("maxLateralAccel", "positive", None),
    "max_volts": Option("maxVolts", "positive", 10.5),
    "start_velocity": Option("startVelocity", "number", None),
    "end_velocity": Option("endVelocity", "number", 0),
    "c2": Option("c2", "bool", False),
    "ltv": Option("ltv", "bool", True),  # (False, or a gain above: RAMSETE tracks it)
}
DIRECTIONS = {"cw": "CW_CLOCKWISE", "ccw": "CCW_COUNTERCLOCKWISE", "auto": "AUTO"}
SIDES = {"left": "LEFT", "right": "RIGHT"}


@dataclass(frozen=True)
class Motion:
    method: str  # the Chassis method (vexsim::Motions', for its own)
    target: tuple[str, ...]  # what the step's own key holds: x, y (and theta), or theta...
    options: tuple[str, ...]
    swing: bool = False  # it takes a locked side
    whole_speeds: bool = False  # its params struct takes speeds as ints
    own: bool = False  # one of vexsim's own (bridge/cpp/motions), not LemLib's
    params: str = ""  # its params struct (vexsim's own: a project's older copy can lack fields)
    # A motion read from FBLib's headers (bridge/fblib_api.py): its params structs' fields,
    # each by the name a step keeps it under, with its default for this motion (a turn's
    # tolerance isn't a move's); and whether it's a turn (to face its point)
    fields: tuple[tuple[str, Option], ...] = ()
    turn: bool = False
    # its params structs, by their parameters' names, each with the names of its fields
    structs: tuple[tuple[str, tuple[str, ...]], ...] = ()

    @property
    def shape(self) -> str:
        """What its own key holds: a ``point``, a ``pose``, a ``heading``, a ``distance``, an
        ``arc`` (radius, degrees), an ``arc_to`` (a point and a radius), a ``path`` (points it
        goes through) or ``poses`` (FBLib's moveRAMSETE); "" for none of these."""
        return _SHAPES.get(self.target, "")

    def field(self, name: str) -> Option | None:
        """One of its params structs' fields (a motion read from FBLib's headers)."""
        return dict(self.fields).get(name)


_SHAPES = {
    ("x", "y"): "point", ("x", "y", "theta"): "pose", ("theta",): "heading",
    ("inches",): "distance", ("radius", "degrees"): "arc", ("x", "y", "radius"): "arc_to",
    ("points",): "path",
    # FBLib's, by its methods' parameter names (bridge/fblib_api.py)
    ("x", "y", "thetaDeg"): "pose", ("thetaDeg",): "heading", ("target",): "distance",
    ("path",): "poses",
}  # fmt: skip


_PROFILE = ("max_lateral_accel", "max_volts", "start_velocity", "end_velocity")
_SPEEDS = ("max_speed", "min_speed", "early_exit")
MOTIONS: dict[str, Motion] = {
    "move_to_point": Motion("moveToPoint", ("x", "y"), ("forwards", *_SPEEDS)),
    "move_to_pose": Motion(
        "moveToPose", ("x", "y", "theta"), ("forwards", "horizontal_drift", "lead", *_SPEEDS)
    ),
    "turn_to_heading": Motion(
        "turnToHeading", ("theta",), ("direction", *_SPEEDS), whole_speeds=True
    ),
    "turn_to_point": Motion(
        "turnToPoint", ("x", "y"), ("forwards", "direction", *_SPEEDS), whole_speeds=True
    ),
    "swing_to_heading": Motion("swingToHeading", ("theta",), ("direction", *_SPEEDS), swing=True),
    "swing_to_point": Motion(
        "swingToPoint", ("x", "y"), ("forwards", "direction", *_SPEEDS), swing=True
    ),
    # vexsim's own, on a speed profile: an arc of a radius (in) through an angle (degrees,
    # clockwise positive), and a smooth path through points ([[x, y], ...],
    # kept as x1, y1, x2, y2...)
    "move_arc": Motion(
        "moveArc",
        ("radius", "degrees"),
        (
            "forwards",
            "max_velocity",
            "max_accel",
            "b_bar",
            "zeta",
            "settle",
            "time_scaling",
            *_PROFILE,
            "ltv",
        ),
        own=True,
        params="ArcParams",
    ),
    "ramsete": Motion(
        "ramsete",
        ("points",),
        (
            "forwards",
            "max_velocity",
            "max_accel",
            "end_heading",
            "b_bar",
            "zeta",
            "settle",
            "time_scaling",
            *_PROFILE,
            "c2",
            "ltv",
        ),
        own=True,
        params="PathParams",
    ),
}
PAUSES = ("wait", "wait_until", "wait_until_done")


@dataclass(frozen=True)
class Library:
    """A motion library a route's steps can be: its motions, their options, and its words."""

    key: str  # as a route names it: lemlib, fblib
    title: str
    motions: Mapping[str, Motion]
    options: Mapping[str, Option]
    directions: Mapping[str, str]  # a turn's direction, and the library's enumerator for it
    sides: Mapping[str, str]  # a swing's locked side, likewise
    async_default: bool  # whether a motion call goes on at once unless told to wait

    @property
    def kinds(self) -> tuple[str, ...]:
        return (*self.motions, *PAUSES, "call")


LEMLIB = Library("lemlib", "LemLib", MOTIONS, OPTIONS, DIRECTIONS, SIDES, True)
# FBLib's key and words. Its motions are a routine's own, read from its project's headers
# (app/cppread.py): an FBLib routine is C++, not a route. A route that says library: fblib is
# one made before that, which vexsim route convert writes into its project as a routine
# (app/fblibroutes.py has what it was).
FBLIB = Library(
    "fblib", "FBLib", {}, {},
    {"cw": "CW", "ccw": "CCW", "shortest": "SHORTEST"}, {"left": "Left", "right": "Right"}, False,
)  # fmt: skip
LIBRARIES: dict[str, Library] = {LEMLIB.key: LEMLIB}  # the libraries a route's steps can be
CONVERT = (
    "an FBLib route: FBLib's routines are C++ in their project's auton file now, so vexsim "
    "doesn't run this one. vexsim route convert writes it there as a routine (this file stays "
    "as it is)"
)
# a routine's options by a YAML route's names, for code that reads both (FBLib's field names)
_FIELDS = {
    "min_speed": "minSpeed", "early_exit": "earlyExitRange", "end_heading": "endHeading",
    "tolerance": "targetTolerance", "offset": "offset", "max_speed": "maxSpeed",
}  # fmt: skip
INVALID = "invalid"  # a step that doesn't read (the editor's routes keep its place)
_FUNCTION = re.compile(r"(?:[A-Za-z_]\w*::)*[A-Za-z_]\w*")  # a function's name, with namespaces
KINDS = (*MOTIONS, *PAUSES, "call")  # LemLib's
TOP_KEYS = (
    "version", "name", "library", "robot", "field", "start", "functions", "drive", "steps",
)  # fmt: skip
# A route's drive: section, the model of the drive vexsim's own motions drive with
# (calibration/feedforward.py): its keys, and the fields of vexsim::Drive they set. One left
# out is vexsim's, worked out from the robot's config.
DRIVE: dict[str, str] = {
    "kS": "kS", "kV": "kV", "kA": "kA", "kT": "kT", "kP": "kP", "max_velocity": "maxVelocity",
    "max_accel": "maxAccel", "max_lateral_accel": "maxLateralAccel",
}  # fmt: skip


@dataclass(frozen=True)
class Step:
    """One step: ``kind`` is a motion's name (its library's ``motions``), a pause's,
    ``call``, or ``code`` (a statement of a routine read from C++, kept as it is written).

    A step of a routine read from C++ (app/cppread.py) carries its library, the one read from
    its project's FBLib (``lib``); its kind is FBLib's method name and its options are keyed
    by FBLib's field names. Any of its values can be ``Code``."""

    kind: str
    target: tuple[float, ...] = ()  # a motion's x, y (theta) or theta; a wait's ms or distance
    timeout: int | None = None  # a motion's, ms
    side: str | None = None  # a swing's locked side: left or right
    options: tuple[tuple[str, Value], ...] = ()  # a motion's, as written (and async)
    function: str | None = None  # call: the function's name
    args: tuple[tuple[str, Value], ...] = ()  # call: by parameter name, as written
    library: str = LEMLIB.key  # the motion library its route is for
    text: str | None = None  # a routine's statement, as written (all of a code step)
    comment: str | None = None  # the comment lines just above that statement
    lib: Library | None = dataclasses.field(default=None, compare=False, hash=False, repr=False)

    def option(self, name: str, default: Value | None = None) -> Value | None:
        return dict(self.options).get(name, default)

    @property
    def motions(self) -> Library:
        return self.lib or LIBRARIES.get(self.library, LEMLIB)

    @property
    def motion(self) -> Motion | None:
        return self.motions.motions.get(self.kind)

    @property
    def is_async(self) -> bool | None:
        """Whether a motion starts and goes on (LemLib's default, and not FBLib's); None for
        other steps."""
        if self.motion is None:
            return None
        return bool(self.option("async", self.motions.async_default))

    def setting(self, yaml_name: str, default: Value | None = None) -> Value | None:
        """An option by its YAML route's name (``min_speed``), whichever way the step names
        it: as a route does, or by FBLib's field (``minSpeed``)."""
        if self.lib is None:
            return self.option(yaml_name, default)
        return self.option(_FIELDS.get(yaml_name, yaml_name), default)

    @property
    def points(self) -> list[tuple[float, float]]:
        """A path step's points, each (x, y)."""
        return [(self.target[k], self.target[k + 1]) for k in range(0, len(self.target) - 1, 2)]


@dataclass
class Route:
    name: str
    start: tuple[float, float, float]  # LemLib's x, y (in) and theta (degrees, clockwise from +y)
    robot: str | None = None  # relative to the route's file
    field: str | None = None
    functions: tuple[str, ...] = ()  # headers, relative to the project
    steps: list[Step] = dataclasses.field(default_factory=list)
    version: int = VERSION
    drive: dict[str, float] = dataclasses.field(default_factory=dict)  # its drive: section
    library: str = LEMLIB.key  # the motion library its steps are: lemlib or fblib

    # a routine read from C++ (app/cppread.py): FBLib's API as its project declares it; and
    # its start is None where no setPose of numbers starts it
    lib: Library | None = dataclasses.field(default=None, compare=False, repr=False)

    @property
    def motions(self) -> Library:
        return self.lib or LIBRARIES.get(self.library, LEMLIB)

    @property
    def own_motions(self) -> bool:
        """Whether a step is one of vexsim's own motions, which need a drive model."""
        return any(step.motion is not None and step.motion.own for step in self.steps)

    def start_pose(self) -> tuple[float, float, float] | None:
        """The start as vexsim has poses: x, y (in) and heading (degrees, counter-clockwise
        from +x); None if a routine read from C++ doesn't say."""
        return None if self.start is None else lemlib_to_vexsim(self.start)


def lemlib_to_vexsim(pose: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, theta = pose
    heading = (90.0 - theta) % 360.0
    return (x, y, heading - 360.0 if heading > 180.0 else heading)


def project_of(path: str | os.PathLike[str]) -> Path | None:
    """The PROS project a route's file is in (``<project>/routes/name.yaml``), if it is."""
    from vexsim.bridge.build import is_pros_project

    path = Path(path)
    if path.parent.name != FOLDER or not is_pros_project(path.parent.parent):
        return None
    return path.parent.parent


# --- reading -----------------------------------------------------------------------------------


class _Reader:
    """Reads a route's data, noting each problem where it is."""

    def __init__(self) -> None:
        self.issues: list[ConfigIssue] = []

    def error(self, location: str, message: str) -> None:
        self.issues.append(ConfigIssue("error", location, message))

    def number(self, value: Any, location: str, *, whole: bool = False) -> float | None:
        if isinstance(value, bool) or not isinstance(value, int | float):
            self.error(location, "must be a number" if not whole else "must be a whole number")
            return None
        if not math.isfinite(value):
            self.error(location, "must be a finite number")
            return None
        if whole and value != int(value):
            self.error(location, "must be a whole number")
            return None
        return value

    def numbers(self, value: Any, location: str, count: int, what: str) -> tuple[float, ...] | None:
        if not isinstance(value, list) or len(value) != count:
            self.error(location, f"must be {what}")
            return None
        read = [self.number(v, f"{location}[{k}]") for k, v in enumerate(value)]
        return None if any(v is None for v in read) else tuple(read)

    def word(
        self, value: Any, location: str, choices: Mapping[str, Any] | tuple[str, ...]
    ) -> str | None:
        if not isinstance(value, str) or value not in choices:
            self.error(location, "must be one of: " + ", ".join(choices))
            return None
        return value

    def boolean(self, value: Any, location: str) -> bool | None:
        if not isinstance(value, bool):
            self.error(location, "must be true or false")
            return None
        return value


def read_route(
    data: Any,
    default_name: str = "",
    *,
    partial: bool = False,
    libraries: Mapping[str, Library] | None = None,
) -> tuple[Route | None, list[ConfigIssue]]:
    """A route from its YAML data, and the problems with it (an error leaves it None).
    ``partial``: for the editor, a route even when some steps don't read, each of those an
    ``invalid`` step in its place (None only when its name, start or paths don't read). An
    FBLib route (``library: fblib``) is an error that says to convert it, unless
    ``libraries`` (the motion libraries a route can be: LemLib's) has FBLib's routes'
    (app/fblibroutes.py, which vexsim route convert reads them with)."""
    libraries = LIBRARIES if libraries is None else libraries
    reader = _Reader()
    if not isinstance(data, Mapping):
        reader.error("", "the top level of the file must be a mapping of keys")
        return None, reader.issues
    for key in data:
        if key not in TOP_KEYS:
            reader.error(str(key), _unknown(key, TOP_KEYS))
    version = data.get("version", VERSION)
    if version != VERSION or isinstance(version, bool):
        reader.error("version", f"vexsim reads version {VERSION} routes")
    name = data.get("name", default_name)
    if not isinstance(name, str) or not name.strip():
        reader.error("name", "must be the route's name")
    library = data.get("library", LEMLIB.key)
    if library == FBLIB.key and library not in libraries:
        reader.error("library", CONVERT)
        return None, reader.issues
    if not isinstance(library, str) or library not in libraries:
        reader.error("library", "must be the motion library: " + " or ".join(libraries))
        library = LEMLIB.key
    own = None if library == LEMLIB.key else libraries[library]  # (its steps carry it)
    paths = {}
    for key in ("robot", "field"):
        value = data.get(key)
        if value is not None and (not isinstance(value, str) or not value):
            reader.error(key, f"must be the {key} config's path, relative to this file")
        paths[key] = value if isinstance(value, str) and value else None
    if "robot" not in data:
        reader.error("robot", "required key is missing: the robot config the route runs with")
    start = None
    if "start" not in data:
        reader.error(
            "start", "required key is missing: [x, y, theta], as chassis.setPose takes them"
        )
    else:
        start = reader.numbers(data["start"], "start", 3, "[x, y, theta] (inches, degrees)")
    functions: list[str] = []
    headers = data.get("functions", [])
    if not isinstance(headers, list) or not all(isinstance(h, str) and h for h in headers):
        reader.error("functions", "must be a list of headers, relative to the project")
    else:
        functions = [h.replace("\\", "/") for h in headers]
    drive = _read_drive(reader, data.get("drive"))
    steps: list[Step] = []
    raw = data.get("steps", [])
    if raw is None:
        raw = []
    if not isinstance(raw, list):
        reader.error("steps", "must be a list of steps")
        raw = []
    for k, item in enumerate(raw):
        step = _read_step(reader, item, f"steps[{k}]", libraries[library], libraries)
        if step is not None:
            steps.append(step if own is None else dataclasses.replace(step, lib=own))
        elif partial:
            steps.append(Step(INVALID, library=library))
    # LemLib queues adjacent motions even when the caller continues asynchronously.
    # Resolve the handoff here so the runner and the C++ export receive it alike.
    for k, step in enumerate(steps):
        velocity = step.option("end_velocity", 0)
        if not velocity or not step.motion or not step.motion.own:
            continue
        after = steps[k + 1] if k + 1 < len(steps) else None
        if (
            not after
            or not after.motion
            or not after.motion.own
            or after.option("forwards", True) != step.option("forwards", True)
        ):
            reader.error(
                f"steps[{k}].end_velocity", "needs an adjacent arc or path in the same direction"
            )
        elif after.option("start_velocity", velocity) != velocity:
            reader.error(f"steps[{k + 1}].start_velocity", "must match the preceding end_velocity")
        # The editor previews inheritance itself. Keep an implicit entry out
        # of the editable YAML so subsequent exit changes remain linked.
        elif not partial and after.option("start_velocity") is None:
            steps[k + 1] = dataclasses.replace(
                after, options=(*after.options, ("start_velocity", velocity))
            )
    errors = [i for i in reader.issues if i.severity == "error"]
    if partial:
        errors = [i for i in errors if not i.location.startswith("steps[")]
    if errors:
        return None, reader.issues
    route = Route(
        name=name.strip(), start=start, robot=paths["robot"], field=paths["field"],
        functions=tuple(functions), steps=steps, version=version, drive=drive,
        library=library, lib=own,
    )  # fmt: skip
    return route, reader.issues


def _read_drive(reader: _Reader, value: Any) -> dict[str, float]:
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        reader.error(
            "drive", "must map the drive model's numbers to their values: " + ", ".join(DRIVE)
        )
        return {}
    drive = {}
    for key, given in value.items():
        place = f"drive.{key}"
        if key not in DRIVE:
            reader.error(place, _unknown(key, tuple(DRIVE)))
            continue
        read = reader.number(given, place)
        if read is None:
            continue
        if key in ("kS", "kA", "kT") and read < 0:
            reader.error(place, "must be 0 or more")
        elif key not in ("kS", "kA", "kT") and read <= 0:
            reader.error(place, "must be more than 0")
        else:
            drive[key] = read
    return drive


def _unknown(key: Any, known: tuple[str, ...]) -> str:
    message = f"unknown key {key!r}"
    close = difflib.get_close_matches(str(key), known, n=1)
    return message + (f" (did you mean {close[0]!r}?)" if close else "")


def _read_step(
    reader: _Reader,
    item: Any,
    where: str,
    library: Library = LEMLIB,
    libraries: Mapping[str, Library] = LIBRARIES,
) -> Step | None:
    lib = library.key
    if item == "wait_until_done":
        return Step("wait_until_done", library=lib)
    if not isinstance(item, Mapping):
        reader.error(where, "must be a step: a mapping such as {wait: 100}")
        return None
    kinds = [k for k in item if k in library.kinds]
    if len(kinds) != 1:
        message = "must say what it does: " + ", ".join(library.kinds)
        if kinds:
            message = "has more than one of " + ", ".join(kinds)
        else:  # another library's motion?
            other = [o for o in libraries.values() if any(k in o.motions for k in item)]
            if other:
                theirs = next(k for k in item if k in other[0].motions)
                message = (
                    f"{theirs} is one of {other[0].title}'s motions, and this route's are "
                    f"{library.title}'s ({', '.join(library.motions)})"
                )
        reader.error(where, message)
        return None
    kind = kinds[0]
    value = item[kind]
    at = f"{where}.{kind}"
    if kind in library.motions:
        return _read_motion(reader, item, where, kind, library)
    allowed = ("call", "args") if kind == "call" else (kind,)
    for key in item:
        if key not in allowed:
            reader.error(f"{where}.{key}", _unknown(key, allowed) + f" for a {kind} step")
    if kind == "wait":
        ms = reader.number(value, at, whole=True)
        if ms is not None and ms < 0:
            reader.error(at, "must be 0 or more (ms)")
        return Step(kind, (int(ms),), library=lib) if ms is not None and ms >= 0 else None
    if kind == "wait_until":
        distance = reader.number(value, at)
        return Step(kind, (distance,), library=lib) if distance is not None else None
    if kind == "wait_until_done":
        if value not in (True, None):
            reader.error(at, "must be true (or write the step as just wait_until_done)")
            return None
        return Step(kind, library=lib)
    # call
    if not isinstance(value, str) or not _FUNCTION.fullmatch(value):
        reader.error(at, "must be the name of one of the team's functions")
        return None
    args = item.get("args") or {}
    if not isinstance(args, Mapping):
        reader.error(f"{where}.args", "must map the function's parameters to their values")
        return None
    good = True
    for name, arg in args.items():
        if isinstance(arg, bool | int | float | str) and not (
            isinstance(arg, float) and not math.isfinite(arg)
        ):
            continue
        reader.error(f"{where}.args.{name}", "must be a number, true or false, or an enum's value")
        good = False
    return (
        Step("call", function=value, args=tuple((str(k), v) for k, v in args.items()), library=lib)
        if good
        else None
    )


def _read_motion(
    reader: _Reader, item: Mapping, where: str, kind: str, library: Library = LEMLIB
) -> Step | None:
    motion = library.motions[kind]
    at = f"{where}.{kind}"
    before = len(reader.issues)
    allowed = (
        kind,
        "timeout",
        *motion.options,
        *(("locked_side",) if motion.swing else ()),
        "async",
    )
    for key in item:
        if key not in allowed:
            reader.error(f"{where}.{key}", _unknown(key, allowed) + f" for {kind}")
    if motion.shape == "arc":
        target = reader.numbers(item[kind], at, 2, "[radius, degrees] (inches, degrees clockwise)")
        if target is not None and target[0] <= 0:
            reader.error(f"{at}[0]", "the radius must be more than 0 (inches)")
        if target is not None and target[1] == 0:
            reader.error(f"{at}[1]", "must turn some way: degrees, clockwise positive")
    elif motion.shape == "arc_to":
        what = "[x, y, radius] (inches; a positive radius bends counter-clockwise)"
        target = reader.numbers(item[kind], at, 3, what)
    elif motion.shape == "path":
        target = _points(reader, item[kind], at)
    elif motion.shape == "distance":
        value = reader.number(item[kind], at)
        if value == 0:
            reader.error(at, "must move some way: inches, negative backwards")
        target = None if value is None else (value,)
    elif len(motion.target) == 1:
        value = reader.number(item[kind], at)
        target = None if value is None else (value,)
    else:
        what = "[x, y]" if len(motion.target) == 2 else "[x, y, theta]"
        target = reader.numbers(item[kind], at, len(motion.target), what + " (inches, degrees)")
    timeout = None
    if "timeout" not in item:
        reader.error(f"{where}.timeout", "required key is missing: how long it may take (ms)")
    else:
        timeout = reader.number(item["timeout"], f"{where}.timeout", whole=True)
        if timeout is not None and timeout <= 0:
            reader.error(f"{where}.timeout", "must be more than 0 (ms)")
    side = None
    if motion.swing:
        if "locked_side" not in item:
            reader.error(f"{where}.locked_side", "required key is missing: left or right")
        else:
            side = reader.word(item["locked_side"], f"{where}.locked_side", library.sides)
    options: list[tuple[str, Value]] = []
    for name in (*motion.options, "async"):
        if name not in item:
            continue
        value, place = item[name], f"{where}.{name}"
        kind_of = "bool" if name == "async" else library.options[name].kind
        if kind_of == "bool":
            read = reader.boolean(value, place)
        elif kind_of == "direction":
            read = reader.word(value, place, library.directions)
        else:
            read = reader.number(value, place, whole=kind_of == "speed" and motion.whole_speeds)
            if read is None or kind_of == "angle":
                pass
            elif kind_of == "ratio" and not 0 < read < 1:
                reader.error(place, "must be more than 0 and less than 1")
            elif kind_of == "positive" and read <= 0:
                reader.error(place, "must be more than 0")
            elif read < 0:
                reader.error(place, "must be 0 or more")
            elif kind_of == "speed" and read > 127:
                reader.error(place, f"must be 127 or less ({library.title}'s full speed)")
        if read is not None:
            options.append((name, read))
    speeds = dict(options)
    if speeds.get("min_speed", 0) > speeds.get("max_speed", 127):
        reader.error(f"{where}.min_speed", "must be at most max_speed")
    if len(reader.issues) > before and any(i.severity == "error" for i in reader.issues[before:]):
        return None
    return Step(kind, target, int(timeout), side, tuple(options), library=library.key)


def _points(reader: _Reader, value: Any, at: str) -> tuple[float, ...] | None:
    """A path's points, [[x, y], ...], one after another: x1, y1, x2, y2..."""
    if not isinstance(value, list) or not value:
        reader.error(at, "must be the points it goes through: [[x, y], ...] (inches)")
        return None
    read = [
        reader.numbers(point, f"{at}[{k}]", 2, "a point: [x, y] (inches)")
        for k, point in enumerate(value)
    ]
    return None if any(p is None for p in read) else tuple(v for p in read for v in p)


# --- checking it against its project, robot and field -----------------------------------------


@dataclass
class CheckedRoute:
    route: Route | None
    issues: list[ConfigIssue]
    project: Path | None = None
    functions: Any = None  # bridge.functions.Functions, once the headers are read
    robot: Any = None  # RobotConfig
    field: Any = None  # FieldConfig, or None for the empty field
    drive: Any = None  # the DriveModel its own motions drive with (``route_drive``), if any
    routine: Any = None  # an FBLib routine's: where its parts are (app/cppread.CppRoutine)
    # the project's copy of vexsim's motion library (bridge.motionlib.Copy), if a step is one of
    # its motions; and the errors that are that copy's, which updating it does away with
    library: Any = None
    library_errors: list[ConfigIssue] = dataclasses.field(default_factory=list)

    @property
    def errors(self) -> list[ConfigIssue]:
        return [i for i in self.issues if i.severity == "error"]

    @property
    def ok(self) -> bool:
        return self.route is not None and not self.errors


def check_route(route: Route, path: str | os.PathLike[str]) -> CheckedRoute:
    """``route`` (from the file ``path``) against its project, robot, field and functions."""
    from vexsim.bridge.functions import find_functions
    from vexsim.bridge.runner import find_chassis, library_missing

    path = Path(path)
    checked = CheckedRoute(route, [])
    issues = checked.issues

    def error(location: str, message: str) -> None:
        issues.append(ConfigIssue("error", location, message))

    def warning(location: str, message: str) -> None:
        issues.append(ConfigIssue("warning", location, message))

    project = project_of(path)
    if project is None:
        error("", f"a route is a file in a PROS project's {FOLDER}/ folder")
    else:
        why = library_missing(project, route.library)
        if why:
            error("", why)
            project = None
    checked.project = project
    _check_configs(checked, path, error)
    if project is not None:
        chassis = find_chassis(project, route.library)
        if isinstance(chassis, str):
            error("", chassis)
        inside = []
        for k, header in enumerate(route.functions):
            target = (project / header).resolve()
            if not target.is_relative_to(project.resolve()):
                error(f"functions[{k}]", f"{header} isn't in the project")
                continue
            if not target.is_file():
                error(f"functions[{k}]", f"the project has no {header}")
            inside.append(header)
        checked.functions = find_functions(project, inside)
    for k, step in enumerate(route.steps):
        where = f"steps[{k}]"
        if step.kind == INVALID:
            continue
        if step.kind == "call":
            _check_call(checked, step, where, error)
        elif step.motion is not None and step.motion.shape == "path":
            for k, point in enumerate(step.points):
                _check_on_field(checked, point, f"{where}.{step.kind}[{k}]", warning)
        elif step.motion is not None and step.motion.shape in ("point", "pose", "arc_to"):
            _check_on_field(checked, step.target[:2], f"{where}.{step.kind}", warning)
        if step.kind == "wait_until" and k and route.steps[k - 1].is_async is False:
            warning(
                f"{where}.wait_until",
                "the motion before it isn't async, so it has ended: wait_until goes on at once",
            )
    if checked.robot is not None:
        from vexsim.physics.starts import WALLS, start_blocked

        for where in start_blocked(checked.robot, checked.field, route.start_pose()):
            message = (
                "the robot starts partly outside the walls; move its start in"
                if where == WALLS
                else f"the robot starts on top of {where}; move its start"
            )
            warning("start", message)
        _check_drive(checked, error)
    if project is not None and route.own_motions:
        from vexsim.app import routeplan
        from vexsim.bridge.motionlib import project_copy

        checked.library = project_copy(project)
        checked.library_errors = _library_errors(route, checked.library)
        issues += checked.library_errors
        for where, why in routeplan.warnings(checked):
            warning(where, why)
    return checked


def missing_options(route: Route, copy) -> list[tuple[int, str]]:
    """The options of ``route``'s steps that the project's ``copy`` of vexsim's motion library
    doesn't have (each step's place, and the option), so that the route can't run or be
    exported with it."""
    missing: list[tuple[int, str]] = []
    for k, step in enumerate(route.steps):
        if step.motion is None or not step.motion.own:
            continue
        for name, _ in step.options:
            if name == "async" or copy.has(step.motion.params, OPTIONS[name].field):
                continue
            if name == "start_velocity" and (k - 1, "end_velocity") in missing:
                continue  # (what read_route passes on from the step before)
            missing.append((k, name))
    return missing


def _library_errors(route: Route, copy) -> list[ConfigIssue]:
    """Why ``route`` can't run with the project's own ``copy`` of vexsim's motion library
    (bridge/motionlib.py)."""
    from vexsim.bridge.motionlib import FILES

    fix = {
        "older": "update it as you export the routes (Export… in the app, or vexsim route "
        "export --update-library)",
        "newer": "update vexsim, which is older than it",
        "changed": "merge vexsim's into it (the team has changed it, so an export leaves it as "
        f"it is), or delete its files ({', '.join(FILES)}) and export again",
    }.get(copy.state)
    if copy.broken:
        why = f"the project's copy of vexsim's motion library doesn't compile: {copy.broken}"
        return [ConfigIssue("error", "", f"{why}. To fix it, {fix}")]
    return [
        ConfigIssue(
            "error",
            f"steps[{k}].{name}",
            f"the project's copy of vexsim's motion library has no {name}: {fix}, or take "
            f"{name} out",
        )
        for k, name in missing_options(route, copy)
    ]


def _check_drive(checked: CheckedRoute, error) -> None:
    """vexsim's own motions drive a differential drive's two sides, with ``route_drive``."""
    route = checked.route
    own = [k for k, step in enumerate(route.steps) if step.motion and step.motion.own]
    if not own:
        return
    kind = checked.robot.drivetrain.type
    if kind not in ("differential", "hdrive"):
        for k in own:
            step = route.steps[k]
            error(
                f"steps[{k}].{step.kind}",
                f"{step.kind} drives a differential drive's left and right sides, and this "
                f"robot's drivetrain is {kind}",
            )
        return
    checked.drive = route_drive(route, checked.robot)
    for k in own:
        volts = route.steps[k].option("max_volts", OPTIONS["max_volts"].default)
        least = checked.drive.kS + checked.drive.kT
        if volts <= least:
            error(
                f"steps[{k}].max_volts",
                f"{volts:g} V leaves nothing to drive with: getting the robot moving and turning "
                f"takes {least:.2f} V (kS + kT) of it, so it must be more than that",
            )
        elif volts > 12:
            error(f"steps[{k}].max_volts", "must be at most 12 V, all a battery gives")


def route_drive(route: Route, robot) -> Any:
    """The model of the drive ``route``'s own motions drive with (a ``DriveModel``): what its
    drive: section gives, and for the rest vexsim's, from the robot's config
    (calibration/feedforward.py)."""
    from vexsim.calibration.feedforward import characterize, model

    given = route.drive
    constants = ("kS", "kV", "kA", "kT")
    if all(k in given for k in constants):
        found = model(robot, *(given[k] for k in constants))
    else:
        found = characterize(robot)
        if any(k in given for k in constants):
            found = model(robot, *(given.get(k, getattr(found, k)) for k in constants))
    rest = ("kP", "max_velocity", "max_accel", "max_lateral_accel")
    return dataclasses.replace(found, **{k: given[k] for k in rest if k in given})


def _check_configs(checked: CheckedRoute, path: Path, error) -> None:
    from vexsim.config.loader import validated_file

    route = checked.route
    for key in ("robot", "field"):
        written = getattr(route, key)
        if written is None:
            continue
        target = path.parent / written
        if not target.is_file():
            error(key, f"there's no {written} (the path is relative to this route's file)")
            continue
        report = validated_file(key, target)
        if not report.ok or report.config is None:
            first = report.errors[0] if report.errors else None
            why = f": {first}" if first else ""
            error(key, f"{written} isn't a valid {key} config{why}")
            continue
        setattr(checked, key, report.config)


def _check_call(checked: CheckedRoute, step: Step, where: str, error) -> None:
    functions = checked.functions
    if functions is None:
        return
    at = f"{where}.call"
    fn = functions.named(step.function)
    if fn is None:
        why = functions.why_not(step.function)
        if why:
            error(at, f"{step.function}() {why}, so a route can't call it")
            return
        names = [f.name for f in functions.functions]
        close = difflib.get_close_matches(step.function, names, n=1)
        hint = f" (did you mean {close[0]}?)" if close else ""
        listed = ", ".join(checked.route.functions) or "none: list them under functions"
        error(at, f"the route's headers don't declare {step.function}(){hint} (headers: {listed})")
        return
    given = dict(step.args)
    for name, value in given.items():
        param = fn.param(name)
        if param is None:
            names = ", ".join(p.name for p in fn.params) or "none"
            error(
                f"{where}.args.{name}",
                f"{fn.name}() has no parameter {name} (its parameters: {names})",
            )
            continue
        why = _wrong_argument(param, value, functions)
        if why:
            error(f"{where}.args.{name}", why)
    missing = [p.name for p in fn.params[: fn.required] if p.name not in given]
    if missing:
        place = f"{where}.args" if step.args else at
        error(place, f"{fn.name}() needs {', '.join(missing)}")
        return
    last = max((k for k, p in enumerate(fn.params) if p.name in given), default=-1)
    for param in fn.params[:last]:
        if param.name in given or param.default is None:
            continue
        values = functions.enums[param.enum].values if param.enum else ()
        if param.literal(values) is None:
            error(
                f"{where}.args",
                f"give {param.name} too: its default ({param.default}) isn't a value vexsim can "
                "pass on, and a later argument is given",
            )


def _wrong_argument(param, value: Value, functions) -> str | None:
    """Why ``value`` can't be passed as ``param``, if it can't."""
    if param.kind == "bool":
        return None if isinstance(value, bool) else f"{param.name} is a bool: true or false"
    if param.kind in ("integer", "number"):
        if isinstance(value, bool) or not isinstance(value, int | float):
            return f"{param.name} is a number ({param.type})"
        if param.kind == "integer" and value != int(value):
            return f"{param.name} is a whole number ({param.type})"
        return None
    values = functions.enums[param.enum].values
    if not isinstance(value, str) or value.split("::")[-1] not in values:
        return f"{param.name} is a {param.enum}: one of {', '.join(values)}"
    return None


def _check_on_field(checked: CheckedRoute, point, where: str, warning) -> None:
    from vexsim.config.field import FieldConfig

    field_config = checked.field or FieldConfig()
    half_x, half_y = (v / 2 for v in field_config.size_in)
    x, y = point
    if abs(x) > half_x or abs(y) > half_y:
        warning(where, f"({x:g}, {y:g}) is off the field")


# --- the text, as the browser's editor checks it ----------------------------------------------


def check_text(text: str, path: str | os.PathLike[str]) -> tuple[CheckedRoute, list]:
    """A route's text read and checked, and its issues at their places in the text
    (``configs.LocatedIssue``)."""
    import yaml

    from vexsim.app.configs import LocatedIssue, Span, _compose, locate
    from vexsim.config.yaml_io import parse_yaml

    path = Path(path)
    try:
        root, _ = _compose(text)
        data = parse_yaml(text)
    except yaml.MarkedYAMLError as exc:
        mark = exc.problem_mark or exc.context_mark
        span = (
            None
            if mark is None
            else Span(mark.line + 1, mark.column + 1, mark.line + 1, mark.column + 2)
        )
        problem = exc.problem or exc.context or "invalid YAML"
        return CheckedRoute(None, [ConfigIssue("error", "", problem)]), [
            LocatedIssue("error", "", problem, span)
        ]
    except yaml.YAMLError as exc:
        issue = ConfigIssue("error", "", f"invalid YAML: {exc}")
        return CheckedRoute(None, [issue]), [LocatedIssue("error", "", issue.message, None)]
    route, issues = read_route(data, path.stem, partial=True)
    checked = check_route(route, path) if route is not None else CheckedRoute(None, [])
    checked.issues[:0] = issues
    located = [
        LocatedIssue(i.severity, i.location, i.message, locate(root, i.location, text))
        for i in checked.issues
    ]
    return checked, located


def load_route(
    path: str | os.PathLike[str],
    text: str | None = None,
    *,
    libraries: Mapping[str, Library] | None = None,
) -> CheckedRoute:
    """A route's file read and checked (a missing or unreadable file is an error); with
    ``text``, that text as the file at ``path`` (the editor's, not saved yet). ``libraries``:
    as ``read_route``'s."""
    import yaml

    from vexsim.config.issues import ConfigError
    from vexsim.config.yaml_io import load_yaml_file, parse_yaml

    path = Path(path)
    try:
        data = load_yaml_file(path) if text is None else parse_yaml(text)
    except ConfigError as exc:
        return CheckedRoute(None, exc.issues)
    except yaml.YAMLError as exc:
        return CheckedRoute(None, [ConfigIssue("error", "", f"invalid YAML: {exc}")])
    route, issues = read_route(data, path.stem, libraries=libraries)
    if route is None:
        return CheckedRoute(None, issues)
    checked = check_route(route, path)
    checked.issues[:0] = issues
    return checked


# --- what the runner reads ----------------------------------------------------------------------


def call_arguments(step: Step, functions) -> list[Value]:
    """A call's arguments in order, up to the last one given; one left out before it takes its
    default (``check_route`` says when that can't be done)."""
    fn = functions.named(step.function)
    given = dict(step.args)
    last = max((k for k, p in enumerate(fn.params) if p.name in given), default=-1)
    values: list[Value] = []
    for param in fn.params[: last + 1]:
        if param.name in given:
            value = given[param.name]
            values.append(value.split("::")[-1] if param.kind == "enum" else value)
        else:
            enum = functions.enums[param.enum].values if param.enum else ()
            values.append(param.literal(enum))
    return values


def runner_input(route: Route, functions, drive=None) -> str:
    """The route as vexsim's route runner reads it (bridge/runner.py): a line for its start,
    one for the ``drive`` model its own motions drive with (``route_drive``), then one for
    each step, numbered from 1."""
    if any(step.kind == INVALID for step in route.steps):
        raise ValueError("a route with steps that don't read can't run")
    lines = [f"vexsim-route {VERSION}", "start " + " ".join(_text(v) for v in route.start)]
    if route.own_motions:
        if drive is None:
            raise ValueError("a route's arcs and smooth paths need the drive model to run")
        lines.append("drive " + " ".join(_text(getattr(drive, k)) for k in DRIVE))
    for number, step in enumerate(route.steps, 1):
        words = [str(number), step.kind]
        if step.kind == "call":
            words += [step.function, *(_text(v) for v in call_arguments(step, functions))]
        elif step.motion is not None:
            words += [_text(v) for v in step.target]
            if step.side is not None:
                words.append(step.side)
            words.append(str(step.timeout))
            words += [f"{name}={_text(value)}" for name, value in step.options]
        else:
            words += [_text(v) for v in step.target]
        lines.append(" ".join(words))
    return "\n".join(lines) + "\n"


def _text(value: Value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int | float):
        return f"{value:.10g}"
    return str(value)


# --- running it -----------------------------------------------------------------------------------


def label(step: Step) -> str:
    """A step in a few words: ``move_to_point (14, 0) max_speed 60``, ``wait 100 ms``."""
    if step.kind == INVALID:
        return "a step that doesn't read"
    if step.kind == "call":
        args = ", ".join(f"{name}={_text(value)}" for name, value in step.args)
        return f"{step.function}({args})"
    if step.kind == "wait":
        return f"wait {_text(step.target[0])} ms"
    if step.kind == "wait_until":
        return f"wait_until {_text(step.target[0])}"
    if step.kind == "wait_until_turned":  # (a routine's: FBLib's waitUntilTurned)
        return f"wait_until_turned {_text(step.target[0])}°"
    if step.kind == "wait_until_done":
        return "wait_until_done"
    if step.kind == "code":
        return " ".join((step.text or "").split())
    shape = step.motion.shape if step.motion is not None else ""
    if shape == "arc":
        words = [f"{step.kind} {_text(step.target[1])}°, radius {_text(step.target[0])} in"]
    elif shape == "arc_to":
        x, y, radius = (_text(v) for v in step.target)
        words = [f"{step.kind} ({x}, {y}), radius {radius} in"]
    elif shape == "distance":
        words = [f"{step.kind} {_text(step.target[0])} in"]
    elif shape == "path" and all(is_number(v) for v in step.target):
        words = [step.kind, " ".join(f"({_text(x)}, {_text(y)})" for x, y in step.points)]
    elif shape == "poses" and len(step.target) >= 3:  # (it can be a long list)
        x, y = step.target[-3:-1]
        words = [f"{step.kind} {len(step.target) // 3} poses, to ({_text(x)}, {_text(y)})"]
    elif shape in ("path", "poses"):
        words = [step.kind, ", ".join(_text(v) for v in step.target)]
    else:
        target = ", ".join(_text(v) for v in step.target)
        words = [step.kind, f"({target})" if len(step.target) > 1 else target]
    if step.side:
        words.append(f"{step.side} side")
    if step.timeout is not None and step.lib is not None:
        words.append(f"timeout {_text(step.timeout)}")
    words += [f"{name} {_text(value)}" for name, value in step.options if name != "async"]
    if step.is_async is not None and step.is_async != step.motions.async_default:
        words.append("async" if step.is_async else "not async")
    return " ".join(words)


def run_route(
    path: str | os.PathLike[str],
    root: str | os.PathLike[str] | None = None,
    *,
    seed: int = 0,
    noise: str | None = None,
    log=None,
    max_seconds: float = 120.0,
    text: str | None = None,
) -> dict:
    """Run a route headless until each step it started has ended (or the autonomous period
    is over), and say where each step ended: where the robot really was, and where its
    library thought it was (LemLib's convention), when (seconds into the autonomous period),
    and whether a motion used up its timeout; and the path the robot drove. (An FBLib
    routine, run by ``run_routine``, is planned first: FBLib's own dry run of it, its
    ``plan``.)
    ``path`` is relative to ``root``; ``text``: the route as the editor has it, not saved
    yet."""
    from vexsim.app.runspec import check

    spec, texts = route_spec(path, root, seed=seed, noise=noise, text=text)
    return _run_prepared(check(spec, root, **texts), log, max_seconds)


def route_spec(
    path: str | os.PathLike[str],
    root: str | os.PathLike[str] | None = None,
    *,
    seed: int = 0,
    noise: str | None = None,
    text: str | None = None,
) -> tuple[RunSpec, dict[str, str | None]]:
    """The run ``run_route`` makes of a route, and the texts it's checked with
    (``runspec.check``'s, by name)."""
    from vexsim.app.runspec import RunSpec, route_defaults

    given = route_defaults(str(path), root, text)
    spec = RunSpec(
        robot=given.get("robot") or "", program=given.get("program"), route=str(path),
        field=given.get("field"), start=given.get("start", (0.0, 0.0, 0.0)), seed=seed,
        noise=noise,
    )  # fmt: skip
    return spec, {"route_text": text}


def run_routine(
    project: str | os.PathLike[str],
    routine: str,
    root: str | os.PathLike[str] | None = None,
    *,
    robot: str | None = None,
    field: str | None = None,
    start: tuple[float, float, float] | None = None,
    seed: int = 0,
    noise: str | None = None,
    log=None,
    max_seconds: float = 120.0,
    text: str | None = None,
    file: str | None = None,
) -> dict:
    """``run_route`` for an FBLib project's routine (by its C++ name or the one it's
    registered under), run by its name (bridge/runner.py): its steps are its top-level
    statements (app/cppread.py). The robot, field and start are the run's; those not given
    come from the project's run configurations (``routine_defaults``). ``text``: its file's
    (``file``, relative to the project), as the editor has it. Raises RunError where the
    project's FBLib can't run a routine by its name (one from before it could, whose
    routines a run picks from its auton.hpp and runs through the switch, with no steps)."""
    from vexsim.app.runspec import RunError, check

    spec, texts = routine_spec(
        project, routine, root, robot=robot, field=field, start=start, seed=seed, noise=noise,
        text=text, file=file,
    )  # fmt: skip
    prepared = check(spec, root, **texts)
    if prepared.steps is None:  # (a routine of its auton.hpp, which the switch runs)
        raise RunError(f"{routine} has no steps vexsim can run by its name")
    return _run_prepared(prepared, log, max_seconds)


def routine_spec(
    project: str | os.PathLike[str],
    routine: str,
    root: str | os.PathLike[str] | None = None,
    *,
    robot: str | None = None,
    field: str | None = None,
    start: tuple[float, float, float] | None = None,
    seed: int = 0,
    noise: str | None = None,
    text: str | None = None,
    file: str | None = None,
) -> tuple[RunSpec, dict[str, str | None]]:
    """The run ``run_routine`` makes of a routine, and the texts it's checked with
    (``runspec.check``'s, by name)."""
    from vexsim.app.runspec import RunError, RunSpec
    from vexsim.bridge.runner import library_missing

    missing = library_missing(Path(root or ".") / project, "fblib")
    if missing:
        raise RunError(missing)
    given = routine_defaults(project, routine, root)
    robot = robot or given.get("robot")
    if not robot:
        raise RunError(
            f"pick the robot to run {routine} on: no run configuration of {Path(project).name} "
            "names one"
        )
    spec = RunSpec(
        robot=robot, program=str(project), routine=routine, field=field or given.get("field"),
        start=start or given.get("start") or (0.0, 0.0, 0.0), seed=seed, noise=noise,
    )  # fmt: skip
    return spec, {"routine_text": text, "routine_file": file}


def routine_defaults(
    project: str | os.PathLike[str], routine: str, root: str | os.PathLike[str] | None = None
) -> dict[str, Any]:
    """What a run of an FBLib routine takes from the project's run configurations (its
    ``.vexsim/launch.yaml``, or ``root``'s): the robot, field and start of one that runs the
    routine (``FBLIB_AUTON`` names it), else the robot and field of one that runs the
    project; and the start its setPose gives, ahead of a configuration's. Paths are as
    ``project`` is given (relative to ``root``)."""
    from vexsim.app.launch import LaunchFileError, read_configurations
    from vexsim.bridge.routines import find_routines

    base = Path(root or ".")
    folder = base / project
    found = find_routines(folder) if folder.is_dir() else None
    picked = found.named(routine) if found is not None else None
    names = {routine, *((picked.name, picked.display) if picked is not None else ())}
    given: dict[str, Any] = {}
    for where, prefix in ((folder, Path(project)), (base, Path("."))):
        try:
            configurations = read_configurations(where)
        except LaunchFileError:
            continue
        ours = [
            c for c in configurations
            if c.program and (where / c.program).resolve() == folder.resolve()
            and (c.mode or "autonomous") != "driver"
        ]  # fmt: skip
        named = [c for c in ours if c.env.get("FBLIB_AUTON") in names or c.routine in names]
        chosen = (named or ours or [None])[0]
        if chosen is None:
            continue

        given = {"robot": _beside(prefix, chosen.robot), "field": _beside(prefix, chosen.field)}
        if named:
            given["start"] = tuple(chosen.start)
        break
    if picked is not None and picked.start_pose() is not None:
        given["start"] = picked.start_pose()
    return given


def _beside(prefix: Path, relative: str | None) -> str | None:
    """A configuration's path as one relative to the folder it was read from (``prefix``)."""
    if relative is None:
        return None
    return Path(os.path.normpath(prefix / relative)).as_posix()


def _run_prepared(prepared, log, max_seconds: float) -> dict:
    """``run_route``'s run of a checked route or routine: planned first where its library
    plans (FBLib), then run."""
    from vexsim.app.runspec import RunError, build, program_factory, simulation_factory
    from vexsim.bridge.host import HostError
    from vexsim.runtime.simulation import MODES

    route = prepared.steps
    if route is None:  # (nothing says what each step is: neither a route nor a routine read)
        raise RunError("the run has no steps: a route, or an FBLib routine read from its C++")
    executable = build(prepared, log=log)
    plan = None
    if route.library == FBLIB.key:
        plan = plan_route(prepared, executable)
    make_program, mode = program_factory(prepared, executable)
    sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
    program = sim.program
    record = program.route_record
    driven: list[list[float]] = []

    def sample(world) -> None:  # where the robot is, from the autonomous period's start
        if program.autonomous_us is None:
            return
        x, y, heading = (*_inches(sim.robot.pose[:2]), math.degrees(sim.robot.pose[2]))
        time_s = (world.clock.us - program.autonomous_us) / 1e6
        driven.append([round(time_s, 3), round(x, 2), round(y, 2), round((90 - heading) % 360, 1)])

    sim.world.every(PATH_MS, sample, name="route path")
    try:  # autonomous() may return while the last motion goes on: wait for it
        sim.world.run_until(lambda w: record.done, timeout_s=max_seconds)
    except HostError as exc:  # where the steps before it ended still counts
        record.error = record.error or f"the robot code stopped: {exc}"
    finally:
        sim.close()
    period = dict(MODES[mode]).get("autonomous") or AUTONOMOUS_S
    return {**endpoints(route, record, period), "path": driven, "plan": plan}


def plan_route(prepared, executable, max_seconds: float = 30.0) -> dict:
    """An FBLib routine as FBLib itself plans it: its dry run of the routine (what its
    selector previews a routine with: its controllers on an ideal drive, in no time), run by
    the routine runner in the robot's own program (bridge/cpp/route/routine.cpp). Where each
    step ended in it, how long its motions took and how the last of them ended, and the
    path."""
    from vexsim.app.runspec import program_factory, simulation_factory
    from vexsim.bridge.host import HostError

    make_program, mode = program_factory(prepared, executable, plan=True)
    sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
    record = sim.program.route_record
    error = None
    try:
        over = sim.world.run_until(
            lambda w: record.planned or record.error is not None, timeout_s=max_seconds
        )
        if not over:
            error = "the library's dry run of the route didn't end"
    except HostError as exc:
        error = f"the robot code stopped: {exc}"
    finally:
        sim.close()
    return plan_data(prepared.steps, record, record.error or error)


def plan_data(route: Route, record, error: str | None = None) -> dict:
    """A route's plan from its run's ``RouteRecord``: each step's end in the library's dry
    run, and the path it took there."""
    steps = []
    for number in range(1, len(route.steps) + 1):
        seen = record.plan_steps.get(number)
        steps.append(
            {
                "number": number,
                "pose": None if seen is None else [round(v, 3) for v in seen.pose],
                # (a pause, or a function that starts no motion, takes the dry run no time)
                "seconds": None if seen is None or not seen.result else round(seen.seconds, 3),
                "result": None if seen is None else seen.result,
            }
        )
    took = [s["seconds"] for s in steps if s["seconds"] is not None]
    return {
        "error": error,
        "steps": steps,
        "seconds": round(sum(took), 3) if took else None,
        "path": [[round(x, 2), round(y, 2)] for x, y in record.plan_path],
    }


def _inches(xy) -> tuple[float, float]:
    from vexsim.units import m_to_in

    return m_to_in(xy[0]), m_to_in(xy[1])


def endpoints(route: Route, record, period_s: float | None = None) -> dict:
    """Where each step of ``route`` ended, from its run's ``RouteRecord``."""

    def seconds(value: float | None) -> float | None:
        return None if value is None else round(value, 3)  # the simulation's ticks are 1 ms

    def pose(value) -> list[float] | None:  # LemLib's theta isn't kept in [0, 360)
        return (
            None
            if value is None
            else [round(value[0], 3), round(value[1], 3), round(value[2] % 360, 3)]
        )

    steps = []
    for number, step in enumerate(route.steps, 1):
        seen = record.steps.get(number)
        started = None if seen is None or seen.started is None else seen.started.time_s
        end = record.step_end(number)
        timed_out = None
        if step.motion is not None:
            moving = record.motion_time(number)
            limit = step.timeout if is_number(step.timeout) and step.timeout > 0 else None
            timed_out = None if moving is None or limit is None else round(moving * 1000) >= limit
            said = record.step_result(number)  # (FBLib says how each motion ended)
            if said is not None:
                timed_out = said.lower() == "timeout"
        steps.append(
            {
                "number": number,
                "kind": step.kind,
                "label": label(step),
                "started_s": seconds(started),
                "ended_s": seconds(None if end is None else end.time_s),
                "duration_s": seconds(
                    None if end is None or started is None else end.time_s - started
                ),
                "pose": pose(None if end is None else end.pose),
                "lemlib": pose(None if end is None else end.lemlib),
                "timed_out": timed_out,
                "result": record.step_result(number),
                **(
                    {"motion_result": dataclasses.asdict(seen.motion_result)}
                    if seen and seen.motion_result
                    else {}
                ),
            }
        )
    ended = [s["ended_s"] for s in steps if s["ended_s"] is not None]
    return {
        "name": route.name,
        "error": record.error,
        "started": record.started is not None,
        "finished": record.ended is not None and len(ended) == len(steps),
        "ended_s": max(ended) if ended else None,
        "period_s": period_s,
        "steps": steps,
    }


def own_account(row: dict) -> str:
    """What a step's motion said of itself as it ended (a row of ``endpoints``), if it's one of
    vexsim's own: how far its odometry left it from its target, how fast it still moved, and how
    far it fell behind its plan where that slowed it (``LAG_IN``). "" for another step's, "-" for
    a motion that never began."""
    said = row.get("motion_result")
    if said is None:
        return ""
    if said["duration_ms"] == 0:
        return "-"
    lag = said["max_lag_in"]
    behind = f", {lag:.1f} in behind" if lag >= LAG_IN else ""
    return f"{said['error_in']:.1f} in off, {said['exit_speed_in_s']:.1f} in/s{behind}"


def step_target(step: Step):
    """What a step aims for (runtime/motions.py's ``Target``): a motion's point, heading or
    pose, a path's last point; nothing for a pause, one of the team's functions, an arc by
    its radius and degrees or a distance (which are from wherever the robot is)."""
    from vexsim.runtime.motions import Target

    target = step.target
    shape = step.motion.shape if step.motion is not None else ""
    if not all(is_number(v) for v in target):
        return Target()  # (written as code: where it aims isn't known until it runs)
    facing = step.kind == "turn_to_point" or (
        step.motion is not None and (step.motion.turn or step.motion.swing) and shape == "point"
    )
    if facing:
        # LemLib: its back to the point, going backwards; FBLib: so far clockwise of it
        away = step.option("offset", 0.0) if step.library == FBLIB.key else 0.0
        if step.library == LEMLIB.key and not step.option("forwards", True):
            away = 180.0
        away = away if is_number(away) else 0.0
        return Target(x=target[0], y=target[1], theta=float(away), facing=True)
    if shape in ("point", "arc_to"):
        heading = step.option("heading")  # (FBLib's settleAt can end facing one)
        return Target(
            x=target[0], y=target[1], theta=float(heading) if is_number(heading) else None
        )
    if shape == "pose":
        return Target(x=target[0], y=target[1], theta=target[2])
    if shape == "heading":
        return Target(theta=target[0])
    if shape == "path" and step.points:
        x, y = step.points[-1]
        heading = step.setting("end_heading")
        return Target(x=x, y=y, theta=float(heading) if is_number(heading) else None)
    if shape == "poses" and len(target) >= 2:  # (FBLib's moveRAMSETE: x, y, theta each)
        return Target(x=target[-3], y=target[-2]) if len(target) >= 3 else Target()
    return Target()


def step_rows(route: Route, record, started_s: float = 0.0) -> list[dict]:
    """Each step of ``route`` as it went in a run, from its ``RouteRecord``, in the form a
    run's reported motions take (runtime/motions.py's ``Motion.row``): how it ended, how far
    the robot really was from the step's target, how far its library thought it was, and how
    fast the robot still moved. A LemLib motion ends "done" or, having used up its timeout,
    "timeout"; one with a minimum speed or an early exit passes its target, and the others
    settle on it. An FBLib motion ends as FBLib says it did. ``started_s``: when the run's
    autonomous period began, on the run's clock (a row's ``time_s`` is on that clock)."""
    from vexsim.algorithms.localization.base import Pose
    from vexsim.runtime import motions

    def pose(value) -> Pose | None:
        return None if value is None else Pose(value[0], value[1], 90.0 - value[2])

    def moment(at) -> motions.Moment:
        speed, yaw = at.speeds or (0.0, 0.0)
        return motions.Moment(at.time_s + started_s, pose(at.pose), pose(at.lemlib), speed, yaw)

    rows = []
    for number, step in enumerate(route.steps, 1):
        seen = record.steps.get(number)
        target = step_target(step)
        if seen is None or seen.started is None:  # the run ended before it
            rows.append(_unstarted(number, step, target))
            continue
        motion = motions.Motion(
            number, number, step.kind, target, "autonomous", started_s, moment(seen.started)
        )
        end = record.step_end(number)
        if end is not None:
            motion.ended, motion.result = moment(end), "done"
            if step.motion is not None:
                moving = record.motion_time(number)
                passes = any(
                    is_number(v) and v
                    for v in (step.setting("min_speed", 0), step.setting("early_exit", 0))
                )
                motion.end = motions.PASSED if passes else motions.SETTLED
                limit = step.timeout if is_number(step.timeout) and step.timeout > 0 else None
                if moving is not None and limit is not None and round(moving * 1000) >= limit:
                    motion.result, motion.end = "timeout", motions.GAVE_UP
                ran = [m for m in record.step_motions(number) if m.ended is not None]
                if ran and ran[-1].result:  # its library's own word for it (FBLib's)
                    motion.result, motion.end = ran[-1].result, ran[-1].end or motion.end
                if seen.motion_result:
                    motion.result = seen.motion_result.status
                    motion.end = {"SETTLED": motions.SETTLED, "PASSED": motions.PASSED}.get(
                        motion.result, motions.GAVE_UP
                    )
        row = {**motion.row(), "label": label(step)}
        if seen.motion_result:  # (one of vexsim's own motions: its own account, as run_route's)
            row["motion_result"] = dataclasses.asdict(seen.motion_result)
        rows.append(row)
    return rows


def _unstarted(number: int, step: Step, target) -> dict:
    """The row of a step the run never reached."""
    keys = (
        "started_s", "ended_s", "time_s", "duration_s", "result", "end", "pose", "estimate",
        "error_in",
        "error_deg", "believed_in", "believed_deg", "localization_in", "exit_speed_in_s",
        "exit_yaw_deg_s",
    )  # fmt: skip
    return {
        "number": number, "name": step.kind, "label": label(step), "phase": "autonomous",
        "target": target.row(), **dict.fromkeys(keys), "moving": False, "missed": False,
    }  # fmt: skip


def run_json(result: dict) -> str:
    """A route's run (``run_route``'s) as ``vexsim route run --json`` prints it: Python's JSON
    of it (15.0, not 15), which the maker copies or saves as it is."""
    return json.dumps(result, indent=2) + "\n"


def job_spec(params: dict) -> tuple[RunSpec, dict[str, str | None]]:
    """The run a ``route_seeds`` job's params ask for (each seed's, but for its seed), and the
    texts it's checked with: a route's, or an FBLib routine's."""
    root, noise, text = params.get("root"), params.get("noise"), params.get("text")
    if params.get("routine") is None:
        return route_spec(params["route"], root, noise=noise, text=text)
    start = params.get("start")
    return routine_spec(
        params["project"], params["routine"], root, robot=params.get("robot"),
        field=params.get("field"), start=tuple(start) if start else None, noise=noise,
        text=text, file=params.get("file"),
    )  # fmt: skip


def route_job(params: dict, report) -> dict:
    """A ``route`` job: ``run_route`` on ``params["route"]`` (relative to ``params["root"]``),
    or on ``params["text"]`` as that file, when the editor's text isn't saved; and that run as
    ``vexsim route run --json`` prints it (``json_text``)."""
    if params.get("routine") is not None:  # an FBLib routine of the file, by its name
        start = params.get("start")
        result = run_routine(
            params["project"], params["routine"], params.get("root"), robot=params.get("robot"),
            field=params.get("field"), start=tuple(start) if start else None,
            seed=params.get("seed", 0), noise=params.get("noise"), log=report,
            text=params.get("text"), file=params.get("file"),
        )  # fmt: skip
        return {**result, "json_text": run_json(result)}
    result = run_route(
        params["route"], params.get("root"), seed=params.get("seed", 0),
        noise=params.get("noise"), log=report, text=params.get("text"),
    )  # fmt: skip
    return {**result, "json_text": run_json(result)}


# --- for the editor ------------------------------------------------------------------------------


def project_headers(project: str | os.PathLike[str]) -> list[str]:
    """The project's own headers, relative to it, for a route's ``functions``: those under
    include/ that aren't a template's (PROS, LemLib...)."""
    from vexsim.bridge.functions import TEMPLATE_DIRS

    include = Path(project) / "include"
    found = []
    for path in sorted(include.rglob("*")) if include.is_dir() else []:
        rel = path.relative_to(include)
        theirs = rel.parts[0] not in (*TEMPLATE_DIRS, "FBLib")  # (nor a library's own)
        if path.suffix in (".h", ".hpp", ".hh", ".hxx") and theirs:
            found.append(f"include/{rel.as_posix()}")
    return [h for h in found if h != "include/main.h" and h != "include/api.h"]


def new_route_text(
    name: str,
    robot: str | None,
    field: str | None,
    start: tuple[float, float, float],
) -> str:
    """A new route's YAML (LemLib's motions): no steps yet. ``robot`` and ``field`` are
    relative to the route's file; ``start`` is LemLib's x, y, theta."""
    words = [_text(round(v, 2)) for v in start]
    lines = [
        "# An autonomous route, for vexsim (its README: Autonomous routes). Numbers are",
        "# LemLib's: inches, and theta in degrees clockwise from +y.",
        f"version: {VERSION}",
        f"name: {json_word(name)}",
    ]
    if robot:
        lines.append(f"robot: {json_word(robot)}   # relative to this file")
    if field:
        lines.append(f"field: {json_word(field)}")
    lines += [
        f"start: [{', '.join(words)}]   # chassis.setPose(x, y, theta)",
        "functions: []   # headers whose functions steps can call",
        "steps: []",
    ]
    return "\n".join(lines) + "\n"


def json_word(text: str) -> str:
    """A word as YAML reads it back: plain when it can be, else quoted."""
    from vexsim.app.yamledit import _word

    return _word(text)


def route_file_name(name: str) -> str:
    """A route's file name from its name: ``Left 40`` is ``left_40.yaml``."""
    slug = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    return (slug or "route") + ".yaml"


# --- mirroring ------------------------------------------------------------------------------------


def mirror_changes(route: Route, functions, axis: str) -> tuple[list, list[str]]:
    """The changes that make ``route`` the one for the other side of the field: mirrored
    across its middle line x = 0 (``axis`` "x": x becomes -x) or y = 0 ("y"). Turns go the
    other way and swings lock the other side; the team's functions are mirrored as their
    ``// vexsim:`` comments say. Also, what it can't mirror. A routine read from C++
    (app/cppread.py) gets changes app/cppedit.py makes: by FBLib's names, and for what's
    written as code a word that it's as it was."""
    from vexsim.app.yamledit import Change

    if axis not in ("x", "y"):
        raise ValueError("mirror across x = 0 (axis x) or y = 0 (axis y)")
    cpp = route.lib is not None

    def point(x: float, y: float) -> list[float]:
        return [-x, y] if axis == "x" else [x, -y]

    def heading(theta: float) -> float:
        mirrored = (-theta if axis == "x" else 180.0 - theta) % 360.0
        return 0.0 if abs(mirrored - 360.0) < 1e-9 else mirrored

    def tidy(values: list[float]) -> list[float]:
        return [round(v, 6) + 0.0 for v in values]

    changes, notes = [], []
    if route.start is not None:
        x, y, theta = route.start
        changes.append(Change("set", "start", tidy([*point(x, y), heading(theta)])))
    else:
        notes.append("its start is as it was: no setPose of numbers starts it")
    for k, step in enumerate(route.steps):
        where = f"steps[{k}]"
        shape = step.motion.shape if step.motion is not None else ""
        coded = _coded(step)
        if coded:
            many = len(coded) > 1 or coded[0].endswith("s")
            notes.append(
                f"step {k + 1}: its {_listed(coded)} {'are' if many else 'is'} written as code: "
                f"change {'them' if many else 'it'} by hand"
            )
        if shape == "poses":
            if not coded:
                why = f"{step.kind}'s poses are as they were: change them by hand"
                notes.append(f"step {k + 1}: {why}")
            continue
        if "target" in coded:  # (what else it says is mirrored)
            shape = ""
        if shape == "arc":  # the other way round
            changes.append(
                Change("set", f"{where}.{step.kind}", tidy([step.target[0], -step.target[1]]))
            )
        elif shape == "path":
            points = [tidy(point(x, y)) for x, y in step.points]
            changes.append(Change("set", f"{where}.{step.kind}", points))
        elif shape == "heading":
            changes.append(
                Change("set", f"{where}.{step.kind}", tidy([heading(step.target[0])])[0])
            )
        elif shape == "point":
            changes.append(Change("set", f"{where}.{step.kind}", tidy(point(*step.target))))
        elif shape == "arc_to":  # to the mirrored point, bending the other way
            x, y, radius = step.target
            changes.append(Change("set", f"{where}.{step.kind}", tidy([*point(x, y), -radius])))
        elif shape == "pose":
            x, y, theta = step.target
            value = tidy([*point(x, y), heading(theta)])
            changes.append(Change("set", f"{where}.{step.kind}", value))
        if step.motion is not None:  # (a distance is as far, along wherever it faces)
            end = step.setting("end_heading")
            if is_number(end):
                key = "endHeading" if cpp else "end_heading"
                changes.append(Change("set", f"{where}.{key}", tidy([heading(end)])[0]))
            direction = step.option("direction")
            if "direction" not in coded and str(direction).lower() in ("cw", "ccw"):
                other = {"cw": "ccw", "ccw": "cw", "CW": "CCW", "CCW": "CW"}[direction]
                changes.append(Change("set", f"{where}.direction", other))
            offset = step.option("offset")  # so far clockwise of a point: counter-clockwise
            if is_number(offset) and offset % 360 not in (0, 180):
                changes.append(Change("set", f"{where}.offset", tidy([(-offset) % 360])[0]))
            facing = step.option("heading")  # the way FBLib's settleAt ends facing
            if is_number(facing):
                changes.append(Change("set", f"{where}.heading", tidy([heading(facing)])[0]))
            if "side" not in coded and step.side in ("left", "right"):
                other = "right" if step.side == "left" else "left"
                changes.append(Change("set", f"{where}.{'side' if cpp else 'locked_side'}", other))
        elif step.kind == "call" and functions is not None:
            changes += _mirror_call(step, where, functions, axis, notes, point, heading)
        elif step.kind == "code" and _drives(step, route, functions):
            notes.append(f"step {k + 1}: its code drives the chassis: change it by hand")
    return changes, notes


# What a mirror changes of a motion's params, by FBLib's names
_SIDED = ("direction", "offset", "heading", "endHeading")


def _coded(step: Step) -> list[str]:
    """What a mirror would change of a motion, but that it's written as code: its target, its
    side, a field of its params structs, or a whole one that has such a field."""
    if step.motion is None:
        return []
    structs = dict(step.motion.structs)
    turned = step.motion.shape != "distance"  # (that's as far on the other side)
    found = ["target"] if turned and any(isinstance(v, Code) for v in step.target) else []
    found += ["side"] if isinstance(step.side, Code) else []
    for name, value in step.options:
        if isinstance(value, Code) and set(structs.get(name, [name])) & set(_SIDED):
            found.append(name)
    return found


def _listed(words: list[str]) -> str:
    return " and ".join([", ".join(words[:-1]), words[-1]] if len(words) > 1 else words)


def _drives(step: Step, route: Route, functions) -> bool:
    """Whether a routine's step kept as code (an ``if``, a loop, a declaration) moves the robot
    another way on the other side: it calls one of FBLib's motions, sets the pose or drives by
    power, or calls a function whose ``// vexsim:`` comment says it moves the robot."""
    from vexsim.bridge.routines import _tokens

    motions = route.lib.motions if route.lib is not None else {}
    names = {name for name, motion in motions.items() if motion.shape != "distance"}
    names |= {"runMotion", "setPosition", "setHeading", "tank", "arcade", "curvature"}
    if route.start is not None:  # (else it's the start, which a note of its own is about)
        names.add("setPose")
    words = [t.text for t in _tokens(step.text or "")]
    for before, word, after in zip(["", *words], words, words[1:], strict=False):
        if after != "(":
            continue
        if before in (".", "->"):
            if word in names:
                return True
        elif functions is not None and (fn := functions.named(word)) is not None:
            if fn.hint is not None and fn.hint.motion not in ("drive", "pause", "none"):
                return True
    return False


def call_away(step: Step) -> float | None:
    """How far from the way to its point a call of one of the team's functions ends facing
    (degrees, clockwise), as FBLib's params written in the call say: its back first
    (``{.forwards = false}``), or turned from it (``{.offset = 180}``). None: by an offset that
    isn't a number."""
    away = 0.0
    for _, arg in step.args:
        if not isinstance(arg, Code):
            continue
        if re.search(r"\.\s*forwards\s*=\s*false\b", arg):
            away += 180.0
        if offset := re.search(r"\.\s*offset\s*=\s*([^,}]+)", arg):
            number = re.fullmatch(r"([-+]?(?:\d+\.?\d*|\.\d+))[fF]?", offset[1].strip())
            if number is None:
                return None
            away += float(number[1])
    return away


def _mirror_call(step: Step, where: str, functions, axis: str, notes: list[str], point, heading):
    from vexsim.app.yamledit import Change

    fn = functions.named(step.function)
    hint = fn.hint if fn is not None else None
    number = int(where.removeprefix("steps[").rstrip("]")) + 1
    if hint is None:
        notes.append(
            f"step {number}: {step.function}() is as it was: nothing says how it moves the "
            "robot (a // vexsim: comment above it would)"
        )
        return []
    given = dict(step.args)

    def value(arg) -> float | None:
        if not isinstance(arg, str):
            return None
        if arg in given:
            return given[arg] if is_number(given[arg]) else None
        param = fn.param(arg)
        literal = param.literal() if param is not None else None
        return (
            literal if isinstance(literal, int | float) and not isinstance(literal, bool) else None
        )

    changes = []

    def put(arg, mirrored: float) -> None:
        changes.append(Change("set", f"{where}.args.{arg}", round(mirrored, 6) + 0.0))

    # what its FBLib params say of a side, written in the call (half a turn is as far either way)
    written = " ".join(arg for arg in given.values() if isinstance(arg, Code))
    sided = [name for name in _SIDED if re.search(rf"\.\s*{name}\s*=", written)]
    if "offset" in sided and (away := call_away(step)) is not None and away % 180 == 0:
        sided.remove("offset")
    if sided:
        many = len(sided) > 1
        notes.append(
            f"step {number}: its {_listed(sided)} {'are' if many else 'is'} written as code: "
            f"change {'them' if many else 'it'} by hand"
        )

    angles = {"turn_by": [0], "turn_to_heading": [0], "arc": [1], "pose": [2]}
    to_a_heading = hint.motion in ("turn_to_heading", "pose")
    for index in angles.get(hint.motion, []):
        arg = hint.args[index]
        current = value(arg)
        if current is None:
            notes.append(
                f"step {number}: {step.function}() turns {'to' if to_a_heading else 'by'} a fixed "
                "angle, so its mirror image is another function: change that step by hand"
            )  # (its own step stays as it was)
            return []
        put(arg, heading(current) if to_a_heading else -current)
    if hint.motion in ("point", "pose", "turn_to_point"):
        xs, ys = hint.args[0], hint.args[1]
        px, py = value(xs), value(ys)
        if px is None or py is None:
            notes.append(
                f"step {number}: {step.function}()'s point is fixed, so it can't be mirrored: "
                "change that step by hand"
            )
            return []
        mx, my = point(px, py)
        if mx != px:
            put(xs, mx)
        if my != py:
            put(ys, my)
    return changes


def mirror_text(text: str, path: str | os.PathLike[str], axis: str) -> tuple[str, list[str]]:
    """A route's text mirrored (``mirror_changes``), named as the mirror image, and what
    couldn't be mirrored."""
    from vexsim.app.yamledit import Change, apply

    checked = load_route(path, text)
    if checked.route is None:
        if any(i.message == CONVERT for i in checked.errors):
            raise ValueError(CONVERT)
        raise ValueError("the route doesn't read: fix it before mirroring it")
    changes, notes = mirror_changes(checked.route, checked.functions, axis)
    changes.append(Change("set", "name", f"{checked.route.name} (mirrored)"))
    return apply(text, changes), notes
