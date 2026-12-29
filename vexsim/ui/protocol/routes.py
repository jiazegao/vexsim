"""Autonomous routes in the maker: the team's functions, a route's text checked and patched, new
routes, mirroring, export; and a project's routines."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import SerializerFunctionWrapHandler, model_serializer

from vexsim.ui.protocol.base import _Message
from vexsim.ui.protocol.configs import PlacedIssue, TextSpan
from vexsim.ui.protocol.results import RouteMotionResult
from vexsim.ui.protocol.workspace import Preview


class RouteStepEnd(_Message):
    """Where a step of a route ended in a run (LemLib's convention: x, y in inches, theta in
    degrees clockwise from +y); times are seconds into the autonomous period."""

    number: int  # from 1
    kind: str
    label: str
    started_s: float | None
    ended_s: float | None  # None: it didn't end before the run did
    duration_s: float | None
    pose: tuple[float, float, float] | None  # where the robot really was
    lemlib: tuple[float, float, float] | None  # where its library's odometry put it
    timed_out: bool | None  # a motion that used up its timeout; None: not a motion
    # how its last motion ended in its library's own word, where the library says (FBLib's
    # settled, stopped, passed, timeout, stalled...)
    result: str | None = None
    motion_result: RouteMotionResult | None = None


class RoutePlanStep(_Message):
    """A step in its library's own dry run of the route (same convention)."""

    number: int
    pose: tuple[float, float, float] | None  # where the dry run ended it
    seconds: float | None  # how long its motions took there; None: it started none
    result: str | None  # how the last of them ended there


class RoutePlan(_Message):
    """A route as its library plans it: FBLib's dry run of the steps, its controllers on an
    ideal drive (what its selector previews a routine with)."""

    error: str | None
    steps: list[RoutePlanStep]
    seconds: float | None  # the motions' time in all
    path: list[tuple[float, float]]  # where it went: x, y


class RouteRun(_Message):
    """A route run headless: where each step ended."""

    name: str
    error: str | None  # why the route couldn't run, or stopped
    started: bool
    finished: bool  # every step ended
    ended_s: float | None  # when the last step ended
    period_s: float  # the autonomous period it's measured against
    steps: list[RouteStepEnd]
    path: list[tuple[float, float, float, float]] = []  # where it drove: time, x, y, theta
    plan: RoutePlan | None = None  # its library's own plan of it, where it has one (FBLib)
    # the run (all but this) as `vexsim route run --json` prints it, to copy or save as it is:
    # the route job's (the command's JSON has none)
    json_text: str = ""


class RoutineInfo(_Message):
    """A PROS project's routine (``vexsim.bridge.routines``): a function its
    include/custom/auton.hpp declares that takes no arguments; in a project that holds FBLib,
    one it registers with FBLib's selector (or its auton file's other ``void name()``)."""

    name: str  # as C++ calls it: left40, or auton::left40
    line: int  # its declaration's, in the header (FBLib's: its definition's, in its file)
    source: str | None  # the file that defines it; None: vexsim can't tell, so it can't be picked
    start: tuple[float, float, float] | None  # where its setPose puts the robot: x, y, heading
    # FBLib's: the name its selector lists it under, and whether it's registered at all (left
    # out of a LemLib project's routines)
    display: str | None = None
    registered: bool = True

    @model_serializer(mode="wrap")
    def _fblibs_alone(self, handler: SerializerFunctionWrapHandler) -> dict[str, Any]:
        data = handler(self)
        if data.get("display") is None:
            data.pop("display", None)
            data.pop("registered", None)
        return data


class NotRoutineInfo(_Message):
    name: str
    line: int
    why: str  # it takes arguments, returns a value, ...


class RouteInfo(_Message):
    """A route in a PROS project's routes/ folder (``vexsim.app.routes``), to run it."""

    path: str  # its file, in the workspace
    name: str
    robot: str | None  # workspace paths of the configs it names
    field: str | None
    start: tuple[float, float, float] | None  # where it starts: x, y, heading
    problem: str | None  # why it can't run as it is


class ProjectRoutines(_Message):
    """A PROS project's routines, to pick one for a run, and its routes."""

    header: str  # where they're declared, in the project
    found: bool  # whether the project has that header
    routines: list[RoutineInfo]
    others: list[NotRoutineInfo]  # functions the header declares that can't be routines
    routes: list[RouteInfo] = []


class RouteParamInfo(_Message):
    name: str
    type: str  # as C++ has it
    # (code: one a routine read from C++ passes as written, a struct or a reference, say)
    kind: Literal["integer", "number", "bool", "enum", "code"]
    default: str | None  # as written
    value: float | bool | str | None  # the default as a value a route can pass, if it's plain
    values: list[str] = []  # an enum's values


class MotionHintInfo(_Message):
    """How a function moves the robot, as the ``// vexsim:`` comment above it says."""

    motion: Literal[
        "drive", "turn_by", "turn_to_heading", "turn_to_point", "arc", "point", "pose", "none"
    ]
    args: list[str | float]  # each a parameter's name, or a number


class RouteFunctionInfo(_Message):
    """One of the team's functions a route can call (``vexsim.bridge.functions``)."""

    name: str
    header: str
    line: int
    declaration: str
    params: list[RouteParamInfo]
    required: int  # how many arguments a call needs
    hint: MotionHintInfo | None
    hint_problem: str | None  # why its vexsim: comment doesn't read


class NotRouteFunctionInfo(_Message):
    name: str
    header: str
    line: int
    why: str


class RouteStepData(_Message):
    """A step as the route's file has it: `kind` is a motion's (move_to_point...), a pause's,
    `call`, or `invalid` (it doesn't read). A routine's (read from its C++): FBLib's method
    name, its options by FBLib's field names, or `code`, a statement kept as written."""

    kind: str
    library: Literal["lemlib", "fblib"] = "lemlib"  # whose motions its route's are
    target: list[float]  # a motion's x, y (and theta), or theta; a wait's ms or distance
    timeout: float | None
    side: Literal["left", "right"] | None
    options: dict[str, float | bool | str]
    function: str | None
    args: dict[str, float | bool | str]
    label: str
    # a routine's: what's written as code, not as a value the forms take (`target[1]`,
    # `timeout`, an option's name, `args.NAME`; `target` for points written as code), as
    # written; a target with any is drawn from FBLib's plan alone (its `target` is empty)
    code: dict[str, str] = {}
    text: str | None = None  # a routine's statement, as written
    comment: str | None = None  # the comment lines just above it


class RouteData(_Message):
    """A route (``vexsim.app.routes.Route``), its numbers in LemLib's convention."""

    name: str
    library: Literal["lemlib", "fblib"] = "lemlib"  # whose motions its steps are
    start: tuple[float, float, float]
    robot: str | None  # as written, relative to its file
    field: str | None
    functions: list[str]
    steps: list[RouteStepData]
    drive: dict[str, float] = {}  # its drive: section, as written
    # an FBLib routine read from its C++: its name as C++ calls it, and whether a setPose of
    # numbers of its own gives its start (else `start` is where the run puts the robot, or
    # where the function `start_from` sets it, which the routine calls first: not its own)
    routine: str | None = None
    start_written: bool = True
    start_from: str | None = None


class RouteDriveInfo(_Message):
    """The model of the drive a route's arcs and smooth paths drive with, and the limits
    they're planned within (``vexsim.calibration.feedforward.DriveModel``): what the route's
    drive: section gives, and vexsim's for the rest, from its robot's config."""

    kS: float  # V
    kV: float  # V per in/s
    kA: float  # V per in/s^2
    kT: float  # V, against the scrub in a turn
    kP: float  # V per in/s the wheels are behind
    max_velocity: float  # in/s
    max_accel: float  # in/s^2
    max_lateral_accel: float  # in/s^2
    top_speed: float  # in/s, at 12 V


class FblibFieldInfo(_Message):
    """A field of one of an FBLib motion's params structs, as FBLib declares it
    (``vexsim.bridge.fblib_api``); a step keeps it under `key`."""

    key: str
    struct: str
    name: str
    type: str
    kind: Literal["number", "integer", "bool", "enum", "code"]
    default: float | bool | str | None  # None: none written as a value (endHeading's NaN)
    default_text: str
    help: str  # its comment in the header
    hidden: bool  # its comment says it's deprecated or has no effect: not offered
    enum: str | None


class FblibParamInfo(_Message):
    name: str
    type: str
    kind: str  # number, integer, bool, enum, struct, poses or code
    default: str | None
    enum: str | None
    struct: str | None


class FblibMotionInfo(_Message):
    """One of ``FBLIB::Chassis``'s motions: what its target is drawn as (``shape``, from its
    parameters' names; None: from FBLib's plan alone), and whether it moves, turns, swings or
    settles on a point close by."""

    name: str
    kind: Literal["move", "turn", "swing", "settle"]
    shape: Literal["point", "pose", "heading", "distance", "arc", "arc_to", "path", "poses"] | None
    code_only: bool  # it takes something only code can give (runMotion)
    params: list[FblibParamInfo]
    fields: list[FblibFieldInfo]


class FblibApiInfo(_Message):
    """FBLib's API, as the project's own headers declare it."""

    motions: list[FblibMotionInfo]
    enums: dict[str, list[str]]
    pause: bool  # FBLIB::wait, which a preview skips
    registration: bool  # FBLIB_AUTON
    wait_turned: bool = False  # Chassis::waitUntilTurned
    drive_model: bool = False  # ChassisConfig has a driveModel, for its planned motions


class RouteCheck(_Message):
    """A route's text, checked: its issues where they're written, and when it reads, the
    route, the functions its headers declare, its robot and field to draw, and where each
    step is written (`steps[3]`)."""

    issues: list[PlacedIssue]
    route: RouteData | None
    functions: list[RouteFunctionInfo]
    # the functions of the project's other headers: adding one as a step lists its header too
    more_functions: list[RouteFunctionInfo] = []
    others: list[NotRouteFunctionInfo]
    headers: list[str]  # the project's own headers, any of which `functions` can list
    preview: Preview | None
    track: float | None  # the drive's track width (in): a swing turns about one side
    drive: RouteDriveInfo | None = None  # what its arcs and smooth paths drive with (or would)
    # the motion libraries its project holds, LemLib first
    libraries: list[Literal["lemlib", "fblib"]] = []
    places: dict[str, TextSpan]
    project: str | None  # workspace paths: its project, robot and field
    robot_path: str | None
    field_path: str | None
    api: FblibApiInfo | None = None  # an FBLib routine's: its project's FBLib
    # and what vexsim works out from the robot's config for the project's
    # ChassisConfig, in C++ (vexsim.calibration.feedforward.drive_cpp), where its FBLib has a
    # drive model and the robot two sides to drive
    drive_cpp: str | None = None
    # an FBLib route from before FBLib's routines were C++, which only converts into one
    # (``POST /api/routes/convert``): it doesn't read, and `issues` says why
    convertible: bool = False
    # its arcs and paths run with a copy of vexsim's motion library, in its project, that isn't
    # this vexsim's: they plan and end as that copy has it, and only `issues` can say how
    own_library: bool = False


class FblibRoutineMade(_Message):
    """A routine a change made (a new one, a copy, a mirrored copy), in its file."""

    path: str  # the file, in the workspace
    routine: str  # its name, as its selector lists it
    notes: list[str] = []  # what couldn't be done (mirrored, registered...)


class FblibRoutineRequest(_Message):
    """One of an FBLib project's routines, in its file: to copy (as `name`) or delete."""

    path: str
    routine: str
    name: str | None = None


class RouteFile(_Message):
    """A route, opened for editing. `version` is of the bytes on disk."""

    path: str
    text: str
    version: str
    check: RouteCheck
    routine: str | None = None  # an FBLib routine of the file (its C++, `path`)


class RouteCheckRequest(_Message):
    path: str  # the route's file in the workspace, which its paths are relative to
    text: str
    # an FBLib routine of the file `path` (its name), drawn with the run's robot and field
    routine: str | None = None
    robot: str | None = None
    field: str | None = None


class RouteEdit(_Message):
    """A change to a route's text: `set` a value at `location`, `add` one to the end of the
    list there, `remove` the item or key there, `insert` one as the list item at `location`
    (`steps[2]`), or `move` the item there to the index `value` (``vexsim.app.yamledit``)."""

    op: Literal["set", "add", "remove", "rename", "insert", "move"]
    location: str
    value: Any = None


class RoutePatchRequest(_Message):
    path: str
    text: str
    edits: list[RouteEdit]
    routine: str | None = None  # as RouteCheckRequest's
    robot: str | None = None
    field: str | None = None


class RoutePatched(_Message):
    """The text with the edits made in place (nothing else in it changed), checked."""

    text: str
    check: RouteCheck


class NewRouteRequest(_Message):
    """A new route in a PROS project's routes/ folder (never over a file), with the robot and
    field given (workspace paths) and its start where the run bar has it (x, y, heading).
    Its motions are `library`'s, one the project holds; with none given, the project's:
    LemLib's, or FBLib's in a project that holds FBLib and not LemLib."""

    project: str
    name: str
    robot: str | None = None
    field: str | None = None
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)
    library: Literal["lemlib", "fblib"] | None = None


class NewRoute(_Message):
    path: str
    routine: str | None = None  # an FBLib project's new routine, in its auton file `path`
    note: str | None = None  # (its FBLib can't register it, say)


class MirrorRouteRequest(_Message):
    """A mirrored copy of a route: across x = 0 (`x`: x becomes -x) or y = 0 (`y`)."""

    path: str
    text: str
    axis: Literal["x", "y"]
    routine: str | None = None  # an FBLib routine of the file (saved: the copy goes beside it)


class MirroredRoute(_Message):
    path: str  # the copy
    notes: list[str]  # what it couldn't mirror
    routine: str | None = None  # an FBLib routine's copy, in the same file


class RoutesExportRequest(_Message):
    """Write a PROS project's routes into it as routines (``POST /api/routes/export``).
    ``update_library``: and update its copy of vexsim's motion library, if it's an older one
    that nobody has changed."""

    project: str
    update_library: bool = False


class ExportedRoutine(_Message):
    """A route as a routine: ``name()``, from ``route`` (relative to the project), starting at
    LemLib's x, y, theta."""

    name: str
    route: str
    start: tuple[float, float, float]


class ExportedFile(_Message):
    """A file an export writes (relative to the project), and its change as a unified diff."""

    path: str
    state: Literal["new", "changed", "unchanged"]
    diff: str


class ExportedLibrary(_Message):
    """The project's own copy of vexsim's motion library (`vexsim.bridge.motionlib`), where its
    routes need it: what it is, whether an export can update it, and whether this one does."""

    state: Literal["current", "older", "newer", "changed"]
    says: str
    can_update: bool
    updated: bool


class RoutesExport(_Message):
    """A project's routes as routines (`vexsim.app.autons`): what an export would write
    (``GET``), or wrote (``POST``); the routes it leaves out, and why. No routines: none can
    be exported until the project's motion library is updated."""

    project: str
    routines: list[ExportedRoutine]
    files: list[ExportedFile]
    left_out: list[str]
    notes: list[str]
    library: ExportedLibrary | None = None


class ConvertRouteRequest(_Message):
    """Write an FBLib route from before FBLib's routines were C++ into its project's auton file
    as a routine (``POST /api/routes/convert``); the route's file stays."""

    path: str


class ConvertedRoute(_Message):
    """An FBLib route as a routine (`vexsim.app.autons.convert`): what converting it would write
    (``GET``), or wrote (``POST``)."""

    path: str  # the auton file, in the workspace
    routine: str  # the routine's name, as its selector lists it
    function: str  # and its function's
    file: ExportedFile  # the auton file's change
    notes: list[str]
    # the route's robot and field (workspace paths), for the run bar: a routine names neither
    robot: str | None = None
    field: str | None = None
