"""A run of the simulator, as ``vexsim run`` takes it, and how to get it ready to start.

``RunSpec`` holds what decides what is simulated: the robot, program (and for a PROS
project, the autonomous routine picked), field, start pose, mode, seed, noise, scripted
input or a log to follow, the program's environment, the battery's charge, how hot its motors
start and what its code's time costs. It converts to and from ``vexsim run``'s arguments, so
the UI can show any run as a command.

Getting a run ready takes three steps, which the CLI runs one after another and the UI
spreads over its server, a build job and a worker process:
1. ``check`` loads and validates the configs and finds the program (no user code runs);
2. ``build`` compiles a PROS project (a ``Job`` in the UI, given the same ``build_options``,
   its result checked by the same ``build_refusal``);
3. ``program_factory`` and ``simulation_factory`` make the program and the simulation.
"""

from __future__ import annotations

import argparse
import math
import os
import re
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field

from vexsim.config.field import FieldConfig
from vexsim.config.issues import ConfigIssue
from vexsim.config.robot import NOISE_PRESETS as NOISE_PRESETS
from vexsim.config.robot import NoisePreset, RobotConfig, Rules

Mode = Literal["autonomous", "driver", "match", "skills"]
Noise = NoisePreset
Sticks = Literal["tank", "arcade"]
MODES: tuple[str, ...] = ("autonomous", "driver", "match", "skills")
DEFAULT_BUSY_TIMEOUT_S = 5.0


class RunError(Exception):
    """A run can't start: a config error, a missing file, a bad argument or a failed build.

    ``issues`` holds config problems (printed one per line); ``message`` says what's wrong
    otherwise.
    """

    def __init__(self, message: str, issues: list[ConfigIssue] | None = None, *, source: str = ""):
        self.message = message
        self.issues = list(issues or [])
        self.source = source
        super().__init__(message)


class Follow(BaseModel):
    """A virtual driver that drives the robot along a log's path (``vexsim.runtime.follow``):
    the program's driver control, through its own sticks and drive curve."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    # a robot log (vexsim's logger) or an MCL log; a saved run leaves it out, for any log
    log: str | None = None
    sticks: Sticks = "tank"  # tank: both sticks' y; arcade: left y forward, right x turning
    # the program's LemLib ExpoDriveCurve(deadband, min output, curve), if it has one
    curve: tuple[float, float, float] | None = None


class Cpu(BaseModel):
    """The time a PROS run's code takes on a Brain (``vexsim.bridge.cpu``): measured on this
    computer as it runs, or charged as a recording has it, so that the code takes that long."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    mode: Literal["measure", "charge"]
    costs: str | None = None  # charge: what one run was measured at (--cpu-costs)
    session: str | None = None  # measure: a calibration session whose CPU test timed the Brain
    # how many times slower than this computer a Brain is (--cpu-factor); None: as recorded, or
    # as vexsim assumes
    factor: Annotated[float, Field(gt=0, allow_inf_nan=False)] | None = None

    @classmethod
    def from_args(cls, args: argparse.Namespace) -> Cpu | None:
        """What a command's ``--cpu`` options ask for (None: nothing); RunError where they
        don't go together."""
        from vexsim.bridge.cpu import chosen

        try:
            asked = chosen(args)
        except ValueError as exc:
            raise RunError(str(exc)) from None
        return None if asked is None else cls(**asked)

    def to_args(self) -> list[str]:
        """The command's options for it."""
        args = ["--cpu", self.mode]
        for flag, value in (("--cpu-costs", self.costs), ("--cpu-session", self.session)):
            if value:
                args += [flag, value]
        return args if self.factor is None else [*args, "--cpu-factor", _number(self.factor)]

    def resolved(self, base: str | os.PathLike[str] | None) -> Cpu:
        """A copy with its files' paths made absolute against ``base`` (None: as is). The costs
        can be a recorded run's, by the name the app gives its file (``followed``)."""
        costs = _absolute(followed(self.costs), base) if self.costs else None
        return self.model_copy(update={"costs": costs, "session": _absolute(self.session, base)})

    def request(self) -> dict:
        """What a robot host is asked for (``vexsim.bridge.cpu.request``), its files read.
        Raises RunError for one that isn't there, or can't be used."""
        from vexsim.bridge.cpu import request

        if self.costs and not Path(self.costs).is_file():
            raise RunError(f"CPU costs not found: {self.costs}")
        try:
            return request(**self.model_dump())
        except (ValueError, OSError) as exc:
            raise RunError(str(exc)) from None


def _absolute(path: str | None, base: str | os.PathLike[str] | None) -> str | None:
    """``path`` from ``base``, if it's a relative one and there's a base."""
    if path is None or base is None or Path(path).is_absolute():
        return path
    return str(Path(base) / path)


class RunSpec(BaseModel):
    """Everything ``vexsim run`` takes that decides what is simulated.

    Paths are as given: relative to the working directory for the CLI, to the workspace
    for the UI (``resolved`` makes them absolute). ``start`` is x, y (inches) and heading
    (degrees, counter-clockwise from +x).
    """

    model_config = ConfigDict(extra="forbid", frozen=True)

    robot: str
    program: str | None = None
    routine: str | None = None  # a PROS project's, run inside autonomous() (bridge/routines.py)
    route: str | None = None  # a route's file (app/routes.py), run as a routine is
    field: str | None = None
    mode: Mode | None = None
    start: tuple[float, float, float] = (0.0, 0.0, 0.0)
    seed: int = 0
    noise: Noise | None = None
    rules: Rules | None = None
    input: str | None = None
    follow: Follow | None = None
    env: dict[str, str] = Field(default_factory=dict)
    sd: str | None = None  # PROS projects: a folder that stands in for the brain's SD card
    busy_timeout: float = DEFAULT_BUSY_TIMEOUT_S
    # the battery's state of charge as the run starts, 0 to 1 (``--battery``, in percent)
    battery_soc: Annotated[float, Field(ge=0.0, le=1.0, allow_inf_nan=False)] = 1.0
    # how hot every motor is as the run starts (``--motor-temp``, °C); None: as the robot's
    # overrides have it, or the room's temperature
    motor_temp_c: Annotated[float, Field(allow_inf_nan=False)] | None = None
    cpu: Cpu | None = None  # PROS projects: its code's time measured, or charged (``--cpu``)

    @classmethod
    def from_args(cls, args: argparse.Namespace) -> RunSpec:
        """The spec of a parsed ``vexsim run`` command line. A run that follows a log
        starts where the log does, and one with a routine where its setPose puts it, unless
        ``--start`` says otherwise."""
        follow = None
        if getattr(args, "follow", None):
            curve = parse_curve(args.curve) if args.curve else None
            follow = Follow(log=args.follow, sticks=args.sticks or "tank", curve=curve)
        elif getattr(args, "sticks", None) or getattr(args, "curve", None):
            raise RunError("--sticks and --curve go with --follow")
        routine = getattr(args, "routine", None)
        route = getattr(args, "route", None)
        given = route_defaults(route) if route else {}
        if args.start is not None:
            start = (args.start.x, args.start.y, args.start.heading)
        elif follow is not None:
            start = log_start(followed(follow.log), follow.log)
        elif route:
            start = given.get("start", (0.0, 0.0, 0.0))
        else:
            start = routine_start(args.program, routine) or (0.0, 0.0, 0.0)
        robot = args.robot or given.get("robot")
        if not robot:
            raise RunError("pick the robot: vexsim run ROBOT (or --route FILE, whose robot it is)")
        battery = getattr(args, "battery", None)
        if battery is not None and not 0.0 <= battery <= 100.0:
            raise RunError(f"--battery is a charge in percent, 0 to 100, not {battery:g}")
        motor_temp = getattr(args, "motor_temp", None)
        if motor_temp is not None and not math.isfinite(motor_temp):
            raise RunError("--motor-temp must be finite")
        return cls(
            robot=robot,
            program=args.program or given.get("program"),
            routine=routine,
            route=route,
            field=args.field or given.get("field"),
            mode=args.mode,
            start=start,
            seed=args.seed,
            noise=args.noise,
            rules=getattr(args, "rules", None),
            input=args.input,
            follow=follow,
            env=parse_env(args.env or ()),
            sd=getattr(args, "sd", None),
            busy_timeout=args.busy_timeout,
            battery_soc=1.0 if battery is None else battery / 100.0,
            motor_temp_c=motor_temp,
            cpu=Cpu.from_args(args) if hasattr(args, "cpu") else None,
        )

    def to_args(self) -> list[str]:
        """``vexsim run``'s arguments for this spec (defaults left out)."""
        args = ["run", self.robot]
        for flag, value in (
            ("--program", self.program),
            ("--routine", self.routine),
            ("--route", self.route),
            ("--field", self.field),
        ):
            if value:
                args += [flag, value]
        if self.mode:
            args += ["--mode", self.mode]
        if any(self.start):
            args.append("--start=" + ",".join(_number(v) for v in self.start))
        if self.seed:
            args += ["--seed", str(self.seed)]
        if self.rules:
            args += ["--rules", self.rules]
        if self.noise:
            args += ["--noise", self.noise]
        if self.input:
            args += ["--input", self.input]
        if self.follow is not None:
            if self.follow.log:
                args += ["--follow", self.follow.log]
            if self.follow.sticks != "tank":
                args += ["--sticks", self.follow.sticks]
            if self.follow.curve:
                args.append("--curve=" + ",".join(_number(v) for v in self.follow.curve))
        for key, value in self.env.items():
            args += ["--env", f"{key}={value}"]
        if self.sd:
            args += ["--sd", self.sd]
        if self.busy_timeout != DEFAULT_BUSY_TIMEOUT_S:
            args += ["--busy-timeout", _number(self.busy_timeout)]
        if self.battery_soc != 1.0:
            args += ["--battery", _number(round(self.battery_soc * 100.0, 8))]
        if self.motor_temp_c is not None:
            args += ["--motor-temp", _number(self.motor_temp_c)]
        if self.cpu is not None:
            args += self.cpu.to_args()
        return args

    def command_line(self) -> str:
        """The command that runs this spec, as typed in a terminal."""
        return " ".join(["vexsim", *(quote_arg(a) for a in self.to_args())])

    def resolved(self, base: str | os.PathLike[str] | None) -> RunSpec:
        """A copy with every relative path made absolute against ``base`` (None: as is). The
        log to follow and the CPU costs can be a run's file, by the name the app gives it: it's
        where the runs are kept, in a terminal as in the app (``followed``)."""
        follow = self.follow
        if follow is not None and follow.log:
            follow = follow.model_copy(update={"log": _absolute(followed(follow.log), base)})
        cpu = None if self.cpu is None else self.cpu.resolved(base)
        named = ("robot", "program", "route", "field", "input", "sd")
        paths = {key: _absolute(getattr(self, key), base) for key in named}
        return self.model_copy(update={**paths, "follow": follow, "cpu": cpu})


def route_defaults(
    route: str, base: str | os.PathLike[str] | None = None, text: str | None = None
) -> dict[str, Any]:
    """What a run of ``route`` takes from it: its robot, project, field and start, paths as
    ``route`` is given (relative to ``base``, or the working directory); what it can't read
    is left out, for ``check`` to explain. ``text``: the route's, if it isn't saved yet."""
    import yaml

    from vexsim.app.routes import project_of, read_route
    from vexsim.config.issues import ConfigError
    from vexsim.config.yaml_io import load_yaml_file, parse_yaml

    path = Path(base or ".") / route
    try:
        data = load_yaml_file(path) if text is None else parse_yaml(text)
        found, _ = read_route(data, path.stem)
    except (ConfigError, yaml.YAMLError):
        found = None
    folder = os.path.dirname(route)

    def beside(relative: str) -> str:  # with /, as the app has workspace paths, on Windows too
        return Path(os.path.normpath(os.path.join(folder, relative))).as_posix()

    given: dict[str, Any] = {}
    if project_of(path) is not None:
        given["program"] = beside("..")
    if found is not None:
        for key in ("robot", "field"):
            if getattr(found, key):
                given[key] = beside(getattr(found, key))
        given["start"] = found.start_pose()
    return given


def routine_start(project: str | None, routine: str | None) -> tuple[float, float, float] | None:
    """Where a PROS project's routine starts (its setPose), if it says."""
    from vexsim.bridge.routines import find_routines

    if not project or not routine or not Path(project).is_dir():
        return None
    found = find_routines(project)
    picked = found.named(routine) if found else None
    return picked.start_pose() if picked else None


def parse_curve(text: str) -> tuple[float, float, float]:
    """``--curve DEADBAND,MIN_OUTPUT,CURVE`` (LemLib's ExpoDriveCurve) as numbers."""
    import math

    try:
        values = tuple(float(v) for v in text.split(","))
    except ValueError:
        values = ()
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise RunError(f"--curve needs DEADBAND,MIN_OUTPUT,CURVE (e.g. 15,20,1.05), got {text!r}")
    return values  # type: ignore[return-value]


def logged_path(
    path: str | os.PathLike[str], shown: str | os.PathLike[str] | None = None
) -> tuple[list[float], list[tuple[float, ...]]]:
    """Where a log says the robot went, for a run to follow (``LoggedPath``): a robot log's
    first pose (vexsim's logger, ``vexsim_log::pose``), or an MCL log's estimates. Raises
    RunError, naming the log as ``shown``, if it's neither or has no path."""
    from vexsim.calibration.log import RobotLog
    from vexsim.mcllog import MclLog, MclLogError
    from vexsim.runtime.follow import robot_log_path

    shown = path if shown is None else shown
    try:
        log = RobotLog.read(path)
    except ValueError:
        try:
            return MclLog.read(path).path()
        except MclLogError as exc:
            raise RunError(f"{shown}: {exc}") from None
    try:
        return robot_log_path(log)
    except ValueError as exc:
        raise RunError(f"{shown}: {exc}") from None


def followed(log: str) -> str:
    """Where a log to follow (or a recording's CPU costs) is: a run's file, by the name the app
    gives it (.vexsim/runs/<id>/...), where the runs are kept
    (``vexsim.app.runs.kept_elsewhere``), so a run's command works in a terminal too; any other
    file as it's named."""
    from vexsim.app.runs import kept_elsewhere

    found = kept_elsewhere(log)
    return log if found is None else str(found[1])


def log_start(
    path: str | os.PathLike[str], shown: str | os.PathLike[str] | None = None
) -> tuple[float, float, float]:
    """Where a log to follow starts: x, y (in) and heading (degrees counter-clockwise
    from +x), rounded as a start pose is typed. Raises RunError, naming the log as ``shown``,
    if it doesn't read."""
    from vexsim.calibration.log import RobotLog
    from vexsim.mcllog import MclLog, MclLogError

    shown = path if shown is None else shown
    try:
        RobotLog.read(path)
    except (OSError, ValueError):
        try:
            x, y, heading = MclLog.read(path).start
        except MclLogError as exc:
            raise RunError(f"{shown}: {exc}") from None
    else:
        _, poses = logged_path(path, shown)
        x, y, theta = poses[0]
        heading = math.degrees(theta)
    return (round(x, 2), round(y, 2), round(heading % 360, 2))


def parse_env(items) -> dict[str, str]:
    """``KEY=VALUE`` strings (``--env``) as a dict; raises RunError on anything else."""
    env: dict[str, str] = {}
    for item in items:
        key, sep, value = item.partition("=")
        if not sep or not key:
            raise RunError(f"--env needs KEY=VALUE, got {item!r}")
        env[key] = value
    return env


_SAFE = re.compile(r"^[A-Za-z0-9_\-./:=,+@%]+$")


def quote_arg(arg: str) -> str:
    """An argument as typed in a terminal: quoted when it has spaces or shell characters."""
    if _SAFE.match(arg):
        return arg
    return '"' + arg.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _number(value: float) -> str:
    return f"{value:.10g}"


def is_pros_project(path: str | os.PathLike[str]) -> bool:
    """Whether ``--program`` names a PROS project (its folder, or its project.pros)."""
    p = Path(path)
    return p.is_dir() or p.name == "project.pros"


@dataclass
class Prepared:
    """A checked spec: its configs loaded, its program found (but not loaded or built)."""

    spec: RunSpec
    config: RobotConfig
    field: FieldConfig | None
    project: Path | None = None  # the PROS project folder, if the program is one
    program_file: Path | None = None  # the Python program, if the program is one
    follow: Any = None  # the path to follow (vexsim.runtime.follow.LoggedPath), if any
    route: Any = None  # the route to run, checked (vexsim.app.routes.CheckedRoute), if any
    # an FBLib project's routine to run by its name, read (vexsim.app.cppread.CppRoutine)
    fblib_routine: Any = None
    # what its robot host is asked for (vexsim.bridge.cpu.request): the spec's ``cpu``, read
    cpu: dict | None = None
    warnings: list[ConfigIssue] = field(default_factory=list)

    @property
    def steps(self) -> Any:
        """The route model of what the run's steps are: its route's, or its routine's."""
        if self.route is not None:
            return self.route.route
        if self.fblib_routine is not None:
            return self.fblib_routine.route
        return None


def check(
    spec: RunSpec,
    base: str | os.PathLike[str] | None = None,
    *,
    route_text: str | None = None,
    routine_text: str | None = None,
    routine_file: str | None = None,
) -> Prepared:
    """Load and validate what ``spec`` names, relative to ``base``. No robot code runs.
    ``route_text``: the route's text, when the editor's isn't saved; ``routine_text``: an
    FBLib routine's file's, likewise (``routine_file``: that file, relative to the project,
    where the routine may be one the text has and the file doesn't yet).

    Raises RunError: the robot's or the field's config issues, or a missing file.
    """
    from vexsim.config.loader import validate_field, validate_robot

    named, spec = spec, spec.resolved(base)  # messages name files as the spec does
    robot = validate_robot(spec.robot, rules=spec.rules)
    if not robot.ok or robot.config is None:
        raise RunError(f"{named.robot}: invalid robot config", robot.issues, source=named.robot)
    warnings = list(robot.warnings)
    field_config = None
    if spec.field:
        report = validate_field(spec.field)
        if not report.ok:
            message = f"{named.field}: invalid field config"
            raise RunError(message, report.issues, source=named.field or "")
        field_config = report.config
        warnings += report.warnings
    config = robot.config if spec.motor_temp_c is None else _warm(robot.config, spec.motor_temp_c)
    prepared = Prepared(spec, config, field_config, warnings=warnings)
    if spec.program:
        if is_pros_project(spec.program):
            project = Path(spec.program)
            prepared.project = project if project.is_dir() else project.parent
        elif Path(spec.program).is_file():
            prepared.program_file = Path(spec.program)
        else:
            raise RunError(f"program not found: {named.program}")
    if spec.routine:
        _check_routine(prepared, named, routine_text, routine_file)
    if spec.route:
        _check_route(prepared, named, route_text)
    if spec.input and not Path(spec.input).is_file():
        raise RunError(f"input not found: {named.input}")
    if spec.follow is not None:
        prepared.follow = _path_to_follow(spec, named)
    if spec.sd and Path(spec.sd).exists() and not Path(spec.sd).is_dir():
        raise RunError(f"the SD card is a folder, and {named.sd} is a file")
    if spec.cpu is not None:
        prepared.cpu = _cpu_request(prepared, named)
    for where in start_blocked(robot.config, field_config, spec.start):
        message = (
            "the robot starts partly outside the walls; move its start in"
            if where == WALLS
            else f"the robot starts on top of {where}; move its start"
        )
        prepared.warnings.append(ConfigIssue("warning", "start", message))
    return prepared


def _warm(config: RobotConfig, temperature_c: float) -> RobotConfig:
    """The robot with every motor, whichever its size, at this temperature as the run starts."""
    heat = dict.fromkeys(("thermal.initial_c", "thermal_5_5w.initial_c"), temperature_c)
    return config.model_copy(update={"overrides": {**config.overrides, **heat}})


def _cpu_request(prepared: Prepared, named: RunSpec) -> dict:
    """What the run's robot host is asked for: its tasks timed, or charged with a recording's
    costs."""
    asked = prepared.spec.cpu
    if prepared.project is None:
        raise RunError("CPU profiling requires a PROS program")
    if asked.costs and not Path(asked.costs).is_file():  # (named as the run names it)
        raise RunError(f"CPU costs not found: {named.cpu.costs}")
    return asked.request()


def _check_routine(
    prepared: Prepared, named: RunSpec, text: str | None = None, file: str | None = None
) -> None:
    """The routine picked is one of the PROS project's (bridge/routines.py). An FBLib
    project's is read from its C++ (app/cppread.py; ``text``: its file's, unsaved)."""
    from vexsim.bridge.routines import AUTON_HEADER, find_routines

    routine = prepared.spec.routine
    if prepared.project is None:
        raise RunError(f"{routine}() is a PROS project's routine, but the program isn't one")
    found = find_routines(prepared.project)
    if found is None:
        raise RunError(f"{named.program} has no {AUTON_HEADER}, so no routines to pick from")
    if found.fblib:
        _check_fblib_routine(prepared, found, routine, text, file)
        return
    picked = found.named(routine)
    if picked is None:
        other = next((o for o in found.others if o.name == routine), None)
        if other is not None:
            raise RunError(f"{routine}() {other.why}, so it isn't a routine ({AUTON_HEADER})")
        names = ", ".join(r.name for r in found.routines) or "none"
        raise RunError(f"there's no routine {routine}() in {AUTON_HEADER} (its routines: {names})")
    if picked.source is None:
        raise RunError(
            f"{routine}() is declared in {AUTON_HEADER}, but vexsim can't tell which file "
            "defines it, so a run can't pick it"
        )
    if prepared.spec.mode == "driver":
        message = "a routine runs in the autonomous period: in autonomous, match or skills mode"
        prepared.warnings.append(ConfigIssue("warning", "routine", message))


def _check_fblib_routine(
    prepared: Prepared, found, routine: str, text: str | None, file: str | None = None
) -> None:
    """An FBLib project's routine, by its C++ name or the one it's registered under (in
    ``file``'s ``text``, where they're given)."""
    from vexsim.app.cppread import RoutineError, read_routine
    from vexsim.bridge.fbroutines import find_fblib_routines

    picked = found.named(routine)
    if text is not None and file is not None:  # as the editor has the file
        mine = find_fblib_routines(prepared.project, {file: text}).named(routine)
        if mine is not None:
            prepared.fblib_routine = None
            try:
                prepared.fblib_routine = read_routine(prepared.project, mine.name, text, file=file)
            except RoutineError as exc:
                raise RunError(str(exc)) from None
            if mine.hidden:
                raise RunError(
                    f"{mine.name}() is static or in an anonymous namespace, so only its own "
                    "file can call it: a run can't run it by name"
                )
            return
    if picked is None:
        names = ", ".join(r.display or r.name for r in found.routines) or "none"
        raise RunError(f"{prepared.project.name} has no routine {routine} (its routines: {names})")
    if picked.hidden:
        raise RunError(
            f"{picked.name}() is static or in an anonymous namespace, so only its own file can "
            "call it: a run can't run it by name"
        )
    try:
        prepared.fblib_routine = read_routine(
            prepared.project, picked.name, text, file=picked.source
        )
    except RoutineError as exc:
        raise RunError(str(exc)) from None
    if prepared.spec.mode == "driver":
        message = "a routine runs in the autonomous period: in autonomous, match or skills mode"
        prepared.warnings.append(ConfigIssue("warning", "routine", message))


def _check_route(prepared: Prepared, named: RunSpec, text: str | None = None) -> None:
    """The route reads and checks, and the run is its project's, in the autonomous period."""
    from vexsim.app.routes import load_route

    spec = prepared.spec
    if spec.routine:
        raise RunError("a run picks a routine or runs a route, not both")
    if text is None and not Path(spec.route).is_file():
        raise RunError(f"route not found: {named.route}")
    checked = load_route(spec.route, text)
    if checked.route is None or checked.errors:
        raise RunError(f"{named.route}: the route has errors", checked.errors, source=named.route)
    project = checked.project
    if prepared.project is None and prepared.program_file is None and not spec.program:
        prepared.project = project
    elif prepared.project is None or prepared.project.resolve() != project.resolve():
        raise RunError(
            f"{named.route} is a route of {project}, so the run's program is that project"
        )
    if spec.mode == "driver":
        raise RunError("a route runs in the autonomous period: in autonomous, match or skills mode")
    prepared.route = checked
    for issue in checked.issues:
        if issue.severity == "warning" and issue.location != "start":
            where = f"{issue.location}: " if issue.location else ""
            prepared.warnings.append(ConfigIssue("warning", "route", where + issue.message))


def _path_to_follow(spec: RunSpec, named: RunSpec):
    from vexsim.runtime.follow import LoggedPath

    if spec.input:
        raise RunError("a run follows a log or takes scripted input, not both")
    if not spec.follow.log:
        raise RunError("pick the log to follow")
    shown = named.follow.log
    if not Path(spec.follow.log).is_file():
        raise RunError(f"log not found: {shown}")
    return LoggedPath(*logged_path(spec.follow.log, shown))


WALLS = "the walls"


def start_blocked(
    config: RobotConfig, field: FieldConfig | None, start: tuple[float, float, float]
) -> list[str]:
    """What the robot would start on top of: solid field elements its footprint overlaps
    (each name once, of an element of several parts), and the walls if it sticks out past
    them. The run moves it off them (physics/arena.py)."""
    import math

    from vexsim.physics.arena import Arena
    from vexsim.physics.params import resolve_params
    from vexsim.units import in_to_m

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
    import math

    import numpy as np

    from vexsim.geometry import Polygon
    from vexsim.physics.arena import Arena
    from vexsim.physics.params import resolve_params
    from vexsim.units import in_to_m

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
    import math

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


def build_options(prepared: Prepared) -> dict[str, Any]:
    """What ``build_project`` takes for the run, besides its project: for a route, the
    headers of the team's functions and whose motions its runner makes (the route's
    library). The CLI's build and the app's build job both take these."""
    if prepared.fblib_routine is not None:
        return {"routine": routine_build(prepared.fblib_routine)}
    route = prepared.route.route if prepared.route is not None else None
    if route is None:
        return {}
    return {"route": list(route.functions), "route_library": route.library}


def routine_build(read) -> Any:
    """A routine build (bridge/build.py) of an FBLib routine read from its C++: its file's
    text, with each step's statement marked."""
    from vexsim.bridge.build import RoutineBuild

    spans = tuple((s.start, s.end) for s in read.steps)
    return RoutineBuild(read.routine.name, read.file, read.text, spans)


def build_refusal(
    prepared: Prepared,
    functions_left_out: dict[str, str],
    routines: list[str],
    notes: list[str],
) -> str | None:
    """Why the run can't start on its project's build (``BuildResult``'s functions left out
    of a route's runner, the routines it can switch to, its notes), or None if it can: a
    step calls a function no file defines, or the routine picked can't be switched to."""
    route = prepared.route.route if prepared.route is not None else None
    for number, step in enumerate(route.steps if route else (), 1):
        why = functions_left_out.get(step.function or "")
        if why:
            return f"step {number} calls {step.function}(), which {why}"
    routine = prepared.spec.routine
    if routine and prepared.fblib_routine is None and routine not in routines:
        why = next((n for n in notes if n.startswith(f"{routine}() ")), None)
        return why or f"the build has no routine {routine}() to pick"
    return None


def build(prepared: Prepared, log: Callable[[str], None] | None = print) -> Path:
    """Compile the PROS project (incrementally); returns the robot host executable."""
    from vexsim.bridge.build import BuildError, build_project

    if prepared.project is None:
        raise ValueError("this run's program isn't a PROS project")
    try:
        result = build_project(prepared.project, log=log, **build_options(prepared))
    except BuildError as exc:
        raise RunError(str(exc)) from None
    why = build_refusal(prepared, result.functions_left_out, result.routines, result.notes)
    if why:
        raise RunError(why)
    return result.executable


def program_factory(
    prepared: Prepared,
    executable: str | os.PathLike[str] | None = None,
    *,
    plan: bool = False,
    cpu: dict | None = None,
) -> tuple[Callable[[], Any], str]:
    """A function that makes the program for each simulation, and the competition mode.

    A Python program is imported here, in this process, with the spec's environment
    variables set; a PROS project needs its ``executable`` (see ``build``) and gets them
    through its robot host process. ``plan``: the run's route planned (its library's own dry
    run of it, bridge/runner.py), not run. ``cpu``: what its robot host is asked for in place
    of what the spec asks (a benchmark's or a sweep's own ``--cpu``).
    """
    spec = prepared.spec
    if prepared.project is not None:
        from vexsim.bridge.program import CppProgram

        if executable is None:
            raise ValueError("a PROS project needs its executable: build it first")
        name = prepared.project.resolve().name
        route = None
        library = "lemlib"
        steps = prepared.fblib_routine is not None  # (a routine build: runs it by name)
        if prepared.route is not None:
            from vexsim.app.routes import runner_input

            checked = prepared.route
            route = runner_input(checked.route, checked.functions, checked.drive)
            library = checked.route.library

        env = dict(spec.env)
        if spec.sd:  # the folder that stands in for the SD card (bridge/cpp/runtime/usd.cpp)
            folder = Path(spec.sd).resolve()
            folder.mkdir(parents=True, exist_ok=True)
            env["VEXSIM_SD_DIR"] = str(folder)

        cpu = cpu or prepared.cpu
        if cpu is None and env.get("VEXSIM_CPU") == "measure":  # (a saved run's, from before `cpu`)
            cpu = {"mode": "measure"}

        def make_cpp():
            return CppProgram(
                executable,
                name=name,
                busy_timeout_s=spec.busy_timeout,
                cpu=cpu,
                env=env,
                routine=None if steps else spec.routine,
                route=route,
                route_library=library,
                plan=plan,
                steps=steps,
            )

        return make_cpp, spec.mode or "autonomous"

    from vexsim.runtime.program import load_program

    os.environ.update(spec.env)  # a Python program runs in this process
    module = load_program(prepared.program_file) if prepared.program_file else None
    mode = spec.mode or ("autonomous" if hasattr(module, "autonomous") else "driver")
    if mode in ("autonomous", "skills") and not hasattr(module, "autonomous"):
        what = f"{prepared.program_file.name} has none" if module else "there's no program"
        raise RunError(
            f"{mode} mode runs the program's autonomous(), and {what}: "
            "pick a program that has one, or driver or match mode"
        )
    return (lambda: module), mode


def simulation_factory(
    prepared: Prepared,
    make_program: Callable[[], Any],
    mode: str,
    *,
    input_source=None,
    echo: Callable[[str], None] | None = print,
    on_create: Callable[[Any], None] | None = None,
    drawings: bool = True,
) -> Callable[[], Any]:
    """A function that makes a fresh Simulation of the run, started in ``mode``.

    ``on_create(sim)`` runs before the mode starts (e.g. to attach a logger). A run that
    follows a log gets a new ``PathFollower`` each time, as its input, not ``input_source``.
    ``drawings`` False: a run nobody watches, so what its code draws isn't kept.
    """
    from vexsim.algorithms.localization.base import Pose
    from vexsim.runtime.follow import PathFollower, drive_geometry
    from vexsim.runtime.simulation import Simulation

    spec = prepared.spec

    def factory():
        source = input_source
        if prepared.follow is not None:
            track, top_speed = drive_geometry(prepared.config)
            source = PathFollower(
                prepared.follow,
                track_in=track,
                top_speed_in_s=top_speed,
                sticks=spec.follow.sticks,
                curve=spec.follow.curve,
            )
        sim = Simulation(
            prepared.config,
            program=make_program(),
            field=prepared.field,
            seed=spec.seed,
            noise=spec.noise,
            start=Pose(*spec.start),
            battery_soc=spec.battery_soc,
            input_source=source,
            echo=echo,
            drawings=drawings,
        )
        if prepared.follow is not None:
            source.attach(sim)
        if on_create is not None:
            on_create(sim)
        sim.start(mode)
        return sim

    return factory
