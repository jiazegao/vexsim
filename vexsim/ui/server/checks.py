"""A config and a route, checked, as the protocol has them (for their editors' endpoints)."""

from __future__ import annotations

import contextlib
import functools
from pathlib import Path

from vexsim.app import configs
from vexsim.app.frames import preview_of
from vexsim.app.workspace import Workspace
from vexsim.bench.scenario import Scenario
from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.ui.protocol import (
    ConfigCheck,
    FblibApiInfo,
    FblibFieldInfo,
    FblibMotionInfo,
    FblibParamInfo,
    MotionHintInfo,
    NotRouteFunctionInfo,
    PlacedIssue,
    Preview,
    RouteCheck,
    RouteData,
    RouteDriveInfo,
    RouteFunctionInfo,
    RouteParamInfo,
    RouteStepData,
    ScenarioChoices,
    TextSpan,
)


def _checked(checked: configs.CheckedConfig) -> ConfigCheck:
    """A checked config as the protocol has it."""

    def span(place: configs.Span | None) -> TextSpan | None:
        if place is None:
            return None
        return TextSpan(
            line=place.line,
            column=place.column,
            end_line=place.end_line,
            end_column=place.end_column,
        )

    config = checked.config
    return ConfigCheck(
        issues=[
            PlacedIssue(
                severity=issue.severity,
                location=issue.location,
                message=issue.message,
                span=span(issue.span),
            )
            for issue in checked.issues
        ],
        robot=config if isinstance(config, RobotConfig) else None,
        field=config if isinstance(config, FieldConfig) else None,
        scenario=config if isinstance(config, Scenario) else None,
        summary=checked.summary,
        places={item: span(place) for item, place in checked.places.items()},
        written=checked.written,
        choices=None if checked.choices is None else ScenarioChoices(**checked.choices),
    )


def _span(place: configs.Span | None) -> TextSpan | None:
    if place is None:
        return None
    return TextSpan(
        line=place.line, column=place.column, end_line=place.end_line, end_column=place.end_column
    )


def _function_info(f, enums) -> RouteFunctionInfo:
    """One of the team's functions (``bridge.functions.Function``) as the editor takes it."""

    def param(p) -> RouteParamInfo:
        values = list(enums[p.enum].values) if p.enum and p.enum in enums else []
        return RouteParamInfo(
            name=p.name, type=p.type, kind=p.kind, default=p.default,
            value=p.literal(tuple(values)), values=values,
        )  # fmt: skip

    hint = None
    if f.hint is not None and f.hint.motion == "pause":  # (it waits: it doesn't move the robot)
        hint = MotionHintInfo(motion="none", args=[])
    elif f.hint is not None:
        hint = MotionHintInfo(motion=f.hint.motion, args=list(f.hint.args))
    return RouteFunctionInfo(
        name=f.name, header=f.header, line=f.line, declaration=f.declaration(),
        params=[param(p) for p in f.params], required=f.required, hint=hint,
        hint_problem=f.hint_problem,
    )  # fmt: skip


def _headers_functions(project: Path, listed: tuple[str, ...]):
    """The functions of ``project``'s own headers that a route doesn't list
    (``bridge.functions.Functions``), read again only when one of those headers changes."""
    from vexsim.app.routes import project_headers

    def stamp(header: str) -> tuple[int, int]:
        try:
            st = (project / header).stat()
        except OSError:  # gone since: find_functions says it's missing
            return (0, -1)
        return (st.st_mtime_ns, st.st_size)

    headers = tuple(h for h in project_headers(project) if h not in listed)
    return _read_functions(str(project), headers, tuple(stamp(h) for h in headers))


@functools.lru_cache(maxsize=16)
def _read_functions(project: str, headers: tuple[str, ...], stamps: tuple[tuple[int, int], ...]):
    from vexsim.bridge.functions import find_functions

    return find_functions(Path(project), list(headers))


def _route_checked(ws: Workspace, file: Path, text: str) -> RouteCheck:
    """A route's text, checked, as the editor takes it (``RouteCheck``)."""
    from vexsim.app import routes
    from vexsim.bridge.runner import project_libraries
    from vexsim.runtime.follow import drive_geometry

    checked, located = routes.check_text(text, file)
    route = checked.route
    issues = [
        PlacedIssue(severity=i.severity, location=i.location, message=i.message, span=_span(i.span))
        for i in located
    ]
    data = None
    places: dict[str, TextSpan] = {}
    if route is not None:
        data = RouteData(
            name=route.name, library=route.library, start=route.start, robot=route.robot,
            field=route.field,
            functions=list(route.functions), drive=route.drive,
            steps=[
                RouteStepData(
                    kind=step.kind, library=step.library, target=list(step.target),
                    timeout=step.timeout,
                    side=step.side, options=dict(step.options), function=step.function,
                    args=dict(step.args), label=routes.label(step),
                )  # fmt: skip
                for step in route.steps
            ],
        )  # fmt: skip
        try:
            root, _ = configs._compose(text)
        except Exception:  # it read a moment ago
            root = None
        # (drive: where it's written, even empty: the editor offers to take it out)
        for where in ["start", "drive", *(f"steps[{k}]" for k in range(len(route.steps)))]:
            place = _span(configs.locate(root, where, text, exact=True))
            if place is not None:
                places[where] = place
    found = checked.functions
    functions = [
        _function_info(f, found.enums) for f in (found.functions if found is not None else [])
    ]
    project = routes.project_of(file)
    more = []  # the functions of the project's other headers, for "Add a step" to find
    if found is not None and project is not None and route is not None:
        named = {f.name for f in functions}
        elsewhere = _headers_functions(project, tuple(route.functions))
        more = [
            _function_info(f, elsewhere.enums) for f in elsewhere.functions if f.name not in named
        ]
    others = [
        NotRouteFunctionInfo(name=o.name, header=o.header, line=o.line, why=o.why)
        for o in (found.others if found is not None else [])
    ]
    preview = track = None
    if checked.robot is not None:
        preview = Preview.model_validate(preview_of(checked.robot, checked.field or FieldConfig()))
        track = drive_geometry(checked.robot)[0]

    def listed(path: Path | None) -> str | None:
        try:
            return None if path is None else ws.relative(path)
        except ValueError:
            return None

    named = {
        key: (file.parent / getattr(route, key))
        if route is not None and getattr(route, key)
        else None
        for key in ("robot", "field")
    }
    drive = None
    model = checked.drive
    robot = checked.robot
    # what an arc would drive with (vexsim's own motions, which only a LemLib route has)
    lemlib = route is not None and route.library == routes.LEMLIB.key
    if model is None and lemlib and robot is not None:
        if robot.drivetrain.type in ("differential", "hdrive"):
            model = routes.route_drive(route, robot)
    if model is not None:
        drive = RouteDriveInfo(**{k: getattr(model, k) for k in RouteDriveInfo.model_fields})
    return RouteCheck(
        issues=issues, route=data, functions=functions, more_functions=more, others=others,
        headers=routes.project_headers(project) if project is not None else [],
        libraries=project_libraries(project) if project is not None else [],
        preview=preview, track=track, drive=drive, places=places, project=listed(project),
        robot_path=listed(named["robot"]), field_path=listed(named["field"]),
        own_library=checked.library is not None and not checked.library.ours,
        convertible=any(i.message == routes.CONVERT for i in checked.issues),
    )  # fmt: skip


# --- an FBLib routine, read from its C++ ----------------------------------------------------------


def project_of_file(path: Path) -> Path | None:
    """The PROS project a source file is in (the nearest folder above it that is one)."""
    from vexsim.bridge.build import is_pros_project

    for folder in path.parents:
        if (folder / "project.pros").is_file() or (
            (folder / "src").is_dir() and path.is_relative_to(folder / "src")
        ):
            return folder if is_pros_project(folder) else None
    return None


def step_data(step) -> RouteStepData:
    """A routine's step as the protocol has it: what's written as code in ``code`` (a target's
    other numbers too, where one of them is)."""
    from vexsim.app import routes
    from vexsim.app.routes import Code

    code: dict[str, str] = {}
    target = []
    for k, value in enumerate(step.target):
        if isinstance(value, Code):
            code[
                "target"
                if step.motion and step.motion.shape in ("path", "poses")
                else f"target[{k}]"
            ] = str(value)
        else:
            target.append(value)
    if code:
        target = []
        if not (step.motion and step.motion.shape in ("path", "poses")):
            code = {f"target[{k}]": routes._text(v) for k, v in enumerate(step.target)}
    timeout = step.timeout
    if isinstance(timeout, Code):
        code["timeout"] = str(timeout)
        timeout = None
    side = step.side
    if isinstance(side, Code) or side not in (None, "left", "right"):
        code["side"] = str(side)
        side = None
    options = {}
    for name, value in step.options:
        if isinstance(value, Code):
            code[name] = str(value)
        else:
            options[name] = value
    args = {}
    for name, value in step.args:
        if isinstance(value, Code):
            code[f"args.{name}"] = str(value)
        else:
            args[name] = value
    return RouteStepData(
        kind=step.kind, library=step.library, target=target, timeout=timeout, side=side,
        options=options, function=step.function, args=args, label=routes.label(step),
        code=code, text=step.text, comment=step.comment,
    )  # fmt: skip


def api_info(api) -> FblibApiInfo:
    data = api.data()
    return FblibApiInfo(
        motions=[
            FblibMotionInfo(
                name=m["name"], kind=m["kind"], shape=m["shape"], code_only=m["code_only"],
                params=[FblibParamInfo(**p) for p in m["params"]],
                fields=[FblibFieldInfo(**f) for f in m["fields"]],
            )  # fmt: skip
            for m in data["motions"]
        ],
        enums=data["enums"], pause=data["pause"], registration=data["registration"],
        wait_turned=data["wait_turned"], drive_model=data["drive_model"],
    )  # fmt: skip


def _cpp_function_info(f, scope: list[str]) -> RouteFunctionInfo:
    """A function a routine's file can call, by the name it calls it by from the routine's
    namespace."""
    parts = f.name.split("::")
    while scope and len(parts) > 1 and parts[0] == scope[0]:
        parts, scope = parts[1:], scope[1:]
    name = "::".join(parts)
    params = []
    for p_name, p_type, kind, default, values, _enum in f.params:
        value = None
        if default is not None and kind in ("integer", "number"):
            from vexsim.bridge.fblib_api import number_value

            value = number_value(default)
        elif default in ("true", "false") and kind == "bool":
            value = default == "true"
        elif default is not None and kind == "enum":
            value = default.split("::")[-1] if default.split("::")[-1] in values else None
        params.append(
            RouteParamInfo(
                name=p_name,
                type=p_type,
                kind=kind,
                default=default,
                value=value,
                values=list(values),
            )  # fmt: skip
        )
    declared = ", ".join(
        f"{p[1]} {p[0]}" + ("" if p[3] is None else f" = {p[3]}") for p in f.params
    )
    hint = None
    if f.hint is not None and f.hint.motion != "pause":
        hint = MotionHintInfo(motion=f.hint.motion, args=list(f.hint.args))
    elif f.hint is not None:
        hint = MotionHintInfo(motion="none", args=[])
    return RouteFunctionInfo(
        name=name, header=f.file, line=f.line, declaration=f"void {name}({declared})",
        params=params, required=f.required, hint=hint, hint_problem=None,
    )  # fmt: skip


def _routine_checked(
    ws: Workspace,
    file: Path,
    routine: str,
    text: str,
    robot: str | None = None,
    field: str | None = None,
    read=None,
) -> RouteCheck:
    """An FBLib routine of ``file`` (its text ``text``) read and checked, as the editor takes
    it (``RouteCheck``): drawn with the run's ``robot`` and ``field`` (workspace paths).
    ``read``: the routine, where it's been read from ``text`` already."""
    from vexsim.app.cppread import check_routine
    from vexsim.calibration.feedforward import characterize, drive_cpp
    from vexsim.config.loader import validated_file
    from vexsim.runtime.follow import drive_geometry

    project = project_of_file(file)
    robot_config = field_config = None
    if robot:
        report = validated_file("robot", ws.path(robot))
        robot_config = report.config if report.ok else None
    if field:
        report = validated_file("field", ws.path(field))
        field_config = report.config if report.ok else None
    issues: list[PlacedIssue] = []
    if project is None:
        problem = f"{ws.relative(file)} isn't in a PROS project"
        issues.append(PlacedIssue(severity="error", location="", message=problem, span=None))
        return RouteCheck(
            issues=issues, route=None, functions=[], others=[], headers=[], preview=None,
            track=None, places={}, project=None, robot_path=robot, field_path=field,
        )  # fmt: skip
    rel = file.relative_to(project).as_posix()
    checked = check_routine(project, routine, text, file=rel, field=field_config, read=read)
    read = checked.routine
    places: dict[str, TextSpan] = {}
    starts = [0, *(k + 1 for k, c in enumerate(text) if c == "\n")]

    def span(start: int, end: int) -> TextSpan:
        import bisect

        line = bisect.bisect_right(starts, start)
        end_line = bisect.bisect_right(starts, max(start, end - 1))
        return TextSpan(
            line=line, column=start - starts[line - 1] + 1, end_line=end_line,
            end_column=end - starts[end_line - 1] + 1,
        )  # fmt: skip

    data = None
    functions: list[RouteFunctionInfo] = []
    api = None
    if read is not None:
        for k, statement in enumerate(read.steps):
            places[f"steps[{k}]"] = span(statement.start, statement.end)
        if read.start is not None:
            places["start"] = span(read.start.start, read.start.end)
        route = read.route
        start = route.start
        if start is None:  # where the run puts the robot (or the origin), as LemLib has it
            start = (0.0, 0.0, 0.0)
        data = RouteData(
            name=route.name, library="fblib", start=start, robot=None, field=None, functions=[],
            steps=[step_data(step) for step in route.steps], routine=read.routine.name,
            start_written=read.start is not None, start_from=read.start_from,
        )  # fmt: skip
        scope = read.routine.scope
        own = [
            f for f in read.functions
            if not f.file.startswith("include/FBLib/") and f.name != read.routine.name
        ]  # fmt: skip
        functions = [_cpp_function_info(f, list(scope)) for f in own]
        api = api_info(read.api)
    for issue in checked.issues:
        at = None
        if issue.location.startswith("steps["):
            key = issue.location.split("]")[0] + "]"
            at = places.get(key)
        issues.append(
            PlacedIssue(
                severity=issue.severity, location=issue.location, message=issue.message, span=at
            )
        )
    preview = track = cpp = None
    if robot_config is not None:
        preview = Preview.model_validate(preview_of(robot_config, field_config or FieldConfig()))
        track = drive_geometry(robot_config)[0]
        sides = robot_config.drivetrain.type in ("differential", "hdrive")
        if sides and api is not None and api.drive_model:
            with contextlib.suppress(ValueError):  # (a drive too weak to move its robot has none)
                cpp = drive_cpp(robot_config, characterize(robot_config))
    return RouteCheck(
        issues=issues, route=data, functions=functions, more_functions=[], others=[],
        headers=[], libraries=["fblib"], preview=preview, track=track, drive=None,
        places=places, project=ws.relative(project), robot_path=robot, field_path=field,
        api=api, drive_cpp=cpp,
    )  # fmt: skip
