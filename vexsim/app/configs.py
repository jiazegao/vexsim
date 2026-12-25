"""Robot and field configs, and benchmark scenarios, as the browser's editors see them.

The YAML text stays the source of truth. ``check_text`` validates it as it's typed and
places each issue at its line; ``patch_text`` changes numbers in place, so a drag on the
editor's diagram rewrites one number (or adds one missing key) and leaves the rest of the
file, comments and layout included, exactly as it was. Both find their way through the
document with PyYAML's node positions (``yaml.compose``). ``new_scenario`` writes a scenario
to start from.
"""

from __future__ import annotations

import codecs
import functools
import hashlib
import math
import os
import re
import shutil
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

import yaml
from yaml.nodes import MappingNode, Node, ScalarNode, SequenceNode

from vexsim.bench.scenario import Scenario
from vexsim.config.field import FieldConfig
from vexsim.config.issues import ConfigIssue
from vexsim.config.robot import RULES, RobotConfig

ConfigKind = Literal["robot", "field", "scenario"]
Path_ = list[str | int]  # "drivetrain.wheels[2].pos_in" as ["drivetrain", "wheels", 2, "pos_in"]

# a key, a list index, or a key with dots in it, quoted: overrides["wheel.omni.lateral_mu"]
_TOKEN = re.compile(r'([^.\[\]"]+)|\[(\d+)\]|\["([^"]+)"\]')
_MERGE = "<<"
DECIMALS = 4  # numbers written by a drag: 0.0001 in, 0.0001 deg


class PatchError(ValueError):
    """A change that can't be made in place (the message says why)."""


@dataclass(frozen=True)
class Span:
    """Where a node's text is: 1-based lines and columns, the end just past its last
    character."""

    line: int
    column: int
    end_line: int
    end_column: int


@dataclass(frozen=True)
class LocatedIssue:
    severity: str
    location: str
    message: str
    span: Span | None  # None: about the whole document


@dataclass
class CheckedConfig:
    issues: list[LocatedIssue]
    config: RobotConfig | FieldConfig | Scenario | None  # None: it doesn't parse into the schema
    summary: list[str] = field(default_factory=list)  # as `vexsim validate-config` prints it
    places: dict[str, Span] = field(default_factory=dict)  # where each drawn item is written
    # a scenario's: its keys and values as its YAML has them (as JSON has them), and what its
    # forms offer (``scenario_choices``)
    written: dict[str, Any] | None = None
    choices: dict[str, Any] | None = None


@dataclass(frozen=True)
class Edit:
    location: str  # "sensors[1].pos_in", "sensors[1].heading_deg", ...
    value: float | list[float]


# --- reading ---------------------------------------------------------------------------------


def parse_location(location: str) -> Path_:
    return [
        int(index) if index else name or quoted for name, index, quoted in _TOKEN.findall(location)
    ]


class _Composer(yaml.SafeLoader):
    """Composes a document's nodes, noting the shared ones: anchored, or reached through an
    alias. Changing one of those in place would change it everywhere it's used."""

    def __init__(self, stream: str):
        super().__init__(stream)
        self.shared: set[int] = set()

    def compose_node(self, parent, index):
        if self.check_event(yaml.AliasEvent):
            node = super().compose_node(parent, index)
            self.shared.add(id(node))
            return node
        anchored = getattr(self.peek_event(), "anchor", None) is not None
        node = super().compose_node(parent, index)
        if anchored:
            self.shared.add(id(node))
        return node


def _compose(text: str) -> tuple[Node | None, set[int]]:
    loader = _Composer(text)
    try:
        return loader.get_single_node(), loader.shared
    finally:
        loader.dispose()


@dataclass
class _Found:
    chain: list[Node]  # the nodes along the path, from the document's root
    missing: Path_  # the end of the path that isn't in the document
    merged: bool = False  # it came in through a merge key (<<)


def _walk(root: Node, path: Path_) -> _Found:
    found = _Found([root], [])
    node, rest = root, list(path)
    while rest:
        step = _step(node, rest)
        if step is None:
            break
        node, used, merged = step
        found.chain.append(node)
        found.merged = found.merged or merged
        rest = rest[used:]
    found.missing = rest
    return found


def _step(node: Node, rest: Path_) -> tuple[Node, int, bool] | None:
    """The child the start of ``rest`` names, how many of its parts that took, and whether
    it came in through a merge key; None if there's no such child."""
    head = rest[0]
    if isinstance(node, SequenceNode):
        if isinstance(head, int) and 0 <= head < len(node.value):
            return node.value[head], 1, False
        return None
    if not isinstance(node, MappingNode):
        return None
    # a key may have dots in it (overrides: {wheel.omni.lateral_mu: ...}): the longest wins
    for used in range(len(rest), 0, -1):
        if not all(isinstance(part, str) for part in rest[:used]):
            continue
        key = ".".join(str(part) for part in rest[:used])
        for key_node, value_node in node.value:
            if isinstance(key_node, ScalarNode) and key_node.value == key:
                return value_node, used, False
    for key_node, value_node in node.value:
        if isinstance(key_node, ScalarNode) and key_node.value == _MERGE:
            sources = value_node.value if isinstance(value_node, SequenceNode) else [value_node]
            for source in sources:
                step = _step(source, rest)
                if step is not None:
                    return step[0], step[1], True
    return None


def _span(node: Node, text: str) -> Span:
    """The node's text; a block collection's first line only (it runs on until whatever
    comes next)."""
    start, end = node.start_mark, node.end_mark
    if isinstance(node, MappingNode | SequenceNode) and not node.flow_style:
        line_end = text.find("\n", start.index)
        line_end = len(text) if line_end < 0 else line_end
        if line_end > start.index and text[line_end - 1] == "\r":
            line_end -= 1
        return Span(
            start.line + 1,
            start.column + 1,
            start.line + 1,
            start.column + 1 + line_end - start.index,
        )
    return Span(start.line + 1, start.column + 1, end.line + 1, end.column + 1)


def locate(root: Node | None, location: str, text: str, exact: bool = False) -> Span | None:
    """Where an issue's dotted location is written: the node itself, or (unless ``exact``)
    the nearest enclosing one when the end of the path is missing (a required key, say)."""
    if root is None or not location:
        return None
    found = _walk(root, parse_location(location))
    node = found.chain[-1]
    if node is root or exact and found.missing:
        return None
    return _span(node, text)


def kind_of(text: str) -> ConfigKind | None:
    """Robot, field or benchmark scenario, by its keys (as the workspace tells them apart);
    None if none of them."""
    try:
        data = yaml.load(text, Loader=yaml.SafeLoader)
    except yaml.YAMLError:
        data = None
    if isinstance(data, Mapping):
        return kind_of_keys(data)
    # unreadable: guess from its top-level keys, so it can be opened and fixed
    if re.search(r"^(drivetrain|body)\s*:", text, re.MULTILINE):
        return "robot"
    if all(re.search(rf"^{key}\s*:", text, re.MULTILINE) for key in ("task", "robot")):
        return "scenario"
    if re.search(r"^(size_in|elements)\s*:", text, re.MULTILINE):
        return "field"
    return None


def kind_of_keys(data: Mapping) -> ConfigKind | None:
    """Robot, field or benchmark scenario, by a config's top-level keys: a drivetrain or a body
    makes it a robot (one whose drivetrain is misspelled is still one, to fix), a task and a
    robot a scenario, a size or elements a field."""
    if "drivetrain" in data or "body" in data:
        return "robot"
    if "task" in data and "robot" in data:
        return "scenario"
    if "size_in" in data or "elements" in data:
        return "field"
    return None


def check_text(
    text: str, kind: ConfigKind, folder: Path | None = None, workspace: Path | None = None
) -> CheckedConfig:
    """Validate a config's text as ``vexsim validate-config`` would (a scenario as ``vexsim
    bench`` loads it), with each issue at its place in the text. ``folder``: the file's, which
    a scenario's robot and field are found from (none: they aren't looked for); only those in
    ``workspace`` are looked at."""
    from vexsim.config.loader import validate_field, validate_robot
    from vexsim.config.summary import field_summary, robot_summary
    from vexsim.config.yaml_io import parse_yaml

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
        return CheckedConfig([LocatedIssue("error", "", problem, span)], None)
    except yaml.YAMLError as exc:
        return CheckedConfig([LocatedIssue("error", "", f"invalid YAML: {exc}", None)], None)
    if data is None:
        return CheckedConfig([LocatedIssue("error", "", "the file is empty", None)], None)
    if not isinstance(data, Mapping):
        message = "the top level of the file must be a mapping of keys"
        return CheckedConfig([LocatedIssue("error", "", message, None)], None)
    if kind == "scenario":
        return _scenario_checked(data, root, text, folder, workspace)

    report = validate_robot(data) if kind == "robot" else validate_field(data)
    issues = [_located(issue, root, text) for issue in report.issues]
    config = report.config
    if config is None:
        return CheckedConfig(issues, None)
    if isinstance(config, RobotConfig):
        summary = robot_summary(config)
        items = [f"drivetrain.wheels[{i}]" for i in range(len(config.drivetrain.wheels))]
        items += [f"sensors[{i}]" for i in range(len(config.sensors))]
        items += ["body.footprint_in", "body.cg_in"]
        items += [f"body.shape[{i}]" for i in range(len(config.body.shape or ()))]
    else:
        summary = field_summary(config)
        items = [f"elements[{i}]" for i in range(len(config.elements))] + ["size_in"]
    places = {item: span for item in items if (span := locate(root, item, text, True)) is not None}
    return CheckedConfig(issues, config, summary, places)


def _located(issue: ConfigIssue, root: Node | None, text: str) -> LocatedIssue:
    return LocatedIssue(
        issue.severity, issue.location, issue.message, locate(root, issue.location, text)
    )


# --- benchmark scenarios -----------------------------------------------------------------------


def _scenario_checked(
    data: Mapping, root: Node | None, text: str, folder: Path | None, workspace: Path | None
) -> CheckedConfig:
    """A scenario checked as ``vexsim bench`` loads it (``bench.scenario.validate_scenario``,
    and its robot and field, found from ``folder``), each issue where it's written, with what
    a trial would fail on: a parameter to vary that no robot has, and (its robot and field
    loaded) a localizer or a sensor its robot hasn't, or a layout its field can't have. With what
    it says, and what its forms offer."""
    from vexsim.bench.placement import placement_problems, start_problems
    from vexsim.bench.scenario import validate_scenario

    report = validate_scenario(data)
    found = list(report.issues) + _unknown_params(data)
    files = _ScenarioFiles() if folder is None else _scenario_files(data, folder, workspace)
    found += files.issues
    if report.config is not None:
        found += placement_problems(files.field, report.config.randomize)
        if files.robot is not None:
            found += start_problems(files.robot, files.field, report.config.start)
        found += _blind_gps(report.config, files)
    issues = [
        _located(ConfigIssue(i.severity, _untagged(i.location), i.message), root, text)
        for i in found
    ]
    written, choices = _jsonable(data), scenario_choices(files)
    if report.config is None:
        return CheckedConfig(issues, None, written=written, choices=choices)
    summary = scenario_summary(report.config)
    return CheckedConfig(issues, report.config, summary, written=written, choices=choices)


@dataclass
class _ScenarioFiles:
    """A scenario's robot and field, as they were found from its folder."""

    issues: list[ConfigIssue] = field(default_factory=list)
    paths: dict[str, str] = field(default_factory=dict)  # "robot", "field": workspace paths
    robot: RobotConfig | None = None  # each, when it loads
    field: FieldConfig | None = None  # (last: it hides dataclasses' field)


def _scenario_files(data: Mapping, folder: Path, workspace: Path | None) -> _ScenarioFiles:
    """A scenario's robot and field, found from its ``folder`` as ``vexsim bench`` finds them
    (``LoadedScenario.path``): an error for one that isn't there, or doesn't load as what it's
    named for. One outside ``workspace`` isn't looked at (a warning says so). A robot that
    loads is checked against what the scenario asks of it."""
    from vexsim.config.loader import validate_field, validate_robot

    rules = data.get("rules")
    if rules not in RULES:  # none, or misspelled: the scenario's to put right, not the robot's
        rules = None
    inside = None if workspace is None else workspace.resolve()
    found = _ScenarioFiles()
    issues = found.issues
    for key, validate in (("robot", validate_robot), ("field", validate_field)):
        written = data.get(key)
        if not isinstance(written, str):
            continue  # none, or not a path: the scenario's own check says so
        try:
            path = (folder / written).resolve()
        except (OSError, ValueError):  # a name no file can have
            path = None
        if path is not None and inside is not None and inside not in (path, *path.parents):
            message = f"{written} is outside the workspace: not checked here"
            issues.append(ConfigIssue("warning", key, message))
            continue
        if path is None or not path.is_file():
            message = f"{written} isn't there (paths are from the scenario's folder)"
            issues.append(ConfigIssue("error", key, message))
            continue
        if inside is not None:
            found.paths[key] = Path(os.path.relpath(path, inside)).as_posix()
        report = validate(path, rules=rules) if key == "robot" else validate(path)
        if errors := report.errors:
            where = f"{errors[0].location}: " if errors[0].location else ""
            more = f" (and {len(errors) - 1} more)" if len(errors) > 1 else ""
            message = f"{written} isn't a {key} config that loads: {where}{errors[0].message}"
            issues.append(ConfigIssue("error", key, message + more))
        else:
            setattr(found, key, report.config)
    if found.robot is not None:
        issues += _robot_problems(data, found.robot)
    return found


def _robot_problems(data: Mapping, robot: RobotConfig) -> list[ConfigIssue]:
    """What a scenario asks of its robot that the robot hasn't: a baseline localizer its
    sensors don't allow, a tracking wheel liftoff on a port with no rotation sensor (a trial
    fails on either), an IMU bias step on a port with no IMU (it changes nothing)."""
    from vexsim.algorithms.localization.baselines import baseline_localizers
    from vexsim.bench.scenario import CONTROLLER_KINDS, NATIVE_KINDS

    issues = []
    names = [loc.name for loc in baseline_localizers(robot)]
    localizers = data.get("localizers")
    # a benchmark builds its localizers only for a controller that isn't robot code (pros,
    # vexsim_motions: they localize themselves); none listed is the task's first built-in
    task = data.get("task")
    first = (
        CONTROLLER_KINDS.get(task.get("type"), ("",))[0]
        if isinstance(task, Mapping) and isinstance(task.get("type"), str)
        else ""
    )
    controllers = data.get("controllers") if isinstance(data.get("controllers"), list) else []
    kinds = [c.get("kind") or first if isinstance(c, Mapping) else first for c in controllers] or [
        first
    ]
    if all(kind in NATIVE_KINDS for kind in kinds):
        localizers = None
    for i, ref in enumerate(localizers if isinstance(localizers, list) else []):
        if isinstance(ref, str) and ref != "all" and ":" not in ref and ref not in names:
            has = f"its baselines: {', '.join(names)}" if names else "it has none"
            message = f"the robot has no {ref!r} localizer ({has})"
            issues.append(ConfigIssue("error", f"localizers[{i}]", message))
    ports = {kind: _ports(robot, kind) for kind in ("imu", "rotation")}
    disturbances = data.get("disturbances")
    for i, d in enumerate(disturbances if isinstance(disturbances, list) else []):
        port = d.get("port") if isinstance(d, Mapping) else None
        if (
            not isinstance(port, int)
            or isinstance(port, bool)
            or not isinstance(d.get("type"), str)
        ):
            continue  # every IMU, or the scenario's own check says what's wrong
        kind = {"tracking_wheel_liftoff": "rotation", "imu_bias_step": "imu"}.get(d["type"])
        if kind is None or port in ports[kind]:
            continue
        has = ", ".join(str(p) for p in ports[kind]) or "none"
        if kind == "rotation":
            message = f"port {port} isn't one of the robot's rotation sensors ({has})"
            issues.append(ConfigIssue("error", f"disturbances[{i}].port", message))
        else:
            message = f"the robot has no IMU on port {port}, so nothing changes (its IMUs: {has})"
            issues.append(ConfigIssue("warning", f"disturbances[{i}].port", message))
    return issues


def _blind_gps(scenario: Scenario, files: _ScenarioFiles) -> list[ConfigIssue]:
    """A warning, if a trial would read the robot's GPS where it can't work."""
    from vexsim.bench.scenario import LoadedScenario
    from vexsim.bench.trial import available_localizers, blind_gps

    if files.robot is None or (scenario.field and files.field is None):
        return []
    loaded, field_config = LoadedScenario(scenario, Path()), files.field or FieldConfig()
    localizers = available_localizers(loaded, files.robot)
    note = blind_gps(files.robot, field_config, localizers, loaded.controllers)
    return [ConfigIssue("warning", "field" if scenario.field else "robot", note)] if note else []


def _ports(robot: RobotConfig, kind: str) -> list[int]:
    return sorted(s.port for s in robot.sensors if s.type == kind)


_OVERRIDE_KEY = re.compile(r"^[a-z][a-z0-9_]*(\.[a-z0-9_]+)+$")  # as config.robot.OverrideKey


def _unknown_params(data: Mapping) -> list[ConfigIssue]:
    """``randomize.params`` keys that aren't numbers a robot's ``overrides`` can set: a trial
    with one fails."""
    from vexsim.physics.params import PARAM_GROUPS, choice_fields, scalar_fields

    randomize = data.get("randomize")
    params = randomize.get("params") if isinstance(randomize, Mapping) else None
    issues = []
    for key in params if isinstance(params, Mapping) else ():
        if not isinstance(key, str) or not _OVERRIDE_KEY.match(key):
            continue  # the scenario's own check says so
        group, _, name = key.rpartition(".")
        if group not in PARAM_GROUPS:
            message = f"there's no {group!r} to vary (groups: {', '.join(PARAM_GROUPS)})"
        elif name in choice_fields(group):
            words = ", ".join(choice_fields(group)[name])
            message = f"{key} is a word ({words}), not a number to vary"
        elif name not in scalar_fields(group):
            message = f"{group} has no {name!r} (it has {', '.join(scalar_fields(group))})"
        else:
            continue
        issues.append(ConfigIssue("error", f"randomize.params.{key}", message))
    return issues


def scenario_choices(files: _ScenarioFiles) -> dict[str, Any]:
    """What a scenario's forms offer (``ScenarioChoices``): each task type's built-in
    controller kinds (the first, its default), every number ``randomize.params`` can vary
    with the models' own value, its robot and field as workspace paths, and, when its robot
    loads, the robot's baseline localizers and its IMUs' and rotation sensors' ports."""
    from vexsim.algorithms.localization.baselines import baseline_localizers
    from vexsim.bench.scenario import CONTROLLER_KINDS

    robot = files.robot
    defaults = _model_defaults()
    return {
        "defaults": defaults["scenario"],
        "task_defaults": defaults["task"],
        "controller_kinds": {task: list(kinds) for task, kinds in CONTROLLER_KINDS.items()},
        "params": dict(override_values()),
        "robot_path": files.paths.get("robot"),
        "field_path": files.paths.get("field"),
        "robot": None
        if robot is None
        else {
            "localizers": [loc.name for loc in baseline_localizers(robot)],
            "imu_ports": _ports(robot, "imu"),
            "rotation_ports": _ports(robot, "rotation"),
        },
    }


@functools.cache
def _model_defaults() -> dict[str, Any]:
    """What a scenario's keys, and each task type's, are when left out: the models' own
    defaults that are a number, a word or true/false (not the task, nor what's made fresh)."""
    from typing import get_args

    from pydantic_core import PydanticUndefined

    from vexsim.bench.scenario import Scenario

    def plain(model) -> dict[str, Any]:
        found = {}
        for name, info in model.model_fields.items():
            value = info.default
            if value is PydanticUndefined or info.default_factory is not None:
                continue
            if isinstance(value, bool | int | float | str) and name != "type":
                found[name] = value
        return found

    tasks = get_args(Scenario.model_fields["task"].annotation)  # (each task type's model)
    return {
        "scenario": plain(Scenario),
        "task": {get_args(t.model_fields["type"].annotation)[0]: plain(t) for t in tasks},
    }


@functools.cache
def override_values() -> dict[str, float | None]:
    """Every number a robot's ``overrides`` can set, by its key, with the models' own value
    (None: one that isn't a finite number, such as no limit): the overrides' catalog's
    numbers (``physics.params.override_catalog``)."""
    from vexsim.physics.params import override_catalog

    return {
        p.key: None if p.default is None else float(p.default)
        for p in override_catalog()
        if not p.choices
    }


def _jsonable(value: Any, within: frozenset[int] = frozenset()) -> Any:
    """What YAML read, as JSON has it: a mapping's keys as text; a number that isn't finite,
    and anything that isn't text, a number, true, false or null (a date), as its text. A
    collection inside itself (an alias to an anchor around it) is null where it comes again."""
    if isinstance(value, Mapping | list | tuple):
        if id(value) in within:
            return None
        within = within | {id(value)}
    if isinstance(value, Mapping):
        return {str(k): _jsonable(v, within) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [_jsonable(v, within) for v in value]
    if value is None or isinstance(value, bool | int | str):
        return value
    if isinstance(value, float) and math.isfinite(value):
        return value
    return str(value)


def _tags() -> set[str]:
    """The words a scenario's task and disturbances are told apart by (their ``type``)."""
    from typing import get_args

    from vexsim.bench.scenario import Disturbance, Task

    members = [m for union in (Task, Disturbance) for m in get_args(get_args(union)[0])]
    return {get_args(m.model_fields["type"].annotation)[0] for m in members}


_TAGGED = re.compile(r"^(task|disturbances\[\d+\])\.(\w+)(?=\.|$)")


def _untagged(location: str) -> str:
    """A scenario's issue's place as the file has it: a task's or a disturbance's ``type``
    comes in the checker's path (task.move_to_point.x), not in the file (task.x)."""
    found = _TAGGED.match(location)
    if found is None or found.group(2) not in _tags():
        return location
    return found.group(1) + location[found.end() :]


def scenario_summary(s: Scenario) -> list[str]:
    """What a scenario runs, in a few lines (as the Bench page describes it)."""
    import html

    from vexsim.app.benchmarks import describe_randomized
    from vexsim.bench.report import describe_disturbance, describe_task
    from vexsim.bench.scenario import CONTROLLER_KINDS

    start = s.start
    lines = [
        s.name,
        f"task: {html.unescape(describe_task(s.task))}",
        f"robot: {s.robot}" + (f", on {s.field}" if s.field else ""),
        f"start: ({start.x:g}, {start.y:g}) facing {start.heading:g}°; "
        f"{s.time_limit_s:g} s a trial"
        + (f"; {s.noise} noise" if s.noise else "")
        + (f"; battery at {s.battery_soc:.0%}" if s.battery_soc != 1 else ""),
    ]
    lines += [f"disturbance: {html.unescape(describe_disturbance(d))}" for d in s.disturbances]
    lines += [f"each seed varies {what}" for what in describe_randomized(s.randomize)]
    if s.robot_seeds and s.run_seeds:
        lines.append(f"seeds: {len(s.robot_seeds)} robots, {len(s.run_seeds)} runs of each")
    if s.rules:
        lines.append(f"motor rules: {s.rules}")
    if s.assume.voltage_cap:
        lines.append(f"under each voltage cap: {', '.join(s.assume.voltage_cap)}")
    if s.observes_awp:
        lines.append("checks the perimeter 15 s in")
    lines.append(f"localizers: {', '.join(s.localizers)}")
    default = CONTROLLER_KINDS[s.task.type][0]
    controllers = s.controllers or ()
    named = [f"{c.name} ({c.kind or default})" for c in controllers] or [f"{default} (default)"]
    lines.append(f"controllers: {', '.join(named)}")
    return lines


TASK_STARTS: dict[str, tuple[str, list[str]]] = {
    # each task type: its task, as a scenario to start from has it, and its controllers
    "move_to_point": (
        "task: {type: move_to_point, x: 24, y: 24, forwards: true, tolerance_in: 1.5}",
        ["{name: move to point, kind: move_to_point}"],
    ),
    "move_to_pose": (
        "task: {type: move_to_pose, x: 24, y: 24, heading: 90, tolerance_in: 2, "
        "heading_tolerance_deg: 3}",
        ["{name: boomerang, kind: boomerang}"],
    ),
    "turn_to_heading": (
        "task: {type: turn_to_heading, heading: 90, heading_tolerance_deg: 2}",
        ["{name: turn PID, kind: turn_pid}"],
    ),
    "drive": (
        "task: {type: drive, distance_in: 36, tolerance_in: 1}",
        [
            "{name: trapezoid profile, kind: profiled_trapezoid}",
            "{name: S-curve profile, kind: profiled_scurve}",
        ],
    ),
    "follow": (
        "task:\n  type: follow\n  waypoints: [[0, 0], [24, 12], [48, 12]]\n  tolerance_in: 2",
        ["{name: pure pursuit, kind: pure_pursuit}", "{name: RAMSETE, kind: ramsete}"],
    ),
}

SCENARIO_START = """\
# A benchmark scenario: run it with `vexsim bench {file} --seeds 20`, or on the app's Bench
# page. Paths are from this file's folder; poses are inches and degrees counter-clockwise.
version: 1
name: {name}
description: ""
robot: {robot}
{field}start: {{x: 0, y: 0, heading: 0}}
noise: default                  # sensor preset, e.g. uncalibrated or calibrated
battery_soc: 1.0                # the battery's charge as a trial starts
time_limit_s: 6                 # a trial's
settle_window_s: 0.5            # how long it's watched after its controller finishes
# the task, one of:
#   move_to_point: x, y, forwards, tolerance_in
#   move_to_pose: x, y, heading, tolerance_in, heading_tolerance_deg
#   turn_to_heading: heading, heading_tolerance_deg
#   drive: distance_in, tolerance_in
#   follow: waypoints, tolerance_in (at the end)
{task}
# what goes wrong, at a time in the trial, as many as you like:
#   - {{type: push, at_s: 1.0, duration_s: 0.3, force_n: [0, 25]}}  another robot shoves it
#   - {{type: imu_bias_step, at_s: 1.0, deg_per_s: 0.5}}  every IMU's gyro bias jumps (or port's)
#   - {{type: tracking_wheel_liftoff, at_s: 1.0, duration_s: 0.2, port: 7}}  it stops counting
disturbances: []
randomize:                      # what each seed varies
  start_xy_in: 0.5              # where the robot really starts: standard deviations
  start_heading_deg: 1.0
  # battery_soc: [0.6, 1.0]     # the battery's charge: a range
  # params:                     # any override key of the robot: a range
  #   wheel.omni.lateral_mu: [0.15, 0.25]
localizers: [all]               # the robot's baselines by name ("tracking wheels + IMU"), or all
# the controllers to compare, each {{name, kind, options: {{...}}}}: a built-in kind of the
# task's (move_to_point: move_to_point; move_to_pose: boomerang; turn_to_heading: turn_pid;
# drive: profiled_trapezoid, profiled_scurve; follow: pure_pursuit, ramsete, vexsim_motions),
# file.py:factory, or {{kind: pros, project: ../my_project}}, whose code reads each option
# with task.option(name, fallback)
controllers:
{controllers}
"""


def scenario_text(name: str, robot: str, field: str | None, task: str, file: str) -> str:
    """A scenario to start from: ``task`` (a task type) for ``robot`` on ``field`` (paths
    from the scenario's folder), with its built-in controllers, and what a scenario can hold
    written beside it; ``file``: the scenario as `vexsim bench` takes it."""
    if task not in TASK_STARTS:
        raise PatchError(f"there's no task {task!r} (tasks: {', '.join(TASK_STARTS)})")
    written, controllers = TASK_STARTS[task]
    return SCENARIO_START.format(
        file=file,
        name=_scalar(name),
        robot=_scalar(robot),
        field=f"field: {_scalar(field)}\n" if field else "",
        task=written,
        controllers="\n".join(f"  - {c}" for c in controllers),
    )


def _scalar(value: str) -> str:
    """A string as YAML reads it back the same, on one line."""
    text = yaml.safe_dump(value, allow_unicode=True, width=1000)
    return text.removesuffix("\n...\n").rstrip("\n")


def new_scenario(
    path: Path, name: str, robot: Path, field: Path | None, task: str, shown: str = ""
) -> str:
    """Write a scenario to start from at ``path`` (never over a file; ``shown``: as the
    workspace names it): ``task`` for the robot config ``robot`` on ``field``, each named
    from the scenario's folder. Returns its text."""
    if path.suffix.lower() not in (".yaml", ".yml"):
        raise PatchError(f"{path.name} isn't a YAML file name (it should end in .yaml)")
    for config, wanted in ((robot, "robot"), (field, "field")):
        if config is None:
            continue
        try:
            found = kind_of(config.read_text(encoding="utf-8"))
        except (OSError, UnicodeDecodeError):
            raise PatchError(f"{config.name} isn't there") from None
        if found != wanted:
            raise PatchError(f"{config.name} isn't a {wanted} config")

    def beside(config: Path) -> str:  # from the scenario's folder, with /
        return Path(os.path.relpath(config.resolve(), path.parent.resolve())).as_posix()

    fielded = beside(field) if field else None
    text = scenario_text(name, beside(robot), fielded, task, shown or path.name)
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.open("x", encoding="utf-8", newline="\n") as file:
            file.write(text)
    except FileExistsError:
        raise PatchError(f"{path.name} is already there: pick another name") from None
    return text


# --- changing numbers in place ---------------------------------------------------------------


def format_number(value: float) -> str:
    """A number as a drag writes it: up to DECIMALS places, no trailing zeros."""
    if not math.isfinite(value):
        raise PatchError(f"{value} isn't a number a config can hold")
    text = f"{value:.{DECIMALS}f}".rstrip("0").rstrip(".")
    return "0" if text in ("", "-0") else text


def patch_text(text: str, edits: list[Edit]) -> str:
    """``text`` with each edit's number(s) rewritten where they are, or its key added to the
    mapping it belongs in (at the end, in the mapping's own style). Numbers that don't
    change keep their spelling. Raises PatchError when an edit can't be made in place."""
    try:
        root, shared = _compose(text)
    except yaml.YAMLError:
        raise PatchError("the YAML doesn't read: fix it in the text first") from None
    if root is None:
        raise PatchError("the file is empty")
    changes: list[tuple[int, int, str]] = []
    for edit in edits:
        found = _walk(root, parse_location(edit.location))
        if found.merged or any(id(node) in shared for node in found.chain):
            raise PatchError(
                f"{edit.location} comes from an anchor, an alias or a merge (<<): change it "
                "in the text, where it's written"
            )
        if found.missing:
            changes.append(_insertion(text, found, edit))
            continue
        node = found.chain[-1]
        values = edit.value if isinstance(edit.value, list) else [edit.value]
        targets = node.value if isinstance(edit.value, list) else [node]
        if isinstance(edit.value, list) != isinstance(node, SequenceNode) or len(targets) != len(
            values
        ):
            raise PatchError(f"{edit.location} isn't written as {_shape(edit.value)}")
        for target, value in zip(targets, values, strict=True):
            if not isinstance(target, ScalarNode) or target.style in ("|", ">"):
                raise PatchError(f"{edit.location} isn't written as plain numbers")
            if _same(target, value):
                continue
            changes.append((target.start_mark.index, target.end_mark.index, format_number(value)))
    changes.sort(key=lambda change: change[0], reverse=True)
    patched, limit = text, len(text)
    for start, end, new in changes:
        if end > limit:
            raise PatchError("two edits change the same text")
        patched = patched[:start] + new + patched[end:]
        limit = start
    return patched


def _shape(value: float | list[float]) -> str:
    return f"a list of {len(value)} numbers" if isinstance(value, list) else "one number"


def _same(node: ScalarNode, value: float) -> bool:
    """Whether a number already says ``value`` (one the editor read from it, unchanged)."""
    try:
        written = float(node.value)
    except ValueError:
        return False
    return abs(written - value) <= 1e-9 * max(1.0, abs(value))


def set_overrides(text: str, values: dict[str, float]) -> str:
    """A robot config's ``text`` with each of ``values`` under its ``overrides`` (a
    calibration's fitted parameters): changed where the key is written, added to the
    mapping where it isn't, and the mapping added at the end when there's none. Raises
    PatchError."""
    try:
        root, shared = _compose(text)
    except yaml.YAMLError:
        raise PatchError("the YAML doesn't read: fix it in the text first") from None
    if not isinstance(root, MappingNode):
        raise PatchError("a robot config is a mapping of keys")
    newline = "\r\n" if "\r\n" in text else "\n"
    lines = [f"  {name}: {format_override(value)}" for name, value in values.items()]
    node = next(
        (v for k, v in root.value if isinstance(k, ScalarNode) and k.value == "overrides"), None
    )
    if node is None:  # a new mapping, at the end
        end = len(text.rstrip("\r\n"))
        return text[:end] + newline + newline.join(["overrides:", *lines]) + newline
    if id(node) in shared:
        raise PatchError("overrides comes from an anchor or an alias: change it in the text")
    if isinstance(node, ScalarNode) and node.tag.endswith(":null"):  # `overrides:`, empty
        key = next(k for k, v in root.value if v is node)
        indent = " " * key.start_mark.column
        line_end = _line_end(text, key.end_mark.index)
        if text[key.end_mark.index : line_end].split("#")[0].strip(" :~") not in ("", "null"):
            raise PatchError("overrides isn't a mapping")
        written = "".join(newline + indent + line for line in lines)
        return text[: key.end_mark.index] + ":" + written + text[line_end:]
    if not isinstance(node, MappingNode):
        raise PatchError("overrides isn't a mapping")
    if node.flow_style and not node.value:  # `overrides: {}`
        pairs = ", ".join(line.strip() for line in lines)
        return text[: node.start_mark.index] + "{" + pairs + "}" + text[node.end_mark.index :]
    changes: list[tuple[int, int, str]] = []
    for name, value in values.items():
        present = next(
            (v for k, v in node.value if isinstance(k, ScalarNode) and k.value == name), None
        )
        if present is None:
            edit = Edit(f"overrides.{name}", value)
            changes.append(_insertion(text, _Found([root, node], [name]), edit, format_override))
        elif not isinstance(present, ScalarNode) or id(present) in shared:
            raise PatchError(f"overrides.{name} isn't written as a plain number")
        elif not _same(present, value):
            changes.append(
                (present.start_mark.index, present.end_mark.index, format_override(value))
            )
    # from the end back; added keys keep their order at the same place
    order = sorted(range(len(changes)), key=lambda i: (changes[i][0], i), reverse=True)
    for i in order:
        start, end, new = changes[i]
        text = text[:start] + new + text[end:]
    return text


def format_override(value: float) -> str:
    """A fitted value as ``vexsim calibrate`` prints it: six significant digits."""
    if not math.isfinite(value):
        raise PatchError(f"{value} isn't a number a config can hold")
    text = f"{value:g}"
    if "e" in text and "." not in text:  # YAML reads 1e-05 as text, 1.0e-05 as a number
        text = text.replace("e", ".0e")
    return text


def _insertion(
    text: str, found: _Found, edit: Edit, number: Callable[[float], str] | None = None
) -> tuple[int, int, str]:
    """Where and what to add for an edit whose key isn't in the file yet."""
    parent = found.chain[-1]
    if len(found.missing) != 1 or not isinstance(found.missing[0], str):
        raise PatchError(f"{edit.location} isn't in the file")
    if not isinstance(parent, MappingNode):
        raise PatchError(f"{edit.location} isn't in a mapping")
    key = found.missing[0]
    value = edit.value
    number = number or format_number
    written = (
        "[" + ", ".join(number(v) for v in value) + "]"
        if isinstance(value, list)
        else number(value)
    )
    if parent.flow_style:  # {a: 1, b: 2} -> {a: 1, b: 2, key: value}
        if parent.value:
            at = parent.value[-1][1].end_mark.index
            return at, at, f", {key}: {written}"
        close = text.rindex("}", parent.start_mark.index, parent.end_mark.index)
        return close, close, f"{key}: {written}"
    # a block mapping: a line of its own after its last line, indented as its keys are
    indent = " " * parent.value[0][0].start_mark.column
    newline = "\r\n" if "\r\n" in text else "\n"
    end = _text_end(parent)
    line_end = text.find("\n", end)
    if line_end < 0:
        line_end = len(text)
    elif line_end > 0 and text[line_end - 1] == "\r":
        line_end -= 1
    return line_end, line_end, f"{newline}{indent}{key}: {written}"


def _line_end(text: str, index: int) -> int:
    """Where the line with ``index`` on it ends (before its line break)."""
    end = text.find("\n", index)
    if end < 0:
        return len(text)
    return end - 1 if end > 0 and text[end - 1] == "\r" else end


def _text_end(node: Node) -> int:
    """Just past the last character a node's own text takes (a block collection's end mark
    is where the next token starts, which can be lines later; a block scalar's, ``>`` or
    ``|``, is past its line breaks)."""
    if isinstance(node, ScalarNode):
        return _scalar_end(node)
    if getattr(node, "flow_style", False) or not node.value:
        return node.end_mark.index
    last = node.value[-1]
    return _text_end(last[1] if isinstance(node, MappingNode) else last)


def _scalar_end(node: ScalarNode) -> int:
    """Where a scalar's text ends: a block scalar's at the end of its last line."""
    end = node.end_mark.index
    text = node.end_mark.buffer  # the document, when it was read from a string
    if node.style not in ("|", ">") or not isinstance(text, str):
        return end
    while end > node.start_mark.index and text[end - 1] in " \t\r\n":
        end -= 1
    while end < len(text) and text[end] not in "\r\n\0":  # its line's own end
        end += 1
    return end


# --- files -----------------------------------------------------------------------------------


@dataclass(frozen=True)
class ConfigText:
    text: str  # with "\n" line endings, as the editor holds it
    version: str  # of the bytes on disk, to notice changes made elsewhere
    crlf: bool  # the file's lines end in "\r\n"
    bom: bool  # it starts with a UTF-8 byte order mark


def version_of(raw: bytes) -> str:
    return hashlib.sha256(raw).hexdigest()[:16]


def read_config(path: Path) -> ConfigText:
    raw = path.read_bytes()
    bom = raw.startswith(codecs.BOM_UTF8)
    text = raw.decode("utf-8-sig" if bom else "utf-8")
    return ConfigText(text.replace("\r\n", "\n"), version_of(raw), "\r\n" in text, bom)


def write_config(path: Path, text: str, like: ConfigText | None) -> str:
    """Write the editor's text in the file's own line endings (and byte order mark); the
    new version."""
    text = text.replace("\r\n", "\n")
    if like is not None and like.crlf:
        text = text.replace("\n", "\r\n")
    raw = (codecs.BOM_UTF8 if like is not None and like.bom else b"") + text.encode("utf-8")
    temporary = path.with_name(f".{path.name}.vexsim-saving")
    temporary.write_bytes(raw)
    if path.exists():
        shutil.copymode(path, temporary)
    temporary.replace(path)
    return version_of(raw)


def config_json(config: RobotConfig | FieldConfig | None) -> dict[str, Any] | None:
    return None if config is None else config.model_dump(mode="json")
