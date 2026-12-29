"""What a scenario asks for that its robot or field hasn't: what would stop a trial (an error),
or change nothing (a warning), each at its place in the scenario's file.

``validate_scenario`` (bench/scenario.py) reads the scenario alone. These read its robot and its
field too. ``vexsim bench`` and the app's Bench page ask before the first trial
(``trial_problems``); the app's editors as the scenario is typed, when it may not load yet, so
those take its keys as they're written (vexsim/app/configs.py).
"""

from __future__ import annotations

import re
from collections.abc import Collection, Mapping

from vexsim.algorithms.localization.baselines import baseline_localizers
from vexsim.bench.placement import placement_problems, start_problems
from vexsim.bench.scenario import CONTROLLER_KINDS, NATIVE_KINDS, LoadedScenario
from vexsim.config.field import FieldConfig
from vexsim.config.issues import ConfigIssue
from vexsim.config.robot import RobotConfig

_OVERRIDE_KEY = re.compile(r"^[a-z][a-z0-9_]*(\.[a-z0-9_]+)+$")  # as config.robot.OverrideKey


def unknown_params(data: Mapping) -> list[ConfigIssue]:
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


def robot_code_alone(data: Mapping) -> bool:
    """Whether every controller is robot code (pros, vexsim_motions), which localizes itself: a
    benchmark builds its localizers only for the others."""
    task = data.get("task")
    first = (
        CONTROLLER_KINDS.get(task.get("type"), ("",))[0]
        if isinstance(task, Mapping) and isinstance(task.get("type"), str)
        else ""
    )
    controllers = data.get("controllers") if isinstance(data.get("controllers"), list) else []
    kinds = [c.get("kind") or first if isinstance(c, Mapping) else first for c in controllers]
    return all(kind in NATIVE_KINDS for kind in kinds or [first])  # (none: the first built-in)


def localizer_problems(data: Mapping, robot: RobotConfig) -> list[ConfigIssue]:
    """Baseline localizers the robot's sensors don't allow: a trial with one fails."""
    names = [loc.name for loc in baseline_localizers(robot)]
    localizers, issues = data.get("localizers"), []
    for i, ref in enumerate(localizers if isinstance(localizers, list) else []):
        if isinstance(ref, str) and ref != "all" and ":" not in ref and ref not in names:
            has = f"its baselines: {', '.join(names)}" if names else "it has none"
            message = f"the robot has no {ref!r} localizer ({has})"
            issues.append(ConfigIssue("error", f"localizers[{i}]", message))
    return issues


def disturbance_problems(data: Mapping, robot: RobotConfig) -> list[ConfigIssue]:
    """A tracking wheel liftoff on a port with no rotation sensor (a trial fails on it), an IMU
    bias step on a port with no IMU (it changes nothing)."""
    ports = {kind: _ports(robot, kind) for kind in ("imu", "rotation")}
    disturbances, issues = data.get("disturbances"), []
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


def _ports(robot: RobotConfig, kind: str) -> list[int]:
    return sorted(s.port for s in robot.sensors if s.type == kind)


def trial_problems(
    loaded: LoadedScenario,
    robot: RobotConfig,
    field: FieldConfig | None,
    localizers: Collection[str],
    controllers: Collection[str],
) -> list[ConfigIssue]:
    """All of it for a scenario that loads, with its robot and field (None: it names none), as it
    would run with these of its ``localizers`` and ``controllers``: what varies, how the field is
    laid out, a localizer that runs (with a controller that isn't robot code), the disturbances
    and the start."""
    s = loaded.scenario
    data = s.model_dump(mode="json")  # as its file has it: lists, not tuples
    asked = [c for c in loaded.controllers if c.name in controllers]
    issues = unknown_params(data) + placement_problems(field, s.randomize)
    if any(not c.native for c in asked):
        run = {f"localizers[{i}]" for i, ref in enumerate(s.localizers) if ref in localizers}
        issues += [i for i in localizer_problems(data, robot) if i.location in run]
    issues += disturbance_problems(data, robot)
    return issues + start_problems(robot, field, s.start)
