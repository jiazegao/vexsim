"""Benchmark scenario files: what to drive, what goes wrong, what varies, what to compare.

Poses are inches and degrees counter-clockwise (field frame). Paths in the
file (robot, field, algorithm files) are relative to the scenario file.
"""

from __future__ import annotations

import math
import os
from collections.abc import Mapping
from pathlib import Path
from typing import Annotated, Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, PositiveFloat, StrictInt

from vexsim.config.issues import ValidationReport
from vexsim.config.loader import _validate
from vexsim.config.robot import NoisePreset, OverrideKey, Rules

Point = tuple[FiniteFloat, FiniteFloat]
NonNegative = Annotated[float, Field(ge=0, allow_inf_nan=False)]
Fraction = Annotated[float, Field(ge=0, le=1)]


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class StartPose(_Model):
    x: FiniteFloat = 0.0
    y: FiniteFloat = 0.0
    heading: FiniteFloat = 0.0


# --- tasks ------------------------------------------------------------------------------------


class MoveToPointTask(_Model):
    type: Literal["move_to_point"]
    x: FiniteFloat
    y: FiniteFloat
    forwards: bool = True
    tolerance_in: PositiveFloat = 1.5


class MoveToPoseTask(_Model):
    type: Literal["move_to_pose"]
    x: FiniteFloat
    y: FiniteFloat
    heading: FiniteFloat
    tolerance_in: PositiveFloat = 2.0
    heading_tolerance_deg: PositiveFloat = 3.0


class TurnTask(_Model):
    type: Literal["turn_to_heading"]
    heading: FiniteFloat
    heading_tolerance_deg: PositiveFloat = 2.0


class DriveTask(_Model):
    type: Literal["drive"]
    distance_in: FiniteFloat
    tolerance_in: PositiveFloat = 1.0


class FollowTask(_Model):
    type: Literal["follow"]
    waypoints: Annotated[tuple[Point, ...], Field(min_length=2)]
    tolerance_in: PositiveFloat = 2.0


Task = Annotated[
    MoveToPointTask | MoveToPoseTask | TurnTask | DriveTask | FollowTask,
    Field(discriminator="type"),
]

# Built-in controllers per task type; the first is the default.
CONTROLLER_KINDS = {
    "move_to_point": ("move_to_point",),
    "move_to_pose": ("boomerang",),
    "turn_to_heading": ("turn_pid",),
    "drive": ("profiled_trapezoid", "profiled_scurve"),
    "follow": ("pure_pursuit", "ramsete", "vexsim_motions"),
}
# Kinds that are robot code: a PROS project, built, that localizes itself. vexsim_motions is
# vexsim's own motions as an export runs them (bench/motions.py), its project vexsim's.
NATIVE_KINDS = ("pros", "vexsim_motions")


# --- disturbances -------------------------------------------------------------------------------


class PushDisturbance(_Model):
    """An external force on the robot (field frame, newtons), like another robot shoving it."""

    type: Literal["push"]
    at_s: NonNegative
    duration_s: PositiveFloat
    force_n: Point


class ImuBiasStep(_Model):
    """The IMU's gyro bias jumps (e.g. after an impact); calibration doesn't see it."""

    type: Literal["imu_bias_step"]
    at_s: NonNegative
    deg_per_s: FiniteFloat
    port: StrictInt | None = None  # default: every IMU


class TrackingWheelLiftoff(_Model):
    """A tracking wheel loses contact (e.g. over a field element) and stops counting."""

    type: Literal["tracking_wheel_liftoff"]
    at_s: NonNegative
    duration_s: PositiveFloat
    port: StrictInt


Disturbance = Annotated[
    PushDisturbance | ImuBiasStep | TrackingWheelLiftoff, Field(discriminator="type")
]


# --- randomization and algorithms -----------------------------------------------------------------


class Randomize(_Model):
    """Per-seed variation. Standard deviations for the start, uniform ranges otherwise."""

    element_offset_in: NonNegative | None = None  # radius, defaults to field's tolerance
    piece_offset_in: NonNegative | None = None
    field_size_in: PositiveFloat | tuple[PositiveFloat, PositiveFloat] | None = None
    field_xy_in: NonNegative = 0.0  # std. dev. per element, named parts move together
    fix_field_offsets: bool = False  # use the robot seed for placement too
    start_xy_in: NonNegative = 0.0  # true start differs from where odometry believes it is
    start_heading_deg: NonNegative = 0.0
    battery_soc: tuple[Fraction, Fraction] | None = None
    # a setting that's a whole number (motor.command_latency_ms) is drawn as one
    params: dict[OverrideKey, tuple[FiniteFloat, FiniteFloat]] = Field(default_factory=dict)

    def describe_placement(self, tolerance: float = 0.0) -> list[str]:
        values = []
        per = "robot" if self.fix_field_offsets else "run"
        if not self.field_xy_in:
            for name, radius in (
                ("element", self.element_offset_in),
                ("piece", self.piece_offset_in),
            ):
                radius = tolerance if radius is None else radius
                if radius:
                    values.append(f"{name} offsets up to {radius:g} in per {per}")
        size = self.field_size_in
        if isinstance(size, tuple):
            values.append(f"field side {size[0]:g} to {size[1]:g} in per {per}")
        elif size:
            values.append(f"field side {size:g} in")
        return values


class ControllerSpec(_Model):
    """A controller to compare: a built-in kind with options, ``file.py:factory``, or
    ``pros`` with a PROS project.

    A factory is called as ``factory(task, geometry, **options)`` and returns a
    controller with ``step(pose, frame, dt)`` and ``done()``. A PROS project's
    autonomous() reads the task with ``vexsim::benchmark_task()`` and does its own
    localization; ``options`` reach it as ``task.option(name, fallback)``.
    """

    name: str
    kind: str | None = None  # default: the task's first built-in kind
    project: str | None = None  # kind: pros; relative to the scenario file
    options: dict[str, Any] = Field(default_factory=dict)

    @property
    def native(self) -> bool:
        return self.kind in NATIVE_KINDS


class Assumptions(_Model):
    voltage_cap: tuple[Literal["none", "rated"], ...] = ()


class Scenario(_Model):
    version: Literal[1] = 1
    name: str
    description: str = ""
    robot: str
    rules: Rules | None = None
    field: str | None = None
    start: StartPose = StartPose()
    noise: NoisePreset | None = None
    battery_soc: Fraction = 1.0
    time_limit_s: PositiveFloat = 15.0
    check_awp: bool | None = None  # default on for trials with at least a 15 s budget
    settle_window_s: NonNegative = 0.5  # keep watching after the controller finishes
    task: Task
    disturbances: tuple[Disturbance, ...] = ()
    randomize: Randomize = Randomize()
    assume: Assumptions = Assumptions()
    robot_seeds: tuple[Annotated[StrictInt, Field(ge=0)], ...] | None = None
    run_seeds: tuple[Annotated[StrictInt, Field(ge=0)], ...] | None = None
    # Baseline names ("tracking wheels + IMU", ...), "all", or "file.py:factory" (factory(config)).
    localizers: tuple[str, ...] = ("all",)
    controllers: tuple[ControllerSpec, ...] = ()

    @property
    def observes_awp(self) -> bool:
        return self.time_limit_s >= 15 if self.check_awp is None else self.check_awp


SCENARIO_MODELS: tuple[type[BaseModel], ...] = (
    Scenario,
    Assumptions,
    StartPose,
    MoveToPointTask,
    MoveToPoseTask,
    TurnTask,
    DriveTask,
    FollowTask,
    PushDisturbance,
    ImuBiasStep,
    TrackingWheelLiftoff,
    Randomize,
    ControllerSpec,
)


class LoadedScenario:
    """A validated scenario plus the directory its relative paths resolve against."""

    def __init__(self, scenario: Scenario, base_dir: Path):
        self.scenario = scenario
        self.base_dir = base_dir

    def path(self, relative: str) -> Path:
        return (self.base_dir / relative).resolve()

    @property
    def controllers(self) -> tuple[ControllerSpec, ...]:
        kind = CONTROLLER_KINDS[self.scenario.task.type][0]
        base = self.scenario.controllers or (ControllerSpec(name=kind, kind=kind),)
        caps = self.scenario.assume.voltage_cap
        if not caps:
            return base
        return tuple(
            c.model_copy(update={"name": f"{c.name} [cap={cap}]"}) for cap in caps for c in base
        )

    def cap_for(self, controller: ControllerSpec) -> str | None:
        for cap in self.scenario.assume.voltage_cap:
            if controller.name.endswith(f" [cap={cap}]"):
                return cap
        return None


def validate_scenario(
    source: str | os.PathLike[str] | Mapping[str, Any],
) -> ValidationReport[Scenario]:
    report = _validate(source, Scenario, _check_scenario)
    return report


def load_scenario(path: str | os.PathLike[str]) -> LoadedScenario:
    scenario = validate_scenario(path).raise_for_errors()
    return LoadedScenario(scenario, Path(path).resolve().parent)


def _check_scenario(s: Scenario) -> list:
    from vexsim.config.issues import ConfigIssue
    from vexsim.physics.params import check_overrides, is_whole

    issues = []
    r = s.randomize
    if r.field_xy_in and (r.element_offset_in is not None or r.piece_offset_in is not None):
        issues.append(
            ConfigIssue(
                "error",
                "randomize.field_xy_in",
                "choose Gaussian placement or bounded offsets, not both",
            )
        )
    size = r.field_size_in
    if isinstance(size, tuple) and size[0] > size[1]:
        issues.append(ConfigIssue("error", "randomize.field_size_in", "range must be [low, high]"))
    if size is not None and not all(
        math.isfinite(v) for v in (size if isinstance(size, tuple) else [size])
    ):
        issues.append(ConfigIssue("error", "randomize.field_size_in", "size must be finite"))
    caps = s.assume.voltage_cap
    if len(set(caps)) != len(caps):
        issues.append(ConfigIssue("error", "assume.voltage_cap", "duplicate voltage cap"))
    if caps and any(
        k in s.randomize.params for k in ("motor.voltage_cap", "motor_5_5w.voltage_cap")
    ):
        issues.append(ConfigIssue("error", "assume.voltage_cap", "cannot also randomize the cap"))
    if s.robot_seeds is not None or s.run_seeds is not None:
        for key, values in (("robot_seeds", s.robot_seeds), ("run_seeds", s.run_seeds)):
            if not values or len(set(values)) != len(values):
                issues.append(
                    ConfigIssue("error", key, "provide both seed lists, nonempty and unique")
                )
    kinds = CONTROLLER_KINDS[s.task.type]
    names = set()
    for i, c in enumerate(s.controllers):
        if c.name in names:
            issues.append(
                ConfigIssue("error", f"controllers[{i}].name", f"duplicate name {c.name!r}")
            )
        names.add(c.name)
        kind = c.kind or kinds[0]
        if kind == "pros":
            if not c.project:
                issues.append(
                    ConfigIssue(
                        "error", f"controllers[{i}].project", "kind: pros needs a PROS project"
                    )
                )
            continue
        if c.project:
            issues.append(
                ConfigIssue("error", f"controllers[{i}].project", "only kind: pros takes a project")
            )
        if kind == "vexsim_motions" and kind in kinds:
            from vexsim.bench.motions import check_options

            cut = c.options.get("split")
            if isinstance(cut, int) and cut >= len(s.task.waypoints) - 1:
                issues.append(
                    ConfigIssue(
                        "error",
                        f"controllers[{i}].options.split",
                        "split must be an interior waypoint",
                    )
                )

            issues += [
                ConfigIssue("error", f"controllers[{i}].options", problem)
                for problem in check_options(c.options)
            ]
        elif kind in kinds:
            from vexsim.bench.trial import check_builtin_options

            issues += [
                ConfigIssue("error", f"controllers[{i}].options.{key}", problem)
                for key, problem in check_builtin_options(kind, c.options)
            ]
        if ":" not in kind and kind not in kinds:
            issues.append(
                ConfigIssue(
                    "error",
                    f"controllers[{i}].kind",
                    f"{kind!r} can't do a {s.task.type} task (built-ins: {', '.join(kinds)}; "
                    "or give file.py:factory, or pros with a project)",
                )
            )
    if s.randomize.battery_soc and s.randomize.battery_soc[0] > s.randomize.battery_soc[1]:
        issues.append(ConfigIssue("error", "randomize.battery_soc", "range must be [low, high]"))
    for key, (lo, hi) in s.randomize.params.items():
        where = f"randomize.params.{key}"
        if lo > hi:
            issues.append(ConfigIssue("error", where, "range must be [low, high]"))
        elif is_whole(key):  # (drawn as one: trial.py)
            first, last = math.ceil(lo), math.floor(hi)
            if first > last:
                said = f"it's a whole number, and there's none from {lo:g} to {hi:g}"
                issues.append(ConfigIssue("error", where, said))
            else:
                bad = [p for end in {first, last} for p in check_overrides({key: end})]
                issues += [ConfigIssue("error", where, message) for _, _, message in bad]
    return issues
