"""Robot and field configs, and benchmark scenarios, in their editors: opened, checked as typed,
patched, saved, made new."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import model_validator

from vexsim.bench.scenario import Scenario
from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.ui.protocol.base import ConfigKind, _Message


class TextSpan(_Message):
    """Where something is written in a config: 1-based lines and columns, the end just past
    its last character."""

    line: int
    column: int
    end_line: int
    end_column: int


class PlacedIssue(_Message):
    severity: Literal["error", "warning"]
    location: str  # dotted path, as in Issue
    message: str
    span: TextSpan | None  # None: about the whole document


class ScenarioRobotInfo(_Message):
    """A scenario's robot, as its forms offer it: the names of the baseline localizers its
    sensors allow, and its IMUs' and rotation sensors' ports."""

    localizers: list[str]
    imu_ports: list[int]
    rotation_ports: list[int]


class ScenarioChoices(_Message):
    """What a benchmark scenario's forms (its Design view) offer: each task type's built-in
    controller kinds (the first is its default), every number `randomize.params` can vary (a
    robot's override key) with the models' own value (None: not a finite number), the
    scenario's robot and field as workspace paths (None: none, or not a file in the workspace),
    and its robot, when that loads."""

    controller_kinds: dict[str, list[str]]
    params: dict[str, float | None]
    robot_path: str | None = None
    field_path: str | None = None
    robot: ScenarioRobotInfo | None = None
    # what a key left out is: the scenario's own numbers' defaults, and each task type's
    defaults: dict[str, float | int | str | bool] = {}
    task_defaults: dict[str, dict[str, float | int | str | bool]] = {}


class ConfigCheck(_Message):
    """A config's text, checked as `vexsim validate-config` would (a scenario as `vexsim bench`
    loads it): its issues where they're written, and when it parses, the config itself (`robot`,
    `field` or `scenario`), its summary, and where each part the editor's diagram draws is
    written (`sensors[1]`, `elements[3]`). A scenario's YAML, when it reads as a mapping (whether
    or not it's a scenario), comes `written` as it is (JSON's values), with what its forms
    offer."""

    issues: list[PlacedIssue]
    robot: RobotConfig | None = None
    field: FieldConfig | None = None
    scenario: Scenario | None = None
    summary: list[str] = []
    places: dict[str, TextSpan] = {}
    written: dict[str, Any] | None = None
    choices: ScenarioChoices | None = None


class ConfigFile(_Message):
    """A robot or field config, or a benchmark scenario, opened for editing. `version` is of
    the bytes on disk."""

    path: str
    kind: ConfigKind
    text: str
    version: str
    check: ConfigCheck


class ConfigCheckRequest(_Message):
    """Check a config's text as it's typed. `path`: the file's, in the workspace: a scenario's
    robot and field are looked for from its folder, as `vexsim bench` looks for them (none:
    they aren't)."""

    kind: ConfigKind
    text: str
    path: str | None = None


class ConfigEdit(_Message):
    """Write `value` where `location` is: one number, or a list of them (`pos_in`), as a drag
    on the diagram does. With an `op` (the Design view's forms and tools): `set` any value
    there (a word, a number, a list, a mapping; a missing key is added), `add` it to the end
    of the list there, `insert` it before the list item there (`elements[2]`), `move` the list
    item there to the index `value`, `remove` the item or key there, or `rename` the key there
    to `value`."""

    location: str
    value: Any = None
    op: Literal["set", "add", "insert", "move", "remove", "rename"] | None = None

    @model_validator(mode="after")
    def _numbers(self) -> ConfigEdit:
        if self.op is None:
            numbers = self.value if isinstance(self.value, list) else [self.value]
            if not numbers or not all(
                isinstance(v, int | float) and not isinstance(v, bool) for v in numbers
            ):
                raise ValueError("a drag writes a number, or a list of numbers")
        return self


class ConfigPatchRequest(_Message):
    """Make `edits` in a config's text. `path`: the file's, as for a check (a scenario's robot
    and field are looked for from its folder)."""

    kind: ConfigKind
    text: str
    edits: list[ConfigEdit]
    path: str | None = None


class ConfigPatched(_Message):
    """The text with the edits made in place (nothing else in it changed), checked."""

    text: str
    check: ConfigCheck


class ConfigSave(_Message):
    """Write a config. `version`: the one it was opened at; the save is refused (409) if
    the file has changed since. None overwrites whatever is there."""

    path: str
    text: str
    version: str | None = None


class ConfigSaved(_Message):
    version: str


class NewRobotRequest(_Message):
    """Make a robot config at `path` (in the workspace; never over a file): a rectangle to
    draw over on a `preset` drivetrain (tank4, tank6, xdrive, mecanum, hdrive), or a copy
    of the robot at `source`, named `name`."""

    path: str
    name: str
    preset: str = "tank4"
    source: str | None = None


class NewRobot(_Message):
    path: str  # in the workspace


class OverrideParam(_Message):
    """A key a robot config's ``overrides`` takes (``GET /api/overrides``): what it is when it
    isn't overridden (its spec's default; a sensor's, its default noise preset's; None: no
    limit), the words it can be for a setting that's one (``motor.zero_voltage``), and what the
    spec says of it."""

    key: str  # group.name, as overrides writes it: motor.free_current_a
    group: str
    name: str
    default: float | str | None
    choices: list[str] = []
    about: str = ""


class FieldExample(_Message):
    """One of vexsim's example fields a new field can start from (``GET /api/fields/examples``)."""

    file: str  # its file's name in examples/fields
    name: str
    detail: str  # its size and elements: "144 x 144 in, 9 elements"


class NewFieldRequest(_Message):
    """Make a field config at `path` (in the workspace; never over a file), named `name`: an
    empty field, its walls only (144 x 144 in), or a copy of the example field `example` (its
    file's name, as ``GET /api/fields/examples`` lists it). The answer is a WorkspaceFile."""

    path: str
    name: str
    example: str | None = None


class NewScenarioRequest(_Message):
    """Make a benchmark scenario at `path` (in the workspace; never over a file) to start
    from: a `task` of that type for the robot config `robot` on the field `field` (None: no
    field), with the task's built-in controllers, and what a scenario can hold written in it as
    comments. The answer is a WorkspaceFile."""

    path: str
    name: str
    robot: str
    field: str | None = None
    task: Literal["move_to_point", "move_to_pose", "turn_to_heading", "drive", "follow"]


class ConfigDriveRequest(_Message):
    """Put a drivetrain preset on a robot config's text: its wheels in the robot's box, its
    motors on free ports. The answer is a ConfigPatched."""

    text: str
    preset: str


class ConfigOverridesRequest(_Message):
    """Set ``overrides`` in a robot config's text (``POST /api/config/overrides``)."""

    text: str
    values: dict[str, float]
