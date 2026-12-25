"""Model parameter groups and the robot config's dotted ``overrides``.

A key ``<group>.<name>`` replaces one scalar field of that group's spec
dataclass, e.g. ``motor.free_current_a: 0.2``, ``battery.internal_resistance_ohm: 0.15``,
``wheel.omni.lateral_mu: 0.08`` or ``field.wall_restitution: 0.1``, or one of its few
settings that are words, e.g. ``motor.zero_voltage: no_hold``. Sensor keys
(``sensor.imu.scale_error``) apply on top of each sensor's noise preset. ``motor`` and
``thermal`` are the 11W motor's; ``motor_5_5w`` and ``thermal_5_5w`` the 5.5W motor's,
but for what the firmware does (``FIRMWARE``), which goes for both unless ``motor_5_5w``
says otherwise.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from vexsim.devices.specs import SPEC_TYPES
from vexsim.physics.battery import BatterySpec
from vexsim.physics.chassis import ChassisSpec
from vexsim.physics.field import FieldSpec
from vexsim.physics.motor import Motor55Spec, MotorSpec
from vexsim.physics.thermal import Thermal55Spec, ThermalSpec
from vexsim.physics.wheel import MecanumWheelSpec, OmniWheelSpec, TractionWheelSpec, WheelSpec

PARAM_GROUPS: dict[str, type] = {
    "motor": MotorSpec,
    "thermal": ThermalSpec,
    "motor_5_5w": Motor55Spec,
    "thermal_5_5w": Thermal55Spec,
    "battery": BatterySpec,
    "chassis": ChassisSpec,
    "wheel.omni": OmniWheelSpec,
    "wheel.traction": TractionWheelSpec,
    "wheel.mecanum": MecanumWheelSpec,
    "field": FieldSpec,
    **{f"sensor.{kind}": cls for kind, cls in SPEC_TYPES.items()},
}

# The motor's settings that are its firmware's doing, not its own (what 0 V does, how late
# commands act, whether voltage commands are capped): the 11W motor's are the 5.5W motor's too
FIRMWARE = (*MotorSpec.choices, "command_latency_ms", "voltage_cap")


def scalar_fields(group: str) -> list[str]:
    return [
        f.name
        for f in dataclasses.fields(PARAM_GROUPS[group])
        if f.type in ("float", float, "float | None")
    ]


def choice_fields(group: str) -> dict[str, tuple[str, ...]]:
    """The group's settings that are one of a few words, and what each can be."""
    return dict(getattr(PARAM_GROUPS[group], "choices", {}))


def as_word(key: str, value: Any) -> Any:
    """An override's value as a file gives it, but for a setting that's ``on`` or ``off``
    (``sensor.rotation.liftoff_over_elements``), where YAML reads either word as true or false
    unless it's in quotes: the word."""
    group, _, name = key.rpartition(".")
    words = getattr(PARAM_GROUPS.get(group), "choices", {}).get(name, ())
    word = ("off", "on")[value] if isinstance(value, bool) else value
    return word if word in words else value


def is_whole(key: str) -> bool:
    """Whether the setting a dotted key names is a whole number (``motor.command_latency_ms``)."""
    group, _, name = key.rpartition(".")
    return name in getattr(PARAM_GROUPS.get(group), "whole", ())


@dataclass(frozen=True)
class OverrideParam:
    """One key ``overrides`` takes: its group and name, what it is when it isn't overridden
    (the spec's default: for a sensor, its ``default`` noise preset's; None for no limit), the
    words it can be (for a setting that's a word) and the spec's note on it."""

    group: str
    name: str
    default: float | str | None
    choices: tuple[str, ...] = ()
    about: str = ""

    @property
    def key(self) -> str:
        return f"{self.group}.{self.name}"


def _notes(cls: type) -> dict[str, str]:
    """What the spec's source says of each field (its own class's, or a base's): the comment
    on its line; or else the comment lines just above it; or else the nearest comment above
    that names it (one comment on a few fields, ``beam_rays`` in the beam's)."""
    import inspect
    import re

    notes: dict[str, str] = {}
    for spec in reversed(cls.__mro__):
        try:
            lines = inspect.getsource(spec).splitlines()
        except (OSError, TypeError):
            continue
        blocks: list[str] = []  # each comment so far, its lines joined
        above: list[str] = []  # the comment just above this line
        for line in lines:
            text = line.strip()
            if text.startswith("#"):
                above.append(text.lstrip("# ").strip())
                continue
            if above:
                blocks.append(" ".join(above))
            found = re.match(r"(\w+)\s*:\s*[\w.\[\], |]+=\s*[^#]*?(?:#\s*(.*))?$", text)
            if found:
                name, inline = found.group(1), found.group(2)
                naming = re.compile(rf"\b{re.escape(name)}\b", re.IGNORECASE)
                named = next((block for block in reversed(blocks) if naming.search(block)), "")
                notes[name] = (inline or " ".join(above) or named).strip()
            above = []
    return notes


def override_catalog() -> list[OverrideParam]:
    """Every key ``overrides`` takes, group by group: what the app's Overrides form offers."""
    found = []
    for group, cls in PARAM_GROUPS.items():
        defaults = cls()
        notes = _notes(cls)
        choices = choice_fields(group)
        for name in [*scalar_fields(group), *choices]:
            value = getattr(defaults, name)
            if value is None:  # initial_c: a motor starts at the room's temperature
                value = defaults.ambient_c
            elif isinstance(value, float) and not math.isfinite(value):
                value = None
            words, about = choices.get(name, ()), notes.get(name, "")
            if group == "motor_5_5w" and name in FIRMWARE:
                about = f"{about.rstrip('.')}. Unless it's set, motor.{name}'s"
            found.append(OverrideParam(group, name, value, words, about))
    return found


def config_assumptions(config: Any) -> dict[str, str]:
    """``assumptions`` for a robot config (a RobotConfig), as a run of it uses them."""
    sets = [*config.drivetrain.gearing.values(), *config.mechanisms.values()]
    cartridges = {s.motor_cartridge(port) for s in sets for port in s.motors}
    return assumptions(resolve_params(config.overrides), cartridges)


def assumptions(params: PhysicsParams, cartridges: Iterable[str] = ()) -> dict[str, str]:
    """Report motor assumptions and any selected timing or initial heat overrides."""
    said = {f"motor.{name}": getattr(params.motor, name) for name in choice_fields("motor")}
    has_small = "5.5w" in cartridges
    if has_small:
        for name in choice_fields("motor_5_5w"):
            value = getattr(params.motor_5_5w, name)
            if value != said[f"motor.{name}"]:
                said[f"motor_5_5w.{name}"] = value

    def cap(value):
        return {0: "none", 1: "rated"}.get(value, f"{value:g} × rated")

    said["motor.voltage_cap"] = cap(params.motor.voltage_cap)
    if has_small and params.motor_5_5w.voltage_cap != params.motor.voltage_cap:
        said["motor_5_5w.voltage_cap"] = cap(params.motor_5_5w.voltage_cap)
    if params.motor.command_latency_ms:
        said["motor.command_latency_ms"] = f"{params.motor.command_latency_ms:g}"
    if has_small and params.motor_5_5w.command_latency_ms != params.motor.command_latency_ms:
        said["motor_5_5w.command_latency_ms"] = f"{params.motor_5_5w.command_latency_ms:g}"
    if params.thermal.initial_c is not None:
        said["thermal.initial_c"] = f"{params.thermal.initial_c:g}"
    if has_small and params.thermal_5_5w.initial_c is not None:
        said["thermal_5_5w.initial_c"] = f"{params.thermal_5_5w.initial_c:g}"
    for kind, overrides in params.sensor_overrides.items():
        if overrides.get("phase") == "random":
            said[f"sensor.{kind}.phase"] = "random"
    return said


# Of what a run says of itself (``Simulation.assumptions``), what it was told: its sensors'
# preset, its motor rules, how hot its motors start. Nobody has to measure those
TOLD = ("sensor.preset", "rules", "thermal.initial_c", "thermal_5_5w.initial_c")


def told_and_assumed(said: Mapping[str, str]) -> tuple[str, str]:
    """What a run says of itself, in words, in two: what it was told (``TOLD``), and what it
    assumes that nobody has measured on a robot ("" where there's none)."""

    def words(told: bool) -> str:
        return ", ".join(f"{k}: {v}" for k, v in said.items() if (k in TOLD) == told)

    return words(True), words(False)


def _is_number(value: Any) -> bool:
    return isinstance(value, int | float) and not isinstance(value, bool) and math.isfinite(value)


def check_overrides(overrides: Mapping[str, Any]) -> list[tuple[str, str, str]]:
    """Return (severity, key, message) for every problem with the given overrides."""
    problems: list[tuple[str, str, str]] = []
    per_group: dict[str, dict[str, Any]] = {}
    for key, value in overrides.items():
        group, _, name = key.rpartition(".")
        if group in PARAM_GROUPS:
            known = scalar_fields(group)
            choices = choice_fields(group)
            if name in choices:
                if value in choices[name]:
                    per_group.setdefault(group, {})[name] = value
                else:
                    words = ", ".join(choices[name])
                    problems.append(("error", key, f"must be one of {words}, got {value!r}"))
            elif name not in known:
                names = ", ".join([*known, *choices])
                problems.append(("error", key, f"unknown {group} parameter; known: {names}"))
            elif not _is_number(value):
                problems.append(("error", key, f"must be a number, got {value!r}"))
            else:
                per_group.setdefault(group, {})[name] = value
        else:
            groups = ", ".join(PARAM_GROUPS)
            problems.append(("error", key, f"unknown parameter group (known: {groups})"))

    # Values can be valid one by one yet inconsistent together (e.g. free current above stall).
    for group, values in per_group.items():
        try:
            PARAM_GROUPS[group](**values)
        except ValueError as exc:
            problems.append(("error", f"{group}.*", str(exc)))
    return problems


@dataclass(frozen=True)
class PhysicsParams:
    motor: MotorSpec
    thermal: ThermalSpec
    motor_5_5w: Motor55Spec
    thermal_5_5w: Thermal55Spec
    battery: BatterySpec
    chassis: ChassisSpec
    omni_wheel: OmniWheelSpec
    traction_wheel: TractionWheelSpec
    mecanum_wheel: MecanumWheelSpec
    field: FieldSpec
    sensor_overrides: dict[str, dict[str, float | str]] = dataclasses.field(default_factory=dict)

    def value(self, key: str) -> float:
        """The value of a dotted parameter key, e.g. ``wheel.omni.lateral_mu``."""
        group, _, name = key.rpartition(".")
        if group not in _FIELD_FOR_GROUP:
            raise KeyError(key)
        spec = getattr(self, _FIELD_FOR_GROUP[group])
        value = getattr(spec, name)
        return float(spec.ambient_c if name == "initial_c" and value is None else value)

    def motor_spec(self, cartridge: str) -> MotorSpec:
        """The constants of a motor with this cartridge ("5.5w": the 5.5W motor's)."""
        return self.motor_5_5w if cartridge == "5.5w" else self.motor

    def thermal_spec(self, cartridge: str) -> ThermalSpec:
        return self.thermal_5_5w if cartridge == "5.5w" else self.thermal

    def wheel(self, wheel_type: str) -> WheelSpec:
        specs = {
            "omni": self.omni_wheel,
            "traction": self.traction_wheel,
            "mecanum": self.mecanum_wheel,
        }
        return specs[wheel_type]


_FIELD_FOR_GROUP = {
    "motor": "motor",
    "thermal": "thermal",
    "motor_5_5w": "motor_5_5w",
    "thermal_5_5w": "thermal_5_5w",
    "battery": "battery",
    "chassis": "chassis",
    "wheel.omni": "omni_wheel",
    "wheel.traction": "traction_wheel",
    "wheel.mecanum": "mecanum_wheel",
    "field": "field",
}


def resolve_params(overrides: Mapping[str, Any] | None = None) -> PhysicsParams:
    """Default specs with the matching overrides applied. Raises ValueError on bad overrides."""
    overrides = overrides or {}
    errors = [f"{key}: {msg}" for sev, key, msg in check_overrides(overrides) if sev == "error"]
    if errors:
        raise ValueError("invalid overrides: " + "; ".join(errors))
    values: dict[str, dict[str, Any]] = {group: {} for group in PARAM_GROUPS}
    for key, value in overrides.items():
        group, _, name = key.rpartition(".")
        if group in PARAM_GROUPS:
            values[group][name] = value if name in choice_fields(group) else float(value)
    for name in FIRMWARE:
        if name in values["motor"]:
            values["motor_5_5w"].setdefault(name, values["motor"][name])
    sensors = {
        group.removeprefix("sensor."): vals
        for group, vals in values.items()
        if group.startswith("sensor.") and vals
    }
    return PhysicsParams(
        **{
            _FIELD_FOR_GROUP[group]: PARAM_GROUPS[group](**values[group])
            for group in _FIELD_FOR_GROUP
        },
        sensor_overrides=sensors,
    )
