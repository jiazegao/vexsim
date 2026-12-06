"""The settings a robot program says it reads from its run.

Robot code takes a run's settings from its environment (``vexsim run --env NAME=value``, a
saved run's ``env``, a sweep's ``vary``): a gain to tune, the routine to run. Code that says
which it reads (``vexsim::setting`` in sim.hpp, ``bot.setting`` in a Python program), each with
the value its own code has for it, gets them offered: the app's run bar shows a program's
settings as a form, in place of typing ``NAME=value`` lines, and its Sweeps page offers them
to vary. vexsim keeps what a program said the last time it ran (``remember``, ``recall``).
"""

from __future__ import annotations

import json
import re
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

KINDS = ("number", "flag", "text", "choice")
NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
FIELD, ITEM = "\t", "\x1f"  # between a said setting's fields, and between its choices
MAX_SETTINGS = 500  # (a program that says more than this isn't listing its settings)


@dataclass(frozen=True)
class Setting:
    """One setting: the environment variable it is read from, and what the code says of it."""

    name: str
    kind: str  # one of KINDS
    value: str  # what the code has for it, as the variable would say it ("": nothing)
    label: str = ""  # what a form calls it ("": its name)
    group: str = ""  # the heading it goes under
    about: str = ""  # a line of what it does
    choices: tuple[str, ...] = ()  # the values it can take, if they are few

    def row(self) -> dict[str, Any]:
        return {**asdict(self), "choices": list(self.choices)}


def text_of(value: Any) -> tuple[str, str]:
    """A setting's kind and its value as its variable would say it, from the code's value."""
    if isinstance(value, bool):
        return "flag", "on" if value else "off"
    if isinstance(value, int | float):
        return "number", f"{value:.10g}"
    return "text", "" if value is None else str(value)


class Settings:
    """The settings a simulation's program has said it reads, in the order it said them."""

    def __init__(self) -> None:
        self._said: dict[str, Setting] = {}
        self.version = 0  # goes up whenever what it holds changes

    def say(self, setting: Setting) -> None:
        if not NAME.fullmatch(setting.name) or setting.kind not in KINDS:
            return
        if setting.name not in self._said and len(self._said) >= MAX_SETTINGS:
            return
        if self._said.get(setting.name) != setting:
            self._said[setting.name] = setting  # (said again: as it says now, in its place)
            self.version += 1

    def read(self, line: str) -> None:
        """One ``vexsim::setting``, as the robot host passes it on: the variable, its kind,
        the code's value, its label, group and what it does, tab-separated, then its choices
        (each ended by a unit separator). One that doesn't read is left out."""
        fields = line.split(FIELD)
        if len(fields) < 3:
            return
        name, kind, value, *rest = fields
        label, group, about, choices = (*rest, "", "", "", "")[:4]
        listed = tuple(c for c in choices.split(ITEM) if c)
        if listed and kind == "text":
            kind = "choice"
        self.say(Setting(name.strip(), kind, value, label, group, about, listed))

    @property
    def said(self) -> list[Setting]:
        return list(self._said.values())

    def rows(self) -> list[dict[str, Any]]:
        return [setting.row() for setting in self._said.values()]


# --- kept from a program's last run --------------------------------------------------------------


def _file(program: str | Path) -> Path:
    """Where a program's settings are kept: in vexsim's cache, by the program's path."""
    from vexsim.bridge.build import _digest, cache_root

    path = Path(program).resolve()
    return cache_root() / "settings" / f"{path.name}-{_digest(str(path))}.json"


def remember(program: str | Path, rows: list[dict[str, Any]]) -> None:
    """Keep what ``program`` (a PROS project's folder, or a Python program's file) said of
    its settings, for the next time something asks (``recall``). Failing to isn't an error."""
    try:
        path = _file(program)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(".tmp")
        temporary.write_text(json.dumps({"program": str(program), "settings": rows}), "utf-8")
        temporary.replace(path)
    except OSError:
        pass


def recall(program: str | Path) -> list[dict[str, Any]] | None:
    """What ``program`` said of its settings the last time it ran; None if it hasn't run (or
    never said)."""
    try:
        data = json.loads(_file(program).read_text("utf-8"))
        rows = data["settings"]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return rows if isinstance(rows, list) else None
