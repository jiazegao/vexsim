"""Changes to an FBLib routine's C++ that keep everything else as it was (as app/yamledit.py
does for a route's YAML).

A change addresses a routine's parts as the maker does a route's (app/cppread.py reads them):
``start``, ``start[0]``; ``steps[3]`` (``insert``, ``move``, ``remove``, ``add`` to
``steps``); ``steps[3].moveToPoint`` (its target, or ``[1]`` of it),
``steps[3].moveThrough[1]`` (a path's point: ``move`` too), ``steps[3].timeout``,
``steps[3].maxSpeed`` (a params struct's field), ``steps[3].async``, ``steps[3].side``,
``steps[3].args.inches`` (a call's argument), ``steps[3].wait`` (a pause's value, by its
step's kind), ``steps[3].code`` (the statement's text); and ``name``.

- Only the text a change is about changes: comments, indentation, line endings (CRLF kept)
  and the rest of the file stay as they were, byte for byte.
- A statement moves, or goes, with the comment lines just above it; a path's point moves with the
  comments about it (app/flowlist.py).
- Designated initializers are written in the order their struct declares its fields, as
  C++ requires; a field set to its default is taken out, and an empty ``{}`` with nothing
  written after it goes too.
- A number takes the style of the literal it replaces (``35.0f`` becomes ``40.0f``), and a
  new statement its neighbours' style and indentation.
- A change whose result doesn't read back as the routine it was meant to make is refused
  (``PatchError``), with why.

Routines themselves: ``new_routine`` adds one inside the namespace that holds the file's
other routines, with its registration (``FBLIB_AUTON``) where the project's FBLib has it;
``duplicate_routine`` and ``delete_routine`` copy and take one out.
"""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

from vexsim.app.configs import PatchError, parse_location
from vexsim.app.cppread import (
    Braced,
    CppRoutine,
    Piece,
    RoutineError,
    Statement,
    read_routine,
    theta_piece,
)
from vexsim.app.flowlist import CPP_COMMENT, move_item
from vexsim.app.routes import Code, is_number
from vexsim.bridge import fblib_api

Op = Literal["set", "add", "remove", "rename", "insert", "move"]
INDENT = "    "  # for a body with no statement to copy


@dataclass(frozen=True)
class Change:
    """As yamledit's: ``set`` a value at ``location``, ``add`` a step at the end of
    ``steps``, ``remove`` what's there, ``insert`` a step before ``steps[k]``, or ``move``
    ``steps[k]``, or a path's point, to the index ``value`` says."""

    op: Op
    location: str
    value: Any = None


def apply(
    text: str,
    changes: Sequence[Change],
    *,
    project: str | Path,
    routine: str,
    file: str | None = None,
) -> str:
    """``text`` (the file that defines ``routine``, or ``file``) with ``changes`` made in
    order, each on the text the ones before it left. Raises PatchError."""
    return applied(text, changes, project=project, routine=routine, file=file)[0]


def applied(
    text: str,
    changes: Sequence[Change],
    *,
    project: str | Path,
    routine: str,
    file: str | None = None,
) -> tuple[str, CppRoutine | None]:
    """``apply``'s text, and the routine as it was read back from it (None: no changes)."""
    name = routine
    read = None
    for change in changes:
        before = read or _read(project, name, text, file)
        text = _Edit(before).make(change)
        if change.location == "name" and change.op == "set":
            name = str(change.value)
        read = _read_back(project, name, text, file or before.file)
        _check(before, read, change)
    return text, read


def _read(project, name: str, text: str, file: str | None) -> CppRoutine:
    try:
        return read_routine(project, name, text, file=file)
    except RoutineError as exc:
        raise PatchError(str(exc)) from None


# --- the edits -------------------------------------------------------------------------------


class _Edit:
    def __init__(self, read: CppRoutine):
        self.read = read
        self.text = read.text
        self.newline = newline_of(read.text)
        self.style = _style(read)

    def replace(self, start: int, end: int, new: str) -> str:
        return self.text[:start] + new + self.text[end:]

    def make(self, change: Change) -> str:
        path = parse_location(change.location)
        if not path:
            raise PatchError("say where the change goes")
        head = path[0]
        if head == "name":
            if change.op != "set":
                raise PatchError("a routine's name can only be set")
            return self.rename(str(change.value))
        if head == "start":
            return self.start(change, path[1:])
        if head != "steps":
            raise PatchError(f"a routine has no {change.location}")
        steps = self.read.steps
        if len(path) == 1:
            if change.op != "add":
                raise PatchError("steps: add a step, or change one (steps[k])")
            return self.insert(len(steps), change.value)
        index = path[1]
        if not isinstance(index, int):
            raise PatchError(f"{change.location} isn't a step")
        if len(path) == 2:
            if change.op == "insert":
                if not 0 <= index <= len(steps):
                    raise PatchError(f"{change.location}: there are {len(steps)} steps")
                return self.insert(index, change.value)
            if not 0 <= index < len(steps):
                raise PatchError(f"{change.location} isn't in the routine")
            if change.op == "remove":
                return self.remove_statement(steps[index])
            if change.op == "move":
                return self.move(index, change.value, change.location)
            if change.op == "set":
                return self.replace_statement(steps[index], self.statement_text(change.value))
            raise PatchError(f"{change.op} doesn't apply to a step")
        if not 0 <= index < len(steps):
            raise PatchError(f"{change.location} isn't in the routine")
        statement = steps[index]
        key, rest = path[2], path[3:]
        if key == "code":
            if change.op != "set" or rest:
                raise PatchError("a step's code can only be set")
            return self.replace_statement(statement, str(change.value).strip())
        if statement.kind == "motion":
            return self.motion(statement, key, rest, change)
        if statement.kind == "call":
            return self.call(statement, key, rest, change)
        if statement.kind in _VALUED and key == statement.kind and not rest:
            if change.op != "set":
                raise PatchError(f"a {statement.kind} step's value can only be set")
            piece = statement.call.args[0]
            return self.replace(piece.start, piece.end, self.number(change.value, piece.text))
        raise PatchError(f"{change.location}: a {statement.kind} step has no {key}")

    # --- numbers and words ---

    def number(self, value: Any, like: str | None = None, integer: bool = False) -> str:
        """``value`` as C++, in the style of ``like`` (the literal it replaces), else the
        routine's."""
        if isinstance(value, Code):
            return str(value)
        if isinstance(value, bool):
            return "true" if value else "false"
        if isinstance(value, str):
            return value
        if not is_number(value) or not math.isfinite(value):
            raise PatchError(f"{value!r} isn't a number")
        if like is not None and not isinstance(like, Code):
            body = like.strip()
            if re.fullmatch(r"[-+]?\s*(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?[fFlLuU]*", body):
                suffix = re.search(r"[fFlLuU]*$", body).group(0)
                if "f" in suffix.lower():
                    return _decimal(value) + suffix
                if "." in body or "e" in body.lower():
                    return _decimal(value) + suffix
                return _plain(value) + suffix
        if integer:
            return _plain(value)
        return _decimal(value) + "f" if self.style == "f" else _plain(value)

    def enum(self, enum: str, value: str, like: str | None = None) -> str:
        """An FBLib enum's value: ``TurnDirection::CW``, written as ``like`` qualifies it."""
        values = self.read.api.enums.get(enum)
        word = _enum_word(value, values.values if values else ())
        if like and "::" in like:
            return like[: like.rindex("::") + 2] + word
        prefix = "" if self.read.uses_fblib else "FBLIB::"
        return f"{prefix}{enum}::{word}"

    # --- the start ---

    def start(self, change: Change, rest: list) -> str:
        read = self.read
        statement = read.start
        if statement is None and read.start_from is not None:
            raise PatchError(
                f"its start is set in {read.start_from}(), which it calls first: change it "
                "there (a setPose here would be overridden when that runs)"
            )
        if change.op == "remove" and not rest:
            if statement is None:
                raise PatchError("the routine has no start (a setPose of numbers) to remove")
            return self.remove_statement(statement)
        if change.op != "set":
            raise PatchError("the start can be set or removed")
        if statement is None:
            if rest:
                raise PatchError("the routine has no setPose of numbers: set the whole start")
            return self.insert(0, None, text=self.set_pose(change.value))
        pieces = self.start_pieces(statement)
        if rest:
            k = rest[0]
            if not isinstance(k, int) or not 0 <= k < 3:
                raise PatchError("the start is [x, y, theta]")
            return self.replace(
                pieces[k].start, pieces[k].end, self.number(change.value, pieces[k].text)
            )
        values = list(change.value or [])
        if len(values) != 3:
            raise PatchError("the start is [x, y, theta]")
        edits = [
            (p.start, p.end, self.number(v, p.text)) for p, v in zip(pieces, values, strict=True)
        ]
        return _edits(self.text, edits)

    def start_pieces(self, statement: Statement) -> list[Piece]:
        from vexsim.app.cppread import _pieces

        piece = statement.call.args[0]
        tokens = piece.tokens
        k = next(j for j, t in enumerate(tokens) if t.text == "{")
        parts = _pieces(tokens[k:], self.text)
        return [parts[0], parts[1], theta_piece(parts[2])]

    def set_pose(self, value) -> str:
        values = list(value or [])
        if len(values) != 3:
            raise PatchError("the start is [x, y, theta]")
        x, y, theta = (self.number(v) for v in values)
        prefix = "" if self.read.uses_fblib else "FBLIB::"
        return f"{self.read.chassis}.setPose({{{x}, {y}, {prefix}vexToStdRad({theta})}});"

    # --- statements ---

    def indent(self, statement: Statement | None) -> str:
        """A statement's indentation, or the body's for a new one."""
        text = self.text
        if statement is None:
            steps = [s for s in self.read.statements if s.kind != "directive"]
            statement = steps[-1] if steps else None
        if statement is not None:
            begin = text.rfind("\n", 0, statement.start) + 1
            before = text[begin : statement.start]
            if before.strip() == "":
                return before
        begin = text.rfind("\n", 0, self.read.body_open) + 1
        line = text[begin : self.read.body_open]
        return re.match(r"[ \t]*", line).group(0) + INDENT

    def alone(self, statement: Statement) -> bool:
        """Whether the statement (its comments above it too) has its lines to itself."""
        text = self.text
        begin = text.rfind("\n", 0, statement.start) + 1
        if text[begin : statement.start].strip():
            return False
        end = _line_end(text, statement.stop)
        return text[statement.stop : end].strip() == ""

    def block(self, statement: Statement) -> tuple[int, int]:
        """A statement's lines, the comment lines just above it with it, and its newline."""
        end = _line_end(self.text, statement.stop)
        if self.text.startswith(self.newline, end):
            end += len(self.newline)
        elif self.text.startswith("\n", end):
            end += 1
        return statement.lead, end

    def insert(self, index: int, value: Any, *, text: str | None = None) -> str:
        """A new statement, before the step at ``index`` (``len``: after the last)."""
        new = text if text is not None else self.statement_text(value)
        steps = self.read.steps
        if index < len(steps):
            statement = steps[index]
            if self.alone(statement):
                at = statement.lead
                return self.replace(at, at, self.indent(statement) + new + self.newline)
            return self.replace(statement.start, statement.start, new + " ")
        others = [s for s in self.read.statements if s.kind != "directive"]
        last = others[-1] if others else None
        if last is None:  # an empty body
            open_at, close_at = self.read.body_open, self.read.body_close
            inside = self.text[open_at + 1 : close_at]
            if "\n" in inside:
                at = _line_end(self.text, open_at) + len(self.newline)
                return self.replace(at, at, self.indent(None) + new + self.newline)
            closing = (
                self.indent(None)[: -len(INDENT)] if self.indent(None).endswith(INDENT) else ""
            )
            return self.replace(
                open_at + 1, close_at,
                self.newline + self.indent(None) + new + self.newline + closing,
            )  # fmt: skip
        end = _line_end(self.text, last.stop)
        if self.text[last.stop : end].strip() or end > self.read.body_close:
            return self.replace(last.stop, last.stop, " " + new)  # (the } is on its line)
        at = end + len(self.newline) if self.text.startswith(self.newline, end) else end + 1
        return self.replace(at, at, self.indent(last) + new + self.newline)

    def remove_statement(self, statement: Statement) -> str:
        if self.alone(statement):
            start, end = self.block(statement)
            return self.replace(start, end, "")
        end = statement.stop
        while end < len(self.text) and self.text[end] in " \t":
            end += 1
        return self.replace(statement.start, end, "")

    def replace_statement(self, statement: Statement, new: str) -> str:
        return self.replace(statement.start, statement.end, new)

    def move(self, index: int, to: Any, location: str) -> str:
        steps = self.read.steps
        count = len(steps)
        if isinstance(to, bool) or not isinstance(to, int) or not 0 <= to < count:
            raise PatchError(
                f"{location} can only move to a place among the steps (0 to {count - 1})"
            )
        if to == index:
            return self.text
        if not all(self.alone(s) for s in steps):
            raise PatchError(
                f"{location}: a step shares its line with another: move it in the text"
            )
        blocks = [self.block(s) for s in steps]
        moved = self.text[blocks[index][0] : blocks[index][1]]
        if not moved.endswith("\n"):
            moved += self.newline
        rest = self.text[: blocks[index][0]] + self.text[blocks[index][1] :]
        size = blocks[index][1] - blocks[index][0]
        if to < index:
            at = blocks[to][0]
        else:
            at = blocks[to][1] - size
        return rest[:at] + moved + rest[at:]

    # --- a new statement's text ---

    def statement_text(self, value: Any) -> str:
        """A step as a statement (a step as the maker has it: ``{moveToPoint: [24, 0],
        timeout: 1500, maxSpeed: 80}``, ``{wait: 100}``, ``{call: openClaw, args: {...}}``,
        ``{code: "..."}``, ``wait_until_done``)."""
        read = self.read
        if value == "wait_until_done":
            return f"{read.chassis}.waitUntilSettled();"
        if not isinstance(value, dict):
            raise PatchError("a step is a mapping, such as {wait: 100}")
        words = [k for k in _KINDS if k != "wait_until_turned" or read.api.wait_turned]
        kinds = [k for k in value if k in read.api.methods or k in words]
        if len(kinds) != 1:
            known = ", ".join([*read.api.methods, *words])
            raise PatchError(f"a step says what it does, one of: {known}")
        kind = kinds[0]
        if kind == "code":
            return str(value["code"]).strip()
        if kind == "wait":
            return f"{self.pause()}({self.number(value['wait'], integer=True)});"
        if kind == "wait_until":
            return f"{read.chassis}.waitUntilDist({self.number(value['wait_until'])});"
        if kind == "wait_until_turned":
            return f"{read.chassis}.waitUntilTurned({self.number(value['wait_until_turned'])});"
        if kind == "wait_until_done":
            return f"{read.chassis}.waitUntilSettled();"
        if kind == "call":
            return self.call_text(str(value["call"]), dict(value.get("args") or {}))
        return self.motion_text(kind, value)

    def pause(self) -> str:
        """How this file writes FBLib's pause: ``wait`` where that's FBLib's, else
        ``FBLIB::wait``; ``pros::delay`` for an FBLib that has none (a preview waits it out)."""
        read = self.read
        if not read.api.pause:
            return "pros::delay"
        found = read.function("wait", 1)
        if read.uses_fblib and found is not None and found.name == "FBLIB::wait":
            return "wait"
        return "FBLIB::wait"

    def motion_text(self, kind: str, value: dict) -> str:
        method = self.read.api.methods[kind]
        if method.code_only:
            raise PatchError(f"{kind} takes what only code can give it: write it as code")
        args = self.target_args(method, value.get(kind))
        side = method.side
        if side is not None:
            word = value.get("side", value.get("locked_side"))
            if word is None:
                raise PatchError(f"{kind} needs its side: left or right")
            args.append(self.enum(side.enum, str(word)))
        later = self.struct_args(method, value)
        timeout = value.get("timeout")
        if timeout is not None or later:
            param = method.param("timeout")  # (milliseconds: written whole)
            args.append(
                self.number(timeout, integer=True)
                if timeout is not None
                else (param.default or "0")
            )
        args += later
        return f"{self.read.chassis}.{kind}({', '.join(args)});"

    def target_args(self, method: fblib_api.Method, given: Any) -> list[str]:
        names = method.target_names
        if method.shape in ("path", "poses"):
            if isinstance(given, Code | str):
                return [str(given)]
            points = list(given or [])
            if not points:
                raise PatchError(f"{method.name} needs the points it goes through")
            return [
                "{"
                + ", ".join("{" + ", ".join(self.number(v) for v in p) + "}" for p in points)
                + "}"
            ]
        values = given if isinstance(given, list | tuple) else [given]
        if len(values) != len(names):
            raise PatchError(f"{method.name} takes {', '.join(names)}")
        return [self.number(v) for v in values]

    def struct_args(self, method: fblib_api.Method, value: dict) -> list[str]:
        """Its params structs' arguments and async: up to the last one that says something."""
        fields = self.read.api.method_fields(method.name)
        written = []
        for param in method.structs:
            inits = []
            struct = self.read.api.structs[param.struct]
            for f in struct.fields:
                key = next((k for k, (p, g) in fields.items() if p is param and g is f), f.name)
                if key not in value:
                    continue
                if _is_default(value[key], f):
                    continue
                inits.append(f".{f.name} = {self.field_value(f, value[key])}")
            written.append("{" + ", ".join(inits) + "}")
        if value.get("async"):
            written.append("true")
        while written and written[-1] == "{}":
            written.pop()
        return written

    def field_value(self, f: fblib_api.Field, value: Any, like: str | None = None) -> str:
        if isinstance(value, Code):
            return str(value)
        if f.kind == "enum":
            return self.enum(f.enum, str(value), like)
        if f.kind == "bool":
            if not isinstance(value, bool):
                raise PatchError(f"{f.name} is true or false")
            return "true" if value else "false"
        return self.number(value, like, integer=f.kind == "integer")

    def call_text(self, name: str, given: dict) -> str:
        function = self.read.function(name)
        if function is None:
            raise PatchError(f"this file can't call {name}(): no header it includes declares it")
        return f"{name}({', '.join(self.call_args(function, given))});"

    def call_args(self, function, given: dict, written: list[str] | None = None) -> list[str]:
        """A call's arguments up to the last one given (by parameter name); one skipped
        before it is its default, or what ``written`` had there."""
        names = function.param_names()
        unknown = [k for k in given if k not in names]
        if unknown:
            listed = ", ".join(names) or "none"
            raise PatchError(f"{function.name}() has no parameter {unknown[0]} (its: {listed})")
        last = max(
            [names.index(k) for k in given] + [len(written or []) - 1, function.required - 1]
        )
        args = []
        for k, (name, _type, kind, default, values, enum) in enumerate(function.params[: last + 1]):
            old = written[k] if written and k < len(written) else None
            if name in given:
                args.append(self.arg_value(given[name], kind, values, enum, old))
            elif old is not None:
                args.append(old)
            elif default is not None:
                args.append(default)
            else:
                raise PatchError(f"{function.name}() needs {name}")
        return args

    def arg_value(self, value, kind: str, values, enum: str | None, like: str | None) -> str:
        if isinstance(value, Code):
            return str(value)
        if kind == "enum" and enum:
            word = _enum_word(str(value), values)
            if like and "::" in like:
                return like[: like.rindex("::") + 2] + word
            scope = self.read.routine.scope
            parts = enum.split("::")
            while scope and len(parts) > 1 and parts[0] == scope[0]:
                parts, scope = parts[1:], scope[1:]
            return "::".join([*parts, word])
        if kind == "bool":
            return "true" if value else "false"
        return self.number(value, like, integer=kind == "integer")

    # --- a motion's parts ---

    def motion(self, statement: Statement, key: Any, rest: list, change: Change) -> str:
        read = self.read
        method = statement.method
        call = statement.call
        args = call.args
        op = change.op
        if key == method.name:  # its target
            return self.target(statement, rest, change)
        if key == "timeout":
            index = method.params.index(method.param("timeout"))
            if op == "remove":
                if index != len(args) - 1:
                    raise PatchError(
                        "a timeout with arguments after it stays: set it to 0 for none"
                    )
                return self.drop_args(call, index)
            if op != "set":
                raise PatchError("a timeout can be set or removed")
            if index < len(args):
                piece = args[index]
                return self.replace(piece.start, piece.end, self.number(change.value, piece.text))
            return self.append_args(call, [self.number(change.value, integer=True)])
        if key in ("side", "locked_side"):
            side = method.side
            if side is None or op != "set":
                raise PatchError(f"{method.name} has no side to set")
            piece = args[method.params.index(side)]
            return self.replace(
                piece.start, piece.end, self.enum(side.enum, str(change.value), piece.text)
            )
        if key == "async":
            return self.set_async(statement, change)
        fields = read.api.method_fields(method.name)
        if key not in fields:
            known = ", ".join(k for k, (_, f) in fields.items() if not f.hidden)
            raise PatchError(f"{method.name} has no {key} (its options: {known}, async)")
        param, f = fields[key]
        if op == "remove" or (op == "set" and _is_default(change.value, f)):
            return self.remove_field(statement, param, f)
        if op != "set":
            raise PatchError(f"{key} can be set or removed")
        return self.set_field(statement, param, f, change.value)

    def target(self, statement: Statement, rest: list, change: Change) -> str:
        method, call = statement.method, statement.call
        if change.op == "move" and method.shape in ("path", "poses") and len(rest) == 1:
            piece = call.args[method.params.index(method.param(method.target_names[0]))]
            return self.move_point(piece, rest[0], change.value, change.location)
        if change.op != "set":
            raise PatchError("a motion's target can only be set")
        if method.shape in ("path", "poses"):
            param = method.param(method.target_names[0])
            piece = call.args[method.params.index(param)]
            if not rest:
                points = change.value
                if isinstance(points, Code | str):
                    return self.replace(piece.start, piece.end, str(points))
                if not isinstance(points, list | tuple):
                    raise PatchError("its points are a list, such as {{24, 0}, {48, 24}}")
                there = [_inner_pieces(p, self.text) for p in _inner_pieces(piece, self.text) or []]
                if [len(p or []) for p in there] == [len(p) for p in points]:
                    pairs = zip(sum(there, []), [v for p in points for v in p], strict=True)
                    return _edits(  # (each number where it is: the comments between them stay)
                        self.text, [(p.start, p.end, self.number(v, p.text)) for p, v in pairs]
                    )
                like = _first_number(piece)
                text = "{" + ", ".join(
                    "{" + ", ".join(self.number(v, like) for v in point) + "}" for point in points
                ) + "}"  # fmt: skip
                return self.replace(piece.start, piece.end, text)
            inner = _inner_pieces(piece, self.text)
            if inner is None:
                raise PatchError("its points are written as code: set them all")
            k = rest[0]
            if not isinstance(k, int) or not 0 <= k < len(inner):
                raise PatchError(f"it goes through {len(inner)} points")
            numbers = _inner_pieces(inner[k], self.text)
            if numbers is None:
                raise PatchError("that point is written as code: set them all")
            if len(rest) == 1:
                values = list(change.value)
                edits = [
                    (p.start, p.end, self.number(v, p.text))
                    for p, v in zip(numbers, values, strict=False)
                ]
                return _edits(self.text, edits)
            j = rest[1]
            if j == 2 and len(numbers) == 2 and method.shape == "poses":  # (its theta, left out)
                last = numbers[1]
                return self.replace(last.end, last.end, f", {self.number(change.value, last.text)}")
            if not isinstance(j, int) or not 0 <= j < len(numbers):
                raise PatchError("a point is [x, y]")
            p = numbers[j]
            return self.replace(p.start, p.end, self.number(change.value, p.text))
        params = [p for p in method.target if p.kind in ("number", "integer")]
        pieces = [call.args[method.params.index(p)] for p in params]
        if rest:
            k = rest[0]
            if not isinstance(k, int) or not 0 <= k < len(pieces):
                raise PatchError(f"{method.name}'s target is {', '.join(p.name for p in params)}")
            p = pieces[k]
            return self.replace(p.start, p.end, self.number(change.value, p.text))
        values = change.value if isinstance(change.value, list | tuple) else [change.value]
        if len(values) != len(pieces):
            raise PatchError(f"{method.name}'s target is {', '.join(p.name for p in params)}")
        return _edits(
            self.text,
            [(p.start, p.end, self.number(v, p.text)) for p, v in zip(pieces, values, strict=True)],
        )

    def move_point(self, piece: Piece, index: Any, to: Any, location: str) -> str:
        """A path's point (or a pose) moved to another place in the path, the comments about it
        with it."""
        points = _inner_pieces(piece, self.text)
        if points is None:
            raise PatchError("its points are written as code: move them in the text")
        count = len(points)
        if not isinstance(index, int) or not 0 <= index < count:
            raise PatchError(f"it goes through {count} points")
        if isinstance(to, bool) or not isinstance(to, int) or not 0 <= to < count:
            raise PatchError(f"{location} can only move to a place in its path (0 to {count - 1})")
        if to == index:
            return self.text
        inside = (piece.start + 1, piece.end - 1)
        items = [(p.start, p.end) for p in points]
        try:
            return move_item(self.text, inside, items, index, to, CPP_COMMENT, self.newline)
        except ValueError as exc:
            raise PatchError(f"{location} can't be moved ({exc}): move it in the text") from None

    def set_field(self, statement: Statement, param, f, value) -> str:
        """``.field = value`` in its struct's braces, in the struct's order."""
        method, call = statement.method, statement.call
        index = method.params.index(param)
        written = statement.structs.get(param.name)
        if index < len(call.args) and written is None:
            raise PatchError(
                f"{param.name} is written as code ({call.args[index].text}): change it in the text"
            )
        if written is None:  # the struct isn't written yet: it and any before it
            new = []
            for k in range(len(call.args), index + 1):
                p = method.params[k]
                if p.name == "timeout":
                    new.append(p.default or "0")
                elif k == index:
                    new.append("{." + f.name + " = " + self.field_value(f, value) + "}")
                else:
                    new.append("{}")
            return self.append_args(call, new)
        current = next((i for i in written.fields if i.name == f.name), None)
        if current is not None:
            v = current.value
            return self.replace(v.start, v.end, self.field_value(f, value, v.text))
        order = [g.name for g in self.read.api.structs[param.struct].fields]
        new = f".{f.name} = {self.field_value(f, value, _like_in(written, f))}"
        position = order.index(f.name)
        before = [i for i in written.fields if i.name in order and order.index(i.name) < position]
        if before:
            at = before[-1].end
            return self.replace(at, at, ", " + new)
        if written.fields:
            at = written.fields[0].start
            return self.replace(at, at, new + ", ")
        return self.replace(written.open + 1, written.close, new)

    def remove_field(self, statement: Statement, param, f) -> str:
        written = statement.structs.get(param.name)
        current = (
            None if written is None else next((i for i in written.fields if i.name == f.name), None)
        )
        if current is None:
            return self.text  # (it has its default already)
        fields = written.fields
        k = fields.index(current)
        if len(fields) == 1:
            text = self.replace(written.open + 1, written.close, "")
        elif k + 1 < len(fields):
            text = self.replace(current.start, fields[k + 1].start, "")
        else:
            text = self.replace(fields[k - 1].end, current.end, "")
        return self.trim(text, statement.start)

    def set_async(self, statement: Statement, change: Change) -> str:
        method, call = statement.method, statement.call
        param = method.param("async")
        index = method.params.index(param)
        on = bool(change.value) if change.op == "set" else False
        if index < len(call.args):
            piece = call.args[index]
            if on:
                return self.replace(piece.start, piece.end, "true")
            return self.trim(self.drop_args(call, index), statement.start)
        if not on:
            return self.text
        new = []
        for k in range(len(call.args), index + 1):
            p = method.params[k]
            new.append(
                "true" if k == index else ("{}" if p.kind == "struct" else (p.default or "0"))
            )
        return self.append_args(call, new)

    def trim(self, text: str, start: int) -> str:
        """``text`` with the motion at ``start`` (the one just changed) without its trailing
        ``{}`` struct arguments, and a trailing ``false`` async: nothing after them says
        anything."""
        try:
            again = read_routine(
                self.read.project, self.read.routine.name, text, file=self.read.file
            )
        except RoutineError:
            return text
        statement = next((s for s in again.statements if s.start == start), None)
        if statement is None or statement.kind != "motion":
            return text
        call = statement.call
        drop = len(call.args)
        while drop > 0:
            param = statement.method.params[drop - 1]
            piece = call.args[drop - 1]
            if param.kind == "struct" and piece.text.replace(" ", "") == "{}":
                drop -= 1
            elif param.name == "async" and piece.text.strip() == "false":
                drop -= 1
            else:
                break
        if drop == len(call.args):
            return text
        edit = _Edit(again)
        return edit.drop_args(call, drop)

    def drop_args(self, call, index: int) -> str:
        """The call without its arguments from ``index`` on."""
        args = call.args
        if index >= len(args):
            return self.text
        if index == 0:
            return self.replace(call.open + 1, call.close, "")
        return self.replace(args[index - 1].end, args[-1].end, "")

    def append_args(self, call, new: list[str]) -> str:
        if not new:
            return self.text
        if call.args:
            at = call.args[-1].end
            return self.replace(at, at, ", " + ", ".join(new))
        return self.replace(call.open + 1, call.close, ", ".join(new))

    # --- a call's parts ---

    def call(self, statement: Statement, key: Any, rest: list, change: Change) -> str:
        call, function = statement.call, statement.function
        if key == "call":
            if change.op != "set" or rest:
                raise PatchError("a call's function can only be set")
            names = call.callee
            start = call.open - len(names)
            return (
                self.replace(start, call.open, str(change.value))
                if self.text[start : call.open] == names
                else self.text
            )
        if key != "args" or not rest:
            raise PatchError(f"a call has args (steps[k].args.NAME), not {key}")
        name = rest[0]
        names = function.param_names()
        if name not in names:
            raise PatchError(
                f"{function.name}() has no parameter {name} (its: {', '.join(names) or 'none'})"
            )
        index = names.index(name)
        if change.op == "remove":
            if index != len(call.args) - 1:
                raise PatchError(
                    f"only the last argument can be left out ({name} has more after it)"
                )
            if function.params[index][3] is None:
                raise PatchError(f"{function.name}() needs {name}: it has no default")
            return self.drop_args(call, index)
        if change.op != "set":
            raise PatchError(f"an argument can be set or removed, not {change.op}")
        _, _type, kind, _default, values, enum = function.params[index]
        if index < len(call.args):
            piece = call.args[index]
            return self.replace(
                piece.start, piece.end, self.arg_value(change.value, kind, values, enum, piece.text)
            )
        written = [p.text for p in call.args]
        args = self.call_args(function, {name: change.value}, written)
        return self.append_args(call, args[len(written) :])

    # --- the routine's name ---

    def rename(self, display: str) -> str:
        """A new display name: its registration's (``FBLIB_AUTON`` in this file), and the
        function's name with it, in the file's style; an unregistered routine's function
        name. A routine another file names or registers isn't renamed here."""
        from vexsim.bridge.routines import scan

        read = self.read
        display = display.strip()
        if not display:
            raise PatchError("a routine's name can't be empty")
        routine = read.routine
        registration = routine.registration
        if registration is not None and not (registration.own and registration.file == read.file):
            raise PatchError(
                f"{routine.display} is registered in {registration.file} (registerAuton), which "
                "the maker doesn't change: rename it there"
            )
        old = routine.base
        taken = _names_in(read.text) - {old}
        if registration is None and re.fullmatch(r"[A-Za-z_]\w*", display):
            new = display
        else:
            new = cpp_name(display, taken, _style_of_names(read))
        if new != old:
            _refuse_elsewhere(read, old)
        edits = []
        if registration is not None:
            pattern = re.compile(
                r'FBLIB_AUTON\s*\(\s*("(?:[^"\\]|\\.)*")\s*,\s*(?:\w+::)*'
                + re.escape(old)
                + r"\s*\)"
            )
            match = pattern.search(read.text)
            if match is None:
                raise PatchError(f"can't find {routine.display}'s FBLIB_AUTON line in {read.file}")
            edits.append((match.start(1), match.end(1), _quoted_body(display)))
        if new != old:  # the function's name wherever this file's code says it
            edits += [
                (t.start, t.end, new) for t in scan(read.text) if t.kind == "id" and t.text == old
            ]
        return _edits(self.text, edits)


_VALUED = ("wait", "wait_until", "wait_until_turned")  # the pauses with a value to change
_KINDS = (*_VALUED, "wait_until_done", "call", "code")


def _style(read: CppRoutine) -> str:
    """The routine's numbers' style: ``f`` where its floats say 35.0f, else plain."""
    floats = 0
    plain = 0
    for statement in read.statements:
        for t in statement.tokens:
            if t.kind != "num":
                continue
            if t.text[-1] in "fF":
                floats += 1
            elif "." in t.text:
                plain += 1
    if floats or plain:
        return "f" if floats >= plain else ""
    return "f" if re.search(r"\b\d+\.\d*f\b", read.text) else ""  # (the file's, for an empty one)


def _plain(value: float | int) -> str:
    if isinstance(value, float) and value.is_integer() and abs(value) < 1e15:
        return str(int(value))
    if isinstance(value, int):
        return str(value)
    return f"{value:.10g}"


def _decimal(value: float | int) -> str:
    text = _plain(value)
    return text if any(c in text for c in ".eE") else text + ".0"


def _enum_word(value: str, values) -> str:
    word = value.split("::")[-1]
    for candidate in values:
        if candidate == word:
            return candidate
    for candidate in values:
        if candidate.lower() == word.lower():
            return candidate
    raise PatchError(f"{value} isn't one of {', '.join(values)}")


def _is_default(value: Any, f: fblib_api.Field) -> bool:
    if isinstance(value, Code) or f.default is None:
        return False
    if f.kind == "enum":
        return str(value).split("::")[-1].lower() == str(f.default).lower()
    if f.kind == "bool":
        return isinstance(value, bool) and value == f.default
    return is_number(value) and math.isclose(float(value), float(f.default), abs_tol=1e-9)


def _edits(text: str, edits: list[tuple[int, int, str]]) -> str:
    for start, end, new in sorted(edits, reverse=True):
        text = text[:start] + new + text[end:]
    return text


def newline_of(text: str) -> str:
    """The line ending most of ``text``'s lines have: what's added to it gets the same."""
    windows = text.count("\r\n")
    return "\r\n" if windows > text.count("\n") - windows else "\n"


def _line_end(text: str, index: int) -> int:
    end = text.find("\n", index)
    end = len(text) if end < 0 else end
    return end - 1 if end > index and text[end - 1] == "\r" else end


def _first_number(piece: Piece) -> str | None:
    return next((t.text for t in piece.tokens if t.kind == "num"), None)


def _like_in(written: Braced, f) -> str | None:
    """A number already in these braces, for a new one's style."""
    for init in written.fields:
        number = next((t.text for t in init.value.tokens if t.kind == "num"), None)
        if number is not None and f.kind in ("number", "integer"):
            return number
    return None


def _inner_pieces(piece: Piece, text: str) -> list[Piece] | None:
    from vexsim.app.cppread import _matching, _pieces

    tokens = piece.tokens
    if not tokens or tokens[0].text != "{" or _matching(tokens, 0) != len(tokens) - 1:
        return None
    return _pieces(tokens, text)


def _quoted_body(text: str) -> str:
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


# --- reading the result back ------------------------------------------------------------------


def _read_back(project, name: str, text: str, file: str) -> CppRoutine:
    try:
        return read_routine(project, name, text, file=file)
    except RoutineError as exc:
        raise PatchError(f"after that change the routine doesn't read: {exc}") from None


def _check(before: CppRoutine, after: CppRoutine, change: Change) -> None:
    """Refuse a change whose result doesn't read back as the routine it was meant to make."""
    path = parse_location(change.location)
    count = len(before.route.steps)
    if path == ["steps"] or (len(path) == 2 and change.op == "insert"):
        if len(after.route.steps) != count + 1:
            raise PatchError("that step doesn't read back as one step: check its text")
        index = count if path == ["steps"] else path[1]
        if change.op in ("add", "insert") and isinstance(change.value, dict):
            wanted = next((k for k in change.value if k in after.api.methods or k in _KINDS), None)
            got = after.route.steps[index]
            if wanted and wanted != "code" and got.kind != wanted:
                raise PatchError(
                    f"that step reads back as {got.kind}, not {wanted}: is it something this "
                    "file can call?"
                )
        return
    if len(path) == 2 and change.op == "remove" and path[0] == "steps":
        if len(after.route.steps) != count - 1:
            raise PatchError("taking that step out took more than it")
        return
    if len(path) == 2 and change.op == "move":
        moved = before.route.steps[path[1]].text
        if after.route.steps[change.value].text != moved:
            raise PatchError("that step didn't move where it was meant to")
        return
    if len(path) == 4 and change.op == "move":  # (a path's point)
        step = before.route.steps[path[1]]
        width = 3 if step.motion.shape == "poses" else 2
        points = [step.target[k : k + width] for k in range(0, len(step.target), width)]
        points.insert(change.value, points.pop(path[3]))
        now = after.route.steps[path[1]].target if len(after.route.steps) == count else None
        if now != tuple(v for point in points for v in point):
            raise PatchError("that point didn't move where it was meant to")
        return
    if len(path) >= 2 and path[0] == "steps" and change.op in ("set", "remove"):
        if len(after.route.steps) != count:
            read_as = len(after.route.steps) - count + 1
            raise PatchError(
                f"after that change {change.location} reads as {read_as} statements, not one: "
                "write one statement (a block { ... } holds several)"
            )
    if len(path) >= 3 and path[0] == "steps" and change.op == "set":
        step = after.route.steps[path[1]] if path[1] < len(after.route.steps) else None
        key = path[2]
        if step is None:
            raise PatchError("after that change the step isn't there")
        if key == "code":
            return
        if key == step.kind and step.kind in _VALUED and _same(step.target[0], change.value):
            return
        if step.motion is not None:
            if key == step.kind:
                got = list(step.target)
                if len(path) > 3 and step.motion.shape not in ("path", "poses"):
                    if _same(got[path[3]], change.value):
                        return
                elif _close_target(got, change.value, path[3:], step.motion.shape):
                    return
            elif key == "timeout" and _same(step.timeout, change.value):
                return
            elif (
                key in ("side", "locked_side")
                and str(step.side).lower() == str(change.value).lower()
            ):
                return
            elif key == "async" and bool(step.option("async", False)) == bool(change.value):
                return
            elif step.motion.field(key) is not None:
                option = step.motion.field(key)
                got = step.option(key, option.default)
                if _same(got, change.value, enum=option.kind == "enum"):
                    return
        if (
            step.kind == "call"
            and key == "args"
            and _same(dict(step.args).get(path[3]), change.value)
        ):
            return
        if step.kind == "call" and key == "call":
            return
        raise PatchError(
            f"after that change {change.location} doesn't read back as {change.value!r}"
        )


def _same(got: Any, wanted: Any, enum: bool = False) -> bool:
    if isinstance(wanted, Code) or isinstance(got, Code):
        return str(got).replace(" ", "") == str(wanted).replace(" ", "")
    if is_number(got) and is_number(wanted):
        return math.isclose(float(got), float(wanted), rel_tol=1e-6, abs_tol=1e-6)
    if isinstance(got, str) and isinstance(wanted, str):
        return got.split("::")[-1].lower() == wanted.split("::")[-1].lower()
    return got == wanted


def _close_target(got: list, wanted: Any, rest: list, shape: str) -> bool:
    if shape in ("path", "poses"):
        if isinstance(wanted, Code | str):
            return True
        flat = got
        if not rest:
            values = [v for point in wanted for v in point]
            width = len(wanted[0]) if wanted else 2
            if width == 2 and shape == "poses":
                return True
            return len(values) == len(flat) and all(
                _same(a, b) for a, b in zip(flat, values, strict=True)
            )
        return True
    values = wanted if isinstance(wanted, list | tuple) else [wanted]
    return len(values) == len(got) and all(_same(a, b) for a, b in zip(got, values, strict=True))


# --- routines --------------------------------------------------------------------------------


_RESERVED = None


def cpp_name(display: str, taken: set[str], style: str = "camel") -> str:
    """A routine's C++ name from the name it's registered under: ``Left 2 pin`` is
    ``left2Pin`` (``left_2_pin`` in a file of snake_case names), made unique."""
    from vexsim.app.autons import _RESERVED as reserved

    words = re.findall(r"[A-Za-z0-9]+", display)
    if not words:
        words = ["routine"]
    if style == "snake":
        base = "_".join(w.lower() for w in words)
    else:
        base = words[0].lower() + "".join(w[:1].upper() + w[1:].lower() for w in words[1:])
    if base[0].isdigit():
        base = ("routine_" if style == "snake" else "routine") + base
    if base in reserved:
        base += "Routine" if style != "snake" else "_routine"
    name, count = base, 2
    while name in taken:
        name, count = f"{base}{count}", count + 1
    return name


def _names_in(text: str) -> set[str]:
    return set(re.findall(r"[A-Za-z_]\w*", text))


def _style_of_names(read: CppRoutine | None, names: list[str] | None = None) -> str:
    """snake (left_2_pin) or camel (left2Pin), as the file's routines are named."""
    names = names if names is not None else [read.routine.base] if read else []
    if any("_" in n.strip("_") and n == n.lower() for n in names):
        return "snake"
    return "camel"


def _refuse_elsewhere(read: CppRoutine, name: str) -> None:
    """A routine whose name another file of the project uses can't be renamed here."""
    project = read.project
    for top in ("src", "include"):
        folder = project / top
        for path in sorted(folder.rglob("*")) if folder.is_dir() else []:
            rel = path.relative_to(project).as_posix()
            if (
                rel == read.file
                or not path.is_file()
                or rel.startswith(("include/FBLib/", "src/FBLib/"))
            ):
                continue
            if path.suffix not in (".c", ".cpp", ".cc", ".cxx", ".h", ".hpp", ".hh", ".hxx"):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            if re.search(rf"\b{re.escape(name)}\b", text):
                raise PatchError(
                    f"{rel} names {name}(), and the maker changes only the routine's own file: "
                    "rename it there too, by hand"
                )


@dataclass(frozen=True)
class NewRoutine:
    """What ``new_routine`` made: the file's new text, the routine's C++ name, and a note
    (the project's FBLib can't register it, say)."""

    text: str
    name: str
    display: str
    note: str | None = None


def new_routine(
    project: str | Path,
    file: str,
    text: str | None,
    display: str,
    *,
    start: tuple[float, float, float] | None = None,
    body: list[str] | None = None,
    name: str | None = None,
) -> NewRoutine:
    """``file`` (its ``text``, None if it doesn't exist yet) with a new routine registered as
    ``display``: after the last routine of the namespace that holds the file's others, with
    its ``FBLIB_AUTON`` line where the project's FBLib has it. ``start``: LemLib's x, y and
    theta, its setPose; ``body``: its statements (without indentation)."""
    from vexsim.bridge.fbroutines import file_definitions, find_fblib_routines

    project = Path(project)
    api = fblib_api.read_api(project)
    if api.missing:
        raise PatchError(api.missing)
    newline = newline_of(text or "")
    created = text is None
    if created:
        text = _new_file(project)
    found = find_fblib_routines(project, {file: text})
    mine = [r for r in found.routines if r.file == file and r.registered]
    every = [d.name.split("::")[-1] for d in file_definitions(text, file)]
    style = _style_of_names(None, [r.base for r in mine])
    taken = _names_in(text) | {r.base for r in found.routines}
    cpp = name or cpp_name(display, taken, style)
    if cpp in every or cpp in {r.base for r in found.routines}:
        raise PatchError(f"{file} already has a function {cpp}()")
    if any(r.display == display for r in found.routines):
        raise PatchError(f"the project already has a routine named {display}")
    from vexsim.bridge.runner import find_chassis

    chassis = find_chassis(project, "fblib")
    if isinstance(chassis, str):
        raise PatchError(chassis)
    scope = mine[-1].scope if mine else []
    statements = list(body or [])
    lines_body = []
    if start is not None:
        uses = _file_uses_fblib(text, scope)
        spelled = _spelling_for(chassis.name, scope, text)
        style = _decimal if re.search(r"\b\d+\.\d*f\b", text) else _plain  # (the file's)
        x, y, theta = (style(round(v, 4)) + ("f" if style is _decimal else "") for v in start)
        prefix = "" if uses else "FBLIB::"
        statements.insert(0, f"{spelled}.setPose({{{x}, {y}, {prefix}vexToStdRad({theta})}});")
    indent = INDENT
    if mine:
        last = mine[-1]
        indent = _indent_of_body(text, last, file, project) or INDENT
    for statement in statements:
        lines_body += [indent + line if line.strip() else "" for line in statement.splitlines()]
    function_indent = indent[: -len(INDENT)] if indent.endswith(INDENT) and mine else ""
    block = [f"{function_indent}void {cpp}() {{", *lines_body, f"{function_indent}}}"]
    note = None
    if api.registration:
        block.append(f"{function_indent}FBLIB_AUTON({_quoted_body(display)}, {cpp});")
    else:
        note = (
            f"{project.name}'s FBLib can't register a routine from its own file (it has no "
            f"FBLIB_AUTON): register {cpp} with the selector yourself, as registerAuton("
            f"{_quoted_body(display)}, {cpp})"
        )
    at = _after_last_routine(text, file, mine, project)
    if at is None:  # (no routines yet: at the file's end)
        result = text.rstrip("\r\n") + newline + newline + newline.join(block) + newline
    else:
        result = text[:at] + newline + newline + newline.join(block) + text[at:]
    return NewRoutine(result, cpp, display, note)


def _new_file(project: Path) -> str:
    """A new auton file: what it includes, before its first routine."""
    from vexsim.bridge.runner import find_chassis

    lines = [
        "// Autonomous routines (vexsim's autonomous maker writes new ones here, each registered",
        "// with the selector by its FBLIB_AUTON line)",
    ]
    if (project / "include" / "main.h").is_file():
        lines.append('#include "main.h"')
    lines.append('#include "FBLib/FB_API.hpp"')
    chassis = find_chassis(project, "fblib")
    if not isinstance(chassis, str):
        if chassis.header:
            lines.append(f'#include "{chassis.file.removeprefix("include/")}"')
        else:
            *scope, base = chassis.name.split("::")
            declaration = f"extern FBLIB::Chassis {base};"
            for space in reversed(scope):
                declaration = f"namespace {space} {{ {declaration} }}"
            lines.append(declaration)
    lines += ["", "using namespace FBLIB;"]
    return "\n".join(lines) + "\n"


def _file_uses_fblib(text: str, scope: list[str]) -> bool:
    from vexsim.bridge.routines import _statements, _tokens

    for statement in _statements(_tokens(text)):
        words = [t.text for t in statement.tokens]
        if words[:3] == ["using", "namespace", "FBLIB"]:
            inner = [s for s in statement.scope if s]
            if inner == scope[: len(inner)]:
                return True
    return False


def _spelling_for(qualified: str, scope: list[str], text: str) -> str:
    from vexsim.app.cppread import _chassis_spelling
    from vexsim.bridge.routines import _tokens

    return _chassis_spelling(_tokens(text), qualified, scope)


def _indent_of_body(text: str, routine, file: str, project: Path) -> str | None:
    try:
        read = read_routine(project, routine.name, text, file=file)
    except RoutineError:
        return None
    for statement in read.statements:
        begin = text.rfind("\n", 0, statement.start) + 1
        before = text[begin : statement.start]
        if before.strip() == "":
            return before
    return None


def _after_last_routine(text: str, file: str, mine, project: Path) -> int | None:
    """Where a new routine goes: after the last registered routine of the file (and its
    FBLIB_AUTON line), at the end of its line."""
    if not mine:
        return _end_of_namespace_block(text)
    last = mine[-1]
    try:
        read = read_routine(project, last.name, text, file=file)
    except RoutineError:
        return None
    at = read.body_close + 1
    match = re.compile(r"[ \t]*(?:\r?\n)?[ \t]*FBLIB_AUTON\s*\([^;]*;").match(text, at)
    if match and last.base in match.group(0):
        at = match.end()
    return _line_end(text, at)


def _end_of_namespace_block(text: str) -> int | None:
    """No routines yet: before the closing brace of the file's last namespace, else at the
    file's end."""
    return None


def delete_routine(project: str | Path, text: str, name: str, file: str | None = None) -> str:
    """``text`` without the routine ``name`` (its comment lines above it too) and its
    FBLIB_AUTON line. One registered elsewhere (registerAuton) isn't the maker's to delete."""
    read = _read(project, name, text, file)
    routine = read.routine
    if routine.registration is not None and not routine.registration.own:
        raise PatchError(
            f"{routine.display} is registered in {routine.registration.file} (registerAuton), "
            "which the maker doesn't change: take it out there first"
        )
    begin, end = _function_span(read)
    result = text[:begin] + text[end:]
    pattern = re.compile(
        r'[ \t]*FBLIB_AUTON\s*\(\s*"(?:[^"\\]|\\.)*"\s*,\s*(?:\w+::)*'
        + re.escape(routine.base)
        + r"\s*\)\s*;[ \t]*\r?\n?"
    )
    return pattern.sub("", result, count=1)


def _function_span(read: CppRoutine) -> tuple[int, int]:
    """The routine's definition's lines, with the comment lines just above it and one blank
    line before them."""
    from vexsim.bridge.routines import scan

    text = read.text
    tokens = [t for t in scan(text) if t.end <= read.body_open]
    code = [t for t in tokens if t.kind not in ("comment", "pp")]
    k = len(code) - 1
    while k >= 0 and code[k].text not in (";", "}", "{"):
        k -= 1
    first = code[k + 1] if k + 1 < len(code) else code[-1]
    begin = text.rfind("\n", 0, first.start) + 1
    for c in reversed([t for t in tokens if t.kind == "comment" and t.end <= first.start]):
        line = text.rfind("\n", 0, c.start) + 1
        if (
            text[line : c.start].strip()
            or text[c.end : begin].strip(" \t\r\n")
            or text[c.end : begin].count("\n") > 1
        ):
            break
        begin = line
    blank = re.search(r"\n[ \t]*\r?\n$", text[:begin])  # the blank line above it goes too
    if blank:
        begin = blank.start() + 1
    end = _line_end(text, read.body_close + 1)
    end += 2 if text.startswith("\r\n", end) else 1 if text.startswith("\n", end) else 0
    return begin, end


def duplicate_routine(
    project: str | Path, text: str, name: str, display: str, file: str | None = None
) -> NewRoutine:
    """A copy of the routine ``name`` under a new display name, after it in the file."""
    import textwrap

    read = _read(project, name, text, file)
    if not read.statements:
        return new_routine(project, read.file, text, display)
    first, last = read.statements[0], read.statements[-1]
    begin = read.text.rfind("\n", 0, first.lead) + 1
    chunk = read.text[begin : last.stop].replace("\r\n", "\n")
    return new_routine(project, read.file, text, display, body=[textwrap.dedent(chunk)])


def mirror_routine(
    project: str | Path, text: str, name: str, axis: str, file: str | None = None
) -> tuple[NewRoutine, list[str]]:
    """A copy of the routine ``name`` after it, mirrored for the other side of the field
    (app/routes.py's ``mirror_changes``), registered as its name with "(mirrored)"; and what
    couldn't be mirrored."""
    from dataclasses import replace

    from vexsim.app.cppread import functions_of
    from vexsim.app.routes import mirror_changes
    from vexsim.bridge.fbroutines import find_fblib_routines

    read = _read(project, name, text, file)
    taken = {r.display for r in find_fblib_routines(project, {read.file: text}).routines}
    display, count = f"{read.routine.display} (mirrored)", 2
    while display in taken:
        display, count = f"{read.routine.display} (mirrored {count})", count + 1
    made = duplicate_routine(project, text, name, display, file=read.file)
    copy = read_routine(project, made.display, made.text, file=read.file)
    changes, notes = mirror_changes(copy.route, functions_of(copy), axis)
    if copy.start_from is not None:  # (the function it calls sets it, for the other side too)
        changes = [c for c in changes if c.location != "start"]
        why = f"its start is set in {copy.start_from}(), which isn't mirrored: change it there"
        notes.insert(0, why)
    changed = apply(made.text, changes, project=project, routine=made.display, file=read.file)
    return replace(made, text=changed), notes
