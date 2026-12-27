"""An FBLib routine read from its C++ into the route model the maker edits (app/routes.py).

In a PROS project that holds FBLib, a routine is C++ in the project's auton file, and that
is its only copy: the maker reads it into a ``Route`` (``read_routine``), edits the text in
place (app/cppedit.py), and the simulator compiles and runs it (bridge/runner.py).

A routine's ``Route`` has its registered display name (or its C++ name), its start from its
``setPose`` (``chassis.setPose({x, y, FBLIB::vexToStdRad(theta)})``, LemLib's x, y and
theta, before any step) or, without one, from that of a function it calls first that sets
it (the team's routines call a shared opening, ``leftGeneralStart()``, which does: the
routine's ``start_from``, a start it can't change), and a step for each other top-level
statement of its body:

- a motion: ``chassis.moveToPoint(35, 14, 2000, {.forwards = false})``, the project's
  ``FBLIB::Chassis`` as the file names it and one of its motions (bridge/fblib_api.py). The
  step's kind is FBLib's method name, its target the numbers before the timeout, and its
  options the params struct's fields by FBLib's names (``maxSpeed``), and ``async``;
- a pause (``wait``): ``pros::delay(ms)``, FBLib's ``wait(ms)``, which a preview skips, or a
  function whose ``// vexsim: pause(ms)`` comment says it's one; ``waitUntilDist(d)``
  (``wait_until``), ``waitUntilTurned(degrees)`` (``wait_until_turned``) and
  ``waitUntilSettled()`` (``wait_until_done``);
- a ``call`` of a function the file declares or includes (a file-local helper in an
  anonymous namespace too), its arguments by its parameters' names;
- ``code``: anything else (an ``if``, a loop, a declaration, a block), kept word for word.

An argument is a number (its literal's style kept by edits), ``true`` or ``false``, an enum's
value, or other code, kept as ``Code``: editable as text, but not draggable. Each statement
keeps where it is in the text, with the comment lines just above it, for edits.
"""

from __future__ import annotations

import re
from collections.abc import Iterator
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

from vexsim.app.routes import FBLIB, Code, Library, Motion, Option, Route, Step, Value
from vexsim.bridge import fblib_api
from vexsim.bridge.fbroutines import FbRoutine, find_fblib_routines
from vexsim.bridge.routines import _functions, _matching, _statements, _Token, _tokens, scan
from vexsim.config.issues import ConfigIssue

PAUSES = ("pros::delay", "pros::c::delay", "pros::Task::delay", "pros::c::task_delay")
_WAIT = "FBLIB::wait"


# --- FBLib's API as the route model's library ----------------------------------------------------


def library(api: fblib_api.Api) -> Library:
    """FBLib's API as the motion library a routine's steps are: each of its motions with its
    params structs' fields (and their defaults for that motion)."""
    motions = {}
    options: dict[str, Option] = {}
    for name, method in api.methods.items():
        if method.code_only:
            continue
        fields = []
        first = method.structs[0].name if method.structs else None
        for key, (param, f) in api.method_fields(name).items():
            option = Option(f.name, f.kind, f.default, second=param.name != first)
            fields.append((key, option))
            options.setdefault(key, option)
        motions[name] = Motion(
            name, method.target_names, tuple(k for k, _ in fields),
            swing=method.motion_kind == "swing",
            params=method.structs[0].struct if method.structs else "",
            fields=tuple(fields), turn=method.motion_kind == "turn",
            structs=tuple(
                (p.name, tuple(k for k, (q, _) in api.method_fields(name).items() if q is p))
                for p in method.structs
            ),
        )  # fmt: skip
    sides = api.enums.get("SwingSide")
    turns = api.enums.get("TurnDirection")
    return Library(
        FBLIB.key, FBLIB.title, motions, options,
        {v.lower(): v for v in (turns.values if turns else ())},
        {v.lower(): v for v in (sides.values if sides else ())},
        False,
    )  # fmt: skip


# --- where things are in the text ---------------------------------------------------------------


@dataclass
class Piece:
    """An argument (or an initializer's value), where it is."""

    start: int
    end: int
    tokens: list[_Token]
    text: str


@dataclass
class Initializer:
    """``.maxSpeed = 50`` in a params struct's braces."""

    name: str
    start: int
    end: int
    value: Piece


@dataclass
class Braced:
    """A params struct's argument written as designated initializers (``{}`` too)."""

    open: int
    close: int
    fields: list[Initializer]


@dataclass
class Call:
    """A statement that is one call: ``chassis.moveToPoint(...)``, ``robot::openClaw(...)``."""

    callee: str  # as written, spaces left out
    object: str | None  # a member call's object (chassis), as written
    method: str  # the function's own name
    open: int  # where its ( and ) are
    close: int
    args: list[Piece]


@dataclass(frozen=True)
class Function:
    """A function a routine's file declares, or a header it includes does."""

    name: str  # qualified (an anonymous namespace left out)
    file: str
    line: int
    params: tuple  # (name, type, kind, default, enum values, enum's qualified name) each
    pause: bool = False  # its // vexsim: pause(ms) comment says it's a pause
    hint: object = None  # functions.Hint, for the plan and mirroring

    def param_names(self) -> list[str]:
        return [p[0] for p in self.params]

    @property
    def required(self) -> int:
        return next((k for k, p in enumerate(self.params) if p[3] is not None), len(self.params))


@dataclass
class Statement:
    """A top-level statement of a routine's body, where it is, and what it is."""

    start: int  # its first character
    end: int  # just past its last (; or })
    line: int
    lead: int  # where its line starts, or the first comment line's just above it
    comments: list[_Token]  # the comment lines just above it
    trailing: _Token | None  # a comment after it, on its last line
    tokens: list[_Token]  # its code
    kind: str  # motion, start, a pause's (as its step's), call, code or directive
    call: Call | None = None
    method: fblib_api.Method | None = None  # a motion's
    function: Function | None = None  # a call's
    step: Step | None = None  # its step (none for the start or a directive)
    structs: dict[str, Braced] = field(default_factory=dict)  # a motion's, by parameter

    @property
    def stop(self) -> int:
        """Where it ends with its trailing comment."""
        return self.trailing.end if self.trailing is not None else self.end


@dataclass
class CppRoutine:
    """A routine read from its file: its ``route``, and where each part of it is."""

    project: Path
    file: str  # relative to the project, with /
    text: str
    routine: FbRoutine
    route: Route
    statements: list[Statement]  # every top-level statement, the start and directives too
    body_open: int  # where its body's { and } are
    body_close: int
    chassis: str  # the chassis as this file names it
    api: fblib_api.Api
    functions: list[Function]
    uses_fblib: bool  # FBLIB's names need no FBLIB:: where the routine is
    issues: list[ConfigIssue] = field(default_factory=list)
    # the function whose setPose starts it, as the routine calls it, where its own doesn't
    start_from: str | None = None

    @property
    def steps(self) -> list[Statement]:
        return [s for s in self.statements if s.step is not None]

    @property
    def start(self) -> Statement | None:
        return next((s for s in self.statements if s.kind == "start"), None)

    def function(self, name: str, args: int | None = None) -> Function | None:
        return resolve(self.functions, name, self.file, self.routine.scope, args)


class RoutineError(ValueError):
    """Why a routine can't be read."""


def read_routine(
    project: str | Path, name: str, text: str | None = None, *, file: str | None = None
) -> CppRoutine:
    """The routine ``name`` (its C++ name or display name) of ``project``, from its file, or
    from ``text`` as that file's (the editor's, not saved yet). ``file``: where it is, for a
    routine the project's list doesn't have yet (one just added in the editor)."""
    from vexsim.bridge.runner import find_chassis

    project = Path(project)
    found = find_fblib_routines(project, {file: text} if file and text is not None else None)
    routine = found.named(name)
    if routine is None and file is not None:
        routine = FbRoutine(name, name, file, 0, False, False)
    if routine is None:
        names = ", ".join(r.display for r in found.routines) or "none"
        raise RoutineError(f"{project.name} has no routine {name} (its routines: {names})")
    rel = file or routine.file
    if text is None:
        text = (project / rel).read_text(encoding="utf-8", errors="replace")
    api = fblib_api.read_api(project)
    if api.missing:
        raise RoutineError(api.missing)
    chassis = find_chassis(project, "fblib")
    if isinstance(chassis, str):
        raise RoutineError(chassis)
    every = scan(text)
    code = [t for t in every if t.kind not in ("comment", "pp")]
    body = _body(code, routine)
    if body is None:
        raise RoutineError(f"{rel} doesn't define {routine.name}()")
    open_index, close_index = body
    functions = visible_functions(project, rel, text)
    spelled = _chassis_spelling(code, chassis.name, routine.scope)
    read = CppRoutine(
        project, rel, text, routine, Route(routine.display, None), [],
        code[open_index].start, code[close_index].start, spelled, api, functions,
        _uses_fblib(code, routine.scope, code[open_index].start),
    )  # fmt: skip
    lib = library(api)
    read.route = Route(routine.display, None, library=FBLIB.key, lib=lib)
    read.statements = statements = _split(
        text, every, code[open_index].start, code[close_index].start
    )
    for statement in statements:
        _classify(statement, read, chassis.name, lib)
        if statement.step is not None:
            read.route.steps.append(statement.step)
    start = read.start
    if start is not None:
        read.route.start = _start_value(start, text)
    else:  # (set in a function it calls first, as the team's leftGeneralStart() sets it)
        from vexsim.bridge.routines import called_start, function_bodies

        bodies = function_bodies(text)
        called = called_start(bodies.get(routine.name, []), bodies, routine.scope)
        if called is not None:  # (where vexsim routines and a run start it too)
            read.start_from, read.route.start = called
    return read


def _body(code: list[_Token], routine: FbRoutine) -> tuple[int, int] | None:
    """Where ``routine``'s body's { and } are, among ``code``'s tokens."""
    index = {id(t): k for k, t in enumerate(code)}
    for statement in _statements(code):
        if statement.body is None:
            continue
        for fn in _functions(statement):
            if fn.name == routine.name and fn.params in ([], ["void"]):
                if not statement.body:  # an empty body: the { just after its last token
                    last = index[id(statement.tokens[-1])]
                    return last + 1, last + 2
                first = index[id(statement.body[0])]
                return first - 1, index[id(statement.body[-1])] + 1
    return None


# --- splitting a body into statements ----------------------------------------------------------


def _split(text: str, every: list[_Token], open_at: int, close_at: int) -> list[Statement]:
    """The top-level statements between a body's braces (offsets), each with its comments."""
    inside = [t for t in every if open_at < t.start < close_at]
    code = [t for t in inside if t.kind not in ("comment", "pp")]
    statements: list[Statement] = []
    k = 0
    while k < len(code):
        last = _end(code, k)
        statements.append(_statement(code[k : last + 1], "code"))
        k = last + 1
    for t in inside:  # a directive is a statement of its own, never a step
        if t.kind == "pp":
            statements.append(_statement([t], "directive"))
    statements.sort(key=lambda s: s.start)
    comments = [t for t in inside if t.kind == "comment"]
    line_starts = _line_starts(text)
    for n, statement in enumerate(statements):
        after = statements[n + 1].start if n + 1 < len(statements) else close_at
        last_line = statement.tokens[-1].line + statement.tokens[-1].text.count("\n")
        trailing = [c for c in comments if statement.end <= c.start < after and c.line == last_line]
        statement.trailing = trailing[0] if trailing else None
    for n, statement in enumerate(statements):
        before = statements[n - 1].stop if n else open_at + 1
        above = [c for c in comments if before <= c.start < statement.start]
        kept: list[_Token] = []
        line = statement.line
        for c in reversed(above):
            ends = c.line + c.text.count("\n")
            starts_line = text[line_starts[c.line - 1] : c.start].strip() == ""
            if ends != line - 1 or not starts_line:
                break
            kept.insert(0, c)
            line = c.line
        statement.comments = kept
        statement.lead = line_starts[(kept[0].line if kept else statement.line) - 1]
    return statements


def _statement(tokens: list[_Token], kind: str) -> Statement:
    return Statement(tokens[0].start, tokens[-1].end, tokens[0].line, 0, [], None, tokens, kind)


def _line_starts(text: str) -> list[int]:
    return [0, *(m.end() for m in re.finditer("\n", text))]


def _end(code: list[_Token], i: int) -> int:
    """The index of the last token of the statement that starts at ``code[i]``."""
    if i >= len(code):
        return len(code) - 1
    word = code[i].text
    if word == "{":
        return _matching(code, i)
    if word == "if":
        j = i + 1
        if j < len(code) and code[j].text == "constexpr":
            j += 1
        j = _end(code, _matching(code, j) + 1) if j < len(code) else j
        if j + 1 < len(code) and code[j + 1].text == "else":
            j = _end(code, j + 2)
        return j
    if word in ("for", "while", "switch") and i + 1 < len(code) and code[i + 1].text == "(":
        return _end(code, _matching(code, i + 1) + 1)
    if word == "do":
        j = _end(code, i + 1)
        if j + 2 < len(code) and code[j + 1].text == "while":
            j = _matching(code, j + 2)
            return j + 1 if j + 1 < len(code) and code[j + 1].text == ";" else j
        return j
    if word == "try" and i + 1 < len(code) and code[i + 1].text == "{":
        j = _matching(code, i + 1)
        while j + 2 < len(code) and code[j + 1].text == "catch":
            j = _matching(code, _matching(code, j + 2) + 1)
        return j
    depth = 0
    for j in range(i, len(code)):
        t = code[j]
        if t.kind != "punct":
            continue
        if t.text in ("(", "[", "{"):
            depth += 1
        elif t.text in (")", "]", "}"):
            depth -= 1
        elif t.text == ";" and depth <= 0:
            return j
    return len(code) - 1


# --- what each statement is ---------------------------------------------------------------------


def _call(statement: Statement, text: str) -> Call | None:
    """The statement as one call, if it is one: names, then (...), then ;."""
    tokens = statement.tokens
    if len(tokens) < 4 or tokens[-1].text != ";" or tokens[-2].text != ")":
        return None
    open_at = next((k for k, t in enumerate(tokens) if t.text == "("), None)
    if open_at is None or _matching(tokens, open_at) != len(tokens) - 2:
        return None
    names = tokens[:open_at]
    if not names or names[-1].kind != "id":
        return None
    if not all(t.kind == "id" or t.text in ("::", ".", "->") for t in names):
        return None
    words = [t.text for t in names]
    obj = None
    for separator in (".", "->"):
        if separator in words:
            at = len(words) - 1 - words[::-1].index(separator)
            obj = "".join(words[:at])
            break
    args = _pieces(tokens[open_at : len(tokens) - 1], text)
    return Call(
        "".join(words), obj, words[-1], tokens[open_at].start, tokens[-2].start, args
    )  # fmt: skip


def _pieces(group: list[_Token], text: str) -> list[Piece]:
    """The comma-separated pieces inside a bracketed group, where each is. (A list in braces
    may end in a comma, as one with a line to each of its items often does.)"""
    pieces: list[list[_Token]] = [[]]
    depth = 0
    for t in group[1:-1]:
        if t.kind == "punct" and t.text in ("(", "[", "{"):
            depth += 1
        elif t.kind == "punct" and t.text in (")", "]", "}"):
            depth -= 1
        if t.text == "," and depth == 0:
            pieces.append([])
        else:
            pieces[-1].append(t)
    if group[0].text == "{" and not pieces[-1]:
        pieces.pop()
    if pieces == [[]]:
        return []
    return [
        Piece(p[0].start, p[-1].end, p, text[p[0].start : p[-1].end]) if p else Piece(0, 0, [], "")
        for p in pieces
    ]


def braced(piece: Piece, text: str) -> Braced | None:
    """A struct argument written as designated initializers: ``{}``, ``{.a = 1, .b = 2}``."""
    tokens = piece.tokens
    if not tokens or tokens[0].text != "{" or _matching(tokens, 0) != len(tokens) - 1:
        return None
    fields = []
    for p in _pieces(tokens, text):
        words = [t.text for t in p.tokens]
        if len(words) < 4 or words[0] != "." or p.tokens[1].kind != "id" or words[2] != "=":
            return None
        value = p.tokens[3:]
        fields.append(
            Initializer(
                words[1], p.start, p.end,
                Piece(value[0].start, value[-1].end, value, text[value[0].start : value[-1].end]),
            )
        )  # fmt: skip
    return Braced(tokens[0].start, tokens[-1].start, fields)


def literal(piece: Piece, kind: str = "number", values: tuple[str, ...] = ()) -> Value:
    """An argument's value: a number, a bool, an enum's value's name, else ``Code``."""
    words = [t.text for t in piece.tokens]
    if words in (["true"], ["false"]):
        return words == ["true"]
    if words and all(t.kind == "num" or t.text in ("-", "+") for t in piece.tokens):
        if piece.tokens[-1].kind == "num" and sum(t.kind == "num" for t in piece.tokens) == 1:
            value = fblib_api.number_value("".join(words))
            if value is not None:
                return value
    if kind == "enum" and words and words[-1] in values:
        if all(t.kind == "id" or t.text == "::" for t in piece.tokens):
            return words[-1]
    return Code(piece.text)


def _classify(statement: Statement, read: CppRoutine, chassis: str, lib: Library) -> None:
    """What ``statement`` is, and its step."""
    text = read.text
    as_written = text[statement.start : statement.end]
    comment = _comment(statement.comments)
    if statement.kind == "directive":
        return
    statement.call = call = _call(statement, text)
    code_step = Step("code", library=FBLIB.key, text=as_written, comment=comment, lib=lib)
    statement.step = code_step
    if call is None:
        return
    if call.object is not None and _is_chassis(call.object, chassis):
        method = read.api.methods.get(call.method)
        if method is not None and not method.code_only:
            step = _motion(statement, call, method, read, lib)
            if step is not None:
                statement.kind, statement.method = "motion", method
                statement.step = _with(step, as_written, comment)
            return
        if call.method == "setPose":  # the start: the first one of numbers, before any motion
            earlier = [s for s in read.statements if s.start < statement.start]
            if (
                read.start is None
                and not any(s.kind == "motion" for s in earlier)
                and _start_value(statement, text) is not None
            ):
                statement.kind, statement.step = "start", None
            return
        far = {"waitUntilDist": "wait_until"}
        if read.api.wait_turned:
            far["waitUntilTurned"] = "wait_until_turned"
        if call.method in far and len(call.args) == 1:
            statement.kind = far[call.method]
            statement.step = Step(
                statement.kind, (literal(call.args[0]),), library=FBLIB.key, text=as_written,
                comment=comment, lib=lib,
            )  # fmt: skip
        elif call.method == "waitUntilSettled" and not call.args:
            statement.kind = "wait_until_done"
            statement.step = Step(
                "wait_until_done", library=FBLIB.key, text=as_written, comment=comment, lib=lib
            )
        return
    if call.object is not None:
        return
    function = read.function(call.callee, len(call.args))
    pause = call.callee in PAUSES or (
        function is not None and (function.pause or function.name == _WAIT)
    )
    if pause and len(call.args) == 1:
        statement.kind, statement.function = "wait", function
        statement.step = Step(
            "wait", (literal(call.args[0]),), library=FBLIB.key, text=as_written, comment=comment,
            lib=lib,
        )  # fmt: skip
        return
    if (
        function is None
        or len(call.args) > len(function.params)
        or len(call.args) < function.required
    ):
        return
    args = []
    for piece, (name, _type, kind, _default, values, _enum) in zip(
        call.args, function.params, strict=False
    ):
        args.append((name, literal(piece, kind, values)))
    statement.kind, statement.function = "call", function
    statement.step = Step(
        "call", function=call.callee, args=tuple(args), library=FBLIB.key, text=as_written,
        comment=comment, lib=lib,
    )  # fmt: skip


def _with(step: Step, text: str, comment: str | None) -> Step:
    from dataclasses import replace

    return replace(step, text=text, comment=comment)


def _comment(comments: list[_Token]) -> str | None:
    if not comments:
        return None
    lines = []
    for c in comments:
        body = c.text[2:] if c.text.startswith("//") else c.text[2:-2]
        lines += [line.strip().lstrip("*").strip() for line in body.splitlines()]
    return "\n".join(lines).strip() or None


def _motion(
    statement: Statement, call: Call, method: fblib_api.Method, read: CppRoutine, lib: Library
) -> Step | None:
    """A motion's step, or None if its arguments don't fit its parameters."""
    text = read.text
    params = method.params
    if len(call.args) > len(params):
        return None
    required = next((k for k, p in enumerate(params) if p.default is not None), len(params))
    if len(call.args) < required:
        return None
    target: list[Value] = []
    timeout: Value | None = None
    side = None
    options: list[tuple[str, Value]] = []
    fields = read.api.method_fields(method.name)
    keys = {(param.name, f.name): key for key, (param, f) in fields.items()}
    for piece, param in zip(call.args, params, strict=False):
        if param.name == "timeout":
            timeout = literal(piece)
        elif param.kind == "poses":
            target += _poses(piece, text, 3 if param.name == "path" else 2)
        elif param.kind == "enum" and param in method.target:
            value = literal(piece, "enum", read.api.enums[param.enum].values)
            side = value.lower() if not isinstance(value, Code) else value
        elif param.kind in ("number", "integer"):
            target.append(literal(piece))
        elif param.kind == "struct":
            written = braced(piece, text)
            if written is None:
                options.append((param.name, Code(piece.text)))
                continue
            statement.structs[param.name] = written
            struct = read.api.structs[param.struct]
            for init in written.fields:
                f = struct.named(init.name)
                kind = f.kind if f is not None else "code"
                values = read.api.enums[f.enum].values if f is not None and f.enum else ()
                key = keys.get((param.name, init.name), init.name)
                options.append((key, literal(init.value, kind, values)))
        elif param.kind == "bool" and param.name == "async":
            options.append(("async", literal(piece, "bool")))
        else:
            options.append((param.name, Code(piece.text)))
    return Step(
        method.name, tuple(target), timeout, side, tuple(options), library=FBLIB.key, lib=lib
    )  # fmt: skip


def _poses(piece: Piece, text: str, width: int) -> list[Value]:
    """``{{40, 29}, {38, 38}}`` as numbers one after another, or the whole as ``Code``."""
    tokens = piece.tokens
    if not tokens or tokens[0].text != "{" or _matching(tokens, 0) != len(tokens) - 1:
        return [Code(piece.text)]
    numbers: list[Value] = []
    for p in _pieces(tokens, text):
        inner = p.tokens
        if not inner or inner[0].text != "{" or _matching(inner, 0) != len(inner) - 1:
            return [Code(piece.text)]
        values = [literal(q) for q in _pieces(inner, text)]
        if len(values) not in (2, width) or any(isinstance(v, Code | bool) for v in values):
            return [Code(piece.text)]
        numbers += [*values, 0.0][:width]  # (a pose without its theta: 0, as FBLib's Pose has it)
    return numbers


def _start_value(statement: Statement, text: str) -> tuple[float, float, float] | None:
    """LemLib's x, y, theta from ``chassis.setPose({x, y, FBLIB::vexToStdRad(theta)})``
    (or ``Pose{...}``), when they're numbers."""
    call = statement.call
    if call is None or len(call.args) != 1:
        return None
    pose = _pose_piece(call.args[0], text)
    if pose is None:
        return None
    x, y, theta = pose
    if any(isinstance(v, Code) for v in (x, y, theta)):
        return None
    return (x, y, theta)


def _pose_piece(piece: Piece, text: str) -> tuple[Value, Value, Value] | None:
    """The x, y and theta pieces of ``{x, y, FBLIB::vexToStdRad(theta)}``, as values."""
    tokens = piece.tokens
    k = next((j for j, t in enumerate(tokens) if t.text == "{"), None)
    if k is None or _matching(tokens, k) != len(tokens) - 1:
        return None
    if not all(t.kind == "id" or t.text == "::" for t in tokens[:k]):
        return None  # (Pose{...} and FBLIB::Pose{...} are the same)
    parts = _pieces(tokens[k:], text)
    if len(parts) != 3:
        return None
    heading = theta_piece(parts[2])
    if heading is None:
        return None
    return literal(parts[0]), literal(parts[1]), literal(heading)


def theta_piece(piece: Piece) -> Piece | None:
    """The number inside ``FBLIB::vexToStdRad(...)`` (or ``vexToStdRad(...)``)."""
    tokens = piece.tokens
    words = [t.text for t in tokens]
    at = 2 if words[:2] == ["FBLIB", "::"] else 0
    if words[at : at + 2] != ["vexToStdRad", "("] or words[-1] != ")":
        return None
    inner = tokens[at + 2 : -1]
    if not inner:
        return None
    return Piece(inner[0].start, inner[-1].end, inner, "".join(t.text for t in inner))


def _is_chassis(written: str, qualified: str) -> bool:
    """Whether ``written`` (``chassis``, ``robot::chassis``) names the project's chassis."""
    parts = written.removeprefix("::").split("::")
    return qualified.split("::")[-len(parts) :] == parts


def _chassis_spelling(code: list[_Token], qualified: str, scope: list[str]) -> str:
    """How this file names the chassis: as its own statements do, else as the routine's
    namespace can."""
    for k, t in enumerate(code[:-1]):
        if code[k + 1].text != "." or t.kind != "id":
            continue
        j = k
        while j >= 2 and code[j - 1].text == "::" and code[j - 2].kind == "id":
            j -= 2
        written = "".join(x.text for x in code[j : k + 1])
        if j and code[j - 1].text == "::":
            written = "::" + written
        if _is_chassis(written, qualified) and written.split("::")[-1] == qualified.split("::")[-1]:
            return written
    parts = qualified.split("::")
    shared = 0
    while shared < len(scope) and shared < len(parts) - 1 and scope[shared] == parts[shared]:
        shared += 1
    return "::".join(parts[shared:])


def _uses_fblib(code: list[_Token], scope: list[str], before: int) -> bool:
    """Whether ``using namespace FBLIB;`` is in effect where the routine is."""
    for statement in _statements(code):
        words = [t.text for t in statement.tokens]
        if words[:3] == ["using", "namespace", "FBLIB"] and statement.tokens[0].start < before:
            inner = [s for s in statement.scope if s]
            if inner == scope[: len(inner)]:
                return True
    return False


# --- the functions a routine's file can call --------------------------------------------------


_INCLUDE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*"([^"\n]+)"', re.M)


def visible_functions(project: Path, rel: str, text: str) -> list[Function]:
    """The functions ``rel`` (its ``text``) declares, and those of the project's headers it
    includes (FBLib's among them), each once."""
    from vexsim.bridge.functions import included, stamp_of

    path = (project / rel).resolve()
    includes = []
    for name in _INCLUDE.findall(text):
        for base in (path.parent, project / "include"):
            candidate = (base / name).resolve()
            if candidate.is_file() and candidate.is_relative_to(project.resolve()):
                includes.append(candidate.relative_to(project.resolve()).as_posix())
                break
    headers = tuple((str(p), stamp_of(p)) for p in included(project, includes))
    enums, declared = _headers_say(str(project.resolve()), headers)
    found: dict[tuple[str, int], Function] = {}
    for made in (*_declared(rel, text, enums), *declared):
        found.setdefault((made.name, len(made.params)), made)
    return list(found.values())


@lru_cache(maxsize=16)
def _headers_say(project: str, headers: tuple[tuple[str, tuple | None], ...]) -> tuple[dict, tuple]:
    """The enums and the functions ``headers`` declare (each its path and its time and size),
    read again only when one of them changes: a routine is read after every edit."""
    from vexsim.bridge.functions import find_enums

    names = [Path(path).relative_to(project).as_posix() for path, _ in headers]
    enums = find_enums(project, names)
    declared: list[Function] = []
    for (path, _), name in zip(headers, names, strict=True):
        source = Path(path).read_text(encoding="utf-8", errors="replace")
        declared += _declared(name, source, enums)
    return enums, tuple(declared)


def _declared(where: str, source: str, enums) -> Iterator[Function]:
    """The functions a file declares that a routine could call."""
    lines = source.splitlines()
    for statement in _statements(_tokens(source)):
        for fn in _functions(statement):
            if fn.deleted or fn.returns != ["void"] and fn.name != _WAIT:
                continue
            yield _function(fn, where, lines, enums, source)


def _function(fn, where: str, lines: list[str], enums, source: str) -> Function:
    from vexsim.bridge import functions as fns

    params = []
    group = [_Token("punct", "(", 0), *fn.param_tokens, _Token("punct", ")", 0)]
    pieces = [] if fn.params in ([], ["void"]) else fns._arguments(group)
    for piece in pieces:
        made = fns._param(piece, enums)
        if isinstance(made, fns.Param):
            values = enums[made.enum].values if made.enum else ()
            params.append((made.name, made.type, made.kind, made.default, values, made.enum))
            continue
        words = [t.text for t in piece]
        default = None
        if "=" in words:
            at = words.index("=")
            rest = piece[at + 1 :]
            default = source[rest[0].start : rest[-1].end] if rest and rest[0].start >= 0 else ""
            piece = piece[:at]
        name = next((t.text for t in reversed(piece) if t.kind == "id"), f"arg{len(params) + 1}")
        params.append((name, fns._spelled(piece[:-1]), "code", default, (), None))
    hint = None
    pause = False
    simple = fns.Function(fn.name, where, fn.line, tuple(
        fns.Param(p[0], p[1], p[2] if p[2] != "code" else "number", p[3]) for p in params
    ))  # fmt: skip
    hinted = fns._hinted(simple, lines)
    if hinted.hint is not None:
        hint = hinted.hint
        pause = hint.motion == "pause"
    return Function(fn.name, where, fn.line, tuple(params), pause, hint)


def resolve(
    functions: list[Function], written: str, file: str, scope: list[str], args: int | None = None
) -> Function | None:
    """The function a call's name means: the one declared by that name (its namespaces as
    far as written), the call's own file's first, then the routine's namespace's."""
    parts = written.removeprefix("::").split("::")
    matches = [f for f in functions if f.name.split("::")[-len(parts) :] == parts]
    if args is not None:
        fits = [f for f in matches if f.required <= args <= len(f.params)]
        matches = fits or matches
    if len(matches) > 1:
        mine = [f for f in matches if f.file == file]
        matches = mine or matches
    if len(matches) > 1:
        scoped = "::".join([*scope, *parts])
        matches = [f for f in matches if f.name == scoped] or matches
    return matches[0] if matches else None


# --- checking it ---------------------------------------------------------------------------------


def check_routine(
    project: str | Path,
    name: str,
    text: str | None = None,
    *,
    file: str | None = None,
    field=None,
    read: CppRoutine | None = None,
):
    """A routine read and checked (a ``CheckedRoute``, its ``routine`` the read routine):
    what can't be read or run is an error; a target off the field (``field``: a
    FieldConfig, else the standard field) a warning, and so is a point of a path that nearly
    coincides with the one before, which FBLib leaves out. The compiler checks the rest.
    ``read``: the routine, where it's been read from that text already (by an edit of it)."""
    from vexsim.app.routeplan import merged_points
    from vexsim.app.routes import CheckedRoute, _check_on_field
    from vexsim.bridge.runner import library_missing
    from vexsim.config.field import FieldConfig

    project = Path(project)
    try:
        read = read or read_routine(project, name, text, file=file)
    except RoutineError as exc:
        return CheckedRoute(None, [ConfigIssue("error", "", str(exc))], project=project)
    checked = CheckedRoute(read.route, list(read.issues), project=project, routine=read)
    checked.field = field or FieldConfig()
    missing = library_missing(project, "fblib")  # (an FBLib from before it could run it)
    if missing:
        checked.issues.append(ConfigIssue("error", "", missing))
    if read.routine.hidden:
        checked.issues.append(
            ConfigIssue(
                "error",
                "",
                f"{read.routine.name}() is static or in an anonymous namespace: only its own "
                "file can call it, so vexsim can't run it by name",
            )  # fmt: skip
        )

    def warning(location: str, message: str) -> None:
        checked.issues.append(ConfigIssue("warning", location, message))

    for k, step in enumerate(read.route.steps):
        motion = step.motion
        if motion is None or not all(isinstance(v, int | float) for v in step.target):
            continue
        if motion.shape == "path":
            for j, point in enumerate(step.points):
                _check_on_field(checked, point, f"steps[{k}].{step.kind}[{j}]", warning)
            if motion.field("smooth") is not None:  # (an FBLib since it left such points out)
                for j, why in merged_points(step.points).items():
                    warning(f"steps[{k}].{step.kind}[{j}]", why)
        elif motion.shape in ("point", "pose", "arc_to"):
            _check_on_field(checked, step.target[:2], f"steps[{k}].{step.kind}", warning)
    return checked


def functions_of(read: CppRoutine):
    """The functions a routine's file can call, as bridge/functions.py has them (with what
    their ``// vexsim:`` comments say), for what mirrors and draws calls of them."""
    from vexsim.bridge import functions as fns

    class Lookup:
        def named(self, name: str):
            found = read.function(name)
            if found is None:
                return None
            params = tuple(fns.Param(p[0], p[1], p[2], p[3], p[5]) for p in found.params)
            return fns.Function(found.name, found.file, found.line, params, hint=found.hint)

    return Lookup()
