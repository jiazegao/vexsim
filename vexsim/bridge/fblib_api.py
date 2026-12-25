"""FBLib's API, read from a project's own copy of FBLib (``include/FBLib/``).

The autonomous maker offers FBLib's motions as FBLib declares them, so a field added to a
params struct appears with no change to vexsim. ``read_api`` reads:

- the motions: ``FBLIB::Chassis``'s public methods that return ``MotionResult``, each with
  its parameters (type, name, default as written) and the params struct or structs it takes.
  One that takes something a routine can only write as code (``runMotion``'s
  ``std::unique_ptr<Motion>``) is ``code_only``;
- each params struct (``include/FBLib/Movement_Control/*.hpp``): its fields in the order they
  are declared (designated initializers must keep it), each one's type, default (from
  ``float maxSpeed{127.0f};``) and comment, which may go on over the next lines. A field
  whose comment says it is deprecated or has no effect is ``hidden``;
- the enums its motions take (``TurnDirection``, ``SwingSide``);
- whether it has the pause a path preview skips (``FBLIB::wait``) and the registration a
  routine's own file can make (``FBLIB_AUTON``), which FBLib has had since December 2026; a
  wait for a turn (``waitUntilTurned``); and a model of the drive in its ``ChassisConfig``
  (``driveModel``, for its planned motions).

What a motion's target is (``Method.shape``) comes from its parameters' names, and whether
it is a move, a turn, a swing or a settling from its own name: that is how the maker draws
it. A method that fits none of these is drawn from FBLib's own dry run alone.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Any

from vexsim.bridge.routines import _arguments, _matching, _Token, scan

FOLDER = "include/FBLib"
CHASSIS_HEADER = "include/FBLib/Chassis.hpp"
STRUCT_HEADERS = ("include/FBLib/Movement_Control", "include/FBLib/Chassis.hpp")
NAMESPACE = "FBLIB"
# The kinds of a value: a number, a bool, one of an enum's values, or anything else (code)
NUMBER_TYPES = {
    "float", "double", "int", "long", "short", "unsigned", "signed", "size_t", "int8_t",
    "int16_t", "int32_t", "int64_t", "uint8_t", "uint16_t", "uint32_t", "uint64_t",
}  # fmt: skip
INTEGER_TYPES = NUMBER_TYPES - {"float", "double"}
# What a motion's target parameters (those before its timeout) make it, by their names
SHAPES = {
    ("x", "y"): "point",
    ("x", "y", "thetaDeg"): "pose",
    ("thetaDeg",): "heading",
    ("target",): "distance",
    ("x", "y", "radius"): "arc_to",
    ("radius", "degrees"): "arc",  # from where the robot is, turning it clockwise
    ("points",): "path",  # the points a path goes through
    ("path",): "poses",  # a list of poses to follow
}
_HIDDEN = re.compile(r"\b(deprecated|no effect)\b", re.I)


@dataclass(frozen=True)
class Field:
    """A params struct's field: ``maxSpeed``, a ``float``, 127 unless given."""

    name: str
    type: str  # as written, without const: float, bool, TurnDirection
    kind: str  # number, integer, bool, enum or code
    default: Any = None  # a number, a bool, an enum's value's name; None: none written as one
    default_text: str = ""  # as written: 127.0f, TurnDirection::SHORTEST
    help: str = ""  # its comment
    hidden: bool = False  # its comment says it's deprecated or has no effect
    enum: str | None = None  # an enum field's enum (unqualified)

    def data(self) -> dict:
        return {
            "name": self.name, "type": self.type, "kind": self.kind, "default": self.default,
            "default_text": self.default_text, "help": self.help, "hidden": self.hidden,
            "enum": self.enum,
        }  # fmt: skip


@dataclass(frozen=True)
class Struct:
    name: str
    fields: tuple[Field, ...]
    header: str  # relative to the project, with /

    def named(self, name: str) -> Field | None:
        return next((f for f in self.fields if f.name == name), None)


@dataclass(frozen=True)
class Param:
    """A motion method's parameter: ``float x``, ``const MoveToPointParams& params = {}``."""

    name: str
    type: str  # as written, without const and &: float, MoveToPointParams, std::vector<Pose>
    kind: str  # number, integer, bool, enum, struct, poses or code
    default: str | None = None  # as written, if it has one
    enum: str | None = None  # an enum parameter's enum
    struct: str | None = None  # a params struct parameter's struct


@dataclass(frozen=True)
class Method:
    """A motion: one of ``FBLIB::Chassis``'s methods that returns ``MotionResult`` and takes
    a timeout."""

    name: str
    params: tuple[Param, ...]
    line: int  # its declaration's, in Chassis.hpp

    @property
    def target(self) -> tuple[Param, ...]:
        """The parameters before its timeout: what it aims for (and a swing's side)."""
        names = [p.name for p in self.params]
        end = names.index("timeout") if "timeout" in names else len(self.params)
        return self.params[:end]

    @property
    def target_names(self) -> tuple[str, ...]:
        """Its target's number and pose parameters (not a swing's side)."""
        return tuple(p.name for p in self.target if p.kind in ("number", "integer", "poses"))

    @property
    def shape(self) -> str | None:
        return SHAPES.get(self.target_names)

    @property
    def motion_kind(self) -> str:
        """A ``turn``, a ``swing``, a ``settle`` (it comes to rest on a point close by,
        whichever way it faces) or a ``move``, by its name."""
        return next((k for k in ("turn", "swing", "settle") if self.name.startswith(k)), "move")

    @property
    def structs(self) -> tuple[Param, ...]:
        return tuple(p for p in self.params if p.kind == "struct")

    @property
    def side(self) -> Param | None:
        """A swing's locked side: an enum parameter among its target's."""
        return next((p for p in self.target if p.kind == "enum"), None)

    @property
    def code_only(self) -> bool:
        """It takes something a routine can only write as code (a ``std::unique_ptr``)."""
        return any(p.kind == "code" for p in self.params)

    def param(self, name: str) -> Param | None:
        return next((p for p in self.params if p.name == name), None)


@dataclass(frozen=True)
class Enum:
    name: str
    values: tuple[str, ...]


@dataclass
class Api:
    """FBLib's API as a project's copy of it declares it."""

    methods: dict[str, Method] = field(default_factory=dict)
    structs: dict[str, Struct] = field(default_factory=dict)
    enums: dict[str, Enum] = field(default_factory=dict)
    pause: bool = False  # FBLIB::wait(ms): a pause a path preview skips
    registration: bool = False  # FBLIB_AUTON("Name", fn): a routine registers itself
    wait_turned: bool = False  # Chassis::waitUntilTurned(degrees)
    drive_model: bool = False  # ChassisConfig has a driveModel, and a maxLateralAccel
    missing: str | None = None  # why there's no API: the project has no FBLib

    def struct_of(self, method: str, field_name: str) -> tuple[Param, Field] | None:
        """Which of ``method``'s params structs has the field ``field_name`` (``maxSpeed``,
        or ``path.endHeading`` for a later struct's field of the same name)."""
        found = self.method_fields(method)
        return found.get(field_name)

    def method_fields(self, method: str) -> dict[str, tuple[Param, Field]]:
        """Each field ``method``'s params structs have, by the name a step keeps it under:
        the field's own, or ``param.field`` where two of its structs share it."""
        motion = self.methods.get(method)
        if motion is None:
            return {}
        seen: dict[str, int] = {}
        for param in motion.structs:
            for f in self.structs.get(param.struct, Struct("", (), "")).fields:
                seen[f.name] = seen.get(f.name, 0) + 1
        found = {}
        for param in motion.structs:
            for f in self.structs.get(param.struct, Struct("", (), "")).fields:
                key = f.name if seen[f.name] == 1 else f"{param.name}.{f.name}"
                found[key] = (param, f)
        return found

    def data(self) -> dict:
        """The API as the page gets it (in a routine's check)."""
        return {
            "motions": [
                {
                    "name": m.name,
                    "kind": m.motion_kind,
                    "shape": m.shape,
                    "code_only": m.code_only,
                    "params": [
                        {
                            "name": p.name,
                            "type": p.type,
                            "kind": p.kind,
                            "default": p.default,
                            "enum": p.enum,
                            "struct": p.struct,
                        }  # fmt: skip
                        for p in m.params
                    ],
                    "fields": [
                        {"key": key, "struct": param.struct, **f.data()}
                        for key, (param, f) in self.method_fields(m.name).items()
                    ],
                }
                for m in self.methods.values()
            ],
            "enums": {e.name: list(e.values) for e in self.enums.values()},
            "pause": self.pause,
            "registration": self.registration,
            "wait_turned": self.wait_turned,
            "drive_model": self.drive_model,
        }


def read_api(project: str | Path) -> Api:
    """FBLib's API from ``project``'s ``include/FBLib/``, read again only when one of its
    headers changes."""
    project = Path(project).resolve()
    folder = project / FOLDER
    if not (project / CHASSIS_HEADER).is_file():
        return Api(missing=f"{project.name} doesn't hold FBLib (it has no {CHASSIS_HEADER})")
    stamps = []
    for path in sorted(folder.rglob("*.hpp")):
        try:
            stat = path.stat()
        except OSError:
            continue
        stamps.append((str(path), stat.st_mtime_ns, stat.st_size))
    return _read(str(project), tuple(stamps))


@lru_cache(maxsize=16)
def _read(project: str, stamps: tuple) -> Api:
    root = Path(project)
    api = Api()
    texts = {Path(path).relative_to(root).as_posix(): _text(Path(path)) for path, *_ in stamps}
    for rel, text in texts.items():
        if rel.startswith(STRUCT_HEADERS[0] + "/") or rel == STRUCT_HEADERS[1]:
            for enum in _enums(text):
                api.enums[enum.name] = enum
    for rel, text in texts.items():
        if rel.startswith(STRUCT_HEADERS[0] + "/") or rel == STRUCT_HEADERS[1]:
            for struct in _structs(text, rel, api.enums):
                api.structs[struct.name] = struct
    chassis = texts.get(CHASSIS_HEADER, "")
    for method in _methods(chassis, api):
        api.methods[method.name] = method
    members = [[t.text for t in member] for member in _chassis_members(chassis)]
    api.wait_turned = any(words[:3] == ["void", "waitUntilTurned", "("] for words in members)
    config = next((s for s in _structs(chassis, CHASSIS_HEADER, api.enums, "ChassisConfig")), None)
    api.drive_model = config is not None and all(
        config.named(name) is not None for name in ("maxLateralAccel", "driveModel")
    )
    for text in texts.values():
        if re.search(r"^\s*#\s*define\s+FBLIB_AUTON\s*\(", text, re.M):
            api.registration = True
        if re.search(r"\bvoid\s+wait\s*\(\s*(?:std::)?uint32_t\s+\w+\s*\)", text):
            api.pause = True
    return api


def _text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


# --- reading the headers -----------------------------------------------------------------------


def _code(tokens: list[_Token]) -> list[_Token]:
    return [t for t in tokens if t.kind not in ("comment", "pp")]


def _blocks(tokens: list[_Token], keyword: str) -> list[tuple[list[_Token], int, int]]:
    """Each ``keyword NAME ... { ... }`` (struct, class, enum) in ``tokens`` (code only): the
    tokens before its brace, and where its body starts and ends (indices of the braces)."""
    found = []
    k = 0
    while k < len(tokens):
        if tokens[k].text == keyword and (k == 0 or tokens[k - 1].text in (";", "{", "}")):
            j = k
            while j < len(tokens) and tokens[j].text not in ("{", ";"):
                j += 1
            if j < len(tokens) and tokens[j].text == "{":
                end = _matching(tokens, j)
                found.append((tokens[k:j], j, end))
                k = j + 1  # (structs inside it are found too)
                continue
        k += 1
    return found


def _enums(text: str) -> list[Enum]:
    tokens = _code(scan(text))
    found = []
    for head, start, end in _blocks(tokens, "enum"):
        names = [t.text for t in head[1:] if t.kind == "id" and t.text not in ("class", "struct")]
        if not names:
            continue
        group = [_Token("punct", "{", 0), *tokens[start + 1 : end], _Token("punct", "}", 0)]
        values = tuple(p[0].text for p in _arguments(group) if p and p[0].kind == "id")
        found.append(Enum(names[0], values))
    return found


def _structs(text: str, rel: str, enums: dict[str, Enum], suffix: str = "Params") -> list[Struct]:
    """The structs of a header whose names end in ``suffix``, with their fields."""
    every = scan(text)
    tokens = _code(every)
    starts = _line_starts(text)
    found = []
    for head, start, end in _blocks(tokens, "struct"):
        names = [t.text for t in head[1:] if t.kind == "id"]
        if not names or not names[0].endswith(suffix):
            continue
        body_from, body_to = tokens[start].end, tokens[end].start
        inside = [t for t in every if body_from <= t.start < body_to]
        found.append(Struct(names[0], tuple(_fields(inside, text, starts, enums)), rel))
    return found


def _line_starts(text: str) -> list[int]:
    starts = [0]
    for match in re.finditer("\n", text):
        starts.append(match.end())
    return starts


def _column(offset: int, starts: list[int]) -> int:
    import bisect

    return offset - starts[bisect.bisect_right(starts, offset) - 1]


def _fields(tokens: list[_Token], text: str, starts: list[int], enums: dict) -> list[Field]:
    """A struct body's fields (its tokens, comments and all), with their comments."""
    fields: list[Field] = []
    pending: list[_Token] = []  # the declaration being read
    above: list[_Token] = []  # comment lines above it
    depth = 0
    k = 0
    while k < len(tokens):
        t = tokens[k]
        if t.kind == "comment":
            if not pending and depth == 0:
                above.append(t)
            k += 1
            continue
        if t.kind == "pp":
            k += 1
            continue
        if t.text in ("(", "[", "{"):
            depth += 1
        elif t.text in (")", "]", "}"):
            depth -= 1
        if t.text == ";" and depth == 0:
            # its comment: on the line it ends, and lines of comment alone below it, further in
            trailing: list[_Token] = []
            column = _column(pending[0].start, starts) if pending else 0
            j = k + 1
            while j < len(tokens) and tokens[j].kind == "comment":
                c = tokens[j]
                if not trailing and c.line != t.line:
                    break
                if trailing and (
                    c.line != trailing[-1].line + 1 or _column(c.start, starts) <= column
                ):
                    break
                trailing.append(c)
                j += 1
            made = _field(pending, trailing or _directly_above(above, pending, starts), enums, text)
            if made is not None:
                fields.append(made)
            pending, above = [], []
            k = j
            continue
        pending.append(t)
        k += 1
    return fields


def _directly_above(above: list[_Token], pending: list[_Token], starts: list[int]) -> list[_Token]:
    """The comment lines just above a declaration, at its own indentation."""
    if not pending:
        return []
    kept: list[_Token] = []
    line = pending[0].line
    column = _column(pending[0].start, starts)
    for c in reversed(above):
        if c.line != line - 1 or _column(c.start, starts) != column:
            break
        kept.insert(0, c)
        line = c.line
    return kept


def _comment_text(comments: list[_Token]) -> str:
    words = []
    for c in comments:
        body = c.text
        body = body[2:] if body.startswith("//") else body[2:-2]
        words.append(" ".join(line.strip().lstrip("*").strip() for line in body.splitlines()))
    return " ".join(w for w in words if w).strip()


def _field(
    tokens: list[_Token], comments: list[_Token], enums: dict[str, Enum], text: str
) -> Field | None:
    """``float maxSpeed{127.0f};`` (or ``= 127``, or no default) as a field; None for what
    isn't a plain data member (a function, a nested type, a static)."""
    words = [t.text for t in tokens]
    if not tokens or words[0] in ("static", "using", "typedef", "struct", "enum", "friend"):
        return None
    if "(" in words and "{" not in words and "=" not in words:
        return None  # a member function
    default_tokens: list[_Token] = []
    if "{" in words:
        at = words.index("{")
        end = _matching(tokens, at)
        default_tokens = tokens[at + 1 : end]
        tokens = tokens[:at]
    elif "=" in words:
        at = words.index("=")
        default_tokens = tokens[at + 1 :]
        tokens = tokens[:at]
    kept = [t for t in tokens if t.text not in ("const", "volatile", "mutable")]
    if len(kept) < 2 or kept[-1].kind != "id":
        return None
    name = kept[-1].text
    type_text = _spelled(kept[:-1])
    default_text = (
        text[default_tokens[0].start : default_tokens[-1].end] if default_tokens else ""
    ).strip()
    kind, enum = _kind(type_text, enums)
    help_text = _comment_text(comments)
    return Field(
        name=name, type=type_text, kind=kind, default=_value(default_text, kind),
        default_text=default_text, help=help_text, hidden=bool(_HIDDEN.search(help_text)),
        enum=enum,
    )  # fmt: skip


def _spelled(tokens: list[_Token]) -> str:
    out = ""
    for k, t in enumerate(tokens):
        if k and t.kind in ("id", "num") and tokens[k - 1].kind in ("id", "num"):
            out += " "
        out += t.text
    return out


def _kind(type_text: str, enums: dict[str, Enum]) -> tuple[str, str | None]:
    words = [w for w in re.split(r"\s+|::", type_text) if w and w not in ("std", NAMESPACE)]
    if words == ["bool"]:
        return "bool", None
    if words and all(w in NUMBER_TYPES for w in words):
        return ("integer" if all(w in INTEGER_TYPES for w in words) else "number"), None
    if len(words) == 1 and words[0] in enums:
        return "enum", words[0]
    return "code", None


def number_value(text: str) -> float | int | None:
    """A C++ number literal's value: ``127.0f`` is 127.0, ``-5`` is -5, ``1e3`` is 1000.0."""
    text = text.strip().replace("'", "")
    sign = 1
    while text[:1] in ("-", "+"):
        sign = -sign if text[0] == "-" else sign
        text = text[1:].strip()
    match = re.fullmatch(r"0[xX]([0-9a-fA-F]+)[uUlL]*", text)
    if match:
        return sign * int(match.group(1), 16)
    match = re.fullmatch(
        r"((\d+\.?\d*|\.\d+)([eE][-+]?\d+)?)([fFlL]?|[uU]?[lL]{0,2}|[lL]{1,2}[uU]?)", text
    )
    if not match:
        return None
    body = match.group(1)
    if re.fullmatch(r"\d+", body) and match.group(4).lower() not in ("f",):
        return sign * int(body)
    return sign * float(body)


def _value(text: str, kind: str) -> Any:
    """A default as a value: a number, a bool, an enum value's name, or None."""
    if not text:
        return False if kind == "bool" else None
    if kind == "bool":
        return {"true": True, "false": False}.get(text)
    if kind in ("number", "integer"):
        value = number_value(text)
        return value
    if kind == "enum":
        return text.split("::")[-1]
    return None


def _chassis_members(text: str) -> list[list[_Token]]:
    """``FBLIB::Chassis``'s public members' declarations, each its tokens."""
    tokens = _code(scan(text))
    found = []
    for head, start, end in _blocks(tokens, "class"):
        names = [t.text for t in head[1:] if t.kind == "id" and t.text != "final"]
        if names and names[0] == "Chassis":
            found += _public_members(tokens[start + 1 : end])
    return found


def _methods(text: str, api: Api) -> list[Method]:
    """``FBLIB::Chassis``'s public methods that return ``MotionResult``."""
    found = []
    for member in _chassis_members(text):
        words = [t.text for t in member]
        if len(words) < 4 or words[0] != "MotionResult" or words[2] != "(":
            continue
        close = _matching(member, 2)
        group = member[2 : close + 1]
        params = tuple(_param(piece, api, text) for piece in _arguments(group))
        if any(p.name == "timeout" for p in params):  # (a motion; not lastResult())
            found.append(Method(words[1], params, member[1].line))
    return found


def _public_members(tokens: list[_Token]) -> list[list[_Token]]:
    """A class body's public member declarations (a body skipped), each its tokens."""
    members: list[list[_Token]] = []
    public = False
    current: list[_Token] = []
    parens = 0  # inside a declaration's ( ... ): a { there is a default's, not a body
    k = 0
    while k < len(tokens):
        t = tokens[k]
        if t.text == "(":
            parens += 1
        elif t.text == ")":
            parens -= 1
        if parens:
            current.append(t)
            k += 1
            continue
        if t.text in ("public", "private", "protected") and k + 1 < len(tokens):
            if tokens[k + 1].text == ":":
                public = t.text == "public"
                current = []
                k += 2
                continue
        if t.text == "{":
            end = _matching(tokens, k)
            if public and current:
                members.append(current)
            current = []
            k = end + 1
            if k < len(tokens) and tokens[k].text == ";":
                k += 1
            continue
        if t.text == ";":
            if public and current:
                members.append(current)
            current = []
            k += 1
            continue
        current.append(t)
        k += 1
    return members


def _param(tokens: list[_Token], api: Api, text: str) -> Param:
    words = [t.text for t in tokens]
    default = None
    if "=" in words:
        at = words.index("=")
        rest = tokens[at + 1 :]
        default = text[rest[0].start : rest[-1].end] if rest else ""
        tokens, words = tokens[:at], words[:at]
    kept = [t for t in tokens if t.text not in ("const", "volatile", "&", "&&")]
    name = kept[-1].text if kept and kept[-1].kind == "id" else ""
    type_text = _spelled(kept[:-1]) if name else _spelled(kept)
    bare = type_text.replace(f"{NAMESPACE}::", "")
    kind, enum = _kind(bare, api.enums)
    struct = None
    if bare in api.structs:
        kind, struct = "struct", bare
    elif re.fullmatch(r"(std::)?vector<\s*Pose\s*>", bare):
        kind = "poses"
    return Param(name, type_text, kind, default, enum, struct)
