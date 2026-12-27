"""An FBLib project's routines: the functions its selector runs, and where each is defined.

A routine is a function the project registers with FBLib's selector: by a
``selector.registerAuton("Name", fn)`` call anywhere in ``src/`` (vexsim reads these and never
writes them), or by ``FBLIB_AUTON("Name", fn);`` beside the function (FBLib's own
registration from a routine's file, which the autonomous maker writes). Its display name is
the one it's registered under. The project's auton file is the one that defines its
registered routines (``src/auton.cpp`` if there are none yet); its other ``void name()``
functions that any file can call are listed too, unregistered, so they can be opened.

A routine is run by its name (bridge/runner.py): one in an anonymous namespace, or static,
can't be.
"""

from __future__ import annotations

import re
from collections import Counter
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

from vexsim.bridge.functions import stamp_of
from vexsim.bridge.routines import _arguments, _functions, _matching, _statements, _tokens

NEW_FILE = "src/auton.cpp"  # where a project's first routine goes
REGISTRATIONS = ("registerAuton", "FBLIB_AUTON")
_GENERATED = "src/vexsim_autons.cpp"  # vexsim's own export of routes (app/autons.py)


@dataclass(frozen=True)
class Registration:
    """A routine registered with the selector: under ``name``, the function as written."""

    name: str
    function: str  # as written: left5pinAWP, robot::left5pinAWP
    file: str  # where, relative to the project, with /
    line: int
    own: bool  # FBLIB_AUTON in a routine's own file (the maker's), not a registerAuton call
    scope: tuple[str, ...] = ()  # the namespaces it's written in


@dataclass(frozen=True)
class Definition:
    """A ``void name()`` function a source defines."""

    name: str  # qualified by its namespaces (an anonymous one left out)
    file: str
    line: int
    hidden: bool  # in an anonymous namespace, or static: only its own file can call it


@dataclass(frozen=True)
class FbRoutine:
    """A routine: ``name`` as C++ calls it, ``display`` as the selector lists it."""

    name: str
    display: str
    file: str  # the file that defines it, relative to the project, with /
    line: int
    registered: bool
    hidden: bool  # anonymous namespace or static: it can't be run by name
    registration: Registration | None = None

    @property
    def base(self) -> str:
        return self.name.split("::")[-1]

    @property
    def scope(self) -> list[str]:
        return self.name.split("::")[:-1]


@dataclass
class FbRoutines:
    project: Path
    auton_file: str  # where the registered routines are defined (where new ones go)
    routines: list[FbRoutine] = field(default_factory=list)
    registrations: list[Registration] = field(default_factory=list)
    unresolved: list[Registration] = field(default_factory=list)  # no definition found

    def named(self, name: str) -> FbRoutine | None:
        """A routine by its C++ name (qualified or not), or its display name (as written,
        then whatever its capitals)."""
        for r in self.routines:
            if name in (r.name, r.display):
                return r
        bases = [r for r in self.routines if r.base == name]
        if len(bases) == 1:
            return bases[0]
        folded = [r for r in self.routines if r.display.lower() == name.lower()]
        return folded[0] if len(folded) == 1 else None


def find_fblib_routines(project: str | Path, texts: dict[str, str] | None = None) -> FbRoutines:
    """``project``'s routines (see the module's docstring). ``texts``: files' texts (by
    their paths relative to the project) to read in place of what's saved, such as an
    editor's; a file there that isn't saved yet counts too."""
    from vexsim.bridge.build import SOURCE_SUFFIXES

    project = Path(project)
    texts = dict(texts or {})
    definitions: list[Definition] = []
    registrations: list[Registration] = []
    src = project / "src"
    paths = {p.relative_to(project).as_posix(): p for p in src.rglob("*")} if src.is_dir() else {}
    for rel in texts:
        paths.setdefault(rel, project / rel)
    for rel, path in sorted(paths.items()):
        if path.suffix not in SOURCE_SUFFIXES or rel.startswith("src/FBLib/"):
            continue  # (src/FBLib: the library's own)
        if rel in texts:
            defined, registered = _read(texts[rel], rel)
        else:
            stamp = stamp_of(path)
            if stamp is None:
                continue
            defined, registered = _saved(str(path), *stamp, rel)
        definitions += defined
        registrations += registered
    found = FbRoutines(project, NEW_FILE, registrations=registrations)
    by_name: dict[str, FbRoutine] = {}
    for reg in registrations:
        definition = _resolve(reg, definitions)
        if definition is None:
            found.unresolved.append(reg)
            continue
        if definition.name in by_name:
            continue  # registered twice: the first registration names it
        by_name[definition.name] = FbRoutine(
            definition.name, reg.name, definition.file, definition.line, True,
            definition.hidden, reg,
        )  # fmt: skip
    files = Counter(r.file for r in by_name.values() if r.file != _GENERATED)
    if files:
        found.auton_file = files.most_common(1)[0][0]
    for definition in definitions:
        if definition.file != found.auton_file or definition.hidden:
            continue
        if definition.name not in by_name:
            by_name[definition.name] = FbRoutine(
                definition.name, definition.name, definition.file, definition.line, False, False
            )
    found.routines = sorted(
        by_name.values(), key=lambda r: (not r.registered, r.file != found.auton_file, r.line)
    )
    return found


def _read(text: str, rel: str) -> tuple[list[Definition], list[Registration]]:
    if "void" not in text and not any(word in text for word in REGISTRATIONS):
        return [], []  # (a picture as a C array, say)
    return file_definitions(text, rel), file_registrations(text, rel)


@lru_cache(maxsize=256)
def _saved(path: str, mtime_ns: int, size: int, rel: str) -> tuple[tuple, tuple]:
    """What a saved file defines and registers, read again only when it changes."""
    defined, registered = _read(Path(path).read_text(encoding="utf-8", errors="replace"), rel)
    return tuple(defined), tuple(registered)


def file_definitions(text: str, rel: str) -> list[Definition]:
    """The ``void name()`` functions ``text`` defines."""
    found = []
    for statement in _statements(_tokens(text)):
        if statement.body is None:
            continue
        for fn in _functions(statement):
            if fn.params in ([], ["void"]) and fn.returns == ["void"]:
                hidden = fn.anonymous or "static" in fn.specifiers
                found.append(Definition(fn.name, rel, fn.line, hidden))
    return found


def file_registrations(text: str, rel: str) -> list[Registration]:
    """The registrations ``text`` makes: ``registerAuton("Name", fn)`` calls and
    ``FBLIB_AUTON("Name", fn);`` lines, wherever they are."""
    tokens = _tokens(text)
    scopes = _scopes(tokens)
    found = []
    for k, t in enumerate(tokens[:-1]):
        if t.text not in REGISTRATIONS or tokens[k + 1].text != "(":
            continue
        group = tokens[k + 1 : _matching(tokens, k + 1) + 1]
        args = _arguments(group)
        if len(args) != 2 or not all(a.kind == "str" for a in args[0]):
            continue
        name = "".join(_unquote(a.text) for a in args[0])
        words = [a.text for a in args[1] if a.text != "&"]
        if not words or not all(w == "::" or re.fullmatch(r"[A-Za-z_]\w*", w) for w in words):
            continue  # (a lambda, say: nothing vexsim can open)
        function = "".join(words).removeprefix("::")
        found.append(
            Registration(name, function, rel, t.line, t.text == "FBLIB_AUTON", scopes.get(k, ()))
        )
    return found


def _unquote(literal: str) -> str:
    body = literal[literal.index('"') + 1 : literal.rindex('"')]
    return re.sub(r"\\(.)", r"\1", body)


def _scopes(tokens) -> dict[int, tuple[str, ...]]:
    """The namespaces each token is in (at namespace scope; inside a function too)."""
    scope: list[str] = []
    frames: list[int | None] = []  # names a { opened (None: not a namespace's)
    out: dict[int, tuple[str, ...]] = {}
    k = 0
    while k < len(tokens):
        t = tokens[k]
        out[k] = tuple(scope)
        if t.text == "namespace" and (k == 0 or tokens[k - 1].text != "using"):
            j = k + 1
            names = []
            while j < len(tokens) and tokens[j].text not in ("{", ";", "="):
                if tokens[j].kind == "id" and tokens[j].text != "inline":
                    names.append(tokens[j].text)
                j += 1
            if j < len(tokens) and tokens[j].text == "{":
                for m in range(k, j + 1):
                    out[m] = tuple(scope)
                scope += names or [""]
                frames.append(len(names or [""]))
                k = j + 1
                continue
        if t.text == "{":
            frames.append(None)
        elif t.text == "}" and frames:
            count = frames.pop()
            if count:
                del scope[len(scope) - count :]
        k += 1
    return out


def _resolve(reg: Registration, definitions: list[Definition]) -> Definition | None:
    """The definition a registration's function name means."""
    written = reg.function.split("::")
    matches = [d for d in definitions if d.name.split("::")[-len(written) :] == written]
    if len(matches) > 1:  # the one in its own file, or its own namespace
        same = [d for d in matches if d.file == reg.file]
        matches = same or matches
    if len(matches) > 1:
        scoped = "::".join([*[s for s in reg.scope if s], reg.function])
        matches = [d for d in matches if d.name == scoped] or matches
    return matches[0] if matches else None
