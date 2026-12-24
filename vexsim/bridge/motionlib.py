"""vexsim's motion library (cpp/motions) in a team's project: the three files an export of its
routes copies there (app/autons.py), and what a project's own copy of them is. vexsim's as they
are now, an older version that nobody has changed, which an export may update, or one the team
has changed, which is theirs.

An export ends each file it writes with a line that says which version of the library it's from
and what the file held (``stamped``), so any later vexsim can tell a copy nobody has changed
without knowing that version. The files written before there were stamps are known by their text
(``_UNSTAMPED``). Line endings don't count: git may have changed them.

``VEXSIM_MOTIONS_VERSION`` in motions.hpp goes up when the library changes, so that a vexsim
older than a project's copy doesn't take it for an old one.
"""

from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass, field
from pathlib import Path

# where the files go in a project; the first declares what a route's calls need
FILES = ("include/vexsim/motions.hpp", "include/vexsim/trajectory.hpp", "src/vexsim/motions.cpp")
HEADER = FILES[0]
_MOTIONS = Path(__file__).parent / "cpp" / "motions"
# The files as exports wrote them before they had stamps, by the start of the SHA-256 of their
# text, and the versions of the library (a to d, October to December 2026) each was in
_UNSTAMPED = {
    "e2f9f3be9a76": "a", "854fad4e9574": "b", "e4a876fbf6f5": "cd",  # motions.hpp
    "efdef1b70181": "ab", "bf052dd70261": "cd",  # trajectory.hpp
    "814dc2d0c85d": "ab", "1df5f0dc337f": "c", "90667562fa08": "d",  # motions.cpp
}  # fmt: skip
_STAMP = re.compile(
    r"\n// vexsim's motion library, version ([0-9a-f]{12}), this file ([0-9a-f]{12})[^\n]*\n*\Z"
)
_VERSION = re.compile(r"^#define VEXSIM_MOTIONS_VERSION (\d+)", re.M)
# The version from which a path's points nearly in one place are planned as one, and LTV tracks a
# motion unless it's given one of RAMSETE's gains (RAMSETE did, unless it was asked for LTV)
MERGES = 3


@dataclass(frozen=True)
class Copy:
    """A project's copy of the library, as ``project_copy`` finds it."""

    # none (vexsim's own is used), current, older or newer (as some vexsim wrote it), changed
    state: str
    texts: dict[str, str | None] = field(default_factory=dict)  # each file's, as it is there
    changed: tuple[str, ...] = ()  # the files that aren't as any vexsim wrote them
    broken: str = ""  # why its files can't be compiled together, if they can't
    version: int = 0  # its VEXSIM_MOTIONS_VERSION (0: from before there was one)
    # the fields of the params structs its header declares
    fields: dict[str, tuple[str, ...]] = field(default_factory=dict)

    @property
    def ours(self) -> bool:
        """Whether it's as this vexsim's is (or there's none, and vexsim's own is used)."""
        return self.state in ("none", "current")

    @property
    def can_update(self) -> bool:
        return self.state == "older"

    def has(self, struct: str, name: str) -> bool:
        return self.ours or name in self.fields.get(struct, ())

    @property
    def merges(self) -> bool:
        """Whether its paths take points nearly in one place as one (``MERGES``)."""
        return self.ours or self.version >= MERGES

    # and whether a gain of RAMSETE's has it track the motion, whatever ``ltv`` says
    gains_pick_ramsete = merges

    def describe(self) -> str:
        """What the project's copy is, in a sentence (nothing for none)."""
        if self.state == "current":
            return "The project has vexsim's motion library as it is now."
        if self.state == "older":
            what = f", and {self.broken}" if self.broken else ""
            return (
                f"The project's copy of vexsim's motion library is from an older vexsim{what}. "
                "Nobody has changed it, so an export can update it."
            )
        if self.state == "newer":
            return (
                "The project's copy of vexsim's motion library is from a newer vexsim than this "
                "one, so the export leaves it as it is: update vexsim."
            )
        if self.state == "changed":
            what = f" ({self.broken})" if self.broken else ""
            return (
                f"{_and(self.changed)} {'is' if len(self.changed) == 1 else 'are'} changed from "
                "vexsim's, so the export leaves the project's motion library as it is, and the "
                f"routines and the simulation run it{what}. To have vexsim's again, delete its "
                f"files ({_and(FILES)}) and export again."
            )
        return ""


def library() -> dict[str, str]:
    """vexsim's own files, by where they go in a project."""
    return {rel: (_MOTIONS / rel).read_text(encoding="utf-8") for rel in FILES}


def stamped() -> dict[str, str]:
    """The files as an export writes them: each with its stamp, its last line."""
    ours = library()
    version = _version_id(ours)
    return {
        rel: f"{text}// vexsim's motion library, version {version}, this file {_digest(text)}: "
        "an export can update it while nobody has changed it\n"
        for rel, text in ours.items()
    }


def project_copy(project: str | Path) -> Copy:
    """What ``project`` has of the library."""
    texts = {rel: _read(Path(project) / rel) for rel in FILES}
    there = {rel: _unstamp(text) for rel, text in texts.items() if text is not None}
    if not there:
        return Copy("none")
    ours = library()
    header = there.get(HEADER, ("", None, True))[0]
    copy = {"texts": texts, "version": _version(header), "fields": _params(header)}
    if all(text == ours[rel] for rel, (text, _, _) in there.items()):
        return Copy("current", **copy)
    current = _version_id(ours)
    versions = {}  # each file's: the versions of the library it was in
    for rel, (text, version, whole) in there.items():
        if version is not None:
            versions[rel] = {version} if whole else set()
        else:
            versions[rel] = set(_UNSTAMPED.get(_digest(text), ""))
        if text == ours[rel]:
            versions[rel].add(current)
    changed = tuple(rel for rel, known in versions.items() if not known)
    missing = [rel for rel in FILES if rel not in there]
    broken = ""
    if missing:
        broken = f"{_and(missing)} {'is' if len(missing) == 1 else 'are'} missing"
    elif not changed and not set.intersection(*versions.values()):
        broken = "its files are from different versions"
    if changed:
        return Copy("changed", changed=changed, broken=broken, **copy)
    newer = copy["version"] > _version(ours[HEADER])
    return Copy("newer" if newer else "older", broken=broken, **copy)


def _read(path: Path) -> str | None:
    """A file's text with its own line endings (None if it isn't there)."""
    if not path.is_file():
        return None
    with open(path, encoding="utf-8", errors="replace", newline="") as file:
        return file.read()


def _unstamp(text: str) -> tuple[str, str | None, bool]:
    """A file's text (its lines ending in \\n) without its stamp, the version the stamp says,
    and whether the text is still what was stamped."""
    text = text.replace("\r\n", "\n")
    stamp = _STAMP.search(text)
    if stamp is None:
        return text, None, False
    text = text[: stamp.start() + 1]
    return text, stamp[1], _digest(text) == stamp[2]


def _digest(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:12]


def _version_id(files: dict[str, str]) -> str:
    return _digest("\0".join(files[rel] for rel in FILES))


def _version(header: str) -> int:
    found = _VERSION.search(header)
    return int(found[1]) if found else 0


def _params(header: str) -> dict[str, tuple[str, ...]]:
    from vexsim.bridge.fblib_api import _structs

    return {s.name: tuple(f.name for f in s.fields) for s in _structs(header, HEADER, {})}


def _and(words) -> str:
    *rest, last = words
    return f"{', '.join(rest)} and {last}" if rest else last
