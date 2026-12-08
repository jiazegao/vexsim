"""The folders the app can open (phase 27): those vexsim was started on from outside the browser
(a terminal's `vexsim ui`, a shortcut, VS Code, the window), and the folders inside the one open
now that vexsim opens as folders of their own.

``record`` keeps a folder vexsim is started on in a list for this user (``folders.json``,
beside the preferences: ``vexsim.app.preferences.user_dir``); ``recent`` reads it. ``inside``
finds the folders inside one that the workspace's list can't show whole: a PROS project with
its own robots, fields, scenarios or saved runs (the list has it as one item), or a folder with
vexsim's files of its own (``.vexsim``: its saved runs, sweeps and results). ``openable`` is the
rule: the browser names no folder of its own, it opens one of those, by the path it was given,
so it still reaches only folders opened from outside it and those of their own inside them.
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

from vexsim.app import preferences
from vexsim.app.workspace import MAX_DEPTH, PROJECT_DIRS, SKIP_DIRS

FILE = "folders.json"
KEEP = 12  # folders kept in the list, the latest first
MAX_FOLDERS = 5000  # folders looked at for those inside one
MAX_CONFIGS = 200  # YAML files a project's configs are looked for in
CONFIG_DEPTH = 4  # how deep in a project
_OWN = ".vexsim"  # vexsim's files of a folder's own: saved runs, sweeps, results


def path() -> Path:
    return preferences.user_dir() / FILE


def _stored() -> list[Path]:
    """The list as it's kept: full paths, the latest first (one that has gone too)."""
    try:
        data = json.loads(path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    entries = data.get("folders") if isinstance(data, dict) else None
    stored: list[Path] = []
    for entry in entries if isinstance(entries, list) else []:
        if isinstance(entry, str) and entry and Path(entry).is_absolute():
            folder = Path(entry)
            if folder not in stored:
                stored.append(folder)
    return stored


def recent() -> list[Path]:
    """The folders vexsim was started on (``record``), the latest first: those still there."""
    return [folder for folder in _stored() if folder.is_dir()]


def record(folder: str | os.PathLike[str]) -> None:
    """Put ``folder`` first in the list: vexsim was started on it, from outside the browser.
    (Raises OSError if the list can't be written.)"""
    opened = Path(folder).resolve()
    kept = [opened, *(f for f in _stored() if f != opened)][:KEEP]
    file = path()
    file.parent.mkdir(parents=True, exist_ok=True)
    temporary = file.with_name(FILE + ".tmp")
    text = json.dumps({"folders": [str(f) for f in kept]}, indent=2) + "\n"
    temporary.write_text(text, encoding="utf-8")
    os.replace(temporary, file)


@dataclass(frozen=True)
class Inside:
    """A folder inside the one open that vexsim opens as a folder of its own."""

    path: Path
    relative: str  # from the folder open, with / separators
    detail: str  # what it is, and what it has of its own


def inside(root: str | os.PathLike[str]) -> list[Inside]:
    """The folders inside ``root`` that vexsim opens as folders of their own, by their path:
    a PROS project with robots, fields, scenarios or saved runs of its own, and any folder with
    vexsim's files of its own (``.vexsim``). Hidden folders and those the workspace's list
    skips aren't looked in, nor a project's own folders (its code)."""
    root = Path(root).resolve()
    found: list[Inside] = []
    seen = 0
    for folder, dirs, files in os.walk(root):
        seen += 1
        if seen > MAX_FOLDERS:
            break
        here = Path(folder)
        depth = len(here.relative_to(root).parts)
        project = "project.pros" in files
        if depth > 0:
            item = _of_its_own(here, root, project, _OWN in dirs)
            if item is not None:
                found.append(item)
            if project:
                dirs[:] = []  # its sources and headers
                continue
        dirs[:] = sorted(
            d
            for d in dirs
            if not d.startswith(".")
            and d not in SKIP_DIRS
            and depth < MAX_DEPTH
            and not (project and d in PROJECT_DIRS)
        )
    return sorted(found, key=lambda item: item.relative.lower())


def _of_its_own(folder: Path, root: Path, project: bool, own: bool) -> Inside | None:
    """The folder, if vexsim opens it as a folder of its own (else None)."""
    configs = _configs(folder) if project else set()
    if not own and not configs:
        return None
    has = []
    if (folder / _OWN / "launch.yaml").is_file():
        has.append("saved runs")
    if (folder / _OWN / "sweeps.yaml").is_file():
        has.append("sweeps")
    has += [f"{kind}s" for kind in ("robot", "field", "scenario") if kind in configs]
    if project:
        lemlib = (folder / "include" / "lemlib").is_dir()
        fblib = (folder / "include" / "FBLib" / "Chassis.hpp").is_file()
        head = "PROS project" + (" with LemLib" if lemlib else " with FBLib" if fblib else "")
    else:
        head = "Folder"
    detail = f"{head}, with its own {_listing(has)}" if has else f"{head}, opened in vexsim before"
    relative = folder.relative_to(root).as_posix()
    return Inside(folder, relative, detail)


def _configs(project: Path) -> set[str]:
    """The kinds of vexsim config a PROS project keeps beside its code (robot, field,
    scenario), each read as the workspace's list tells them, by their keys."""
    import yaml

    kinds: set[str] = set()
    looked = 0
    for folder, dirs, files in os.walk(project):
        here = Path(folder)
        depth = len(here.relative_to(project).parts)
        dirs[:] = sorted(
            d
            for d in dirs
            if not d.startswith(".")
            and d not in SKIP_DIRS
            and depth < CONFIG_DEPTH
            and not (depth == 0 and d in PROJECT_DIRS)
        )
        for name in sorted(files):
            if Path(name).suffix.lower() not in (".yaml", ".yml"):
                continue
            looked += 1
            if looked > MAX_CONFIGS:
                return kinds
            try:
                with open(here / name, encoding="utf-8", errors="replace") as file:
                    data = yaml.safe_load(file.read(256 * 1024))
            except (OSError, yaml.YAMLError):
                continue
            if not isinstance(data, dict):
                continue
            if "drivetrain" in data:
                kinds.add("robot")
            elif "task" in data and "robot" in data:
                kinds.add("scenario")
            elif "size_in" in data or "elements" in data:
                kinds.add("field")
            if len(kinds) == 3:
                return kinds
    return kinds


def _listing(words: list[str]) -> str:
    """The words as a list is said: a; a and b; a, b and c."""
    return words[0] if len(words) == 1 else f"{', '.join(words[:-1])} and {words[-1]}"


def openable(folder: str, root: Path, started_on: Path) -> Path:
    """The folder the page asks to open, resolved, if the app may open it: one the page is
    offered (``GET /api/folders``), by the path it was given there. That's one vexsim was
    started on from outside the browser (``recent``, or ``started_on``, this server's own), one
    inside the folder open now (``root``) that vexsim opens as a folder of its own
    (``inside``), or the one open. Raises ValueError for any other: the page has no way to
    name one.

    The path is compared as the page sends it before anything on disk is looked at, so one
    the page made up is never looked at: on Windows, looking at a network share's
    (\\\\computer\\share) connects to that computer, with the user's credentials."""
    wanted = Path(folder)
    if not folder or not wanted.is_absolute():
        raise ValueError(f"{folder!r} isn't a folder's full path")
    # the one open, and those vexsim was started on (those gone too: they're said to be gone)
    known = [root, started_on, *_stored()]
    within = ".." not in wanted.parts and root in wanted.parents
    if wanted not in known and not within:
        raise ValueError(_not_offered(folder, root))
    if not wanted.is_dir():
        raise ValueError(f"{folder} isn't there any more")
    if wanted not in known and wanted not in {item.path for item in inside(root)}:
        raise ValueError(_not_offered(folder, root))
    return wanted.resolve()


def _not_offered(folder: str, root: Path) -> str:
    return (
        f"{folder} isn't a folder vexsim was started on, nor one inside {root.name or root} "
        "that it opens as a folder of its own: start vexsim on it once (vexsim ui FOLDER, a "
        "shortcut, or VS Code), and it's offered from then on"
    )
