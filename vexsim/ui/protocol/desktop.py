"""The app itself (phase 27): the folders it can open, shortcuts to the folder open, and where it
keeps its files."""

from __future__ import annotations

from typing import Literal

from vexsim.ui.protocol.base import _Message


class FolderChoice(_Message):
    """A folder the app can open (``GET /api/folders``), by its full path."""

    path: str  # to open it with (``POST /api/folders/open``)
    name: str  # its name; for one inside the folder open, its path from there
    detail: str = ""  # what it is: "PROS project with FBLib, with its own saved runs"


class Folders(_Message):
    """``GET /api/folders``: the folders the app can open. ``recent``: those vexsim was started
    on from outside the browser (a terminal, a shortcut, VS Code), the latest first, the one
    this vexsim was started on among them; ``inside``: those inside the one open now that vexsim
    opens as folders of their own. The one open now (``folder``) is in neither if it was opened
    from inside another. ``busy``: why it can't open another just now (a run or a job is
    going), or None."""

    folder: str  # the one open now
    recent: list[FolderChoice]
    inside: list[FolderChoice]
    busy: str | None = None


class OpenFolder(_Message):
    """``POST /api/folders/open``: open one of the folders ``GET /api/folders`` offers, by the
    path it gave (no other: 422; the one open stays open as it is); refused (409) while a run or
    a job is going. The answer is the server's ``AppInfo``, on the folder opened."""

    path: str


class ShortcutPlace(_Message):
    """Where this computer keeps shortcuts (the Start menu, the desktop, the applications
    menu, the Applications folder), and the folder's shortcut there."""

    label: str
    path: str
    made: bool  # it's there


class Shortcuts(_Message):
    """The shortcuts that open the folder open in vexsim's own window (``vexsim shortcut``):
    ``GET /api/shortcut`` says where they go and which are there; ``POST`` makes them, and
    ``DELETE`` removes them (``--remove``). ``changed``: the places one was made in or removed
    from, by that request. ``problem``: why this computer can't have them (None: it can)."""

    folder: str
    places: list[ShortcutPlace]
    changed: list[str] = []
    problem: str | None = None


class Kept(_Message):
    """Where vexsim keeps one kind of its files, and the environment variable that moves them
    (read when vexsim starts)."""

    what: Literal["runs", "results", "builds", "settings"]
    path: str
    variable: str
    moved: bool  # the variable put them there; else it's where vexsim keeps them by itself


class About(_Message):
    """``GET /api/about``: the folder open, where vexsim keeps its runs, results, builds and
    this computer's settings, and the vexsim and Python it runs on."""

    folder: str
    kept: list[Kept]
    version: str
    python: str  # its version
    executable: str  # the program
    platform: str
