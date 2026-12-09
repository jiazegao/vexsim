"""A computer's settings for vexsim's builds and runs (phase 27): the C++ compiler, LemLib's
source and version, the physics step and the PROS CLI.

They're the user's, not a folder's: kept in ``preferences.json`` in vexsim's own folder for this
user (``vexsim.ui.window.user_folder``; ``$VEXSIM_USER_DIR`` moves it, as the tests do). Each is
an environment variable vexsim already reads (``VARIABLES``). The app's server sets them in its
own environment when it starts and whenever they're saved (``Preferences``), so every build,
job and run it starts inherits them. A variable already set when the server started wins over
what's saved, and the page says so.

Every value is checked before it's saved (``check``): a program is one program, a name on PATH
or its full path, run without a shell; a folder is a LemLib checkout; a version reads as one.
But a setting its variable sets isn't used, and the page can't change it: it need only read as
one, so a program or folder it names that has gone since stops no save.
"""

from __future__ import annotations

import json
import os
import re
import shutil
from collections.abc import Collection, Mapping, MutableMapping
from pathlib import Path

USER_DIR = "VEXSIM_USER_DIR"  # moves the folder the preferences are kept in
FILE = "preferences.json"
# each setting, and the environment variable it is
VARIABLES: dict[str, str] = {
    "cxx": "VEXSIM_CXX",  # the g++ that builds PROS projects (vexsim.bridge.build)
    "lemlib_source": "VEXSIM_LEMLIB_SOURCE",  # a LemLib checkout to build from (bridge/lemlib.py)
    "lemlib_version": "VEXSIM_LEMLIB_VERSION",  # for a project whose project.pros has none
    "step": "VEXSIM_STEP",  # the physics step (vexsim.physics.compiled)
    "pros": "VEXSIM_PROS",  # the PROS CLI collecting over USB runs (calibration/session.py)
}
# check: both, compared at every step (vexsim.physics.compiled.modes): slow, for diagnosis
STEPS = ("python", "compiled", "check")
_VERSION = re.compile(r"\d+\.\d+\.\d+(?:[-+.][0-9A-Za-z.]+)?")


class PreferenceError(ValueError):
    """A setting that can't be saved as it is; the message names it and says why."""


def user_dir() -> Path:
    """Where the preferences are kept: ``$VEXSIM_USER_DIR``, else vexsim's own folder for
    this user."""
    given = os.environ.get(USER_DIR)
    if given:
        return Path(given)
    from vexsim.ui.window import user_folder

    return user_folder()


def path() -> Path:
    return user_dir() / FILE


def read() -> dict[str, str]:
    """The saved settings: each of ``VARIABLES``, "" where nothing is saved. A file that
    doesn't read, or a value that doesn't, counts as nothing saved. (A program or a folder
    that has gone since stays: the build that needs it says so.)"""
    try:
        data = json.loads(path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = {}
    if not isinstance(data, dict):
        data = {}
    saved = {}
    for key in VARIABLES:
        value = data.get(key, "")
        try:
            saved[key] = _shape(key, value.strip()) if isinstance(value, str) else ""
        except PreferenceError:
            saved[key] = ""
    return saved


def _shape(key: str, value: str) -> str:
    """A setting's value, if it reads as one (whatever it names is there or not)."""
    if not value:
        return ""
    if key in ("cxx", "pros"):
        return program(value, key, found=False)
    if key == "lemlib_source" and not Path(value).is_absolute():
        raise PreferenceError(f"{value} isn't a full path")
    if key == "lemlib_version" and not _VERSION.fullmatch(value):
        raise PreferenceError(f"{value} isn't a version")
    if key == "step" and value not in STEPS:
        raise PreferenceError(f"{value} isn't a physics step")
    return value


def program(value: str, what: str, *, found: bool = True) -> str:
    """``value`` as one program to run without a shell: a name on PATH (``g++-15``) or a
    file's full path; "" for none. ``found``: it must be there now. Raises PreferenceError."""
    text = value.strip()
    if not text:
        return ""
    if len(text) > 1024 or any(c in text for c in "\0\r\n"):
        raise PreferenceError(f"{what}: one program, its name or its full path")
    if ("/" in text or os.sep in text) and not Path(text).is_absolute():
        raise PreferenceError(f"{what}: {text} isn't a full path (a name on PATH has no / in it)")
    if found and not (shutil.which(text) or Path(text).is_file()):
        raise PreferenceError(
            f"{what}: {text} isn't a program on PATH or a file (one program, no arguments)"
        )
    return text


def check(values: Mapping[str, str], unused: Collection[str] = ()) -> dict[str, str]:
    """``values`` as they'd be saved, each checked (raises PreferenceError for the first that
    can't be): every setting, "" for those not given. Those in ``unused`` (their variables set
    them) need only read as settings: the program or folder one names needn't be there."""
    unknown = set(values) - set(VARIABLES)
    if unknown:
        raise PreferenceError(f"there's no setting {', '.join(sorted(unknown))}")
    given = {key: str(values.get(key) or "").strip() for key in VARIABLES}
    out = dict(given)
    out["cxx"] = program(given["cxx"], "Compiler", found="cxx" not in unused)
    out["pros"] = program(given["pros"], "PROS CLI", found="pros" not in unused)
    source = given["lemlib_source"]
    there = "lemlib_source" not in unused  # (else it needn't be)
    if source:
        folder = Path(source)
        if not folder.is_absolute() or (there and not folder.is_dir()):
            raise PreferenceError(f"LemLib source: {source} isn't a folder's full path")
        checkout = (folder / "src" / "lemlib").is_dir() and (folder / "include" / "lemlib").is_dir()
        if there and not checkout:
            raise PreferenceError(
                f"LemLib source: {source} isn't a LemLib checkout (it has no src/lemlib and "
                "include/lemlib)"
            )
    version = given["lemlib_version"]
    if version and not _VERSION.fullmatch(version):
        raise PreferenceError(f"LemLib version: {version} isn't a version (for example 0.5.6)")
    if given["step"] not in ("", *STEPS):
        raise PreferenceError(f"Physics step: one of {', '.join(STEPS)}, or automatic")
    return out


def write(values: Mapping[str, str]) -> None:
    """Keep ``values`` (checked) in the preferences file, written whole."""
    file = path()
    file.parent.mkdir(parents=True, exist_ok=True)
    kept = {key: values.get(key, "") for key in VARIABLES if values.get(key)}
    temporary = file.with_name(FILE + ".tmp")
    temporary.write_text(json.dumps(kept, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, file)


class Preferences:
    """The settings as a server has them: those its environment set when it started (they
    win, ``fixed``), and the user's saved ones, set in its environment (``environ``) for the
    jobs and runs it starts."""

    def __init__(self, environ: MutableMapping[str, str] | None = None) -> None:
        self.environ = os.environ if environ is None else environ
        self.fixed = {
            key: self.environ[var] for key, var in VARIABLES.items() if self.environ.get(var)
        }
        self.saved = read()
        self.apply()

    def apply(self) -> None:
        """Set each saved setting in the environment (and take out one emptied), but for
        those the environment set itself."""
        for key, var in VARIABLES.items():
            if key in self.fixed:
                continue
            if self.saved.get(key):
                self.environ[var] = self.saved[key]
            else:
                self.environ.pop(var, None)

    def reload(self) -> None:
        """Read what's saved again (another vexsim may have saved since) and apply it."""
        self.saved = read()
        self.apply()

    def save(self, values: Mapping[str, str]) -> None:
        """Check, keep and apply the user's settings (raises PreferenceError, saving none,
        if one can't be). Those the environment set aren't used, and the page sends them as
        they're saved, unseen: what one names may have gone, and that saves the rest all the
        same."""
        checked = check(values, unused=self.fixed)
        write(checked)
        self.saved = checked
        self.apply()
