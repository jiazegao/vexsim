"""Shortcuts that open a workspace in vexsim's window: ``vexsim shortcut [FOLDER]``.

A shortcut runs ``vexsim ui FOLDER --window`` with this Python, so it works for as long as
this Python has vexsim installed:

- Windows: a shortcut in the Start menu and one on the desktop (run with pythonw, so no
  console window opens)
- Linux: an entry in the applications menu (``~/.local/share/applications``)
- macOS: an app in ``~/Applications``, which Launchpad and Spotlight find (its launcher
  carries this PATH and vexsim's own variables that are set: an app starts without what a
  shell's profile sets, VEXSIM_CXX say)

``vexsim shortcut --remove`` takes a folder's shortcuts away again.

On Windows and macOS a shortcut's file name is what the menu shows: *vexsim (team)* for a folder
``team``. While another folder of that name has it, the next one's says where it is too: *vexsim
(team in 2027)*. Which folder a shortcut opens is read from the shortcut itself (``opens``), so
one made before they said so is found, and removed, as well.
"""

from __future__ import annotations

import hashlib
import os
import plistlib
import re
import shlex
import shutil
import struct
import subprocess
import sys
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path

from vexsim import __version__
from vexsim.bridge.build import NO_CONSOLE

ICONS = Path(__file__).parent / "static" / "icons"
# vexsim's own variables that a user sets (README, section 1), carried into a macOS app's
# launcher: what the shell's profile sets doesn't reach an app started from the Dock or Finder
CARRIED = (
    "VEXSIM_CXX",
    "VEXSIM_LEMLIB_SOURCE",
    "VEXSIM_LEMLIB_VERSION",
    "VEXSIM_STEP",
    "VEXSIM_PROS",
    "VEXSIM_BROWSER",
    "VEXSIM_CACHE_DIR",
    "VEXSIM_RUNS_DIR",
    "VEXSIM_RESULTS_DIR",
    "VEXSIM_USER_DIR",
)


class ShortcutError(RuntimeError):
    """A shortcut couldn't be made."""


@dataclass(frozen=True)
class Shortcut:
    """A shortcut that opens ``folder`` (absolute) in vexsim's window."""

    folder: Path

    @property
    def name(self) -> str:
        return f"vexsim ({self.folder.name or _root(self.folder)})"

    def names(self) -> Iterator[str]:
        """What it can be called where the name before is another folder's: its own name, then
        with the folder it's in, and the folder that's in, and so on."""
        yield self.name
        text = self.folder.name
        for parent in self.folder.parents:
            if parent.name or parent.drive:
                text = f"{text} in {parent.name or _root(parent)}"
                yield f"vexsim ({text})"
        yield self.slug

    @property
    def slug(self) -> str:
        """A file name for it: the folder's name and a hash of its path (two folders may
        have the same name)."""
        stem = re.sub(r"[^A-Za-z0-9.-]+", "-", self.folder.name).strip("-.") or "folder"
        digest = hashlib.sha1(str(self.folder).encode()).hexdigest()[:6]
        return f"vexsim-{stem}-{digest}"

    def command(self) -> list[str]:
        """What it runs: ``python -m vexsim ui FOLDER --window``."""
        return [python(), "-m", "vexsim", "ui", str(self.folder), "--window"]


def _root(folder: Path) -> str:
    """What a drive's root, which has no name, is called: a file's name can't have its colon or
    its slashes (``D:\\`` is ``D``)."""
    return re.sub(r"[\\/:]+", " ", folder.drive).strip() or "root folder"


def python() -> str:
    """This Python; on Windows its pythonw.exe, which opens no console window."""
    executable = Path(sys.executable)
    if sys.platform == "win32" and executable.with_name("pythonw.exe").is_file():
        return str(executable.with_name("pythonw.exe"))
    return str(executable)


def places() -> dict[str, Path]:
    """Where this computer's shortcuts go: the menu's folder (and on Windows, the desktop)."""
    if sys.platform == "win32":
        return {"Start menu": _windows_folder(0x02), "desktop": _windows_folder(0x10)}
    if sys.platform == "darwin":
        return {"Applications folder": Path.home() / "Applications"}
    data = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local" / "share")
    return {"applications menu": data / "applications"}


def _windows_folder(csidl: int) -> Path:
    """A folder of the Windows shell's (CSIDL_PROGRAMS, CSIDL_DESKTOPDIRECTORY), wherever it
    has been moved to (OneDrive, say)."""
    import ctypes

    buffer = ctypes.create_unicode_buffer(1024)
    if ctypes.windll.shell32.SHGetFolderPathW(None, csidl, None, 0, buffer) != 0:
        raise ShortcutError("Windows didn't say where its Start menu and desktop are")
    return Path(buffer.value)


def _paths(place: Path, shortcut: Shortcut) -> list[Path]:
    """The files (or apps) in ``place`` it can be, the first the one it is if it can."""
    if sys.platform not in ("win32", "darwin"):
        return [place / f"{shortcut.slug}.desktop"]  # (its own: the menu shows the name inside)
    suffix = ".lnk" if sys.platform == "win32" else ".app"
    return [place / f"{name}{suffix}" for name in shortcut.names()]


def opens(path: Path) -> Path | None:
    """The folder that a shortcut's file (Windows) or app (macOS) opens; None if it isn't one of
    vexsim's, or doesn't read."""
    try:
        folder = lnk_folder(path.read_bytes()) if sys.platform == "win32" else app_folder(path)
    except (OSError, ValueError):
        return None
    return Path(folder) if folder else None


def find(place: Path, shortcut: Shortcut) -> Path | None:
    """The folder's shortcut in ``place``, whichever of its names it has; None if it has none."""
    for path in _paths(place, shortcut):
        if not path.exists():
            continue
        if path.suffix == ".desktop":
            return path
        folder = opens(path)
        if folder is not None and os.path.normcase(folder) == os.path.normcase(shortcut.folder):
            return path
    return None


def path_in(place: Path, shortcut: Shortcut) -> Path:
    """The shortcut's file (or app) in the folder ``place``: the one there is, or where it would
    be made, under the first of its names that no other folder's has. (One whose folder is gone
    has none: a folder that was moved gets its name back.)"""
    found = find(place, shortcut)
    if found is not None:
        return found
    paths = _paths(place, shortcut)
    for path in paths:
        if not path.exists():
            return path
        folder = opens(path)
        if folder is not None and not folder.exists():
            return path
    return paths[-1]


def make(
    folder: Path,
    where: dict[str, Path] | None = None,
    environ: Mapping[str, str] | None = None,
) -> dict[str, Path]:
    """Make the shortcuts to open ``folder`` in each of ``where``'s folders (default:
    ``places()``); what each made. ``environ``: the environment whose PATH and vexsim
    variables a macOS app carries (default: this one's)."""
    shortcut = Shortcut(Path(folder).resolve())
    made = {}
    for label, place in (where or places()).items():
        path = path_in(place, shortcut)
        place.mkdir(parents=True, exist_ok=True)
        if sys.platform == "win32":
            write_lnk(path, shortcut, ICONS / "vexsim.ico")
        elif sys.platform == "darwin":
            write_app(path, shortcut, ICONS / "vexsim.icns", environ)
        else:
            path.write_text(desktop_entry(shortcut, ICONS / "vexsim-512.png"), encoding="utf-8")
            path.chmod(0o755)  # a launcher on the desktop has to be executable
        made[label] = path
    return made


def remove(folder: Path, where: dict[str, Path] | None = None) -> dict[str, Path]:
    """Remove the shortcuts ``make`` made for ``folder``; the ones there were."""
    shortcut = Shortcut(Path(folder).resolve())
    removed = {}
    for label, place in (where or places()).items():
        path = find(place, shortcut)
        if path is None:
            continue
        if path.is_dir():
            shutil.rmtree(path)
        else:
            path.unlink()
        removed[label] = path
    return removed


# --- Windows: a .lnk file, made by the Windows shell ------------------------------------------

_LNK = """\
$link = (New-Object -ComObject WScript.Shell).CreateShortcut($env:VEXSIM_LNK)
$link.TargetPath = $env:VEXSIM_TARGET
$link.Arguments = $env:VEXSIM_ARGUMENTS
$link.WorkingDirectory = $env:VEXSIM_FOLDER
$link.IconLocation = $env:VEXSIM_ICON
$link.Description = $env:VEXSIM_DESCRIPTION
$link.Save()
"""


def write_lnk(path: Path, shortcut: Shortcut, icon: Path) -> None:
    target, *arguments = shortcut.command()
    env = {
        **os.environ,
        "VEXSIM_LNK": str(path),
        "VEXSIM_TARGET": target,
        "VEXSIM_ARGUMENTS": subprocess.list2cmdline(arguments),
        "VEXSIM_FOLDER": str(shortcut.folder),
        "VEXSIM_ICON": f"{icon},0",
        "VEXSIM_DESCRIPTION": f"Open {shortcut.folder} in vexsim",
    }
    powershell(_LNK, env)


def lnk_folder(data: bytes) -> str | None:
    """The folder a .lnk file (``data``) starts in, which is the one a shortcut of vexsim's opens
    (``write_lnk``); None if it has none, or isn't one. Read here rather than by the shell, which
    takes most of a second. ([MS-SHLLINK]: the header, the target twice over, then the strings:
    each its length in characters, then its text.)"""
    if data[:4] != b"L\0\0\0" or len(data) < 76:
        return None
    (flags,), at = struct.unpack_from("<I", data, 20), 76
    try:
        if flags & 0x1:  # the target, as the shell's item ids
            at += 2 + struct.unpack_from("<H", data, at)[0]
        if flags & 0x2:  # the target, as a path on a volume (its size counts itself)
            at += struct.unpack_from("<I", data, at)[0]
        for string in (0x4, 0x8, 0x10):  # the description, the relative path, the folder
            if not flags & string:
                continue
            size = struct.unpack_from("<H", data, at)[0] * (2 if flags & 0x80 else 1)
            text, at = data[at + 2 : at + 2 + size], at + 2 + size
            if string == 0x10:
                return text.decode("utf-16-le" if flags & 0x80 else "mbcs", "replace")
    except struct.error:  # cut short
        pass
    return None


def powershell(script: str, env: dict[str, str] | None = None) -> str:
    """Run a PowerShell script (the values it uses in environment variables); its output."""
    try:
        result = subprocess.run(
            ["powershell", "-NoProfile", "-NonInteractive", "-Command", script],
            capture_output=True,
            text=True,
            errors="replace",
            env=env,
            creationflags=NO_CONSOLE,
            timeout=60,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise ShortcutError(f"PowerShell didn't run: {exc}") from exc
    if result.returncode != 0:
        raise ShortcutError(f"PowerShell failed: {result.stderr.strip()}")
    return result.stdout


# --- Linux: a desktop entry -------------------------------------------------------------------

_RESERVED = set(" \t\n\"'\\><~|&;$*?#()`")


def desktop_entry(shortcut: Shortcut, icon: Path) -> str:
    """The shortcut as a desktop entry (the freedesktop.org format)."""
    command = " ".join(_exec_argument(arg) for arg in shortcut.command())
    lines = [
        "[Desktop Entry]",
        "Type=Application",
        f"Name={_value(shortcut.name)}",
        f"Comment={_value(f'Open {shortcut.folder} in vexsim')}",
        f"Exec={_value(command)}",
        f"Path={_value(str(shortcut.folder))}",
        f"Icon={_value(str(icon))}",
        "Terminal=false",
        "Categories=Development;",
    ]
    return "\n".join(lines) + "\n"


def _exec_argument(arg: str) -> str:
    """An argument of an Exec line: quoted if it has to be, with what's special in quotes
    escaped; a % is %%."""
    arg = arg.replace("%", "%%")
    if _RESERVED.intersection(arg):
        arg = '"' + re.sub(r'(["`$\\])', r"\\\1", arg) + '"'
    return arg


def _value(text: str) -> str:
    """A string value, its backslashes and line breaks escaped."""
    escapes = {"\\": "\\\\", "\n": "\\n", "\t": "\\t", "\r": "\\r"}
    return "".join(escapes.get(c, c) for c in text)


# --- macOS: an app ----------------------------------------------------------------------------


def carried(environ: Mapping[str, str]) -> dict[str, str]:
    """vexsim's own variables set in ``environ`` (``CARRIED``), to carry into a launcher."""
    return {name: environ[name] for name in CARRIED if environ.get(name)}


def write_app(
    path: Path, shortcut: Shortcut, icon: Path, environ: Mapping[str, str] | None = None
) -> None:
    """An app bundle whose program is a shell script running the command. It keeps the PATH
    and vexsim's own variables of ``environ`` (default: this environment): apps start with a
    bare one, without Homebrew's g++ for building robot code, or the VEXSIM_CXX that names it."""
    environ = os.environ if environ is None else environ
    contents = path / "Contents"
    (contents / "MacOS").mkdir(parents=True, exist_ok=True)
    (contents / "Resources").mkdir(exist_ok=True)
    launcher = contents / "MacOS" / "vexsim"
    script = ["#!/bin/sh", f"export PATH={shlex.quote(environ.get('PATH', ''))}"]
    script += [f"export {name}={shlex.quote(value)}" for name, value in carried(environ).items()]
    script.append(f"exec {shlex.join(shortcut.command())}")
    launcher.write_text("\n".join(script) + "\n", encoding="utf-8")
    launcher.chmod(0o755)
    shutil.copyfile(icon, contents / "Resources" / "vexsim.icns")
    info = {
        "CFBundleExecutable": "vexsim",
        "CFBundleIconFile": "vexsim.icns",
        "CFBundleIdentifier": f"local.vexsim.{shortcut.slug}",
        "CFBundleName": path.stem,
        "CFBundleDisplayName": path.stem,
        "CFBundlePackageType": "APPL",
        "CFBundleShortVersionString": __version__,
        "LSUIElement": True,  # the launcher has no Dock icon of its own: the window has one
    }
    with open(contents / "Info.plist", "wb") as file:
        plistlib.dump(info, file)


def app_folder(path: Path) -> str | None:
    """The folder an app that ``write_app`` made opens, from the command its launcher runs; None
    for any other app."""
    launcher = path / "Contents" / "MacOS" / "vexsim"
    for line in launcher.read_text(encoding="utf-8").splitlines():
        words = shlex.split(line) if line.startswith("exec ") else []
        if words[2:5] == ["-m", "vexsim", "ui"] and len(words) > 5:
            return words[5]
    return None
