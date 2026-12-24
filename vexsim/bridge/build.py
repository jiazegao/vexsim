"""Compile a PROS 4 project against the vexsim shim (``vexsim build``).

The project is never modified. Its ``src/`` and ``include/`` are copied into a
staging directory without the PROS SDK headers (``include/api.h``,
``include/pros/``, ``include/liblvgl/``, ``include/display/``), so every
``#include "api.h"`` finds the shim instead. A quoted include searches the
including file's own directory first, so leaving the SDK in place would win
over any ``-I`` path. Objects are rebuilt only when a source, a header it
includes, or the compiler flags change.

One build of a thing at a time (``building``): a second build of the same project, in another
process, waits for the first and then finds its work done.
"""

from __future__ import annotations

import contextlib
import errno
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

from vexsim.bridge import routines
from vexsim.bridge.routines import Routine

CPP_DIR = Path(__file__).parent / "cpp"
SHIM_INCLUDE = CPP_DIR / "include"
RUNTIME_DIR = CPP_DIR / "runtime"
# vexsim's own motions for a LemLib chassis (vexsim/motions.hpp): a LemLib project's code may
# include them (an export of its routes copies them into it), and a route build runs them
MOTIONS_INCLUDE = CPP_DIR / "motions" / "include"
MOTIONS_SOURCE = CPP_DIR / "motions" / "src" / "vexsim" / "motions.cpp"

SDK_INCLUDES = {"api.h", "pros", "liblvgl", "display"}  # replaced by the shim
COMPETITION = ("initialize", "competition_initialize", "disabled", "autonomous", "opcontrol")
SOURCE_SUFFIXES = {".c", ".cpp", ".cc", ".cxx", ".c++"}
DEFINES = ["-DVEXSIM=1", "-D_PROS_KERNEL_SUPPRESS_LLEMU_WARNING"]
MIN_GCC = 11
EXE_NAME = "robot_host.exe" if sys.platform == "win32" else "robot_host"
MSYS2_FOLDERS = ("msys64", "msys2")  # searched on every drive, in ucrt64\bin
# Toolchain programs and the robot host run with no console window of their own: a server
# started without a console (from a shortcut, or VS Code) would show one for each on Windows
NO_CONSOLE = getattr(subprocess, "CREATE_NO_WINDOW", 0)

INSTALL_HELP_WINDOWS = """\
vexsim compiles robot code with MSYS2's MinGW-w64 g++ (UCRT64). To install it:
  1. Install MSYS2 from https://www.msys2.org (default folder C:\\msys64).
  2. In the "MSYS2 UCRT64" terminal run:  pacman -S --needed mingw-w64-ucrt-x86_64-gcc
  3. vexsim finds it in C:\\msys64 or D:\\msys2 (any drive); elsewhere, add its ucrt64\\bin
     folder to your PATH or set VEXSIM_CXX to the full path of g++.exe.
Then run `vexsim doctor` again."""

INSTALL_HELP_UNIX = """\
vexsim compiles robot code with g++ 11 or newer. Install it with your package manager,
for example `sudo apt install g++` (Debian/Ubuntu) or `xcode-select --install` plus
`brew install gcc` (macOS, then set VEXSIM_CXX=g++-14 or similar)."""


class BuildError(Exception):
    """The project could not be built; the message says why and what to do."""


@dataclass(frozen=True)
class Toolchain:
    cxx: str
    version: tuple[int, ...]
    target: str
    thread_model: str

    @property
    def version_text(self) -> str:
        return ".".join(map(str, self.version))

    @property
    def windows(self) -> bool:
        return "mingw" in self.target or "windows" in self.target

    def problems(self) -> list[str]:
        found = []
        if self.version[0] < MIN_GCC:
            found.append(f"g++ {self.version_text} is too old: vexsim needs g++ {MIN_GCC} or newer")
        if sys.platform == "win32" and not self.windows:
            found.append(f"{self.cxx} targets {self.target}; on Windows use MSYS2's MinGW-w64 g++")
        if self.thread_model and self.thread_model not in ("posix", "mcf"):
            found.append(
                f"g++ uses the {self.thread_model!r} thread model; vexsim needs std::thread "
                "(MSYS2 UCRT64 g++ provides it)"
            )
        return found


def install_help() -> str:
    return INSTALL_HELP_WINDOWS if sys.platform == "win32" else INSTALL_HELP_UNIX


def _run(cmd: list[str], **kwargs) -> subprocess.CompletedProcess:
    """Run a toolchain program with its own folder first on PATH.

    g++ starts helper programs (cc1plus, as, ld) whose DLLs live next to g++.exe
    in MSYS2. Without that folder on PATH they fail on Windows without a word.
    """
    env = os.environ.copy()
    if Path(cmd[0]).is_absolute():
        env["PATH"] = str(Path(cmd[0]).parent) + os.pathsep + env.get("PATH", "")
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        errors="replace",
        env=env,
        creationflags=NO_CONSOLE,
        **kwargs,
    )


def _msys2_candidates() -> list[str]:
    """MSYS2 UCRT64 g++ in the usual install folders, on any drive."""
    found = []
    for drive in "CDEFGH":
        for folder in MSYS2_FOLDERS:
            gxx = Path(f"{drive}:\\") / folder / "ucrt64" / "bin" / "g++.exe"
            if gxx.is_file():
                found.append(str(gxx))
    return found


def find_toolchain(cxx: str | None = None) -> Toolchain:
    """Locate g++: ``cxx``, then $VEXSIM_CXX, then PATH, then MSYS2's usual folders."""
    candidates = [cxx, os.environ.get("VEXSIM_CXX"), shutil.which("g++")]
    if sys.platform == "win32":
        candidates += _msys2_candidates()
    for candidate in candidates:
        if not candidate:
            continue
        path = shutil.which(candidate) or (candidate if Path(candidate).is_file() else None)
        if path is None:
            if candidate in (cxx, os.environ.get("VEXSIM_CXX")):
                raise BuildError(f"compiler not found: {candidate}")
            continue
        version = _run([path, "-dumpfullversion", "-dumpversion"])
        target = _run([path, "-dumpmachine"])
        verbose = _run([path, "-v"])
        if version.returncode != 0:
            raise BuildError(f"{path} doesn't run: {version.stderr.strip()}")
        numbers = tuple(int(n) for n in re.findall(r"\d+", version.stdout.strip())[:3]) or (0,)
        model = re.search(r"Thread model:\s*(\S+)", verbose.stderr + verbose.stdout)
        return Toolchain(path, numbers, target.stdout.strip(), model.group(1) if model else "")
    raise BuildError("no C++ compiler (g++) found.\n" + install_help())


def cache_root() -> Path:
    """Where builds go: $VEXSIM_CACHE_DIR, else %LOCALAPPDATA%\\vexsim\\build (Windows) or
    ~/.cache/vexsim/build."""
    if os.environ.get("VEXSIM_CACHE_DIR"):
        return Path(os.environ["VEXSIM_CACHE_DIR"])
    if sys.platform == "win32" and os.environ.get("LOCALAPPDATA"):
        return Path(os.environ["LOCALAPPDATA"]) / "vexsim" / "build"
    base = os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache"
    return Path(base) / "vexsim" / "build"


def _digest(*parts: str | bytes) -> str:
    h = hashlib.blake2b(digest_size=8)
    for part in parts:
        h.update(part.encode() if isinstance(part, str) else part)
        h.update(b"\0")
    return h.hexdigest()


@dataclass
class BuildResult:
    executable: Path
    compiled: int  # sources compiled this time
    total: int  # sources in the project
    seconds: float
    linked: bool = True  # False when the executable was already up to date
    kernel: str | None = None  # PROS kernel version from project.pros
    notes: list[str] = field(default_factory=list)
    lemlib: str | None = None  # LemLib version built from source, if the project uses it
    routines: list[str] = field(default_factory=list)  # the ones a run can pick (routines.py)
    # a route build's: the team's functions its runner can't call, and why (bridge/runner.py)
    functions_left_out: dict[str, str] = field(default_factory=dict)
    routine: str | None = None  # a routine build's routine, which it runs by name


@dataclass(frozen=True)
class RoutineBuild:
    """A routine build (bridge/runner.py): an FBLib project's routine ``name`` (as C++ calls
    it) run by its name. Its file ``file`` (relative to the project, with /) is compiled from
    ``text`` (as saved, or the editor's), each of its steps' statements (``spans``: where each
    starts and ends in ``text``) between marker calls, in place of the project's copy."""

    name: str
    file: str
    text: str
    spans: tuple[tuple[int, int], ...] = ()


@dataclass(frozen=True)
class Template:
    """A PROS template applied to the project (kernel, LemLib, ...), from project.pros."""

    version: str | None
    system_files: tuple[str, ...] = ()  # files the template owns; vexsim replaces them


def project_templates(project: Path) -> dict[str, Template]:
    """The templates listed in project.pros (empty if there is none or it can't be read)."""
    path = project / "project.pros"
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    state = data.get("py/state", data) if isinstance(data, dict) else None
    entries = state.get("templates", {}) if isinstance(state, dict) else {}
    if not isinstance(entries, dict):  # (a project.pros of another shape: none)
        entries = {}
    templates = {}
    for name, info in entries.items():
        if not isinstance(info, dict):
            continue
        info = info.get("py/state", info)
        files = tuple(str(f).replace("\\", "/") for f in info.get("system_files") or ())
        templates[name] = Template(info.get("version"), files)
    return templates


def is_pros_project(path: Path) -> bool:
    path = Path(path)
    return path.is_dir() and ((path / "project.pros").is_file() or (path / "src").is_dir())


def _stage(project: Path, stage: Path, exclude: set[str]) -> list[Path]:
    """Mirror src/ and include/ into ``stage``, without the SDK and template files
    (``exclude``: project-relative paths or folders, with /); returns staged sources."""
    wanted: dict[Path, Path] = {}
    for top in ("src", "include"):
        root = project / top
        if not root.is_dir():
            continue
        for path in root.rglob("*"):
            rel = path.relative_to(project)
            if top == "include" and rel.parts[1] in SDK_INCLUDES:
                continue
            posix = rel.as_posix()
            if posix in exclude or any(posix.startswith(e + "/") for e in exclude):
                continue
            if path.is_file():
                wanted[rel] = path
    for rel, path in wanted.items():
        target = stage / rel
        st = path.stat()
        if target.exists():
            ts = target.stat()
            if ts.st_size == st.st_size and int(ts.st_mtime) == int(st.st_mtime):
                continue
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, target)
    for top in ("src", "include"):
        root = stage / top
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*"), reverse=True):
            rel = path.relative_to(stage)
            if path.is_file() and rel not in wanted:
                path.unlink()
            elif path.is_dir() and not any(path.iterdir()):
                path.rmdir()
    return sorted(
        stage / rel for rel in wanted if rel.parts[0] == "src" and rel.suffix in SOURCE_SUFFIXES
    )


def _deps(dep_file: Path) -> list[Path] | None:
    """Prerequisites listed in a gcc -MMD file, or None if it can't be read."""
    try:
        text = dep_file.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    text = text.replace("\\\r\n", " ").replace("\\\n", " ")
    match = re.search(r":\s", text)  # end of the target (a drive letter's colon has no space after)
    if match is None:
        return None
    rest = text[match.end() :].split("\n", 1)[0]
    parts = re.split(r"(?<!\\)\s+", rest.strip())
    # gcc escapes spaces and '#' with a backslash and '$' as '$$' (make syntax)
    return [Path(p.replace("\\ ", " ").replace("\\#", "#").replace("$$", "$")) for p in parts if p]


def _stale(obj: Path, dep_file: Path, stamp: Path, flags_key: str) -> bool:
    if not obj.exists() or not stamp.exists() or stamp.read_text() != flags_key:
        return True
    deps = _deps(dep_file)
    if deps is None:
        return True
    built = obj.stat().st_mtime
    for dep in deps:
        try:
            if dep.stat().st_mtime > built:
                return True
        except OSError:
            return True
    return False


def _compile_cmd(
    tc: Toolchain,
    source: Path,
    obj: Path,
    includes: list[Path],
    opt: list[str],
    quote: list[Path] = (),
    first: list[Path] = (),
) -> list[str]:
    """``quote``: folders searched for #include "..." only. PROS's makefile adds
    include/<dir> for every src/<dir>/ source, so "pid.hpp" works in src/lemlib/.
    ``first``: headers included before the source (the routine switch's, see routines.py)."""
    lang = ["-x", "c", "-std=gnu11"] if source.suffix == ".c" else ["-std=gnu++20"]
    return [
        tc.cxx,
        *lang,
        *opt,
        "-pthread",
        *DEFINES,
        "-include",
        str(SHIM_INCLUDE / "vexsim" / "newlib_compat.h"),
        *[arg for header in first for arg in ("-include", str(header))],
        *[f"-iquote{p}" for p in quote],
        *[f"-I{p}" for p in includes],
        "-MMD",
        "-MF",
        str(obj.with_suffix(".d")),
        "-c",
        str(source),
        "-o",
        str(obj),
    ]


def _silent_failure(tc: Toolchain, source: Path, code: int) -> str:
    text = f"{source}: g++ exited with code {code} without printing an error."
    if sys.platform == "win32":
        text += (
            f" On Windows this usually means one of g++'s helper programs couldn't start: "
            f"check that {Path(tc.cxx).parent} holds a complete MSYS2 UCRT64 gcc install "
            "(pacman -S --needed mingw-w64-ucrt-x86_64-gcc)."
        )
    return text


def _compile_all(
    tc: Toolchain,
    jobs: list[tuple[Path, Path, list[str]]],
    workers: int,
    rewrite: Callable[[str], str],
) -> int:
    """Compile (source, obj, cmd) jobs in parallel; raise BuildError with all errors."""
    if not jobs:
        return 0

    def one(job):
        source, obj, cmd = job
        obj.parent.mkdir(parents=True, exist_ok=True)
        result = _run(cmd)
        return source, obj, result

    failures = []
    with ThreadPoolExecutor(max_workers=max(1, workers)) as pool:
        for source, obj, result in pool.map(one, jobs):
            output = rewrite((result.stdout + result.stderr).strip())
            if result.returncode != 0:
                obj.unlink(missing_ok=True)
                failures.append(output or _silent_failure(tc, source, result.returncode))
            elif output:
                print(output, file=sys.stderr)
    if failures:
        raise BuildError("compile errors:\n" + "\n".join(failures))
    return len(jobs)


def _tool(tc: Toolchain, name: str) -> str:
    """A binutils program (ar, nm) that belongs to the compiler."""
    prog = _run([tc.cxx, "-print-prog-name=" + name]).stdout.strip() or name
    beside = shutil.which(str(Path(tc.cxx).parent / Path(prog).name))
    return beside or shutil.which(prog) or prog


def _cpp_linkage_notes(tc: Toolchain, objs: list[Path], stage: Path, project: Path) -> list[str]:
    """Competition functions compiled with C++ linkage are never called (as on the robot)."""
    mangled = {f"_Z{len(n)}{n}v": n for n in COMPETITION}
    notes = []
    for obj in objs:
        result = _run([_tool(tc, "nm"), "--defined-only", str(obj)])
        for line in result.stdout.splitlines():
            name = mangled.get(line.split()[-1]) if line.strip() else None
            if name:
                source = project / obj.relative_to(stage.parent / "obj").with_suffix("")
                notes.append(
                    f"{source} defines {name}() with C++ linkage, so "
                    f'it is never called. Declare it extern "C" (PROS\'s main.h does; is '
                    "main.h included?)"
                )
    return notes


LOCK_FILE = ".building"  # in each folder something is built in: held while it is
LOCK_LOOK_S = 0.2  # how often a build that waits for another looks again


def _lock(handle) -> bool | None:
    """Take the lock on an open lock file, without waiting: True if this build has it now,
    False if another has it, None where files can't be locked at all."""
    try:
        if sys.platform == "win32":
            import msvcrt

            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl

            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        return False if exc.errno in (errno.EACCES, errno.EAGAIN, errno.EDEADLK) else None
    return True


def _unlock(handle) -> None:
    with contextlib.suppress(OSError):  # (closing the file lets go of it anyway)
        if sys.platform == "win32":
            import msvcrt

            handle.seek(0)
            msvcrt.locking(handle.fileno(), msvcrt.LK_UNLCK, 1)
        else:
            import fcntl

            fcntl.flock(handle.fileno(), fcntl.LOCK_UN)


@contextlib.contextmanager
def building(folder: Path, log: Callable[[str], None] | None = None, what: str = ""):
    """Hold ``folder``'s build lock while something is built in it.

    Two builds of one thing at once would write the same files: a run's build of a project
    and a route's, the app asking a program for its settings as a run of it starts, the app
    and a terminal. They are separate processes, so the lock is a file's: the second build
    waits here until the first is done (and says so, once, in its ``log``: it waits for
    ``what``), then finds that work there. The lock goes with its holder, so a build that is
    killed leaves nothing to clear. Where files can't be locked, builds go ahead as before.
    """
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / LOCK_FILE, "a+b", buffering=0) as handle:
        held = _lock(handle)
        if held is False and log:
            log(f"waiting for {what or 'another build'} to end")
        while held is False:
            time.sleep(LOCK_LOOK_S)
            held = _lock(handle)
        try:
            yield
        finally:
            if held:
                _unlock(handle)


def build_runtime(tc: Toolchain, *, workers: int | None = None) -> tuple[list[Path], Path]:
    """Compile the shim runtime once per compiler and vexsim version (shared by all projects)."""
    core = sorted(RUNTIME_DIR.glob("*.cpp"))
    defaults = sorted((RUNTIME_DIR / "defaults").glob("*.cpp"))
    headers = sorted(RUNTIME_DIR.glob("*.hpp")) + sorted(SHIM_INCLUDE.rglob("*.h*"))
    opt = ["-O2"]
    key = _digest(
        tc.cxx,
        tc.version_text,
        tc.target,
        *opt,
        *[p.read_bytes() for p in core + defaults + headers],
    )
    out = cache_root() / f"runtime-{key}"
    lib = out / "libvexsim_defaults.a"
    objs = [out / f"{p.stem}.o" for p in core]
    if lib.exists() and all(o.exists() for o in objs):
        return objs, lib
    with building(out):
        if lib.exists() and all(o.exists() for o in objs):  # another build made it meanwhile
            return objs, lib
        jobs = []
        for src in core + defaults:
            obj = out / ("defaults" if src in defaults else "") / f"{src.stem}.o"
            jobs.append((src, obj, _compile_cmd(tc, src, obj, [SHIM_INCLUDE, RUNTIME_DIR], opt)))
        _compile_all(tc, jobs, workers or os.cpu_count() or 2, lambda s: s)
        _archive(tc, lib, [out / "defaults" / f"{p.stem}.o" for p in defaults])
    return objs, lib


def _archive(tc: Toolchain, lib: Path, objs: list[Path]) -> None:
    """Create the static library ``lib`` from ``objs`` (replaced atomically)."""
    tmp = lib.with_suffix(".tmp")
    tmp.unlink(missing_ok=True)
    result = _run([_tool(tc, "ar"), "rcs", str(tmp), *map(str, objs)])
    if result.returncode != 0:
        raise BuildError(f"creating {lib.name} failed: {result.stderr.strip()}")
    os.replace(tmp, lib)


def _write_if_changed(path: Path, text: str) -> None:
    """Keep the file's time stamp when nothing changed, so it isn't recompiled."""
    if path.exists() and path.read_text(encoding="utf-8") == text:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def asset_symbol(rel: str) -> str:
    """The name objcopy gives a static/ file's data: static/example.txt -> static_example_txt."""
    return re.sub(r"[^A-Za-z0-9]", "_", rel)


def _generate_assets(project: Path, path: Path) -> int:
    """Embed every file in static/ and static.lib/ for LemLib's ASSET(name); returns the count."""
    files = sorted(
        f for top in ("static", "static.lib") if (project / top).is_dir()
        for f in (project / top).rglob("*") if f.is_file()
    )  # fmt: skip
    lines = [
        "// Generated by vexsim build: the project's static/ files, for ASSET(name).",
        "#include <cstddef>",
        "#include <cstdint>",
        'extern "C" {',
    ]
    for f in files:
        name = asset_symbol(f.relative_to(project).as_posix())
        data = f.read_bytes()
        padded = data + b"\0"  # NUL-terminated for text parsers; the size excludes it
        lines.append(f"alignas(16) std::uint8_t _binary_{name}_start[] = {{")
        for i in range(0, len(padded), 16):
            lines.append("    " + "".join(f"0x{b:02x}," for b in padded[i : i + 16]))
        lines.append("};")
        lines.append(f"extern const std::size_t _vexsim_asset_size_{name} = {len(data)};")
    lines.append("}")
    _write_if_changed(path, "\n".join(lines) + "\n")
    return len(files)


LEMLIB_POSE_SOURCE = """\
// Generated by vexsim build: shows LemLib's odometry pose in the simulator.
#include "lemlib/api.hpp"
#include "lemlib/chassis/odom.hpp"

extern pros::Task* trackingTask;  // LemLib's odometry task (lemlib/chassis/odom.cpp)
extern "C" void vexsim_set_pose_source(int (*source)(double*, double*, double*));

namespace {
int lemlib_pose(double* x, double* y, double* theta) {
	if (trackingTask == nullptr) return 0;  // odometry hasn't started (chassis.calibrate())
	lemlib::Pose pose = lemlib::getPose();
	*x = pose.x, *y = pose.y, *theta = pose.theta;
	return 1;
}
struct Register {
	Register() { vexsim_set_pose_source(lemlib_pose); }
} register_lemlib_pose;
}  // namespace
"""


def build_project(
    project: str | Path,
    *,
    toolchain: Toolchain | None = None,
    workers: int | None = None,
    debug: bool = False,
    log: Callable[[str], None] | None = None,
    route: Sequence[str] | None = None,
    motions: bool = False,
    route_library: str = "lemlib",
    routine: RoutineBuild | None = None,
) -> BuildResult:
    """Build (incrementally) a PROS 4 project; returns the robot host executable.

    ``route``: a route build (bridge/runner.py), with the team's functions from these headers
    (relative to the project), its runner the one for ``route_library``'s motions. It shares
    the project's objects with its other builds, and has an executable of its own.
    ``routine``: a routine build (bridge/runner.py): an FBLib project's routine, run by its
    name, its file compiled from the text given. It too shares the other objects, and has an
    executable of its own.
    ``motions``: with vexsim's own motions (vexsim/motions.hpp) compiled in, as a route build
    has them, unless the project has its own copy.

    One build of a project at a time: while another process builds it (any of its builds),
    this one waits, then builds what is still out of date."""
    project = Path(project).resolve()
    if not is_pros_project(project):
        raise BuildError(f"{project} is not a PROS project (no src/ folder or project.pros)")
    with building(_out(project), log, f"another build of {project.name}"):
        return _build_project(
            project, toolchain, workers, debug, log, route, motions, route_library, routine
        )  # fmt: skip


def _out(project: Path) -> Path:
    """Where a project's builds are kept (its staged copy, objects and executables)."""
    return cache_root() / f"{project.name}-{_digest(str(project))}"


def _build_project(
    project: Path,
    toolchain: Toolchain | None,
    workers: int | None,
    debug: bool,
    log: Callable[[str], None] | None,
    route: Sequence[str] | None,
    motions: bool,
    route_library: str,
    routine: RoutineBuild | None = None,
) -> BuildResult:
    """``build_project``, with the project's build lock held."""
    start = time.perf_counter()
    tc = toolchain or find_toolchain()
    problems = tc.problems()
    if problems:
        raise BuildError("\n".join(problems) + "\n" + install_help())
    from vexsim.bridge import lemlib

    templates = project_templates(project)
    kernel = templates["kernel"].version if "kernel" in templates else None
    notes = []
    if kernel and not kernel.startswith("4."):
        notes.append(f"project.pros lists PROS kernel {kernel}; vexsim follows the PROS 4 API")
    lemlib_version = lemlib.find_version(project, templates)
    exclude = {f for t in templates.values() for f in t.system_files if f.startswith("include/")}
    if lemlib_version:
        edited = lemlib.edited_headers(project, lemlib_version, log)
        # As on the robot, a project with edited LemLib headers compiles against its own
        # copies, while the library is LemLib's own build (so edits must keep class layouts).
        # Otherwise the headers come from the matching LemLib source.
        for top in ("include/lemlib", "include/fmt"):
            if any(f.startswith(top + "/") for f in edited):
                exclude = {f for f in exclude if not f.startswith(top + "/")}
            else:
                exclude.add(top)
        if edited:
            shown = ", ".join(edited[:3]) + (
                f" and {len(edited) - 3} more" if len(edited) > 3 else ""
            )
            notes.append(
                f"the project's LemLib headers differ from LemLib {lemlib_version}'s ({shown}); "
                "its code compiles against its own copies, as on the robot"
            )
        if not lemlib.tested(lemlib_version):
            notes.append(f"LemLib {lemlib_version} is untested in vexsim (tested: 0.5.x)")

    out = _out(project)
    stage = out / "stage"
    sources = _stage(project, stage, exclude)
    if not sources:
        raise BuildError(f"{project / 'src'} has no C or C++ sources")
    opt = ["-O0", "-g"] if debug else ["-O2"]
    includes = [stage / "include", SHIM_INCLUDE]
    libraries = []
    if lemlib_version:
        lemlib_include, lemlib_lib = lemlib.build_library(
            tc, lemlib_version, workers=workers, log=log
        )
        includes += [lemlib_include, MOTIONS_INCLUDE]  # (a project's own copies come first)
        libraries.append(lemlib_lib)
    flags_key = _digest(tc.cxx, tc.version_text, *opt, *map(str, includes), *DEFINES)

    generated = out / "generated"
    runner = None
    if route is not None:
        runner = _runner_parts(project, list(route), lemlib_version, route_library)
    copy = None  # a routine build's copy of the routine's file: (staged, copy, its header)
    if routine is not None:
        copy = _routine_parts(project, routine, generated, stage, sources)
        sources = [copy[1] if s == copy[0] else s for s in sources]
        sources.append(generated / "vexsim_routine.cpp")
    _generate_assets(project, generated / "vexsim_assets.cpp")
    sources.append(generated / "vexsim_assets.cpp")
    if lemlib_version:
        _write_if_changed(generated / "vexsim_lemlib_pose.cpp", LEMLIB_POSE_SOURCE)
        sources.append(generated / "vexsim_lemlib_pose.cpp")
    own = (project / "src" / "vexsim" / "motions.cpp").is_file()
    lemlib_runner = runner is not None and runner.library == "lemlib"
    if (lemlib_runner or motions) and lemlib_version and not own:
        _write_if_changed(generated / "vexsim_motions.cpp", MOTIONS_SOURCE.read_text("utf-8"))
        sources.append(generated / "vexsim_motions.cpp")  # (unless the project has its own)

    def rewrite(text: str) -> str:
        """Point compiler messages at the project's files, not the staged copies (nor a
        routine build's copy of its routine's file)."""
        if copy is not None:
            real = project / routine.file
            for form in {str(copy[1]), copy[1].as_posix()}:
                text = text.replace(form, str(real))
        for form in {str(stage), stage.as_posix()}:
            text = text.replace(form + os.sep, str(project) + os.sep).replace(
                form + "/", f"{project}/"
            )
        return text

    # The routine switch (routines.py): a routine vexsim can't switch is left out of it
    found = routines.find_routines(project)
    if found is not None and found.fblib:
        found = None  # (they run by name: a routine build)
    switchable = [r for r in found.routines if r.source] if found else []
    for r in found.routines if found else []:
        if r.source is None:
            notes.append(
                f"{r.name}() is declared in {routines.AUTON_HEADER}, but vexsim can't tell "
                "which file defines it, so a run can't pick it"
            )
    user_sources = [s for s in sources if _own(s, stage, copy)]
    runtime_objs, runtime_lib = build_runtime(tc, workers=workers)
    # A routine build is each routine's own executable, so that runs of two routines of the
    # project (a sweep's trials, the maker's run beside the run bar's) don't run each other's
    if routine is not None:
        kind = f"robot_host_routine_{_digest(routine.file, routine.name)}"
    else:
        kind = "robot_host_route" if route is not None else None
    exe = out / (EXE_NAME if kind is None else EXE_NAME.replace("robot_host", kind))
    left_out: dict[str, str] = {}  # routine: why, as linking found
    compiled_user = 0

    def compile_units(units: list[Path], first: dict[Path, Path]) -> tuple[list[Path], int, int]:
        """Compile what's out of date: the objects, how many sources compiled, and how many
        of those were the project's own."""
        jobs, objs = [], []
        for src in units:
            rel = src.relative_to(stage if src.is_relative_to(stage) else out)
            obj = out / "obj" / rel.with_suffix(rel.suffix + ".o")
            objs.append(obj)
            header = first.get(src)
            key = flags_key if header is None else _digest(flags_key, header.read_text())
            quote = [stage / "include" / Path(*rel.parts[1:-1])] if rel.parts[0] == "src" else []
            if copy is not None and src == copy[1]:  # as the file it stands in for: beside it
                staged = copy[0].relative_to(stage)
                quote = [copy[0].parent, stage / "include" / Path(*staged.parts[1:-1])]
                header = copy[2]
                key = _digest(flags_key, header.read_text(), "routine")
            if _stale(obj, obj.with_suffix(".d"), obj.with_suffix(".flags"), key):
                cmd = _compile_cmd(tc, src, obj, includes, opt, quote, [header] if header else [])
                jobs.append((src, obj, cmd, key))
        count = sum(_own(src, stage, copy) for src, *_ in jobs)
        if log and count:
            total = len(user_sources)
            log(f"compiling {count} of {total} source file(s) with g++ {tc.version_text}")
        parallel = workers or os.cpu_count() or 2
        compiled = _compile_all(tc, [job[:3] for job in jobs], parallel, rewrite)
        for _, obj, _, key in jobs:
            obj.with_suffix(".flags").write_text(key)
        return objs, compiled, count

    switch = generated / "vexsim_routines.cpp"
    while True:
        switched = [r for r in switchable if r.name not in left_out]
        first = _routine_files(switched, generated)
        units, last = list(sources), []
        if switched and runner is None:
            _write_if_changed(switch, routines.switch_source(switched))
            units.append(switch)
        objs, compiled, count = compile_units(units, {stage / rel: h for rel, h in first.items()})
        compiled_user += count
        undefined: dict[str, str] = {}
        if runner is not None:  # what's made from what the project's own files define and call
            user_objs = [o for o in objs if "generated" not in o.parts]
            if switched:  # a route waits for autonomous() to call one, if it may
                called = _may_call(tc, user_objs, switched)
                _write_if_changed(switch, routines.switch_source(switched, called))
                last.append(switch)
            # (the team's functions that some file defines, or the header; the switch has the
            # routines' own names)
            defined = _defined_names(tc, user_objs + libraries) | {r.name for r in switched}
            source, undefined = _runner_file(runner, defined, generated, stage)
            more, recompiled, _ = compile_units([*last, source], {})
            objs, compiled = objs + more, compiled or recompiled
        result = BuildResult(
            exe, compiled_user, len(user_sources), 0.0, kernel=kernel, notes=notes,
            lemlib=lemlib_version, routines=[r.name for r in switched],
            functions_left_out=undefined, routine=routine.name if routine else None,
        )  # fmt: skip
        inputs = objs + libraries + runtime_objs + [runtime_lib]
        if (
            exe.exists()
            and all(p.stat().st_mtime <= exe.stat().st_mtime for p in inputs)
            and not compiled
            and not left_out
        ):
            result.linked = False
            result.seconds = time.perf_counter() - start
            return result
        if not left_out:
            user_objs = [o for o in objs if "generated" not in o.parts]
            notes += _cpp_linkage_notes(tc, user_objs, stage, project)
            for note in notes if log else ():
                log(f"note: {note}")
        failed = _link(tc, exe, inputs, rewrite)
        if failed is None:
            break
        why = _unswitchable(failed, switched)
        if not why:
            raise BuildError("link failed:\n" + failed)
        for name, reason in why.items():
            left_out[name] = reason
            note = f"{name}() {reason}, so a run can't pick it"
            notes.append(note)
            if log:
                log(f"note: {note}")
    result.executable = _install(exe)
    result.seconds = time.perf_counter() - start
    return result


def _link(
    tc: Toolchain, exe: Path, inputs: list[Path], rewrite: Callable[[str], str]
) -> str | None:
    """Link the robot host into a temporary file beside ``exe``; None if it linked, else
    what went wrong."""
    link = [tc.cxx, "-o", str(_linked(exe)), *map(str, inputs), "-pthread"]
    if tc.windows:
        link.append("-static")  # no MinGW DLLs needed at run time
        # the same code makes the same file, by which a CPU cost table knows its build
        link.append("-Wl,--no-insert-timestamp")
        link.append("-Wl,--wrap=fopen,--wrap=fopen64")  # /usd/ files (runtime/usd.cpp)
    else:
        link.append("-ldl")  # dlsym, for runtime/usd.cpp's fopen
    result = _run(link)
    if result.returncode == 0:
        return None
    message = rewrite((result.stdout + result.stderr).strip())
    if "_binary_static_" in message:
        message += (
            "\n\nASSET(name) needs a file static/<name with . for _> in the project, "
            "for example ASSET(example_txt) needs static/example.txt."
        )
    return message


def _linked(exe: Path) -> Path:
    stem = exe.name.removesuffix(".exe")
    return exe.with_name(stem + ".tmp" + (".exe" if sys.platform == "win32" else ""))


def _install(exe: Path) -> Path:
    """Put the linked executable in place; where it went."""
    linked = _linked(exe)
    try:
        os.replace(linked, exe)
    except PermissionError:  # Windows: the old executable is still running (open viewer)
        exe = exe.with_name(f"{exe.name.removesuffix('.exe')}-{int(time.time())}.exe")
        os.replace(linked, exe)
    return exe


def _own(source: Path, stage: Path, copy: tuple[Path, Path, Path] | None) -> bool:
    """Whether ``source`` is one of the project's own (staged, or a routine build's copy)."""
    return source.is_relative_to(stage) or (copy is not None and source == copy[1])


def _routine_parts(
    project: Path, routine: RoutineBuild, generated: Path, stage: Path, sources: list[Path]
) -> tuple[Path, Path, Path]:
    """Write a routine build's sources: the copy of the routine's file with its steps marked,
    the header that declares the markers (included first in that copy alone), and the
    runner; raises BuildError when there's nothing to run. Returns (the staged file the copy
    stands in for, the copy, its header)."""
    from vexsim.bridge.runner import (
        MARKERS_HEADER,
        find_chassis,
        library_missing,
        marked,
        routine_runner_source,
    )

    missing = library_missing(project, "fblib")
    if missing:
        raise BuildError(missing)
    chassis = find_chassis(project, "fblib")
    if isinstance(chassis, str):
        raise BuildError(chassis)
    staged = stage / routine.file
    if staged not in sources:
        raise BuildError(f"{routine.file} isn't one of {project.name}'s sources")
    copy = generated / "routine" / routine.file
    header = generated / "routine" / "vexsim_markers.h"
    data = marked(routine.text, list(routine.spans)).encode("utf-8")  # its own line endings
    if not copy.exists() or copy.read_bytes() != data:
        copy.parent.mkdir(parents=True, exist_ok=True)
        copy.write_bytes(data)
    _write_if_changed(header, MARKERS_HEADER)
    _write_if_changed(
        generated / "vexsim_routine.cpp",
        routine_runner_source(project, routine.name, chassis, stage),
    )
    return staged, copy, header


@dataclass(frozen=True)
class _Runner:
    project: Path
    headers: list[str]
    functions: object  # functions.Functions
    chassis: object  # runner.Chassis
    library: str = "lemlib"  # whose motions the route's are (LemLib's: a route's only)


def _runner_parts(
    project: Path, headers: list[str], lemlib_version: str | None, library: str = "lemlib"
) -> _Runner:
    """What a route build's runner (bridge/runner.py) is made of; raises BuildError when
    there's no runner to make."""
    from vexsim.bridge.functions import find_functions
    from vexsim.bridge.runner import find_chassis, library_missing

    if library != "lemlib":  # (an FBLib project's routines are C++: a routine build runs one)
        raise BuildError(f"a route's motions are LemLib's, not {library}'s")
    missing = library_missing(project, library)
    if missing or not lemlib_version:
        raise BuildError(
            missing or f"a route runs LemLib's motions, and {project.name} doesn't use LemLib"
        )
    chassis = find_chassis(project, library)
    if isinstance(chassis, str):
        raise BuildError(chassis)
    functions = find_functions(project, headers)
    if functions.missing:
        raise BuildError(f"{project.name} has no {', '.join(functions.missing)}")
    return _Runner(project, headers, functions, chassis, library)


def _runner_file(
    runner: _Runner, defined: set[str], generated: Path, stage: Path
) -> tuple[Path, dict[str, str]]:
    """Write the runner, without the functions no file defines (they wouldn't link):
    where it is, and those functions, with why."""
    from dataclasses import replace

    from vexsim.bridge.runner import runner_source

    functions = runner.functions
    why = "is declared, but no file vexsim's build compiles defines it"
    undefined = {
        f.name: why for f in functions.functions if not f.defined and f.name not in defined
    }
    kept = replace(functions, functions=[f for f in functions.functions if f.name not in undefined])
    path = generated / "vexsim_route.cpp"
    text = runner_source(
        runner.project, runner.headers, kept, runner.chassis, stage, undefined, runner.library
    )
    _write_if_changed(path, text)
    return path, undefined


def _defined_names(tc: Toolchain, files: list[Path]) -> set[str]:
    """The functions ``files`` (objects and libraries) define, by qualified name."""
    result = _run([_tool(tc, "nm"), "--defined-only", "-C", *map(str, files)])
    names = set()
    for line in result.stdout.splitlines():
        parts = line.split(maxsplit=2)
        if len(parts) == 3 and parts[1] in ("T", "W"):
            name = parts[2].split("(")[0].strip()
            if sys.platform == "darwin" and "(" not in parts[2]:
                name = name.removeprefix("_")  # a C function's symbol
            names.add(name)
    return names


_FUNCTION = re.compile(r"[0-9a-f]+ <(.+)>:$")  # in objdump's listing: where one starts
_SECTION = re.compile(r"RELOCATION RECORDS FOR \[(.+)\]:$")
_RELOCATION = re.compile(r"\s*[0-9a-f]+:?\s+\S*(?:R_|REL|ADDR)\S*\s+([^\s+-]+)")  # ...what it needs


def _may_call(tc: Toolchain, objs: list[Path], switched: list[Routine]) -> bool:
    """Whether autonomous() may get to one of the project's routines: something of its ``objs``
    calls one or takes its address (a selector's table), other than the routines themselves and
    opcontrol(), which has a button to try one. It's in what each function needs from other
    files, and each table."""

    def plain(symbol: str) -> str:  # without macOS's underscore, or a part of a function's name
        symbol = symbol.removeprefix("_") if sys.platform == "darwin" else symbol
        return symbol.split(".")[0]

    wanted = {r.symbol for r in switched}
    others = {r.renamed for r in switched} | {"opcontrol"}
    for obj in objs:
        needs = _run([_tool(tc, "nm"), "--undefined-only", str(obj)]).stdout.splitlines()
        if wanted.isdisjoint(plain(line.split()[-1]) for line in needs if line.strip()):
            continue
        code = _run([_tool(tc, "objdump"), "-dr", "--no-show-raw-insn", str(obj)])
        tables = _run([_tool(tc, "objdump"), "-r", str(obj)])
        if code.returncode or tables.returncode:
            return True  # (can't tell)
        for listing, where in ((code, _FUNCTION), (tables, _SECTION)):
            inside = None
            for line in listing.stdout.splitlines():
                if found := where.match(line):
                    inside = plain(found[1]) if where is _FUNCTION else found[1]
                elif (found := _RELOCATION.match(line)) and plain(found[1]) in wanted:
                    in_code = where is _SECTION and inside.startswith((".text", "__text"))
                    if inside not in others and not in_code:
                        return True
    return False


def _routine_files(switched: list[Routine], generated: Path) -> dict[str, Path]:
    """Write the headers of the routine switch (routines.py) for ``switched``, one for each
    file that defines some: {source, relative to the project: its header}."""
    by_source: dict[str, list[Routine]] = {}
    for routine in switched:
        by_source.setdefault(routine.source, []).append(routine)
    first = {}
    for rel, defined in by_source.items():
        header = generated / "routines" / f"{rel}.h"
        _write_if_changed(header, routines.rename_header(defined))
        first[rel] = header
    return first


def _unswitchable(message: str, switched: list[Routine]) -> dict[str, str]:
    """Routines a failed link says the switch can't take: the definition vexsim found isn't
    compiled (the name the switch calls it by is undefined), or another file defines it
    too (two definitions of its own name)."""
    why = {}
    for routine in switched:
        symbol, name = re.escape(routine.symbol), re.escape(routine.name)
        twice = rf"(multiple definition of|duplicate symbol)[^\n]*({symbol}|{name}\(\))"
        if re.search(rf"vexsim_routine_{symbol}\b", message):
            why[routine.name] = "has no definition that vexsim's build compiles"
        elif re.search(twice, message):
            why[routine.name] = "is defined in more than one place"
    return why
