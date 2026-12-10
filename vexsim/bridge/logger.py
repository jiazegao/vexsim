"""vexsim's logger (bridge/cpp/logger): the two files a PROS project needs to log what its
robot's devices read, for vexsim. They're the same in every project; ``vexsim logger add``
copies them in, and the calibration routine comes with them. calibration/log.py reads the
logs they write."""

from __future__ import annotations

import re
from pathlib import Path

LOGGER_DIR = Path(__file__).parent / "cpp" / "logger"
# where each file goes in a project, and where vexsim keeps it
FILES = (
    ("include/vexsim_log.hpp", LOGGER_DIR / "include" / "vexsim_log.hpp"),
    ("src/vexsim_log.cpp", LOGGER_DIR / "src" / "vexsim_log.cpp"),
)
# What a project's src/main.cpp adds to log, as `vexsim logger add` prints it; and for a
# LemLib project, with LemLib's pose (the autonomous check needs a pose of the code's), as
# the calibration guide's section 8.1 has it
MAIN_CPP = """\
#include "vexsim_log.hpp"
void autonomous() {
    vexsim_log::start("my routine");  // finds every device, logs it every 10 ms
    ...
    vexsim_log::stop();  // or it saves itself when autonomous ends
}
"""
MAIN_CPP_LEMLIB = """\
#include "vexsim_log.hpp"

void initialize() {
    // ... your code, then: LemLib's pose, logged with everything else
    vexsim_log::pose("lemlib", [] {
        lemlib::Pose p = chassis.getPose();
        return vexsim_log::Pose{p.x, p.y, p.theta};
    });
}

void autonomous() {
    vexsim_log::start("Left 40");  // the routine's name: vexsim runs left40()
    left40();
    vexsim_log::stop();  // or it saves itself when autonomous ends
}
"""
_CODE = (".c", ".cc", ".cpp", ".h", ".hpp")
_STARTS = re.compile(r"\bvexsim_log::start\s*\(")


def logger_files(project: str | Path) -> list[tuple[Path, str]]:
    """Where the logger's files go in ``project``, and what they hold."""
    return [(Path(project) / rel, source.read_text(encoding="utf-8")) for rel, source in FILES]


def file_state(path: Path, text: str) -> str:
    """Whether ``path`` is missing ("new"), holds ``text`` ("same") or something else."""
    if not path.is_file():
        return "new"
    return "same" if path.read_text(encoding="utf-8", errors="replace") == text else "different"


def starts_a_log(project: str | Path) -> bool:
    """Whether the project's code (its src/, but the logger's own file) calls
    ``vexsim_log::start``: without that, the logger logs nothing."""
    src = Path(project) / "src"
    for path in sorted(src.rglob("*")) if src.is_dir() else []:
        if path.suffix not in _CODE or path.name == "vexsim_log.cpp" or not path.is_file():
            continue
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        if _STARTS.search(text):
            return True
    return False


def add_logger(project: str | Path) -> list[tuple[Path, str]]:
    """Copy the logger into ``project``; each file, and whether it was "new", "updated" or
    already the "same"."""
    out = []
    for path, text in logger_files(project):
        state = file_state(path, text)
        if state != "same":
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8", newline="\n")
        out.append((path, "updated" if state == "different" else state))
    return out
