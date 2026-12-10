"""Get FBLib (https://github.com/jiazegao/FBLib) at the commit vexsim is tested with: one
on its `main`, which has its side of its use in vexsim (examples/fblib/README.md).

    python examples/scripts/fetch_fblib.py [FOLDER]           (default: fblib)
    python examples/scripts/fetch_fblib.py [FOLDER] --head    its main as it is now

Then, from that folder: `vexsim sweep Routes`, `vexsim bench sim/scenarios/turn_90.yaml`,
`vexsim route run . "Left 2 pin"`, `vexsim ui` (its sim/README.md has the rest).
vexsim's own tests of it run with VEXSIM_FBLIB_DIR set to the folder (tests/test_fblib.py):
CI runs them on the commit below, and on main's head too, to say when FBLib has moved on
from what vexsim is kept in step with. It needs git and the network.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO = "https://github.com/jiazegao/FBLib"
BRANCH = "main"
# on main since FBLib's pull request #5 was merged (as aa13f01, 2026-12-10), whose files are
# this commit's: #3's support for the simulator (on main as da5e129, 2026-12-09) and MCL's use of
# the distance sensors shown
COMMIT = "997be721794a37caed6b3dc836176b416887385f"


def git(folder: Path, *args: str) -> None:
    subprocess.run(["git", "-C", str(folder), *args], check=True)


def fetch(folder: Path, commit: str = COMMIT) -> Path:
    """FBLib at ``commit`` (or a branch's head, given its name) in ``folder`` (new, or
    empty)."""
    if folder.exists() and any(folder.iterdir()):
        raise SystemExit(f"{folder} isn't empty: give a new folder")
    folder.mkdir(parents=True, exist_ok=True)
    git(folder, "init", "--quiet")
    # its files as the repository has them, on Windows too (its configs and logs are compared)
    git(folder, "config", "core.autocrlf", "false")
    git(folder, "fetch", "--quiet", "--depth", "1", REPO, commit)
    git(folder, "checkout", "--quiet", "FETCH_HEAD")
    done = subprocess.run(
        ["git", "-C", str(folder), "rev-parse", "--short", "HEAD"],
        check=True, capture_output=True, text=True,
    )  # fmt: skip
    print(f"FBLib {done.stdout.strip()} in {folder}")
    return folder


if __name__ == "__main__":
    given = [arg for arg in sys.argv[1:] if arg != "--head"]
    fetch(Path(given[0] if given else "fblib"), BRANCH if "--head" in sys.argv else COMMIT)
