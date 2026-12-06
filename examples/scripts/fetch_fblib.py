"""Get FBLib (https://github.com/jiazegao/FBLib) at the commit vexsim is tested with: the
head of its branch `claude/vexsim-integration`, which has its side of its use in vexsim
(examples/fblib/README.md).

    python examples/scripts/fetch_fblib.py [FOLDER]        (default: fblib)

Then, from that folder: `vexsim sweep Routes`, `vexsim bench sim/scenarios/turn_90.yaml`,
`vexsim ui` (its sim/README.md has the rest). vexsim's own tests of it run with
VEXSIM_FBLIB_DIR set to the folder (tests/test_fblib.py). It needs git and the network.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

REPO = "https://github.com/jiazegao/FBLib"
BRANCH = "claude/vexsim-integration"
COMMIT = "3efaf79ecf25e444201a92c224d12b703d31f21b"  # that branch, 2026-12-06


def git(folder: Path, *args: str) -> None:
    subprocess.run(["git", "-C", str(folder), *args], check=True)


def fetch(folder: Path, commit: str = COMMIT) -> Path:
    """FBLib at ``commit`` in ``folder`` (new, or empty)."""
    if folder.exists() and any(folder.iterdir()):
        raise SystemExit(f"{folder} isn't empty: give a new folder")
    folder.mkdir(parents=True, exist_ok=True)
    git(folder, "init", "--quiet")
    # its files as the repository has them, on Windows too (its configs and logs are compared)
    git(folder, "config", "core.autocrlf", "false")
    git(folder, "fetch", "--quiet", "--depth", "1", REPO, commit)
    git(folder, "checkout", "--quiet", "FETCH_HEAD")
    print(f"FBLib {commit[:7]} in {folder}")
    return folder


if __name__ == "__main__":
    fetch(Path(sys.argv[1] if len(sys.argv) > 1 else "fblib"))
