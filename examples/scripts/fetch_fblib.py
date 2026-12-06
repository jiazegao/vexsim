"""Get FBLib (https://github.com/jiazegao/FBLib) as vexsim runs it: the commit named below,
with the patches in examples/fblib/patches applied on top (FBLib's side of its use in
vexsim, until its own repository has them: examples/fblib/README.md).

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
# its pull request's branch (claude/vex-v5-library-structure-gdvmis), 2026-12-05
COMMIT = "7898e3f5e316ee71d38ce289d37b7c8c6a287055"
PATCHES = Path(__file__).resolve().parent.parent / "fblib" / "patches"


def git(folder: Path, *args: str) -> None:
    subprocess.run(["git", "-C", str(folder), *args], check=True)


def fetch(folder: Path) -> Path:
    """FBLib at ``COMMIT`` in ``folder`` (new, or empty), with the patches applied."""
    if folder.exists() and any(folder.iterdir()):
        raise SystemExit(f"{folder} isn't empty: give a new folder")
    folder.mkdir(parents=True, exist_ok=True)
    git(folder, "init", "--quiet")
    # its files as the repository has them, on Windows too: the patches are in its line endings
    git(folder, "config", "core.autocrlf", "false")
    git(folder, "fetch", "--quiet", "--depth", "1", REPO, COMMIT)
    git(folder, "checkout", "--quiet", "FETCH_HEAD")
    patches = sorted(PATCHES.glob("*.patch"))
    for patch in patches:
        git(folder, "apply", "--whitespace=nowarn", str(patch))
    print(f"FBLib {COMMIT[:7]} in {folder}" + (f", with {len(patches)} patches" if patches else ""))
    return folder


if __name__ == "__main__":
    fetch(Path(sys.argv[1] if len(sys.argv) > 1 else "fblib"))
