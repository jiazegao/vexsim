"""How many times slower than this PC a Brain is, by a robot's MCL logs.

    python examples/scripts/brain_factor.py mcl_log1001.1239e mcl_log1018.1239e

A log says how long each of its updates took on the Brain (compute_ms), how many distance sensors
it used and whether it resampled. The six-bar program on FBLib follows the log's path here with
`--cpu measure`, and what its filter's updates take on this PC is fitted to the same two things.
Then each of the robot's updates is compared with what the like of it takes here.

The robot's time has the turns that other tasks had in it, which only ever add to it. So the median
over the updates is the estimate, the 10th percentile is nearer to those that nothing cut into, and
the mean, with all the turns counted as the filter's, is too much. It's only as good as the two
filters are alike: with a log of FBLib's own (its template writes one with a card in) they're the
same code, with one of the team's older filter they aren't.
"""

import argparse
import contextlib
import io
import json
import math
import tempfile
from pathlib import Path

import numpy as np

from vexsim.bridge.cpu import BAND, FACTOR
from vexsim.cli import main as vexsim
from vexsim.mcllog import SENSOR_FIELDS, MclLog

EXAMPLES = Path(__file__).parents[1]
USED = 0  # a sensor line's status
RUN = (
    "run", str(EXAMPLES / "robots" / "1239e_six_bar_cad_match.yaml"),
    "--program", str(EXAMPLES / "pros_projects" / "1239e_six_bar_fblib"),
    "--field", str(EXAMPLES / "fields" / "v5rc_override.yaml"),
    "--mode", "driver", "--curve", "15,20,1.05", "--env", "FBLIB_BRAKE=hold",
    "--headless", "--cpu", "measure",
)  # fmt: skip


def work(log):
    """What each update of a log had to do: 1, how many sensors it used, whether it resampled."""
    status = SENSOR_FIELDS.index("status")
    return np.array(
        [
            [1.0, sum(r[status] == USED for r in u.readings), u.stat("resampled")]
            for u in log.updates
        ]
    )


def replay(path, localize):
    """The log followed here: what each update of the program's filter had to do, and its ms."""
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
        said, out, card = io.StringIO(), Path(folder) / "cpu.json", Path(folder) / "card"
        card.mkdir()
        more = ("--follow", str(path), "--env", f"FBLIB_LOCALIZE={localize}")
        with contextlib.redirect_stdout(said):
            code = vexsim([*RUN, *more, "--sd", str(card), "--cpu-out", str(out)])
        if code or not out.is_file():
            raise SystemExit(f"the replay of {path.name} failed:\n{said.getvalue()}")
        profile = json.loads(out.read_text(encoding="utf-8"))
        did = work(MclLog.read(next(card.glob("mcl_log*"))))
    (costs,) = (t["slices"] for t in profile["costs"] if "MclTracking" in t["name"])
    took = np.array([cost[0] for cost in costs]) / profile["factor"] / 1000
    each = min(len(did), len(took))
    return did[:each], took[:each]


def factors(did, took, here_did, here_ms):
    """How many times what the like of it takes here each of a robot's updates took."""
    fit = np.linalg.lstsq(here_did, here_ms, rcond=None)[0]
    return took / (did @ fit)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("logs", type=Path, nargs="+")
    parser.add_argument(
        "--localize", choices=("left", "right", "on"), default="left",
        help="the route whose exclusion lines the robot's filter had (on: none)",
    )  # fmt: skip
    args = parser.parse_args(argv)
    logs = {}
    for path in args.logs:
        log = MclLog.read(path)
        took = np.array([u.stat("compute_ms") or math.nan for u in log.updates])
        if not np.isfinite(took).any():
            print(f"{path.name} doesn't say how long its updates took")
            continue
        logs[path] = work(log), took
    if not logs:
        return 1
    here = [replay(path, args.localize) for path in logs]
    here_did, here_ms = (np.concatenate(each) for each in zip(*here, strict=True))
    found = {}
    print(f"{'log':22} updates   used  ms on the Brain   here   times slower: 10%  median  mean")
    for (path, (did, took)), (_, ms) in zip(logs.items(), here, strict=True):
        known = np.isfinite(took)
        found[path] = factors(did[known], took[known], here_did, here_ms)
        low, middle = np.percentile(found[path], (10, 50))
        print(
            f"{path.name:22} {len(took):7}  {did[:, 1].mean():5.2f}  {took[known].mean():15.2f}  "
            f"{ms.mean():.3f}  {low:18.1f}  {middle:6.1f}  {found[path].mean():4.1f}"
        )
    each = np.concatenate(list(found.values()))
    low, middle = np.percentile(each, (10, 50))
    print(
        f"A Brain is about {middle:.0f} times slower than this PC at this, {low:.0f} to "
        f"{each.mean():.0f} (vexsim assumes {FACTOR:g}, {BAND[0]:g} to {BAND[1]:g})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
