"""Summarize the four generations of the 38 logs from the Phase 25 sensor review."""

import argparse
import csv
from pathlib import Path

from vexsim.mcllog import MclLog
from vexsim.mclstats import TeamMap, used_residuals

GROUPS = {
    "1129_early": (99, 100, 101, 103, 104, 106, 108, 110),
    "1129_late": (
        113,
        119,
        121,
        123,
        126,
        128,
        129,
        130,
        135,
        136,
        137,
        138,
        140,
        152,
        154,
        155,
        156,
        157,
        158,
    ),
    "1130": (160, 161, 162, 163, 164, 165, 167, 168, 169),
    "1203": (1001, 1018),
}


def summarize(root):
    for group, logs in GROUPS.items():
        for n in logs:
            log = MclLog.read(root / f"mcl_log{n}.1239e")
            face = 68.0 if n <= 110 else 67.4
            row = used_residuals(log, TeamMap(face), check_heights=True)
            del row["truth_off_pct"]
            yield dict(group=group, log=n, stack_face=face, seconds=log.duration, **row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.output.open("w", newline="") as stream:
        for i, row in enumerate(summarize(args.logs)):
            if not i:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)


if __name__ == "__main__":
    main()
