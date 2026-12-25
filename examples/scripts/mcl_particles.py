"""How many particles team 1239E's MCL needs, and what they cost on a Brain.

    vexsim sweep "1239E six-bar on FBLib: MCL particles" --out RESULTS
    vexsim sweep "1239E six-bar on FBLib: MCL particles" --out RESULTS --seeds 5 --cpu measure
    python examples/scripts/mcl_particles.py RESULTS --keep docs/benchmarks/mcl_particles

The first is the accuracy, over many seeds, and the second what each setting costs, for which a few
do. This says which settings' errors differ for sure, seed by seed, and which fit a Brain's time
at 15, 25 and 35 times this PC's. `--keep` saves what that takes, a few numbers a trial, so that
once a Brain is measured nothing has to run again:

    python examples/scripts/mcl_particles.py --cpu-factor 28      (or --cpu-session FOLDER)
"""

import argparse
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np

from vexsim.bench.stats import mcnemar, t_quantile
from vexsim.bridge import cpu

KEPT = Path(__file__).parents[2] / "docs" / "benchmarks" / "mcl_particles"
ERRORS = {"mean_in": "through the run", "final_in": "at the end"}
COLUMNS = ("variation", "seed", *ERRORS, "max_in", "lost")
NEEDS = (
    "name",
    "priority",
    "period_ms",
    "alive_s",
    "mean_ms",
    "p95_ms",
    "utilization_pct",
    "work_ms",
)
CLOSE_IN = 0.1  # settings this close are as good as each other (vexsim sweep's --cpu-epsilon)
TOTAL_PCT, CONTROL_MS = 60, 2  # what a setting may take (its --cpu-budget and --cpu-control-ms)


def read(folders):
    """Trials by (setting, seed), and the measured ones' profiles, from sweeps' results or from
    what --keep saved. A trial that was run twice went the same way twice."""
    trials, profiles = {}, []
    for folder in folders:
        found = [folder] if (folder / "trials.csv").is_file() else sorted(folder.glob("*/"))
        for each in found:
            if not (each / "trials.csv").is_file():
                continue
            with (each / "trials.csv").open(encoding="utf-8", newline="") as stream:
                for row in csv.DictReader(stream):
                    key = int(row["variation"].rpartition("=")[2]), int(row["seed"])
                    row = {k: row[k] for k in COLUMNS[2:]}
                    if trials.setdefault(key, row) != row:
                        raise SystemExit(f"{each}: seed {key[1]} with {key[0]} went another way")
            if (each / "cpu.json").is_file():
                held = json.loads((each / "cpu.json").read_text(encoding="utf-8"))
                profiles += [
                    (int(str(t["setting"]).rpartition("=")[2]), t["seed"], t["profile"])
                    for t in held["trials"]
                ]
    if not trials:
        raise SystemExit("no sweep's results there")
    return trials, profiles


def keep(folder, trials, profiles):
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "trials.csv").open("w", encoding="utf-8", newline="\n") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(COLUMNS)
        writer.writerows([*key, *row.values()] for key, row in sorted(trials.items()))

    def short(value):
        return float(f"{value:.6g}") if isinstance(value, float) else value

    held = []
    for setting, seed, p in sorted(profiles, key=lambda p: p[:2]):
        tasks = [{k: short(t[k]) for k in NEEDS} for t in p["tasks"]]
        kernels = {k: short(v) for k, v in p["host_kernels_us"].items()}
        profile = {"factor": p["factor"], "host_kernels_us": kernels, "tasks": tasks}
        held.append({"setting": setting, "seed": seed, "profile": profile})
    lines = ",\n".join(json.dumps(t, separators=(",", ":")) for t in held)
    (folder / "cpu.json").write_text(f'{{"trials": [\n{lines}\n]}}\n', "utf-8", newline="\n")


def accuracy(trials):
    """Each setting's errors, and which settings differ: seed by seed, as the same seed puts every
    setting through the same noise. Returns them from the most accurate through the run on, and
    the pairs of them of which the first is known to be worse than the second."""
    settings = sorted({setting for setting, _ in trials})
    seeds = sorted(set.intersection(*({s for p, s in trials if p == each} for each in settings)))
    n = len(seeds)
    errors = {
        what: {p: np.array([float(trials[p, s][what]) for s in seeds]) for p in settings}
        for what in ERRORS
    }
    lost = {p: np.array([trials[p, s]["lost"] == "True" for s in seeds]) for p in settings}
    picks = np.random.default_rng(0).integers(0, n, (2000, n))
    print(f"{n} seeds a setting. How far off the code's position is (in), with 95% intervals:")
    print(
        "particles   through the run    at the end   95% end within   over 6 in off at some point"
    )
    for p in settings:
        through, end = (errors[what][p] for what in ERRORS)
        low, high = np.percentile(np.percentile(end[picks], 95, axis=1), (2.5, 97.5))
        print(
            f"{p:9}   {through.mean():.2f} ± {half(through):.2f}       {end.mean():.2f} ± "
            f"{half(end):.2f}   {np.percentile(end, 95):.1f} ({low:.1f} to {high:.1f})   "
            f"{lost[p].sum()} of {n}"
        )
    pairs = list(itertools.combinations(settings, 2))
    print("The first less the second, seed by seed (all of a column hold at once 19 times in 20):")
    worse = set()
    for a, b in pairs:
        differ, said = [], []
        for what in ERRORS:
            d = errors[what][a] - errors[what][b]
            if abs(d.mean()) > half(d, len(pairs)):
                differ.append(d.mean())
            said.append(verdict(d, len(pairs)))
        only_a, only_b = int((lost[a] & ~lost[b]).sum()), int((lost[b] & ~lost[a]).sum())
        surely = mcnemar(only_a, only_b) < 0.05 / len(pairs)
        if surely:
            differ.append(only_a - only_b)
        said.append(
            f"only one over 6 in {only_a} and {only_b} times, "
            + ("they differ" if surely else "no telling")
        )
        print(f"  {a:4} – {b:<4}  " + ";  ".join(said))
        worse |= {(a, b) if more > 0 else (b, a) for more in differ}
    return sorted(settings, key=lambda p: errors["mean_in"][p].mean()), worse


def verdict(d, tests):
    """What the differences between two settings, seed by seed, say of their means."""
    wide = half(d, tests)
    if abs(d.mean()) > wide:
        told = "they differ"
    elif abs(d.mean()) + wide < CLOSE_IN:
        told = f"alike to {CLOSE_IN} in"
    else:  # seeds for a difference of that much to show 4 times in 5
        z = t_quantile(1 - 0.025 / tests, 1e6) + t_quantile(0.8, 1e6)
        told = f"no telling: {math.ceil((z * d.std(ddof=1) / CLOSE_IN) ** 2)} seeds would"
    return f"{d.mean():+.2f} ± {wide:.2f}, {told}"


def half(v, tests=1):
    """Half the width of the mean's 95% interval, or of one of so many that all hold together."""
    return t_quantile(1 - 0.025 / tests, len(v) - 1) * v.std(ddof=1) / math.sqrt(len(v))


def budget(trials, profiles, args, ranked, worse):
    """What each setting takes of a Brain that's so many times slower than this PC, and which one
    is the best that fits (and which with fewer particles isn't known to be worse)."""
    brain = cpu.brain_times(args.cpu_session) if args.cpu_session else None

    def at(factor):
        """Each setting's point, from the fewest particles on, and the factor (a session's own)."""
        rows = []
        for setting, seed, p in profiles:
            k = factor or cpu.scale(p["host_kernels_us"], brain)[0]
            row = {"run": "", "setting": setting, "seed": seed, "profile": cpu.at_factor(p, k)}
            rows.append(row | {"error_in": float(trials[setting, seed]["final_in"])})
        k = factor or float(np.median([row["profile"]["factor"] for row in rows]))
        points = cpu.frontier(rows, budget=TOTAL_PCT, control_ms=CONTROL_MS)
        return k, sorted(points, key=lambda p: p["setting"])

    print(
        f"The Brain's time, by {len(profiles)} measured trials. It fits under {TOTAL_PCT}% if the "
        f"control loop's work is always done within {CONTROL_MS} ms:"
    )
    print("times slower  particles   an update   all tasks   control done within")
    for factor in args.cpu_factor or ([None] if brain else [cpu.BAND[0], cpu.FACTOR, cpu.BAND[1]]):
        k, points = at(factor)
        for p in points:
            control = "never" if p["control_ms"] is None else f"{p['control_ms']:.2f} ms"
            print(
                f"{k:12.4g}  {p['setting']:9}  {p['brain_ms']:7.2f} ms  "
                f"{p['utilization_pct']:8.1f}%   {control:>10}"
                + ("" if p["within_budget"] else "   too much")
            )
        fits = [p["setting"] for p in points if p["within_budget"]]
        if not fits:
            print(" " * 14 + "-> none fits")
            continue
        best = next(p for p in ranked if p in fits)
        others = [str(p) for p in fits if p < best and (p, best) not in worse]
        print(
            " " * 14
            + f"-> {best} is the best that fits"
            + (f" ({', '.join(others)} not known to be worse)" if others else "")
        )
    reach, still = {}, set(ranked)
    for factor in range(1, 101):
        still &= {p["setting"] for p in at(factor)[1] if p["within_budget"]}
        reach |= dict.fromkeys(still, factor)
        if not still:
            break
    print(
        "Each fits a Brain up to so many times slower: "
        + ", ".join(f"{p} particles {reach.get(p, 0)}" for p in sorted(ranked))
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("results", type=Path, nargs="*", help=f"(default: {KEPT})")
    parser.add_argument("--keep", type=Path, help="save what this needs of them there")
    parser.add_argument("--cpu-factor", type=float, action="append", help="a Brain's (repeatable)")
    parser.add_argument("--cpu-session", help="calibration session with a V5 CPU test")
    args = parser.parse_args(argv)
    trials, profiles = read(args.results or [KEPT])
    if args.keep:
        keep(args.keep, trials, profiles)
    ranked, worse = accuracy(trials)
    if profiles:
        budget(trials, profiles, args, ranked, worse)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
