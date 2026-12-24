"""PROS CPU accounting, response-time estimates and deterministic cost replay.

Timing is diagnostic only. To charge a run, record a table first, then pass
that table to a fresh host. Its scheduler never reads a CPU clock in replay.
"""

from __future__ import annotations

import csv
import json
import math
import statistics
from pathlib import Path

import numpy as np

KEYS = ("trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3")
ADVICE = (
    "Use spare CPU for localization particles and beams up to the sensors' 33 ms "
    "cadence, precomputation and logging. Heavier control laws or loops faster than "
    "the sensors' 10 ms updates seldom help."
)


def options(parser, *, run=False):
    parser.add_argument(
        "--cpu",
        choices=("off", "measure", "charge"),
        default="off",
        help="profile PROS tasks or replay a previously recorded CPU table",
    )
    parser.add_argument(
        "--cpu-costs", help="CPU JSON recorded by --cpu measure (required for charge)"
    )
    parser.add_argument("--cpu-session", help="calibration session with a V5 CPU test")
    parser.add_argument(
        "--cpu-factor", type=float, help="assume this Brain/host ratio (uncalibrated)"
    )
    if run:
        parser.add_argument("--cpu-out", help="write the profile and replayable costs as JSON")
    else:
        parser.add_argument(
            "--cpu-budget", type=float, default=60, help="total utilization limit in percent"
        )
        parser.add_argument(
            "--cpu-epsilon", type=float, default=0.1, help="near-best localization tolerance (in)"
        )
        parser.add_argument(
            "--cpu-control-ms", type=float, default=2, help="control response limit (ms)"
        )


def brain_times(folder):
    from vexsim.calibration.session import Session

    session = Session.open(folder)
    for _, log in reversed(session.logs("cpu")):
        if (
            session.practice
            or log.info.get("cpu_source") != "v5"
            or log.info.get("ended") != "finished"
        ):
            continue
        try:
            times = {k: float(log.info["cpu_" + k]) for k in KEYS}
        except (KeyError, ValueError):
            continue
        if all(math.isfinite(v) and v > 0 for v in times.values()):
            return times
    raise ValueError("the session has no complete, enabled CPU test from a V5 Brain")


def config(args):
    mode = args.cpu
    if mode == "off":
        if (
            args.cpu_costs
            or args.cpu_factor is not None
            or args.cpu_session
            or getattr(args, "cpu_out", None)
        ):
            raise ValueError("select --cpu measure or --cpu charge first")
        return None
    for key in ("cpu_epsilon", "cpu_budget", "cpu_control_ms"):
        value = getattr(args, key, 1)
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{key} must be nonnegative and finite")
    if mode == "charge":
        if not args.cpu_costs or args.cpu_session or args.cpu_factor is not None:
            raise ValueError(
                "--cpu charge requires --cpu-costs FILE and uses only its recorded costs"
            )
        table = json.loads(Path(args.cpu_costs).read_text(encoding="utf-8"))
        costs = table.get("costs_us") if isinstance(table, dict) else None
        if not isinstance(costs, dict) or not costs:
            raise ValueError("expected a nonempty costs_us table")
        for key, values in costs.items():
            if (
                not key.isascii()
                or not key.isdecimal()
                or not 0 < int(key) < 2**32
                or not isinstance(values, list)
                or not values
                or any(type(v) is not int or not 0 <= v <= 60_000_000 for v in values)
            ):
                raise ValueError("invalid task ID or recorded cost in microseconds")
        return {"mode": mode, "costs": costs, "source": str(table.get("source", "recorded costs"))}
    if args.cpu_costs or (args.cpu_session and args.cpu_factor is not None):
        raise ValueError("measure with a session or an assumed factor, never a cost table")
    factor = args.cpu_factor
    if factor is not None and (not math.isfinite(factor) or factor <= 0):
        raise ValueError("CPU factor must be finite and positive")
    return {
        "mode": mode,
        "brain": brain_times(args.cpu_session) if args.cpu_session else None,
        "factor": factor,
    }


def scale(host, brain=None, factor=None):
    if brain:
        ratios = {k: brain[k] / host[k] for k in KEYS}
        values = list(ratios.values())
        return statistics.geometric_mean(values), min(values), max(values), ratios, "V5 session"
    if factor:
        return factor, factor, factor, {}, "uncalibrated assumption"
    return 25, 15, 35, {}, "uncalibrated estimate (PLAN.md)"


def p95(values):
    """The 95th percentile, as benchmarks, comparisons and sweeps have it (numpy's)."""
    return float(np.percentile(values, 95))


def responses(tasks):
    """Fixed-point interference bound using p95 slice costs and median periods."""
    periodic = [t for t in tasks if t["period_ms"]]
    for task in periodic:
        period = task["period_ms"]
        cost = task["brain_p95_ms"]
        others = [t for t in periodic if t is not task and t["priority"] >= task["priority"]]
        response = cost
        for _ in range(100):
            updated = cost + sum(
                math.ceil(response / t["period_ms"]) * t["brain_p95_ms"] for t in others
            )
            if updated == response:
                break
            response = updated
            if response > 1e6:
                break
        else:
            response = math.inf
        if response > 1e6:
            task.update(response_ms=None, reading_age_ms=None, overrun=True)
        else:
            task.update(
                response_ms=response, reading_age_ms=period + response, overrun=response > period
            )


def summarize(lines, duration_s, request):
    host = {}
    samples = {}
    for line in lines:
        if line.startswith("K "):
            _, key, value = line.split()
            host[key] = float(value)
        elif line.startswith("T "):
            _, number, priority, flag, *name = line.split(maxsplit=4)
            row = dict(
                id=int(number),
                name=name[0] if name else "task " + number,
                priority=int(priority),
                approximate=flag == "1",
            )
            slices = []
            samples[number] = row, slices
        else:
            slices.append(tuple(map(int, line.split())))
    replay = request["mode"] == "charge"
    factor, low, high, ratios, source = scale(host, request.get("brain"), request.get("factor"))
    if replay:
        factor = low = high = 1
        source = "recorded • " + request.get("source", "table")
    costs = {}
    tasks = []
    for number, (row, slices) in samples.items():
        starts, ns, calls = zip(*slices, strict=True)
        times = [n / 1e6 for n in ns]
        intervals = [(b - a) / 1000 for a, b in zip(starts, starts[1:], strict=False) if b > a]
        period = statistics.median(intervals) if len(intervals) >= 2 else None
        mean = statistics.mean(times)
        if not replay:
            costs[number] = [round(v * factor * 1000) for v in times]
        elif number not in request["costs"]:
            row["missing_cost"] = True
        util = sum(times) / (max(duration_s, 1e-6) * 10)
        row.update(
            slices=len(times),
            period_ms=period,
            period_p95_ms=p95(intervals) if intervals else None,
            calls_per_s=sum(calls) / max(duration_s, 1e-6),
            mean_ms=mean,
            p95_ms=p95(times),
            max_ms=max(times),
            utilization_pct=util,
            brain_mean_ms=mean * factor,
            brain_low_ms=mean * low,
            brain_high_ms=mean * high,
            brain_p95_ms=p95(times) * factor,
            brain_pct=util * factor,
        )
        tasks.append(row)
    responses(tasks)
    return dict(
        mode=request["mode"],
        source=source,
        factor=factor,
        band=[low, high],
        ratios=ratios,
        host_kernels_us=host,
        duration_s=duration_s,
        tasks=tasks,
        total_pct=sum(t["brain_pct"] for t in tasks),
        costs_us=costs,
    )


def describe(profile):
    yield (
        f"Brain CPU ({profile['source']}, k={profile['factor']:.2f}, "
        f"range {profile['band'][0]:.2f}–{profile['band'][1]:.2f}), "
        f"total {profile['total_pct']:.2f}%"
    )
    yield (
        "  task • period/p95 • slice mean/p95/max ms • calls/s • "
        "Brain mean [band] ms • CPU • response/age ms"
    )
    for t in profile["tasks"]:

        def fmt(key, t=t):
            return f"{t[key]:.3f}" if t.get(key) is not None else "–"

        flags = (" OVERRUN" if t.get("overrun") else "") + (
            " approximate" if t["approximate"] else ""
        )
        if t.get("missing_cost"):
            flags += " no recorded cost"
        yield (
            f"  #{t['id']} {t['name']}  {fmt('period_ms')}/{fmt('period_p95_ms')}  "
            f"{fmt('mean_ms')}/{fmt('p95_ms')}/{fmt('max_ms')}  {t['calls_per_s']:.0f}  "
            f"{fmt('brain_mean_ms')} [{fmt('brain_low_ms')}, {fmt('brain_high_ms')}]  "
            f"{t['brain_pct']:.2f}%  {fmt('response_ms')}/{fmt('reading_age_ms')}{flags}"
        )


def write(path, profile):
    Path(path).write_text(
        json.dumps(profile, allow_nan=False, ensure_ascii=False, indent=1) + "\n", encoding="utf8"
    )


def limits(args):
    return {
        "budget": args.cpu_budget,
        "epsilon": args.cpu_epsilon,
        "control_ms": args.cpu_control_ms,
    }


def frontier(trials, *, asked=(), seeds=None, budget=60, epsilon=0.1, control_ms=2):
    """Minimize localization p95 and Brain utilization within a single task. ``asked`` are the
    (run, setting) pairs to compare, and ``seeds`` those each was to run (what's left out is
    taken from ``trials``). A setting is compared with the others only if all of its seeds gave
    a result: one that crashed on the hard ones looks its best."""
    seeds = {t["seed"] for t in trials} if seeds is None else set(seeds)
    groups = {pair: [] for pair in (*asked, *((t["run"], t["setting"]) for t in trials))}
    for t in trials:
        if t.get("error_in") is not None and math.isfinite(t["error_in"]):
            groups[t["run"], t["setting"]].append(t)
    points = []
    for (run, setting), rows in groups.items():
        if not rows:
            unknown = dict.fromkeys(("utilization_pct", "p95_in", "control_ms", "brain_ms"))
            points.append(
                dict(
                    run=run,
                    setting=setting,
                    **unknown,
                    within_budget=False,
                    trials=0,
                    asked=len(seeds),
                    complete=False,
                )
            )
            continue
        profiles = [r["profile"] for r in rows]
        periodic = [t for p in profiles for t in p["tasks"] if t["period_ms"]]
        mcl = [t for t in periodic if "mcl" in t["name"].lower()]
        # Every seed needs a known control response. An unbounded estimate
        # or a missing control loop cannot count as zero interference.
        responses_by_seed = [
            [
                t.get("response_ms")
                for t in p["tasks"]
                if t["period_ms"]
                and any(s in t["name"].lower() for s in ("motion", "control", "autonomous"))
            ]
            for p in profiles
        ]
        worst = (
            max(max(seed) for seed in responses_by_seed)
            if all(seed and None not in seed for seed in responses_by_seed)
            else None
        )
        utilization = statistics.mean(p["total_pct"] for p in profiles)
        complete = seeds <= {r["seed"] for r in rows}
        eligible = (
            complete
            and utilization <= budget
            and worst is not None
            and worst < control_ms
            and not any(t.get("missing_cost") for p in profiles for t in p["tasks"])
        )
        points.append(
            dict(
                run=run,
                setting=setting,
                utilization_pct=utilization,
                p95_in=p95([t["error_in"] for t in rows]),
                control_ms=worst,
                brain_ms=statistics.mean(t["brain_mean_ms"] for t in mcl)
                if mcl
                else max((t["brain_mean_ms"] for t in periodic), default=0),
                within_budget=eligible,
                trials=len(rows),
                asked=len(seeds),
                complete=complete,
            )
        )
    for point in points:
        point.update(front=False, cheapest_near_best=False, best_in_budget=False)
    for point in (p for p in points if p["complete"]):
        group = [p for p in points if p["run"] == point["run"] and p["complete"]]
        point["front"] = not any(
            p["utilization_pct"] <= point["utilization_pct"]
            and p["p95_in"] <= point["p95_in"]
            and (p["utilization_pct"] < point["utilization_pct"] or p["p95_in"] < point["p95_in"])
            for p in group
        )
        threshold = min(p["p95_in"] for p in group) + epsilon
        point["cheapest_near_best"] = (
            min(
                (p for p in group if p["p95_in"] <= threshold),
                key=lambda p: (p["utilization_pct"], p["p95_in"]),
            )
            is point
        )
        point["best_in_budget"] = (
            min(
                (p for p in group if p["within_budget"]),
                key=lambda p: (p["p95_in"], p["utilization_pct"]),
                default=None,
            )
            is point
        )
    return points


def summary_lines(result):
    if not result:
        return []
    lines = [
        f"Brain CPU • {result['source']} • {result['budget']}% budget, "
        f"control R < {result['control_ms']} ms, ε={result['epsilon']} in"
    ]
    for p in result["points"]:
        flags = [
            text
            for key, text in (
                ("front", "front"),
                ("cheapest_near_best", "cheapest near best"),
                ("best_in_budget", "best in budget"),
            )
            if p[key]
        ]
        if not p["complete"]:
            flags = [f"not compared: {p['trials']} of its {p['asked']} seeds gave a result"]
        if not p["trials"]:
            lines.append(f"  {p['run']} / {p['setting']}  " + flags[0])
            continue
        control = f"{p['control_ms']:.3f}" if p["control_ms"] is not None else "unknown"
        lines.append(
            f"  {p['run']} / {p['setting']}  {p['brain_ms']:.3f} Brain ms  "
            f"{p['utilization_pct']:.2f}%  control R {control} ms  localization p95 "
            f"{p['p95_in']:.3f} in  " + ", ".join(flags)
        )
    if not any(p["best_in_budget"] for p in result["points"]):
        lines.append(
            "  No setting with every seed's result and a known control response met both limits."
        )
    lines.append(ADVICE)
    return lines


def write_trials(folder, trials, *, asked=(), seeds=None, budget=60, epsilon=0.1, control_ms=2):
    """Separate timing rows keep trials.csv byte-identical with profiling on and off. ``asked``
    and ``seeds`` as ``frontier`` has them: a trial that crashed left no profile to say it was
    run."""
    if not trials:
        return {}
    kwargs = dict(budget=budget, epsilon=epsilon, control_ms=control_ms)
    report = dict(
        source=trials[0]["profile"]["source"],
        points=frontier(trials, asked=asked, seeds=seeds, **kwargs),
        advice=ADVICE,
        **kwargs,
    )
    rows = []
    for trial in trials:
        for t in trial["profile"]["tasks"]:
            rows.append(
                dict(
                    run=trial["run"],
                    setting=trial["setting"],
                    seed=trial["seed"],
                    **{"cpu_" + k: v for k, v in t.items()},
                )
            )
    with (Path(folder) / "cpu_trials.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row))
        )
        writer.writeheader()
        writer.writerows(rows)
    write(Path(folder) / "cpu.json", dict(**report, trials=trials))
    return report
