"""PROS CPU accounting, response-time estimates and deterministic cost replay.

Timing is diagnostic only. To charge a run, record a table first, then pass that table to a
fresh host. Its scheduler never reads a CPU clock in replay (cpp/runtime/scheduler.cpp).

A *slice* is the work a task does between two waits. A cost table has each recorded task's
slices by its name, in Brain microseconds, and how much of each was gone at its PROS calls; and
how many of its waits are one time round its loop.
"""

from __future__ import annotations

import csv
import json
import math
import re
import statistics
from functools import lru_cache
from pathlib import Path

import numpy as np

KEYS = ("trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3")
PROTOCOL = "3"  # the robot host's accounting this reads (cpp/runtime/scheduler.cpp: cpu_init)
FACTOR, BAND = 25.0, (15.0, 35.0)  # assumed: how many times slower than the PC a Brain is
LOOP = 8  # the most waits a task's loop is looked for with
ADVICE = (
    "Use spare CPU for localization particles and beams up to the sensors' 33 ms "
    "cadence, precomputation and logging. Heavier control laws or loops faster than "
    "the sensors' 10 ms updates seldom help."
)
# where a factor came from, where it was told (--cpu-session, --cpu-factor)
FROM_SESSION, FROM_FACTOR = "V5 session", "uncalibrated assumption"
RECORD = "record one with vexsim run --cpu measure --cpu-out FILE"


def options(parser, *, run=False, saved=False):
    """The ``--cpu`` options. ``saved``: a sweep's, whose saved runs may each ask for their own:
    they do unless it's given, ``off`` among them."""
    asked = "profile PROS tasks or replay a previously recorded CPU table"
    if saved:
        asked += ", for every run; off: neither (default: as each saved run asks)"
    parser.add_argument(
        "--cpu",
        choices=("off", "measure", "charge"),
        default=None if saved else "off",
        help=asked,
    )
    parser.add_argument(
        "--cpu-costs", help="CPU JSON recorded by --cpu measure (required for charge)"
    )
    parser.add_argument("--cpu-session", help="calibration session with a V5 CPU test")
    parser.add_argument(
        "--cpu-factor",
        type=float,
        help="assume this Brain/host ratio (uncalibrated); with charge, scale the recorded "
        "costs to it",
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
    """What the command's ``--cpu`` options ask of a run's host (None: nothing), its files read."""
    asked = chosen(args)
    return None if asked is None else request(**asked)


def chosen(args) -> dict | None:
    """What the command's ``--cpu`` options say, as ``request`` takes it (None: ``--cpu off``, or
    none given). Raises ValueError for options that don't go together; no file is read."""
    if args.cpu in (None, "off"):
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
    asked = {
        "mode": args.cpu,
        "costs": args.cpu_costs,
        "session": args.cpu_session,
        "factor": args.cpu_factor,
    }
    _go_together(**asked)
    return asked


def _go_together(mode, costs, session, factor) -> None:
    if factor is not None and (not math.isfinite(factor) or factor <= 0):
        raise ValueError("CPU factor must be finite and positive")
    if mode == "charge":
        if not costs or session:
            raise ValueError(
                "--cpu charge requires --cpu-costs FILE, and takes no --cpu-session: its costs "
                "are the recording's"
            )
    elif costs or (session and factor is not None):
        raise ValueError("measure with a session or an assumed factor, never a cost table")


def request(mode, costs=None, session=None, factor=None) -> dict:
    """What a run's host is asked for (``CppProgram(cpu=...)``): its tasks timed (``measure``;
    ``session`` or ``factor`` say how slow a Brain is), or charged with a recording's ``costs``.
    Reads the files named; raises ValueError (or OSError) for one it can't use."""
    _go_together(mode, costs, session, factor)
    if mode == "charge":
        return charge(read_table(costs), factor)
    brain = brain_times(session) if session else None
    return {"mode": mode, "brain": brain, "factor": factor}


def read_table(path):
    """The cost table in a CPU JSON file, checked; ValueError says what to do about any other."""
    name = Path(path).name
    try:
        table = json.loads(Path(path).read_text(encoding="utf-8"))
    except ValueError as exc:
        raise ValueError(f"{name} isn't a CPU JSON file: {exc}") from None
    if not isinstance(table, dict):
        raise ValueError(f"{name} isn't a CPU JSON file")
    if "trials" in table:
        raise ValueError(
            f"{name} is a benchmark's or a sweep's, of many runs, and a replay takes one run's: "
            f"{RECORD}"
        )
    if "costs_us" in table:  # before it had names, marks and what it was made from
        raise ValueError(
            f"{name} was recorded by an older vexsim. It doesn't say which program its costs are "
            f"of, or where in a task's work they come, and a busy PC could make them many times "
            f"too long: {RECORD}"
        )
    costs, made_from = table.get("costs"), table.get("made_from")
    if (
        not isinstance(costs, list)
        or not costs
        or not isinstance(made_from, dict)
        or not isinstance(made_from.get("settings", {}), dict)
    ):
        raise ValueError(f"{name} has no recorded costs: {RECORD}")
    if not all(_is_task(task) for task in costs):
        raise ValueError(f"{name} has a task or a recorded cost that isn't one: {RECORD}")
    band = table.get("band")
    numbers = [table.get("factor"), *(band if isinstance(band, list) else [])]
    if len(numbers) != 3 or not all(_positive(n) for n in numbers):
        raise ValueError(f"{name} doesn't say how much slower than the PC it takes a Brain to be")
    return {**table, "file": name}


def _positive(number) -> bool:
    return type(number) in (int, float) and math.isfinite(number) and number > 0


def _is_task(task) -> bool:
    return (
        isinstance(task, dict)
        and isinstance(task.get("name"), str)
        and len(task["name"].splitlines()) <= 1
        and type(task.get("loop")) is int
        and 1 <= task["loop"] <= LOOP
        and isinstance(task.get("slices"), list)
        and bool(task["slices"])
        and all(_is_slice(cost) for cost in task["slices"])
    )


def _is_slice(cost) -> bool:
    """[total, call, spent, call, spent...]: whole microseconds, the marks in order. A call is the
    nth of its kind: n, for a mutex taken 1,000,000 + n and for one given 2,000,000 + n."""
    if not isinstance(cost, list) or len(cost) % 2 == 0 or any(type(n) is not int for n in cost):
        return False
    total, calls, spent = cost[0], cost[1::2], cost[2::2]
    kinds = [
        [c for c in calls if c // 1_000_000 == kind] for kind in {c // 1_000_000 for c in calls}
    ]
    in_order = all(of == sorted(set(of)) for of in kinds) and spent == sorted(spent)
    return (
        in_order
        and 0 <= total <= 60_000_000
        and all(c > 0 for c in calls)
        and (not spent or (spent[0] >= 0 and spent[-1] <= total))
    )


def charge(table, factor=None):
    """What a run needs to replay ``table``, its costs scaled to another ``factor`` if given."""
    recorded, (low, high) = table["factor"], table["band"]
    costs = table["costs"]
    if factor is not None and factor != recorded:
        costs = _scaled(costs, factor / recorded)
    # A task that goes on after its last recorded slice costs what that did each time (the
    # scheduler's find_cost). It may be an odd one, so its median one comes after it
    costs = [
        {**task, "slices": [*task["slices"], statistics.median_low(task["slices"])]}
        for task in costs
    ]
    factor = factor or recorded
    return {
        "mode": "charge",
        "costs": costs,
        "source": str(table.get("source", "")),
        "factor": factor,
        "band": [low, high] if low <= factor <= high else [factor, factor],
        "made_from": table["made_from"],
        "file": table.get("file", "the cost table"),
    }


def _scaled(costs, by):
    """Recorded costs ``by`` times as long: the times of their slices and marks."""
    return [
        {
            **task,
            "slices": [
                [n if k % 2 else round(n * by) for k, n in enumerate(cost)]
                for cost in task["slices"]
            ],
        }
        for task in costs
    ]


@lru_cache(maxsize=64)
def _digest(path: str, changed: int, size: int) -> str:
    import hashlib

    return hashlib.blake2b(Path(path).read_bytes(), digest_size=6).hexdigest()


def built(executable) -> dict[str, str]:
    """Which program an executable of ``vexsim build`` is, and which build of it: the project's
    folder's name, and a digest that changes with the code (its own, or vexsim's)."""
    path = Path(executable)
    name, _, place = path.parent.name.rpartition("-")
    ours = len(place) == 16 and all(c in "0123456789abcdef" for c in place)
    at = path.stat()
    return {
        "program": name if ours else path.parent.name,
        "build": _digest(str(path), at.st_mtime_ns, at.st_size),
    }


def refusal(request, executable) -> str | None:
    """Why this program can't be charged with the request's costs: they're another's."""
    if not request or request["mode"] != "charge":
        return None
    made_from, now = request["made_from"], built(executable)
    if any(made_from.get(key) == now[key] for key in ("program", "build")):
        return None
    return (
        f"{request['file']} was recorded from {made_from.get('program') or 'an unnamed program'}, "
        f"and this is {now['program']}: {RECORD}"
    )


def differences(table_from, now) -> list[str]:
    """What else has changed since a table was recorded, in words: the costs may have too."""
    found = []
    if table_from.get("build") != now["build"]:
        found.append("the program was another build")
    if table_from.get("robot") != now["robot"]:
        found.append("the robot was another")
    if table_from.get("mode") != now["mode"]:
        found.append(f"the mode was {table_from.get('mode')}")
    before, after = table_from.get("settings") or {}, now["settings"]
    for key in sorted({*before, *after}):
        if before.get(key) != after.get(key):
            was = f"was {before[key]}" if key in before else "wasn't set"
            found.append(f"{key} {was if len(was) <= 60 else 'was another'}")
    return found


def scale(host, brain=None, factor=None):
    if brain:
        ratios = {k: brain[k] / host[k] for k in KEYS}
        values = list(ratios.values())
        return statistics.geometric_mean(values), min(values), max(values), ratios, FROM_SESSION
    if factor:
        return factor, factor, factor, {}, FROM_FACTOR
    return FACTOR, *BAND, {}, "uncalibrated estimate (PLAN.md)"


def p95(values):
    """The 95th percentile, as benchmarks, comparisons and sweeps have it (numpy's)."""
    return float(np.percentile(values, 95))


def response(task, others, times=1.0):
    """How long after its release the task's work can take to be done (ms), with the costs
    ``times`` as long; None if the processor is never done with it. By fixed-point iteration: a
    task of a higher priority goes first, and an equal has a tick (1 ms) for each of the task's
    turns."""
    own = task["work_ms"] * times
    rows = [(t["priority"], t["period_ms"], t["work_ms"] * times) for t in others if t["work_ms"]]
    found = own
    for _ in range(1000):
        due = [(p, math.ceil(found / period), work) for p, period, work in rows]  # (how often)
        first = own + sum(n * work for p, n, work in due if p > task["priority"])
        equal = [(n, work) for p, n, work in due if p == task["priority"]]
        # A turn is over with its tick. It begins late in one that has the end of an equal's work,
        # so the task may need more of them than it has ticks of work
        turns, needed = 0, math.ceil(first)
        while needed > turns:
            turns = needed
            ends = ((min(n, turns // work), work if work <= 1 else work % 1) for n, work in equal)
            needed = math.ceil(first + sum(n * end for n, end in ends))
        updated = first + sum(min(n * work, turns) for n, work in equal)
        if updated == found:
            return found
        found = updated
        if found > 1e6:
            break
    return None


def responses(tasks, band=(1.0, 1.0)):
    """Each periodic task's response, reading age and whether it overruns its period, from what
    the tasks alive with it (their ``alive_s``) ask for at the worst moment of its life; and with
    costs at the ends of ``band``."""
    lives = [(*t.get("alive_s", (0, 0)), t) for t in tasks if t["period_ms"]]
    # The most of them are alive as one begins. (One that begins as another ends comes after it)
    together = {
        at: [t for began, ended, t in lives if began <= at < ended or at == began]
        for at, _, _ in lives
    }
    for began, ended, task in lives:
        groups = [
            [t for t in alive if t is not task]
            for at, alive in together.items()
            if began <= at < ended or at == began
        ]

        def worst(times, task=task, groups=groups):
            found = [response(task, others, times) for others in groups]
            return None if None in found else max(found)

        found = worst(1.0)
        task.update(
            response_ms=found,
            response_low_ms=worst(band[0]),
            response_high_ms=worst(band[1]),
            reading_age_ms=None if found is None else task["period_ms"] + found,
            overrun=found is None or found > task["period_ms"],
        )


def _on_brain(task, times, band):
    """A task's times on a Brain ``times`` slower than the clock they were taken by, and at the
    ends of ``band``."""
    mean = task["mean_ms"] * times
    return {
        "brain_mean_ms": mean,
        "brain_low_ms": mean * band[0],
        "brain_high_ms": mean * band[1],
        "brain_p95_ms": task["p95_ms"] * times,
        "brain_pct": task["utilization_pct"] * times,
    }


def _total(tasks, band):
    total = sum(t["brain_pct"] for t in tasks)
    return {
        "total_pct": total,
        "total_low_pct": total * band[0],
        "total_high_pct": total * band[1],
    }


def at_factor(profile, factor, band=None):
    """A measured profile with a Brain taken to be ``factor`` times slower than the PC (and at
    ``band``'s ends the least and the most): what ``--cpu-factor`` would have given, from what it
    has of the PC's times. Nothing runs again."""
    low, high = band or (factor, factor)
    by, band = factor / profile["factor"], (low / factor, high / factor)
    tasks = [
        {**task, **_on_brain(task, factor, band), "work_ms": task["work_ms"] * by}
        for task in profile["tasks"]
    ]
    responses(tasks, band)
    costs = {"costs": _scaled(profile["costs"], by)} if "costs" in profile else {}
    return {
        **profile,
        "factor": factor,
        "band": [low, high],
        "tasks": tasks,
        **_total(tasks, band),
        **costs,
    }


def loop(starts):
    """How many waits a task's loop has: three, say, where two short ones come before a long one,
    each time round. 1 unless there are such waits, and a number of them that always adds up to
    the same."""

    def spread(waits):
        return np.percentile(np.subtract(starts[waits:], starts[:-waits]), (5, 95))

    if len(starts) < 4:
        return 1
    short, long = spread(1)
    if long < 2 * short or long == short:
        return 1
    for waits in range(2, min(LOOP, len(starts) - 2) + 1):
        low, high = spread(waits)
        if high - low <= 0.1 * (long - short):
            return waits
    return 1


def releases(slices):
    """A task's work each time it was released, as (start, ms of work, ms until done) lists:
    slices with no wait between them are one piece of work. (In a replay, a loop that can't keep
    up has none either: each of its slices starts when it was due, before the last one ended.)"""
    starts, work, done = [], [], []
    last = None
    for at, end, ns, _calls in slices:
        if at == last:
            work[-1] += ns / 1e6
            done[-1] = (end - starts[-1]) / 1000
        else:
            starts.append(at)
            work.append(ns / 1e6)
            done.append((end - at) / 1000)
        last = end
    return starts, work, done


def summed(values, count):
    """The sums of each ``count`` in a row."""
    return np.convolve(values, np.ones(count), "valid") if count > 1 else values


def summarize(lines, duration_s, request, made_from=None):
    """A run's CPU profile from what its robot host said (``RobotHost.profile``)."""
    host = {}
    tasks = []
    for line in lines:
        if line.startswith("K "):
            _, key, value = line.split()
            host[key] = float(value)
        elif line.startswith("T "):
            _, number, priority, flags, name = line.split(" ", 4)
            row = dict(
                id=int(number),
                name=name or "task " + number,
                priority=int(priority),
                approximate=bool(int(flags) & 1),
            )
            if int(flags) & 2:
                row["missing_cost"] = True
            slices, marks = [], []
            tasks.append((name, row, slices, marks))
        else:
            at, end, ns, calls, *marked = line.split()
            slices.append((int(at), int(end), int(ns), int(calls)))
            marks.append([tuple(map(int, mark.split(":"))) for mark in marked])
    replay = request["mode"] == "charge"
    if replay:  # its times are a Brain's already
        k, (low, high) = request["factor"], request["band"]
        ratios, source, unit = {}, "recorded • " + request["source"], 1.0
    else:
        k, low, high, ratios, source = scale(host, request.get("brain"), request.get("factor"))
        unit = k
    band = (low / k, high / k)
    # A replay's waits are longer or shorter with what else there is to do: its loops are as they
    # were recorded
    loops = {t["name"]: t["loop"] for t in reversed(request["costs"])} if replay else {}
    costs, rows = [], []
    for name, row, slices, marks in tasks:
        times = [ns / 1e6 for _, _, ns, _ in slices]
        starts, work, done = releases(slices)
        waits = loops.get(name) or loop(starts)
        gaps = np.diff(starts) / 1000
        periods = np.subtract(starts[waits:], starts[:-waits]) / 1000
        period = statistics.median(periods.tolist()) if len(periods) >= 2 else None
        if not replay:
            costs.append(
                {
                    "name": name,
                    "loop": waits,
                    "slices": [
                        [
                            round(ns * k / 1000),
                            *(n for c, spent in marked for n in (c, round(spent * k / 1000))),
                        ]
                        for (_, _, ns, _), marked in zip(slices, marks, strict=True)
                    ],
                }
            )
        row.update(
            slices=len(times),
            period_ms=period,
            period_p95_ms=p95(periods if len(periods) >= 2 else gaps) if len(gaps) else None,
            calls_per_s=sum(calls for *_, calls in slices) / max(duration_s, 1e-6),
            mean_ms=statistics.mean(times),
            p95_ms=p95(times),
            max_ms=max(times),
            utilization_pct=sum(times) / (max(duration_s, 1e-6) * 10),
            # what it does each time round its loop, which the others have to wait for
            work_ms=p95(summed(work, waits)) * unit,
            alive_s=[slices[0][0] / 1e6, slices[-1][1] / 1e6],  # from when to when it was there
        )
        row.update(_on_brain(row, unit, band))
        rows.append((row, p95(summed(done, waits))))
    tasks = [row for row, _ in rows]
    if not replay:
        responses(tasks, band)
    for row, took in rows:
        if replay and row["period_ms"]:  # what the processor took, not an estimate
            row.update(
                response_ms=took,
                response_low_ms=None,
                response_high_ms=None,
                reading_age_ms=row["period_ms"] + took,
                overrun=took > row["period_ms"],
            )
    return dict(
        mode=request["mode"],
        source=source,
        factor=k,
        band=[low, high],
        ratios=ratios,
        host_kernels_us=host,
        duration_s=duration_s,
        tasks=tasks,
        **_total(tasks, band),
        **({"made_from": made_from} if made_from else {}),
        **(
            {"changed": differences(request["made_from"], made_from)}
            if replay and made_from
            else {}
        ),
        **({} if replay else {"costs": costs}),
    )


def describe(profile):
    low, high = profile["band"]
    yield (
        f"Brain CPU ({profile['source']}, k={profile['factor']:.2f}, "
        f"range {low:.2f}–{high:.2f}), total {profile['total_pct']:.2f}% "
        f"[{profile['total_low_pct']:.2f}, {profile['total_high_pct']:.2f}]"
    )
    if profile.get("changed"):
        yield "  since it was recorded: " + "; ".join(profile["changed"])
    yield (
        "  task • period/p95 • slice mean/p95/max ms • calls/s • "
        "Brain mean [range] ms • CPU • response [range]/age ms"
    )
    for t in profile["tasks"]:

        def fmt(key, t=t):
            return f"{t[key]:.3f}" if t.get(key) is not None else "–"

        flags = (" OVERRUN" if t.get("overrun") else "") + (
            " approximate" if t["approximate"] else ""
        )
        if t.get("missing_cost"):
            flags += " no recorded cost"
        spread = (
            f" [{fmt('response_low_ms')}, {fmt('response_high_ms')}]"
            if low < high and profile["mode"] == "measure" and t["period_ms"]
            else ""
        )
        yield (
            f"  #{t['id']} {t['name']}  {fmt('period_ms')}/{fmt('period_p95_ms')}  "
            f"{fmt('mean_ms')}/{fmt('p95_ms')}/{fmt('max_ms')}  {t['calls_per_s']:.0f}  "
            f"{fmt('brain_mean_ms')} [{fmt('brain_low_ms')}, {fmt('brain_high_ms')}]  "
            f"{t['brain_pct']:.2f}%  {fmt('response_ms')}{spread}/{fmt('reading_age_ms')}{flags}"
        )
    if profile["mode"] == "charge" and low < high:
        yield (
            f"  Replayed at k={profile['factor']:g}. The costs could be a Brain's at {low:g} to "
            f"{high:g}: --cpu-factor replays them at another."
        )


def write(path, held):
    """``held`` (a profile, or what a benchmark's trials came to) as JSON, a recorded slice a
    line."""
    slices = []

    def without(value):
        if isinstance(value, list):
            return [without(v) for v in value]
        if not isinstance(value, dict):
            return value
        out = {}
        for key, v in value.items():
            if key == "slices" and isinstance(v, list):
                slices.append(v)
                out[key] = f"\0{len(slices) - 1}"
            else:
                out[key] = without(v)
        return out

    def lines(match):
        rows = (json.dumps(cost, separators=(",", ":")) for cost in slices[int(match[1])])
        return "[\n" + ",\n".join(rows) + "\n]"

    text = json.dumps(without(held), allow_nan=False, ensure_ascii=False, indent=1)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(re.sub(r'"\\u0000(\d+)"', lines, text) + "\n", encoding="utf-8")


def limits(args):
    return {
        "budget": args.cpu_budget,
        "epsilon": args.cpu_epsilon,
        "control_ms": args.cpu_control_ms,
    }


# A setting's numbers as its costs were taken, and at the least and the most the range allows:
# the end of their names, and what a profile and its tasks call theirs
ENDS = {
    "": ("total_pct", "brain_mean_ms", "response_ms"),
    "_low": ("total_low_pct", "brain_low_ms", "response_low_ms"),
    "_high": ("total_high_pct", "brain_high_ms", "response_high_ms"),
}


def frontier(trials, *, asked=(), seeds=None, budget=60, epsilon=0.1, control_ms=2):
    """Minimize localization p95 and Brain utilization within a single task. ``asked`` are the
    (run, setting) pairs to compare, and ``seeds`` those each was to run (what's left out is
    taken from ``trials``). A setting is compared with the others only if all of its seeds gave
    a result: one that crashed on the hard ones looks its best. The budget is judged at both
    ends of the range of the costs too (``ENDS``)."""
    seeds = {t["seed"] for t in trials} if seeds is None else set(seeds)
    groups = {pair: [] for pair in (*asked, *((t["run"], t["setting"]) for t in trials))}
    for t in trials:
        if t.get("error_in") is not None and math.isfinite(t["error_in"]):
            groups[t["run"], t["setting"]].append(t)
    points = [
        _point(run, setting, rows, seeds, budget, control_ms)
        for (run, setting), rows in groups.items()
    ]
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
        for end in ENDS:
            point["best_in_budget" + end] = (
                min(
                    (p for p in group if p["within_budget" + end]),
                    key=lambda p: (p["p95_in"], p["utilization_pct"]),
                    default=None,
                )
                is point
            )
    return points


def _point(run, setting, rows, seeds, budget, control_ms):
    """What a setting's trials with a result came to (``rows``), of those asked for."""
    complete = bool(rows) and seeds <= {r["seed"] for r in rows}
    point = dict(
        run=run,
        setting=setting,
        trials=len(rows),
        asked=len(seeds),
        complete=complete,
        front=False,
        cheapest_near_best=False,
    )
    profiles = [r["profile"] for r in rows]
    # tasks the costs charged have nothing for: they took no time, so it's in no budget
    uncosted = sorted({t["name"] for p in profiles for t in p["tasks"] if t.get("missing_cost")})
    point["uncosted"] = uncosted
    periodic = [t for p in profiles for t in p["tasks"] if t["period_ms"]]
    mcl = [t for t in periodic if "mcl" in t["name"].lower()]
    for end, (total, brain, response) in ENDS.items():
        # Every seed needs a known control response. An unbounded estimate
        # or a missing control loop cannot count as zero interference.
        controls = [
            [
                t[response]
                for t in p["tasks"]
                if t["period_ms"]
                and any(s in t["name"].lower() for s in ("motion", "control", "autonomous"))
            ]
            for p in profiles
        ]
        known = rows and all(seed and None not in seed for seed in controls)
        worst = max(max(seed) for seed in controls) if known else None
        used = statistics.mean(p[total] for p in profiles) if rows else None
        cost = None
        if rows:
            cost = (
                statistics.mean(t[brain] for t in mcl)
                if mcl
                else max((t[brain] for t in periodic), default=0)
            )
        point.update(
            {
                f"utilization{end}_pct": used,
                f"control{end}_ms": worst,
                f"brain{end}_ms": cost,
                f"within_budget{end}": complete
                and not uncosted
                and used <= budget
                and worst is not None
                and worst < control_ms,
                f"best_in_budget{end}": False,
            }
        )
    point["p95_in"] = p95([t["error_in"] for t in rows]) if rows else None
    return point


def in_budget(point, result) -> str:
    """At which costs a setting is the best in budget, in words ("" if at none)."""
    best = [point.get("best_in_budget" + end) for end in ENDS]
    band = result.get("band")
    if not band or band[0] == band[1] or point.get("control_low_ms") is None:
        return "best in budget" if best[0] else ""
    at = sorted({band[0]: best[1], result["factor"]: best[0], band[1]: best[2]}.items())
    if all(is_best for _, is_best in at):
        return "best in budget over the whole range"
    found = " and ".join(f"{k:.4g}×" for k, is_best in at if is_best)
    return f"best in budget at {found}" if found else ""


def summary_lines(result):
    """What ``write_trials`` found, in lines."""
    if not result:
        return []
    ways = [result, *result.get("others", ())]
    return [*(line for way in ways for line in _way_lines(way)), ADVICE]


def _way_lines(result):
    band = result.get("band")
    ranged = band and band[0] < band[1]
    lines = [
        f"Brain CPU • {result['source']} • {result['budget']}% budget, "
        f"control R < {result['control_ms']} ms, ε={result['epsilon']} in"
        + (f" • k={result['factor']:g}" if band else "")
        + (f", range {band[0]:g}–{band[1]:g}" if ranged else "")
    ]
    if result.get("changed"):
        lines.append("  since the costs were recorded: " + "; ".join(result["changed"]))

    def spread(point, what, unit, digits):
        low, high = point.get(f"{what}_low_{unit}"), point.get(f"{what}_high_{unit}")
        if not ranged or low is None:
            return ""
        most = "–" if high is None else f"{high:.{digits}f}"  # (more than the processor has)
        return f" [{low:.{digits}f}, {most}]"

    for p in result["points"]:
        flags = [
            text
            for key, text in (("front", "front"), ("cheapest_near_best", "cheapest near best"))
            if p[key]
        ]
        flags += filter(None, [in_budget(p, result)])
        if p.get("uncosted"):
            flags.append(f"no recorded cost for {', '.join(p['uncosted'])}, so in no budget")
        if not p["complete"]:
            flags = [f"not compared: {p['trials']} of its {p['asked']} seeds gave a result"]
        if not p["trials"]:
            lines.append(f"  {p['run']} / {p['setting']}  " + flags[0])
            continue
        control = f"{p['control_ms']:.3f}" if p["control_ms"] is not None else "unknown"
        lines.append(
            f"  {p['run']} / {p['setting']}  {p['brain_ms']:.3f}{spread(p, 'brain', 'ms', 3)} "
            f"Brain ms  {p['utilization_pct']:.2f}%{spread(p, 'utilization', 'pct', 2)}  "
            f"control R {control}{spread(p, 'control', 'ms', 3)} ms  localization p95 "
            f"{p['p95_in']:.3f} in  " + ", ".join(flags)
        )
    if not any(p["best_in_budget"] for p in result["points"]):
        lines.append(
            "  No setting with every seed's result, every task's cost and a known control response "
            "met both limits" + (f" at {result['factor']:g}×." if ranged else ".")
        )
    return lines


def _way(profile):
    """How a trial's time was counted: alike for all the trials of a run. (With a session the
    factor is each trial's own, as its host timed the kernels anew: the Brain's times aren't.)"""
    if ratios := profile.get("ratios"):
        host = profile["host_kernels_us"]
        speed = tuple(round(ratio * host[kernel], 6) for kernel, ratio in ratios.items())
    else:
        speed = (profile["factor"], *profile["band"])
    return profile["mode"], profile["source"], speed


def _report(trials, asked, *, seeds, **limits):
    """What trials whose time was counted in one way came to."""
    profiles = [trial["profile"] for trial in trials]
    bands = [p["band"] for p in profiles]
    changed = dict.fromkeys(note for p in profiles for note in p.get("changed", ()))
    return dict(
        mode=profiles[0]["mode"],
        source=profiles[0]["source"],
        factor=statistics.median(p["factor"] for p in profiles),
        band=[statistics.median(band[k] for band in bands) for k in (0, 1)],
        changed=list(changed),
        points=frontier(trials, asked=asked, seeds=seeds, **limits),
        advice=ADVICE,
        **limits,
    )


def write_trials(folder, trials, *, asked=(), seeds=None, budget=60, epsilon=0.1, control_ms=2):
    """Separate timing rows keep trials.csv byte-identical with profiling on and off. ``asked``
    and ``seeds`` as ``frontier`` has them: a trial that crashed left no profile to say it was
    run. A sweep's saved runs can each have their time counted in a way of their own (one
    measured, one charged at 50×): the first way's report has the others' in ``others``."""
    if not trials:
        return {}
    seeds = {trial["seed"] for trial in trials} if seeds is None else seeds
    kwargs = dict(seeds=seeds, budget=budget, epsilon=epsilon, control_ms=control_ms)
    ways = {}  # each run's, by its first trial
    for trial in trials:
        ways.setdefault(trial["run"], _way(trial["profile"]))
    first = next(iter(ways.values()))
    report, *others = (
        _report(
            [trial for trial in trials if ways[trial["run"]] == way],
            [pair for pair in asked if ways.get(pair[0], first) == way],
            **kwargs,
        )
        for way in dict.fromkeys(ways.values())
    )
    if others:
        report["others"] = others
    rows = []
    for trial in trials:
        for t in trial["profile"]["tasks"]:
            rows.append(
                dict(
                    run=trial["run"],
                    setting=trial["setting"],
                    seed=trial["seed"],
                    **{"cpu_" + k: v for k, v in t.items() if k != "alive_s"},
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
