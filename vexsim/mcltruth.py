"""A simulated run's MCL log against where its robot really was: ``vexsim mcl-stats --truth``,
and the browser app's *Against where the robot really was*.

An MCL log counts its seconds from when its code opened it, and a run's telemetry (``vexsim run
--record``, or a recorded run's) from the run's start. ``find_start`` lines the two up by what
both have: the pose the robot's code had. The log has the chassis pose after each update (or,
in an older format, only MCL's estimate), the telemetry the pose the code reported, every 10 ms.
Where the robot moves, one shift alone lays one over the other: on the six-bar's own program it's
within a millisecond of when its code started the log's clock.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from vexsim.mcllog import MclLog
from vexsim.mclstats import TeamMap, used_residuals
from vexsim.runtime.recorder import Log

ARM_IN = 6.0  # a heading's difference counts as how far a point this far out is moved
FAR_IN = 6.0  # the most one update counts for: one that's far off (a pose just set) is only one
APART_IN = 1.5  # lined up, the poses of one run are nearer than this, on average
SEARCH_S = 0.01  # the shifts tried: a telemetry row apart, then a millisecond near the best
MANY = 400  # updates looked at in the search (the best is worked out from all of them)
ELSEWHERE_S = 0.1  # a shift this far from the best has to fit clearly worse


@dataclass(frozen=True)
class Start:
    """When an MCL log's clock started, on its run's telemetry's."""

    seconds: float
    apart_in: float  # how far apart the two poses still are then, on average
    updates: int  # the log's, all of them within the telemetry


def find_start(log: MclLog, telemetry: Log) -> Start:
    """When ``log``'s clock started, on ``telemetry``'s, where the two are of one run. Raises
    ValueError, saying why, where that can't be told."""
    if not log.updates:
        raise ValueError("the MCL log has no updates")
    t = np.array([u.t for u in log.updates])
    ours = np.array([_pose(u) for u in log.updates])
    code = np.column_stack(
        [telemetry[c] for c in ("time_s", "est_x_in", "est_y_in", "est_heading_deg")]
    )
    code = code[np.isfinite(code).all(axis=1)]
    if len(code) < 2:
        raise ValueError("the telemetry has no pose of the robot code's to line the log up with")
    code[:, 3] = np.unwrap(np.radians(code[:, 3]))
    first, last = code[0, 0] - t.min(), code[-1, 0] - t.max()
    if last < first:
        raise ValueError(
            f"the MCL log is longer than the telemetry ({np.ptp(t):.1f} s, and "
            f"{np.ptp(code[:, 0]):.1f} s): they aren't of one run"
        )
    some = np.unique(np.linspace(0, len(t) - 1, min(len(t), MANY)).astype(int))
    shifts = np.arange(first, last + SEARCH_S / 2, SEARCH_S)
    apart = np.array([_apart(t[some] + s, ours[some], code) for s in shifts])
    near = shifts[int(np.argmin(apart))]
    close = np.clip(near + np.arange(-0.02, 0.0205, 0.001), first, last)
    fits = [_apart(t + s, ours, code) for s in close]
    best = int(np.argmin(fits))
    if fits[best] > APART_IN:
        raise ValueError(
            "at no time of the telemetry is the robot's pose as the MCL log has it: they aren't of "
            "one run (or the log's code reports another pose)"
        )
    others = apart[np.abs(shifts - near) > ELSEWHERE_S]
    if len(others) == 0 or others.min() < 2 * fits[best] + 0.1:
        raise ValueError("the robot moves too little in the MCL log to tell when its clock started")
    return Start(round(float(close[best]), 3), round(float(fits[best]), 2), len(t))


def _pose(update) -> tuple[float, float, float]:
    """The pose the robot's code had at an update: its chassis pose, where the log has it (after
    the update, as the code reports it), else MCL's estimate; x, y (in) and radians from +x."""
    x, y, theta = (update.stat(name) for name in ("chassis_x", "chassis_y", "chassis_theta"))
    if theta is None or not all(map(math.isfinite, (x, y, theta))):
        return update.estimate
    return x, y, math.radians(90.0 - theta)


def _apart(at: np.ndarray, ours: np.ndarray, code: np.ndarray) -> float:
    """How far apart the log's poses and the telemetry's are, on average, with the log's updates
    at the times ``at`` (inches, a turn as ARM_IN out)."""
    x, y, heading = (np.interp(at, code[:, 0], code[:, k]) for k in (1, 2, 3))
    turned = np.abs(np.remainder(ours[:, 2] - heading + np.pi, 2 * np.pi) - np.pi)
    far = np.hypot(ours[:, 0] - x, ours[:, 1] - y) + ARM_IN * turned
    return float(np.minimum(far, FAR_IN).mean())


def against_truth(
    log: MclLog, telemetry: Log, start_s: float, team_map: TeamMap | None = None
) -> dict[str, Any]:
    """``log``'s used readings against the team's map from its own poses, and from where the
    robot really was (``mclstats.used_residuals``), its clock having started ``start_s`` into
    ``telemetry``: what ``vexsim mcl-stats --json`` has under ``truth``, that start with it."""
    clock = telemetry["time_s"]
    times = [start_s + u.t for u in log.updates]
    if times and (min(times) < clock[0] or max(times) > clock[-1]):
        raise ValueError(
            f"the telemetry ({clock[0]:g} to {clock[-1]:g} s) doesn't cover the MCL log, which "
            f"would run from {min(times):.2f} to {max(times):.2f} s of it"
        )
    truth = np.column_stack(
        [clock - start_s, *(telemetry[c] for c in ("x_in", "y_in", "heading_deg"))]
    )
    return {"start_s": start_s, **used_residuals(log, team_map or TeamMap(), truth=truth)}
