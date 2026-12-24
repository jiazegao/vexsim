"""Scoring one trial from its recorded true and estimated poses."""

from __future__ import annotations

import math
from dataclasses import MISSING, asdict, dataclass, fields

import numpy as np

from vexsim.algorithms.control.paths import spline
from vexsim.bench.scenario import (
    DriveTask,
    FollowTask,
    MoveToPointTask,
    MoveToPoseTask,
    TurnTask,
)
from vexsim.runtime.motions import LOST_IN, MOVING_DEG_S, MOVING_IN_S, SPEED_WINDOW_MS, TOUCHING_IN

NAN = float("nan")


@dataclass
class TrialMetrics:
    success: bool  # it ended by the time limit, and within tolerance: whatever it reported
    timed_out: bool  # the time limit cut it off
    final_error_in: float  # true end position vs. the target
    final_heading_error_deg: float  # NaN when the task has no heading target
    completion_time_s: float  # controller reported done (time limit if it never did)
    settle_time_s: float  # true pose stays in tolerance from here on (NaN if never)
    overshoot_in: float  # point-like tasks: furthest past the target along the approach
    path_rms_in: float  # follow tasks: cross-track error of the true path
    path_max_in: float
    loc_error_final_in: float  # localizer estimate vs. truth at the end
    loc_error_max_in: float
    loc_error_per_100in: float  # final localization error per 100 in travelled
    distance_in: float
    energy_j: float
    peak_motor_temp_c: float
    wall_contacts: int  # times the robot ran into a field wall
    # How it ended (phase 19.2). The robot's true speed and turning, over 30 ms, when the
    # controller reported done; whether that was "done" while still moving (over 2 in/s or
    # 10 deg/s); and how long the robot had been stopped inside the tolerance by then.
    exit_speed_in_s: float = NAN
    exit_yaw_deg_s: float = NAN
    settled_while_moving: bool = False
    dwell_s: float = NAN  # NaN: it timed out
    # the estimate's distance to the target at the end: what the controller left of the
    # position it was given. With the localization error it bounds the final error, where the
    # target is a place; a drive's or a turn's is from where the robot believed it started.
    control_error_in: float = NAN
    lost: bool = False  # the estimate was more than 6 in off at some point
    perimeter_gap_in: float = NAN  # the robot's outline to the nearest wall at the end
    perimeter_clear: bool = True  # not touching one
    reported: str = ""  # how its own code says its motion ended, if it reports motions
    gave_up: bool = False  # by that account it ended without arriving: its own timeout, a stall
    plan_rms_in: float = NAN
    sat_share: float = NAN
    awp_perimeter_gap_in: float | None = None
    awp_perimeter_clear: bool | None = None
    contacts: str = ""
    toggle_contact: bool = False
    loader_contact: bool = False
    line_crossed: bool | None = None

    def as_dict(self) -> dict:
        return asdict(self)


def no_metrics() -> TrialMetrics:
    """A trial that stopped with an error: it didn't succeed, and measured nothing."""
    measured = [f.name for f in fields(TrialMetrics) if f.default is MISSING]
    return TrialMetrics(**{**dict.fromkeys(measured, NAN), "success": False, "timed_out": False})


def target_of(task, start: tuple[float, float, float]) -> tuple[float, float, float | None]:
    """(x, y, heading or None) the task should end at; ``start`` is the true start pose."""
    if isinstance(task, (MoveToPointTask, MoveToPoseTask)):
        return task.x, task.y, getattr(task, "heading", None)
    if isinstance(task, TurnTask):
        return start[0], start[1], task.heading
    if isinstance(task, DriveTask):
        h = math.radians(start[2])
        return (
            start[0] + task.distance_in * math.cos(h),
            start[1] + task.distance_in * math.sin(h),
            start[2],
        )
    if isinstance(task, FollowTask):
        x, y = task.waypoints[-1]
        return x, y, None
    raise TypeError(task)


def _wrap(deg: np.ndarray | float):
    return (np.asarray(deg) + 180.0) % 360.0 - 180.0


def score(
    task,
    time: np.ndarray,
    truth: np.ndarray,
    estimate: np.ndarray,
    *,
    completion_time_s: float,
    timed_out: bool,
    believed_start: tuple[float, float, float] | None = None,
    energy_j: float,
    peak_motor_temp_c: float,
    wall_contacts: int = 0,
    perimeter_gap_in: float = NAN,
    reported: str = "",
    gave_up: bool = False,
    plan=None,
    saturated=None,
    field_result: dict | None = None,
) -> TrialMetrics:
    """``truth``/``estimate``: (n, 3) arrays of x in, y in, heading deg, sampled at ``time``.
    ``believed_start``: where the robot was told it starts (None: where it does).
    ``perimeter_gap_in``: the robot's outline to the nearest wall at the end, where the
    field has walls; ``reported``: the controller's own word for how its motion ended, and
    ``gave_up`` whether that means it ended without arriving. Neither decides success: that is
    where the robot ended, and whether the time limit had to cut it off."""
    start = tuple(truth[0])
    tx, ty, th = target_of(task, start)
    aim_x, aim_y, _ = target_of(task, believed_start or start)  # as the controller has it
    tolerance = getattr(task, "tolerance_in", 1.0)
    heading_tol = getattr(task, "heading_tolerance_deg", math.inf)

    position_error = np.hypot(truth[:, 0] - tx, truth[:, 1] - ty)
    heading_error = np.abs(_wrap(truth[:, 2] - th)) if th is not None else np.zeros(len(time))
    final_heading = float(heading_error[-1]) if th is not None else NAN
    if isinstance(task, (FollowTask, MoveToPointTask)):
        final_heading = NAN

    inside = (position_error <= tolerance) & (heading_error <= heading_tol)
    outside = np.nonzero(~inside)[0]
    if not inside[-1]:
        settle = NAN
    else:
        settle = float(time[outside[-1] + 1]) if len(outside) else float(time[0])

    overshoot = 0.0
    if not isinstance(task, (FollowTask, TurnTask)):
        approach = np.array([tx - start[0], ty - start[1]])
        length = float(np.hypot(*approach))
        if length > 1e-9:
            progress = (truth[:, :2] - start[:2]) @ (approach / length)
            overshoot = max(0.0, float(progress.max()) - length)

    path_rms = path_max = NAN
    if isinstance(task, FollowTask):
        reference = spline(task.waypoints, 0.25)
        moving = np.hypot(*np.diff(truth[:, :2], axis=0).T) > 1e-6
        points = truth[1:][moving, :2] if moving.any() else truth[:, :2]
        cross = np.array([np.hypot(*(reference - p).T).min() for p in points])
        path_rms, path_max = float(np.sqrt(np.mean(cross**2))), float(cross.max())

    loc = np.hypot(*(estimate[:, :2] - truth[:, :2]).T)
    distance = float(np.hypot(*np.diff(truth[:, :2], axis=0).T).sum())

    # the robot's true speeds over the last SPEED_WINDOW_MS, at every sample
    step = float(np.median(np.diff(time))) if len(time) > 1 else 0.01
    back = max(1, round(SPEED_WINDOW_MS / 1000.0 / step))
    before = np.maximum(np.arange(len(time)) - back, 0)
    seconds = np.maximum(time - time[before], 1e-9)
    speed = np.hypot(*(truth[:, :2] - truth[before, :2]).T) / seconds
    yaw = np.abs(_wrap(truth[:, 2] - truth[before, 2])) / seconds
    done = int(np.searchsorted(time, completion_time_s + 1e-9, side="right")) - 1
    done = min(max(done, 0), len(time) - 1)  # the last sample by the time it reported done
    stopped = (speed <= MOVING_IN_S) & (yaw <= MOVING_DEG_S)
    claims = not (timed_out or gave_up)  # it says it arrived
    moving = bool(claims and not stopped[done])
    dwell = NAN
    if not timed_out:
        resting = inside & stopped
        since = done
        while since > 0 and resting[since] and resting[since - 1]:
            since -= 1
        dwell = float(time[done] - time[since]) if resting[done] else 0.0
    plan_rms = NAN
    if plan is not None and len(plan):
        # Time-aligned position error, including along-track lag. Neither
        # extrapolate the plan nor charge the post-motion observation window.
        t, x, y = np.asarray(plan, dtype=float).T
        mask = (time >= t[0] - 1e-9) & (time <= t[-1] + 1e-9) & (time <= completion_time_s + 1e-9)
        if mask.any():
            dx = truth[mask, 0] - np.interp(time[mask], t, x)
            dy = truth[mask, 1] - np.interp(time[mask], t, y)
            plan_rms = float(np.sqrt(np.mean(dx**2 + dy**2)))
    sat_share = NAN
    if saturated is not None and done > 0:
        sat_share = float(np.mean(saturated[1 : done + 1]))
    field_info = dict(field_result or {})
    field_info["contacts"] = " | ".join(field_info.get("contacts", []))
    heading_ok = math.isnan(final_heading) or final_heading <= heading_tol
    return TrialMetrics(
        success=bool(not timed_out and position_error[-1] <= tolerance and heading_ok),
        timed_out=timed_out,
        final_error_in=float(position_error[-1]),
        final_heading_error_deg=final_heading,
        completion_time_s=completion_time_s,
        settle_time_s=settle,
        overshoot_in=overshoot,
        path_rms_in=path_rms,
        path_max_in=path_max,
        loc_error_final_in=float(loc[-1]),
        loc_error_max_in=float(loc.max()),
        loc_error_per_100in=float(loc[-1] / distance * 100.0) if distance > 1.0 else NAN,
        distance_in=distance,
        energy_j=energy_j,
        peak_motor_temp_c=peak_motor_temp_c,
        wall_contacts=wall_contacts,
        exit_speed_in_s=float(speed[done]),
        exit_yaw_deg_s=float(yaw[done]),
        settled_while_moving=moving,
        dwell_s=dwell,
        control_error_in=float(math.hypot(estimate[-1, 0] - aim_x, estimate[-1, 1] - aim_y)),
        lost=bool(loc.max() > LOST_IN),
        perimeter_gap_in=perimeter_gap_in,
        perimeter_clear=bool(math.isnan(perimeter_gap_in) or perimeter_gap_in > TOUCHING_IN),
        reported=reported,
        gave_up=gave_up,
        plan_rms_in=plan_rms,
        sat_share=sat_share,
        **field_info,
    )
