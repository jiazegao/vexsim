"""What MCL logs say about the distance sensors and the filter, computed as the team's MCL review
measured them (docs/research/1239e_mcl_sensor_packet.md, section 2), so a simulated run's log
and a real robot's are scored the same way.

The logs are 1239E's (``vexsim.mcllog``): each update's readings (with confidence, object size,
velocity and status since 11/29) and its estimate, odometry and filter state. There is no truth
on a real field, so residuals are against the map MCL itself uses (``TeamMap``), from the rays
the log records, as the review's were; on a simulated log, compare against its estimate the
same way (packet section 8), and against the truth apart. A parked robot's readings count
once (``_counts``), the review's table of readings by confidence is section 4.7's, and each
sensor's delay behind the tracking wheel (``_delay_runs``) is section 2.1's: what timing
settings are judged by, since it doesn't depend on the robot's code, as the estimate's lag
behind odometry does (the team's code compensates 20 ms of sensor lag since 12/1).

    vexsim mcl-stats mcl_log99.1239e mcl_log100.1239e ...  [--json out.json]
"""

from __future__ import annotations

import math
import statistics as st
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from vexsim.mcllog import NO_READING_MM, MclLog

MM_PER_IN = 25.4
MAX_RANGE_IN = 100.0  # MclTracking's MAX_RANGE: the map reads nothing past it
OFF_IN = 3.0  # a reading more than this off the map is "off the map" (the packet's measure)
CLOSE_MM = 200  # PROS documents confidence only above this
WINDOW_S = 0.30  # the estimate's lag against odometry, measured over windows this long
CHANGING_MM = 6  # a sensor whose readings either side of a tick differ this much sees a change
# A parked robot's readings count once (the review's rule): a sensor's reading counts again only
# once the sensor has moved more than KEEP_IN or turned more than KEEP_DEG since its last
# counted one, by the rays the log records (a parked robot's estimate keeps moving a little).
KEEP_IN = 0.5
KEEP_DEG = 2.0
# The packet's section 4.7 table: readings over CLOSE_MM, used or not, by confidence
CONFIDENCE_ROWS = ("63", "63 bare wall", "40-62", "20-39", "under 20")
# The six-bar's DISTANCE_COLLECTION, the order its logs' sensor lines are in
SENSOR_NAMES = ("front", "back", "left", "right", "back left", "back right")
# How far each sensor's readings trail the tracking wheel (the packet, 2.1), the review's way:
# runs of DELAY_TICKS ticks or more in which a sensor's reading was used, DELAY_MM apart (with
# confidence DELAY_CONFIDENCE or more past CLOSE_MM), off one bare wall whose distance along
# the ray changed DELAY_SPAN_IN or more; each trial delay in DELAY_TRIALS_MS.
DELAY_TICKS = 10
DELAY_MM = (60, 1524)
DELAY_CONFIDENCE = 60
DELAY_SPAN_IN = 4.0
DELAY_TRIALS_MS = np.arange(-20.0, 130.1, 5.0)
# The left and right sensors rarely look the way the robot drives: theirs stay out of "all"
SIDEWAYS = ("left", "right")


# --- the team's map (MclTracking.hpp, 1862a9e) ------------------------------------------------


def _box(cx: float, cy: float, h: float = 2.5) -> list[tuple[float, float, float, float]]:
    return [
        (cx + h, cy + h, cx + h, cy - h), (cx + h, cy - h, cx - h, cy - h),
        (cx - h, cy - h, cx - h, cy + h), (cx - h, cy + h, cx + h, cy + h),
    ]  # fmt: skip


def _stacks(face: float) -> list[tuple[float, float, float, float]]:
    out = []
    for horizontal, sign, a, b in (
        (True, 1, -29, -18), (True, 1, 29, 18), (True, -1, -29, -18), (True, -1, 29, 18),
        (False, -1, 29, 18), (False, -1, -29, -18), (False, 1, 29, 18), (False, 1, -29, -18),
    ):  # fmt: skip
        w, f = sign * 72.0, sign * face
        if horizontal:
            out += [(a, w, a, f), (a, f, b, f), (b, f, b, w)]
        else:
            out += [(w, a, f, a), (f, a, f, b), (f, b, w, b)]
    return out


PIN_CENTERS = ((-47.5, 47.5), (-23.5, 23.5), (47.5, 47.5), (23.5, 23.5), (-47.5, -47.5),
               (-23.5, -23.5), (47.5, -47.5), (23.5, -23.5), (0, 23.5), (0, -23.5), (23.5, 0),
               (-23.5, 0))  # fmt: skip
ALLIANCE_CENTERS = ((-47, -23.5), (-23.5, -47), (47, 23.5), (23.5, 47))
NEUTRAL_CENTERS = ((-47, 23.5), (-23.5, 47), (47, -23.5), (23.5, -47))
POLE = (0.0, 0.0, 1.5937075)  # the high center base; the low one is invisible to every sensor
WALLS = [(-70.2, -70.2, 70.2, -70.2), (70.2, -70.2, 70.2, 70.2), (70.2, 70.2, -70.2, 70.2),
         (-70.2, 70.2, -70.2, -70.2)]  # fmt: skip
LOADERS = []
for _sx, _sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
    _a, _b, _y0, _y1 = 70.5 * _sx, 66.5 * _sx, 56.75 * _sy, 60.75 * _sy
    LOADERS += [(_a, _y0, _b, _y0), (_b, _y0, _b, _y1), (_b, _y1, _a, _y1)]
TARGETS = (
    "wall",
    "stack",
    "loader",
    "neutral base",
    "alliance base",
    "pin",
    "pole",
    "none",
    "center base",
)


@dataclass(frozen=True)
class TeamMap:
    """1239E's MCL map, read as ``MclTracking::get_intersection_full`` reads it: the field's
    objects first (the pole, neutral bases, scored alliance bases, wall stacks, pins and cups
    not picked up); the loaders and walls only when none is within ``MAX_RANGE_IN``."""

    stack_face: float = 67.4  # 68.0 in the code of logs 99-110 (packet section 8)

    def cast(
        self, x: np.ndarray, y: np.ndarray, angle: np.ndarray, pins_off: np.ndarray,
        bases_scored: np.ndarray, *, height_sensor: np.ndarray | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:  # fmt: skip
        """Each ray's distance (in, ``MAX_RANGE_IN`` for nothing) and what it hits (an index
        into ``TARGETS``), with the pins (12-bit) and scored bases (4-bit) masks of its update."""
        dx, dy = np.cos(angle), np.sin(angle)
        neutral = [side for center in NEUTRAL_CENTERS for side in _box(*center)]
        groups = {
            "neutral base": _cast_segments(x, y, dx, dy, neutral),
            "stack": _cast_segments(x, y, dx, dy, _stacks(self.stack_face)),
            "pole": _cast_circle(x, y, dx, dy, POLE),
        }  # fmt: skip
        alliance = np.stack([_cast_segments(x, y, dx, dy, _box(*c)) for c in ALLIANCE_CENTERS])
        scored = (bases_scored.astype(np.int64)[None, :] >> np.arange(4)[:, None]) & 1
        if height_sensor is not None:
            # Diagnostic only. Front, back, left and right pass through the low
            # center base's height. Of those, all but front also see unscored bases.
            # These are the six-bar's mounts and historical field, in log order.
            scored = scored | np.isin(height_sensor, [1, 2, 3])
            center = _cast_segments(x, y, dx, dy, _box(0, 0, 5.611 / 2))
            groups["center base"] = np.where(height_sensor < 4, center, MAX_RANGE_IN)
        groups["alliance base"] = np.where(scored == 1, alliance, MAX_RANGE_IN).min(axis=0)
        pins = np.stack(
            [_cast_segments(x, y, dx, dy, [(cx - 2, cy, cx + 2, cy), (cx, cy - 2, cx, cy + 2)])
             for cx, cy in PIN_CENTERS]
        )  # fmt: skip
        off = (pins_off.astype(np.int64)[None, :] >> np.arange(12)[:, None]) & 1
        groups["pin"] = np.where(off == 1, MAX_RANGE_IN, pins).min(axis=0)
        names = list(groups)
        stacked = np.stack([groups[n] for n in names])
        objects = stacked.min(axis=0)
        kind = np.array([TARGETS.index(n) for n in names])[stacked.argmin(axis=0)]
        loaders = _cast_segments(x, y, dx, dy, LOADERS)
        walls = _cast_segments(x, y, dx, dy, WALLS)
        none = objects >= MAX_RANGE_IN - 1e-6
        to_loader = none & (loaders < MAX_RANGE_IN - 1e-6)
        to_wall = none & ~to_loader & (walls < MAX_RANGE_IN - 1e-6)
        distance = np.where(to_loader, loaders, np.where(to_wall, walls, objects))
        kind = np.where(to_loader, TARGETS.index("loader"), kind)
        kind = np.where(to_wall, TARGETS.index("wall"), kind)
        kind = np.where(none & ~to_loader & ~to_wall, TARGETS.index("none"), kind)
        return distance, kind


def _cast_segments(x, y, dx, dy, segments) -> np.ndarray:
    """Each ray's distance to the nearest of ``segments`` (x1, y1, x2, y2) within range."""
    s = np.asarray(segments, dtype=float)
    x1, y1, x2, y2 = (s[:, k][None, :] for k in range(4))
    ex, ey = x2 - x1, y2 - y1
    wx, wy = x1 - x[:, None], y1 - y[:, None]
    den = dx[:, None] * ey - dy[:, None] * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        along = (wx * ey - wy * ex) / den  # along the ray
        across = (wx * dy[:, None] - wy * dx[:, None]) / den  # along the segment, 0 to 1
    hit = (np.abs(den) > 1e-9) & (along >= 0) & (along <= MAX_RANGE_IN)
    hit &= (across >= 0) & (across <= 1)
    return np.where(hit, along, MAX_RANGE_IN).min(axis=1)


def _cast_circle(x, y, dx, dy, circle) -> np.ndarray:
    cx, cy, r = circle
    fx, fy = x - cx, y - cy
    b = 2 * (fx * dx + fy * dy)
    disc = b * b - 4 * (fx * fx + fy * fy - r * r)
    root = np.sqrt(np.maximum(disc, 0.0))
    t1, t2 = (-b - root) / 2, (-b + root) / 2
    t = np.where(t1 >= 0, t1, t2)
    return np.where((disc >= 0) & (t >= 0) & (t <= MAX_RANGE_IN), t, MAX_RANGE_IN)


# --- the numbers ------------------------------------------------------------------------------


@dataclass
class _Pool:
    """Counts pooled over logs."""

    readings: int = 0
    nothing: int = 0
    nothing_conf: int = 0  # of those, with a confidence logged (and a size, a velocity)
    nothing_conf0: int = 0
    nothing_size: int = 0
    nothing_size_minus1: int = 0
    nothing_velocity: int = 0
    nothing_velocity0: int = 0
    close: int = 0
    close_conf10: int = 0
    close_conf63: int = 0
    in_range_sized: int = 0  # in range with a size logged
    in_range_size_minus1: int = 0
    max_mm: float = 0.0
    beyond_2000: int = 0
    moving_pairs: int = 0
    moving_repeats: int = 0
    changing: int = 0  # ticks a sensor's scene changed on (CHANGING_MM)
    changing_repeats: int = 0
    changing_ms: float = 0.0  # those ticks' lengths, summed
    scored: dict[str, list[float]] = field(default_factory=dict)  # CONFIDENCE_ROWS' residuals (in)
    delay_runs: list[tuple[int, np.ndarray]] = field(default_factory=list)  # sensor, sums by delay
    used: int = 0
    used_off: int = 0
    used_wall: int = 0
    used_wall_short: int = 0
    used_wall_long: int = 0
    updates: int = 0
    used_per_update: list[float] = field(default_factory=list)
    jitter: list[float] = field(default_factory=list)
    jumps: int = 0
    ess: list[float] = field(default_factory=list)
    resamples: int = 0
    collapses: int = 0
    seconds: float = 0.0
    stats_seconds: float = 0.0  # of the logs with the filter's stats line (resamples, ...)
    compute_ms: list[float] = field(default_factory=list)
    period_ms: list[float] = field(default_factory=list)
    lag_ms: list[float] = field(default_factory=list)
    particles: int = 0
    formats: set[int] = field(default_factory=set)
    sensors: int = 0  # the most sensor lines an update had


def stats(logs: list[MclLog], *, team_map: TeamMap | None = None) -> dict[str, Any]:
    """The packet's section 2 numbers over ``logs`` together (and each log's few)."""
    team_map = team_map or TeamMap()
    pool = _Pool()
    each = []
    for log in logs:
        before = (pool.used, pool.used_off, len(pool.lag_ms), len(pool.used_per_update))
        _add(pool, log, team_map)
        used, off = pool.used - before[0], pool.used_off - before[1]
        lags, per_update = pool.lag_ms[before[2] :], pool.used_per_update[before[3] :]
        each.append({
            "log": log.name,
            "updates": len(log.updates),
            "used_per_update": _r(st.fmean(per_update)) if per_update else None,
            "used_off_map_pct": _pct(off, used),
            "lag_ms": _r(st.median(lags)) if lags else None,
        })  # fmt: skip
    return {"logs": len(logs), "pooled": _report(pool), "each": each}


def _add(pool: _Pool, log: MclLog, team_map: TeamMap) -> None:
    updates = log.updates
    if not updates:
        return
    pool.formats.add(len(updates[0].readings[0]) if updates[0].readings else 0)
    pool.sensors = max(pool.sensors, max(len(u.readings) for u in updates))
    pool.updates += len(updates)
    pool.seconds += log.duration
    if updates[0].stat("resampled") is not None:
        pool.stats_seconds += log.duration
    previous = None
    counted_used: dict[int, tuple] = {}  # each sensor's last counted used reading's ray
    counted_any: dict[int, tuple] = {}  # and its last counted reading's, used or not
    rays: list[tuple] = []  # used readings to cast: x, y, angle, pins_off, bases, reading (in)
    scored: list[tuple] = []  # readings over CLOSE_MM to cast, as rays, and their confidence
    for u in updates:
        moved = _moved(previous, u)
        used_now = 0
        pins, bases = u.stat("pins_off") or 0, u.stat("bases_scored") or 0
        for i, row in enumerate(u.readings):
            mm = row[0]
            pool.readings += 1
            conf, size, velocity, status = (
                u.reading(i, "confidence"), u.reading(i, "size"), u.reading(i, "velocity"),
                u.reading(i, "status"),
            )  # fmt: skip
            if mm >= NO_READING_MM:
                pool.nothing += 1
                if conf is not None:
                    pool.nothing_conf += 1
                    pool.nothing_conf0 += conf == 0
                if size is not None:
                    pool.nothing_size += 1
                    pool.nothing_size_minus1 += size == -1
                if velocity is not None:
                    pool.nothing_velocity += 1
                    pool.nothing_velocity0 += velocity == 0
            else:
                pool.max_mm = max(pool.max_mm, mm)
                pool.beyond_2000 += mm > 2000
                if size is not None:
                    pool.in_range_sized += 1
                    pool.in_range_size_minus1 += size == -1
                if 20 <= mm <= CLOSE_MM and conf is not None:
                    pool.close += 1
                    pool.close_conf10 += conf == 10
                    pool.close_conf63 += conf == 63
                if moved and previous is not None and i < len(previous.readings):
                    before = previous.readings[i][0]
                    if before < NO_READING_MM:
                        pool.moving_pairs += 1
                        pool.moving_repeats += before == mm
            if status == 0:
                used_now += 1
                if _counts(counted_used, i, row):
                    rays.append((row[1], row[2], row[3], pins, bases, mm / MM_PER_IN))
            if conf is not None and CLOSE_MM < mm < NO_READING_MM and _counts(counted_any, i, row):
                scored.append((row[1], row[2], row[3], pins, bases, mm / MM_PER_IN, conf))
        if u.readings and u.reading(0, "status") is not None:
            pool.used_per_update.append(used_now)
        ess = u.stat("ess")
        if ess is not None and math.isfinite(ess):
            pool.ess.append(ess)
        pool.resamples += int(u.stat("resampled") or 0)
        pool.collapses += int(u.stat("collapsed") or 0)
        compute = u.stat("compute_ms")
        if compute is not None and math.isfinite(compute):  # (NaN: not reported, as on FBLib)
            pool.compute_ms.append(compute)
        particles = u.stat("valid_particles")
        if particles is not None:
            pool.particles = max(pool.particles, int(particles))
        if previous is not None:
            pool.period_ms.append((u.t - previous.t) * 1000)
            gap = _correction(previous, u)
            if gap is not None:
                pool.jitter.append(gap)
                pool.jumps += gap > 1.0
        previous = u
    if rays:
        a = np.array(rays, dtype=float)
        distance, kind = team_map.cast(a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4])
        residual = a[:, 5] - distance
        pool.used += len(a)
        pool.used_off += int(np.sum(np.abs(residual) > OFF_IN))
        wall = kind == TARGETS.index("wall")
        pool.used_wall += int(wall.sum())
        pool.used_wall_short += int(np.sum(wall & (residual < -OFF_IN)))
        pool.used_wall_long += int(np.sum(wall & (residual > OFF_IN)))
    if scored:
        a = np.array(scored, dtype=float)
        distance, kind = team_map.cast(a[:, 0], a[:, 1], a[:, 2], a[:, 3], a[:, 4])
        residual, conf = a[:, 5] - distance, a[:, 6]
        wall = kind == TARGETS.index("wall")
        rows = (conf == 63, (conf == 63) & wall, (conf >= 40) & (conf < 63),
                (conf >= 20) & (conf < 40), conf < 20)  # fmt: skip
        for name, row in zip(CONFIDENCE_ROWS, rows, strict=True):
            pool.scored.setdefault(name, []).extend(residual[row].tolist())
    pool.lag_ms += _lags(updates)
    pool.delay_runs += _delay_runs(updates, team_map)
    ticks, repeats, ms = _changing(updates)
    pool.changing += ticks
    pool.changing_repeats += repeats
    pool.changing_ms += ms


def used_residuals(
    log: MclLog,
    team_map: TeamMap = TeamMap(),
    *,
    truth: np.ndarray | None = None,
    check_heights: bool = False,
) -> dict[str, int | float | None]:
    """Compare the same used rays from the reported pose and optional simulator truth.

    Use simulated logs with sensor origins in the reported pose frame (FBLib).
    Truth rows are (log seconds, x inches, y inches, heading degrees CCW). Subtract
    the MCL start time from telemetry before calling. Use the update time, retaining
    sensor lag as part of the error. Keep parked readings once in the logged frame.
    """
    if not log.updates:
        raise ValueError("An MCL log needs at least one update")
    poses = None
    if truth is not None:
        t = np.array([u.t for u in log.updates])
        a = np.asarray(truth, dtype=float)
        if (
            a.ndim != 2
            or a.shape[1] != 4
            or len(a) < 2
            or not np.isfinite(a).all()
            or np.any(np.diff(a[:, 0]) <= 0)
            or t.min() < a[0, 0]
            or t.max() > a[-1, 0]
        ):
            raise ValueError(
                "Truth must span the log with strictly increasing, finite t,x,y,heading rows"
            )
        poses = np.column_stack(
            [np.interp(t, a[:, 0], v) for v in (a[:, 1], a[:, 2], np.unwrap(np.radians(a[:, 3])))]
        )
    last = {}
    rays = []
    used = ticks = 0
    for j, u in enumerate(log.updates):
        ticks += u.reading(0, "status") is not None
        for i, row in enumerate(u.readings):
            if u.reading(i, "status") != 0:
                continue
            used += 1
            if not _counts(last, i, row):
                continue
            mm, x, y, angle = row[:4]
            tx, ty, ta = x, y, angle
            if poses is not None:
                ex, ey, ea = u.estimate
                px, py, pa = poses[j]
                turn = pa - ea
                c, s = math.cos(turn), math.sin(turn)
                tx = px + c * (x - ex) - s * (y - ey)
                ty = py + s * (x - ex) + c * (y - ey)
                ta += turn
            rays.append(
                (
                    x,
                    y,
                    angle,
                    tx,
                    ty,
                    ta,
                    u.stat("pins_off") or 0,
                    u.stat("bases_scored") or 0,
                    mm / MM_PER_IN,
                    i,
                )
            )
    data = np.array(rays).T

    def fraction(start, heights=False):
        if not rays:
            return None
        distance, _ = team_map.cast(
            *data[start : start + 3], data[6], data[7], height_sensor=data[9] if heights else None
        )
        return float(100 * np.mean(np.abs(distance - data[8]) > OFF_IN))

    result = {
        "updates": ticks,
        "counted": len(rays),
        "used_per_update": used / ticks if ticks else None,
        "off_pct": fraction(0),
        "truth_off_pct": fraction(3) if poses is not None else None,
    }
    if check_heights:
        result["height_off_pct"] = fraction(0, True)
    return result


def _counts(last: dict[int, tuple], sensor: int, row) -> bool:
    """Whether ``sensor``'s reading (its log line ``row``) counts, a parked robot's once: only
    when the sensor has moved more than KEEP_IN or turned more than KEEP_DEG since its last
    counted reading (the review's rule; ``last`` keeps that one's ray)."""
    before = last.get(sensor)
    if before is not None:
        turned = abs(math.degrees(math.remainder(row[3] - before[2], math.tau)))
        if math.hypot(row[1] - before[0], row[2] - before[1]) <= KEEP_IN and turned <= KEEP_DEG:
            return False
    last[sensor] = (row[1], row[2], row[3])
    return True


def _step(update, name: str) -> float | None:
    """One of the odometry step's numbers an update logs (d_vert, d_horiz, d_theta); None where
    the log hasn't it, in its format or as a number: the six-bar program on FBLib writes NaN,
    FBLib's MCL not reporting the step it applied."""
    value = update.stat(name)
    return value if value is not None and math.isfinite(value) else None


def _moved(a, b) -> bool:
    if a is None:
        return False
    d_vert = _step(b, "d_vert")
    if d_vert is not None:
        return abs(d_vert) > 0.03 or abs(_step(b, "d_theta") or 0) > 0.002
    return math.dist(a.estimate[:2], b.estimate[:2]) > 0.03


def _correction(a, b) -> float | None:
    """How far MCL moved its estimate beyond what odometry moved the robot this update (in)."""
    d_vert, d_horiz = _step(b, "d_vert"), _step(b, "d_horiz")
    if d_vert is None:
        return None
    theta = a.estimate[2] + 0.5 * math.remainder(b.estimate[2] - a.estimate[2], math.tau)
    ox = d_vert * math.cos(theta) + (d_horiz or 0) * math.sin(theta)
    oy = d_vert * math.sin(theta) - (d_horiz or 0) * math.cos(theta)
    mx, my = b.estimate[0] - a.estimate[0], b.estimate[1] - a.estimate[1]
    return math.hypot(mx - ox, my - oy)


def _changing(updates) -> tuple[int, int, float]:
    """Of the ticks a sensor's scene changed on (its readings either side at least
    ``CHANGING_MM`` apart, all three in range), how many repeated the reading before, and
    those ticks' lengths summed (ms). A sample every P ms read by a loop every T ms repeats
    1 - T/P of them; where the scene changes slowly, equal readings repeat as well, which
    ``repeats_while_moving_pct`` counts."""
    if len(updates) < 3:
        return 0, 0, 0.0
    width = max(len(u.readings) for u in updates)
    mm = np.full((len(updates), width), float(NO_READING_MM))
    for k, u in enumerate(updates):
        for i, row in enumerate(u.readings):
            mm[k, i] = row[0]
    a, b, c = mm[:-2], mm[1:-1], mm[2:]
    counted = (np.maximum(np.maximum(a, b), c) < NO_READING_MM) & (np.abs(c - a) >= CHANGING_MM)
    t = np.array([u.t for u in updates])
    lengths = (t[1:-1] - t[:-2]) * 1000  # each counted tick's, since the tick before
    return int(counted.sum()), int((counted & (a == b)).sum()), float(counted.sum(1) @ lengths)


def _sample_period(p: _Pool) -> float | None:
    """The sensors' sample period (ms) the repeats imply: the counted ticks' time over the new
    samples among them. Each new sample shows up on one tick, while the loop is quicker than
    the sensor, so it holds for any mix of tick lengths: a steady loop of T ms (T / (1 - the
    share repeated)) or the team's since 1862a9e, which waits 25 ms driving and 35 ms not."""
    if not p.changing or p.changing_repeats >= p.changing:
        return None
    return _r(p.changing_ms / (p.changing - p.changing_repeats), 1)


def _delay_runs(updates, team_map: TeamMap) -> list[tuple[int, np.ndarray]]:
    """The runs that tell how far each sensor's readings trail the tracking wheel, the
    review's way: DELAY_TICKS or more ticks in a row in which one sensor's reading was used,
    DELAY_MM apart (with confidence DELAY_CONFIDENCE or more past CLOSE_MM), and its ray, as
    the log records it, met the same bare wall of the team's map. The robot's pose is dead-
    reckoned from the logged wheel and heading increments (d_vert, d_horiz, d_theta),
    anchored at MCL's estimate on the run's first tick, and for each delay in DELAY_TRIALS_MS
    the wall's distance along the sensor's ray is taken from the pose that long before each
    reading. A run counts when that distance changes DELAY_SPAN_IN or more; it gives, by
    delay, the sums of its readings (mm) against those distances (in), each less its mean:
    S_yy, S_yd, S_dd (a 3 x delays array), for a fit with an offset and a scale of its own."""
    if len(updates) < DELAY_TICKS + 1 or _step(updates[1], "d_vert") is None:
        return []
    width = min(len(u.readings) for u in updates)
    if width == 0 or updates[1].reading(0, "status") is None:
        return []
    t = np.array([u.t for u in updates])
    est = np.array([u.estimate for u in updates])
    inc = np.array([[u.stat(k) or 0.0 for k in ("d_vert", "d_horiz", "d_theta")] for u in updates])
    lines = np.array([[u.readings[i][:4] for i in range(width)] for u in updates])
    conf = np.array([[u.reading(i, "confidence") for i in range(width)] for u in updates], float)
    status = np.array([[u.reading(i, "status") for i in range(width)] for u in updates], float)
    # where each sensor sits on the robot: its ray as the code casts it (the heading this
    # update, the position the update before)
    theta = est[1:, 2:3]
    rel_x, rel_y = lines[1:, :, 1] - est[:-1, 0:1], lines[1:, :, 2] - est[:-1, 1:2]
    turn = lines[1:, :, 3] - theta
    mount = np.stack([
        np.median(np.cos(theta) * rel_x + np.sin(theta) * rel_y, axis=0),
        np.median(-np.sin(theta) * rel_x + np.cos(theta) * rel_y, axis=0),
        np.arctan2(np.mean(np.sin(turn), axis=0), np.mean(np.cos(turn), axis=0)),
    ], axis=1)  # fmt: skip
    # what each logged ray meets on the map, and which wall (WALLS' order) if a wall
    flat = lines.reshape(-1, 4)
    pins = np.repeat([u.stat("pins_off") or 0 for u in updates], width)
    bases = np.repeat([u.stat("bases_scored") or 0 for u in updates], width)
    distance, kind = team_map.cast(flat[:, 1], flat[:, 2], flat[:, 3], pins, bases)
    hit_x = flat[:, 1] + distance * np.cos(flat[:, 3])
    hit_y = flat[:, 2] + distance * np.sin(flat[:, 3])
    which = np.argmin(np.abs(np.stack([hit_y + 70.2, hit_x - 70.2, hit_y - 70.2, hit_x + 70.2])), 0)
    wall = np.where(kind == TARGETS.index("wall"), which, -1).reshape(len(updates), width)
    mm = lines[:, :, 0]
    good = (status == 0) & (mm >= DELAY_MM[0]) & (mm <= DELAY_MM[1])
    good &= (mm <= CLOSE_MM) | (conf >= DELAY_CONFIDENCE)
    wall = np.where(good, wall, -1)
    heading = est[0, 2] + np.cumsum(inc[:, 2]) - inc[0, 2]  # the IMU's, from the first update
    runs = []
    for i in range(width):
        k = 0
        while k < len(updates):
            w = wall[k, i]
            end = k + 1
            while end < len(updates) and w >= 0 and wall[end, i] == w:
                end += 1
            if w >= 0 and end - k >= DELAY_TICKS:
                sums = _delay_sums(t, est, inc, heading, mm[k:end, i], mount[i], int(w), k, end)
                if sums is not None:
                    runs.append((i, sums))
            k = end
    return runs


def _delay_sums(t, est, inc, heading, readings, mount, wall, first, end) -> np.ndarray | None:
    """One run's sums by trial delay (``_delay_runs``), its ticks ``first`` to ``end``."""
    lo = max(int(np.searchsorted(t, t[first] - DELAY_TRIALS_MS[-1] / 1000 - 0.05)) - 1, 0)
    hi = min(int(np.searchsorted(t, t[end - 1] - DELAY_TRIALS_MS[0] / 1000 + 0.05)) + 1, len(t))
    ticks = np.arange(lo, hi)
    th = heading[ticks] - heading[first] + est[first, 2]  # anchored at MCL's heading
    mid = th - 0.5 * inc[ticks, 2]  # each update's motion at the heading halfway through it
    step_x = inc[ticks, 0] * np.cos(mid) + inc[ticks, 1] * np.sin(mid)
    step_y = inc[ticks, 0] * np.sin(mid) - inc[ticks, 1] * np.cos(mid)
    step_x[0] = step_y[0] = 0.0
    cx, cy = np.cumsum(step_x), np.cumsum(step_y)
    at = first - lo
    px, py = est[first, 0] + cx - cx[at], est[first, 1] + cy - cy[at]
    y = readings - readings.mean()
    sums = np.empty((3, len(DELAY_TRIALS_MS)))
    for j, delay in enumerate(DELAY_TRIALS_MS):
        when = t[first:end] - delay / 1000
        x0, y0, h = (np.interp(when, t[ticks], v) for v in (px, py, th))
        ox = x0 + np.cos(h) * mount[0] - np.sin(h) * mount[1]
        oy = y0 + np.sin(h) * mount[0] + np.cos(h) * mount[1]
        ray = h + mount[2]
        with np.errstate(divide="ignore", invalid="ignore"):
            if wall % 2 == 0:  # the bottom (y = -70.2) or top (70.2) wall
                d = ((70.2 if wall == 2 else -70.2) - oy) / np.sin(ray)
            else:  # the right (x = 70.2) or left (-70.2)
                d = ((70.2 if wall == 1 else -70.2) - ox) / np.cos(ray)
        if not np.all(np.isfinite(d)):
            return None
        if delay == 0 and np.ptp(d) < DELAY_SPAN_IN:
            return None
        dc = d - d.mean()
        sums[:, j] = (y @ y, y @ dc, dc @ dc)
    return sums


def _best_delay(sums: np.ndarray) -> float | None:
    """The trial delay whose wall distances fit a run's readings best (``sums``: S_yy, S_yd,
    S_dd by delay), refined by a parabola through it and its neighbours; None if the best is
    at either end."""
    s_yy, s_yd, s_dd = sums
    with np.errstate(divide="ignore", invalid="ignore"):
        error = s_yy - s_yd**2 / s_dd
    if not np.all(np.isfinite(error)):
        return None
    m = int(np.argmin(error))
    if m in (0, len(error) - 1):
        return None
    a, b, c = error[m - 1 : m + 2]
    step = DELAY_TRIALS_MS[1] - DELAY_TRIALS_MS[0]
    curve = a - 2 * b + c
    return float(DELAY_TRIALS_MS[m] + (0.5 * step * (a - c) / curve if curve > 0 else 0.0))


def _delays(runs: list[tuple[int, np.ndarray]], sensors: int) -> dict[str, Any]:
    """How far each sensor's readings trail the tracking wheel (ms): the median of its runs'
    best delays, each run fitted alone (pooled, a few long runs outweigh the rest), with the
    median's standard error from the runs' spread; and all but the left and right together."""

    def one(best: list[float]) -> dict[str, Any]:
        if not best:
            return {"ms": None, "error_ms": None, "runs": 0}
        q1, median, q3 = np.percentile(best, [25, 50, 75])
        error = 1.2533 * (q3 - q1) / 1.349 / math.sqrt(len(best)) if len(best) >= 3 else None
        return {"ms": _r(median, 1), "error_ms": _r(error, 1), "runs": len(best)}

    names = list(SENSOR_NAMES)
    if sensors != len(SENSOR_NAMES):
        names = [f"sensor {i}" for i in range(sensors)]
    best = [(names[i], _best_delay(s)) for i, s in runs if i < len(names)]
    best = [(name, b) for name, b in best if b is not None]
    found = {name: one([b for n, b in best if n == name]) for name in names}
    found["all"] = one([b for n, b in best if n not in SIDEWAYS])
    return found


def _confidence(p: _Pool) -> dict[str, Any]:
    """The packet's section 4.7 table: readings over CLOSE_MM, used or not, a parked robot's
    once, by confidence; their residual against the map from the rays the log records."""
    found = {}
    for name in CONFIDENCE_ROWS:
        r = np.abs(np.array(p.scored.get(name, [])))
        found[name] = {
            "readings": len(r),
            "median_in": _r(float(np.median(p.scored[name]))) if len(r) else None,
            "within_1in_pct": _pct(int(np.sum(r <= 1.0)), len(r)),
            "within_2in_pct": _pct(int(np.sum(r <= 2.0)), len(r)),
            "over_3in_pct": _pct(int(np.sum(r > OFF_IN)), len(r)),
        }  # fmt: skip
    return found


def _lags(updates) -> list[float]:
    """The estimate's lag behind odometry (ms), one a window of ``WINDOW_S`` the robot drove
    through: the delay of the dead-reckoned track that best lines it up with the estimate's,
    each less its mean offset. (The review measured 16 ms on 11/29's logs its own way; this
    measures 9.5 ms on them: compare real and simulated logs by this one.)"""
    if len(updates) < 20 or _step(updates[1], "d_vert") is None:
        return []
    t = np.array([u.t for u in updates])
    est = np.array([u.estimate[:2] for u in updates])
    dead = np.zeros_like(est)
    for k in range(1, len(updates)):
        a, b = updates[k - 1], updates[k]
        d_vert = b.stat("d_vert") or 0.0
        theta = b.estimate[2] - 0.5 * math.remainder(b.estimate[2] - a.estimate[2], math.tau)
        dead[k] = dead[k - 1] + d_vert * np.array([math.cos(theta), math.sin(theta)])
    shifts = np.arange(-0.040, 0.0805, 0.0005)
    lags = []
    start = 0
    while start < len(t):
        stop = np.searchsorted(t, t[start] + WINDOW_S)
        if stop - start >= 6:
            window = slice(start, stop)
            path = np.sum(np.hypot(*np.diff(est[window], axis=0).T))
            if path > 3.0:  # the robot drove: the lag shows
                costs = []
                for shift in shifts:
                    at = t[window] - shift
                    shifted = np.column_stack(
                        [np.interp(at, t, dead[:, 0]), np.interp(at, t, dead[:, 1])]
                    )
                    gap = est[window] - shifted
                    costs.append(np.sum((gap - gap.mean(axis=0)) ** 2))
                best = int(np.argmin(costs))
                # (at a steady speed, a delay is only an offset: such windows can't tell it)
                telling = max(costs) - costs[best] > 1e-3
                if telling and 0 < best < len(shifts) - 1:
                    lags.append(float(shifts[best] * 1000))
        start = max(stop, start + 1)
    return lags


def _pct(part: int, whole: int) -> float | None:
    return _r(100.0 * part / whole) if whole else None


def _r(value: float | None, digits: int = 2) -> float | None:
    return None if value is None else round(float(value), digits)


def _quantile(values: list[float], q: float) -> float | None:
    return _r(float(np.quantile(values, q))) if values else None


def _report(p: _Pool) -> dict[str, Any]:
    return {
        "formats": sorted(p.formats),  # sensor-line widths seen: 4, 5 or 8
        "updates": p.updates,
        "seconds": _r(p.seconds, 1),
        "readings": p.readings,
        "sensor": {
            "nothing_pct": _pct(p.nothing, p.readings),
            "nothing_confidence_0_pct": _pct(p.nothing_conf0, p.nothing_conf),
            "nothing_size_minus1_pct": _pct(p.nothing_size_minus1, p.nothing_size),
            "nothing_velocity_0_pct": _pct(p.nothing_velocity0, p.nothing_velocity),
            "close_confidence_10_pct": _pct(p.close_conf10, p.close),
            "close_confidence_63_pct": _pct(p.close_conf63, p.close),
            "in_range_size_minus1_pct": _pct(p.in_range_size_minus1, p.in_range_sized),
            "max_mm": _r(p.max_mm, 0),
            "beyond_2000mm_pct": _pct(p.beyond_2000, p.readings),
            "repeats_while_moving_pct": _pct(p.moving_repeats, p.moving_pairs),
            "repeats_while_changing_pct": _pct(p.changing_repeats, p.changing),
            "sample_period_ms": _sample_period(p),
        },
        "filter": {
            "used_per_update": _r(st.fmean(p.used_per_update)) if p.used_per_update else None,
            "used_off_map_pct": _pct(p.used_off, p.used),
            "used_wall_short_pct": _pct(p.used_wall_short, p.used_wall),
            "used_wall_long_pct": _pct(p.used_wall_long, p.used_wall),
            "lag_ms": {"median": _quantile(p.lag_ms, 0.5), "windows": len(p.lag_ms)},
            "jitter_rms_in": _r(math.sqrt(st.fmean(j * j for j in p.jitter)), 3)
            if p.jitter
            else None,
            "jumps_over_1in_pct": _pct(p.jumps, len(p.jitter)),
            "ess_median": _quantile(p.ess, 0.5),
            "particles": p.particles or None,
            "resamples_per_s": _r(p.resamples / p.stats_seconds) if p.stats_seconds else None,
            "collapses": p.collapses if p.stats_seconds else None,
            "compute_ms": {
                "median": _quantile(p.compute_ms, 0.5),
                "max": _r(max(p.compute_ms)) if p.compute_ms else None,
            },
            "period_ms": {
                "median": _quantile(p.period_ms, 0.5),
                "p90": _quantile(p.period_ms, 0.9),
                "max": _r(max(p.period_ms)) if p.period_ms else None,
            },
        },  # fmt: skip
        "confidence": _confidence(p),
        "delay": _delays(p.delay_runs, p.sensors),
    }
