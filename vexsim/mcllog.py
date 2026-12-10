"""MCL logs: a robot's Monte Carlo localization, update by update, as its code wrote it.

The format is the one team 1239E's code writes to the SD card (its ``MclTracking``; the
six-bar program on FBLib, examples/pros_projects/1239e_six_bar_fblib, writes it too) and
their log visualizer reads: a block of lines per update, numbers separated by commas,

    reading_mm, x, y, angle     a line per distance sensor: its reading (9999: nothing),
    ...                         and the ray MCL cast for it (inches; radians from +x); since
                                11/29 also its confidence, and since that afternoon its
                                object size, object velocity and status (``SENSOR_FIELDS``)
    x, y                        a line per particle it logged (one of NaNs: none; the six-bar
    ...                         program on FBLib writes that, its MCL keeping them to itself)
    t                           seconds since the log began (since MCL started)
    x, y, theta                 the estimate (inches; radians counter-clockwise from +x): as
                                it stood before this update, in the team's code before
                                ``22d5630`` (11/28), after it since (``MclLog.stale_pose``)
    std_x, std_y, ...           the particles' spread (inches); since 11/29 afternoon 22 more
                                numbers on the chassis, odometry and filter (``STATS``; the
                                ESS is NaN after a collapse, and the program on FBLib writes
                                NaN for what FBLib doesn't report: d_*, set_pose_count and
                                compute_ms)

Lines are told apart by how many numbers they have, so any number of sensors and particles
reads. ``MclLog.drawings`` turns an update into what the browser draws (rays, particles and
a 2-sigma ellipse, as the team's visualizer draws them); ``MclLog.path`` is where the robot
went by its own estimate, for a run to follow (``vexsim.runtime.follow``). The latest
format in full: docs/research/1239e_mcl_sensor_packet.md, Appendix A.
"""

from __future__ import annotations

import math
import statistics as st
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

NO_READING_MM = 9000  # PROS reads 9999 mm when a distance sensor sees nothing
MM_PER_IN = 25.4
NO_READING_IN = 10.0  # how long a ray that read nothing is drawn
# A sensor line's numbers, as many as the log's format has (4, 5 or 8)
SENSOR_FIELDS = ("mm", "x", "y", "angle", "confidence", "size", "velocity", "status")
# What a sensor line's status says of the reading (``MclTracking``'s SENSOR_* codes)
STATUS = ("used", "disabled", "out of range", "low confidence", "exclusion line", "wall angle")
# The line after the estimate: the spread, and since 11/29 afternoon the rest (24 in all).
# chassis_*: LemLib's pose after this update's sync (theta in VEX degrees, clockwise from
# +y); speed_*: lemlib::getSpeed (in/s, deg/s); d_*: the motion predict() applied (in, rad);
# vertical_deg, horizontal_deg: the tracking wheels' cumulative degrees; imu_theta: the
# IMU's heading (radians from +x); ess (NaN after a collapse), resampled, collapsed,
# valid_particles; sync: the share LemLib's pose moved toward MCL's; pins_off, bases_scored:
# the 12-bit and 4-bit masks; set_pose_count, marker, compute_ms (this update's so far).
STATS = (
    "std_x", "std_y", "chassis_x", "chassis_y", "chassis_theta", "speed_x", "speed_y",
    "speed_theta", "d_vert", "d_horiz", "d_theta", "vertical_deg", "horizontal_deg",
    "imu_theta", "ess", "resampled", "collapsed", "valid_particles", "sync", "pins_off",
    "bases_scored", "set_pose_count", "marker", "compute_ms",
)  # fmt: skip
MAX_BYTES = 64 * 1024 * 1024


class MclLogError(ValueError):
    """Not an MCL log, or not one that reads."""


@dataclass(frozen=True)
class Update:
    """One MCL update."""

    t: float  # s since the log began
    sensors: tuple[tuple[float, float, float, float], ...]  # mm; ray origin x, y (in); angle (rad)
    particles: tuple[tuple[float, float], ...]
    estimate: tuple[float, float, float]  # x, y (in), theta (rad, counter-clockwise from +x)
    spread: tuple[float, float]  # standard deviation in x and y (in)
    readings: tuple[tuple[float, ...], ...] = ()  # each sensor line in full (SENSOR_FIELDS)
    stats: tuple[float, ...] = ()  # the line after the estimate in full (STATS)

    def reading(self, sensor: int, name: str) -> float | None:
        """One of a sensor line's numbers by its name in ``SENSOR_FIELDS``; None if the
        log's format hasn't it."""
        k = SENSOR_FIELDS.index(name)
        row = self.readings[sensor] if sensor < len(self.readings) else ()
        return row[k] if k < len(row) else None

    def stat(self, name: str) -> float | None:
        """One of the numbers after the estimate by its name in ``STATS``; None if the log's
        format hasn't it."""
        k = STATS.index(name)
        return self.stats[k] if k < len(self.stats) else None


def _numbers(line: str) -> tuple[float, ...]:
    """A line's numbers; NaN (and inf) read, for the caller to judge."""
    return tuple(float(v) for v in line.split(",") if v.strip())


def parse(text: str) -> list[Update]:
    """Every complete update in a log's text; a cut-off last one (the robot was switched
    off while it wrote) is left out. Raises MclLogError if the text isn't an MCL log."""
    updates: list[Update] = []
    sensors: list = []
    particles: list = []
    t: float | None = None
    estimate: tuple | None = None
    width: int | None = None  # the numbers after the estimate, as the log's first update has them
    for number, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        try:
            values = _numbers(line)
        except ValueError:
            values = ()
        n = len(values)
        if estimate is not None:  # after the estimate: the spread (and more) ends the update
            if not (n == 2 or n == len(STATS)) or not all(map(math.isfinite, values[:2])):
                break
            if width is not None and n != width:
                break  # (its spread alone: the line was cut off, as the robot was switched off)
            width = n
            update = Update(t, tuple(r[:4] for r in sensors), tuple(particles), estimate,
                            values[:2], tuple(sensors), values)  # fmt: skip
            updates.append(update)
            sensors, particles, t, estimate = [], [], None, None
        elif n == 2 and t is None and all(map(math.isnan, values)):
            continue  # a particle line of NaNs: none logged (FBLib's MCL doesn't give them out)
        elif not all(map(math.isfinite, values)):  # (NaN only after the estimate)
            break
        elif t is not None:  # after the time: the estimate
            if n != 3:
                break
            estimate = values
        elif n in (4, 5, len(SENSOR_FIELDS)) and not particles:
            sensors.append(values)
        elif n == 2:
            particles.append(values)
        elif n == 1:
            t = values[0]
        else:
            break
        if not updates and number > 2000:  # nothing like an update this far in
            break
    if not updates:
        raise MclLogError("not an MCL log: no update in it reads")
    return updates


def looks_like_one(text: str) -> bool:
    """Whether the start of a file is an MCL log's (for finding them in a workspace)."""
    try:
        return len(parse(text)) > 0
    except MclLogError:
        return False


@dataclass
class MclLog:
    name: str
    updates: list[Update]

    @classmethod
    def read(cls, path: str | Path) -> MclLog:
        path = Path(path)
        try:
            if path.stat().st_size > MAX_BYTES:
                raise MclLogError(f"{path.name} is too big to be an MCL log")
            text = path.read_text(encoding="utf-8", errors="replace")
        except OSError as exc:
            raise MclLogError(f"can't read {path.name}: {exc.strerror or exc}") from None
        return cls(path.name, parse(text))

    @property
    def start_t(self) -> float:
        return self.updates[0].t

    @property
    def duration(self) -> float:
        return self.updates[-1].t - self.updates[0].t

    @property
    def start(self) -> tuple[float, float, float]:
        """Where MCL started: x, y (in) and heading (degrees counter-clockwise from +x)."""
        x, y, theta = self.updates[0].estimate
        return (x, y, math.degrees(theta))

    def times(self) -> list[float]:
        """Each update's time, from the first update."""
        return [u.t - self.start_t for u in self.updates]

    def estimates(self) -> list[tuple[float, float, float]]:
        """Each update's estimate: x, y (in) and heading (degrees counter-clockwise from +x)."""
        return [(x, y, math.degrees(theta)) for x, y, theta in (u.estimate for u in self.updates)]

    @cached_property
    def stale_pose(self) -> bool:
        """Whether each update logged the estimate from the update before it, as the team's
        code did before ``22d5630`` (11/28), rather than its own. Where the log has the
        chassis's pose (``STATS``, since 11/29 afternoon), whichever estimate keeps step with
        it is the one logged then (``_stale_by_chassis``). Otherwise by the rays: an update's
        sensor lines give the rays MCL cast this update, from the estimate before it; a
        mount keeps its distance from the pose its ray started from, so whichever estimate
        they keep their distance from is the one they started from. (The six-bar program on
        FBLib logs its rays from the estimate it logs, so only its chassis tells.)"""
        by_chassis = self._stale_by_chassis()
        if by_chassis is not None:
            return by_chassis
        own, before = [], []
        for previous, update in zip(self.updates, self.updates[1:], strict=False):
            if update.sensors:
                ox, oy = update.sensors[0][1], update.sensors[0][2]
                own.append(math.hypot(ox - update.estimate[0], oy - update.estimate[1]))
                before.append(math.hypot(ox - previous.estimate[0], oy - previous.estimate[1]))
        if len(own) < 3:
            return True  # (nothing to tell them apart by: the older format)
        return st.pstdev(own) <= st.pstdev(before)

    def _stale_by_chassis(self) -> bool | None:
        """Whether the estimates trail the chassis's pose by an update. Each update logs the
        chassis's pose as it was then: an estimate from then differs from it by how far MCL
        and the chassis disagree, which changes slowly, and one from the update before by
        that and the robot's motion over the update besides. None where the log hasn't the
        chassis's pose, or the robot moved too little to tell."""
        chassis = [(u.stat("chassis_x"), u.stat("chassis_y")) for u in self.updates]
        known = all(v is not None and math.isfinite(v) for c in chassis for v in c)
        if len(chassis) < 3 or not known:
            return None
        estimates = [u.estimate[:2] for u in self.updates]

        def spread(pairs) -> float:
            return st.pvariance([e[0] - c[0] for e, c in pairs]) + st.pvariance(
                [e[1] - c[1] for e, c in pairs]
            )

        then = spread(list(zip(estimates[1:], chassis[1:], strict=True)))
        before = spread(list(zip(estimates[1:], chassis[:-1], strict=True)))
        if abs(then - before) <= 1e-6 + 0.05 * max(then, before):
            return None
        return before < then

    def path(self) -> tuple[list[float], list[tuple[float, float, float]]]:
        """Where the robot went by its estimate: times from the first update, and poses
        (x, y in inches, theta in radians, unwrapped). Where an update logged the estimate
        from the update before it (``stale_pose``), each goes with the time of the update
        before."""
        if len(self.updates) < 3:
            raise MclLogError("an MCL log needs 3 updates or more to follow")
        if self.stale_pose:
            times = [u.t - self.start_t for u in self.updates[:-1]]
            later = self.updates[1:]
        else:
            times = [u.t - self.start_t for u in self.updates]
            later = self.updates
        poses = []
        theta = later[0].estimate[2]
        for u in later:
            x, y, t = u.estimate
            theta += math.remainder(t - theta, math.tau)
            poses.append((x, y, theta))
        return times, poses

    def drawings(self, update: Update) -> dict[str, list[list]]:
        """An update as the browser draws it (``vexsim.runtime.drawing`` shapes): each
        sensor's ray to what it read, the particles, and the 2-sigma ellipse of their spread
        around the estimate (as the team's visualizer draws them)."""
        rays = []
        for mm, x, y, angle in update.sensors:
            seen = mm < NO_READING_MM
            length = mm / MM_PER_IN if seen else NO_READING_IN
            end = (x + length * math.cos(angle), y + length * math.sin(angle))
            rays.append(["line", *(_r(v) for v in (x, y, *end)), "yellow" if seen else "muted"])
            if seen:
                rays.append(["point", _r(end[0]), _r(end[1]), "yellow", 5])
        particles = [["point", _r(x), _r(y), "violet", 4] for x, y in update.particles]
        x, y, _ = update.estimate
        sx, sy = update.spread
        spread = [["ellipse", _r(x), _r(y), _r(2 * sx), _r(2 * sy), 0, "blue"]]
        return {"rays": rays, "particles": particles, "spread": spread}

    def summary(self) -> dict:
        """What the log says about how MCL ran."""
        gaps = [(b.t - a.t) * 1000 for a, b in zip(self.updates, self.updates[1:], strict=False)]
        readings = [s[0] for u in self.updates for s in u.sensors]
        spread = [math.hypot(*u.spread) for u in self.updates]
        x, y, heading = self.start
        return {
            "updates": len(self.updates),
            "duration_s": round(self.duration, 3),
            "sensors": len(self.updates[0].sensors),
            "particles": len(self.updates[0].particles),
            "start": [round(x, 2), round(y, 2), round(heading, 2)],
            "interval_ms": [_r(st.median(gaps)), _r(_quantile(gaps, 0.95)), _r(max(gaps))]
            if gaps
            else None,
            "no_reading_pct": _r(100 * st.fmean(r >= NO_READING_MM for r in readings))
            if readings
            else None,
            "spread_in": [_r(st.median(spread)), _r(_quantile(spread, 0.95))],
        }


def _quantile(values: list[float], q: float) -> float:
    values = sorted(values)
    return values[min(int(q * len(values)), len(values) - 1)]


def _r(value: float) -> float:
    return round(float(value), 3)
