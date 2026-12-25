"""Where the robot was as it turned in the distance sweeps, and each distance sensor's scale and
delay: both found together, from what the sensors read.

A robot turning in place doesn't turn about its middle. It turns about wherever its wheels' grip
balances, which can be over an axle, several inches from there, and depends on its friction and
its balance point far more finely than either is ever known. So nothing here simulates the
drive: the walls and elements the sensors saw, from a spot that was measured, say where the
robot went.

What isn't known is solved for by least squares over every new reading, robustly (a beam that
glanced off, or met something the field's config doesn't have, counts for little):

  each sweep    where the robot was put, near its spot; the point it turned about, in the
                robot's frame, as the turn went on; and how fast its IMU drifted
  each sensor   its scale and its delay; and its mount, near where the config says it is
  the IMU       what is left of its scale error

Each starts from what is believed, with how far off that may be (``Belief``), and stays near it
where the readings can't tell. How well the scales and delays are known counts all of it: a
robot put down a degree off, or a sensor mounted a degree off, reads much as one whose sensors
are 17 ms late. A sweep that turns back again tells those apart, as a late reading is then off
the other way.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from vexsim.calibration.log import RobotLog
from vexsim.calibration.plan import ray_lengths
from vexsim.config.field import FieldConfig
from vexsim.config.robot import DistanceConfig, RobotConfig


@dataclass(frozen=True)
class Belief:
    """How far off each thing may be, as one standard deviation, before any reading is seen."""

    spot_in: float = 0.5  # where the robot was put, measured from two walls
    spot_deg: float = 1.0
    center_in: float = 5.0  # the point it turns about, from its middle: between its axles
    center_step_in: float = 2.5  # and how much that moves in KNOT_DEG of turning
    gain: float = 0.05  # a sensor's scale (the logarithm of 1 + it)
    delay_ms: float = 40.0
    mount_in: float = 0.25  # a sensor's place, along its beam and across it, by a ruler
    mount_deg: float = 1.0  # and which way it faces
    imu_scale: float = 0.01  # an IMU nobody measured reads turns a percent or so off
    imu_drift_deg_s: float = 0.03  # and drifts a degree or two a minute


BELIEF = Belief()
KNOT_DEG = 45.0  # the point it turns about goes in straight lines between knots this far apart
DELAYS_MS = (0.0, 100.0)
SQUARE_ENOUGH_DEG = 55.0  # past this off square a beam may glance off, or read a wall short
NEAREST_IN = 10.0  # closer readings have a noise of their own
FEWEST = 30  # new readings a sensor needs, for its scale and delay to be told
SECTOR_DEG = 30.0  # readings from one part of a turn this wide err together
NOISE = 0.002  # the least the readings' noise can be, as a fraction of them


@dataclass
class Sweep:
    """A sweep as it was logged: its log (each time once), the spot (in, in, deg), how far the
    IMU says the robot had turned at each row (deg, counterclockwise), and how old those
    readings were (ms)."""

    log: RobotLog
    spot: tuple[float, float, float]
    turned: np.ndarray
    imu_age_ms: float


@dataclass
class Turn:
    """Where the robot was in a sweep: its center (in) and heading (deg) in the field's frame,
    at each row's IMU sample."""

    log: RobotLog
    x: np.ndarray
    y: np.ndarray
    heading: np.ndarray
    imu_age_ms: float  # how long before its row each sample was
    known_in: float = math.nan  # how well its center is known (one standard deviation)
    put: tuple[float, float, float] = (0.0, 0.0, 0.0)  # how far from its spot (in, in, deg)
    # the point it turned about, over all its turning, in the robot's frame (in: ahead of its
    # middle, and left), and how well that's known: its covariance
    about: tuple[float, float] = (0.0, 0.0)
    about_cov: np.ndarray | None = None

    @property
    def moved_in(self) -> float:
        """The furthest the center went from where it started."""
        return float(np.max(np.hypot(self.x - self.x[0], self.y - self.y[0])))


@dataclass
class Beam:
    """What the sweeps say of one distance sensor (each ``_sd`` one standard deviation)."""

    scale: float
    scale_sd: float
    delay_ms: float  # how old a new reading is when the robot code gets it
    delay_sd: float
    returns: int  # the new readings that told
    along_in: float = 0.0  # its mount, from where the config says: along its beam,
    across_in: float = 0.0  # to the beam's left,
    turned_deg: float = 0.0  # and counterclockwise

    def placed(self, sensor: DistanceConfig) -> DistanceConfig:
        """The sensor where its readings say it is."""
        beam = math.radians(sensor.heading_deg)
        c, s = math.cos(beam), math.sin(beam)
        x, y = sensor.pos_in
        x += c * self.along_in - s * self.across_in
        y += s * self.along_in + c * self.across_in
        heading = sensor.heading_deg + self.turned_deg
        return sensor.model_copy(update={"pos_in": (x, y), "heading_deg": heading})


def new_readings(mm: np.ndarray) -> np.ndarray:
    """The rows with a new reading (a sensor's last one is read again until its next)."""
    with np.errstate(invalid="ignore"):
        return np.r_[False, mm[1:] != mm[:-1]] & np.isfinite(mm)


class _Path:
    """A sweep's path as its unknowns make it: where the robot was put (dx, dy, dheading), its
    IMU's drift, then the point it turned about at each knot (how far ahead of its middle, then
    how far left)."""

    KNOTS = 4  # where those begin

    def __init__(self, sweep: Sweep):
        self.t = sweep.log.time_ms.astype(float)
        self.rate = np.gradient(self.t)
        self.spot = sweep.spot
        self.turned = np.radians(sweep.turned)
        # how far it had turned, whichever way: from a short average, as the IMU's noise would
        # add up standing still
        smooth = np.convolve(np.pad(self.turned, 2, mode="edge"), np.full(5, 0.2), "valid")
        self.way = np.r_[0.0, np.cumsum(np.abs(np.diff(smooth)))]
        turns = math.degrees(self.way[-1]) / KNOT_DEG
        knots = np.linspace(0.0, self.way[-1], max(1, round(turns)) + 1)
        self.knots = len(knots)
        self.size = self.KNOTS + 2 * self.knots
        self.seconds = (self.t - self.t[0]) / 1000.0
        hats = np.stack([np.interp(self.way, knots, row) for row in np.eye(self.knots)], axis=1)
        self.hats = (hats[1:] + hats[:-1]) / 2

    def at(self, u: np.ndarray) -> tuple[np.ndarray, ...]:
        """The center (in) and heading (rad) at each row; and what x, then y, change by with
        each knot's point. (Turning by dh about a point moves the center by dh times how far
        away the point is, square to the way there.)"""
        h = math.radians(self.spot[2]) + u[2] + u[3] * self.seconds + self.turned
        middle, dh = (h[1:] + h[:-1]) / 2, np.diff(h)
        c = (np.cos(middle) * dh)[:, None] * self.hats
        s = (np.sin(middle) * dh)[:, None] * self.hats
        still = np.zeros((1, 2 * self.knots))
        gx = np.concatenate([still, np.cumsum(np.concatenate([s, c], axis=1), axis=0)])
        gy = np.concatenate([still, np.cumsum(np.concatenate([-c, s], axis=1), axis=0)])
        point = u[self.KNOTS :]
        return self.spot[0] + u[0] + gx @ point, self.spot[1] + u[1] + gy @ point, h, gx, gy


def ranges_in(field: FieldConfig, sensor: DistanceConfig, x, y, h, across=0.0, tilt=0.0):
    """What the sensor should read (in) with the robot at each pose (in, in, rad), its mount
    ``across`` (in) to the left of its beam and turned by ``tilt`` (rad) from the config's."""
    c, s = np.cos(h), np.sin(h)
    beam = math.radians(sensor.heading_deg)
    mx = sensor.pos_in[0] - math.sin(beam) * across
    my = sensor.pos_in[1] + math.cos(beam) * across
    inside = np.array(field.size_in) / 2 - 1e-6  # a place tried past a wall still sees the wall
    origins = np.stack([x + c * mx - s * my, y + s * mx + c * my], axis=-1)
    heights = None if sensor.height_in is None else np.full(len(origins), sensor.height_in)
    return ray_lengths(field, np.clip(origins, -inside, inside), h + beam + tilt, heights)


# Each sensor's unknowns, in order
GAIN, DELAY, ALONG, ACROSS, TILT = range(5)
# How much the robot's x, y (in) and heading, and a mount's place across its beam (in) and tilt,
# are nudged to see what a reading changes by
NUDGES = (0.02, 0.02, 1e-3, 0.02, 1e-3)


@dataclass
class _Rows:
    """One sensor's new readings in one sweep, against what the unknowns say they should be."""

    sweep: int
    sensor: int
    off: np.ndarray  # each reading's logarithm, less that of what it should be
    slope: np.ndarray  # what that changes by with each unknown
    sector: np.ndarray  # which part of the turn it's from


class _Problem:
    """The unknowns, what's believed of them, and the readings that tell."""

    def __init__(
        self,
        config: RobotConfig,
        field: FieldConfig,
        sweeps: Sequence[Sweep],
        belief: Belief,
    ):
        self.field, self.sweeps = field, sweeps
        self.sensors = [
            s
            for s in config.sensors
            if s.type == "distance" and any(f"d{s.port}_mm" in w.log for w in sweeps)
        ]
        self.paths = [_Path(w) for w in sweeps]
        ends = np.cumsum([0, *(p.size for p in self.paths)]).tolist()
        self.first = ends[:-1]  # where each sweep's unknowns begin
        self.beams = [ends[-1] + 5 * m for m in range(len(self.sensors))]  # and each sensor's
        self.imu = ends[-1] + 5 * len(self.sensors)
        self.size = self.imu + 1
        self.start = np.zeros(self.size)
        believed: list[np.ndarray] = []  # each row says one thing, over how far off it may be

        def believe(sd: float, at: int, like: int | None = None) -> None:
            row = np.zeros(self.size)
            row[at] = 1 / sd
            if like is not None:
                row[like] = -1 / sd
            believed.append(row)

        for path, a in zip(self.paths, self.first, strict=True):
            believe(belief.spot_in, a)
            believe(belief.spot_in, a + 1)
            believe(math.radians(belief.spot_deg), a + 2)
            believe(math.radians(belief.imu_drift_deg_s), a + 3)
            for point in (a + path.KNOTS, a + path.KNOTS + path.knots):
                believe(belief.center_in, point)
                for k in range(point + 1, point + path.knots):
                    believe(belief.center_step_in, k, like=k - 1)
        for sensor, b in zip(self.sensors, self.beams, strict=True):
            self.start[b + DELAY] = 20.0 if sensor.latency_ms is None else sensor.latency_ms
            believe(belief.gain, b + GAIN)
            believe(belief.delay_ms, b + DELAY)
            believe(belief.mount_in, b + ALONG)
            believe(belief.mount_in, b + ACROSS)
            believe(math.radians(belief.mount_deg), b + TILT)
        believe(belief.imu_scale, self.imu)
        self.believed = np.array(believed)
        self.fresh = []  # which sweep, which sensor, when each new reading came, the reading
        for j, sweep in enumerate(sweeps):
            t = self.paths[j].t
            came = t - np.diff(t, prepend=t[0]) / 2  # some time since the row before
            for m, sensor in enumerate(self.sensors):
                mm = sweep.log.columns.get(f"d{sensor.port}_mm")
                if mm is not None:
                    use = new_readings(mm) & (mm > 0) & (mm < 9999)
                    reading = mm[use] / 25.4 - sensor.offset_in  # (what's known of its bias)
                    if len(reading):  # (one that's stuck, or not plugged in, says nothing)
                        self.fresh.append((j, m, came[use], reading))

    def path(self, u: np.ndarray, j: int) -> tuple[np.ndarray, ...]:
        return self.paths[j].at(u[self.first[j] : self.first[j] + self.paths[j].size])

    def compare(self, u: np.ndarray) -> list[_Rows]:
        at = [self.path(u, j) for j in range(len(self.sweeps))]
        rows = [self._compare(u, at[j], j, m, came, r) for j, m, came, r in self.fresh]
        return [r for r in rows if r is not None]

    def _compare(self, u, at, j: int, m: int, came: np.ndarray, reading: np.ndarray):
        path, a, b = self.paths[j], self.first[j], self.beams[m]
        x, y, h, gx, gy = at
        when = came + self.sweeps[j].imu_age_ms - u[b + DELAY]  # by the IMU readings' clock
        there = (when >= path.t[0]) & (when <= path.t[-1])
        if not there.any():
            return None
        when, reading = when[there], reading[there]

        def then(values: np.ndarray) -> np.ndarray:
            return np.interp(when, path.t, values)

        n, turned = len(when), then(path.turned)
        pose = (then(x), then(y), then(h) - u[self.imu] * turned)
        mount = (np.full(n, u[b + ACROSS]), np.full(n, u[b + TILT]))
        tried = np.tile([*pose, *mount], len(NUDGES) + 1)  # as it is, then each one nudged
        for k, by in enumerate(NUDGES):
            tried[k, (k + 1) * n : (k + 2) * n] += by
        r, *nudged = ranges_in(self.field, self.sensors[m], *tried).reshape(-1, n)
        dx, dy, dh, dacross, dtilt = (
            (near - r) / by for near, by in zip(nudged, NUDGES, strict=True)
        )
        should = r - u[b + ALONG]
        ok = (should > NEAREST_IN) & (reading > 0) & np.isfinite(r)
        ok &= np.abs(dtilt) < r * math.tan(math.radians(SQUARE_ENOUGH_DEG))
        ok &= (np.abs(dx) < 3) & (np.abs(dy) < 3)  # (not from one thing to another)
        when, reading, should = when[ok], reading[ok], should[ok]
        dx, dy, dh, dacross, dtilt = (v[ok] for v in (dx, dy, dh, dacross, dtilt))
        # Logarithms: a plain ratio gets smaller, and so looks better, the longer a wrong path
        # makes every distance.
        off = np.log(reading / should) - u[b + GAIN]
        per = -1 / should
        slope = np.zeros((len(off), self.size))
        slope[:, a], slope[:, a + 1], slope[:, a + 2] = per * dx, per * dy, per * dh
        slope[:, a + 3] = per * dh * then(path.seconds)
        for k in range(2 * path.knots):
            slope[:, a + path.KNOTS + k] = per * (dx * then(gx[:, k]) + dy * then(gy[:, k]))
        vx, vy, vh = (then(np.gradient(v) / path.rate) for v in (x, y, h))
        slope[:, b + GAIN] = -1.0
        slope[:, b + DELAY] = -per * (dx * vx + dy * vy + dh * vh)
        slope[:, b + ALONG] = -per
        slope[:, b + ACROSS] = per * dacross
        slope[:, b + TILT] = per * dtilt
        slope[:, self.imu] = -per * dh * turned[ok]
        sector = np.floor(np.degrees(then(path.way)) / SECTOR_DEG).astype(int)
        return _Rows(j, m, off, slope, sector)


def _weights(off: np.ndarray, noise: float, strict: bool) -> np.ndarray:
    """What each reading counts for: less the further off it is (Cauchy's weights), and
    nothing (``strict``: once the path is near enough to tell) past what noise could do."""
    weight = 1 / (1 + (off / (2.5 * noise)) ** 2) / noise**2
    return np.where(np.abs(off) > 6 * noise, 0.0, weight) if strict else weight


def locate(
    config: RobotConfig,
    field: FieldConfig,
    sweeps: Sequence[Sweep],
    *,
    belief: Belief = BELIEF,
    rounds: int = 40,
) -> tuple[list[Turn], dict[int, Beam]]:
    """Each sweep's path, and each distance sensor's scale and delay (by port; those with too few
    readings to tell are left out). ``field``: as the sweeps ran on it, clear of game pieces."""
    p = _Problem(config, field, sweeps, belief)
    u, rows = p.start.copy(), p.compare(p.start)
    belief_normal = p.believed.T @ p.believed
    delays = [b + DELAY for b in p.beams]
    told = [b + k for b in p.beams for k in (GAIN, DELAY)]
    settled = np.tile([1e-5, 0.02], len(p.beams))  # a step this small changes nothing
    for round_ in range(rounds):
        if sum(len(r.off) for r in rows) < FEWEST:  # nothing to go by
            return [_turn(p, p.start, j) for j in range(len(sweeps))], {}
        off, slope = (np.concatenate([getattr(r, k) for r in rows]) for k in ("off", "slope"))
        noise = max(NOISE, 1.4826 * float(np.median(np.abs(off))))
        weight = _weights(off, noise, strict=round_ > 3)
        pull = slope.T @ (weight * off) + belief_normal @ (u - p.start)
        step = -np.linalg.solve(slope.T @ (slope * weight[:, None]) + belief_normal, pull)
        step[delays] = np.clip(step[delays], -15.0, 15.0)
        u = u + step
        u[delays] = np.clip(u[delays], *DELAYS_MS)
        rows = p.compare(u)
        if round_ > 5 and np.all(np.abs(step[told]) < settled):
            break

    # How well it's all known. Readings from one part of a turn err together (a wall that bows, a
    # path not quite of this shape), so each part counts once, unless the noise says worse.
    parts = []
    normal = belief_normal.copy()
    for r in rows:
        weight = _weights(r.off, noise, strict=True)
        normal += r.slope.T @ (r.slope * weight[:, None])
        pulled = r.slope * (weight * r.off)[:, None]
        parts += [pulled[r.sector == k].sum(axis=0) for k in np.unique(r.sector)]
    inverse = np.linalg.inv(normal)
    each = np.array(parts)
    spread = each.T @ each * len(each) / max(len(each) - 1, 1) + belief_normal
    sd = np.sqrt(np.maximum(np.diag(inverse), np.diag(inverse @ spread @ inverse)))
    beams = {}
    for m, (sensor, b) in enumerate(zip(p.sensors, p.beams, strict=True)):
        returns = sum(len(r.off) for r in rows if r.sensor == m)
        if returns < FEWEST:
            continue
        gain, delay, along, across, tilt = u[b : b + 5].tolist()
        beams[sensor.port] = Beam(
            scale=math.expm1(gain),
            scale_sd=float(sd[b + GAIN]),
            delay_ms=delay,
            delay_sd=float(sd[b + DELAY]),
            returns=returns,
            along_in=along,
            across_in=across,
            turned_deg=math.degrees(tilt),
        )
    return [_turn(p, u, j, inverse) for j in range(len(sweeps))], beams


def _turn(p: _Problem, u: np.ndarray, j: int, covariance: np.ndarray | None = None) -> Turn:
    x, y, h, gx, gy = p.path(u, j)
    path = p.paths[j]
    a, size = p.first[j], path.size
    # each knot's part in all the turning there was
    part = np.abs(np.diff(path.way)) @ path.hats / max(path.way[-1], 1e-9)
    points = u[a + path.KNOTS : a + size].reshape(2, -1)
    about = tuple(float(v) for v in points @ part)
    known, about_cov = math.nan, None
    if covariance is not None:  # of the center at each row, from where it was put and its knots
        of_about = np.zeros((2, len(u)))
        of_about[0, a + path.KNOTS : a + path.KNOTS + path.knots] = part
        of_about[1, a + path.KNOTS + path.knots : a + size] = part
        about_cov = of_about @ covariance @ of_about.T
        c = covariance[a : a + size, a : a + size]
        ones, none = np.ones((len(x), 1)), np.zeros((len(x), 1))
        by_x = np.concatenate([ones, none, none, none, gx], axis=1)
        by_y = np.concatenate([none, ones, none, none, gy], axis=1)
        known = float(np.sqrt(np.mean(np.sum((by_x @ c) * by_x + (by_y @ c) * by_y, axis=1))))
    heading = np.degrees(h) - u[p.imu] * p.sweeps[j].turned
    put = (float(u[a]), float(u[a + 1]), math.degrees(u[a + 2]))
    sweep = p.sweeps[j]
    return Turn(sweep.log, x, y, heading, sweep.imu_age_ms, known, put, about, about_cov)
