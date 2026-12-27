"""Fitting a calibration session (phase 14.4): each test's logs, into what that test measures.

``calibrate(config, session, field)`` fits them in an order where each fit uses the values
the ones before found (``vexsim calibrate ROBOT.yaml SESSION``):

  device check    must have passed: a failed one stops it, saying what to fix. So does a push
                  whose motors the brain counted by other cartridges than the config's
  free spin       the motors: natural_free_rpm, free_current_a, coulomb_fraction and the
                  velocity loop's kp, with the robot lifted (on its side), so nothing but the
                  motors and gears load them; whether voltage commands are capped at rated
                  speed (a capped motor runs no faster at 12 V than at its rated speed); how
                  noisy the motors' speed readings are
  IMU             its scale error from the 10 turns each way; its noise and drift from the
                  still log (Allan variance)
  push            the drive wheels' diameters (and the tracking wheels' that roll along):
                  the push replayed, a hand moving the simulated robot as the log's wheels
                  say it went, until its wheels turn as far as the real ones did (coasting
                  motors drag, so wheels creep a little: a plain ratio would be off by that)
  tracking wheels where each is, by its travel per turn: from the distance sweeps, which say
                  what point the robot turned about, or against the slow spin's replay
  drive           the wheels' friction and rolling resistance, and what nobody can measure of
                  the robot's body (where it balances, how hard it is to turn), from every
                  driving run at once but one, held out to check the result; the battery's
                  resistance
  again           the push, the tracking wheels and the drive, with what was found: how much the
                  wheels creep depends on their friction, and what point the robot turns about
                  on where it balances
  distance        the sensors' noise, range, misses at glancing angles and confidence, from
                  the sweeps, against what each should have read from where it was
  drive model     kS, kV, kA and kT for vexsim's own motions, from the driving runs

Each step's ``Step`` says what it found (before and after), how sure it is (``pinned``: the
logs pin a value down when its uncertainty is under its tolerance), and what to look at.
"""

from __future__ import annotations

import math
import types
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from vexsim.calibration import feedforward, sweep_fit
from vexsim.calibration import fit as fit_module
from vexsim.calibration.fit import (
    BODY,
    MASS,
    SIGNED,
    FitResult,
    channels,
    compare,
    current_value,
    default_parameters,
    fit_logs,
    rms_by_group,
    with_values,
)
from vexsim.calibration.log import RobotLog, standard_errors
from vexsim.calibration.plan import BALANCE_IN, balanced
from vexsim.calibration.replay import at_age, simulate
from vexsim.calibration.routine import DRIVE_TESTS, inches_per_rev
from vexsim.calibration.session import Run, Session
from vexsim.config.field import FieldConfig
from vexsim.config.robot import RobotConfig
from vexsim.devices.devices import DistanceDevice
from vexsim.devices.specs import sensor_spec
from vexsim.physics.arena import Arena
from vexsim.physics.kinematics import DriveKinematics
from vexsim.physics.motor import BrakeMode
from vexsim.physics.params import resolve_params
from vexsim.physics.robot import Robot
from vexsim.physics.world import World
from vexsim.units import in_to_m

Say = Callable[[str], None]

HAND_GAINS = (200.0, 28.0)  # a hand pushing the replayed robot: 1/s^2, 1/s
FREE_SPIN = (
    "motor.natural_free_rpm",
    "motor.free_current_a",
    "motor.coulomb_fraction",
    "motor.velocity_kp",
)
CAPPED = 1.25  # 12 V's steady speed over 9 V's: about 1.34 for a free motor, 1.18 if capped
TOLERANCE = {  # how well a value must be known to count as pinned down, as a fraction of it
    "motor.natural_free_rpm": 0.01,
    "motor.free_current_a": 0.1,
    "motor.coulomb_fraction": 0.1,
    "motor.velocity_kp": 0.1,
    "sensor.motor.velocity_noise": 0.2,
    "battery.internal_resistance_ohm": 0.1,
    "sensor.imu.heading_noise_deg": 0.2,
    "sensor.imu.rate_noise_deg_s": 0.25,
    "sensor.imu.bias_walk_deg_s": 0.5,
    "sensor.distance.long_noise_fraction": 0.2,
    "sensor.distance.short_noise_mm": 0.25,
    "sensor.distance.confidence_per_m": 0.15,
    "sensor.distance.confidence_per_deg": 0.15,
    "wheel": 0.05,  # each wheel parameter, but these two
    "wheel.omni.lateral_velocity_m_s": 0.25,
    "wheel.mecanum.roller_velocity_m_s": 0.25,
    "body.inertia_kgm2": 0.05,
    "diameter_in": 0.005,
}
TOLERANCE_OF = {  # in the value's units
    "scale_error": 0.0005,
    "pos_in": 0.15,  # (odometry is never further off than twice this)
    "body.cg_in[0]": 0.15,
    "body.cg_in[1]": 0.15,
    "body.cg_in[2]": 0.0,  # (the logs only check it, however well they say: ``HEIGHT_IN``)
    "motor.voltage_cap": 0.02,
    "sensor.distance.max_range_mm": 100.0,
    "sensor.distance.glancing_miss": 0.1,
    "sensor.distance.glancing_deg": 5.0,
    "sensor.distance.glancing_mm": 250.0,
}
LANE_IN = 0.2  # how well the push lane's length is known: two lines taped, and an edge lined up
# As plans before December 2026 had it, each line was taped from its own wall: on a field smaller
# than its config says, that lane is as much shorter
WALL_LANE_IN = 1.0
FIELD_IN = 0.25  # and the field's size, measured between its walls
UNEVEN = 0.003  # how unevenly coasting drive wheels creep along a push (a tracking wheel doesn't)
ALONG_DEG = 10.0  # beams this close to the push's way tell a sensor's scale by it
AIM_DEG = 1.4  # how far off that a beam may be: its mount a degree, the push another
LANE_TELLS = 0.005  # a push that knows the sensors' scale less well than this tells nothing
# How slowly a roller may slide before it grips less, by the kind of wheel: it says how near a robot
# turns to the axle with more weight on it. vexsim's value is an estimate, maybe this factor off
CREEP = {"omni": "lateral_velocity_m_s", "mecanum": "roller_velocity_m_s"}
CREEP_FACTOR = 2.0
MASS_FACTOR = 1.02  # how well a bathroom scale tells the robot's weight
HEIGHT_IN = 0.4  # and tipping it, how high it balances: about as well as the logs do
SIDE_IN = 1.0  # further to the side than this, it isn't only the balance point: something drags
FINE_IN = 0.03  # a tracking wheel's place must be known this well for the drive's fit to use it
ELSEWHERE_IN = 1.5  # how far to either side of the config's a second look for the balance begins
ROLLS = 0.2  # a wheel that turns less than this share of what the others do isn't pushed along
# Cartridges are 2, 3 or 6 times apart: a motor whose turns are this far off (a factor) was counted
# by another than its own. Neither its wheels' size nor a lane lined up by eye is off by as much
OTHER_CARTRIDGE = 1.4
TURN_LINEUP_DEG = 1.0  # how well a robot turned by hand lines up on its tape again
SPLIT_SD = 2.0  # an IMU's two directions differ if they're this many standard deviations apart
NOISE_MARGIN = 1.5  # a held-out run matches if each group is within this many times its noise
SQUARE_DEG = 30.0  # beams this close to square never miss for being glancing
NOISE_DEG = 40.0  # nor do their readings curve much from one to the next
FEW = 30  # fewer samples than this tell nothing
INSIDE_DEG, INSIDE_MM = 7.5, 150.0  # well inside where beams glance off: how far past
# Further off than the sweeps' fit allows for (three of what it takes to be likely)
MOUNT_FAR_IN, MOUNT_FAR_DEG = 3 * sweep_fit.BELIEF.mount_in, 3 * sweep_fit.BELIEF.mount_deg
SPOT_FAR_IN, SPOT_FAR_DEG = 3 * sweep_fit.BELIEF.spot_in, 3 * sweep_fit.BELIEF.spot_deg
SCALE_FAR = 0.08  # and no sensor's own error is this large: it's set up wrong


class SessionError(Exception):
    """The session can't be fitted (the message says what to do)."""


@dataclass
class Value:
    """One value a step found: where it goes, before and after, how sure."""

    key: str  # an override key, or a config field (wheels.left.diameter_in, sensors.16.scale_error)
    before: float
    after: float
    uncertainty: float = math.nan  # one standard deviation, in the value's units
    tolerance: float = math.nan  # how close it must be known to count as pinned down
    note: str = ""

    @property
    def pinned(self) -> bool:
        return math.isfinite(self.uncertainty) and self.uncertainty <= self.tolerance


@dataclass
class Step:
    """What one step of the fit found."""

    name: str
    values: list[Value] = field(default_factory=list)
    rms: dict[str, tuple[float, float]] = field(default_factory=dict)  # group: (before, after)
    notes: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    runs: list[str] = field(default_factory=list)  # the logs it used
    skipped: str = ""  # why it didn't run, if it didn't
    replays: list[tuple[str, RobotLog, RobotLog | None, RobotLog | None]] = field(
        default_factory=list
    )  # for plots: a title, a log, its replay before the fit and after
    readings: dict[int, Readings] = field(default_factory=dict)  # the distance sweeps'

    def value(self, key: str) -> Value | None:
        return next((v for v in self.values if v.key == key), None)


def _quiet(text: str) -> None:
    pass


def with_overrides(config: RobotConfig, values: dict[str, float]) -> RobotConfig:
    return config.model_copy(update={"overrides": {**config.overrides, **values}})


def _relative(key: str, value: float) -> float:
    """A key's tolerance, in its units (a 5.5W motor's as the 11W motor's)."""
    key = key.replace("motor_5_5w.", "motor.", 1)
    if key in TOLERANCE_OF:
        return TOLERANCE_OF[key]
    if key in TOLERANCE:
        return TOLERANCE[key] * abs(value)
    if key.startswith("wheel."):
        return TOLERANCE["wheel"] * abs(value)
    return math.nan


def _fitted_values(result: FitResult, config: RobotConfig) -> list[Value]:
    """A least-squares fit's values, with their uncertainty in their own units."""
    return [
        Value(
            name,
            current_value(config, name),
            result.after[name],
            result.uncertainty[name] * (1.0 if name in SIGNED else result.after[name]),
            _relative(name, result.after[name]),
            "the logs only check it: tip the robot to measure it" if name == BODY[2] else "",
        )
        for name in result.parameters
    ]


def as_configured(
    config: RobotConfig, logs: Sequence[RobotLog], *, lifted: bool = False
) -> FitResult:
    """The logs replayed with the config as it is (nothing fitted): the RMS difference of each
    group (``rms_after``), and the replays."""
    return fit_logs(config, logs, [], lifted=[lifted] * len(logs))


def _name(run: Run | None, log: RobotLog) -> str:
    return run.file if run is not None else log.info.get("name", "log")


# --- the device check -------------------------------------------------------------------------


def device_check(session: Session) -> tuple[Run, list[str]]:
    """The session's last device check and what it says to fix (nothing if it passed).
    Raises SessionError when there's none."""
    checks = session.logs("device_check", used=False)
    if not checks:
        raise SessionError(
            "the session has no device check: run test 1 (Device check) and collect its log"
        )
    run, log = checks[-1]
    if log.info.get("check") == "passed" and run.ended == "finished":
        return run, []
    problems = [text.removeprefix("to fix: ") for _, text in log.marks if text.startswith("to fix")]
    if not problems:
        problems = [f"the device check {run.ended if run.ended != 'finished' else 'failed'}"]
    return run, problems


def passed_device_check(session: Session) -> None:
    """Raises SessionError, saying what to fix, unless the session's last device check passed."""
    check, problems = device_check(session)
    if problems:
        raise SessionError(
            f"the device check ({check.file}) found what to fix first:\n"
            + "\n".join(f"  - {p}" for p in problems)
            + "\nFix the config (or the wiring), run the device check again and collect it."
        )


# --- the free spin: the motors ----------------------------------------------------------------


def drive_ports(config: RobotConfig) -> dict[str, list[int]]:
    """Each drive group's motor ports (raw)."""
    return {name: [abs(p) for p in g.motors] for name, g in config.drivetrain.gearing.items()}


def rated_rpm(config: RobotConfig) -> dict[int, float]:
    """Each drive motor's rated speed (rpm), by its (raw) port: its cartridge's, or a 5.5W
    motor's 200."""
    return fit_module.rated_rpm(config)


def spun_motors(config: RobotConfig) -> tuple[str, dict[int, float]]:
    """The motors a free spin fits, with their rated speeds (rpm), and their parameters'
    group: the drive's 11W motors (a 5.5W motor's numbers are another group, which their
    speeds don't tell), or for a drive of 5.5W motors alone, theirs."""
    rated = rated_rpm(config)
    small = {
        abs(p) for g in config.drivetrain.gearing.values() for p in g.motors
        if g.motor_cartridge(p) == "5.5w"
    }  # fmt: skip
    eleven = {p: r for p, r in rated.items() if p not in small}
    return ("motor", eleven) if eleven else ("motor_5_5w", rated)


def stretches(log: RobotLog) -> list[tuple[str, np.ndarray]]:
    """Each marked stretch of a log: its mark's text and its rows (a mask)."""
    t = log.time_ms
    marks = sorted(log.marks)
    out = []
    for k, (at, text) in enumerate(marks):
        end = marks[k + 1][0] if k + 1 < len(marks) else t[-1] + 1
        out.append((text, (t >= at) & (t < end)))
    return out


def steady_speeds(config: RobotConfig, log: RobotLog, last_ms: float = 500.0) -> dict[str, float]:
    """Each stretch's steady speed: the drive motors' mean speed over its last ``last_ms``, as
    a fraction of their rated speed (the motors the free spin fits: ``spun_motors``)."""
    rated = spun_motors(config)[1]
    t = log.time_ms
    out = {}
    for text, rows in stretches(log):
        if not rows.any():
            continue
        end = t[rows][-1]
        tail = rows & (t > end - last_ms)
        speeds = [
            np.abs(log[f"m{p}_rpm"][tail]) / r for p, r in rated.items() if f"m{p}_rpm" in log
        ]
        if speeds:
            out[text] = float(np.nanmean(np.concatenate(speeds)))
    return out


def velocity_noise(config: RobotConfig, log: RobotLog) -> tuple[float, float] | None:
    """How noisy the drive motors' speed readings are (a fraction of rated speed), and how
    well that's known: their spread while the free spin holds each voltage steady."""
    rated = spun_motors(config)[1]
    t = log.time_ms
    spreads = []
    for text, rows in stretches(log):
        if not text.endswith(" V") or not rows.any():
            continue
        end = t[rows][-1]
        tail = rows & (t > end - 800.0)
        for p, r in rated.items():
            if f"m{p}_rpm" not in log:
                continue
            values = log[f"m{p}_rpm"][tail]
            values = values[np.isfinite(values)]
            if len(values) > 10:
                k = np.arange(len(values))
                trend = np.polyval(np.polyfit(k, values, 1), k)  # what's left of settling
                spreads.append(np.std(values - trend) / r)
    if not spreads:
        return None
    spread = 1.25 * float(np.std(spreads)) / math.sqrt(len(spreads))  # a median's
    return float(np.median(spreads)), spread


def voltage_cap(config: RobotConfig, log: RobotLog) -> tuple[float | None, str]:
    """Whether the free spin's voltage commands were held to rated speed: the cap (a fraction
    of rated speed, 0 for none; None if the log can't tell) and what showed it."""
    if spun_motors(config)[0] == "motor_5_5w":
        return None, (
            "a 5.5W motor's drive is held to 8 V, so its 9 V and 12 V speeds can't tell a cap: "
            "the cap stays as it is"
        )
    speeds = steady_speeds(config, log)
    v9, v12 = speeds.get("9 V"), speeds.get("12 V")
    if not v9 or not v12:
        return None, "the free spin has no steady 9 V and 12 V: the cap stays as it is"
    ratio = v12 / v9
    if ratio < CAPPED and v12 < 1.05:
        cap = round(v12, 2)
        return cap, (
            f"at 12 V the motors ran at {v12:.0%} of their rated speed, only {ratio:.2f} times "
            f"their 9 V speed: voltage commands are held to rated speed (motor.voltage_cap {cap:g})"
        )
    return 0.0, (
        f"at 12 V the motors ran at {v12:.0%} of their rated speed, {ratio:.2f} times their 9 V "
        "speed: voltage commands aren't capped"
    )


def fit_free_spin(
    config: RobotConfig,
    log: RobotLog,
    *,
    run: Run | None = None,
    workers: int = 1,
    say: Say = _quiet,
) -> tuple[dict[str, float], Step]:
    """The motors' parameters from the free spin (the robot on its side): the overrides, and
    the step."""
    step = Step("Free spin: the motors", runs=[_name(run, log)])
    cap, note = voltage_cap(config, log)
    step.notes.append(note)
    before_cap = current_value(config, "motor.voltage_cap")
    found: dict[str, float] = {}
    if cap is not None:
        found["motor.voltage_cap"] = cap
        step.values.append(
            Value("motor.voltage_cap", before_cap, cap, 0.0, TOLERANCE_OF["motor.voltage_cap"])
        )
    group, rated = spun_motors(config)
    if group == "motor" and len(rated) < len(rated_rpm(config)):
        step.notes.append(
            "the drive's 5.5W motors are left out: the free spin fits its 11W motors, and the "
            "5.5W motors keep vexsim's numbers (motor_5_5w)"
        )
    keys = [key.replace("motor.", f"{group}.", 1) for key in FREE_SPIN]
    say("free spin: fitting the motors")
    trial = with_overrides(config, found)
    result = fit_logs(
        trial, [log], keys, workers=workers, progress=say, lifted=[True], motors=set(rated)
    )
    found.update(result.after)
    step.values += _fitted_values(result, config)
    before = as_configured(config, [log], lifted=True)
    step.rms = {g: (before.rms_after.get(g, math.nan), v) for g, v in result.rms_after.items()}
    step.replays.append((_name(run, log), log, before.sim_after, result.sim_after))
    noise = velocity_noise(config, log)
    if noise is not None:
        key, (value, sigma) = "sensor.motor.velocity_noise", noise
        motors = resolve_params(config.overrides).sensor_overrides.get("motor")
        configured = sensor_spec("motor", "default", motors).velocity_noise
        found[key] = round(value, 5)
        step.values.append(Value(key, configured, found[key], sigma, _relative(key, value)))
    step.notes.append(
        "velocity_ki isn't fitted: a free spin can't tell it (it acts only under a changing load)"
    )
    return found, step


# --- the IMU ----------------------------------------------------------------------------------


def imu_ports(config: RobotConfig) -> list[int]:
    return [s.port for s in config.sensors if s.type == "imu"]


def _turned(log: RobotLog, port: int) -> float | None:
    column = f"imu{port}_deg"
    if column not in log:
        return None
    known = log[column][np.isfinite(log[column])]
    return float(known[-1] - known[0]) if len(known) > 1 else None


def allan(theta: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The overlapping Allan variance of a rate from its integral ``theta`` (sampled every
    ``dt`` s): the cluster times (s), the variances, and about how many independent clusters
    each has."""
    n = len(theta)
    sizes = np.unique(np.round(np.logspace(0, math.log10(max(n // 4, 2)), 40)).astype(int))
    taus, values, counts = [], [], []
    for m in sizes:
        if 2 * m >= n:
            break
        d = theta[2 * m :] - 2 * theta[m:-m] + theta[: -2 * m]
        taus.append(m * dt)
        values.append(float(np.mean(d**2)) / (2 * (m * dt) ** 2))
        counts.append(max((n - 2 * m) / m, 1.0))
    return np.array(taus), np.array(values), np.array(counts)


def imu_noise(theta: np.ndarray, dt: float, period_s: float) -> dict[str, tuple[float, float]]:
    """An IMU's noise from its rotation (deg) standing still, sampled every ``dt`` s:
    heading_noise_deg (each reading's), rate_noise_deg_s (each of its samples' rate, every
    ``period_s``) and bias_walk_deg_s (per root second), each with its uncertainty. The Allan
    variance of its rate is 3 h^2/tau^2 + r^2 T/tau + b^2 tau/3 for those three."""
    theta = theta[np.isfinite(theta)]
    taus, avar, counts = allan(theta, dt)
    keep = avar > 0
    taus, avar, counts = taus[keep], avar[keep], counts[keep]
    basis = np.column_stack([1 / taus**2, 1 / taus, taus])
    weight = np.sqrt(counts) / avar  # each variance is known to about 1/sqrt(clusters)
    a, w = basis * weight[:, None], np.ones(len(avar)) * np.sqrt(counts)
    best = None
    for subset in ((0, 1, 2), (0, 1), (0, 2), (1, 2), (0,), (1,), (2,)):
        cols = list(subset)
        coef, *_ = np.linalg.lstsq(a[:, cols], w, rcond=None)
        if (coef < 0).any():
            continue
        full = np.zeros(3)
        full[cols] = coef
        cost = float(np.sum((a @ full - w) ** 2))
        if best is None or cost < best[0]:
            best = (cost, full, cols)
    _, coef, cols = best
    spread = np.full(3, math.inf)
    try:  # neighbouring clusters overlap, so the variances aren't independent: x3
        cov = np.linalg.inv(a[:, cols].T @ a[:, cols]) * 9.0
        spread[cols] = np.sqrt(np.maximum(np.diag(cov), 0.0))
    except np.linalg.LinAlgError:
        pass
    h2, r2t, b2 = coef  # 3 h^2, r^2 T, b^2 / 3

    def root(value: float, sigma: float, scale: float) -> tuple[float, float]:
        if value <= 0:
            return 0.0, math.sqrt(max(sigma, 0.0) * scale) if math.isfinite(sigma) else math.inf
        found = math.sqrt(value * scale)
        return found, 0.5 * found * sigma / value

    return {
        "sensor.imu.heading_noise_deg": root(h2, spread[0], 1 / 3),
        "sensor.imu.rate_noise_deg_s": root(r2t, spread[1], 1 / period_s),
        "sensor.imu.bias_walk_deg_s": root(b2, spread[2], 3.0),
    }


@dataclass
class Scale:
    """An IMU's scale error by turns of a known number, and how well it's known (one standard
    deviation): turning each way (cw, ccw), and shared."""

    ways: dict[str, tuple[float, float]]  # its mean, by the way the robot turned
    value: float
    sd: float

    @property
    def gap(self) -> tuple[float, float]:
        """How far apart the two ways are, and how well that's known."""
        (a, sa), (b, sb) = self.ways["cw"], self.ways["ccw"]
        return abs(a - b), math.hypot(sa, sb)

    @property
    def split(self) -> bool:
        """Whether each way has a scale of its own: only where they're further apart than
        lining the robot up can explain."""
        return len(self.ways) == 2 and self.gap[0] > SPLIT_SD * self.gap[1]


def imu_scale(logs: Sequence[tuple[str, RobotLog]], port: int) -> tuple[Scale | None, list[str]]:
    """An IMU's scale error from its logs of turns by hand (each with its name), and the names
    of those left out: more than 5% off, so not the turns they say."""
    samples: dict[str, list[tuple[float, float]]] = {"cw": [], "ccw": []}
    miscounted = []
    for name, log in logs:
        turned = _turned(log, port)
        angle = 360 * abs(float(log.info.get("turns") or 10))
        if turned is None or not angle:
            continue
        error = abs(turned) / angle - 1
        if not math.isfinite(error) or abs(error) > 0.05:
            miscounted.append(name)
            continue
        side = "cw" if turned > 0 else "ccw"  # PROS: clockwise is positive
        samples[side].append((error, TURN_LINEUP_DEG / angle))
    ways = {}
    for side, found in samples.items():
        if found:
            values, lineup = np.asarray(found).T
            scatter = values.std(ddof=1) if len(values) > 1 else 0.0
            sd = max(scatter, math.sqrt(np.mean(lineup**2))) / math.sqrt(len(values))
            ways[side] = (float(values.mean()), float(sd))
    if not ways:
        return None, miscounted
    means, errors = np.asarray(list(ways.values())).T
    shared = Scale(ways, float(means.mean()), float(np.linalg.norm(errors)) / len(means))
    return shared, miscounted


def fit_imu(
    config: RobotConfig,
    still: Sequence[tuple[Run, RobotLog]],
    turns: Sequence[tuple[Run, RobotLog]],
) -> tuple[dict[int, float], dict[str, float], Step]:
    """Each IMU's scale error (by port) from the turns by hand, and the IMUs' noise (overrides)
    from the still log."""
    step = Step("IMU: scale error, noise and drift")
    step.runs = [r.file for r, _ in [*still, *turns]]
    scales: dict[int, float] = {}
    found: dict[str, float] = {}
    imus = [s for s in config.sensors if s.type == "imu"]
    for sensor in imus:
        port = sensor.port
        scale, miscounted = imu_scale([(run.file, log) for run, log in turns], port)
        for name in miscounted:
            step.warnings.append(f"IMU {port} skipped {name}, check the turn count")
        if scale is None:
            continue
        scales[port] = round(scale.value, 6)
        note = ", ".join(f"{side} {v:+.3%}" for side, (v, _) in scale.ways.items())

        def put(
            name: str, value: float, sd: float, note: str, sensor=sensor, port: int = port
        ) -> None:
            before = getattr(sensor, name)
            step.values.append(
                Value(
                    f"sensors.{port}.{name}",
                    before if before is not None else math.nan,
                    round(value, 6),
                    sd,
                    TOLERANCE_OF["scale_error"],
                    note,
                )
            )

        put("scale_error", scale.value, scale.sd, note)
        for side, (value, sd) in scale.ways.items():
            if scale.split:
                put(f"scale_error_{side}", value, sd, "its own: the two ways differ")
            elif len(scale.ways) == 2 and getattr(sensor, f"scale_error_{side}") is not None:
                # each way had its own, and these turns say they're one
                put(f"scale_error_{side}", scale.value, scale.sd, "shared: the two ways agree")
        if scale.split:
            gap, sd = scale.gap
            step.notes.append(
                f"IMU {port} reads the two ways {gap:.3%} apart, {gap / sd:.1f} times what lining "
                "the robot up can explain: each way gets a scale of its own"
            )
    period = sensor_spec("imu").period_ms / 1000.0
    noises: dict[str, list[tuple[float, float]]] = {}
    for _, log in still:
        dt = float(np.median(np.diff(log.time_ms))) / 1000.0
        for port in [s.port for s in imus if f"imu{s.port}_deg" in log]:
            for key, pair in imu_noise(log[f"imu{port}_deg"], dt, period).items():
                noises.setdefault(key, []).append(pair)
            drift = _turned(log, port) or 0.0
            seconds = (log.time_ms[-1] - log.time_ms[0]) / 1000.0
            step.notes.append(
                f"IMU {port} drifted {drift:+.2f} deg in {seconds:.0f} s standing still"
            )
    params = resolve_params(config.overrides)
    spec = sensor_spec("imu", "default", params.sensor_overrides.get("imu"))
    for key, pairs in noises.items():
        value = float(np.mean([v for v, _ in pairs]))
        sigma = float(np.mean([s for _, s in pairs])) / math.sqrt(len(pairs))
        before = getattr(spec, key.rsplit(".", 1)[1])
        found[key] = float(f"{value:.3g}")
        step.values.append(Value(key, before, found[key], sigma, _relative(key, value)))
    if not still:
        step.notes.append("no still log: the IMU's noise stays as it is")
    return scales, found, step


def with_sensor_values(config: RobotConfig, step: Step) -> RobotConfig:
    """Apply resolved per-port readings to the same candidate used for later fits."""
    updates: dict[int, dict[str, float]] = {}
    for v in step.values:
        parts = v.key.split(".")
        if v.pinned and len(parts) == 3 and parts[0] == "sensors":
            updates.setdefault(int(parts[1]), {})[parts[2]] = v.after
    sensors = tuple(
        s.model_copy(update=updates[s.port]) if s.port in updates else s for s in config.sensors
    )
    return config.model_copy(update={"sensors": sensors})


def with_imu_scales(config: RobotConfig, scales: dict[int, float]) -> RobotConfig:
    sensors = tuple(
        s.model_copy(update={"scale_error": scales[s.port]})
        if s.type == "imu" and s.port in scales
        else s
        for s in config.sensors
    )
    return config.model_copy(update={"sensors": sensors})


# --- the push: wheel diameters ----------------------------------------------------------------


def _travel(log: RobotLog, ports: Sequence[int]) -> np.ndarray:
    """How far the motors have turned since the log began (deg, each row, mean of |change|)."""
    columns = [log[f"m{p}_deg"] for p in ports if f"m{p}_deg" in log]
    moved = [np.abs(c - c[np.isfinite(c)][0]) for c in columns if np.isfinite(c).any()]
    return np.nanmean(moved, axis=0) if moved else np.zeros(len(log))


def check_cartridges(config: RobotConfig, pushes: Sequence[tuple[Run | None, RobotLog]]) -> None:
    """Raises SessionError, saying what to do, where a drive motor's turns in the push are several
    times off what its wheels rolled: the brain counted them by another cartridge than the config
    gives it. All that goes by its speed and travel would be as far off, the wheels' size first."""
    rows = DriveKinematics.from_config(config).matrix
    per_in = {  # how far a push turns each motor (deg an inch); an H-drive's strafing one, 0
        abs(port): math.degrees(abs(forward)) * in_to_m(1.0) * gear.motor_gear(port)
        for gear, (forward, *_) in zip(config.drivetrain.gearing.values(), rows, strict=True)
        for port in gear.motors
    }
    off: dict[int, float] = {}
    for _, log in pushes:
        for port, degrees in per_in.items():
            counted = np.nanmax(_travel(log, [port]), initial=0.0)
            if counted > 0 and degrees > 1e-6:
                share = float(counted / (degrees * float(log.info["length_in"])))
                if max(share, 1 / share) > OTHER_CARTRIDGE:
                    off[port] = share
    if not off:
        return
    *others, last = (str(port) for port in sorted(off))
    named = f"motors {', '.join(others)} and {last}" if others else f"motor {last}"
    share = np.median(list(off.values()))
    raise SessionError(
        f"in the push, {named} counted {share:.2f} times the turns that the lane's length takes, "
        "so the brain counted by another cartridge than the robot config's. "
        "These logs may be from an older calibration program, which didn't tell the brain about "
        "blue and red cartridges: write it again, put it on the robot, and run the session again. "
        "If the program is a new one, check those motors' cartridges in the config, and that the "
        "robot was pushed the whole lane"
    )


def push_replay(
    config: RobotConfig, log: RobotLog, length_in: float, sign: float
) -> dict[int, float]:
    """The push replayed: the simulated robot, its motors coasting, pushed straight ahead
    (``sign`` 1) or back (-1) by ``length_in``, as fast at each moment as the log's wheels say
    the real one went. How far each drive motor turned (deg)."""
    ports = [p for group in drive_ports(config).values() for p in group]
    travel = _travel(log, ports)
    if travel[-1] <= 0:
        raise SessionError("the push log's wheels didn't turn")
    times, rows = np.unique((log.time_ms - log.time_ms[0]) / 1000.0, return_index=True)
    progress = travel[rows] / travel[-1]
    world = World(seed=0)
    robot = world.add_system(Robot(config, params=resolve_params(config.overrides)))
    for motor in robot.motors.values():
        motor.brake_mode = BrakeMode.COAST
        motor.stop()
    start = {p: robot.motors[p].position for p in ports}
    meters = in_to_m(length_in) * sign
    kp, kd = HAND_GAINS
    rate = np.gradient(progress, times) if len(times) > 2 else np.zeros(len(times))

    def hand(w: World) -> None:
        t = w.time - t0
        x_t = meters * float(np.interp(t, times, progress))
        v_t = meters * float(np.interp(t, times, rate))
        x, y, h = robot.pose
        vx, vy = robot.field_velocity
        robot.external_force = robot.mass * np.array(
            [kp * (x_t - x) + kd * (v_t - vx), kp * (0.0 - y) + kd * (0.0 - vy)]
        )
        robot.external_torque = robot.yaw_inertia * (kp * (0.0 - h) - kd * robot.body_velocity[2])

    t0 = world.time
    world.every(1, hand, name="hand")
    world.run_for(float(times[-1]) + 0.5)
    return {p: abs(math.degrees(robot.motors[p].position - start[p])) for p in ports}


def with_diameters(config: RobotConfig, diameters: dict[str, float]) -> RobotConfig:
    """The config with each drive group's wheels at its diameter (in)."""
    of_wheel = {
        w: diameters[g]
        for g, gear in config.drivetrain.gearing.items()
        if g in diameters
        for w in gear.wheels
    }
    wheels = tuple(
        w.model_copy(update={"diameter_in": of_wheel[w.name]}) if w.name in of_wheel else w
        for w in config.drivetrain.wheels
    )
    return config.model_copy(
        update={"drivetrain": config.drivetrain.model_copy(update={"wheels": wheels})}
    )


def with_tracking(config: RobotConfig, tracking: dict[int, dict]) -> RobotConfig:
    """The config with its tracking wheels' fields changed (by port: diameter_in, pos_in)."""
    sensors = []
    for s in config.sensors:
        if s.type == "rotation" and s.tracking_wheel is not None and s.port in tracking:
            wheel = s.tracking_wheel.model_copy(update=tracking[s.port])
            s = s.model_copy(update={"tracking_wheel": wheel})
        sensors.append(s)
    return config.model_copy(update={"sensors": tuple(sensors)})


def _lane_in(log: RobotLog) -> float:
    """How well the length of a push's lane is known (in). The program that logs which walls a
    spot is measured from has the lane's end line taped from its start line."""
    return LANE_IN if "spot_from" in log.info else WALL_LANE_IN


def fit_push(
    config: RobotConfig,
    pushes: Sequence[tuple[Run, RobotLog]],
    *,
    doubt: float = 0.0,
    original: RobotConfig | None = None,
    say: Say = _quiet,
) -> tuple[dict[str, float], dict[int, float], Step]:
    """Each drive group's wheel diameter (in), and each tracking wheel's that rolls along the
    push (by port), from the push logs (each says its length and which way). ``doubt``: how far
    off that length may be (a fraction), if there's reason to think so. ``original``: the config
    as it was, for the step's before."""
    original = original or config
    groups = drive_ports(config)
    first = {
        g: original.drivetrain.wheel(gear.wheels[0]).diameter_in
        for g, gear in config.drivetrain.gearing.items()
    }
    diameters = {
        g: config.drivetrain.wheel(gear.wheels[0]).diameter_in
        for g, gear in config.drivetrain.gearing.items()
    }
    logs = [
        (log, float(log.info["length_in"]), -1.0 if log.info.get("direction") == "back" else 1.0)
        for _, log in pushes
    ]
    logged = [
        {p: _travel(log, [p])[-1] for ports in groups.values() for p in ports} for log, _, _ in logs
    ]
    estimates: dict[str, list[float]] = {}
    across: set[str] = set()  # the groups the push doesn't turn: an H-drive's strafing wheel
    for _ in range(3):  # the travel goes as 1/diameter: a few rounds settle it
        trial = with_diameters(config, diameters)
        found: dict[str, list[float]] = {g: [] for g in groups}
        for (log, length, sign), real in zip(logs, logged, strict=True):
            simulated = push_replay(trial, log, length, sign)
            most = max(simulated.values())
            across |= {
                g for g, ports in groups.items() if max(simulated[p] for p in ports) < ROLLS * most
            }
            for g in groups.keys() - across:
                ratio = np.mean([simulated[p] / real[p] for p in groups[g] if real[p] > 0])
                found[g].append(diameters[g] * float(ratio))
        estimates = {g: v for g, v in found.items() if v}
        diameters.update({g: float(np.mean(v)) for g, v in estimates.items()})
    step = Step("Push: wheel diameters", runs=[r.file for r, _ in pushes])
    lane = max(*(_lane_in(log) / length for log, length, _ in logs), doubt)  # (the same each way)
    if any(_lane_in(log) > LANE_IN for log, _, _ in logs):
        step.notes.append(
            "an older calibration program logged this push, and its lane was taped from both "
            "walls: it's only as long as the program takes it to be if the field is the size its "
            "config said. Make the program again, and push again"
        )
    for g in sorted(across):
        step.notes.append(
            f"the push doesn't turn the {g} wheels: their size stays as the config has it, so "
            "measure it"
        )
    for g, values in estimates.items():
        spread = float(np.std(values, ddof=1)) / math.sqrt(len(values)) if len(values) > 1 else 0
        spread = math.hypot(spread, lane * diameters[g])
        step.values.append(
            Value(
                f"wheels.{g}.diameter_in",
                first[g],
                round(diameters[g], 4),
                spread,
                TOLERANCE["diameter_in"] * first[g],
            )
        )
    tracking = {}
    for sensor in config.sensors:
        if sensor.type != "rotation" or sensor.tracking_wheel is None:
            continue
        along = math.cos(math.radians(sensor.tracking_wheel.heading_deg))
        if abs(along) < 0.7 or f"r{sensor.port}_cdeg" not in logs[0][0]:
            continue  # it rolls across the push: its diameter isn't measured here
        found_d = []
        for log, length, _ in logs:
            cdeg = log[f"r{sensor.port}_cdeg"]
            known = cdeg[np.isfinite(cdeg)]
            turns = abs(known[-1] - known[0]) / 36000.0
            if turns > 0:
                found_d.append(length * abs(along) / (math.pi * turns))
        if found_d:
            d = float(np.mean(found_d))
            tracking[sensor.port] = round(d, 4)
            before = next(
                s.tracking_wheel.diameter_in for s in original.sensors if s.port == sensor.port
            )
            spread = (
                float(np.std(found_d, ddof=1)) / math.sqrt(len(found_d)) if len(found_d) > 1 else 0
            )
            spread = math.hypot(spread, lane * d)
            step.values.append(
                Value(
                    f"sensors.{sensor.port}.tracking_wheel.diameter_in",
                    before,
                    round(d, 4),
                    spread,
                    TOLERANCE["diameter_in"] * before,
                )
            )
    if len(estimates) and all(len(v) < 2 for v in estimates.values()):
        step.notes.append("one push: push it both ways to know how well the diameters are known")
    say("push: " + ", ".join(f"{v.key} {v.before:g} -> {v.after:g}" for v in step.values))
    return {g: round(d, 4) for g, d in diameters.items()}, tracking, step


# --- the drive --------------------------------------------------------------------------------


@dataclass
class HeldOut:
    """The driving run the fit left out, replayed with what it found."""

    run: str
    rms: dict[str, float]  # by group, simulated against logged
    noise: dict[str, float]  # each group's noise: what a perfect model would leave
    log: RobotLog
    sim: RobotLog

    @property
    def matches(self) -> bool:
        return all(self.rms[g] <= NOISE_MARGIN * n for g, n in self.noise.items() if g in self.rms)


CURRENT_A = 0.1  # vexsim's motor current has no noise: the fit's typical error stands in


def noise_floor(config: RobotConfig, log: RobotLog) -> dict[str, float]:
    """What the sensors' noise alone leaves between a log and its replay, group by group: the
    log's commands simulated with each sensor's noise (as the config gives it, without
    per-device errors), against the replay without any."""
    chans = channels(config, log)
    clean = simulate(config, log, distance=False)
    noisy = simulate(config, log, distance=False, noisy=True)
    found = rms_by_group(at_age(clean, log, 10), at_age(noisy, log, 10), chans)
    found["motor current"] = max(found.get("motor current", 0.0), CURRENT_A)
    return found


def _unexplained(
    config: RobotConfig, runs: Sequence[tuple[Run, RobotLog]], result: FitResult
) -> float:
    """What a fit leaves between the last arc and spin of its ``runs`` and their replays, in times
    the sensors' noise: the worst group's."""
    fitted, worst = with_values(config, result.overrides), 0.0
    turned = {run.test: (log, sim) for (run, log), sim in zip(runs, result.sims_after, strict=True)}
    for test in ("arc", "spin"):
        if test in turned:
            log, sim = turned[test]
            floor = noise_floor(fitted, log)
            left = rms_by_group(log, sim, channels(config, log))
            worst = max([worst, *(left[g] / n for g, n in floor.items() if g in left and n > 0)])
    return worst


def driving_runs(session: Session) -> list[tuple[Run, RobotLog]]:
    """The session's driving runs the fit uses, in the session's order of tests."""
    runs = []
    for test in DRIVE_TESTS:
        runs += session.logs(test)
    return runs


def fit_drive(
    config: RobotConfig,
    runs: Sequence[tuple[Run, RobotLog]],
    *,
    original: RobotConfig | None = None,
    also: Sequence[str] | None = None,
    look_around: bool = True,
    max_iterations: int = 12,
    workers: int = 1,
    say: Say = _quiet,
) -> tuple[dict[str, float], Step, HeldOut | None]:
    """The wheels' friction and rolling resistance, how slowly their rollers may slide, and the
    robot's body, where it balances and its inertia (and the battery's resistance), from every
    driving run but the last, which is held out to check them: the values (``with_values`` takes
    them), the step, and how the held-out run matches. ``also``: which of the rollers' and the
    body's to fit, if not all of them; the others are as the config has them. ``look_around``:
    if that doesn't explain the runs, look for its balance point further off as well."""
    original = original or config
    if not runs:
        raise SessionError("the session has no driving runs to fit (tests 6: straight, spin, arc)")
    held = runs[-1] if len(runs) > 1 else None
    used = list(runs[:-1]) if held else list(runs)
    step = Step("Drive: friction, balance and inertia", runs=[r.file for r, _ in used])
    creep = creeping(config)
    also = [*creep, *BODY] if also is None else also
    if not any(run.test == "arc" for run, _ in used):
        # Driving straight, or turning on the spot, these make up for each other: the fit would
        # find some that suit the runs, and be sure of them
        also = []
        step.notes.append(
            "no arc to fit (it takes two, as the last run is held out): without one the logs "
            "can't tell where it balances or how hard it is to turn, so those stay as the "
            "config has them"
        )
    doubts = {MASS: MASS_FACTOR, **{k: CREEP_FACTOR for k in creep if k not in also}}
    if BODY[2] not in also:
        doubts[BODY[2]] = 1 + HEIGHT_IN / config.body.cg_in[2]

    def fitted_from(further: float) -> FitResult:
        """The fit, begun with the balance point ``further`` ahead than the config's (in)."""
        ahead = current_value(config, BODY[0]) + further
        return fit_logs(
            with_values(config, {BODY[0]: ahead}) if further else config,
            [log for _, log in used],
            [*default_parameters(config), *(k for k in creep if k in also)],
            body=[k for k in BODY if k in also],
            doubts=doubts,
            max_iterations=max_iterations,
            workers=workers,
            progress=say,
        )

    result = fitted_from(0.0)
    if look_around and BODY[0] in also and _unexplained(config, used, result) > NOISE_MARGIN:
        # A robot turns near the axle with more weight on it. A fit that begins with it on the
        # other one can end there, short of where the robot balances
        say("that doesn't explain the runs: looking further ahead and further back")
        others = [fitted_from(further) for further in (-ELSEWHERE_IN, ELSEWHERE_IN)]
        result = min([result, *others], key=lambda r: r.cost)
    found = result.overrides
    values = _fitted_values(result, original)
    if BODY[0] in also and (left := _unexplained(config, used, result)) > NOISE_MARGIN:
        # Something else is at work, which these may have made up for
        for value in values:
            if value.key in (*creep, *BODY):
                value.uncertainty *= left / NOISE_MARGIN
        step.notes.append(
            f"the turning runs differ from their replays by {left:.1f} times the sensors' noise. "
            "So where it balances, its inertia and its rollers' speed are taken to be known that "
            "much less well"
        )
    step.values += values
    for key, value in result.direct.items():
        before = current_value(original, key)
        step.values.append(
            Value(
                key, before, value, 0.05 * value, _relative(key, value), note="voltage vs current"
            )
        )
    before = as_configured(original, [log for _, log in used])
    step.rms = {g: (before.rms_after.get(g, math.nan), v) for g, v in result.rms_after.items()}
    for (run, log), was, now in zip(used, before.sims_after, result.sims_after, strict=True):
        step.replays.append((run.file, log, was, now))
    if held is None:
        step.notes.append("only one driving run: none left to check the fit with")
        return found, step, None
    fitted = with_values(config, found)
    rms, sim = compare(fitted, held[1])
    floor = noise_floor(fitted, held[1])
    out = HeldOut(held[0].file, rms, floor, held[1], sim)
    shown = ", ".join(f"{g} {rms[g]:.3g} (noise {floor[g]:.2g})" for g in rms if g in floor)
    step.notes.append(f"held out {held[0].file}: {shown}")
    if not out.matches:
        step.warnings.append(
            f"the held-out run ({held[0].file}) doesn't match within the sensors' noise: "
            "see its plot"
        )
    return found, step, out


# --- the tracking wheels ----------------------------------------------------------------------


def _corrected_turn(angle, imu, scale: float):
    """Unwrap relative PROS rotation and correct each increment in its own direction."""
    if imu.scale_error_cw is None and imu.scale_error_ccw is None:
        return angle / (1 + scale)
    cw = scale if imu.scale_error_cw is None else imu.scale_error_cw
    ccw = scale if imu.scale_error_ccw is None else imu.scale_error_ccw
    valid = np.isfinite(angle)
    out = np.full_like(angle, np.nan, dtype=float)
    if valid.any():
        a = angle[valid]
        delta = np.diff(a, prepend=a[0])
        out[valid] = a[0] / (1 + scale) + np.cumsum(delta / (1 + np.where(delta > 0, cw, ccw)))
    return out


def _levers(
    config: RobotConfig, log: RobotLog, imu: int, scale: float
) -> dict[int, tuple[float, list[float]]]:
    """Each tracking wheel's travel per radian the robot turned (in), over the whole log and
    turn by turn."""
    device = next(s for s in config.sensors if s.port == imu)
    theta = -np.radians(_corrected_turn(log[f"imu{imu}_deg"], device, scale))
    ok = np.isfinite(theta)
    out = {}
    for s in config.sensors:
        if s.type != "rotation" or s.tracking_wheel is None or f"r{s.port}_cdeg" not in log:
            continue
        sign = -1.0 if s.reversed else 1.0
        travel = sign * log[f"r{s.port}_cdeg"] / 36000.0 * math.pi * s.tracking_wheel.diameter_in
        rows = ok & np.isfinite(travel)
        th, tr = theta[rows] - theta[rows][0], travel[rows] - travel[rows][0]
        if len(th) < 2 or abs(th[-1]) < math.pi:
            continue
        whole = float(tr[-1] / th[-1])
        marks = np.arange(0.0, abs(th[-1]), 2 * math.pi) * np.sign(th[-1])
        at = [int(np.argmin(np.abs(th - m))) for m in marks] + [len(th) - 1]
        turns = [
            float((tr[b] - tr[a]) / (th[b] - th[a]))
            for a, b in zip(at, at[1:], strict=False)
            if abs(th[b] - th[a]) > math.pi
        ]
        out[s.port] = (whole, turns)
    return out


def _by_drive_wheels(config: RobotConfig, log: RobotLog, imu: int, scale: float) -> np.ndarray:
    """How far the robot's middle went per radian it turned (in: ahead, and to its left), as its
    drive wheels had it roll. A way they all roll freely, as omni wheels do sideways, they say
    nothing of: 0."""
    device = next(s for s in config.sensors if s.port == imu)
    theta = -np.radians(_corrected_turn(log[f"imu{imu}_deg"], device, scale))
    theta = theta[np.isfinite(theta)]
    turned = float(theta[-1] - theta[0]) if len(theta) else 0.0
    if abs(turned) < math.pi:
        return np.zeros(2)
    per_rev = inches_per_rev(config)
    grip, went = [], []
    for gear in config.drivetrain.gearing.values():
        rolled = []  # by each motor
        for port in gear.motors:
            degrees = log.columns.get(f"m{abs(port)}_deg", np.empty(0))
            degrees = degrees[np.isfinite(degrees)]
            if len(degrees):
                turns = math.copysign(1.0, port) * float(degrees[-1] - degrees[0]) / 360.0
                rolled.append(turns * per_rev[abs(port)])
        for name in gear.wheels if rolled else ():
            # it rolls as its place moves along its rollers' axis
            wheel = config.drivetrain.wheel(name)
            axis = math.radians(wheel.heading_deg + wheel.roller_angle)
            way = np.array([math.cos(axis), math.sin(axis)])
            x, y = wheel.pos_in
            roll = float(np.mean(rolled)) / turned * math.cos(math.radians(wheel.roller_angle))
            grip.append(way)
            went.append(roll - float(way @ (-y, x)))
    if not grip:
        return np.zeros(2)
    return np.linalg.lstsq(np.array(grip), np.array(went), rcond=1e-6)[0]


def _swept_levers(config: RobotConfig, swept: Swept) -> dict[int, tuple[float, float]]:
    """Each tracking wheel's distance from the robot's middle, across its wheel (in: as
    ``_levers`` has it, by a turn about the middle), and how well that's known: how far it rolled
    in the sweeps, less what the middle's own going round the point it turned about, which the
    distance sensors told, had it roll."""
    out = {}
    for s in config.sensors:
        if s.type != "rotation" or s.tracking_wheel is None:
            continue
        beam = math.radians(s.tracking_wheel.heading_deg)
        across = np.array([-math.sin(beam), math.cos(beam)])
        levers, variances = [], []
        for turn in swept.turns.values():
            cdeg = turn.log.columns.get(f"r{s.port}_cdeg")
            if cdeg is None or turn.about_cov is None or not np.isfinite(cdeg).all():
                continue
            sign = -1.0 if s.reversed else 1.0
            rolled = sign * cdeg / 36000.0 * math.pi * s.tracking_wheel.diameter_in
            heading = np.radians(turn.heading)
            way = np.sign(
                np.diff(np.convolve(np.pad(heading, 2, mode="edge"), np.full(5, 0.2), "valid"))
            )
            turned = float(np.sum(np.abs(np.diff(heading))[way != 0]))
            if turned < math.pi:
                continue
            levers.append(
                float(np.sum(way * np.diff(rolled))) / turned - float(across @ turn.about)
            )
            variances.append(float(across @ turn.about_cov @ across))
        if levers:  # (the sensors' places are the same in each sweep, and err alike)
            out[s.port] = float(np.mean(levers)), math.sqrt(float(np.mean(variances)))
    return out


def fit_tracking(
    config: RobotConfig,
    spin: tuple[Run, RobotLog],
    *,
    swept: Swept | None = None,
    balance_in: float = BALANCE_IN,
    creep_factor: float = CREEP_FACTOR,
    original: RobotConfig | None = None,
    say: Say = _quiet,
) -> tuple[dict[int, dict], Step]:
    """Where each tracking wheel is (by port: pos_in, for those the logs pin down), from how far
    it rolls per turn of the robot (by its IMU). What that says is how far it is from the point
    the robot turns about. The spin replayed, with the wheel where the config says, finds that
    point; and as far as the drive's own wheels say where it really was, that's put right. What
    they can't say, how far ahead of its middle a tank drive on omni wheels turns, depends on
    how far ahead it balances, known to ``balance_in``, and on how slowly its rollers may slide
    before they grip less, known to a ``creep_factor``. Where those make too much of a difference,
    the distance sweeps, which measured the point (``swept``), tell better."""
    original = original or config
    run, log = spin
    step = Step("Slow spin: where the tracking wheels are", runs=[run.file])
    imus = [s for s in config.sensors if s.type == "imu" and f"imu{s.port}_deg" in log]
    if not imus:
        step.skipped = "the slow spin has no IMU readings"
        return {}, step
    imu = imus[0]
    scale = imu.scale_error or 0.0
    real = _levers(config, log, imu.port, scale)
    middle = _by_drive_wheels(config, log, imu.port, scale)
    say("slow spin: replaying it")
    # as it is, then with its balance point, and its rollers, as far off as they may be
    robots = [config, balanced(config, balance_in), balanced(config, -balance_in)]
    creep = {k: current_value(config, k) for k in creeping(config)}
    for factor in (creep_factor, 1 / creep_factor) if creep else ():
        robots.append(with_overrides(config, {k: factor * v for k, v in creep.items()}))
    replays = []
    for robot in robots:
        sim = simulate(robot, log, distance=False)
        off = middle - _by_drive_wheels(robot, sim, imu.port, scale)
        replays.append((_levers(robot, sim, imu.port, scale), off))
    by_sweeps = {} if swept is None else _swept_levers(config, swept)
    found: dict[int, dict] = {}
    for s in config.sensors:
        if s.port not in real or not all(s.port in levers for levers, _ in replays):
            continue
        lever, turns = real[s.port]
        heading = math.radians(s.tracking_wheel.heading_deg)
        rolls = np.array([math.cos(heading), math.sin(heading)])
        x, y = s.tracking_wheel.pos_in
        # the wheel is this much further out than configured, by each replay
        shift, *others = (lever - levers[s.port][0] - float(rolls @ off) for levers, off in replays)
        spread = float(np.std(turns, ddof=1)) / math.sqrt(len(turns)) if len(turns) > 1 else 0.0
        spread = math.hypot(spread, max(abs(other - shift) for other in others))
        how = "the slow spin"
        if s.port in by_sweeps and by_sweeps[s.port][1] < spread:
            out, spread = by_sweeps[s.port]
            shift = out - (x * math.sin(heading) - y * math.cos(heading))
            how = "the point the sweeps turned about"
        pos = (round(x + shift * math.sin(heading), 3), round(y - shift * math.cos(heading), 3))
        before = next(o.tracking_wheel.pos_in for o in original.sensors if o.port == s.port)
        across = "y" if abs(math.cos(heading)) >= abs(math.sin(heading)) else "x"
        value = Value(
            f"sensors.{s.port}.tracking_wheel.pos_in",
            before[1] if across == "y" else before[0],
            pos[1] if across == "y" else pos[0],
            spread,
            TOLERANCE_OF["pos_in"],
            note=f"{across}, across its wheel, by {how}",
        )
        step.values.append(value)
        if value.pinned:
            found[s.port] = {"pos_in": pos}
        else:
            step.notes.append(
                f"where tracking wheel {s.port} is depends on what point the robot turned about, "
                "which this session doesn't tell well enough: keep the place you measured. The "
                "drive's fit leaves its readings out"
            )
        if abs(math.cos(heading)) < 0.7:
            step.notes.append(
                f"tracking wheel {s.port} rolls sideways: the push can't measure its diameter, so "
                "its position here takes the config's diameter"
            )
    return found, step


def say_balance(step: Step) -> None:
    """What doesn't add up in where the drive's fit has the robot balance."""
    height, left = step.value(BODY[2]), step.value(BODY[1])
    if height is not None and abs(height.after - height.before) > max(
        HEIGHT_IN, 2 * height.uncertainty
    ):
        step.warnings.append(
            "the driving runs look like those of a robot that balances "
            f"{height.after:.1f} in above the floor, and its config says {height.before:g}: tip it "
            "and measure that again (cg_in), and check its weight"
        )
    if left is not None and left.pinned and abs(left.after - left.before) > SIDE_IN:
        step.warnings.append(
            f"it drives as if it balanced {abs(left.after - left.before):.1f} in further to its "
            f"{'left' if left.after > left.before else 'right'} than its config says: does "
            "something on that side rub or drag?"
        )


def creeping(config: RobotConfig) -> list[str]:
    """The robot's wheels' ``CREEP`` parameters (override keys)."""
    kinds = {w.type for w in config.drivetrain.wheels}
    return [f"wheel.{kind}.{name}" for kind, name in CREEP.items() if kind in kinds]


def _unplaced(step: Step) -> set[int]:
    """The tracking wheels (their ports) whose place ``fit_tracking`` didn't find finely: the
    drive's fit would bend to make up for it."""
    return {int(v.key.split(".")[1]) for v in step.values if not v.uncertainty <= FINE_IN}


def _without(runs: Sequence[tuple[Run, RobotLog]], ports: set[int]) -> list[tuple[Run, RobotLog]]:
    """The runs without these rotation sensors' readings."""
    names = {f"r{p}_cdeg" for p in ports}
    return [
        (run, replace(log, columns={k: v for k, v in log.columns.items() if k not in names}))
        for run, log in runs
    ]


# --- the distance sensors ---------------------------------------------------------------------


@dataclass
class Readings:
    """A distance sensor's readings in the sweeps, and what each should have been."""

    port: int
    time_ms: np.ndarray
    reading: np.ndarray  # mm, NaN for none
    confidence: np.ndarray
    true_mm: np.ndarray  # what it should have read: NaN if the beam met nothing
    angle: np.ndarray  # how far off square the beam met it (deg)
    new: np.ndarray  # whether the row's reading is new (not the one before, again)
    sweep: np.ndarray  # which sweep


def _field_without_pieces(field: FieldConfig) -> FieldConfig:
    return field.model_copy(
        update={"elements": tuple(e for e in field.elements if e.type != "piece")}
    )


def _sweep_headings(log: RobotLog, imu) -> np.ndarray | None:
    """Counterclockwise degrees turned from the spot, at each IMU sample."""
    column = f"imu{imu.port}_deg"
    if column not in log:
        return None
    t = log.time_ms
    turned = -_corrected_turn(log[column] - log[column][0], imu, imu.scale_error or 0.0)
    ok = np.isfinite(turned)
    if ok.sum() < 2:
        return None
    return np.interp(t, t[ok], turned[ok])


def _cast(device: DistanceDevice, robot, poses: np.ndarray):
    """What a sensor should read (mm), and how far off square its beam meets that (deg), with
    the robot at each pose (m, m, deg)."""
    true, angle = np.full(len(poses), np.nan), np.full(len(poses), np.nan)
    for row, (x, y, h) in enumerate(poses):
        robot.pose = (x, y, math.radians(h))
        mm = device.true_distance_mm()
        if mm is not None:
            true[row], angle[row] = mm, device.incidence_deg(mm)
    return true, angle


def _unique_samples(log: RobotLog) -> RobotLog:
    """The logger can record the initial state and first command at the same time."""
    keep = np.r_[np.diff(log.time_ms) != 0, True]
    if keep.all():
        return log
    return RobotLog({k: v[keep] for k, v in log.columns.items()}, info=log.info, marks=log.marks)


def _spot(log: RobotLog, field: FieldConfig) -> tuple[float, float, float] | None:
    """Where the log's test was to start on this field (in, in, deg), or None if it doesn't say.
    The spot was measured from two walls: if the field has another size now than when the plan was
    made, it's as far from those."""
    try:
        x, y, heading = (float(v) for v in log.info["spot"].split())
        planned = [float(v) for v in log.info.get("field_in", "").split()] or field.size_in
        walls = [float(v) for v in log.info.get("spot_from", "0 0").split()]
        x += walls[0] * (field.size_in[0] - planned[0]) / 2
        y += walls[1] * (field.size_in[1] - planned[1]) / 2
    except (KeyError, ValueError, IndexError):
        return None
    return x, y, heading


def _logged_sweeps(config, field, sweeps, imu) -> dict[int, sweep_fit.Sweep]:
    """The sweeps whose logs say where they were and how far the robot turned, by which each is."""
    params = resolve_params(config.overrides)
    spec = sensor_spec("imu", imu.noise, params.sensor_overrides.get("imu"))
    found = {}
    for k, (_, log) in enumerate(sweeps):
        spot = _spot(log, field)
        try:
            age = float(log.info.get("imu_age_ms", spec.latency_ms + spec.period_ms / 2))
        except ValueError:
            continue
        if spot is None:
            continue
        x_in, y_in, h_deg = spot
        if len(log) < 2 or not np.isfinite(log.time_ms).all() or np.any(np.diff(log.time_ms) < 0):
            continue
        if not all(math.isfinite(v) for v in (x_in, y_in, h_deg, age)):
            continue
        log = _unique_samples(log)
        turned = _sweep_headings(log, imu) if len(log) > 1 else None
        if turned is not None:
            found[k] = sweep_fit.Sweep(log, (x_in, y_in, h_deg), turned, age)
    return found


@dataclass
class Swept:
    """The sweeps, followed: where the robot was in each (by which it is), what they say of each
    distance sensor (by port), and the field's sensors to read along the way."""

    turns: dict[int, sweep_fit.Turn]
    beams: dict[int, sweep_fit.Beam]
    devices: dict[int, DistanceDevice]  # each where its readings say it is
    robot: types.SimpleNamespace  # what the devices are on: its pose is theirs
    # How much larger the field is than its config says (a fraction), which every beam's scale
    # has in it, how well that's known, and what to do about it; and the scales that the push
    # tells by itself, with how well (``check_field``)
    field_off: float = 0.0
    field_sd: float = 0.0
    field_wrong: str = ""
    by_lane: dict[int, tuple[float, float]] = field(default_factory=dict)
    lane_doubt: float = 0.0  # how far off the push lane's length may be (a fraction), if it's that
    field_unchecked: str = ""  # what the scales go by, if nothing told the field's size


def follow_sweeps(config, field, sweeps) -> Swept:
    """Where the robot was as it turned in each sweep, and what each distance sensor's readings
    make its scale, its delay and its place (calibration/sweep_fit.py)."""
    bare = _field_without_pieces(field)
    arena = Arena.of(bare)
    imu = next((s for s in config.sensors if s.type == "imu"), None)
    logged = {} if imu is None else _logged_sweeps(config, field, sweeps, imu)
    turns, beams = sweep_fit.locate(config, bare, list(logged.values())) if logged else ([], {})
    spec = sensor_spec("distance", "ideal")
    rng = np.random.default_rng(0)
    robot = types.SimpleNamespace(pose=(0.0, 0.0, 0.0))
    devices = {}
    for s in config.sensors:
        if s.type == "distance":
            placed = s if s.port not in beams else beams[s.port].placed(s)
            devices[s.port] = DistanceDevice(placed, robot, bare, spec, rng, arena, unmapped=rng)
    return Swept(dict(zip(logged, turns, strict=True)), beams, devices, robot)


def _pushed(
    config: RobotConfig, field: FieldConfig, log: RobotLog
) -> tuple[tuple[np.ndarray, ...], float] | None:
    """Where the push had the robot at each row (in, in, rad), and how well the lane's length and
    the wheels say how far along it (a fraction): by a tracking wheel that rolls along it, or
    else by the drive's own. None if the log doesn't say."""
    length = float(log.info.get("length_in") or 0)
    travel, uneven = (
        _travel(log, [p for ports in drive_ports(config).values() for p in ports]),
        UNEVEN,
    )
    for s in config.sensors:
        if s.type != "rotation" or s.tracking_wheel is None or f"r{s.port}_cdeg" not in log:
            continue
        turned = log[f"r{s.port}_cdeg"]
        known = np.isfinite(turned)
        along = abs(math.cos(math.radians(s.tracking_wheel.heading_deg)))
        if along > 0.99 and known.sum() > len(log) / 2:
            travel, uneven = np.abs(turned - turned[known][0]), 0.0
            break
    known = np.isfinite(travel)
    spot = _spot(log, field)
    if length <= 0 or spot is None or known.sum() < FEW or travel[known][-1] <= 0:
        return None
    x, y, way = spot[0], spot[1], math.radians(spot[2])
    gone = np.interp(log.time_ms, log.time_ms[known], travel[known]) / travel[known][-1]
    ahead = length * (1 - gone if log.info.get("direction") == "back" else gone)
    heading = np.full(len(log), way)
    for s in config.sensors:  # as it was pushed: nobody pushes quite straight
        if s.type == "imu" and (turned := _sweep_headings(log, s)) is not None:
            heading = way + np.radians(turned)
            break
    pose = x + ahead * math.cos(way), y + ahead * math.sin(way), heading
    return pose, math.hypot(_lane_in(log) / length, uneven)


def lane_scales(
    config: RobotConfig,
    field: FieldConfig,
    pushes: Sequence[tuple[Run, RobotLog]],
    beams: dict[int, sweep_fit.Beam],
) -> tuple[dict[int, tuple[float, float]], float]:
    """The scale of each of these distance sensors that faces along the push lane (by port, with
    how well its readings tell it): how much more its reading changed than what it looked at came
    nearer, or went further off, as the robot was pushed. And how well the lane's length is known.
    That was taped, so this owes nothing to the field's size: only which way what it looked at
    faces. Seen squarely that makes no odds; at 30 degrees, a beam a degree from where it should
    point reads as one with 1% more scale, which counts in how well it's told."""
    bare = _field_without_pieces(field)
    lane, parts = math.inf, {}
    for k, (_, log) in enumerate(pushes):
        log = _unique_samples(log)
        if (pushed := _pushed(config, field, log)) is None:
            continue
        pose, known = pushed
        lane, t = min(lane, known), log.time_ms.astype(float)
        for sensor in config.sensors:
            mm = log.columns.get(f"d{sensor.port}_mm")
            if sensor.port not in beams or mm is None:
                continue
            if abs(math.cos(math.radians(sensor.heading_deg))) < math.cos(math.radians(ALONG_DEG)):
                continue
            placed = beams[sensor.port].placed(sensor)
            should, aside = (
                sweep_fit.ranges_in(bare, placed, *pose, tilt=math.radians(tilt))
                for tilt in (0.0, AIM_DEG)
            )
            rate = np.convolve(
                np.pad(np.gradient(should, t), 3, mode="edge"), np.full(7, 1 / 7), "valid"
            )  # in/ms, over 70 ms
            use = sweep_fit.new_readings(mm) & (mm > 25.4 * sweep_fit.NEAREST_IN) & (mm < 9999)
            use &= (np.abs(rate) < 0.1) & (np.abs(aside - should) < 0.1 * should)  # one thing
            if use.sum() < FEW:
                continue
            read, should, aside, rate = mm[use] / 25.4, should[use], aside[use], rate[use]
            # each thing it looked at as far off as it is, whatever the field's config says
            thing = np.cumsum(np.abs(np.diff(read - should, prepend=read[0] - should[0])) > 3.0)
            rows = read, should, aside, rate, 1000 * k + thing, 1e6 * k + t[use] // 500
            parts.setdefault(sensor.port, []).append(rows)
    found = {}
    for port, logs in parts.items():
        read, should, aside, rate, thing, block = map(np.concatenate, zip(*logs, strict=True))
        # by its scale, how late it is, and how much further off each thing was
        slope = np.column_stack([should, -rate, *(thing == k for k in np.unique(thing))])
        slope, weight = slope.astype(float), np.ones(len(read))
        for _ in range(30):
            root = np.sqrt(weight)
            fitted = np.linalg.lstsq(slope * root[:, None], read * root, rcond=None)[0]
            miss = read - slope @ fitted
            noise = max(0.08, 1.4826 * float(np.median(np.abs(miss))))  # in
            weight = 1 / (1 + (miss / (2.5 * noise)) ** 2)
        sd = standard_errors(slope * root[:, None], miss * root, block)[0]
        askew = np.linalg.lstsq(slope * root[:, None], aside * root, rcond=None)[0][0] - 1.0
        found[port] = float(fitted[0]) - 1.0, math.hypot(sd, askew)
    return found, lane


def check_field(
    config: RobotConfig,
    field: FieldConfig,
    swept: Swept,
    pushes: Sequence[tuple[Run, RobotLog]] = (),
    *,
    surveyed: bool = False,
) -> None:
    """A robot turning on the spot can't tell sensors that all read 1% short from a field that's
    1% smaller: everything it sees is the same. So the sweeps' scales go by the size in the
    field's config, and the push says how far that can be trusted: its lane was taped. Either may
    be wrong, so the truth is taken to be midway between the two, give or take half of what they
    differ by (``Swept.field_off``). A field that was ``surveyed`` is known as well as a tape
    measure tells. With no push that tells, what the scales have in common is doubt, and so is
    how far a sweep began from its spot."""
    size = math.sqrt(field.size_in[0] * field.size_in[1])
    taped = FIELD_IN / size
    swept.field_off, swept.field_sd, swept.field_wrong = 0.0, taped, ""
    swept.by_lane, swept.lane_doubt, swept.field_unchecked = {}, 0.0, ""
    beams = {
        port: beam
        for port, beam in swept.beams.items()
        if not _mount_off(beam) and abs(beam.scale) <= SCALE_FAR
    }
    if surveyed or not beams:
        return
    by_lane, lane = lane_scales(config, field, pushes, beams)
    off, sd = 0.0, math.inf
    if by_lane:
        off, sd = _mean(
            [
                (beams[port].scale - scale, math.hypot(beams[port].scale_sd, known))
                for port, (scale, known) in by_lane.items()
            ]
        )
        sd = math.hypot(sd, lane)
    if sd <= LANE_TELLS:
        swept.field_off = off / 2
        swept.field_sd = max(math.hypot(sd, taped), abs(off)) / 2
        if abs(off) <= 2 * math.hypot(sd, taped):
            swept.by_lane = {
                port: (scale, max(math.hypot(known, lane), abs(off) / 2))
                for port, (scale, known) in by_lane.items()
            }
            return
        swept.field_sd = swept.lane_doubt = abs(off)  # (one of the two is this far off)
        # (one or two sensors don't tell it apart well from where they are on the robot)
        across = f"about {size * (1 + off):.1f} in across, and its config says {size:g}"
        if len(beams) < 3:
            across = f"{'smaller' if off < 0 else 'larger'} than its config says ({size:g} in)"
        swept.field_wrong = (
            f"by the push lane the field is {across}. Measure it between its walls: if that's it, "
            "correct its size_in and fit again. If it isn't, the lane's lines weren't as far "
            "apart as the map says: tape it again, and push again. Until then neither the "
            "sensors' scales nor the wheels' sizes are certain"
        )
        return
    swept.field_unchecked = (
        f"the sensors' scales go by the field's size in its config ({size:g} in), which nothing "
        "in this session could check: was it measured?"
    )
    shared, _ = _mean([(b.scale, b.scale_sd) for b in beams.values()])
    # (a spot this far from where it was measured to be says so too: its walls aren't there)
    begun = max(math.hypot(*turn.put[:2]) for turn in swept.turns.values())
    far = 2 * begun / size if begun > SPOT_FAR_IN else 0.0
    swept.field_sd = math.hypot(taped, max(abs(shared), far))
    if abs(shared) > 2 * taped:
        swept.field_wrong = (
            f"the distance sensors read {abs(shared):.1%} {'short' if shared < 0 else 'long'} "
            f"between them, or the field is {abs(shared) * size:.1f} in "
            f"{'smaller' if shared < 0 else 'larger'} than its config says: the sweeps can't tell "
            "which. Measure the field between its walls, and correct its size_in if that's it. If "
            f"it isn't, they do read {'short' if shared < 0 else 'long'}: give each its scale in "
            "the config yourself"
        )


def last_pushes(pushes: Sequence[tuple[Run, RobotLog]]) -> list[tuple[Run, RobotLog]]:
    """The last push there and back. One done again stands for those before it, whose lane may
    have been taped wrong."""
    begins = [k for k, (_, log) in enumerate(pushes) if log.info.get("direction") != "back"]
    return list(pushes[begins[-1] :] if begins else pushes)


def _mean(values: Sequence[tuple[float, float]]) -> tuple[float, float]:
    """The mean of values, each with its standard deviation, and the mean's own: no less than
    their scatter says."""
    v, sd = (np.array(column) for column in zip(*values, strict=True))
    weight = 1 / np.maximum(sd, 1e-6) ** 2
    mean = float(weight @ v / weight.sum())
    scatter = math.sqrt(float(np.mean((v - mean) ** 2)) / max(len(v) - 1, 1))
    return mean, max(1 / math.sqrt(weight.sum()), scatter)


def _taken_ms(turn: sweep_fit.Turn, reading: np.ndarray, new: np.ndarray, delay_ms: float):
    """When each row's reading was taken (ms, by the log's clock): the sensor's delay before the
    reading came, which was in the row where it's new; one that was there already as the log
    began, or a miss (which doesn't say when it's new), that long before, on average."""
    t = turn.log.time_ms
    since = np.maximum.accumulate(np.where(new, np.arange(len(t)), 0))
    held = t - (t - np.diff(t, prepend=t[0]) / 2)[since]
    known = np.isfinite(reading) & (since > 0)
    held = np.where(known, held, np.mean(held[known]) if known.any() else 0.0)
    return t - held - delay_ms


def sweep_readings(
    config: RobotConfig, field: FieldConfig, sweeps: Sequence[tuple[Run, RobotLog]]
) -> dict[int, Readings]:
    """Each distance sensor's readings in the sweeps, and what each should have been from where
    the robot was."""
    return _readings(follow_sweeps(config, field, sweeps))


def _readings(swept: Swept) -> dict[int, Readings]:
    parts: dict[int, list[dict]] = {}
    delays = [beam.delay_ms for beam in swept.beams.values()]
    for k, turn in swept.turns.items():
        log = turn.log
        t = log.time_ms
        places = in_to_m(turn.x), in_to_m(turn.y), turn.heading
        for port, device in swept.devices.items():
            if f"d{port}_mm" not in log:
                continue
            reading = log[f"d{port}_mm"]
            confidence = log[f"d{port}_conf"] if f"d{port}_conf" in log else np.full(len(t), 63.0)
            same = np.zeros(len(t), dtype=bool)
            same[1:] = (reading[1:] == reading[:-1]) | (
                np.isnan(reading[1:]) & np.isnan(reading[:-1])
            )
            beam = swept.beams.get(port)  # (one too few readings told: as the others are)
            delay = beam.delay_ms if beam else float(np.mean(delays)) if delays else 0.0
            taken = _taken_ms(turn, reading, ~same, delay) + turn.imu_age_ms
            poses = np.column_stack([np.interp(taken, t, v) for v in places])
            true, angle = _cast(device, swept.robot, poses)
            parts.setdefault(port, []).append(
                {
                    "time_ms": t,
                    "reading": reading,
                    "confidence": confidence,
                    "true_mm": true,
                    "angle": angle,
                    "new": ~same,
                    "sweep": np.full(len(t), k),
                }
            )
    return {
        port: Readings(port, **{key: np.concatenate([p[key] for p in ps]) for key in ps[0]})
        for port, ps in parts.items()
    }


RANGE_SD_MM = 25.0  # how well a sensor's range is known at best: some come back a little further
FADES_MM = (5.0, 15.0, 30.0, 60.0, 120.0, 240.0)  # over how far a range may end, as it's fitted
STRAY = 0.01  # beams that do otherwise than their distance says
LOST = (0.01, 0.05, 0.15)  # the share of beams a sensor may lose at any distance, as it's fitted


def _range(readings: Sequence[Readings], spec) -> tuple[float | None, float, str]:
    """The sensors' range (mm), how well it's known, and what showed it: beams near square came
    back out to here, and no further. Where they come back less and less often instead, over
    several hundred mm, there's no one range, and nor is there where they all came back as far
    as the sweeps reached."""
    true = np.concatenate([r.true_mm[r.angle < SQUARE_DEG] for r in readings])
    seen = np.concatenate([np.isfinite(r.reading[r.angle < SQUARE_DEG]) for r in readings])
    keep = np.isfinite(true)
    true, seen = true[keep], seen[keep]
    if not seen.any():
        return None, math.inf, "no beam near square came back: is the field config the real field?"
    longest = float(true[seen].max())

    def unlikely(at: float, fade: float, lost: float) -> float:
        """How unlikely these beams are if half come back at a distance, the rest fade out
        around it (a logistic curve), and some are lost wherever they go."""
        back = STRAY + (1 - STRAY - lost) / (1 + np.exp(np.clip((true - at) / fade, -50, 50)))
        return -float(np.sum(np.log(np.where(seen, back, 1 - back))))

    tried = np.arange(math.floor(true.min() / 10) * 10, true.max() + 10, 10.0)
    fits = [(unlikely(at, f, lost), f, at) for lost in LOST for f in FADES_MM for at in tried]
    least, fade, _ = min(fits)
    endless = min(unlikely(math.inf, 1.0, lost) for lost in LOST)
    if endless - least < 5 * -math.log(STRAY):  # (five misses past an end)
        if longest > spec.max_range_mm:
            how = (
                f"beams near square came back out to {longest:.0f} mm, as far as the sweeps "
                f"reached: the range is that at least, and the config's {spec.max_range_mm:g} mm "
                "is too short"
            )
            return round(longest, -1), math.inf, how
        return (
            None,
            math.inf,
            f"every beam near square came back, out to {longest:.0f} mm: the range stays "
            f"{spec.max_range_mm:g} mm",
        )
    near = [at for miss, _, at in fits if miss <= least + 0.5]  # within one standard deviation
    found = 0.5 * (min(near) + max(near))
    sd = max(RANGE_SD_MM, (max(near) - min(near)) / math.sqrt(12), 1.8 * fade)
    how = f"beams near square came back out to {round(found, -1):.0f} mm, and past it they didn't"
    if fade > RANGE_SD_MM:
        how = (
            f"beams near square came back less and less often past {found - 3 * fade:.0f} mm, half "
            f"of them at {found:.0f} mm: no one range fits them"
        )
    return round(found, -1), float(sd), how


def _glancing(readings: Sequence[Readings], max_range: float) -> dict | None:
    """Misses at glancing angles: the angle and the distance past which a beam misses this
    often (the best split, by likelihood), or None if there are too few readings to tell. A
    sensor's last beam is in every row until its next, so rows count for as many beams as they
    really are."""
    rows = sum(int(np.isfinite(r.reading).sum()) for r in readings)
    beams = sum(int((r.new & np.isfinite(r.reading)).sum()) for r in readings)
    held = max(rows / max(beams, 1), 1.0)  # rows a beam
    true = np.concatenate([r.true_mm for r in readings])
    angle = np.concatenate([r.angle for r in readings])
    seen = np.concatenate([np.isfinite(r.reading) for r in readings])
    keep = np.isfinite(true) & (true >= 20) & (true <= max_range - 50)
    true, angle, missed = true[keep], angle[keep], ~seen[keep]
    if len(true) < FEW:
        return None

    def loglik(k: int, n: int) -> float:
        if n == 0 or k == 0 or k == n:
            return 0.0
        p = k / n
        return (k * math.log(p) + (n - k) * math.log(1 - p)) / held

    base = loglik(int(missed.sum()), len(missed))
    grid = []
    for deg in np.arange(15.0, 86.0, 2.5):
        for mm in np.arange(0.0, max_range, 100.0):
            inside = (angle > deg) & (true > mm)
            n_in = int(inside.sum())
            if n_in < 10:
                continue
            k_in, k_out = int(missed[inside].sum()), int(missed[~inside].sum())
            ll = loglik(k_in, n_in) + loglik(k_out, len(missed) - n_in)
            grid.append(
                (ll, float(deg), float(mm), k_in / n_in, n_in, k_out / max(len(missed) - n_in, 1))
            )
    if not grid:
        return None
    best = max(grid)
    ll, deg, mm, p_in, n_in, p_out = best
    if ll - base < 3.0 or p_in < 0.05:  # no better than missing evenly everywhere
        n = len(missed)
        return {
            "miss": 0.0,
            "deg": math.nan,
            "mm": math.nan,
            "n": n,
            "outside": float(missed.mean()),
            "sd": (math.sqrt(held / n), math.nan, math.nan),
        }
    near = [g for g in grid if g[0] >= ll - 0.5]  # within one standard deviation
    sd_deg = max(np.ptp([g[1] for g in near]) / 2, 1.25)
    sd_mm = max(np.ptp([g[2] for g in near]) / 2, 50.0)
    # how often, from the beams well inside that: near its edges, a little error in where the
    # robot was puts beams on the wrong side of it
    deep = (angle > deg + INSIDE_DEG) & (true > mm + INSIDE_MM)
    if deep.sum() >= FEW:
        p_in, n_in = float(missed[deep].mean()), int(deep.sum())
    sd_p = math.sqrt(max(p_in * (1 - p_in), 0.01) * held / n_in)
    return {
        "miss": p_in,
        "deg": deg,
        "mm": mm,
        "n": round(n_in / held),
        "outside": p_out,
        "sd": (sd_p, sd_deg, sd_mm),
    }


def _noise(readings: Sequence[Readings]) -> dict[str, tuple[float, float, int]]:
    """The readings' noise from each new reading against its neighbours (second differences,
    which a slowly turning beam hardly curves): long_noise_fraction past 200 mm and
    short_noise_mm closer, with their uncertainty and how many readings told."""
    long, short = [], []
    for r in readings:
        rows = np.flatnonzero(r.new & np.isfinite(r.reading))
        for k in range(1, len(rows) - 1):
            a, b, c = rows[k - 1], rows[k], rows[k + 1]
            if r.sweep[a] != r.sweep[c] or r.time_ms[c] - r.time_ms[a] > 100:
                continue
            if not (
                np.isfinite(r.true_mm[[a, b, c]]).all() and (r.angle[[a, b, c]] < NOISE_DEG).all()
            ):
                continue
            if np.ptp(r.true_mm[[a, b, c]]) > 0.1 * r.true_mm[b]:
                continue  # the beam moved from one thing to another
            e = r.reading[c] - 2 * r.reading[b] + r.reading[a]
            if r.true_mm[b] >= 200:
                long.append(abs(e) / r.true_mm[b])
            else:
                short.append(abs(e))
    gauss = 0.6745 * math.sqrt(6)  # a normal's median |x| over its sd, for 6 sd^2 of variance
    out = {}
    if len(long) >= FEW:
        value = float(np.median(long)) / gauss
        out["sensor.distance.long_noise_fraction"] = (
            value,
            1.2 * value / math.sqrt(len(long)),
            len(long),
        )
    if len(short) >= FEW:
        value = float(np.median(short)) / gauss
        out["sensor.distance.short_noise_mm"] = (
            value,
            1.2 * value / math.sqrt(len(short)),
            len(short),
        )
    return out


def _confidence(readings: Sequence[Readings]) -> dict[str, tuple[float, float]] | None:
    """How the confidence drops: per meter past 0.2 m and per degree off square (least
    squares over the new readings, those it didn't clip at 0)."""
    x1, x2, y = [], [], []
    for r in readings:
        rows = r.new & np.isfinite(r.reading) & np.isfinite(r.true_mm) & (r.confidence > 0)
        x1.append(np.maximum(r.true_mm[rows] / 1000.0 - 0.2, 0.0))
        x2.append(r.angle[rows])
        y.append(63.0 - r.confidence[rows])
    x = np.column_stack([np.concatenate(x1), np.concatenate(x2)])
    y = np.concatenate(y)
    if len(y) < FEW:
        return None
    coef, *_ = np.linalg.lstsq(x, y, rcond=None)
    coef = np.maximum(coef, 0.0)
    resid = y - x @ coef
    sigma2 = float(resid @ resid) / max(len(y) - 2, 1)
    try:
        spread = np.sqrt(np.diag(np.linalg.inv(x.T @ x)) * sigma2)
    except np.linalg.LinAlgError:
        spread = np.full(2, math.inf)
    return {
        "sensor.distance.confidence_per_m": (float(coef[0]), float(spread[0])),
        "sensor.distance.confidence_per_deg": (float(coef[1]), float(spread[1])),
    }


def _mount_off(beam: sweep_fit.Beam) -> str:
    """How far a sensor is from where the config has it, if that's further than a ruler's error
    could be ('' if not): its scale and delay lean on where it is."""
    off = []
    along, across = beam.along_in, beam.across_in
    if math.hypot(along, across) > MOUNT_FAR_IN:
        off.append(f"{math.hypot(along, across):.1f} in away")
    if abs(beam.turned_deg) > MOUNT_FAR_DEG:
        way = "counterclockwise" if beam.turned_deg > 0 else "clockwise"
        off.append(f"turned {abs(beam.turned_deg):.0f} degrees {way}")
    return " and ".join(off)


def beam_values(config: RobotConfig, swept: Swept) -> list[Value]:
    """Each distance sensor's scale and delay, as the sweeps tell them."""
    params = resolve_params(config.overrides)
    imu = next((s for s in config.sensors if s.type == "imu"), None)
    values = []
    for sensor in config.sensors:
        beam = swept.beams.get(sensor.port)
        if beam is None:
            continue
        # a delay is told by the IMU's readings, whose own age is known to one of its periods
        period = sensor_spec("imu", imu.noise, params.sensor_overrides.get("imu")).period_ms
        measured = all("imu_age_ms" in turn.log.info for turn in swept.turns.values())
        clock = 0.0 if measured else period / math.sqrt(12)
        note, trust = f"{beam.returns} new readings", 1.0
        if _mount_off(beam) or abs(beam.scale) > SCALE_FAR:
            note, trust = f"{note}, but its place in the config looks wrong", math.inf
        key = f"sensors.{sensor.port}"
        late = sensor.latency_ms if sensor.latency_ms is not None else math.nan
        scale = beam.scale - swept.field_off
        scale_sd = math.hypot(beam.scale_sd, swept.field_sd)
        by_lane, lane_sd = swept.by_lane.get(sensor.port, (0.0, math.inf))
        by = note
        if lane_sd < 0.8 * scale_sd:  # (clearly the better known)
            scale, scale_sd, by = by_lane, lane_sd, f"{note}; by the push lane's length"
        sd = math.hypot(beam.delay_sd, clock)
        values += [
            Value(f"{key}.scale", sensor.scale, round(scale, 6), scale_sd * trust, 0.003, by),
            Value(f"{key}.latency_ms", late, round(beam.delay_ms), sd * trust, 5.0, note),
        ]
    return values


def beam_calibration(config, field, sweeps, pushes=()) -> list[Value]:
    """Each distance sensor's scale and delay, from the sweeps, and the push if there is one."""
    swept = follow_sweeps(config, field, sweeps)
    check_field(config, field, swept, pushes)
    return beam_values(config, swept)


def say_where(step: Step, swept: Swept) -> None:
    """Where the robot was in each sweep, and what isn't where it should be."""
    for k, turn in swept.turns.items():
        if math.isfinite(turn.known_in):
            step.notes.append(
                f"sweep {k + 1}: the robot's center moved up to {turn.moved_in:.1f} in as it "
                f"turned (known to about {turn.known_in:.1f} in)"
            )
        x, y, heading = turn.put
        if math.hypot(x, y) > SPOT_FAR_IN or abs(heading) > SPOT_FAR_DEG:
            step.warnings.append(
                f"sweep {k + 1} looks to have begun {math.hypot(x, y):.1f} in and "
                f"{abs(heading):.0f} degrees from its spot: was the robot put where the map says, "
                "and is the field's size right in its config?"
            )
    if swept.field_wrong:
        step.warnings.append(swept.field_wrong)
    elif swept.field_unchecked:
        step.notes.append(swept.field_unchecked)
    for port, beam in swept.beams.items():
        if off := _mount_off(beam):
            step.warnings.append(
                f"the distance sensor on port {port} looks to be {off} from where the config has "
                "it: check its pos_in and heading_deg"
            )


def fit_distance(
    config: RobotConfig,
    field: FieldConfig,
    sweeps: Sequence[tuple[Run, RobotLog]],
    *,
    swept: Swept | None = None,
    pushes: Sequence[tuple[Run, RobotLog]] = (),
) -> tuple[dict[str, float], Step]:
    """The distance sensors' noise, range, glancing misses and confidence from the sweeps,
    against what each should have read from where it was: the overrides and the step.
    ``swept``: the sweeps followed already (``follow_sweeps``) and checked (``check_field``);
    or ``pushes``: the push, whose length checks the field's size."""
    step = Step("Distance sweeps: the distance sensors", runs=[r.file for r, _ in sweeps])
    params = resolve_params(config.overrides)
    spec = sensor_spec("distance", "default", params.sensor_overrides.get("distance"))
    if swept is None:
        swept = follow_sweeps(config, field, sweeps)
        check_field(config, field, swept, pushes)
    readings = _readings(swept)
    step.readings = readings
    found: dict[str, float] = {}
    if not readings:
        step.skipped = "no sweep has a spot and both IMU and distance readings"
        return found, step
    say_where(step, swept)
    step.values.extend(beam_values(config, swept))
    for r in readings.values():  # a sensor that reads far from what it should is set up wrong
        both = np.isfinite(r.reading) & np.isfinite(r.true_mm) & (r.angle < SQUARE_DEG) & r.new
        if both.sum() >= FEW:
            off = float(np.median(np.abs(r.reading[both] - r.true_mm[both]) / r.true_mm[both]))
            step.notes.append(
                f"port {r.port}: {both.sum()} readings near square, {off:.1%} off what it should"
            )
            if off > SCALE_FAR:
                step.warnings.append(
                    f"the distance sensor on port {r.port} reads {off:.0%} off what it should: "
                    "check its pos_in and heading_deg in the config, and the spot it swept from"
                )

    def put(key: str, value: float, sigma: float, digits: int, note: str = "") -> None:
        before = getattr(spec, key.rsplit(".", 1)[1])
        found[key] = float(round(float(value), digits))
        step.values.append(Value(key, before, found[key], sigma, _relative(key, value), note))

    for key, (value, sigma, n) in _noise(readings.values()).items():
        put(key, value, sigma, 4 if key.endswith("fraction") else 2, f"{n} readings")
    if "sensor.distance.short_noise_mm" not in found:
        step.notes.append("too few readings under 200 mm to tell short_noise_mm: it stays as it is")
    reach, known, how = _range(readings.values(), spec)
    step.notes.append(how)
    if reach is not None:
        put("sensor.distance.max_range_mm", reach, known, 0)
    max_range = found.get("sensor.distance.max_range_mm", spec.max_range_mm)
    glancing = _glancing(readings.values(), max_range)
    if glancing is None:
        step.notes.append("too few readings to tell misses at glancing angles")
    else:
        sd_p, sd_deg, sd_mm = glancing["sd"]
        put(
            "sensor.distance.glancing_miss",
            glancing["miss"],
            sd_p,
            2,
            f"of about {glancing['n']} beams",
        )
        if glancing["miss"] > 0:
            put("sensor.distance.glancing_deg", glancing["deg"], sd_deg, 1)
            put("sensor.distance.glancing_mm", glancing["mm"], sd_mm, 0)
        if glancing["outside"] > 0.05:
            step.warnings.append(
                f"{glancing['outside']:.0%} of the readings that should have come back didn't, "
                "beyond the glancing ones: is the field config the real field, elements and all?"
            )
    confidence = _confidence(readings.values())
    if confidence is None:
        step.notes.append("too few readings to tell how the confidence drops")
    else:
        for key, (value, sigma) in confidence.items():
            put(key, value, sigma, 3)
    return found, step


# --- the drive model --------------------------------------------------------------------------


def drive_model(
    config: RobotConfig, runs: Sequence[tuple[Run, RobotLog]]
) -> feedforward.DriveModel | None:
    """kS, kV, kA and kT for vexsim's own motions, from the driving runs as they were logged
    (each side's voltage and wheel speed), with the wheels' measured diameters."""
    if config.drivetrain.type not in ("differential", "hdrive"):
        return None
    fitted = feedforward.fit_logs(config, [log for _, log in runs])
    arcs = [log for run, log in runs if run.test == "arc"]
    return (
        None if fitted is None else replace(fitted, arc_accel=feedforward.arc_accel(config, arcs))
    )


# --- the whole session ------------------------------------------------------------------------


@dataclass
class Calibration:
    """What a session's fit found: each step, the config with all of it, and the changes."""

    robot: str
    session: Path
    steps: list[Step]
    config: RobotConfig  # the robot as calibrated
    overrides: dict[str, float]  # new or changed override values
    diameters: dict[str, float]  # drive group: its wheels' diameter (in)
    tracking: dict[int, dict]  # tracking wheel's port: changed fields (diameter_in, pos_in)
    imu_scales: dict[int, float]  # IMU's port: scale_error
    held_out: HeldOut | None = None
    drive: feedforward.DriveModel | None = None

    def values(self) -> list[Value]:
        """Every value found, the last step's where two steps found one (the second push)."""
        out: dict[str, Value] = {}
        for step in self.steps:
            for v in step.values:
                out[v.key] = v
        return list(out.values())

    @property
    def told(self) -> set[str]:
        """The names of the values that the logs pin down."""
        return {v.key for v in self.values() if v.pinned}

    @property
    def warnings(self) -> list[str]:
        return [w for s in self.steps for w in s.warnings]


def calibrate(
    config: RobotConfig,
    session: Session,
    field: FieldConfig | None = None,
    *,
    workers: int = 1,
    say: Say = _quiet,
) -> Calibration:
    """Fit the whole session, test by test (the module says in which order and why).
    Raises SessionError if it can't: a failed device check, or a test the fit needs missing."""
    passed_device_check(session)
    if session.robot and config.name and session.robot != config.name:
        raise SessionError(
            f"the session is {session.robot}'s, and the config is {config.name}'s: "
            "pick the robot's config"
        )
    original = config
    steps: list[Step] = []
    overrides: dict[str, float] = {}

    free = session.logs("free_spin")
    if not free:
        raise SessionError("the session has no free spin (test 2): run it and collect its log")
    pushes = last_pushes(session.logs("push"))
    check_cartridges(config, pushes)
    run, log = free[-1]
    say("free spin")
    motors, step = fit_free_spin(config, log, run=run, workers=workers, say=say)
    steps.append(step)
    overrides.update(motors)
    config = with_overrides(config, motors)

    scales: dict[int, float] = {}
    turns, still = session.logs("imu_turns"), session.logs("imu_still")
    if imu_ports(config) and (turns or still):
        say("IMU")
        scales, imu_noise_found, step = fit_imu(config, still, turns)
        steps.append(step)
        overrides.update(imu_noise_found)
        config = with_overrides(with_sensor_values(config, step), imu_noise_found)

    if not pushes:
        raise SessionError("the session has no push (test 5): run it and collect its logs")
    runs = driving_runs(session)
    if not runs:
        raise SessionError("the session has no driving runs (tests 6): run them and collect them")
    diameters: dict[str, float] = {}
    tracking: dict[int, dict] = {}
    also: list[str] | None = None  # what the drive's fit finds beside the wheels' friction: all...
    kept: list[Value] = []  # ...but what the first round finds no better than the config has it
    balance_in, creep_factor = BALANCE_IN, CREEP_FACTOR
    held, spin_step = None, None
    used = runs
    spins = session.logs("slow_spin")
    has_tracking = any(s.type == "rotation" and s.tracking_wheel for s in config.sensors)
    # The sweeps need nothing but the IMU, and say what point the robot turns about, which
    # places the tracking wheels
    sweeps = [(r, log) for test in _sweep_tests(session) for r, log in session.logs(test)]
    swept = None
    if sweeps and field is not None:
        say("following the distance sweeps")
        swept = follow_sweeps(config, field, sweeps)
        check_field(config, field, swept, pushes)
    doubt = 0.0 if swept is None else swept.lane_doubt
    # The push replays with the friction the drive finds, so both go twice; the tracking
    # wheels go between, as the drive's fit compares their readings too, and what point the robot
    # turned about in the slow spin depends on where it balances.
    for round_ in (1, 2):
        say(f"push (round {round_} of 2)")
        diameters, rolled, push_step = fit_push(
            config, pushes, doubt=doubt, original=original, say=say
        )
        for port, d in rolled.items():
            tracking.setdefault(port, {})["diameter_in"] = d
        config = with_tracking(with_diameters(config, diameters), tracking)
        if spins and has_tracking:
            say(f"slow spin (round {round_} of 2)")
            placed, spin_step = fit_tracking(
                config,
                spins[-1],
                swept=swept,
                balance_in=balance_in,
                creep_factor=creep_factor,
                original=original,
                say=say,
            )
            for port, fields in placed.items():
                tracking.setdefault(port, {}).update(fields)
            config = with_tracking(config, tracking)
            # In a turn, a wheel's readings tell its place first: one that's an inch out would
            # bend the friction until the robot turned about another point.
            used = _without(runs, _unplaced(spin_step))
        say(f"drive (round {round_} of 2)")
        drive, drive_step, held = fit_drive(
            config,
            used,
            original=original,
            also=also,
            look_around=round_ == 1,
            max_iterations=12 if round_ == 1 else 6,
            workers=workers,
            say=say,
        )
        # only what the logs pin down carries on (a session without turns can't tell the
        # wheels' sideways grip: a guess at it would mislead the second push)
        pinned = {
            k: v for k, v in drive.items() if (got := drive_step.value(k)) is None or got.pinned
        }
        if round_ == 1:  # (the height is never pinned down: tipping the robot tells it)
            also = [k for k in (*creeping(config), *BODY) if k in pinned]
            kept = [v for v in drive_step.values if v.key in (*creeping(config), *BODY)]
            kept = [v for v in kept if v.key not in also]
            if BODY[0] in also:
                balance_in = 2 * drive_step.value(BODY[0]).uncertainty
            told = [drive_step.value(k) for k in creeping(config) if k in also]
            if told:
                creep_factor = max(math.exp(2 * v.uncertainty / v.after) for v in told)
        overrides.update({k: v for k, v in pinned.items() if k not in BODY})
        config = with_values(config, pinned)
    drive_step.values += kept
    say_balance(drive_step)
    steps += [push_step, drive_step]
    if spin_step is not None:
        steps.append(spin_step)

    if sweeps:
        if field is None:
            step = Step("Distance sweeps: the distance sensors", runs=[r.file for r, _ in sweeps])
            step.skipped = "no field config: give the field the sweeps ran on (--field FIELD.yaml)"
            steps.append(step)
        else:
            say("distance sweeps")
            found, step = fit_distance(config, field, sweeps, swept=swept)
            steps.append(step)
            overrides.update(found)
            config = with_overrides(with_sensor_values(config, step), found)

    model = drive_model(config, runs)
    changed = {
        k: v
        for k, v in overrides.items()
        if k not in original.overrides or original.overrides[k] != v
    }
    return Calibration(
        robot=config.name or session.robot or "robot",
        session=session.folder,
        steps=steps,
        config=config,
        overrides=changed,
        diameters=diameters,
        tracking=tracking,
        imu_scales=scales,
        held_out=held,
        drive=model,
    )


def _sweep_tests(session: Session) -> list[str]:
    return sorted({r.test for r in session.runs if r.test.startswith("sweep")})
