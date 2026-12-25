"""Fitting model parameters to a robot log.

The fit replays the log (replay.py) and compares what the simulated robot
measures with what the real one measured:

  motor velocity   every drive motor (rpm)
  motor current    every drive motor (A)
  tracking wheels  rotation sensor speed (deg/s)
  heading rate     IMU rotation rate (deg/s)

Rates come from 30 ms differences, so absolute drift (which open-loop replays
can't avoid) doesn't dominate. Each residual is divided by a typical error
size, and each of the four groups gets equal total weight however many
sensors it has.

Levenberg-Marquardt minimizes the sum of squares over the logarithms of the
parameters (so they stay positive and steps are relative), with a
finite-difference Jacobian: one replay per parameter, in parallel when
``workers`` > 1. The parameter uncertainty comes from the Jacobian at the
solution. How old each device's readings were when the code read them isn't
known either, and a robot that's harder to turn looks much like one whose IMU
is read later: each step allows for the ages it would change (``_Ages``), and
they're judged again after it.

A fit may work out the robot's body too (``BODY``): where it balances, and how
hard it is to turn, which a ruler and a scale can't tell well. And it may be
told what it takes for granted, and how far off that may be (``doubts``): what
each does to the values counts in their uncertainty.

Some parameters are read directly off the log instead: the battery's internal
resistance is the slope of its voltage against its current.
"""

from __future__ import annotations

import math
import os
from collections.abc import Callable, Collection, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from vexsim.calibration.log import BLOCK_ROWS, RobotLog, standard_errors
from vexsim.calibration.replay import AGES_MS, LEADS_MS, at_age, commands_logged, simulate
from vexsim.config.robot import RobotConfig
from vexsim.physics.params import (
    PARAM_GROUPS,
    check_overrides,
    choice_fields,
    resolve_params,
    scalar_fields,
)
from vexsim.v5 import CARTRIDGE_FREE_RPM
from vexsim.workers import clean_start, process_pool

RATE_SAMPLES = 3  # rates from differences over 3 samples (30 ms)
STEP = 0.02  # finite-difference step in log-parameter space (2%)
# A step is the last if it takes off less than this share of what's left between the log and its
# replay, or moves no value by more than this much of its uncertainty
LAST_GAIN, SETTLED = 1e-3, 0.1
WHEEL_PARAMS = {
    "omni": ("longitudinal_mu", "lateral_mu", "rolling_resistance"),
    "traction": ("mu", "rolling_resistance"),
    "mecanum": ("grip_mu", "roller_mu", "rolling_resistance"),
}
# The numbers of a robot's body that a fit can work out: where it balances (in: how far ahead of
# its middle, how far to its left, how high), and its yaw inertia. They're its config's, not
# overrides. The first two can be 0 or less, so they're fitted as they are, not as logarithms.
BODY = ("body.cg_in[0]", "body.cg_in[1]", "body.cg_in[2]", "body.inertia_kgm2")
SIGNED = BODY[:2]
MASS = "body.mass_kg"  # which a scale tells, and no fit works out
STEP_IN = 0.05  # and their finite-difference step
# How far from what its config says a fit looks for them: inches, and for the other two a factor
BODY_IN, BODY_FACTOR = 2.0, 2.0
UNSURE = 0.5  # of itself: a value a log tells no nearer than this, it hardly tells
GROUPS = ("motor velocity", "motor current", "tracking wheels", "heading rate")
UNITS = {
    "motor velocity": "rpm",
    "motor current": "A",
    "tracking wheels": "deg/s",
    "heading rate": "deg/s",
}


def default_parameters(config: RobotConfig) -> list[str]:
    """The wheel parameters for every wheel type on the robot."""
    types = sorted({w.type for w in config.drivetrain.wheels})
    return [f"wheel.{t}.{name}" for t in types for name in WHEEL_PARAMS[t]]


def current_value(config: RobotConfig, key: str) -> float:
    """A parameter's value for this robot: its override if it has one, else the default; or one
    of its body's numbers (``BODY``, ``MASS``)."""
    body = config.body
    if key in BODY:
        return float((*body.cg_in, body.yaw_inertia_kgm2())[BODY.index(key)])
    if key == MASS:
        return body.mass_kg
    return resolve_params(config.overrides).value(key)


def with_values(config: RobotConfig, values: Mapping[str, float]) -> RobotConfig:
    """The robot with these values: its body's numbers, and the rest as overrides."""
    cg = tuple(values.get(k, v) for k, v in zip(BODY[:3], config.body.cg_in, strict=True))
    changed: dict[str, Any] = {"cg_in": cg}
    changed |= {k.split(".")[1]: values[k] for k in (BODY[3], MASS) if k in values}
    return config.model_copy(
        update={
            "body": config.body.model_copy(update=changed),
            "overrides": {
                **config.overrides,
                **{k: v for k, v in values.items() if not k.startswith("body.")},
            },
        }
    )


def fittable_parameters(config: RobotConfig | None = None) -> list[str]:
    """Every parameter a fit can adjust: each physics group's numbers (not the sensors'); for a
    robot, those of the groups a replay of its log uses (``replayed_groups``)."""
    groups = PARAM_GROUPS if config is None else replayed_groups(config)
    return [
        f"{group}.{name}"
        for group in groups
        if not group.startswith("sensor.")
        for name in scalar_fields(group)
    ]


def replayed_groups(config: RobotConfig) -> list[str]:
    """The parameter groups a replay of the robot's log uses: its motors' (motor and thermal
    for the 11W motor, motor_5_5w and thermal_5_5w for the 5.5W one), its wheels', the
    chassis's and the battery's. Not the field's: a replay has no walls. A parameter of another
    group changes nothing a fit compares."""
    sets = [*config.drivetrain.gearing.values(), *config.mechanisms.values()]
    cartridges = {s.motor_cartridge(port) for s in sets for port in s.motors}
    used = {"chassis", "battery", *(f"wheel.{w.type}" for w in config.drivetrain.wheels)}
    if cartridges - {"5.5w"}:
        used |= {"motor", "thermal"}
    if "5.5w" in cartridges:
        used |= {"motor_5_5w", "thermal_5_5w"}
    return [group for group in PARAM_GROUPS if group in used]


def fits_from(value: float) -> bool:
    """Whether a fit can start from a parameter's value: it scales it (in log space), so not
    from 0 or from no limit at all."""
    return math.isfinite(value) and value > 0


def makes_a_robot(overrides: Mapping[str, Any]) -> bool:
    """Whether a robot config's overrides make a robot (``check_overrides`` finds no error)."""
    return not any(severity == "error" for severity, _, _ in check_overrides(overrides))


def search_range(
    valid: Callable[[np.ndarray], bool],
    start: np.ndarray,
    now: np.ndarray | None = None,
    factor: float = 20.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Where a fit looks for each parameter, in log space: from ``factor`` times smaller than
    its ``start`` to ``factor`` times larger, but only as far as it stays ``valid``, the others
    as they are ``now`` (as they start, unless given): a fraction up to 1, a current limit up to
    the stall current, a wall's restitution up to 1..."""
    now = start if now is None else now
    lower, upper = start - math.log(factor), start + math.log(factor)
    for i in range(len(start)):
        for bound in (lower, upper):
            probe = now.copy()
            probe[i] = bound[i]
            if valid(probe):
                continue
            inside, outside = now[i], bound[i]  # (valid, and not: halved till they meet)
            for _ in range(40):
                probe[i] = (inside + outside) / 2
                if valid(probe):
                    inside = probe[i]
                else:
                    outside = probe[i]
            bound[i] = inside
    return lower, upper


def check_parameters(names: Sequence[str]) -> None:
    """Raises ValueError for a name a fit can't adjust: a sensor's, a setting that's a word, or
    one that isn't a parameter at all (a typo)."""
    for name in names:
        group, _, field = name.rpartition(".")
        if group.startswith("sensor."):
            raise ValueError(f"can't fit {name}: only physics parameters can be fitted")
        if group not in PARAM_GROUPS:
            groups = ", ".join(g for g in PARAM_GROUPS if not g.startswith("sensor."))
            raise ValueError(f"can't fit {name}: unknown parameter group (known: {groups})")
        if field in choice_fields(group):
            raise ValueError(f"can't fit {name}: it's a setting, one of a few words")
        if field not in scalar_fields(group):
            known = ", ".join(scalar_fields(group))
            raise ValueError(f"can't fit {name}: unknown {group} parameter; known: {known}")


# --- residuals ---------------------------------------------------------------------------


@dataclass
class Channel:
    group: str
    name: str  # log column
    scale: float  # typical error size, in the group's units
    rate: bool  # compare rates (per second) instead of values
    factor: float = 1.0  # unit conversion of the logged value


def rated_rpm(config: RobotConfig) -> dict[int, float]:
    """Each drive motor's rated speed (rpm), by its (raw) port: its cartridge's, or a 5.5W
    motor's 200 among faster ones."""
    return {
        abs(p): CARTRIDGE_FREE_RPM[g.motor_cartridge(p)]
        for g in config.drivetrain.gearing.values()
        for p in g.motors
    }


def channels(
    config: RobotConfig, log: RobotLog, motors: Collection[int] | None = None
) -> list[Channel]:
    """What a log and its replay are compared by: the drive motors' speeds and currents
    (``motors``: only these ports'), the tracking wheels, the IMU's heading."""
    out = []
    rpm = rated_rpm(config)
    for port in log.ports("m"):
        if motors is not None and port not in motors:
            continue
        if port in rpm and f"m{port}_rpm" in log:
            out.append(Channel("motor velocity", f"m{port}_rpm", 0.01 * rpm[port], False))
            out.append(Channel("motor current", f"m{port}_ma", 0.1, False, 1e-3))
    for port in log.ports("r"):
        out.append(Channel("tracking wheels", f"r{port}_cdeg", 20.0, True, 0.01))
    for port in log.ports("imu"):
        out.append(Channel("heading rate", f"imu{port}_deg", 5.0, True))
    return out


def signal_of(log: RobotLog, ch: Channel) -> np.ndarray:
    values = log[ch.name] * ch.factor
    if not ch.rate:
        return values
    dt = (log.time_ms[RATE_SAMPLES:] - log.time_ms[:-RATE_SAMPLES]) / 1000.0
    return (values[RATE_SAMPLES:] - values[:-RATE_SAMPLES]) / dt


def residuals(real: RobotLog, sim: RobotLog, chans: Sequence[Channel]) -> np.ndarray:
    counts = {g: sum(c.group == g for c in chans) for g in GROUPS}
    parts = []
    for ch in chans:
        if ch.name not in sim:
            continue
        diff = signal_of(sim, ch) - signal_of(real, ch)
        diff = np.where(np.isfinite(diff), diff, 0.0)
        weight = 1.0 / (ch.scale * math.sqrt(counts[ch.group] * len(diff)))
        parts.append(diff * weight)
    return np.concatenate(parts) if parts else np.zeros(0)


def residual_blocks(real: RobotLog, sim: RobotLog, chans: Sequence[Channel]) -> np.ndarray:
    """Which half second of the log each of ``residuals`` is from (every channel's together:
    what the model gets wrong there shows in all of them)."""
    rows = [len(signal_of(real, c)) for c in chans if c.name in sim]
    return np.concatenate([np.arange(n) // BLOCK_ROWS for n in rows]) if rows else np.zeros(0, int)


def rms_by_group(real: RobotLog, sim: RobotLog, chans: Sequence[Channel]) -> dict[str, float]:
    """RMS difference per group, in the group's units."""
    out = {}
    for group in GROUPS:
        diffs = [
            signal_of(sim, c) - signal_of(real, c)
            for c in chans
            if c.group == group and c.name in sim
        ]
        if diffs:
            d = np.concatenate(diffs)
            d = d[np.isfinite(d)]
            out[group] = float(np.sqrt(np.mean(d**2))) if len(d) else math.nan
    return out


def best_age(log: RobotLog, states: RobotLog, chans: Sequence[Channel]) -> dict[str, int]:
    """Fit one age per device. A motor's current edges also date its speed samples."""
    groups = {}
    for ch in chans:
        groups.setdefault(ch.name.split("_")[0], []).append(ch)
    costs = {name: [] for name in groups}
    for age in AGES_MS:
        replayed = at_age(states, log, age)
        for name, channels_for_port in groups.items():
            current = [c for c in channels_for_port if c.group == "motor current"]
            r = residuals(log, replayed, current or channels_for_port)
            costs[name].append(float(r @ r))
    return {name: AGES_MS[int(np.argmin(cost))] for name, cost in costs.items()}


class _Ages:
    """What the residuals change by with each device's age (each has one of its own in each log):
    with that taken out of them, what's left is what no age explains."""

    def __init__(self, logs, states, ages, chans):
        rows, slopes, first = [], [], 0
        for log, st, age, ch in zip(logs, states, ages, chans, strict=True):
            devices = {name: first + k for k, name in enumerate(age)}
            first += len(age)
            rows += [
                np.full(len(signal_of(log, c)), devices[c.name.split("_")[0]])
                for c in ch
                if c.name in st
            ]
            later, sooner = (
                residuals(log, at_age(st, log, {n: max(a + by, 0) for n, a in age.items()}), ch)
                for by in (1, -1)
            )
            slopes.append((later - sooner) / 2)
        self.device = np.concatenate(rows) if rows else np.zeros(0, int)
        self.slope = np.concatenate(slopes) if slopes else np.zeros(0)
        self.size = np.maximum(np.bincount(self.device, self.slope**2, minlength=first), 1e-300)

    def without(self, values: np.ndarray) -> np.ndarray:
        """Residuals, or what they change by with something, less what the ages could make up."""
        told = np.bincount(self.device, self.slope * values, minlength=len(self.size))
        return values - self.slope * (told / self.size)[self.device]


def _median_age(ages: dict[str, int]) -> int:
    return int(round(float(np.median(list(ages.values()))))) if ages else 0


def _show_ages(ages: Sequence[dict[str, int]]) -> str:
    return "/".join(str(_median_age(a)) for a in ages)


def timing(
    config: RobotConfig,
    log: RobotLog,
    overrides: dict[str, float],
    chans: Sequence[Channel],
    lifted: bool = False,
) -> tuple[int, dict[str, int], RobotLog]:
    """(lead, age, states): when measured voltages stand in for commands, also how much
    earlier they were applied (one replay per candidate lead)."""
    leads = [0] if commands_logged(log) else list(LEADS_MS)
    best = None
    for lead in leads:
        states = simulate(config, log, overrides, lead, lifted=lifted, distance=False)
        age = best_age(log, states, chans)
        r = residuals(log, at_age(states, log, age), chans)
        cost = float(r @ r)
        if best is None or cost < best[0]:
            best = (cost, lead, age, states)
    return best[1], best[2], best[3]


# --- direct estimates ------------------------------------------------------------------------


def battery_resistance(log: RobotLog | Sequence[RobotLog]) -> float | None:
    """Internal resistance (ohm) from the slope of voltage against current, if the log (or
    the logs, together) has enough current variation to tell (at least 2 A spread)."""
    logs = [log] if isinstance(log, RobotLog) else list(log)
    logs = [g for g in logs if "battery_mv" in g and "battery_ma" in g]
    if not logs:
        return None
    v = np.concatenate([g["battery_mv"] for g in logs]) / 1000.0
    i = np.concatenate([g["battery_ma"] for g in logs]) / 1000.0
    ok = np.isfinite(v) & np.isfinite(i)
    if ok.sum() < 20 or np.ptp(i[ok]) < 2.0:
        return None
    slope = np.polyfit(i[ok], v[ok], 1)[0]
    return float(-slope) if slope < 0 else None


# --- the fit ------------------------------------------------------------------------------


@dataclass
class FitResult:
    parameters: list[str]
    before: dict[str, float]
    after: dict[str, float]
    # one standard deviation, as a fraction of the value (of SIGNED ones, in inches)
    uncertainty: dict[str, float]
    rms_before: dict[str, float]
    rms_after: dict[str, float]
    iterations: int
    replays: int
    age_ms: int  # how old the log's readings were when the code read them
    lead_ms: int  # measured voltages applied this much before their rows
    direct: dict[str, float] = field(default_factory=dict)  # read off the log
    sim_before: RobotLog | None = None  # the (first) log's replay, before and after
    sim_after: RobotLog | None = None
    sims_after: list[RobotLog] = field(default_factory=list)  # each log's, fitted (fit_logs)
    cost: float = math.nan  # what's left between the logs and their replays: less is better

    @property
    def overrides(self) -> dict[str, float]:
        """Every fitted value, ready for a robot config's ``overrides`` (or, with its body's
        numbers, for ``with_values``)."""
        return {**self.after, **self.direct}

    @property
    def told(self) -> dict[str, float]:
        """Those of ``overrides`` that the log tells: not the ones it hardly does (``UNSURE``)."""
        spread = self.uncertainty
        return {k: v for k, v in self.overrides.items() if spread.get(k, 0.0) < UNSURE}


def _simulate_job(args: tuple[RobotConfig, RobotLog, dict[str, float], int, bool]) -> RobotLog:
    config, log, overrides, lead, lifted = args
    return simulate(config, log, overrides, lead, lifted=lifted, distance=False)


def fit(
    config: RobotConfig,
    log: RobotLog,
    parameters: Sequence[str] | None = None,
    *,
    max_iterations: int = 12,
    workers: int = 1,
    progress: Callable[[str], None] | None = None,
    lifted: bool = False,
) -> FitResult:
    """Fit ``parameters`` (dotted override keys; default: the wheel parameters) to the log;
    ``lifted``: the robot was off the ground (on its side) for it."""
    return fit_logs(
        config,
        [log],
        parameters,
        max_iterations=max_iterations,
        workers=workers,
        progress=progress,
        lifted=[lifted],
    )


def fit_logs(
    config: RobotConfig,
    logs: Sequence[RobotLog],
    parameters: Sequence[str] | None = None,
    *,
    max_iterations: int = 12,
    workers: int = 1,
    progress: Callable[[str], None] | None = None,
    lifted: Sequence[bool] | None = None,
    motors: Collection[int] | None = None,
    body: Sequence[str] = (),
    doubts: Mapping[str, float] | None = None,
) -> FitResult:
    """``fit`` to several logs at once, each weighing the same (``lifted``: which of them had
    the robot off the ground). Each log gets its own replay and its own timing. ``motors``:
    the drive motors (ports) whose readings are compared, if not all of them. ``body``: which of
    its body's numbers (``BODY``) to fit too. ``doubts``: values the fit takes as they are, and
    the factor each may be off by."""
    logs = list(logs)
    up = list(lifted) if lifted is not None else [False] * len(logs)
    names = list(default_parameters(config) if parameters is None else parameters)
    check_parameters(names)
    say = progress or (lambda text: None)
    chans = [channels(config, log, motors) for log in logs]
    if not any(chans):
        raise ValueError("the log has no drive motor, rotation sensor or IMU readings to compare")
    direct = {}
    resistance = battery_resistance(logs)
    if resistance is not None:
        direct["battery.internal_resistance_ohm"] = round(resistance, 4)
    base = {**config.overrides, **direct}
    config = config.model_copy(update={"overrides": base})
    for name in names:
        if not fits_from(current_value(config, name)):
            raise ValueError(
                f"can't fit {name}: a fit scales its value, which is "
                f"{current_value(config, name):g} now (give it one in the robot's overrides)"
            )
    names += body
    steps = np.array([STEP_IN if n in SIGNED else STEP for n in names])
    start = np.array(
        [v if n in SIGNED else math.log(v) for n in names for v in [current_value(config, n)]]
    )
    near = np.array(
        [
            BODY_IN if n in SIGNED else math.log(BODY_FACTOR) if n in BODY else math.inf
            for n in names
        ]
    )

    def values(theta: np.ndarray) -> dict[str, float]:
        return {
            n: v if n in SIGNED else math.exp(v) for n, v in zip(names, theta.tolist(), strict=True)
        }

    def valid(theta: np.ndarray) -> bool:
        """Whether the values make a robot: a fraction no more than 1, a current limit no more
        than the stall current... A step that leaves them isn't taken."""
        if np.any(np.abs(theta - start) > near + 1e-9):
            return False
        return makes_a_robot(with_values(config, values(theta)).overrides)

    # a fit may run beside threads (a simulation's, the app's): forking those can deadlock
    pool = process_pool(workers, clean_start()) if workers > 1 and names else None
    count = 0
    ages = [{} for _ in logs]
    leads = [0] * len(logs)

    def states_at(thetas: list[np.ndarray], *but: dict[str, float]) -> list[list[RobotLog]]:
        """Each theta's replay of every log (``but``: with these values, each)."""
        nonlocal count
        made = [values(t) for t in thetas]
        jobs = [
            (with_values(config, {**v, **b}), log, {}, lead, lift)
            for v, b in zip(made, but or [{}] * len(made), strict=True)
            for log, lead, lift in zip(logs, leads, up, strict=True)
        ]
        count += len(jobs)
        done = (
            [_simulate_job(j) for j in jobs]
            if pool is None
            else list(pool.map(_simulate_job, jobs))
        )
        n = len(logs)
        return [done[k * n : (k + 1) * n] for k in range(len(thetas))]

    def resid(states: list[RobotLog], ages: list[dict[str, int]]) -> np.ndarray:
        return np.concatenate(
            [
                residuals(log, at_age(st, log, age), ch)
                for log, st, age, ch in zip(logs, states, ages, chans, strict=True)
            ]
        )

    def judged(states: list[RobotLog]) -> list[dict[str, int]]:
        return [best_age(log, st, ch) for log, st, ch in zip(logs, states, chans, strict=True)]

    try:
        theta = start.copy()
        states = []
        for k, log in enumerate(logs):
            leads[k], ages[k], replayed = timing(config, log, {}, chans[k], up[k])
            states.append(replayed)
            count += 1 if commands_logged(log) else len(LEADS_MS)
        if all(commands_logged(log) for log in logs):
            say(f"timing: median reading age {_show_ages(ages)} ms")
        else:
            say(
                f"timing: median age {_show_ages(ages)} ms, replaying measured "
                f"voltages {'/'.join(map(str, leads))} ms early"
            )
        states_before = states
        r = resid(states, ages)
        cost = float(r @ r)
        say(f"start: cost {cost:.4g}")
        blocks = [
            residual_blocks(log, st, ch) for log, st, ch in zip(logs, states, chans, strict=True)
        ]
        many = 1 + max((int(b.max(initial=0)) for b in blocks), default=0)
        stretch = np.concatenate([k * many + b for k, b in enumerate(blocks)])
        damping, iterations = 1e-2, 0
        jac = np.zeros((len(r), len(names)))

        def spreads(left: np.ndarray) -> np.ndarray:
            """Each one's spread from the Jacobian, of those the logs moved at all: one they didn't
            (a traction wheel's on an omni drive) is unknown, and leaves the others' known."""
            out = np.full(len(names), math.inf)
            told = np.any(jac, axis=0)
            if told.any():
                try:
                    out[told] = standard_errors(jac[:, told], left, stretch)
                except np.linalg.LinAlgError:
                    pass
            return out

        freed = _Ages(logs, states, ages, chans)
        for iterations in range(1, max_iterations + 1):
            if not names:
                break
            # each parameter's probe a step up, or down where up isn't valid (at its limit)
            unit = np.eye(len(names))
            tried = [
                next((s for s in (step, -step) if valid(theta + s * u)), 0.0)
                for step, u in zip(steps, unit, strict=True)
            ]
            moved = [i for i, s in enumerate(tried) if s]
            freed = _Ages(logs, states, ages, chans)
            jac[:] = 0.0  # (one that can't move either way tells nothing)
            probes = states_at([theta + tried[i] * unit[i] for i in moved])
            for i, probe in zip(moved, probes, strict=True):
                jac[:, i] = freed.without((resid(probe, ages) - r) / tried[i])
            left = freed.without(r)
            enough = np.maximum(1e-4, SETTLED * spreads(left))
            jtj, jtr = jac.T @ jac, jac.T @ left
            lower, upper = search_range(valid, start, theta)
            improved = False
            for _ in range(8):
                a = jtj + damping * np.diag(np.maximum(np.diag(jtj), 1e-12))
                candidate = np.clip(theta - np.linalg.solve(a, jtr), lower, upper)
                if not valid(candidate):  # (two that limit each other, past each other)
                    damping *= 4
                    continue
                trial_states = states_at([candidate])[0]
                trial_ages = judged(trial_states)
                trial_r = resid(trial_states, trial_ages)
                trial_cost = float(trial_r @ trial_r)
                if trial_cost < cost:
                    step = np.abs(candidate - theta)
                    gain = (cost - trial_cost) / cost
                    theta, states, ages, r, cost = (
                        candidate,
                        trial_states,
                        trial_ages,
                        trial_r,
                        trial_cost,
                    )
                    damping, improved = max(damping / 3, 1e-6), True
                    break
                damping *= 4
            shown = ", ".join(f"{n.rsplit('.', 1)[1]} {v:.4g}" for n, v in values(theta).items())
            say(f"iteration {iterations}: cost {cost:.4g} ({shown})")
            if not improved or gain < LAST_GAIN or np.all(step < enough):
                break
        spread = np.zeros(0)
        if names:
            say(f"timing: median reading age {_show_ages(ages)} ms")
            left = freed.without(r)
            spread = spreads(left)
            # It stopped where a step takes off less than LAST_GAIN of what's left, and a replay is
            # no smoother than that itself. A value may be anywhere that costs so little: far, for
            # two that make up for each other, as two kinds of wheel's rolling resistance do
            known = np.isfinite(spread)
            curved = np.linalg.inv(jac[:, known].T @ jac[:, known])
            spread[known] = np.hypot(
                spread[known], np.sqrt(LAST_GAIN * float(left @ left) * np.diag(curved))
            )
        # What the residuals would be with what's taken for granted as far off as it may be: and
        # how far each value would have gone to make up for it
        doubted = [{k: by * current_value(config, k)} for k, by in (doubts or {}).items() if names]
        for other in states_at([theta] * len(doubted), *doubted):
            known = np.isfinite(spread)
            slope, swayed = jac[:, known], freed.without(resid(other, ages) - r)
            gone = np.linalg.solve(slope.T @ slope, slope.T @ swayed)
            spread[known] = np.hypot(spread[known], gone)
        sims = [at_age(st, log, age) for st, log, age in zip(states, logs, ages, strict=True)]
        sims_before = [
            at_age(st, log, age) for st, log, age in zip(states_before, logs, ages, strict=True)
        ]
    finally:
        if pool is not None:
            pool.shutdown()

    after = {n: float(f"{v:.4g}") for n, v in values(theta).items()}
    if not makes_a_robot(with_values(config, after).overrides):  # (rounded past a limit)
        after = values(theta)
    return FitResult(
        parameters=names,
        before=values(start),
        after=after,
        uncertainty=dict(zip(names, spread.tolist(), strict=True)),
        rms_before=rms_over(logs, sims_before, chans),
        rms_after=rms_over(logs, sims, chans),
        iterations=iterations,
        replays=count,
        age_ms=_median_age(ages[0]),
        lead_ms=leads[0],
        direct=direct,
        sim_before=sims_before[0],
        sim_after=sims[0],
        sims_after=sims,
        cost=cost,
    )


def rms_over(
    logs: Sequence[RobotLog], sims: Sequence[RobotLog], chans: Sequence[Sequence[Channel]]
) -> dict[str, float]:
    """``rms_by_group`` over several logs together."""
    total: dict[str, list[float]] = {}
    for log, sim, ch in zip(logs, sims, chans, strict=True):
        for group in GROUPS:
            diffs = [
                signal_of(sim, c) - signal_of(log, c)
                for c in ch
                if c.group == group and c.name in sim
            ]
            if diffs:
                d = np.concatenate(diffs)
                d = d[np.isfinite(d)]
                acc = total.setdefault(group, [0.0, 0.0])
                acc[0] += float(np.sum(d**2))
                acc[1] += len(d)
    return {g: math.sqrt(s / n) if n else math.nan for g, (s, n) in total.items()}


def compare(
    config: RobotConfig,
    log: RobotLog,
    overrides: dict[str, float] | None = None,
    lifted: bool = False,
) -> tuple[dict[str, float], RobotLog]:
    """Replay a log without fitting: RMS differences per group, and the simulated log."""
    chans = channels(config, log)
    _, age, states = timing(config, log, overrides or {}, chans, lifted)
    sim = at_age(states, log, age)
    return rms_by_group(log, sim, chans), sim


def worker_count(requested: int | None) -> int:
    return requested if requested and requested > 0 else min(8, os.cpu_count() or 1)
