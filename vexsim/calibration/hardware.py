"""Supplementary T1–T10 identification from enabled calibration session logs.

Never substitute the robot being fitted for an observation. A partial session
returns only the properties its logs can identify. The original YAML is left alone unless
``--apply`` asks for it, and then only what was found is written.
"""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from vexsim.bridge import cpu
from vexsim.calibration import cartridges
from vexsim.calibration import session_fit as sf
from vexsim.calibration.fit import battery_resistance
from vexsim.calibration.report import Write, apply_changes, why_not
from vexsim.physics.params import resolve_params

THERMAL = (
    "winding_heat_capacity_j_per_k",
    "housing_heat_capacity_j_per_k",
    "winding_to_housing_k_per_w",
    "housing_to_ambient_k_per_w",
)
BAND_C = 5.0  # a motor's temperature sensor reads in steps this wide: the lower edge of each
ROOM_SD_C = 1.0  # how well a room's temperature is known, read off a thermometer
CROSSING_SD_C = 0.3  # and the housing's as its reading steps up, at best
HEAT_KNOWN = 0.1  # the factor is told if it's known to this fraction of it
# How close each of the motors' and the battery's is known at best, as a share of it (and the
# latency in ms: the log has a row every 2). Within half of it of the config's is the same, and
# isn't written
MOTOR_TOLERANCE = {
    "battery.internal_resistance_ohm": 0.05,
    "motor_5_5w.natural_stall_current_a": 0.03,
    "motor_5_5w.natural_free_rpm": 0.01,
}
LATENCY_MS = 2.0
SENSOR_TOLERANCE = {  # how close each is known, at best: nearer the config's is the same
    **dict.fromkeys(("scale_error", "scale_error_cw", "scale_error_ccw"), 0.0005),
    "scale": 0.003,
    "latency_ms": 5.0,
    "offset_in": 0.05,
}
STAMP = "# Hardware tests from session "  # the comment --apply leaves (one, the latest)


def stops(logs) -> tuple[dict, str]:
    """Classify 0 V against three brake() references on this same robot: what it found, and if
    it can't tell, why.

    The features are runout, rest position and displacement under the push.
    A hold at rest is distinguishable from a short only with the push.
    """
    traces = defaultdict(list)
    for log in logs:
        mode = log.info.get("stop_mode", log.info.get("mode"))
        action = log.info.get("action")
        marks = {name: at for at, name in log.marks}
        if not {"stop", "push"} <= marks.keys():
            continue
        roll = (log.time_ms >= marks["stop"]) & (log.time_ms < marks["push"])
        push = log.time_ms >= marks["push"]
        if not roll.any() or not push.any():
            continue
        for port in log.ports("m"):
            angles = log[f"m{port}_deg"]
            x = np.abs(angles[roll] - angles[roll][0])
            movement = abs(angles[push] - angles[roll][-1])
            if np.all(np.isfinite(x)) and np.all(np.isfinite(movement)):
                traces[action, mode].append([max(x), x[-1], max(movement)])
    modes = ("coast", "brake", "hold")
    missing = [
        f"{m} with {'0 V' if a == 'zero' else 'brake()'}"
        for m in modes
        for a in ("zero", "brake")
        if not traces[a, m]
    ]
    if missing:
        return {}, f"no whole run of {', '.join(missing)}" if len(missing) < 6 else ""
    ref = np.array([np.median(traces["brake", m], axis=0) for m in modes])
    observed = np.array([np.median(traces["zero", m], axis=0) for m in modes])
    if ref[0, 0] <= ref[1, 0]:
        return {}, "it rolled no further coasting than braking"
    if ref[1, 2] <= 2 * ref[2, 2]:
        return {}, "it was as hard to push braking as holding: push it when the controller says so"
    scale = np.maximum(np.ptp(ref, axis=0), 1)
    candidates = {
        "brake_mode": [0, 1, 2],
        "no_hold": [0, 1, 1],
        "short": [1, 1, 1],
        "coast": [0, 0, 0],
    }
    scores = sorted(
        (float(np.linalg.norm((observed - ref[order]) / scale)), rule)
        for rule, order in candidates.items()
    )
    if scores[0][0] >= 0.8 * scores[1][0]:
        return {}, f"0 V stops it as much like {scores[0][1]} as like {scores[1][1]}"
    return {
        "motor.zero_voltage": scores[0][1],
        "motor.hold_target": "rest" if ref[2, 1] > 0.5 * ref[1, 1] else "command",
    }, ""


def rail(logs):
    """Use a separate intercept at each state of charge, never pool the two OCVs."""
    fits = {}
    for high in (True, False):
        data = [
            g
            for g in logs
            if "soc" in g.info
            and (float(g.info["soc"]) >= 0.95 if high else float(g.info["soc"]) <= 0.60)
        ]
        if not (
            {"free_spin", "launch"} <= {g.info["test"] for g in data}
            or {"free_spin", "straight"} <= {g.info["test"] for g in data}
        ):
            return {}
        r = battery_resistance(data)
        if r is None:
            return {}
        fits["high" if high else "low"] = r
    return {"battery.internal_resistance_ohm": float(np.mean(list(fits.values())))}


@dataclass
class _Warming:
    """One heat log: the power that went into the motor, and when each new reading came."""

    band: float  # the first reading: it started somewhere in its step
    dt: np.ndarray  # s, between the rows kept
    power: np.ndarray  # W, over each
    crossed: np.ndarray  # the rows where the reading stepped up
    edges: np.ndarray  # and what it stepped up to


def _warmings(logs, resistance: float) -> list[_Warming]:
    found = []
    for log in logs:
        if "port" not in log.info or len(log) < 3:
            continue
        port = int(log.info["port"])
        if f"m{port}_ma" not in log or f"m{port}_temp" not in log:
            continue
        current, temps, times = log[f"m{port}_ma"] * 0.001, log[f"m{port}_temp"], log.time_s
        use = np.isfinite(current) & np.isfinite(temps)
        current, temps, times = current[use], temps[use], times[use]
        steps = np.flatnonzero(np.diff(temps) > 0) + 1
        if len(steps) < 2:  # where it started takes one
            continue
        # Thin constant plateaus but keep each temperature or power edge.
        edges = np.flatnonzero(abs(np.diff(current)) > 0.05) + 1
        plateau = np.arange(0, len(times), max(1, len(times) // 1000))
        keep = np.unique(np.r_[0, steps, edges, plateau])
        power = current[keep[:-1]] ** 2 * resistance
        crossed = np.searchsorted(keep, steps)
        found.append(_Warming(float(temps[0]), np.diff(times[keep]), power, crossed, temps[steps]))
    return found


def heat(logs, spec, motor, room_c: float | None) -> tuple[dict, dict]:
    """One factor on the thermal model's four constants, from when each log's reading stepped up:
    the constants ({} if the logs don't tell the factor well enough), and what was found.

    Four independent constants are not identifiable from a housing trace alone. A reading says
    only which 5 °C step the motor is in, so where in its first step each log started is fitted
    with the factor. How fast a motor warms depends on the room as much as on the motor (5 °C is
    20% or more of the factor), so nothing is fitted without the room's temperature, measured.
    Integrate the two-node ODE against the measured current, using exact constant-power
    intervals rather than the simulator's millisecond Euler step.
    """
    runs = _warmings(logs, motor.reference_voltage_v / motor.natural_stall_current_a)
    if not runs:
        return {}, {}
    if room_c is None:
        return {}, {"note": "give the room's temperature as the motors warmed (--room-c)"}
    cw, ch, rw, rh = (getattr(spec, k) for k in THERMAL)
    a = np.array([[-1 / (cw * rw), 1 / (cw * rw)], [1 / (ch * rw), -(1 / rw + 1 / rh) / ch]])
    # (real, as two bodies that only exchange heat don't swing; NumPy 2.5 gives them as complex)
    roots, basis = (part.real for part in np.linalg.eig(a))
    inverse = np.linalg.inv(basis)
    # The housing's share of each mode: warmed by a steady watt, and from a start 1 °C warmer
    # (both nodes). A factor on all four stretches the times by its square.
    by_power = basis[1] * (inverse @ np.array([rw + rh, rh]))
    by_start = basis[1] * inverse.sum(axis=1)

    def misses(factor: float, room: float) -> tuple[np.ndarray, list[float]]:
        """How far each step up is from the model's housing (°C), and where each log started."""
        out, starts = [], []
        for run in runs:
            rise = np.zeros(len(run.dt) + 1)
            left = np.zeros(len(run.dt) + 1)
            since = np.r_[0.0, np.cumsum(run.dt)]
            for root, warm, start in zip(roots, by_power * factor, by_start, strict=True):
                decay = np.exp(run.dt * root / factor**2).tolist()
                state, mode = 0.0, [0.0]
                for keep, p in zip(decay, run.power.tolist(), strict=True):
                    state = keep * state + (1 - keep) * warm * p
                    mode.append(state)
                rise += mode
                left += start * np.exp(since * root / factor**2)
            rise, left = rise[run.crossed], left[run.crossed]
            above = run.edges - room - rise  # what's left to a start over the room's
            begin = room + float(left @ above) / float(left @ left)
            begin = min(max(begin, run.band), run.band + BAND_C)
            starts.append(begin)
            out.append(left * (begin - room) - above)
        return np.concatenate(out), starts

    def cost(factor: float, room: float) -> float:
        off, _ = misses(factor, room)
        return float(off @ off)

    def best(room: float) -> float:
        tries = np.geomspace(0.2, 3.0, 28)
        k = int(np.argmin([cost(f, room) for f in tries]))
        lo, hi = tries[max(k - 1, 0)], tries[min(k + 1, len(tries) - 1)]
        for _ in range(18):
            x, y = (2 * lo + hi) / 3, (lo + 2 * hi) / 3
            lo, hi = (lo, y) if cost(x, room) < cost(y, room) else (x, hi)
        return float((lo + hi) / 2)

    factor = best(room_c)
    off, starts = misses(factor, room_c)
    rms = float(np.sqrt(np.mean(off**2)))
    # How well it's known: from how sharply the misses grow beside it, and from the room's
    h = 0.02 * factor
    bend = (cost(factor + h, room_c) + cost(factor - h, room_c) - 2 * float(off @ off)) / h**2
    free = max(len(off) - 1 - len(runs), 1)
    spread = max(math.sqrt(float(off @ off) / free), CROSSING_SD_C)
    by_fit = spread / math.sqrt(max(bend / 2, 1e-12))
    by_room = abs(best(room_c + ROOM_SD_C) - best(room_c - ROOM_SD_C)) / 2
    sd = math.hypot(by_fit, by_room)
    about = {
        "factor": round(factor, 3),
        "sd": round(sd, 3),
        "room_c": room_c,
        "starts_c": [round(s, 1) for s in starts],
        "rms_c": round(rms, 2),
    }
    if not 0.21 < factor < 2.95 or rms > 1.4:
        about["note"] = "the logs don't fit the heat model: was the load fixed, and the room right?"
        return {}, about
    if sd > HEAT_KNOWN * factor:
        about["note"] = f"the factor is known only to {sd / factor:.0%}: log another start"
        return {}, about
    return {"thermal." + k: round(getattr(spec, k) * factor, 5) for k in THERMAL}, about


def read_age_ms(config) -> float:
    """How old a motor's reading is when the code gets it, midway between two of them (ms)."""
    from vexsim.devices.specs import sensor_spec

    params = resolve_params(config.overrides)
    motor = sensor_spec("motor", "default", params.sensor_overrides.get("motor"))
    return motor.latency_ms + motor.period_ms / 2


def latency(logs, read_age_ms):
    """Locate leading current edges after a zero-current dwell in a lifted step log."""
    delays = []
    for log in logs:
        t = log.time_ms
        if len(t) < 3 or np.median(np.diff(t)) > 2:
            continue
        for p in log.ports("m"):
            mv = abs(log[f"m{p}_cmd_mv"])
            amps = abs(log[f"m{p}_ma"])
            starts = np.flatnonzero((mv[:-1] < 1) & (mv[1:] >= 1000)) + 1
            for i in starts:
                # Calibrate the quiet baseline for each pulse.
                before = amps[(t < t[i]) & (t >= t[i] - 8)]
                if not len(before) or not np.isfinite(before).all() or np.max(before) > 150:
                    continue
                after = np.flatnonzero((t >= t[i]) & (t < t[i] + 100) & (amps > 250))
                if len(after):
                    delays.append(
                        t[after[0]] - t[i] - float(log.info.get("read_age_ms", read_age_ms))
                    )
    if len(delays) < 3 or np.percentile(delays, 75) - np.percentile(delays, 25) > 12:
        return {}
    return {"motor.command_latency_ms": max(0, round(float(np.median(delays))))}


def small_motor(config, logs):
    """Fit V = R I + ke ω on the small motor ports, including spin-up.

    The reference free current stays fixed. The electrical slope and intercept
    identify the natural stall current and no-load speed even in a coupled drive.
    """
    spec = resolve_params(config.overrides).motor_5_5w
    ports = [
        abs(p)
        for g in config.drivetrain.gearing.values()
        for p in g.motors
        if g.motor_cartridge(p) == "5.5w"
    ]
    rows = []
    for log in logs:
        for p in ports:
            if f"m{p}_rpm" not in log:
                continue
            speed, current, volts = (abs(log[f"m{p}_{name}"]) for name in ("rpm", "ma", "mv"))
            mask = (volts > 500) & (current > 100) & (speed > 2) & (speed < spec.natural_free_rpm)
            # Reject regenerating rows and the velocity-control portions.
            if f"m{p}_cmd_mv" in log:
                mask &= abs(log[f"m{p}_cmd_mv"]) > 500
            rows.extend(zip(current[mask] * 0.001, speed[mask], volts[mask] * 0.001, strict=True))
    if len(rows) < 12:
        return {}
    data = np.asarray(rows)
    for _ in range(3):
        coef, _, rank, _ = np.linalg.lstsq(data[:, :2], data[:, 2], rcond=None)
        if rank != 2 or min(coef) <= 0:
            return {}
        data = data[np.abs(data[:, :2] @ coef - data[:, 2]) < 0.1]
        if len(data) < 12 or np.ptp(data[:, 0]) < 0.25:
            return {}
    r, emf = coef
    return {
        "motor_5_5w.natural_stall_current_a": float(spec.reference_voltage_v / r),
        "motor_5_5w.natural_free_rpm": float(
            (spec.reference_voltage_v - r * spec.free_current_a) / emf
        ),
    }


def imu_scales(config, logs):
    """Each IMU's scale error, by the session fit's own rule (each way's only where the two
    differ), and what each way read cold and warm."""
    result, detail = {}, {}
    for sensor in config.sensors:
        if sensor.type != "imu":
            continue
        port = sensor.port
        scale, _ = sf.imu_scale([("", log) for log in logs], port)
        if scale is None:
            continue
        ways = [f"scale_error_{side}" for side in ("cw", "ccw")]
        within = sf.TOLERANCE_OF["scale_error"]
        if scale.split:
            known = {side: v for side, (v, sd) in scale.ways.items() if sd <= within}
            if known:
                result[port] = {f"scale_error_{side}": round(v, 6) for side, v in known.items()}
        elif scale.sd <= within:
            shared = round(scale.value, 6)
            own = [w for w in ways if getattr(sensor, w) is not None]  # (they had, and agree now)
            result[port] = {"scale_error": shared, **dict.fromkeys(own, shared)}
        for condition in dict.fromkeys(log.info.get("condition", "unspecified") for log in logs):
            these = [("", g) for g in logs if g.info.get("condition", "unspecified") == condition]
            one, _ = sf.imu_scale(these, port)
            for side, (value, _) in one.ways.items() if one else ():
                detail[f"{port}.{side}.{condition}"] = value
    return result, detail


def distance(config, field, sweeps, pushes=(), surveyed=False):
    """Use the same per-port fit and confidence limits as a full calibration session: what the
    sweeps pin down, and what they say isn't where it should be. The push checks the field's
    size, unless it was ``surveyed``."""
    result = defaultdict(dict)
    swept = sf.follow_sweeps(config, field, sweeps)
    sf.check_field(config, field, swept, pushes, surveyed=surveyed)
    for v in sf.beam_values(config, swept):
        if v.pinned:
            _, port, name = v.key.split(".")
            result[int(port)][name] = v.after
    step = sf.Step("T8")
    sf.say_where(step, swept)
    return dict(result), step.warnings


def processor(logs, profile, localization=None):
    """Compare the seven kernels and a named localization update from the same build."""
    if not profile or not profile.get("host_kernels_us"):
        return {}
    for log in reversed(logs):
        if log.info.get("cpu_source") != "v5":
            continue
        try:
            brain = {k: float(log.info["cpu_" + k]) for k in cpu.KEYS}
        except (KeyError, ValueError):
            continue
        if not all(x > 0 and math.isfinite(x) for x in brain.values()):
            continue
        k, lo, hi, ratios, _ = cpu.scale(profile["host_kernels_us"], brain)
        result = dict(factor=k, band=[lo, hi], ratios=ratios)
        for task in profile["tasks"]:
            if "mcl" in task["name"].lower() and task["mean_ms"] > 0:
                result["predicted_localization_us"] = k * task["mean_ms"] * 1000
                if (
                    localization is not None
                    and localization.info.get("localization_source") == "v5"
                ):
                    update = float(localization.info["localization_us"])
                    if update > 0 and math.isfinite(update):
                        result["localization_us"] = update
                        result["localization_ratio"] = update / (task["mean_ms"] * 1000)
                break
        return result
    return {}


def read_survey(tape, names, unused=()):
    """A taped survey as its file has it, checked: the field's size (in), how much each axis's
    three spans vary, and each spot's log, pose (in, in, degrees) and whether it's held out.
    ``names``: the session's enabled, finished tape logs. ``unused``: those left out of its fits,
    whose spots are left out too. Raises ValueError."""
    if not isinstance(tape, dict):
        raise ValueError("expected a tape survey mapping")
    size, spread = [], []
    for axis in ("x_in", "y_in"):
        spans = np.asarray(tape.get(axis), dtype=float)
        if spans.shape != (3,) or not np.all(np.isfinite(spans) & (spans > 0)):
            raise ValueError(f"give three positive spans for {axis}")
        size.append(float(np.median(spans)))
        spread.append(float(np.ptp(spans)))
    spots, seen = [], set()
    for spot in tape.get("spots") or []:
        name = spot.get("log") if isinstance(spot, dict) else None
        if not name:
            raise ValueError("each spot needs its log and its pose")
        if name in seen:
            raise ValueError(f"duplicate tape log {name}")
        seen.add(name)
        if name in unused:
            continue
        if name not in names:
            raise ValueError(f"no enabled, finished tape log named {name}")
        try:
            x, y, theta = map(float, spot["pose"])
        except (KeyError, TypeError, ValueError):
            raise ValueError(f"{name}: its pose isn't three numbers (x, y, heading)") from None
        if not (abs(x) < size[0] / 2 and abs(y) < size[1] / 2 and math.isfinite(theta)):
            raise ValueError(f"{name}: its pose is outside the field")
        spots.append((name, (x, y, theta), bool(spot.get("hold_out", False))))
    return size, spread, spots


def tape_fit(config, tape, logs, unused=()):
    """Separate beam bias from field dimensions using surveyed parked poses.

    One median per spot prevents longer recordings dominating the regression.
    Only unobstructed returns from the bare walls belong in these logs.
    """
    from vexsim.config import load_field
    from vexsim.devices.suite import SensorSuite
    from vexsim.physics.robot import Robot
    from vexsim.physics.world import World

    size, spread, spots = read_survey(tape, logs, unused)
    field = load_field({"size_in": size})
    robot = Robot(config)
    devices = SensorSuite(robot, World().rng, field=field, noise="ideal")
    train, hold = defaultdict(list), defaultdict(list)
    for name, (x, y, theta), held in spots:
        log = logs[name]
        robot.place((x * 0.0254, y * 0.0254, math.radians(theta)))
        group = hold if held else train
        for p, device in devices.devices.items():
            col = f"d{p}_mm"
            if device.kind != "distance" or col not in log:
                continue
            predicted = device.true_distance_mm()
            observed = log[col]
            good = observed[np.isfinite(observed) & (observed > 0) & (observed < 9999)]
            if predicted is not None and 20 <= predicted <= 2000 and len(good) >= 10:
                group[p].append((predicted, float(np.median(good))))
    found = {}
    for port, rows in train.items():
        x, y = np.asarray(rows).T
        if len(np.unique(x.round(1))) < 3 or np.ptp(x) < 250:
            continue
        gain, bias = np.polyfit(x, y, 1)
        residual = abs(y - (gain * x + bias))
        if not (0.5 < gain < 1.5 and abs(bias) <= 12 * 25.4 and max(residual) < 25.4):
            continue
        check = [abs(actual - gain * true - bias) for true, actual in hold[port]]
        found[port] = dict(
            scale=float(gain - 1),
            offset_in=float(bias / 25.4),
            spots=len(rows),
            max_residual_mm=float(max(residual)),
            holdout_max_mm=float(max(check)) if check else None,
        )
    missing = [s.port for s in config.sensors if s.type == "distance" and s.port not in found]
    return dict(size_in=size, span_spread_in=spread, sensors=found, missing_ports=missing)


def _with_sensors(config, found: dict[int, dict]):
    """The config with these sensors' fields (by port) as found."""
    sensors = tuple(
        s.model_copy(update=found[s.port]) if s.port in found else s for s in config.sensors
    )
    return config.model_copy(update={"sensors": sensors})


def identify(
    config, session, *, field=None, profile=None, localization=None, tape=None, room_c=None
):
    """Return a report and a validated candidate robot. Never modify the input. Raises
    SessionError where the session's device check failed, or it has none: its ports and
    directions are what every test here takes for granted. (Only T5 goes by how fast an 11 W
    motor ran, so that alone is left out where the brain counted by other cartridges.)"""
    from vexsim.config import load_robot

    sf.passed_device_check(session)
    grouped = defaultdict(list)
    runs = [(r, g) for r, g in session.logs() if r.ended == "finished"]
    survey, notes = {}, {}
    if tape is not None:
        unused = {r.file for r in session.runs if r.test == "tape" and not r.use}
        taped = {r.file: g for r, g in runs if r.test == "tape"}
        survey = tape_fit(config, tape, taped, unused)
        without = [s["log"] for s in tape.get("spots") or [] if s["log"] in unused]
        if without:
            notes["T10"] = f"without {', '.join(without)}: left out of the session's fits"
        if field is not None:
            field = field.model_copy(update={"size_in": tuple(survey["size_in"])})
    for run, g in runs:
        grouped[run.test].append(g)
    free = grouped["free_spin"]
    params = resolve_params(config.overrides)
    report = {"T5": {}}
    if free:
        cap, _ = sf.voltage_cap(config, free[-1])
        why = cartridges.why_not_log(config, free[-1])
        if why:
            notes["T5"] = f"the free spin can't tell it: {why}"
        elif cap is not None:
            report["T5"] = {"motor.voltage_cap": cap}
    report["T1"], unclear = stops(grouped["stops"])
    if unclear:
        notes["T1"] = unclear
    report["T2"] = rail(free + grouped["launch"] + grouped["straight"])
    report["T3"], heated = heat(grouped["heat"], params.thermal, params.motor, room_c)
    report["T4"] = latency(grouped["latency"], read_age_ms(config))
    report["T6"] = small_motor(config, free)
    report["T7"], detail = imu_scales(config, grouped["imu_turns"])
    # The sweeps are read by the IMU, and against each sensor's own bias: with those as found.
    surveyed = {
        port: {"scale": fit["scale"], "offset_in": fit["offset_in"]}
        for port, fit in survey.get("sensors", {}).items()
    }
    measured = _with_sensors(_with_sensors(config, report["T7"]), surveyed)
    sweeps = [(r, g) for r, g in runs if r.test.startswith("sweep")]
    report["T8"] = {}
    if field is not None and sweeps:
        pushes = sf.last_pushes([(r, g) for r, g in runs if r.test == "push"])
        report["T8"], misplaced = distance(measured, field, sweeps, pushes, bool(survey))
        if misplaced:
            notes["T8"] = "; ".join(misplaced)
    elif sweeps:
        notes["T8"] = "give the field the sweeps ran on (--field)"
    report["T9"] = {} if session.practice else processor(grouped["cpu"], profile, localization)
    report["T10"] = survey
    if "note" in heated:
        notes["T3"] = heated.pop("note")
    writes = changes(config, report)
    data = config.model_dump(mode="json", exclude_unset=True)  # what nobody measured stays unsaid
    for write in writes:
        write.into(data)
    result = load_robot(data)
    missing = [f"T{i}" for i in range(1, 11) if not report.get(f"T{i}")]
    if survey and survey["missing_ports"]:
        missing.append("T10 sensor coverage")
    if report["T9"] and "localization_ratio" not in report["T9"]:
        missing.append("T9 localization cross-check")
    return (
        dict(tests=report, heat=heated, imu_by_condition=detail, notes=notes, missing=missing),
        result,
    )


@dataclass
class Found(Write):
    """What a test found: where it goes in the robot's YAML and in the config's data, what the
    config has there, and whether that's the same, as near as it's known."""

    path: tuple = ()
    test: str = ""
    before: Any = None
    same: bool = False

    def into(self, data: dict) -> None:
        *inside, last = self.path
        for key in inside:
            data = data.setdefault(key, {}) if isinstance(key, str) else data[key]
        data[last] = self.value


def _differs(before, after, tolerance: float) -> bool:
    """Whether a value found is another than the config's, by the session fit's own rule."""
    if isinstance(after, str) or isinstance(before, str):
        return before != after
    was = math.nan if before is None else before
    return not why_not(sf.Value("", was, after, 0.0, tolerance))


def changes(config, tests) -> list[Found]:
    """What the tests found that the robot's config doesn't say already."""
    return [found for found in values(config, tests) if not found.same]


def values(config, tests) -> list[Found]:
    """Everything the tests found that has a place in the robot's config. A survey's scale and
    offset win over a sweep's scale."""
    params = resolve_params(config.overrides)
    out = []
    for test in ("T1", "T2", "T3", "T4", "T5", "T6"):
        for key, value in tests.get(test, {}).items():
            word = isinstance(value, str)  # (what 0 V does: the motors')
            before = getattr(params.motor, key.rpartition(".")[2]) if word else params.value(key)
            within = LATENCY_MS if test == "T4" else 0.0
            if not word and test != "T4":
                known = HEAT_KNOWN if test == "T3" else MOTOR_TOLERANCE.get(key, 0.0)
                within = known * abs(value)
            tidy = float(f"{value:.6g}") if isinstance(value, float) else value
            same = not _differs(before, tidy, within)
            location, path = f'overrides["{key}"]', ("overrides", key)
            out.append(Found(location, tidy, None, path, test, before, same))
    surveyed = tests.get("T10", {}).get("sensors", {})
    for i, sensor in enumerate(config.sensors):
        fields = {}
        for test in ("T7", "T8"):
            for name, value in tests.get(test, {}).get(sensor.port, {}).items():
                fields[name] = (test, value)
        if sensor.port in surveyed:
            fit = surveyed[sensor.port]
            fields["scale"] = ("T10", round(fit["scale"], 6))
            fields["offset_in"] = ("T10", round(fit["offset_in"], 4))
        for name, (test, value) in fields.items():
            before = getattr(sensor, name)
            same = not _differs(before, value, SENSOR_TOLERANCE[name])
            location, path = f"sensors[{i}].{name}", ("sensors", i, name)
            out.append(Found(location, value, None, path, test, before, same))
    return out


def check_session(config, session) -> None:
    """Raises ValueError unless the session has runs to fit, of this robot, and OSError where a
    log of theirs is gone."""
    if not session.file.is_file() or not session.runs:
        raise ValueError("expected an existing calibration session with collected runs")
    if session.robot and config.name and session.robot != config.name:
        raise ValueError(
            f"the session is {session.robot}'s, and the config is {config.name}'s: "
            "pick the robot's config"
        )
    session.check_logs()


def _text(path: str) -> str:
    """A file's text as it is, its line ends too."""
    with open(path, encoding="utf-8", newline="") as file:
        return file.read()


def _save(path: Path, text: str) -> None:
    with open(path, "w", encoding="utf-8", newline="") as file:
        file.write(text)


def _keep(args, config, session, result, field, text, field_text) -> None:
    """What was found, kept in the session as the app keeps its own (``app/calhardware.py``): its
    card opens with it. A session that can't be written is the app's loss alone."""
    from vexsim.app.calhardware import keep
    from vexsim.cli.common import named_here

    named = {key: path and named_here(path) for key, path in (
        ("robot_name", args.robot), ("field_name", args.field), ("profile_name", args.profile),
        ("localization_log_name", args.localization_log),
    )}  # fmt: skip
    params = {"robot": args.robot, "room_c": args.room_c, "tape": bool(args.tape), **named}
    try:
        keep(config, session, result, field, params, text, field_text)
    except OSError as exc:
        print(f"(not kept in the session, for the app: {exc})")
        return
    folder = named_here(session.folder)
    if Path(folder).is_absolute():
        shows = "the app shows it once it's opened on a folder that has the session"
    else:
        shows = "the app shows it: Calibrate, Session, The hardware tests"
    print(f"kept in {folder}/report ({shows})")


def command(args):
    import datetime
    import json

    import yaml

    from vexsim.app.yamledit import Change, apply
    from vexsim.calibration.log import RobotLog
    from vexsim.calibration.session import Session
    from vexsim.cli.common import EXIT_INVALID, EXIT_OK
    from vexsim.config import load_field, load_robot
    from vexsim.config.yaml_io import load_yaml_file

    try:
        config = load_robot(args.robot)
        original = _text(args.robot)
        session = Session.open(args.session)
        check_session(config, session)
        profile = (
            json.loads(Path(args.profile).read_text(encoding="utf8")) if args.profile else None
        )
        localization = RobotLog.read(args.localization_log) if args.localization_log else None
        field = load_field(args.field) if args.field else None
        field_text = _text(args.field) if args.field else None
        result, _ = identify(
            config,
            session,
            field=field,
            tape=load_yaml_file(args.tape) if args.tape else None,
            profile=profile,
            localization=localization,
            room_c=args.room_c,
        )
        for test, found in result["tests"].items():
            print(test, json.dumps(found) if found else "insufficient data")
            if test in result["notes"]:
                print(f"   {result['notes'][test]}")
        if result["missing"]:
            print("Still open", ", ".join(result["missing"]))
        when = datetime.date.today().isoformat()
        writes = changes(config, result["tests"])
        fitted = original
        if writes:
            by = "vexsim calibration hardware --apply"
            fitted = apply_changes(original, writes, session.folder.name, when, STAMP, by)
        load_robot(yaml.safe_load(fitted))  # what's written is a robot
        if args.out:
            folder = Path(args.out)
            folder.mkdir(parents=True, exist_ok=False)
            if args.tape:
                size = [round(v, 3) for v in result["tests"]["T10"]["size_in"]]
                text = field_text or "version: 1\n"
                _save(folder / "field.yaml", apply(text, [Change("set", "size_in", size)]))
                load_field(folder / "field.yaml")
            (folder / "hardware.json").write_text(
                json.dumps(result, allow_nan=False, indent=2) + "\n", encoding="utf8"
            )
            _save(folder / "robot.yaml", fitted)
            print(f"wrote {folder} (hardware.json, and robot.yaml with what was found)")
        _keep(args, config, session, result, field, original, field_text)
        if not any(result["tests"].values()):
            print("error: the session's logs tell none of the tests anything")
            return EXIT_INVALID
        if not writes:
            print("Nothing to write: the robot config says what the tests found.")
        elif not args.apply:
            print(f"{len(writes)} change(s) to write into {args.robot}: add --apply")
        else:
            _save(Path(args.robot), fitted)
            print(f"wrote {len(writes)} change(s) into {args.robot}, its comments kept")
        return EXIT_OK
    except (OSError, ValueError, KeyError, TypeError, sf.SessionError) as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
