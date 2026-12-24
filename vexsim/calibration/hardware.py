"""Supplementary T1–T10 identification from enabled calibration session logs.

Never substitute the robot being fitted for an observation. A partial session
returns only the properties its logs can identify. The original YAML is left alone.
"""

from __future__ import annotations

import math
from collections import defaultdict
from pathlib import Path

import numpy as np

from vexsim.bridge import cpu
from vexsim.calibration import session_fit as sf
from vexsim.calibration.fit import battery_resistance
from vexsim.physics.params import resolve_params

THERMAL = (
    "winding_heat_capacity_j_per_k",
    "housing_heat_capacity_j_per_k",
    "winding_to_housing_k_per_w",
    "housing_to_ambient_k_per_w",
)


def stops(logs):
    """Classify 0 V against three brake() references on this same robot.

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
    if not all(traces[a, m] for a in ("zero", "brake") for m in modes):
        return {}
    ref = np.array([np.median(traces["brake", m], axis=0) for m in modes])
    observed = np.array([np.median(traces["zero", m], axis=0) for m in modes])
    if ref[0, 0] <= ref[1, 0] or ref[1, 2] <= 2 * ref[2, 2]:
        return {}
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
        return {}
    return {
        "motor.zero_voltage": scores[0][1],
        "motor.hold_target": "rest" if ref[2, 1] > 0.5 * ref[1, 1] else "command",
    }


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


def heat(logs, spec, motor):
    """Fit one common scale to the thermal network from 5 °C band crossings.

    Four independent constants are not identifiable from a housing trace alone.
    Integrate the two-node ODE against the measured current, using exact
    constant-power intervals rather than the simulator's millisecond Euler step.
    """
    records = []
    resistance = motor.reference_voltage_v / motor.natural_stall_current_a
    for log in logs:
        if not {"port", "initial_c"} <= log.info.keys() or len(log) < 3:
            continue
        port = int(log.info["port"])
        if f"m{port}_ma" not in log or f"m{port}_temp" not in log:
            continue
        current = log[f"m{port}_ma"] * 0.001
        temps = log[f"m{port}_temp"]
        times = log.time_s
        use = np.isfinite(current) & np.isfinite(temps)
        current, temps, times = current[use], temps[use], times[use]
        crossings = np.flatnonzero(np.diff(temps) > 0) + 1
        if len(crossings) and temps.max() >= spec.derate_start_c:
            # Thin constant plateaus but keep each temperature or power edge.
            keep = np.unique(
                np.r_[
                    0,
                    crossings,
                    np.flatnonzero(abs(np.diff(current)) > 0.05) + 1,
                    np.arange(0, len(times), max(1, len(times) // 1000)),
                ]
            )
            records.append(
                (
                    float(log.info["initial_c"]),
                    np.diff(times[keep]),
                    current[keep[:-1]] ** 2 * resistance,
                    np.searchsorted(keep, crossings),
                    temps[crossings],
                )
            )
    if len({row[0] for row in records}) < 2:
        return {}

    def loss(f):
        cw, ch, rw, rh = (getattr(spec, k) * f for k in THERMAL)
        a = np.array([[-1 / (cw * rw), 1 / (cw * rw)], [1 / (ch * rw), -(1 / rw + 1 / rh) / ch]])
        roots, basis = np.linalg.eig(a)
        inverse = np.linalg.inv(basis)
        cost = 0
        for start, dt, power, at, observed in records:
            state = inverse @ np.array([start - spec.ambient_c] * 2)
            target = inverse @ np.array([rw + rh, rh])
            decay = np.exp(dt[:, None] * roots)
            values = [start]
            for alpha, p in zip(decay, power, strict=True):
                state = alpha * state + (1 - alpha) * target * p
                values.append(spec.ambient_c + basis[1] @ state)
            cost += np.mean((np.array(values)[at] - observed) ** 2)
        return cost

    lo, hi = 0.2, 3.0
    for _ in range(22):
        x, y = (2 * lo + hi) / 3, (lo + 2 * hi) / 3
        if loss(x) < loss(y):
            hi = y
        else:
            lo = x
    scale = (lo + hi) / 2
    if not 0.201 < scale < 2.999 or loss(scale) > 2:
        return {}
    return {"thermal." + k: round(getattr(spec, k) * scale, 5) for k in THERMAL}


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


def directional_scales(config, logs):
    """CW is positive in PROS logs. Retain the cold and warm estimates separately."""
    estimates = defaultdict(list)
    for log in logs:
        for p in sf.imu_ports(config):
            angle = sf._turned(log, p)
            if angle is None:
                continue
            turns = abs(float(log.info.get("turns", 10)))
            if not turns or abs(abs(angle) / 360 / turns - 1) > 0.05:
                continue
            side = "cw" if angle > 0 else "ccw"
            estimates[p, side, log.info.get("condition", "unspecified")].append(
                abs(angle) / (360 * turns) - 1
            )
    result = {}
    for p in sf.imu_ports(config):
        both = {}
        for side in ("cw", "ccw"):
            values = [
                float(np.median(v))
                for (port, d, _), v in estimates.items()
                if port == p and d == side
            ]
            if values:
                both["scale_error_" + side] = round(float(np.mean(values)), 6)
        if len(both) == 2:
            result[p] = both
    detail = {f"{p}.{side}.{temp}": float(np.median(v)) for (p, side, temp), v in estimates.items()}
    return result, detail


def distance(config, field, sweeps):
    """Use the same per-port fit and confidence limits as a full calibration session."""
    result = defaultdict(dict)
    for v in sf.beam_calibration(config, field, sweeps):
        if v.pinned:
            _, port, name = v.key.split(".")
            result[int(port)][name] = v.after
    return dict(result)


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


def tape_fit(config, tape, logs):
    """Separate beam bias from field dimensions using surveyed parked poses.

    One median per spot prevents longer recordings dominating the regression.
    Only unobstructed returns from the bare walls belong in these logs.
    """
    from vexsim.config import load_field
    from vexsim.devices.suite import SensorSuite
    from vexsim.physics.robot import Robot
    from vexsim.physics.world import World

    if not isinstance(tape, dict):
        raise ValueError("expected a tape survey mapping")
    size, spread = [], []
    for axis in ("x_in", "y_in"):
        spans = np.asarray(tape[axis], dtype=float)
        if spans.shape != (3,) or not np.all(np.isfinite(spans) & (spans > 0)):
            raise ValueError(f"give three positive spans for {axis}")
        size.append(float(np.median(spans)))
        spread.append(float(np.ptp(spans)))
    field = load_field({"size_in": size})
    robot = Robot(config)
    devices = SensorSuite(robot, World().rng, field=field, noise="ideal")
    seen = set()
    train, hold = defaultdict(list), defaultdict(list)
    for spot in tape["spots"]:
        name = spot["log"]
        if name in seen:
            raise ValueError(f"duplicate tape log {name}")
        seen.add(name)
        if name not in logs:
            raise ValueError(f"no enabled, finished tape log named {name}")
        log = logs[name]
        x, y, theta = map(float, spot["pose"])
        if not (abs(x) < size[0] / 2 and abs(y) < size[1] / 2 and math.isfinite(theta)):
            raise ValueError(f"invalid taped pose {name}")
        robot.place((x * 0.0254, y * 0.0254, math.radians(theta)))
        group = hold if spot.get("hold_out", False) else train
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


def identify(config, session, *, field=None, profile=None, localization=None, tape=None):
    """Return a report and a validated candidate robot. Never modify the input."""
    from vexsim.config import load_robot

    grouped = defaultdict(list)
    runs = [(r, g) for r, g in session.logs() if r.ended == "finished"]
    survey = {}
    if tape is not None:
        survey = tape_fit(config, tape, {r.file: g for r, g in runs if r.test == "tape"})
        if field is not None:
            field = field.model_copy(update={"size_in": tuple(survey["size_in"])})
    for run, g in runs:
        grouped[run.test].append(g)
    free = grouped["free_spin"]
    params = resolve_params(config.overrides)
    from vexsim.devices.specs import sensor_spec

    motor = sensor_spec("motor", "default", params.sensor_overrides.get("motor"))
    report = {"T5": {}}
    if free:
        cap, _ = sf.voltage_cap(config, free[-1])
        if cap is not None:
            report["T5"] = {"motor.voltage_cap": cap}
    report["T1"] = stops(grouped["stops"])
    report["T2"] = rail(free + grouped["launch"] + grouped["straight"])
    report["T3"] = heat(grouped["heat"], params.thermal, params.motor)
    report["T4"] = latency(grouped["latency"], motor.latency_ms + motor.period_ms / 2)
    report["T6"] = small_motor(config, free)
    directions, detail = directional_scales(config, grouped["imu_turns"])
    report["T7"] = directions
    sweeps = [(r, g) for r, g in runs if r.test.startswith("sweep")]
    report["T8"] = distance(config, field, sweeps) if field is not None else {}
    report["T9"] = {} if session.practice else processor(grouped["cpu"], profile, localization)
    report["T10"] = survey
    data = config.model_dump(mode="json", exclude_none=True)
    for key in ("T1", "T2", "T3", "T4", "T5", "T6"):
        data.setdefault("overrides", {}).update(report.get(key, {}))
    for s in data["sensors"]:
        for key in ("T7", "T8"):
            s.update(report[key].get(s["port"], {}))
        if s["port"] in survey.get("sensors", {}):
            fit = survey["sensors"][s["port"]]
            s.update(scale=fit["scale"], offset_in=fit["offset_in"])
    result = load_robot(data)
    missing = [f"T{i}" for i in range(1, 11) if not report.get(f"T{i}")]
    if survey and survey["missing_ports"]:
        missing.append("T10 sensor coverage")
    if report["T9"] and "localization_ratio" not in report["T9"]:
        missing.append("T9 localization cross-check")
    return dict(tests=report, imu_by_condition=detail, missing=missing), result


def command(args):
    import json

    import yaml

    from vexsim.calibration.session import Session
    from vexsim.config import load_field, load_robot

    try:
        config = load_robot(args.robot)
        session = Session.open(args.session)
        if not session.file.is_file() or not session.runs:
            raise ValueError("expected an existing calibration session with collected runs")
        if session.robot and config.name and session.robot != config.name:
            raise ValueError("session and robot names differ")
        profile = (
            json.loads(Path(args.profile).read_text(encoding="utf8")) if args.profile else None
        )
        from vexsim.calibration.log import RobotLog

        localization = RobotLog.read(args.localization_log) if args.localization_log else None
        field = load_field(args.field) if args.field else None
        from vexsim.config.yaml_io import load_yaml_file

        result, candidate = identify(
            config,
            session,
            field=field,
            tape=load_yaml_file(args.tape) if args.tape else None,
            profile=profile,
            localization=localization,
        )
        for test, found in result["tests"].items():
            print(test, json.dumps(found) if found else "insufficient data")
        if result["missing"]:
            print("Still open", ", ".join(result["missing"]))
        if args.out:
            folder = Path(args.out)
            folder.mkdir(parents=True, exist_ok=False)
            if args.tape:
                base = field.model_dump(mode="json", exclude_none=True) if field else {}
                base["size_in"] = result["tests"]["T10"]["size_in"]
                measured = load_field(base)
                (folder / "field.yaml").write_text(
                    yaml.safe_dump(
                        measured.model_dump(mode="json", exclude_none=True),
                        sort_keys=False,
                        allow_unicode=True,
                    ),
                    encoding="utf8",
                )
            (folder / "hardware.json").write_text(
                json.dumps(result, allow_nan=False, indent=2) + "\n", encoding="utf8"
            )
            (folder / "robot.yaml").write_text(
                yaml.safe_dump(
                    candidate.model_dump(mode="json", exclude_none=True),
                    sort_keys=False,
                    allow_unicode=True,
                ),
                encoding="utf8",
            )
        return 0
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"error: {exc}")
        return 2
