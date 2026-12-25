"""Generate a simulation-only, deliberately off-nominal T1–T8 calibration session.

Run with the simulator installed, from its project root. No robot is connected.
The identification code reads only the nominal YAML and the captured logs.
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from vexsim.calibration.hardware import THERMAL
from vexsim.calibration.log import RobotLog
from vexsim.calibration.session import PROGRAM, Session, add
from vexsim.config import load_field, load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics.motor import BrakeMode, V5Motor
from vexsim.physics.robot import Robot
from vexsim.physics.thermal import ThermalSpec
from vexsim.physics.world import World

FIELD = "examples/fields/v5rc_empty.yaml"
ROOM_C = 22.0  # the practice room's temperature, for the heat fit (--room-c)
STARTS_C = (27.3, 42.6)  # where the two heat logs start: their readings say 25 and 40
TURNS_ABOUT = (-2.0, 0.3)  # the point the practice robot turns about in its sweep (in)


def nominal():
    data = load_robot("examples/robots/full_omni_6m.yaml").model_dump(
        mode="json", exclude_unset=True
    )
    data["name"] = "Phase 21 mixed drive"
    for g in data["drivetrain"]["gearing"].values():
        g["motors_5_5w"] = [g["motors"][-1]]
    return load_robot(data)


def hidden(config):
    truth = config.model_dump(mode="json", exclude_none=True)
    truth["overrides"] = {
        "motor.command_latency_ms": 12,
        "motor.zero_voltage": "coast",
        "motor.hold_target": "rest",
        "motor.voltage_cap": 1.0,
        "battery.internal_resistance_ohm": 0.16,
        "motor_5_5w.natural_free_rpm": 265,
        "motor_5_5w.natural_stall_current_a": 3.9,
        "thermal.ambient_c": ROOM_C,
        **{"thermal." + k: 0.6 * getattr(ThermalSpec(), k) for k in THERMAL},
    }
    for s in truth["sensors"]:
        if s["type"] == "imu":
            s.update(scale_error_cw=-0.009, scale_error_ccw=-0.007)
        if s["type"] == "distance":
            s.update(scale=0.022, latency_ms=18)
    return load_robot(truth)


def collect(folder):
    config = nominal()
    real = hidden(config)
    session = Session(Path(folder), practice=True)
    session.folder.mkdir(parents=True, exist_ok=False)
    (session.folder / "nominal.yaml").write_text(
        yaml.safe_dump(config.model_dump(mode="json", exclude_unset=True), sort_keys=False),
        encoding="utf8",
    )

    def save(test, names, rows, marks=(), **info):
        log = RobotLog.from_rows(
            ["time_ms", *names],
            rows,
            dict(
                program=PROGRAM,
                test=test,
                ended="finished",
                robot=config.name,
                **{key: str(val) for key, val in info.items()},
            ),
            list(marks),
        )
        add(session, log, log.to_csv().encode(), f"{len(session.runs) + 1:02}_{test}.csv")

    save("device_check", ["m1_deg"], [[0, 0], [10, 0]], check="passed")
    for mode in BrakeMode:
        for action in ["zero", "brake"]:
            r = Robot(real)
            for g in r.groups:
                g.brake_mode = mode
                g.set_velocity(30 / (3.25 / 2) / g.ratio)
            r.run(0.75)
            for g in r.groups:
                if action == "zero":
                    g.set_voltage(0.0)
                else:
                    g.stop()
            rows = []
            for ms in range(0, 2500, 10):
                rows.append([ms, math.degrees(r.motors[1].position)])
                if ms >= 1500:
                    r.external_force[:] = (-30.0, 0.0)
                r.run(0.01)
            save(
                "stops",
                ["m1_deg"],
                rows,
                [(0, "stop"), (1500, "push")],
                action=action,
                stop_mode=mode.name.lower(),
            )

    for charge in (1.0, 0.55):
        for lifted in (True, False):
            r = Robot(real, battery_soc=charge)
            r.lifted = lifted
            rows = []
            marks = []
            for v in [0, 3, 6, 9, 12] if lifted else [0, 12]:
                marks.append((len(rows) * 2, f"{v} V"))
                for group in r.groups:
                    group.set_voltage(v)
                for _ in range(600 if lifted else 180):
                    r.run(0.002)
                    row = [
                        len(rows) * 2,
                        r.power.bus_voltage * 1000,
                        r.power.battery_current_a * 1000,
                    ]
                    for p in (1, 3):
                        m = r.motors[p]
                        row += [
                            v * 1000,
                            m.velocity * 30 / math.pi,
                            abs(m.current) * 1000,
                            m.voltage * 1000,
                        ]
                    rows.append(row)
            save(
                "free_spin" if lifted else "launch",
                [
                    "battery_mv",
                    "battery_ma",
                    *[f"m{p}_{name}" for p in (1, 3) for name in ("cmd_mv", "rpm", "ma", "mv")],
                ],
                rows,
                marks,
                soc=charge,
            )

    for start in STARTS_C:
        from dataclasses import replace

        r = Robot(real)
        m = V5Motor("blue", thermal=replace(r.params.thermal, initial_c=start))
        m.set_voltage(12)
        rows = []
        for ms in range(0, 300000, 100):
            rows.append([ms, abs(m.current) * 1000, 5 * math.floor(m.temperature_c / 5)])
            if m.over_temp:
                break
            for _ in range(100):
                m.update(0.0, 0.001)
        save("heat", ["m1_ma", "m1_temp"], rows, initial_c=rows[0][2], port=1)

    r = Robot(real)
    r.lifted = True
    rows = []
    for ms in range(1600):
        mv = 6000 if 40 <= ms % 400 < 150 else 0
        if ms % 400 in (40, 150):
            for g in r.groups:
                g.set_voltage(mv / 1000)
        r.advance(0.001)
        rows.append([ms, mv, abs(r.motors[1].current) * 1000])
    save("latency", ["m1_cmd_mv", "m1_ma"], rows, read_age_ms=0)

    for condition in ("cold", "warm"):
        for sign in (-1, 1):
            r = Robot(real)
            imu = SensorSuite(r, World().rng, noise="ideal").device(10)
            rows = []
            imu.finish_boot_calibration(0)
            for k in range(1001):
                r.heading = sign * k * math.tau / 100
                rows.append([k * 10, imu.measure(k * 10000).rotation_deg])
            save("imu_turns", ["imu10_deg"], rows, condition=condition, turns=10)

    # One slow turn and back, read as the program reads it: the heading by the robot's own IMU,
    # its middle going round the point it turns about.
    r = Robot(real)
    suite = SensorSuite(r, World().rng, noise="ideal", field=load_field(FIELD))
    sensor, imu = suite.device(13), suite.device(10)
    imu.finish_boot_calibration(0)
    px, py = (v * 0.0254 for v in TURNS_ABOUT)
    rows = []
    for ms in range(0, 14000, 2):
        turned = 60e-3 * (min(ms, 6000) - min(max(ms - 7000, 0), 6000))
        h = math.radians(turned)
        c, s = math.cos(h), math.sin(h)
        r.place((px - c * px + s * py, py - s * px - c * py, h))
        if ms % 10 == 0:
            sensor.sample(ms * 1000)
            heading = imu.measure(ms * 1000).rotation_deg
        sensor.publish(ms * 1000)
        rows.append([ms, heading, sensor.value if sensor.value is not None else math.nan])
    save("sweep_1", ["imu10_deg", "d13_mm"], rows, spot="0 0 0", imu_age_ms=4)

    # The push, 96 in along its lane and back: the sweep alone can't tell a sensor that reads
    # long from a field that's larger than its config says.
    for way in (1, -1):
        r = Robot(real)
        sensor = SensorSuite(r, World().rng, noise="ideal", field=load_field(FIELD)).device(13)
        rows = []
        for ms in range(0, 10000, 2):
            gone = 48 * (1 - math.cos(math.pi * min(ms / 9000, 1)))
            r.place((way * (gone - 48) * 0.0254, 0, 0))
            if ms % 10 == 0:
                sensor.sample(ms * 1000)
                turned = way * gone / (2 * math.pi) * 36000  # its 2 in tracking wheel
            sensor.publish(ms * 1000)
            rows.append([ms, turned, sensor.value if sensor.value is not None else math.nan])
        direction = "forward" if way > 0 else "back"
        info = dict(length_in=96, direction=direction, spot="-48 0 0", spot_from="-1 -1")
        save("push", ["r11_cdeg", "d13_mm"], rows, **info)
    session.save()
    return config, session


def collect_survey(folder):
    """Six independent beams at taped locations, with two reserved check poses."""
    from vexsim.config import load_field

    nominal_robot = load_robot("examples/robots/1239e_six_bar_cad.yaml")
    data = nominal_robot.model_dump(mode="json", exclude_none=True)
    errors = {}
    for i, s in enumerate(s for s in data["sensors"] if s["type"] == "distance"):
        errors[s["port"]] = (0.025 if i % 2 else -0.012, 0.3 - 0.09 * i)
        scale, offset = errors[s["port"]]
        s.update(scale=scale, offset_in=offset)
    robot = Robot(load_robot(data))
    field = load_field({"size_in": [143.7, 143.2]})
    devices = SensorSuite(robot, World().rng, noise="ideal", field=field)
    session = Session(Path(folder), practice=True)
    session.folder.mkdir(parents=True, exist_ok=False)
    checked = RobotLog.from_rows(
        ["time_ms", "m1_deg"],
        [[0, 0], [10, 0]],
        dict(
            program=PROGRAM,
            robot=nominal_robot.name,
            test="device_check",
            ended="finished",
            check="passed",
        ),
    )
    add(session, checked, checked.to_csv().encode(), "device_check.csv")
    tape = {"x_in": [143.68, 143.7, 143.72], "y_in": [143.18, 143.2, 143.22], "spots": []}
    poses = [
        (62, 6.5),
        (0, 0),
        (-18, 0),
        (-34, 0),
        (-48, 0),
        (18, 0),
        (38, 0),
        (0, 18),
        (0, 38),
        (0, -18),
        (0, -38),
        (-26, 12),
        (26, -12),
    ]
    for n, (x, y) in enumerate(poses):
        robot.place((x * 0.0254, y * 0.0254, 0))
        rows = []
        for ms in range(0, 3000, 33):
            row = [ms]
            for port in errors:
                device = devices.device(port)
                device.sample(ms * 1000)
                row.append(device.value if device.value is not None else math.nan)
            rows.append(row)
        name = f"park-{n:02}.csv"
        log = RobotLog.from_rows(
            ["time_ms", *[f"d{port}_mm" for port in errors]],
            rows,
            dict(program=PROGRAM, robot=nominal_robot.name, test="tape", ended="finished"),
        )
        add(session, log, log.to_csv().encode(), name)
        tape["spots"].append(dict(log=name, pose=[x, y, 0], hold_out=n >= len(poses) - 2))
    session.save()
    (session.folder / "tape.yaml").write_text(
        yaml.safe_dump(tape, sort_keys=False), encoding="utf8"
    )
    return nominal_robot, session, tape, errors


if __name__ == "__main__":
    import sys

    if len(sys.argv) > 2 and sys.argv[2] == "--tape":
        collect_survey(sys.argv[1])
    else:
        collect(sys.argv[1])
