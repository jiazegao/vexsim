"""Recording a robot log in the simulator: the columns a real robot's logger writes."""

from __future__ import annotations

import math
import os
from pathlib import Path

from vexsim.calibration.log import RobotLog, columns_for, motor_ports
from vexsim.devices.suite import SensorSuite
from vexsim.physics.motor import BrakeMode, ControlMode
from vexsim.physics.robot import Robot
from vexsim.physics.world import PRIORITY_RECORD, World
from vexsim.units import rad_s_to_rpm

NAN = math.nan
BRAKE_CODE = {BrakeMode.COAST: 0, BrakeMode.BRAKE: 1, BrakeMode.HOLD: 2}  # PROS enum values
PERIOD_MS = 10


class RobotLogger:
    """Every 10 ms, after the robot code has run, records its readings and motor commands.

    Readings are the robot code's view (sampled, delayed, noisy, raw direction);
    commands are what the code set for the next step. ``limit_s``: it stops after this long
    (``full``), as vexsim's logger on a robot stops after 3 minutes; None: it goes on.
    """

    def __init__(self, robot: Robot, sensors: SensorSuite, limit_s: float | None = None):
        self.robot, self.sensors = robot, sensors
        self.names = columns_for(robot.config)
        self.rows: list[list[float]] = []
        self.limit = None if limit_s is None else max(1, round(limit_s * 1000 / PERIOD_MS))
        self.full = False  # it stopped at its limit
        self._t0_us: int | None = None
        self._every = None  # its turn every 10 ms, once attached
        config = robot.config
        self._motor_ports = motor_ports(config)
        # (type, port) in column order, as columns_for lists them
        self._sensor_ports = [
            (s.type, s.port) for s in sorted(config.sensors, key=lambda s: s.port)
        ]

    def attach(self, world: World) -> RobotLogger:
        self._every = world.every(
            PERIOD_MS, self.capture, priority=PRIORITY_RECORD, name="robot log"
        )
        return self

    def capture(self, world: World) -> None:
        if self._t0_us is None:
            self._t0_us = world.clock.us
        self.rows.append(self.row((world.clock.us - self._t0_us) / 1000.0))
        if self.limit is not None and len(self.rows) >= self.limit:
            self.full = True
            if self._every is not None:
                self._every.cancel()

    def row(self, time_ms: float) -> list[float]:
        robot, devices = self.robot, self.sensors.devices
        power = robot.power
        values = [time_ms, round(power.bus_voltage * 1000), round(power.battery_current_a * 1000)]
        for port in self._motor_ports:
            motor, device = robot.motors[port], devices[port]
            cmd_mv = cmd_rpm = NAN
            mode, command = motor.requested
            if mode is ControlMode.VOLTAGE:
                cmd_mv = round(command * 1000)
            elif mode is ControlMode.VELOCITY and command:
                cmd_rpm = rad_s_to_rpm(command)
            elif mode is not ControlMode.POSITION:  # stopped: by brake(), or by 0 V
                cmd_mv = 0
                if mode is ControlMode.VELOCITY or not motor.told_zero_volts:
                    cmd_rpm = 0
            r = device.value
            if r is None:
                values += [cmd_mv, cmd_rpm, BRAKE_CODE[motor.brake_mode], NAN, NAN, NAN, NAN, NAN]
            else:
                values += [
                    cmd_mv,
                    cmd_rpm,
                    BRAKE_CODE[motor.brake_mode],
                    r.position_deg - device.zero_deg,
                    r.velocity_rpm,
                    r.current_ma,
                    r.voltage_mv,
                    r.temperature_c,
                ]
        for kind, port in self._sensor_ports:
            values += _sensor_values(kind, devices[port])
        return values

    def log(self) -> RobotLog:
        return RobotLog.from_rows(self.names, self.rows)

    def named(self, program: str | os.PathLike[str] | None) -> RobotLog:
        """The log as ``vexsim run --robot-log`` writes it: vexsim's logger's format 2, named
        for the run's program (``program_name``) and listing its devices."""
        log = self.log()
        name = f"{program_name(program)} in vexsim"
        log.info = {"vexsim-log": "2", "name": name, "devices": self.devices()}
        return log

    def devices(self) -> str:
        """What is on each port, as vexsim's logger lists it ("1 motor, 10 imu")."""
        found = [(p, "motor") for p in self._motor_ports]
        found += [(port, kind) for kind, port in self._sensor_ports]
        return ", ".join(f"{port} {kind}" for port, kind in sorted(found))


def program_name(program: str | os.PathLike[str] | None) -> str:
    """What a run's program is called, by its path: a Python program's file name without .py,
    a PROS project's folder name (by its folder or its project.pros, "." too); "no program"
    for None."""
    if program is None:
        return "no program"
    path = Path(program).resolve()
    if path.name == "project.pros":
        path = path.parent
    return (path.name if path.is_dir() else path.stem) or str(path)


def _sensor_values(kind: str, device) -> list[float]:
    value = device.value
    if kind == "gps":
        if value is None:
            return [NAN] * 4
        return [value.x_m, value.y_m, value.heading_deg, value.error_m]
    if kind == "distance":  # mm, confidence and object size; with nothing in range, 0 and -1
        if value is None:
            return [NAN, 0, device.object_size]
        return [value, device.confidence, device.object_size]
    if value is None:
        return [NAN]
    if kind == "imu":
        return [value.rotation_deg]
    return [value.position_cdeg]  # rotation
