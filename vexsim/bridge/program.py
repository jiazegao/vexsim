"""A built PROS project as a simulation program.

Pass a ``CppProgram`` as ``Simulation(program=...)``. The simulation calls the
competition functions (initialize, autonomous, opcontrol, ...) the way field
control would; the robot host runs them as the PROS competition task, and
every task the code creates keeps running across phases, as on the V5.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
from pathlib import Path
from typing import TYPE_CHECKING

from vexsim.algorithms.localization.base import Pose
from vexsim.api.devices import ANALOG, DIGITAL
from vexsim.bridge import cpu as cpu_accounts
from vexsim.bridge import routines, runner
from vexsim.bridge.build import BuildResult, build_project
from vexsim.bridge.host import HostError, Reply, RobotHost
from vexsim.bridge.runner import RouteRecord
from vexsim.devices.devices import (
    DistanceDevice,
    GpsDevice,
    ImuDevice,
    MotorDevice,
    RotationDevice,
)
from vexsim.physics.motor import BrakeMode
from vexsim.physics.world import PRIORITY_CONTROL, World
from vexsim.units import rpm_to_rad_s

if TYPE_CHECKING:
    from vexsim.runtime.simulation import Simulation

# competition_get_status() bits
DISABLED, AUTONOMOUS, CONNECTED, FIELD = 1, 2, 4, 8

# How each simulation mode looks to the robot: not connected (driver practice),
# a competition switch (autonomous runs), or field control (matches, skills).
CONNECTION = {
    "driver": 0,
    "autonomous": CONNECTED,
    "match": CONNECTED | FIELD,
    "skills": CONNECTED | FIELD,
}

# What a run's environment has for vexsim, not for the robot's code (and paths of this computer)
NOT_SETTINGS = ("VEXSIM_CPU", "VEXSIM_SD_DIR")

_CARTRIDGES = {36: "red", 18: "green", 6: "blue"}
_BRAKES = {"coast": BrakeMode.COAST, "brake": BrakeMode.BRAKE, "hold": BrakeMode.HOLD}


class HostPhase:
    """One competition function running in the robot host (the Coroutine of C++ code)."""

    def __init__(
        self, program: CppProgram, name: str, serial: int, start_us: int, limit_s: float | None
    ):
        self.program = program
        self.name = name
        self.serial = serial
        self.end_us = None if limit_s is None else start_us + round(limit_s * 1e6)
        self.finished = False
        self.timed_out = False

    def tick(self, now_us: int) -> None:
        if self.finished:
            return
        if self.serial in self.program.finished_serials:
            self.finished = True
            self.program.phase_over(self.name)
        elif self.end_us is not None and now_us >= self.end_us:
            self.timed_out = True
            self.stop()

    def stop(self) -> None:
        """Field control ends the period: the competition task is deleted, disabled() starts."""
        self.finished = True
        self.program.phase_over(self.name)
        self.program.start_phase("disabled", None, 0)

    def disable(self) -> None:
        """Field control ends a period whose function had already returned: disabled() starts
        (the code's other tasks ran on until now, as they do on a field)."""
        self.program.start_phase("disabled", None, 0)


class CppProgram:
    """A ``vexsim build`` executable, run in lockstep with the simulation."""

    native = True

    def __init__(
        self,
        executable: str | Path,
        *,
        name: str | None = None,
        spin_calls_per_ms: int = 1000,
        busy_timeout_s: float = 5.0,
        env: dict[str, str] | None = None,
        routine: str | None = None,
        route: str | None = None,
        route_library: str = "lemlib",
        plan: bool = False,
        steps: bool = False,
        cpu: dict | None = None,
    ):
        """``routine``: the routine to run in place of the one autonomous() calls
        (routines.py). ``route``: a route build's route, as its runner reads it
        (app/routes.py's ``runner_input``); ``route_record`` then says how it went.
        ``route_library``: whose motions the route's are; FBLib's runs where the code runs
        its routine, and its motions come by FBLib's own reports of them. ``plan``: have the
        runner plan the route (FBLib's dry run of it) in place of running it. ``steps``: a
        routine build's run (bridge/runner.py), whose routine says its steps as a route
        does; ``route_record`` says how they went, and ``plan`` plans it."""
        self.cpu = cpu
        self.cpu_report = None
        self._built: dict[str, str] = {}  # what `cpu`'s costs are of (bridge/cpu.py's built)
        self.executable = Path(executable)
        self.env = env
        self.routine = routine
        self.routine_ran = False  # the switch said it ran it
        self.route = route
        self.route_library = "fblib" if steps else route_library
        self.plan = plan
        self.steps = steps
        self.route_record = (
            RouteRecord(reported=self.route_library == "fblib")
            if route is not None or steps
            else None
        )
        self.autonomous_us: int | None = None  # when the autonomous period started
        self._route_file: Path | None = None
        self.name = name or self.executable.parent.name
        self.spin_calls_per_ms = spin_calls_per_ms
        self.busy_timeout_s = busy_timeout_s
        self.build: BuildResult | None = None
        self.host: RobotHost | None = None
        self.sim: Simulation | None = None
        self.finished_serials: set[int] = set()
        self._serial = 0
        self._pose: Pose | None = None  # the code's own estimate, as it last said it
        self._lost_said = False  # that it wasn't a number, once
        self._beginning = False  # (start_phase)
        self._pending: list[str] = []
        self._next_wake: int | None = 0
        self._sent: dict[object, object] = {}

    @classmethod
    def from_project(cls, project: str | Path, *, log=None, **kwargs) -> CppProgram:
        """Build a PROS project (incrementally) and wrap the result."""
        result = build_project(project, log=log)
        program = cls(result.executable, name=Path(project).resolve().name, **kwargs)
        program.build = result
        return program

    # --- Simulation hooks ---------------------------------------------------------------------

    def attach(self, sim: Simulation) -> None:
        """Start the robot host with the robot's devices; called by Simulation.__init__."""
        self.sim = sim
        self._devices = sorted(sim.sensors.devices.items())
        for _, device in self._devices:
            if isinstance(
                device, ImuDevice
            ):  # the brain booted (and the IMU calibrated) before t = 0
                device.finish_boot_calibration(sim.world.clock.us)
        devices = []
        for port, device in self._devices:
            if isinstance(device, MotorDevice):
                # its cartridge's name, or "5.5w" for the 5.5W motor
                motor = device.motor
                named = getattr(motor, "cartridge", None)
                devices.append((port, "motor", named or _CARTRIDGES.get(motor.ratio, "green")))
            elif isinstance(device, ImuDevice):
                devices.append((port, "imu", ""))
            elif isinstance(device, RotationDevice):
                devices.append((port, "rotation", ""))
            elif isinstance(device, DistanceDevice):
                devices.append((port, "distance", ""))
            elif isinstance(device, GpsDevice):
                devices.append((port, "gps", ""))
        # VEXSIM_SEED: the simulation's seed, for robot code that wants repeatable randomness;
        # VEXSIM_START: where the run put the robot, as LemLib has poses (theta clockwise from
        # +y), for robot code that must be told where it starts (following a log, say)
        start = sim.start_pose
        env = {
            "VEXSIM_SEED": str(sim.world.rng.seed),
            "VEXSIM_START": f"{start.x:g},{start.y:g},{(90.0 - start.heading) % 360:g}",
            **(self.env or {}),
        }
        if not sim.drawings.enabled:
            env["VEXSIM_DRAWINGS"] = "0"  # nobody watches: vexsim::draw_* return at once
        if self.routine:
            env[routines.ENV] = self.routine
        if self.route is not None:
            handle, name = tempfile.mkstemp(prefix="vexsim-route-", suffix=".txt")
            with os.fdopen(handle, "w", encoding="utf-8", newline="\n") as file:
                file.write(self.route)
            self._route_file = Path(name)
            env[runner.ENV] = name
            if self.plan:
                env[runner.PLAN_ENV] = "1"
        if self.steps and self.plan:
            env[runner.PLAN_ENV] = "1"
        if self.cpu and self.executable.is_file():
            if why := cpu_accounts.refusal(self.cpu, self.executable):
                raise HostError(why)
            self._built = cpu_accounts.built(self.executable)  # (it may be built anew meanwhile)
        self.host = RobotHost(
            self.executable,
            devices,
            spin_calls_per_ms=self.spin_calls_per_ms,
            busy_timeout_s=self.busy_timeout_s,
            env=env,
            cpu=self.cpu,
        )
        self._apply(self.host.startup, sim.world.clock.us)
        sim.world.every(1, self._tick, priority=PRIORITY_CONTROL, name="robot code")

    def start_phase(self, name: str, limit_s: float | None, now_us: int) -> HostPhase:
        """Switch field control to ``name``; the host starts it as the competition task."""
        self._serial += 1
        connection = CONNECTION.get(self.sim.mode if self.sim else "driver", 0)
        if name in ("initialize", "disabled", "competition_initialize"):
            status = connection | DISABLED if connection or name == "disabled" else 0
        elif name == "autonomous":
            status = connection | AUTONOMOUS
        else:
            status = connection
        self._pending.append(f"MODE {self._serial} {name} {status}")
        if name in ("autonomous", "opcontrol") and self.autonomous_us is None:
            # The run's first period, whose function may have to say where the robot starts. In a
            # replay that takes it some time, and what the code thought before is no estimate
            self._beginning = bool(self.cpu and self.cpu["mode"] == "charge")
        if name == "autonomous" and self.autonomous_us is None:
            self.autonomous_us = now_us
        return HostPhase(self, name, self._serial, now_us, limit_s)

    def phase_over(self, name: str) -> None:
        """A competition function returned, or its period ended."""
        record = self.route_record
        begun = record is not None and (record.started is not None or record.plan_steps)
        if name == "autonomous" and record is not None and not begun and self.sim:
            if record.error is None and record.reported and not record.planned:
                what = "routine" if self.steps else "route"
                record.error = (
                    f"autonomous() didn't run the {what}: FBLib's AutonSelector::runSelected() "
                    "runs it in the selected routine's place, as does FBLIB::simulator::"
                    "runRoute() (an FBLib from before it could has neither)"
                )
                self.sim.log(f"vexsim: {record.error}")
            elif record.error is None and not record.reported and not self.routine_ran:
                record.error = (
                    f"autonomous() didn't call a routine from {routines.AUTON_HEADER} that vexsim "
                    "can switch, so the route didn't run"
                )
                self.sim.log(f"vexsim: {record.error}")
        if name == "autonomous" and self.routine and not self.routine_ran and self.sim:
            self.sim.log(
                f"vexsim: autonomous() didn't call a routine from {routines.AUTON_HEADER} "
                f"that vexsim can switch, so {self.routine}() didn't run"
            )
            self.routine_ran = True  # said once

    def close(self, *, at_stop: bool = True) -> None:
        """Stop the program, its run over: what its code printed as it stopped (vexsim's
        logger, saving a log still running) goes to the console, as the run's last lines.
        ``at_stop`` False: nothing runs as it stops (``RobotHost.close``)."""
        if self.host is not None:
            if self.cpu and self.host.alive and self.sim is not None and at_stop:
                self.cpu_report = cpu_accounts.summarize(
                    self.host.profile(), self.sim.world.time, self.cpu, self._made_from()
                )
            said = self.host.close(at_stop=at_stop)
            if self.sim is not None:
                for text in said:
                    self.sim.log(text)
        if self._route_file is not None:
            self._route_file.unlink(missing_ok=True)
            self._route_file = None

    def _made_from(self) -> dict:
        """What this run's CPU costs are the costs of: its program and that one's build, the
        robot (what's on it, not its physics), the mode, and what the run told the program."""
        robot = self.sim.config.model_dump(
            mode="json", exclude_defaults=True, exclude={"name", "rules", "overrides"}
        )
        text = json.dumps(robot, sort_keys=True).encode()
        settings = {k: v for k, v in (self.env or {}).items() if k not in NOT_SETTINGS}
        if self.routine:
            settings["routine"] = self.routine
        if self.route is not None:
            route = self.route.encode()
            settings["route"] = hashlib.blake2b(route, digest_size=6).hexdigest()
        return {
            **self._built,
            "robot": f"{self.sim.config.name} {hashlib.blake2b(text, digest_size=6).hexdigest()}",
            "mode": self.sim.mode,
            "settings": settings,
        }

    # --- each millisecond ---------------------------------------------------------------------

    def _tick(self, world: World) -> None:
        now = world.clock.us
        if not self._pending and (self._next_wake is None or now < self._next_wake):
            return
        lines = self._pending + self._readings()
        self._pending = []
        try:
            reply = self.host.run(now, lines)
        except HostError:
            world.stop()
            raise
        self._next_wake = reply.next_wake_us
        self._apply(reply, now)

    def _changed(self, key: object, value: object) -> bool:
        if self._sent.get(key) == value:
            return False
        self._sent[key] = value
        return True

    def _readings(self) -> list[str]:
        sim = self.sim
        lines = []
        for port, device in self._devices:
            value = device.value
            if isinstance(device, ImuDevice):
                calibrating = device.calibrating or value is None
                if not self._changed(port, (device.published_at_us, calibrating)):
                    continue
                if calibrating:
                    lines.append(f"i {port} cal")
                else:
                    lines.append(f"i {port} {value.rotation_deg:.9g} {value.gyro_z_deg_s:.6g}")
                continue
            if not self._changed(port, device.published_at_us):
                continue
            if isinstance(device, MotorDevice) and value is not None:
                flags = int(value.over_temp) | 2 * int(value.over_current)
                lines.append(
                    f"m {port} {value.position_deg:.10g} {value.velocity_rpm:.6g} "
                    f"{value.current_ma} {value.voltage_mv} {value.temperature_c:.4g} "
                    f"{value.torque_nm:.5g} {value.power_w:.5g} {flags}"
                )
            elif isinstance(device, RotationDevice) and value is not None:
                lines.append(f"r {port} {value.position_cdeg} {value.velocity_cdeg_s:.6g}")
            elif isinstance(device, DistanceDevice):
                lines.append(
                    f"d {port} {-1 if value is None else value} {device.confidence} "
                    f"{device.object_size} {device.object_velocity:.6g}"
                )
            elif isinstance(device, GpsDevice) and value is not None:
                lines.append(
                    f"g {port} {value.x_m:.9g} {value.y_m:.9g} {value.heading_deg:.9g} "
                    f"{value.rotation_deg:.9g} {value.error_m:.6g} {value.gyro_z_deg_s:.6g}"
                )
        controller = sim.controller
        buttons = sum(1 << i for i, b in enumerate(DIGITAL) if b in controller.digital)
        axes = tuple(controller.analog[a] for a in ANALOG)
        if not controller.connected:  # it reads as one nobody touches, as on the robot
            axes, buttons = (0,) * len(ANALOG), 0
        state = (*axes, buttons, int(controller.connected))
        if self._changed("controller", state):
            lines.append("c {} {} {} {} {} {}".format(*state))
        power = sim.robot.power
        battery = (
            round(power.bus_voltage * 1000),
            round(power.battery_current_a * 1000),
            round(power.battery.soc * 100, 1),
        )
        if self._changed("battery", battery):
            lines.append("b {} {} {}".format(*battery))
        return lines

    def _apply(self, reply: Reply, now_us: int) -> None:
        sim = self.sim
        devices = sim.sensors.devices
        for cmd in reply.commands:
            verb, port = cmd[0], int(cmd[1])
            device = devices.get(port)
            if verb == "RATE":
                if device is not None and device.kind in ("imu", "rotation", "gps"):
                    device.set_data_rate(int(cmd[2]))
                continue
            if verb == "I":
                if isinstance(device, ImuDevice):
                    device.calibrate(now_us)
                continue
            if not isinstance(device, MotorDevice):
                continue
            motor = device.motor
            if verb == "M":
                kind = cmd[2]
                if kind == "v":
                    millivolts = int(cmd[3])
                    motor.set_voltage(millivolts / 1000.0)
                    if millivolts == 0:
                        sim.zero_volts(abs(port), motor)
                elif kind == "s":
                    motor.set_velocity(rpm_to_rad_s(float(cmd[3])))
                elif kind == "p":
                    motor.set_position(math.radians(float(cmd[3])), rpm_to_rad_s(float(cmd[4])))
            elif verb == "B":
                motor.brake_mode = _BRAKES[cmd[2]]
            elif verb == "L":
                motor.current_limit_a = int(cmd[2]) / 1000.0
        for text in reply.console:
            if self.route_record is not None and text.startswith(runner.EVENT):
                true = Pose.from_si(sim.robot.pose)
                pose = (true.x, true.y, (90.0 - true.heading) % 360.0)
                time_s = (now_us - (self.autonomous_us or 0)) / 1e6
                now = sim.motions.moment()
                speeds = (now.speed_in_s, now.yaw_deg_s)
                known = self.route_record.read(text, time_s, pose, speeds)
                if known and not text.startswith(runner.EVENT + "can't run"):
                    continue  # the runner's notes are for vexsim; why it can't run is for you
            sim.log(text)
            if text.startswith(routines.NOTE):
                self.routine_ran = True
        sim.lcd.update(reply.lcd)
        sim.controller_screen.update(reply.controller_screen)
        if reply.pose is not None:
            x, y, theta = reply.pose
            self._pose = Pose(x, y, 90.0 - theta)
            if not self._lost_said and not all(map(math.isfinite, reply.pose)):
                self._lost_said = True
                sim.log(
                    f"vexsim: the code's own pose isn't a number (x {x:g}, y {y:g}, theta "
                    f"{theta:g}): it isn't shown or measured while it's so"
                )
        if reply.began == self._serial:
            self._beginning = False
        sim.reported_pose = None if self._beginning else self._pose
        for event in reply.motions:  # (after the pose: what the code thought as it said so)
            sim.motions.read(event)
            if event.startswith("plan "):
                continue
            record = self.route_record
            if record is not None and record.reported:
                true = Pose.from_si(sim.robot.pose)
                thought = sim.estimate
                now = sim.motions.moment()
                record.motion_event(
                    event,
                    (now_us - (self.autonomous_us or 0)) / 1e6,
                    (true.x, true.y, (90.0 - true.heading) % 360.0),
                    None
                    if thought is None
                    else (thought.x, thought.y, (90.0 - thought.heading) % 360.0),
                    (now.speed_in_s, now.yaw_deg_s),
                )
        for line in reply.settings:
            sim.settings.read(line)
        for command in reply.drawings:
            sim.drawings.apply(command)
        for name, present in reply.elements:  # (phase 25.6: if the field lets it change)
            if sim.arena is not None:
                sim.arena.set_present(name, present)
        if reply.sensor_use is not None:  # (sent only when it changes: the latest stands)
            sim.sensor_use = reply.sensor_use
        self.finished_serials.update(reply.finished)
