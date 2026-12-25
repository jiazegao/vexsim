"""A LemLib-style chassis for Python robot programs.

Motions are generators: ``yield from chassis.move_to_point(24, 0)`` drives
until the motion settles or times out, yielding every 10 ms like a PROS
``delay(10)`` loop. Poses are inches and degrees counter-clockwise in the field
frame (see docs/conventions.md).

Each motion tells the run of itself (``Simulation.motions``, runtime/motions.py): what it
aims for when it starts, and how it ended (SETTLED, TIMEOUT, or CANCELLED if the program
went on before either), so a run lists a Python program's motions against where the robot
really was, as it lists the ones C++ code reports.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterator, Sequence
from typing import TYPE_CHECKING

from vexsim.algorithms.control.arrival import Arrival
from vexsim.algorithms.control.base import ChassisGeometry, Controller, DriveCommand
from vexsim.algorithms.control.motions import Boomerang, MoveToPoint, ProfiledDrive, TurnToHeading
from vexsim.algorithms.control.paths import PurePursuit, make_ramsete
from vexsim.algorithms.localization.base import Pose
from vexsim.api.devices import MotorGroup
from vexsim.runtime.motions import GAVE_UP, SETTLED, Target

if TYPE_CHECKING:
    from vexsim.runtime.simulation import Simulation

CONTROL_DT = 0.01


class Chassis:
    def __init__(self, sim: Simulation, left: MotorGroup, right: MotorGroup):
        self._sim = sim
        self.left, self.right = left, right
        self.geometry = ChassisGeometry.from_config(sim.robot.config)
        config = sim.robot.config.drivetrain
        # each side's motors' rpm for an in/s of its wheels, each by its own gearing: a 5.5 W
        # motor among blue ones, geared to turn the wheels as fast at its 200 rpm, needs a
        # third of their rpm
        self._motor_rpm_per_in_s: dict[str, list[float]] = {}
        for side, motors in (("left", left), ("right", right)):
            group = config.gearing[side]
            per_rev = math.pi * self.geometry.wheel_diameter_in * group.speed_ratio
            self._motor_rpm_per_in_s[side] = [
                60.0 / per_rev * group.motor_gear(m.port) for m in motors.motors
            ]
        self.active: Controller | None = None  # the running motion (the viewer draws it)

    # --- pose ------------------------------------------------------------------------

    @property
    def pose(self) -> Pose:
        return self._sim.estimated_pose

    def set_pose(self, x: float, y: float, heading: float) -> None:
        self._sim.reset_localizer(Pose(x, y, heading))

    # --- direct drive ------------------------------------------------------------------

    def apply(self, command: DriveCommand) -> None:
        if command.mode == "voltage":
            self.left.move_voltage(command.left * 1000.0)
            self.right.move_voltage(command.right * 1000.0)
        else:
            sides = (("left", self.left, command.left), ("right", self.right, command.right))
            for side, group, speed in sides:
                for motor, rpm in zip(group.motors, self._motor_rpm_per_in_s[side], strict=True):
                    motor.move_velocity(speed * rpm)

    def tank(self, left: float, right: float) -> None:
        """Joystick-style -127..127 per side."""
        self.apply(DriveCommand(left * 12.0 / 127.0, right * 12.0 / 127.0))

    def arcade(self, throttle: float, turn: float) -> None:
        """Joystick-style -127..127 throttle and turn (positive turn = clockwise, like LemLib)."""
        left, right = throttle + turn, throttle - turn
        biggest = max(abs(left), abs(right), 127.0)
        self.tank(left * 127.0 / biggest, right * 127.0 / biggest)

    def stop(self) -> None:
        self.apply(DriveCommand.stop())

    # --- motions ------------------------------------------------------------------------

    def run(
        self,
        controller: Controller,
        timeout_ms: float | None = None,
        *,
        name: str | None = None,
        target: Target | Callable[[Pose], Target] | None = None,
    ) -> Iterator[None]:
        """Step ``controller`` every 10 ms until it is done (or times out), then stop.

        The run is told of the motion: ``name`` (the controller's class, if none is given) and
        what it aims for (``target``: a ``Target``, or a function of the pose it starts from),
        then how it ended."""
        elapsed = 0.0
        self.active = controller
        log = self._sim.motions
        number = log.begin(
            name or type(controller).__name__,
            target(self.pose) if callable(target) else target,
        )
        result, end = "cancelled", GAVE_UP  # (the program went on before it was done)
        try:
            while True:
                if controller.done():
                    result, end = "done", SETTLED
                    break
                if timeout_ms is not None and elapsed * 1000.0 >= timeout_ms:
                    result = "timeout"
                    break
                frame = self._sim.sensors.frame(self._sim.world.time)
                command = controller.step(self.pose, frame, CONTROL_DT)
                if isinstance(controller, Arrival) and controller.reference is not None:
                    log.plan.append((elapsed, *controller.reference))
                    controller.reference = None
                self.apply(command)
                elapsed += CONTROL_DT
                yield
        finally:
            self.active = None
            if isinstance(controller, Arrival):
                controller.result = controller.result or result.upper()
                result = controller.result
                end = SETTLED if result == "SETTLED" else GAVE_UP
            self.stop()
            log.ended(number, result, end)

    def turn_to_heading(self, heading: float, timeout_ms: float = 2000, **kw) -> Iterator[None]:
        turn = TurnToHeading(heading, **kw)
        aim = Target(theta=_theta(heading), tolerance_deg=_tolerance(turn), shown=f"{heading:g}°")
        return self.run(turn, timeout_ms, name="turn_to_heading", target=aim)

    def turn_to_point(self, x: float, y: float, timeout_ms: float = 2000, **kw) -> Iterator[None]:
        p = self.pose
        turn = TurnToHeading(math.degrees(math.atan2(y - p.y, x - p.x)), **kw)
        aim = Target(x, y, facing=True, tolerance_deg=_tolerance(turn))
        return self.run(turn, timeout_ms, name="turn_to_point", target=aim)

    def move_to_point(self, x: float, y: float, timeout_ms: float = 4000, **kw) -> Iterator[None]:
        move = MoveToPoint(x, y, **kw)
        aim = Target(x, y, tolerance_in=_tolerance(move))
        return self.run(move, timeout_ms, name="move_to_point", target=aim)

    def move_to_pose(
        self, x: float, y: float, heading: float, timeout_ms: float = 5000, **kw
    ) -> Iterator[None]:
        move = Boomerang(x, y, heading, geometry=self.geometry, **kw)
        aim = Target(
            x, y, _theta(heading), tolerance_in=_tolerance(move),
            shown=f"({x:g}, {y:g}) at {heading:g}°",
        )  # fmt: skip
        return self.run(move, timeout_ms, name="move_to_pose", target=aim)

    def drive(self, distance_in: float, timeout_ms: float = 5000, **kw) -> Iterator[None]:
        """Straight line along the current heading on a motion profile ("trapezoid"/"scurve")."""

        def ahead(pose: Pose) -> Target:  # that far along the heading it starts with
            heading = math.radians(pose.heading)
            return Target(
                pose.x + distance_in * math.cos(heading), pose.y + distance_in * math.sin(heading),
                _theta(pose.heading), shown=f"{distance_in:g} in",
            )  # fmt: skip

        return self.run(
            ProfiledDrive(distance_in, self.geometry, **kw), timeout_ms, name="drive", target=ahead
        )

    def follow(
        self,
        waypoints: Sequence[tuple[float, float]],
        method: str = "pure_pursuit",
        timeout_ms: float = 10000,
        **kw,
    ) -> Iterator[None]:
        """Follow a path through ``waypoints`` with pure pursuit or RAMSETE, to end facing the
        way it does."""
        if method == "pure_pursuit":
            controller = PurePursuit(waypoints, self.geometry, **kw)
        elif method == "ramsete":
            controller = make_ramsete(waypoints, self.geometry, **kw)
        else:
            raise ValueError("method must be 'pure_pursuit' or 'ramsete'")
        x, y = (float(v) for v in waypoints[-1])
        aim = Target(x, y, _theta(controller.heading), shown=f"({x:g}, {y:g})")
        return self.run(controller, timeout_ms, name=f"follow ({method})", target=aim)


def _theta(heading: float | None) -> float | None:
    """A heading of this API's (degrees counter-clockwise from +x) as the run's motion log has
    one: LemLib's theta, clockwise from +y (None: none)."""
    return None if heading is None else (90.0 - heading) % 360.0


def _tolerance(controller: Controller) -> float | None:
    """How close ``controller`` calls done, where it has an exit condition that says."""
    return getattr(getattr(controller, "exit", None), "tolerance", None)
