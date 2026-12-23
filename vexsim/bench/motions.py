"""``kind: vexsim_motions``: vexsim's own motions (``vexsim::Motions``), benchmarked as an
export runs them.

A PROS project that comes with vexsim (bridge/cpp/bench_motions) is built with the motions
library exactly as an export copies it into a team's project. Each trial tells it, in its task,
what the robot is: its drive's ports, gearing, wheels and track, its tracking wheels and IMU,
and the model of its drive that an export writes (``characterize``). It makes a LemLib chassis
of them, and follows the task's waypoints with ``Motions::ramsete``.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from vexsim.config.robot import RobotConfig

KIND = "vexsim_motions"
PROJECT = Path(__file__).resolve().parent.parent / "bridge" / "cpp" / "bench_motions"
# The drive model's numbers, as vexsim::Drive names them (app/routes.py's DRIVE)
DRIVE_FIELDS = {
    "kS": "kS", "kV": "kV", "kA": "kA", "kT": "kT", "kP": "kP", "max_velocity": "maxVelocity",
    "max_accel": "maxAccel", "max_lateral_accel": "maxLateralAccel",
}  # fmt: skip
# What a scenario's options can say, besides the drive model's numbers
OPTIONS = (
    "b",
    "b_bar",
    "zeta",
    "brake",
    "odometry",
    "ltv",
    "c2",
    "maxVolts",
    "split",
    "endVelocity",
)
BRAKES = ("coast", "brake", "hold")
ODOMETRY = ("tracking_wheels", "drive")


def _number(value: float) -> str:
    return f"{value:.10g}"  # as an export writes them (app/autons.py)


def _near(angle: float, target: float) -> bool:
    return abs((angle - target + 180.0) % 360.0 - 180.0) < 1e-6


def why_not(config: RobotConfig) -> str | None:
    """Why the project can't drive this robot, if it can't."""
    drive = config.drivetrain
    if drive.type != "differential":
        return (
            f"{KIND} drives a differential drive's left and right sides, and this robot's "
            f"drivetrain is {drive.type}"
        )
    left, right = drive.gearing["left"], drive.gearing["right"]
    if (left.cartridge, left.speed_ratio) != (right.cartridge, right.speed_ratio):
        return f"{KIND} takes both sides geared alike, and this drive's aren't"
    for sensor in config.sensors:
        wheel = getattr(sensor, "tracking_wheel", None)
        if wheel is not None and not any(_near(wheel.heading_deg, a) for a in (0, 90, 180, 270)):
            return (
                f"the tracking wheel on port {sensor.port} measures at {wheel.heading_deg:g} "
                "degrees, and LemLib's measure along or across the robot"
            )
    return None


def robot_options(config: RobotConfig) -> dict[str, str]:
    """What the project needs to know of the robot, as task options. Raises ValueError for a
    robot it can't drive."""
    from vexsim.algorithms.control.base import ChassisGeometry
    from vexsim.calibration.feedforward import characterize

    why = why_not(config)
    if why:
        raise ValueError(why)
    left, right = config.drivetrain.gearing["left"], config.drivetrain.gearing["right"]
    geometry = ChassisGeometry.from_config(config)
    options = {
        "left": ",".join(str(port) for port in left.motors),
        "right": ",".join(str(port) for port in right.motors),
        "cartridge": left.cartridge,
        "track_width": _number(geometry.track_width_in),
        "wheel_diameter": _number(geometry.wheel_diameter_in),
        "rpm": _number(left.motor_free_rpm * left.speed_ratio),
    }
    if left.motors_5_5w or right.motors_5_5w:
        # The host knows every motor's physical gearing. Both LemLib and Motions
        # convert each motor to wheel revolutions before taking the mean.
        options["motors_5_5w"] = ",".join(
            str(abs(port)) for group in (left, right) for port in group.motors_5_5w
        )
    vertical, horizontal = [], []
    for sensor in config.sensors:
        if sensor.type == "imu" and "imu" not in options:
            options["imu"] = str(sensor.port)
        wheel = getattr(sensor, "tracking_wheel", None)
        if wheel is None:
            continue
        # LemLib's offsets: a vertical wheel's to the right, a horizontal one's forwards
        across = _near(wheel.heading_deg, 90) or _near(wheel.heading_deg, 270)
        backwards = _near(wheel.heading_deg, 180) or _near(wheel.heading_deg, 270)
        port = -sensor.port if sensor.reversed != backwards else sensor.port
        offset = wheel.pos_in[0] if across else -wheel.pos_in[1]
        entry = f"{port},{_number(wheel.diameter_in)},{_number(offset)}"
        (horizontal if across else vertical).append(entry)
    if vertical:
        options["vertical"] = "|".join(vertical[:2])
    if horizontal:
        options["horizontal"] = "|".join(horizontal[:2])
    model = characterize(config)
    for key, name in DRIVE_FIELDS.items():
        options[name] = _number(getattr(model, key))
    return options


def check_options(options: dict[str, Any]) -> list[str]:
    """Problems with a scenario's options for this kind."""
    problems = []
    known = (*OPTIONS, *DRIVE_FIELDS.values())
    for key, value in options.items():
        if key not in known:
            problems.append(f"{KIND} has no option {key!r} (its options: {', '.join(known)})")
        elif key == "brake" and value not in BRAKES:
            problems.append(f"brake must be one of {', '.join(BRAKES)}, got {value!r}")
        elif key == "odometry" and value not in ODOMETRY:
            problems.append(f"odometry must be one of {', '.join(ODOMETRY)}, got {value!r}")
        elif key in ("c2", "ltv"):
            if not isinstance(value, bool):
                problems.append(f"{key} must be a boolean")
        elif key not in ("brake", "odometry") and not (
            isinstance(value, int | float) and not isinstance(value, bool) and math.isfinite(value)
        ):
            problems.append(f"{key} must be a number, got {value!r}")
        elif key in ("b", "b_bar", "zeta", "maxLateralAccel", "maxVolts") and value <= 0:
            problems.append(f"{key} must be positive")
        elif key == "maxVolts" and value > 12:
            problems.append("maxVolts must be at most 12 V")
        elif key == "split" and (not isinstance(value, int) or value < 1):
            problems.append("split must be a positive waypoint index")
        elif key == "endVelocity" and (value < 0 or "split" not in options):
            problems.append("endVelocity requires a split and a nonnegative speed")
    if "b" in options and "b_bar" in options:
        problems.append("give b or b_bar, not both")
    return problems
