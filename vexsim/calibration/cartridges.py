"""Whether the brain counted a log's drive motors by the cartridges the robot config gives them.

A brain works out a motor's speed and travel by the cartridge its code told it. Until it's told,
it takes a motor for a green one, so a blue motor reads a third of its speed, and a red one twice.
(Calibration programs from before December 26, 2026 didn't tell it.) A fit of such a log finds
wheels, friction and a drive model that are as far off.

Two things say how a motor was counted:

- its voltage and current, which give its speed by the motor model, whatever the robot weighs or
  drags (``speed_shares``): in any log in which the motors drive;
- the lane, in a push by hand (``travel_shares``), through the drive's gear ratio and wheels.

So where the first is right and the second is off, the brain counted well, and it's the config's
gear ratio, wheel size or cartridges that aren't the robot's.
"""

from __future__ import annotations

import math
from collections.abc import Collection, Sequence
from statistics import median
from typing import TYPE_CHECKING

import numpy as np

from vexsim.calibration.fit import rated_rpm
from vexsim.physics.kinematics import DriveKinematics
from vexsim.physics.motor import MotorSpec
from vexsim.units import in_to_m
from vexsim.v5 import CARTRIDGE_FREE_RPM

if TYPE_CHECKING:
    from vexsim.calibration.log import RobotLog
    from vexsim.calibration.session import Run
    from vexsim.config.robot import RobotConfig

UNTOLD_RPM = 200  # what a brain takes a motor for until it's told: a green one
# Counted right, a motor's speed is 0.89 times what its voltage and current give, or more: up to
# 1.4, over the example robots with little drag or a lot, a weak battery, hard launches, and
# motors 12% faster or slower; and 1.7 on the inside of an arc, where the robot drives it on.
# Taken for green, a blue one's is a third of that, and a red one's twice.
SLOW, FAST = 0.6, 1.5
DRIVEN = 0.15  # below this share of its rated speed, a motor's own friction blurs what they give
LIMITED = 0.9  # and near this share of its current limit, it doesn't get the voltage it's given
SLOWING = 0.003  # losing this share of its rated speed in 10 ms, it brakes (a current has no sign)
ROWS = 20  # fewer rows (10 ms each) than this say nothing
OFF = 1.4  # a push's turns off by this factor: neither worn wheels nor a lane lined up by eye


def speed_shares(config: RobotConfig, log: RobotLog) -> dict[int, float]:
    """Each 11 W drive motor's logged speed as a share of what its voltage and current give by the
    config's cartridge, by its (raw) port: about 1, if the brain counted by that one. Only the
    motors that the log drives long enough to tell. (By vexsim's own motor, not the config's
    overrides: a config calibrated from miscounted logs has a motor as slow as they say.)"""
    spec = MotorSpec()
    fastest = spec.natural_free_rpm / 100  # of its rated speed
    rated = rated_rpm(config)
    shares = {}
    for port in _eleven_watt(config):
        if any(f"m{port}_{name}" not in log for name in ("rpm", "mv", "ma")):
            continue
        rpm, mv, ma = (np.nan_to_num(log[f"m{port}_{name}"]) for name in ("rpm", "mv", "ma"))
        volts = np.abs(mv) / 1000 / spec.reference_voltage_v
        amps = np.abs(ma) / 1000 / spec.natural_stall_current_a
        gives = fastest * (volts - amps)
        speed = np.abs(rpm) / rated[port]
        driven = (gives > DRIVEN) & (rpm * mv > 0) & (_change(speed) > -SLOWING)
        driven &= np.abs(ma) / 1000 < LIMITED * spec.current_limit_a
        if driven.sum() >= ROWS:
            shares[port] = float(np.median(speed[driven] / gives[driven]))
    return shares


def _change(speed: np.ndarray, over: int = 5) -> np.ndarray:
    """How a speed changes from one row to the next, over a few of them: a reading is noisy."""
    if len(speed) <= 2 * over:
        return np.zeros(len(speed))
    padded = np.pad(speed, over, mode="edge")
    return (padded[2 * over :] - padded[: -2 * over]) / (2 * over)


def travel_shares(config: RobotConfig, log: RobotLog) -> dict[int, float]:
    """In a push by hand, each drive motor's turns as a share of those the lane's length takes by
    the config's gear ratio and wheels, by its (raw) port. (Not those of an H-drive's strafing
    motor, which a push doesn't turn.)"""
    rows = DriveKinematics.from_config(config).matrix
    length = in_to_m(float(log.info["length_in"]))
    shares = {}
    for gear, (forward, *_) in zip(config.drivetrain.gearing.values(), rows, strict=True):
        for port in map(abs, gear.motors):
            takes = math.degrees(abs(forward)) * gear.motor_gear(port) * length
            if takes < 1e-3 or f"m{port}_deg" not in log:
                continue
            at = log[f"m{port}_deg"]
            at = at[np.isfinite(at)]
            turned = float(np.abs(at - at[0]).max()) if len(at) else 0.0
            if turned > 0:
                shares[port] = turned / takes
    return shares


def miscounted(config: RobotConfig, log: RobotLog) -> dict[int, float]:
    """The motors that the brain didn't count by the config's cartridges in a log, each with the
    share of its speed that it read."""
    rated = rated_rpm(config)
    colors: dict[float, dict[int, float]] = {}
    for port, share in speed_shares(config, log).items():
        colors.setdefault(rated[port], {})[port] = share
    off = {}
    for rpm, shares in colors.items():
        if rpm > min(CARTRIDGE_FREE_RPM.values()):  # (no cartridge is slower than a red one)
            off |= {port: share for port, share in shares.items() if share < SLOW}
        # nor faster than a blue one. The robot can drive one side of its motors on faster than
        # they'd go, but not all of them
        if rpm < max(CARTRIDGE_FREE_RPM.values()) and min(shares.values()) > FAST:
            off |= shares
    return off


def why_not_log(config: RobotConfig, log: RobotLog) -> str | None:
    """Why one log can't be fitted (the brain counted its motors by other cartridges), or None."""
    off = miscounted(config, log)
    if not off:
        return None
    taken = " It takes a motor for a green one until it's told." if _untold(config, off) else ""
    return (
        f"in this log, {_read(off)} that their voltage and current give, so the brain counted by "
        f"another cartridge than the config's.{taken} Have the code that makes the log tell it "
        "(a calibration program or routine from before December 26, 2026 didn't: write it again), "
        "and drive it again. Or correct the cartridge in the config, if that's what is wrong"
    )


def why_not_session(
    config: RobotConfig,
    logs: Sequence[tuple[Run, RobotLog]],
    pushes: Sequence[tuple[Run, RobotLog]],
) -> str | None:
    """Why a session's logs can't be fitted, or None. ``logs``: those the fit goes by, in the
    order they were made; ``pushes``: the ones among them it takes the wheels from."""
    off: dict[int, float] = {}
    wrong: list[bool | None] = []  # of each log; None: it can't tell, as a push can't
    for _, log in logs:
        found = miscounted(config, log)
        off |= found
        wrong.append(bool(found) if speed_shares(config, log) else None)
    if not off:
        return _why_not_push(config, pushes, counted=False in wrong)
    program = (
        "an older calibration program, which didn't tell the brain about blue and red cartridges"
        if _untold(config, off)
        else "a program written for other cartridges than the config's"
    )
    if False not in wrong:
        return (
            f"the session's logs are from {program}: {_read(off)} they had. Write the program "
            "again, put it on the robot, and run the session again, into a folder of its own"
        )
    # one that can't tell is from the program of the next one that can (or, at the end, the last)
    then = next(w for w in reversed(wrong) if w is not None)
    for k in reversed(range(len(wrong))):
        then = wrong[k] = then if wrong[k] is None else wrong[k]
    at = [k for k, is_wrong in enumerate(wrong) if is_wrong]
    old = [logs[k][0].file for k in at]
    named = _files(old, together=at[-1] - at[0] == len(at) - 1)
    return (
        f"the session has logs of two programs, which can't be fitted together. In {named}, "
        f"{_read(off)} they had: they're from {program}. Leave them out (untick them on the app's "
        "page, or set use: false in session.yaml), or collect the newer ones into a session of "
        "their own"
    )


def _why_not_push(config: RobotConfig, pushes, *, counted: bool) -> str | None:
    """Why the pushes don't fit the config's gear ratio and wheels, or None. ``counted``: other
    logs say that the brain counted by the config's cartridges."""
    off: dict[int, float] = {}
    for _, log in pushes:
        shares = travel_shares(config, log)
        off |= {port: s for port, s in shares.items() if max(s, 1 / s) > OFF}
    if not off:
        return None
    share = median(off.values())
    good = ", though the brain counted them by the config's cartridges" if counted else ""
    said = (
        f"in the push, {_motors(off)} turned {share:.2f} times what the lane's length takes{good}"
    )
    # (cartridges are 2, 3 or 6 times apart, and a 5.5 W motor has none to be wrong)
    apart = any(abs(math.log(share * factor)) < 0.1 for factor in (1 / 6, 1 / 3, 1 / 2, 2, 3, 6))
    if apart and set(off) <= set(_eleven_watt(config)):
        return (
            f"{said}. Check which cartridges those motors really have. If they aren't the "
            "config's, correct it, write the program again, and run the session again. If they "
            "are, check the drive's gear ratio and wheel size in the config (once they're right, "
            "the same logs can be fitted), and that the robot was pushed the whole lane"
        )
    return (
        f"{said}. Check the drive's gear ratio and wheel size in the config: once they're right, "
        "the same logs can be fitted. If they are already, check that the robot was pushed the "
        "whole lane, and which cartridges its motors really have"
    )


def _eleven_watt(config: RobotConfig) -> list[int]:
    return [
        abs(port)
        for gear in config.drivetrain.gearing.values()
        for port in gear.motors
        if gear.motor_cartridge(port) != "5.5w"
    ]


def _untold(config: RobotConfig, off: dict[int, float]) -> bool:
    """Whether motors read what they do when the brain takes them for green ones."""
    green = {port: UNTOLD_RPM / rpm for port, rpm in rated_rpm(config).items()}
    return all(abs(math.log(share / green[port])) < 0.35 for port, share in off.items())


def _motors(ports: Collection[int]) -> str:
    *others, last = (str(port) for port in sorted(ports))
    return f"motors {', '.join(others)} and {last}" if others else f"motor {last}"


def _read(off: dict[int, float]) -> str:
    return f"{_motors(off)} read {median(off.values()):.2f} times the speed"


def _files(files: list[str], *, together: bool) -> str:
    if len(files) > 5 and together:
        return f"the {len(files)} logs from {files[0]} to {files[-1]}"
    return ", ".join(files)
