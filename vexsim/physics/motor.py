"""V5 Smart Motor models: the 11W motor, and the 5.5W one.

Electrical model at the motor core (before the gear cartridge). Winding
inductance is neglected; its time constant is far below the 1 ms step.

    I = (V - ke * w_core) / R          clamped to +/- the effective current limit
    torque_core = kt * I - friction(w_core)
    torque_out  = G * torque_core,     w_core = G * w_out

G is the cartridge ratio: red 36, green 18, blue 6. kt and ke are fitted
separately, so kt also absorbs gearbox efficiency.

The constants are fitted to the motor's natural (uncapped) torque-speed line
at 12.8 V. The firmware then caps velocity commands at the rated speed
(100/200/600 rpm) and limits current to 2.5 A. Together these reproduce VEX's
published curve: rated speed is held up to about a third of stall torque,
2.1 N*m at the current limit (red cartridge), and roughly 12.7 W peak power.
Parameter sources and which values are estimates: docs/models.md.

The 5.5W motor (``cartridge "5.5w"``) is the same model with its own numbers
(``Motor55Spec``): a fixed 200 rpm output, the same 2.5 A limit, and a drive
held to 8 V whatever the battery, as VEX made it for its EXP system's battery.

All quantities are SI and refer to the output shaft unless named *_core.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Any, ClassVar

from vexsim.physics.power import IdealSupply, Supply
from vexsim.physics.thermal import MotorThermal, Thermal55Spec, ThermalSpec
from vexsim.units import rpm_to_rad_s
from vexsim.v5 import CARTRIDGE_FREE_RPM

# The core's turns per output turn. The 5.5W motor has no cartridge: its fixed gearing gives
# 200 rpm, and the firmware treats it as green's (18:1, 900 ticks a turn).
CARTRIDGE_RATIO = {"red": 36, "green": 18, "blue": 6, "5.5w": 18}

# What a motor does when code commands it 0 V (move(0), move_voltage(0)), as
# ``motor.zero_voltage`` says. Nobody has measured it (docs/models.md):
#   brake_mode  stops as its brake mode says, HOLD holding (vexsim's assumption, the default)
#   no_hold     stops as its brake mode says, but HOLD only brakes
#   short       brakes, whatever its brake mode
#   coast       coasts, whatever its brake mode
# brake() and move_velocity(0) always stop as the brake mode says, as PROS documents.
ZERO_VOLTAGE = ("brake_mode", "no_hold", "short", "coast")
# Where HOLD holds, as ``motor.hold_target`` says:
#   command  where the motor was when it was stopped, pulling back to it (the default)
#   rest     where it comes to rest, braking until then
HOLD_TARGET = ("command", "rest")
# "rest": its speed estimate below this share of its rated speed
REST_SPEED = 0.01


def zero_volt_note(port: int, spec: MotorSpec) -> str:
    """What a run's console says the first time its code tells a motor in HOLD 0 V."""
    rule, at_rest = spec.zero_voltage, spec.hold_target == "rest"
    does = {
        "brake_mode": "brakes it, then holds it where it comes to rest"
        if at_rest
        else "holds it where it was when told, pulling it back there",
        "no_hold": "brakes it without holding",
        "short": "brakes it without holding",
        "coast": "lets it coast",
    }[rule]
    return (
        f"port {port} told 0 V in HOLD: vexsim {does} ({spec.group}.zero_voltage: {rule}"
        f"{', hold_target: rest' if at_rest else ''}). What a real motor does isn't measured "
        "(docs/models.md)"
    )


@dataclass(frozen=True)
class MotorSpec:
    """Characteristics of the V5 11W motor. Output-side values are for the red cartridge."""

    reference_ratio: ClassVar[int] = 36  # the output its output-side values are at (red's)
    group: ClassVar[str] = "motor"  # its overrides' group

    reference_voltage_v: float = 12.8  # V5 battery nominal; the curve fit assumes it
    natural_free_rpm: float = 121.0  # uncapped free speed at reference voltage (fit)
    natural_stall_torque_nm: float = 3.99  # uncapped stall torque (fit)
    natural_stall_current_a: float = 4.69  # uncapped stall current (fit)
    free_current_a: float = 0.15  # no-load current (assumption)
    coulomb_fraction: float = 0.3  # share of no-load friction that is Coulomb (assumption)
    current_limit_a: float = 2.5  # firmware default and maximum
    max_command_v: float = 12.0  # move_voltage range is +/-12000 mV
    rotor_inertia_kgm2: float = 2.0e-6  # motor core, before the cartridge (estimate)
    friction_smoothing_rad_s: float = 2.0  # motor core; width of the Coulomb tanh
    velocity_kp: float = 2.0  # internal velocity loop, in units of ke
    velocity_ki: float = 20.0  # 1/s, in units of ke
    velocity_filter_s: float = 0.002  # velocity estimate low-pass time constant
    integral_gate: float = 0.25  # integrate only below this accel, in rated speeds per second
    position_kp: float = 15.0  # 1/s: position error (rad) -> velocity target (rad/s)
    # Voltage commands held to this fraction of the rated speed, as a firmware that caps
    # them would (0: not capped). A free spin at 12 V tells: capped motors stop at rated speed.
    voltage_cap: float = 0.0
    # How long a command (to move or stop, a brake mode, a current limit) takes to act, in
    # whole ms
    command_latency_ms: float = 0.0
    # The most voltage the motor puts on its windings, whatever the battery gives and the
    # command asks (inf: the battery's)
    max_drive_v: float = math.inf
    # What 0 V does, and where HOLD holds (ZERO_VOLTAGE, HOLD_TARGET)
    zero_voltage: str = "brake_mode"
    hold_target: str = "command"

    # its settings that are one of a few words, not a number: what each can be
    choices: ClassVar[dict[str, tuple[str, ...]]] = {
        "zero_voltage": ZERO_VOLTAGE,
        "hold_target": HOLD_TARGET,
    }
    whole: ClassVar[tuple[str, ...]] = ("command_latency_ms",)  # and those in whole numbers

    def __post_init__(self) -> None:
        group = self.group
        for name, allowed in self.choices.items():
            if getattr(self, name) not in allowed:
                words = ", ".join(allowed)
                raise ValueError(
                    f"{group}.{name} must be one of {words}, got {getattr(self, name)!r}"
                )
        for name, value in vars(self).items():
            if (
                name in ("coulomb_fraction", "voltage_cap", "max_drive_v", "command_latency_ms")
                or name in self.choices
            ):
                continue
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{group}.{name} must be positive, got {value}")
        delay = self.command_latency_ms
        if not (math.isfinite(delay) and delay >= 0 and delay == round(delay)):
            raise ValueError(f"{group}.command_latency_ms must be a nonnegative whole number")
        if not 0.0 <= self.coulomb_fraction <= 1.0:
            raise ValueError(f"{group}.coulomb_fraction must be in [0, 1]")
        if self.free_current_a >= self.natural_stall_current_a:
            raise ValueError(f"{group}.free_current_a must be below natural_stall_current_a")
        if self.current_limit_a > self.natural_stall_current_a:
            raise ValueError(f"{group}.current_limit_a cannot exceed natural_stall_current_a")
        if not (math.isfinite(self.voltage_cap) and self.voltage_cap >= 0):
            raise ValueError(f"{group}.voltage_cap must be 0 (no cap) or more")
        if not (self.max_drive_v > 0) or math.isnan(self.max_drive_v):
            raise ValueError(f"{group}.max_drive_v must be positive (inf: the battery's)")


@dataclass(frozen=True)
class Motor55Spec(MotorSpec):
    """Characteristics of the V5 5.5W motor. Output-side values are at its fixed 200 rpm.

    Fitted to what's been measured of it, and to VEX's curve where nothing has (sources in
    docs/models.md): voltage commands spin it free at about 150% of its rated speed; it
    peaks at 5.0 W; it holds 0.47 N*m at the 2.5 A limit. Its drive is held to 8 V: it was
    made for VEX EXP's 7.2 V battery, so any command from 8 to 12 V gives the same.
    """

    reference_ratio: ClassVar[int] = 18  # its fixed gearing, as the firmware has it (green's)
    group: ClassVar[str] = "motor_5_5w"

    reference_voltage_v: float = 8.0  # its drive's limit: the fit is at full drive
    natural_free_rpm: float = 300.0  # 150% of rated (measured)
    natural_stall_torque_nm: float = 0.637  # so that it peaks at 5.0 W (measured)
    natural_stall_current_a: float = 3.433  # so that 2.5 A gives 0.47 N*m (measured)
    rotor_inertia_kgm2: float = 1.0e-6  # half the 11W motor's (estimate)
    max_drive_v: float = 8.0


@dataclass(frozen=True)
class CoreConstants:
    """Electrical and friction constants of the motor core, derived from a MotorSpec."""

    resistance_ohm: float
    kt: float  # N*m/A
    ke: float  # V/(rad/s)
    coulomb_nm: float
    viscous_nm_s: float
    smoothing_rad_s: float
    rotor_inertia_kgm2: float

    @classmethod
    def from_spec(cls, spec: MotorSpec) -> CoreConstants:
        # Natural line at the reference voltage, referred to the core:
        #   stall: kt*I_s - coulomb = T_s,  I_s = V/R
        #   free:  kt*I_f = coulomb + viscous*w_f,  I_f = (V - ke*w_f)/R
        stall_torque = spec.natural_stall_torque_nm / spec.reference_ratio
        free_speed = rpm_to_rad_s(spec.natural_free_rpm) * spec.reference_ratio
        stall_current = spec.natural_stall_current_a
        free_current = spec.free_current_a
        c = spec.coulomb_fraction

        kt = stall_torque / (stall_current - c * free_current)
        no_load_torque = kt * free_current
        resistance = spec.reference_voltage_v / stall_current
        return cls(
            resistance_ohm=resistance,
            kt=kt,
            ke=(spec.reference_voltage_v - resistance * free_current) / free_speed,
            coulomb_nm=c * no_load_torque,
            viscous_nm_s=(1.0 - c) * no_load_torque / free_speed,
            smoothing_rad_s=spec.friction_smoothing_rad_s,
            rotor_inertia_kgm2=spec.rotor_inertia_kgm2,
        )

    def friction(self, w_core: float) -> float:
        return (
            self.coulomb_nm * math.tanh(w_core / self.smoothing_rad_s) + self.viscous_nm_s * w_core
        )


class BrakeMode(Enum):
    COAST = "coast"  # windings open: spins down on friction alone
    BRAKE = "brake"  # windings shorted: back-EMF brakes the motor
    HOLD = "hold"  # closed-loop hold of the position where it stopped


class ControlMode(Enum):
    STOPPED = "stopped"
    VOLTAGE = "voltage"
    VELOCITY = "velocity"
    POSITION = "position"


class V5Motor:
    """One V5 motor, 11W or 5.5W: firmware control loops, current limiting, thermal derating.

    The owner integrates the shaft dynamics. Each tick it calls
    ``update(omega, dt)`` with the output shaft speed and applies the returned
    torque. ``reflected_inertia_kgm2`` gives the rotor inertia seen at the
    output, which must be added to the driven load.
    """

    def __init__(
        self,
        cartridge: str = "green",
        *,
        spec: MotorSpec | None = None,
        thermal: ThermalSpec | None = None,
        supply: Supply | None = None,
    ):
        if cartridge not in CARTRIDGE_RATIO:
            raise ValueError(
                f"cartridge must be one of {sorted(CARTRIDGE_RATIO)}, got {cartridge!r}"
            )
        small = cartridge == "5.5w"
        self.spec = spec or (Motor55Spec() if small else MotorSpec())
        self.core = CoreConstants.from_spec(self.spec)
        self.cartridge = cartridge
        self.rated_power_w = 5.5 if small else 11.0
        self.ratio = CARTRIDGE_RATIO[cartridge]
        self.rated_speed = rpm_to_rad_s(CARTRIDGE_FREE_RPM[cartridge])
        # Its shaft's speed for a unit of its group's or mechanism's: 1, or for a 5.5W motor
        # among faster cartridges' motors, geared to turn it as fast at its rated speed as
        # they do at theirs (a third among blue ones). Set by the robot.
        self.gear = 1.0
        self.thermal = MotorThermal(thermal or (Thermal55Spec() if small else None))
        self.supply: Supply = supply or IdealSupply(self.spec.reference_voltage_v)
        self.supply_current_cap = math.inf  # set by PowerSystem when the brain shares current

        self._delay_us = int(self.spec.command_latency_ms) * 1000
        self._commands: deque = deque()
        self._clock_us = 0
        self._managed_clock = False
        self._brake_mode = BrakeMode.COAST  # PROS default
        self._current_limit = self.spec.current_limit_a
        self._mode = ControlMode.STOPPED
        self._voltage_cmd = 0.0
        self._velocity_cmd = 0.0
        self._position_cmd = 0.0
        self._max_speed = self.rated_speed
        self._hold_target = 0.0
        # Stopped by a 0 V command (it then stops as motor.zero_voltage says), or by brake(),
        # move_velocity(0) or field control (as its brake mode says)
        self._zero_volt_stop = False
        self._hold_pending = False  # hold_target "rest": braking until it comes to rest
        self._integral_v = 0.0
        self._velocity_est = 0.0
        self._accel_est = 0.0

        # State after the latest update()
        self.position = 0.0  # rad, integrated from the shaft speed (internal encoder)
        self.velocity = 0.0  # rad/s, true shaft speed
        self.current = 0.0  # A
        self.voltage = 0.0  # V applied to the windings
        self.torque = 0.0  # N*m at the output shaft
        self.power_in = 0.0  # W drawn from the supply (negative when regenerating)
        self.current_limited = False

    # --- configuration -----------------------------------------------------------

    @property
    def brake_mode(self) -> BrakeMode:
        """As the code last set it, though it may not have reached the motor yet."""
        return self._last_sent(self._set_brake_mode, self._brake_mode)

    @brake_mode.setter
    def brake_mode(self, mode: BrakeMode) -> None:
        self._send(self._set_brake_mode, BrakeMode(mode))

    def _set_brake_mode(self, mode: BrakeMode) -> None:
        if mode is BrakeMode.HOLD and self._brake_mode is not BrakeMode.HOLD:
            self._hold_target = self.position
            self._hold_pending = self.spec.hold_target == "rest"
            self._integral_v = 0.0
        self._brake_mode = mode

    @property
    def stopping(self) -> BrakeMode:
        """How it stops while stopped: as its brake mode says, but after a 0 V command as
        ``motor.zero_voltage`` says."""
        mode = self._brake_mode
        if not self._zero_volt_stop:
            return mode
        rule = self.spec.zero_voltage
        if rule == "no_hold":
            return BrakeMode.BRAKE if mode is BrakeMode.HOLD else mode
        if rule == "short":
            return BrakeMode.BRAKE
        if rule == "coast":
            return BrakeMode.COAST
        return mode

    @property
    def current_limit_a(self) -> float:
        """As the code last set it, as ``brake_mode`` is."""
        return self._last_sent(self._set_current_limit, self._current_limit)

    @current_limit_a.setter
    def current_limit_a(self, amps: float) -> None:
        self._send(self._set_current_limit, min(max(amps, 0.0), self.spec.current_limit_a))

    def _set_current_limit(self, amps: float) -> None:
        self._current_limit = amps

    @property
    def effective_current_limit_a(self) -> float:
        """User limit, brain sharing, and thermal derating combined."""
        return min(self._current_limit, self.supply_current_cap) * self.thermal.derate_factor

    # --- commands (PROS move_* semantics; a zero command stops with the brake mode) ---

    def _send(self, apply: Callable, *args) -> None:
        """A command on its way to the motor: they get there in the order they're sent, each
        ``command_latency_ms`` later."""
        if self._delay_us:
            self._commands.append((self._clock_us + self._delay_us, apply, args))
        else:
            apply(*args)

    def _last_sent(self, kind: Callable, now: Any) -> Any:
        """The latest command of a kind still on its way, or ``now`` if none is."""
        return next((args[0] for _, fn, args in reversed(self._commands) if fn == kind), now)

    def advance_commands(self, dt: float) -> None:
        # Service the queue at the beginning of each physics step, before either
        # implementation reads the motor state. Preserve ordering within a tick.
        while self._commands and self._commands[0][0] <= self._clock_us:
            _, apply, args = self._commands.popleft()
            apply(*args)
        self._clock_us += round(dt * 1e6)

    def disable(self) -> None:
        """Field disable is immediate. No stale command to move may survive it (a brake mode or
        a current limit does, as one sent while the robot is disabled works)."""
        moves = (self._voltage, self._velocity, self._position)
        self._commands = deque(sent for sent in self._commands if sent[1] not in moves)
        self._stop(zero_volts=False)

    def set_voltage(self, volts: float) -> None:
        self._send(self._voltage, volts)

    def _voltage(self, volts: float) -> None:
        if volts == 0:
            self._stop(zero_volts=True)
            return
        limit = self.spec.max_command_v
        self._enter(ControlMode.VOLTAGE)
        self._voltage_cmd = min(max(volts, -limit), limit)

    def set_velocity(self, rad_s: float) -> None:
        self._send(self._velocity, rad_s)

    def _velocity(self, rad_s: float) -> None:
        if rad_s == 0:
            self._stop(zero_volts=False)
            return
        self._enter(ControlMode.VELOCITY)
        self._velocity_cmd = min(max(rad_s, -self.rated_speed), self.rated_speed)

    def set_position(self, target_rad: float, max_speed: float | None = None) -> None:
        self._send(self._position, target_rad, max_speed)

    def _position(self, target_rad: float, max_speed: float | None) -> None:
        self._enter(ControlMode.POSITION)
        self._position_cmd = target_rad
        cap = self.rated_speed if max_speed is None else abs(max_speed)
        self._max_speed = min(cap, self.rated_speed)

    def stop(self) -> None:
        """Stop in the selected brake mode."""
        self.set_velocity(0.0)

    def _stop(self, zero_volts: bool) -> None:
        stopped = self._mode is ControlMode.STOPPED
        held = stopped and self.stopping is BrakeMode.HOLD
        self._zero_volt_stop = zero_volts
        # HOLD holds from when it starts holding: the stop, or a stop that holds after one
        # that didn't (brake() after move(0) when 0 V doesn't hold)
        if not stopped or (not held and self.stopping is BrakeMode.HOLD):
            self._hold_target = self.position
            self._hold_pending = self.spec.hold_target == "rest"
            if stopped:
                self._integral_v = 0.0
        self._enter(ControlMode.STOPPED)

    def _enter(self, mode: ControlMode) -> None:
        if mode is not self._mode:
            self._integral_v = 0.0
            self._mode = mode

    # --- readouts ------------------------------------------------------------------

    @property
    def mode(self) -> ControlMode:
        return self._mode

    @property
    def at_limit(self) -> bool:
        """Whether it was giving all it can: held to its current limit, told as much as a
        voltage command can ask (12 V), or getting every volt there is for it (the battery's, or
        a 5.5W motor's 8) or less than it was told (its voltage cap)."""
        if self.current_limited:
            return True
        given = abs(self.voltage) + 0.01
        if self._mode is ControlMode.VOLTAGE:
            told = abs(self._voltage_cmd)
            return told >= self.spec.max_command_v - 0.01 or given < told
        top = min(self.supply.bus_voltage, self.spec.max_drive_v)
        return top > 0 and given >= top

    @property
    def requested(self) -> tuple[ControlMode, float]:
        """Most recent request to move, including commands still travelling to the motor."""
        for _, fn, args in reversed(self._commands):
            if fn == self._voltage:
                return ControlMode.VOLTAGE, args[0]
            if fn == self._velocity:
                return ControlMode.VELOCITY, args[0]
            if fn == self._position:
                return ControlMode.POSITION, args[0]
        return self.mode, self.command

    @property
    def told_zero_volts(self) -> bool:
        """Whether it's stopped by a 0 V command, not by ``brake()``, ``move_velocity(0)`` or
        field control."""
        return self._mode is ControlMode.STOPPED and self._zero_volt_stop

    @property
    def command(self) -> float:
        """The active command: volts (voltage mode), rad/s (velocity), rad (position), else 0."""
        if self._mode is ControlMode.VOLTAGE:
            return self._voltage_cmd
        if self._mode is ControlMode.VELOCITY:
            return self._velocity_cmd
        if self._mode is ControlMode.POSITION:
            return self._position_cmd
        return 0.0

    @property
    def velocity_estimate(self) -> float:
        """Filtered shaft speed, as the motor's own controller (and get_actual_velocity) sees it."""
        return self._velocity_est

    @property
    def temperature_c(self) -> float:
        """Sensor temperature (housing/PCB node)."""
        return self.thermal.housing_c

    @property
    def over_temp(self) -> bool:
        return self.thermal.derate_level > 0

    @property
    def reflected_inertia_kgm2(self) -> float:
        return self.core.rotor_inertia_kgm2 * self.ratio**2

    @property
    def power_out(self) -> float:
        return self.torque * self.velocity

    # --- simulation ----------------------------------------------------------------

    def update(self, omega: float, dt: float) -> float:
        """Advance one step with the output shaft at ``omega`` rad/s. Returns output torque."""
        if self._delay_us and not self._managed_clock:
            self.advance_commands(dt)
        core = self.core
        self.velocity = omega
        self.position += omega * dt
        previous_est = self._velocity_est
        self._velocity_est += (omega - self._velocity_est) * (
            1.0 - math.exp(-dt / self.spec.velocity_filter_s)
        )
        self._accel_est = (self._velocity_est - previous_est) / dt

        w_core = omega * self.ratio
        v_bus = max(self.supply.bus_voltage, 0.0)
        v_drive = min(v_bus, self.spec.max_drive_v)  # a 5.5W motor's 8 V, else the battery's
        limited = False
        if self._mode is ControlMode.STOPPED and self.stopping is BrakeMode.COAST:
            volts, current = 0.0, 0.0
        else:
            volts = min(max(self._drive_voltage(v_drive, dt), -v_drive), v_drive)
            current = (volts - core.ke * w_core) / core.resistance_ohm
            i_limit = self.effective_current_limit_a
            if abs(current) > i_limit:
                current = math.copysign(i_limit, current)
                volts = current * core.resistance_ohm + core.ke * w_core
                limited = True

        self.torque = self.ratio * (core.kt * current - core.friction(w_core))
        self.current, self.voltage, self.current_limited = current, volts, limited
        self.power_in = volts * current
        self.supply.add_load(self.power_in)
        self.thermal.step(current * current * core.resistance_ohm, dt)
        return self.torque

    def _drive_voltage(self, v_bus: float, dt: float) -> float:
        mode = self._mode
        if mode is ControlMode.VOLTAGE:
            cap = self.spec.voltage_cap
            if cap <= 0:
                return self._voltage_cmd
            # Capped: no more than the velocity loop would give to hold the cap's speed.
            held = self._velocity_loop(
                math.copysign(cap * self.rated_speed, self._voltage_cmd), v_bus, dt
            )
            return math.copysign(min(abs(self._voltage_cmd), abs(held)), self._voltage_cmd)
        if mode is ControlMode.VELOCITY:
            return self._velocity_loop(self._velocity_cmd, v_bus, dt)
        if mode is ControlMode.POSITION:
            return self._velocity_loop(
                self._position_loop(self._position_cmd, self._max_speed), v_bus, dt
            )
        if self.stopping is BrakeMode.HOLD:
            if self._hold_pending:  # hold_target "rest"
                if abs(self._velocity_est) > REST_SPEED * self.rated_speed:
                    return 0.0  # braking until it comes to rest
                self._hold_target, self._integral_v = self.position, 0.0
                self._hold_pending = False
            return self._velocity_loop(
                self._position_loop(self._hold_target, self.rated_speed), v_bus, dt
            )
        return 0.0  # BRAKE: windings shorted

    def _position_loop(self, target: float, max_speed: float) -> float:
        speed = self.spec.position_kp * (target - self.position)
        return min(max(speed, -max_speed), max_speed)

    def _velocity_loop(self, target: float, v_bus: float, dt: float) -> float:
        core, spec = self.core, self.spec
        ke_out = core.ke * self.ratio
        error = target - self._velocity_est
        w_target_core = target * self.ratio
        feedforward = (
            core.ke * w_target_core + core.resistance_ohm * core.friction(w_target_core) / core.kt
        )
        command = feedforward + spec.velocity_kp * ke_out * error + self._integral_v

        # The integral only has to reject load torque; feedforward covers the rest. So it
        # integrates near steady state (low acceleration) and never while the output is
        # pinned in the error's direction. Integrating during the approach to a new target
        # would wind up and overshoot, badly so with heavy loads.
        settling = abs(self._accel_est) > spec.integral_gate * self.rated_speed
        voltage_pinned = abs(command) >= v_bus and command * error > 0
        current_pinned = self.current_limited and self.current * error > 0
        if not (settling or voltage_pinned or current_pinned):
            self._integral_v += spec.velocity_ki * ke_out * error * dt
            self._integral_v = min(max(self._integral_v, -v_bus), v_bus)
        return command
