# Physics models

Every parameter below is labeled by where it comes from:
- **VEX**: published by VEX.
- **Fit**: derived from VEX's published curves by community curve-fitting.
- **Community**: reported on the VEX Forum, not official.
- **Estimate**: our assumption.

Estimates are calibration targets for Phase 10. All of them can be changed per robot through `overrides:` in the robot YAML, e.g. `motor.free_current_a: 0.2`. A key is a group and a parameter's name (`motor.`, `battery.`, `wheel.omni.` and so on, then the name in this page's tables); a key vexsim doesn't know is an error, and `vexsim validate-config` then lists the keys its group has.

See [motor timing, heat and hardware calibration](hardware.md) for command latency, sensor phases, initial temperatures and paired voltage-cap comparisons.

## V5 Smart Motor (11W): `vexsim/physics/motor.py`

![Simulated torque, current and power vs. speed, red cartridge](img/motor_curves_red.png)

`vexsim motor-curves --cartridge red --out docs/img/motor_curves_red.png` regenerates this chart. Use `--csv` for the numbers.

### Electrical and mechanical model
The model works at the motor core, before the cartridge. It ignores inductance, because the electrical time constant is far below the 1 ms step.
```
I           = (V - ke * w_core) / R        clamped to the effective current limit
torque_core = kt * I - (coulomb * tanh(w_core / w_s) + viscous * w_core)
torque_out  = G * torque_core,   w_core = G * w_out,   G = 36 / 18 / 6 (red / green / blue)
```
- `kt` and `ke` are fitted separately. `kt` / `ke` ≈ 0.88 absorbs gearbox efficiency.
- The motor reports its electrical draw (`V * I`) to the power system.
- I²R heat goes into the thermal model.

### Calibration targets (red cartridge, output side, 12.8 V)
| Quantity | Value | Source |
|---|---|---|
| Natural (uncapped) free speed | 121 rpm | Fit ([VEX Forum][fit]) |
| Natural stall torque | 3.99 N·m | Fit |
| Natural stall current | 4.69 A | Fit |
| No-load current | 0.15 A | Estimate |
| Coulomb share of no-load friction | 30% | Estimate |
| Current limit | 2.5 A (default and maximum) | VEX / PROS |
| Rotor inertia (core) | 2.0e-6 kg·m² | Estimate |

**Derived constants (core):**
- R = 2.729 Ω
- kt = 0.02386 N·m/A
- ke = 0.02716 V·s/rad
- Coulomb friction 1.07e-3 N·m
- viscous friction 5.5e-6 N·m·s

**Reflected rotor inertia at the output:**
| Cartridge | Inertia |
|---|---|
| red | 2.6e-3 kg·m² |
| green | 6.5e-4 kg·m² |
| blue | 7.2e-5 kg·m² |

### What the fit reproduces (checked in `tests/test_motor.py`)
| VEX statement ([KB][kb]) | Model |
|---|---|
| Stall torque 2.1 N·m (red); 1.05 green, 0.35 blue | 2.15 / 1.07 / 0.36 N·m (within 2.3%) |
| Holds full speed up to ~35% of stall torque | holds 100 rpm up to 0.71 N·m (34%) |
| Peak power ~12.75 W; 11 W+ across ~30% of the speed range | 12.6 W peak; above 11 W across about 30% of the range |
| Free speed is software-limited for motor-to-motor consistency | `move_velocity` capped at 100/200/600 rpm; speed holds on a low battery |

### Firmware behavior modeled
- **Velocity mode (`move_velocity`).** The target is clamped to rated speed. A feedforward plus PI loop runs every step, using a velocity estimate filtered at 2 ms. It can drive up to the full battery voltage, which is what lets it hold rated speed under load.
  - The integral term only accumulates near steady state, while acceleration is below 0.25 rated speeds per second. It only exists to reject load torque, and integrating during the approach would wind up.
  - Result: overshoot ≤ 1.5% and settling in 0.05–0.5 s for drivetrain-like loads (4–40× rotor inertia).
  - A load step of 30% of stall torque recovers fully in about 0.4 s.
  - Gains are an **estimate**; VEX does not publish the internal controller.
- **Voltage mode (`move_voltage`).** Applies the commanded voltage, ±12 V, limited by the battery. By default it is **not speed-capped**, so 12 V spins about 13% past rated speed (113 rpm on the red cartridge).
  - **Unverified**, and the first thing to measure on a real robot (see below).
  - `motor.voltage_cap` holds voltage commands to that fraction of rated speed, as a firmware that caps them would (1.0: rated speed; 0, the default: no cap). The command still sets the voltage, but no more than the velocity loop would apply to hold the cap. A calibration session's free spin tells which a robot does ([calibration.md](calibration.md#collecting-and-fitting-a-session)).
  - The cap is the firmware's, so it's the 5.5 W motors' too, as `zero_voltage`, `hold_target` and `command_latency_ms` are, unless `motor_5_5w.voltage_cap` says otherwise (0: not capped). **A robot file with only `motor.voltage_cap`**, which is what a calibration writes, left its 5.5 W motors uncapped until 24 December 2026. In a capped drive they dragged on the others, at 1.24 A each in the six-bar's free spin, where every motor draws 0.13 A with all of them capped.
- **Position mode and hold.** A position P loop (15 /s) produces a velocity target, which feeds the velocity loop above. `HOLD` captures the position at the moment the motor stops (`motor.hold_target`, below), holds it within 1° under half of stall torque, and springs back after overshooting.
- **Zero commands.** `brake()` and `move_velocity(0)` stop the motor in its brake mode, as the PROS docs say. What `move_voltage(0)` (and `move(0)`) does is an **assumption**: nobody has measured it. What's written leans toward the brake mode not applying at 0 V, which would make every mode stop alike, though nothing says whether alike means coasting or braking:
  - PROS 4's `motors.h` says `move_voltage` "will not respect brake modes", a note added with examples in 2022 that cites no test.
  - PROS's `brake()` is `move_velocity(0)`: the pull request that added it ([purduesigbots/pros#348](https://github.com/purduesigbots/pros/pull/348)) switched it from `move_voltage(0)`.
  - vexide brakes by setting the mode and commanding 0 rpm, and sets coast before every voltage command.
  - LemLib 0.5.6's swings call `brake()` on the side they lock, every loop, so they hold however 0 V behaves.
  - No source says the brake mode applies at 0 V.

  `motor.zero_voltage` sets it:
  - `brake_mode`, the default (what vexsim has always done): as the brake mode says, `HOLD` holding.
  - `no_hold`: as the brake mode says, but `HOLD` only brakes.
  - `short`: brakes, whatever the brake mode.
  - `coast`: coasts, whatever the brake mode.

  `motor.hold_target` says where `HOLD` holds: `command`, the default, where the motor was when it was stopped, pulling it back there; or `rest`, where it comes to rest (its speed estimate under 1% of its rated speed), braking until then. Both are the 5.5 W motor's settings too, unless `motor_5_5w.zero_voltage` or `motor_5_5w.hold_target` say otherwise. Every run and bench prints which it used, a run's record keeps them (the app shows them over the run), and a run's console says so the first time its code tells a motor in `HOLD` 0 V.
  - It matters. Stopped by 0 V from 25 in/s, `full_omni_6m` comes to rest 0.37 in on in `HOLD` (after rolling 0.90 and being pulled back), 2.08 in in `BRAKE` and 6.96 in in `COAST`; from 60 in/s, 4.08, 6.63 and 36.82 in; from 13 in/s, 0.04, 0.85 and 1.95 in; from 8 in/s, 0.02, 0.42 and 0.76 in; from 2 in/s, all three within 0.06 in. Every LemLib 0.5.6 motion ends with `move(0)`, and 1239E's routines set their drive to `HOLD`, so their results assume `HOLD` holds after 0 V. On the team's six-bar, as its LemLib port (no longer in the repository) ran it, every motor coasting at 0 V moved where a run ended by up to 1.8 in with odometry alone, and by up to 35 in with RCL and MCL, by changing which seeds MCL brought back.
  - Under `no_hold`, `HOLD` after 0 V stops as `BRAKE` does, while `brake()` in `HOLD` still holds: pushed with 30 N, it gives way 0.67 in where `BRAKE` gives way 14.6.
  - A robot answers it: stop from 30 in/s by `move_voltage(0)` and by `brake()` in each mode, and push it by hand (the calibration program's T1, [PLAN.md section 20](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824)). The default stays until one has.
- **Brake modes:**
  - `COAST`: windings open, so zero current.
  - `BRAKE`: windings shorted, so back-EMF brakes the motor, with a time constant of about 0.13 s at typical loads.
  - `HOLD`: closed-loop hold of the stopped position.

## V5 Smart Motor (5.5W): the same model, its own numbers
![Simulated torque, current and power vs. speed, the 5.5W motor](img/motor_curves_5_5w.png)

`vexsim motor-curves --cartridge 5.5w --out docs/img/motor_curves_5_5w.png` regenerates this chart.

The smaller V5 motor (VEX 276-4842): half the 11W motor's power, and a fixed 200 rpm output. It takes no cartridges, and the firmware treats it as a green one (18:1, 900 ticks a turn). Configs write it as `cartridge: 5.5w`, or name the 5.5W motors among an 11W cartridge's in `motors_5_5w` ([conventions.md](conventions.md#robot-config-semantics)).

**What's known of it, against the 11W motor** (phase 17's research, [PLAN.md section 19](../PLAN.md#19-the-55-w-motor-phase-17), 2026-11-25):

| | 11W | 5.5W |
|---|---|---|
| Output | 100, 200 or 600 rpm, by cartridge | 200 rpm, fixed ([VEX][p55], [SIGBots wiki][sig]) |
| Power | 11 W continuous; VEX's curve peaks at 11.4 W | 5.5 W continuous; VEX's curve peaks at 6 W near 130 rpm ([KB][kb55]); measured, 5.0 W ([forum][test55]) |
| Torque | 2.1 N·m at stall (red) | 0.5 N·m ([KB][kb55]); VEX's curve: 0.52, flat to 106 rpm, then straight down to 0.2 at 200 rpm; measured, 0.47 at most ([forum][test55]) |
| Current | limited to 2.5 A | the same 2.5 A ([KB][kb55]); "the brain sees no difference" (James Pearman, VEX, [forum][first55]) |
| Voltage | the battery's | held to about 8 V: it was made for VEX EXP's 7.2 V battery, so any command from 8 to 12 V gives the same free speed (VEX staff, [forum][pros55]; vexide's `EXP_MAX_VOLTAGE = 8.0`) |
| Free speed under voltage commands | 121% of rated at 12.8 V (red, the fit above) | about 150% of rated, and its power peaks near 190 rpm, not VEX's 125 ([forum][curves55], measured 2025) |
| Weight | 155 g | 114 g |

**Calibration targets** (output side, at its 8 V drive):

| Quantity | Value | Source |
|---|---|---|
| Natural free speed | 300 rpm | 150% of rated, measured ([forum][curves55]) |
| Natural stall torque | 0.637 N·m | so that it peaks at 5.0 W (measured), at 150 rpm |
| Natural stall current | 3.433 A | so that the 2.5 A limit gives 0.47 N·m (measured) |
| Most voltage on its windings | 8 V | VEX staff on the forum; vexide |
| No-load current, Coulomb share | 0.15 A, 30% | as the 11W motor's (estimates) |
| Rotor inertia (core) | 1.0e-6 kg·m² | half the 11W motor's (estimate) |
| Current limit, control loops | as the 11W motor's | VEX / estimates |

**What it gives** (checked in `tests/test_motor_5_5w.py`): 0.47 N·m at stall and 2.5 A; 5.0 W at 150 rpm; under `move_velocity`, 200 rpm with 0.21 N·m left there (VEX's curve: 0.2); free at 300 rpm under any voltage command from 8 to 12 V, and at 224 rpm under 6 V.

**Not matched:** the measured power peak near 190 rpm. A DC motor's line peaks at half its free speed, and the model doesn't bend it; between 150 and 200 rpm it's within a tenth of the measured power.

**Its heat** (`thermal_5_5w`): nothing published, so the 11W motor's heat capacities scaled by its weight (114/155) and its heat paths by its smaller surface (×1.23): **estimates**. At its current limit it warms a little faster than an 11W motor.

**Among 11W motors.** A 5.5W motor named in a group's or mechanism's `motors_5_5w` is geared to turn it as fast at its 200 rpm as the cartridge's motors turn it at theirs: in a blue 36:48 drive, 2.25:1 up, to the same 450 rpm at the wheels, at a third of the blue motors' speed. That's how a team gears one so it doesn't fight the others; a config can't say another gearing. What follows from it (`tests/test_motor_5_5w.py`):
- A 6-motor blue drive with one 5.5W motor a side has 0.81 of the torque of an all-11W one at a standstill.
- Under velocity commands, both kinds hold their rated speeds (600 and 200 rpm), so the wheels' 450 rpm.
- Under voltage commands (LemLib's `move`), the 5.5W motor, free at 150% of its rated speed, runs the blue motors (113% at 12 V) a little past their free speed: lifted, the drive spins at 705 rpm at the blue motors, against 680 without it, the blue motors held back a little and the 5.5W motor carrying the load. That's the "fighting" teams report heating their 5.5W motors. With `motor.voltage_cap: 1` there's none: both kinds stop at their rated speeds.
- vexsim's own code takes each motor by its gearing. The drive-encoder odometry counts a 5.5W motor's degrees 3 times among blue ones, or a side would read 7/9 of its travel. The Python chassis's velocity mode gives it a third of their rpm: told theirs, it would run into its 200 rpm cap and push against them. A group's rated speed, the shaft speed its velocity commands are in, is the 11W motors'. The calibration counts each motor's speed and travel by its gearing, and its drive model takes a side's voltage from its 11W motors, which get the whole command where the 5.5W motor's drive stops at 8 V.

Overrides: `motor_5_5w.*` and `thermal_5_5w.*`, as `motor.*` and `thermal.*` are the 11W motor's.

## Thermal model and derating: `vexsim/physics/thermal.py`
The model has two nodes:
- **Winding:** I²R heat enters here (heat capacity 12 J/K).
- **Housing/PCB:** where the temperature sensor sits (50 J/K).

Thermal resistances are 1.5 K/W from winding to housing and 4 K/W from housing to ambient, with ambient at 25 °C.

| Behavior | Value | Source |
|---|---|---|
| Derating steps | current × 1/2, 1/4, 1/8, then 0 | Community ([VEX Forum][derate]) |
| First step | 55 °C sensor temperature | Community (observed, not exact) |
| Spacing between steps | 5 °C | Estimate |
| Thermal capacities and resistances | see above | Estimate |
| Sensor reads the PCB / average, with lag | housing node, lagging the winding | Community |

With these values, a fully stalled motor (17 W of heat) reaches the first derating step after about 160 s, then cycles at the 50% step around 55 °C. Cruising unloaded stays near ambient.

## Battery: `vexsim/physics/battery.py`
| Quantity | Value | Source |
|---|---|---|
| Capacity | 1100 mAh | VEX |
| Nominal voltage | 12.8 V (4 LiFePO4 cells in series) | VEX |
| Open-circuit curve | 13.5 V full, 13.1 V at 50%, 12.6 V at 10%, 11.2 V empty | Estimate (generic LiFePO4 shape) |
| Internal resistance (cells + BMS + wiring) | 0.10 Ω | Estimate |

State of charge is tracked by counting charge, and the sim never charges the battery.

## Power distribution: `vexsim/physics/power.py`
- **Bus voltage:** the battery's terminal voltage under the total draw, plus the brain's 0.3 A (**estimate**). Motors see the previous step's bus voltage. That 1 ms lag stands in for bus capacitance and avoids an algebraic loop.
- **Current sharing:** with more than 8 motors plugged in, each motor's current limit becomes 20 A ÷ N. Community-reported ([VEX Forum][share]), not official. A 5.5W motor counts as half of one, as VEXos 1.1.3 counts it ([forum][vexos113]).
- **Regeneration:** a motor generating power can feed other motors on the bus, but never charges the battery.

## Wheel contact: `vexsim/physics/wheel.py`
Each wheel produces three forces. Each is smoothed Coulomb friction, `coeff * N * tanh(x / x_s)`, of one contact velocity:

| Channel | Velocity | Force |
|---|---|---|
| grip (slip) | `s = w_wheel * r * cos(g) - a . v` | along the grip direction `a` (drives the robot) |
| free | `f . v + w_wheel * r * sin(g)` | across it (resists sliding, or turning the rollers) |
| rolling | `w_wheel * r` | resists wheel rotation (coast-down losses) |

- `v` is the ground velocity of the contact point.
- The grip direction `a` is the rolling direction turned by the roller angle `g`. The free direction `f` is `a` turned another 90°.
- Omni and traction wheels have `g = 0`, so `a` is the rolling direction and `f` points along the axle.

**Omni wheels.** The main wheel grips along the rolling direction and the rollers roll freely across it. The two are mechanically separate, so the channels are independent. An omni wheel rolling sideways on its rollers keeps full drive traction, which is how X-drives work.

**Mecanum wheels** are the same with `g = ±45°` (`roller_angle_deg` in the config). A mecanum wheel grips along its ground rollers' axis and rolls freely across it. Driving it pushes the robot diagonally, and four of them in the usual layout add up to driving, strafing or turning.
- Strafing turns every wheel at full speed and the rollers at about 1.4x that, so the rollers' resistance loads the motors. On 12 V the example robot strafes at about 86% of its forward speed.
- Driving straight, the rollers don't turn at all.

**Traction wheels** grip the same in every direction, so their grip and free channels share one friction circle:
```
F = mu * N * tanh(|c| / x_s) * c / |c|,   c = (grip slip, sideways slip)
```
- A wheel sliding sideways (turning scrub) loses drive traction. A wheel spinning in place loses its sideways grip.
- The circle's Jacobian is a symmetric, positive-definite 2x2 block, so the integrator stays stable (see [Robot dynamics](#robot-dynamics-vexsimphysicsrobotpy)).
- A smoothed model creeps slowly under any sideways force below breakaway (about 2 cm/s at 60% of breakaway). Real tires do too, a little.

| Omni parameter (`wheel.omni.*`) | Default | Source |
|---|---|---|
| `longitudinal_mu`: main wheel traction on tiles | 0.9 | Estimate |
| `slip_velocity_m_s`: traction smoothing | 0.03 | Estimate |
| `lateral_mu`: roller friction when sliding sideways | 0.2 | Estimate; **controls drift**. Team 1239E's logs put their robot's at 0.35 to 0.55, by its weight and how much of it the middle wheels carry ([mcl-replay.md](mcl-replay.md#how-far-the-robot-slides)): measure yours |
| `lateral_velocity_m_s`: roller smoothing | 0.02 | Estimate |
| `rolling_resistance`: lumped coast-down loss (foam, bearings, chain) | 0.10 | Estimate, sized so coast mode glides about 5 ft from full speed |
| `mass_kg`: per wheel, for spin inertia | 0.06 | Estimate |

| Traction parameter (`wheel.traction.*`) | Default | Source |
|---|---|---|
| `mu`: tread on tiles, any direction | 1.1 | Estimate |
| `slip_velocity_m_s`: smoothing | 0.03 | Estimate |
| `rolling_resistance` | 0.12 | Estimate (more tread deforms than on an omni) |
| `rolling_velocity_m_s` | 0.02 | Estimate |
| `mass_kg` | 0.07 | Estimate |

| Mecanum parameter (`wheel.mecanum.*`) | Default | Source |
|---|---|---|
| `grip_mu`: roller rubber on tiles, along the roller axes | 0.8 | Estimate |
| `slip_velocity_m_s` | 0.03 | Estimate |
| `roller_mu`: resistance of the free-turning rollers | 0.15 | Estimate; **controls strafe speed and drift** |
| `roller_velocity_m_s` | 0.02 | Estimate |
| `rolling_resistance` | 0.12 | Estimate |
| `rolling_velocity_m_s` | 0.02 | Estimate |
| `mass_kg`: per wheel, rollers included | 0.15 | Estimate |

![True path vs. drive-encoder odometry in a fast arc](img/drift_arc.png)

`vexsim drift examples/robots/full_omni_6m.yaml --out drift.png` regenerates this chart.

**Why omni robots drift.** In a turn the robot needs a sideways force of mass × speed × yaw rate. Only roller friction can supply it, up to `lateral_mu * g` of acceleration (about 2 m/s² by default). Past that the robot slides outward. Each instant the wheels push the robot along its new, rotated heading, and the sideways momentum it already had is only weakly resisted. So a sustained fast arc grows into a wide spiral, and the motors keep feeding it energy. Energy accounting is checked in `tests/test_drive.py`. Drive-encoder odometry sees only wheel rotation, so it believes the robot traced the tight kinematic circle.

**Traction wheels in the middle** (`examples/robots/traction_6m.yaml`) supply that sideways force by grip instead. In the same fast arc the robot's turning radius is about a quarter of the all-omni robot's, close to the kinematic circle. The wheels sit on the turning center line, so turning in place doesn't scrub them. Traction wheels at the corners do scrub. Turning in place then has to slide them sideways, which is slower and draws more current.

**H-drives** strafe with one wheel against the roller friction of all the others. A strafe wheel level with the rest carries a fifth of the weight, and its grip barely beats that friction. That is why real H-drives lower or spring-load the strafe wheel. `examples/robots/hdrive_5m.yaml` lowers it 0.04 in (`drop_in`), at the cost of launch traction on the corner wheels.

## Chassis and normal loads: `vexsim/physics/chassis.py`
- Each wheel sits on a vertical spring under a rigid chassis plane: `chassis.wheel_stiffness_n_per_m`, default 2e4 N/m (an estimate covering the tire and foam).
- Every step the plane is solved so the loads carry the weight and balance the pitch and roll moments of the previous step's ground forces acting below the CG.
- This gives weight transfer, with rear wheels gaining load under acceleration (`sum(N*x) = -h*Fx`), drop-center rocking, and wheel lift-off.
- While all wheels touch the ground the loads are linear in the horizontal force, so that map is precomputed. Lift-off falls back to an active-set solve.

## Robot dynamics: `vexsim/physics/robot.py`
**Degrees of freedom**
- The CG's body-frame velocity and yaw rate: `u, v, w`.
- One shaft speed per gear group. All wheels in a group turn together.

**Contact forces**
- Every contact velocity is a fixed linear function of the velocity vector, `c = C @ qdot`.
- The generalized contact forces are `-C.T @ F(c)`, with Jacobian `-C.T @ D @ C`. `D` is diagonal, except for one 2x2 friction-circle block per traction wheel. That Jacobian is symmetric and dissipative.

**Integration**
- Each 1 ms step solves the linearly implicit Euler update `(M - dt*J) dq = dt*Q`. Tire friction has time constants near 0.15 ms, so a plain explicit step would blow up; this one stays stable with no substeps.
- Motor torques, rotating-frame terms and external forces are explicit.

**Walls:** after each step, the field walls push the footprint (or the shape) back inside ([below](#field-walls-vexsimphysicsfieldpy)).

**Motor direction:** a negative port means the motor's raw positive direction drives its group backward. Group commands apply that sign, as a PROS 4 `MotorGroup` does.

**Two copies of the step.** `Robot._step_python` and the functions it calls are the model. Where there's a C compiler, vexsim compiles a copy of their arithmetic (`vexsim/physics/compiled/step.c`) and uses that: the wheels' loads, the motors, the mechanisms, the contact, the solve, the pose and the battery, on the robot's numbers in a block of memory the Python objects are views of. Walls, game elements and sensors stay in Python. From the same state the two agree on every number to better than one part in 10⁹ (measured: one in 10¹³), and whole runs to a nanometre; the tests step every example robot both ways, and `VEXSIM_STEP=check` compares them at every step of anything. `VEXSIM_STEP=python` keeps to the Python step.

**Speed:** a step of the 6-motor example takes 50 to 85 µs in Python and 2 to 3 µs compiled. With sensors and a program, a simulation runs about 10× faster than real time on the Python step and 50× on the compiled one, on one core.

**What the tests check** (`tests/test_drive.py`):
- top speed matches the gearing within 1%
- launch acceleration is limited by traction (μg), with the wheels spinning
- turning in place matches kinematics within 1%, with the center fixed
- slow arcs follow kinematics, fast arcs drift outward, and drift grows monotonically as roller friction drops
- sideways pushes break away at the roller friction limit
- per drivetrain (`tests/test_drivetrains.py`):
  - an X-drive drives √2 times faster than its wheels' surface speed, and strafes and turns cleanly
  - a mecanum drive strafes the right way, slower than it drives forward
  - an H-drive strafes, and needs its strafe wheel loaded
  - traction wheels drift less, resist sideways pushes, scrub at the corners, and their friction circle's Jacobian matches finite differences
- no energy is created under random commands
- runs are deterministic

## Mechanisms: `vexsim/physics/mechanism.py`
Lifts, intakes and arms: motors that drive something other than the wheels (`mechanisms:` in the robot config, [conventions.md](conventions.md#robot-config-semantics)). Each mechanism is one rotating output (a lift's spool, a roller, an arm's pivot), geared to its motors and integrated at the motor shaft like a gear group:

    J dw/dt = sum of motor torques - G * (load + friction)

- `J` is the motors' rotor inertia plus the load's (`inertia_kgm2`, at the output), and `G` the output speed over the motor speed (`ratio`). A 5.5W motor among an 11W cartridge's motors turns at its own speed for the shaft's (2 among red ones, 1/3 among blue), so its inertia counts by that squared, its torque by that once, and its encoder reads its own shaft.
- `load_torque_nm` is a constant torque pulling the output toward negative angles, such as a lift's weight times its spool radius. It is constant, so an arm whose gravity torque changes with angle is approximated by its average.
- `friction_nm` is Coulomb friction at the output, applied implicitly: a load lighter than the friction stays put, without creeping or chattering at the 1 ms step.
- **Hard stops** (`range_deg`, output degrees from the starting position) end the travel inelastically. A motor pushing into a stop stalls there at its current limit, which is what code that homes a mechanism by driving into a stop relies on. The motors' encoders follow the output, stops included.

The motors are full V5 motors: firmware control loops, brake modes, current limits, thermal derating, and a share of the battery. A mechanism doesn't push the chassis; its mass belongs in the body's. Every mechanism motor is a device on its port, so robot code drives it as on the robot, and telemetry records each output angle (`<name>_deg`).

Not modeled: what a mechanism carries or touches. An intake spins, but picks nothing up.

**What the tests check** (`tests/test_mechanisms.py`):
- a lift raises, holds its height with the hold brake mode, and falls back onto its bottom stop when coasting
- a heavier load raises more slowly
- a mechanism driven into a stop stays there with its motors stalled at the current limit
- the gear ratio sets the output speed
- friction holds a load lighter than itself, and not a heavier one
- mechanism motors are devices and draw from the battery; port conflicts and stops that don't contain the start are config errors

## Field walls: `vexsim/physics/field.py`
The robot's footprint (`body.footprint_in`) collides with the field perimeter (`size_in` in the field config). Each step, after the robot moves:
1. Every footprint corner past a wall is a contact. A robot with a `body.shape` has its corners where its outside edge turns, and each round piece of the edge adds its furthest point toward the wall.
2. **Impulses** on the body settle the contacts, the way rigid-body engines handle hard impacts. A few sweeps (sequential impulses) resolve two or three contacts at once, such as both front corners or a field corner.
   - **Normal:** stop the corner's approach, then bounce it back at `wall_restitution` times the impact speed. Impacts below 5 cm/s don't bounce, so a robot pushed against a wall stays there.
   - **Friction:** oppose the corner's sliding along the wall, up to `wall_friction` times the normal impulse.
3. The robot moves straight back inside the walls, so it never ends a step in a wall. It overlaps a wall by at most one step of travel (about 2 mm at full speed) before the correction.

The impulses act on the body. The wheels follow through tire friction over the next steps, so:
- a robot driving into a wall stalls with its wheels spinning;
- an angled approach rotates the robot flat against the wall, which is what a wall reset relies on.

| Field parameter (`field.*`) | Default | Source |
|---|---|---|
| `wall_restitution`: rebound speed / impact speed | 0.2 | Estimate (aluminum frame on polycarbonate walls) |
| `wall_friction`: robot sliding along a wall | 0.3 | Estimate |

`Simulation` adds the walls of its field config; pass `walls=False` for an endless floor. `vexsim drift` and `vexsim odometry` run without walls.

**What the tests check** (`tests/test_walls.py`):
- a head-on hit stops flush with the wall, overlapping it by under 2 mm, with the wheels spinning
- approaches at 5° to 30° square up to within 0.5°
- a field corner contains the robot
- bounces follow `wall_restitution`, and slow touches don't bounce
- wall friction slows sliding along a wall
- away from the walls, the physics is exactly unchanged

## Game elements: `vexsim/physics/arena.py`
A field config can list elements ([conventions.md](conventions.md#field-elements)):
- **Obstacles** are fixed rectangles, circles and convex polygons: goals, barriers, loaders. Each is a band between its `bottom_in` (0: the floor) and its `height_in`, so a real object is a few of them: a goal's base and its tiers, a loader's tube above its open bottom, a cup with a pin standing in it.
- **Pieces** are discs that slide on the tiles: balls, rings and cylinders, by their outer diameter. Each has a mass, a ground friction coefficient and a restitution.

**The robot and obstacles.** The footprint collides with obstacles as with the walls, using the same impulses (`field.wall_restitution`, `field.wall_friction`). Collisions are in plan: every solid obstacle counts, whatever its bottom and top. A polygon collides as a rectangle does, by its corners and edges (a rectangle is the polygon of its four corners, and the tests hold the two to the same run). An obstacle that lies inside another in plan (a goal's upper tiers, inside its base) is left out of the robot's and the pieces' checks: nothing reaches it without reaching the outer one first, so a field of tiers runs exactly as one of the bases alone. A contact is any of:
- a footprint corner inside an obstacle;
- an obstacle corner inside the footprint;
- the footprint's nearest point to a circle.

So the robot stops flush against a barrier, squares up against its face, and pivots onto the nearer face when it meets a corner off center.

**Thin obstacles.** A corner inside an obstacle goes back out by its nearest side. In a step a corner moves up to 0.15 in or so, so in something as thin as a Toggle (0.10 in) the nearest side can be the far one, or the corner can be right through. By an obstacle under half an inch thick, a corner goes back out by the side it came in by, from where the robot was a step before, and that's settled before the walls. A side that lies along a wall is no way out: a robot that starts against the wall under a Toggle is moved off the Toggle, into the field.

**Never in an obstacle.** Corners and nearest sides are wrong for a few meetings, mostly of a robot's corner with an obstacle's: near a barrier's free end, the nearest side can be the one over the end. So each step ends with the robot no more than 0.05 in into a solid obstacle or past a wall. Where the contacts above leave it deeper, the step's contacts are found again from the convex parts the robot is made of (its footprint is one; an outline is cut into them), and each part goes back out the way it was clear of that obstacle a step before. A robot too wedged for that stays where it was, and one squeezed between a pinned piece and an obstacle goes into the piece for a step, not into the obstacle.

**A robot that starts on top of something** solid can't drive off it: collisions are in plan, so the obstacle is between its wheels as much as in front of them, however low it is. It's set down beside it instead, as a person would. The contacts push it out by the nearest sides, and if that leaves it in something (it's astride a barrier, or over a whole goal), it's moved the shortest way to where it's clear, turned as it was: ahead, if other ways are as short. A run's console says what it was on top of and how far it was moved, if that's over half an inch, beside the warning before the run. Its odometry still starts from the start it was given. The same goes for a robot that's carried onto something (`Robot.place`), and for an obstacle the code puts back under one.

**A robot with a shape** (`body.shape`, [conventions.md](conventions.md#robot-config-semantics)) collides by its outside edge, which `vexsim.geometry.Outline` finds exactly: the pieces of its parts' edges (segments and arcs) that no other part covers. Where parts overlap, the edge inside doesn't count. A contact is any of:
- a corner of the edge inside an obstacle, or the point where a round piece of the edge reaches deepest into it;
- an obstacle corner inside the shape (pushed out the nearest way);
- for a circle (a round goal, or a piece), the nearest point of each piece of the edge it reaches into. A corner counts once, and only where no piece of the edge through it comes nearer, so a circle in a notch touches both of its sides, and one beside a corner touches only the face.

A piece touched twice moves out of both contacts as far as the deeper needs, not their sum. A shape of one rectangle moves exactly as the same footprint (`tests/test_shapes.py` checks they agree to 1e-12 m over 3 s of contacts).

**Pieces.** Each step, after the robot moves:
1. **Move.** Ground friction slows each piece (Coulomb, `friction * g`), and it moves.
2. **Find contacts.** Contacts between a piece and a wall, an obstacle, another piece or the robot are found.
3. **Impulses.** Sequential impulses settle the contacts with the piece's restitution and the field's wall friction. A piece pinned against a wall or an obstacle counts as fixed while the robot pushes it into that, so the robot stalls instead of squeezing through.
4. **Separate.** Nothing may overlap. Pieces move out of the robot, then out of walls, obstacles and each other; whatever still overlaps the robot pushes it back.

Pieces don't spin. Robots can't drive over or pick them up: intakes and scoring are future work. While every piece is at rest and no robot is near one, a step skips them, so a field full of pieces costs nothing extra.

**Low elements.** An obstacle with `solid: false` is low enough to drive over, like a goal base the robot straddles. Robots and pieces pass over it; only sensors see it.

**Other robots.** There are none, but a field's obstacles can stand in for parked ones (the MCL review parked three, 15 in across, where 1239E's left route keeps clear of them), and its `pushes` shove yours: `count` times, at moments drawn from the stream `field.pushes`, the robot moves `distance_in` sideways at once and keeps going, so its wheels, tracking wheels and IMU feel nothing and only its sensors can tell (phase 25.10, the review's 4 in shoves). What's in the way stops it: the shove is taken 0.1 in at a time, each settled as a step of driving is, so the robot ends against a wall or an obstacle, or slides along it. Pieces go ahead of it, and one with nowhere to go stops it. Its heading and speed stay as they were. `Simulation.pushes` lists the shoves as they came, each with how far it really moved the robot to its left.

**Sensors.** Distance sensors see obstacles and pieces, those with a `seen_within_in` only that close (phase 25.6: on 1239E's bench a wall stack's cups read at 12 in and were lost at 24, where a pin in the middle cup still read). An element without one is seen at any range the sensor has, which is further than the real ones manage with small things: in 1239E's logs a pin, a cup or the center's pole is read about half the time up to 30 in, rarely past 36, and never past 42 with a confidence of 20 or more, and a neutral goal hardly at all from 18 in on ([mcl-replay.md](mcl-replay.md#what-the-replays-are-given)). An obstacle that `changes` can be taken off the field or put back by the robot code (`vexsim::set_element`), as when it picks a pin up or scores a base; one that isn't `present` at the start comes on when the code says. The code changes every obstacle of the name it gives at once, so a cup and the pin in it, or a cluster of pins, leave together. An obstacle is seen only by distance sensors whose beam (`height_in` in the robot config) is at or above its bottom and below its top (`height_in`): a beam passes under a raised part and over a low one. A sensor without a height sees every obstacle; an obstacle without a height is as tall as any beam. A GPS camera's view of the code strip is blocked by obstacles as high as the strip ([below](#gps)), not by pieces.

**What a real field costs.** A real field is a few hundred such bands. The obstacles a beam's height meets are kept for each height a sensor has, with the circle around each, until the code changes the field; each ray (or a cone's rays at once) is tested against the circles first, all at once, and exactly only against those it meets before the walls. The readings are the same, to the last bit, as testing every obstacle (`tests/test_field_shapes.py`), and the six-bar's runs on its old field are a tenth faster than before this was kept. The robot's contacts are found the same way: the solid obstacles whose circle reaches the robot's, all at once, and for a polygon (a goal's has 16 corners) the corners inside, all at once, before the exact test of those.

**What the tests check** (`tests/test_elements.py`):
- the robot stops flush at a barrier and squares up, at a round goal, and against a corner
- it never goes through an obstacle 0.10 in thick, at up to 150 in/s, at any heading or shoved into it, and at a Toggle it never touches the wall behind
- its corner never slips past a barrier's end, by a wall or away from one
- a shove stops at obstacles thin and thick, wider and narrower than the robot, at walls and at pinned pieces, and one with nothing in its way is a single jump, to the last bit
- set astride a barrier, it's moved off by the shorter way, the console says so, and it drives away
- a pushed piece moves ahead of the robot; pushed into a wall, both stop, without overlap or creep
- a sliding piece stops after `v^2 / (2 mu g)`, bounces off a wall with its restitution, and two equal elastic pieces swap velocities
- a field whose pieces are out of reach drives exactly like an empty one
- distance sensors see obstacles and pieces, and an obstacle as high as the code strip blocks the GPS
- a low element blocks only the beams below its top; robots and pieces pass over elements that aren't solid

And `tests/test_field_shapes.py`:
- a polygon measures distances and rays as the rectangle of its corners, and stops the robot as that rectangle does, the footprint and a `body.shape` alike; met off center, the robot swings round it and stays outside it
- a beam passes under a raised part and over a low one; a cone meets a polygon's edge at its angle
- tested only against what it can meet, a ray reads exactly what it would of every obstacle
- the robot code takes every part of a name away and puts it back; the frames name it once
- only the outer of parts inside each other is hit, and a run on a goal of tiers is the run on its base

## Sensors: `vexsim/devices/`
**Timing and units**
- Every device is sampled on its own period, at sensor priority, so controllers in the same tick see fresh data.
- Each reading becomes visible `latency_ms` later.
- Readings use **PROS units and sign conventions**; see [conventions.md](conventions.md#sensor-readings). Python algorithms therefore see exactly what PROS code sees.

**Presets and randomness**
- Each sensor picks a [preset](sensor-presets.md) with `noise`. Use `uncalibrated` or `calibrated` to compare build errors, `measured` or `spec` for distance timing and noise, and `default` or `legacy` for the estimates below. `ideal` means no noise, latency or quantization, for debugging algorithms.
- `sensor.<type>.<field>` overrides apply on top of the preset.
- Per-device static errors are drawn once from the stream `sensor.<type>.<port>.static`. Per-sample noise uses `sensor.<type>.<port>`. Adding or removing a sensor never changes another sensor's noise.

**Default values**
| Sensor | Default model | Source |
|---|---|---|
| Motor encoder | 10 ms; 50 counts per motor-core rev (1800/900/300 per output rev); velocity noise 0.5% of rated | counts: PROS; rest estimates |
| Rotation sensor | 10 ms; 0.088° resolution; 0.02° noise; per-wheel diameter error 0.5% and mounting error 0.05 in; scrub 1% of sideways travel | 10 ms: [PROS][rot]; 0.088°: retailer spec sheet ([RS][rot-rs]); rest estimates |
| IMU | 10 ms; 2 s calibration; gyro bias 0.3°/s, removed by calibration; 0.05°/s rate noise; per-device scale error 0.5%, **not** removed by calibration | calibration and scale behavior: [VEX API][imu]; drift level: [VEX Forum][imu-drift]; rest estimates |
| Distance | ~30 Hz; 20–2000 mm; σ 7.5 mm below 200 mm, 2.5% above; sees walls, obstacles and pieces; by default never misses and reports confidence 63 | range and accuracy (±15 mm / ±5%, taken as ~2σ): [VEX][dist]; rate: VEX Forum |
| GPS | 20 ms, 20 ms latency; fix while its camera sees the code strip 0.3–4 m away; position σ 5 mm + 4 mm per meter to the strip; heading σ 0.3° | update rate "at worst 20 Hz": VEX Forum; rest estimates |

**Rotation sensor (tracking wheel).** The wheel's rotation is integrated every physics step from the true contact velocity at its *true* mounting point with its *true* diameter. Its scrub noise is drawn every step, in proportion to the sideways travel (none at rest), so the wheel's sequence of noise is the same whatever the robot does. The localizer only knows the configured geometry, so per-device errors show up as odometry error, as on a real robot. The harsh preset adds random lift-off moments, when the wheel stops counting. Code reads the value the sensor last published, so it changes every `period_ms` (`sensor.rotation.period_ms`): 10 by default, PROS's documented rate, but team 1239E's six-bar logs show 20, though its code sets no rate (each tick of its 30 ms loop sees 20 or 40 ms of travel, almost never 30, while its IMU's heading moves a tick's worth).

**IMU.**
- Calibration averages the raw gyro over 2 s and subtracts that from then on.
- A still robot is left with a few tenths of a degree per minute of drift. That's checked over 20 seeds, matching the VEX Forum's "normal".
- A robot that *moves* during calibration gets a large phantom turn rate, as in VEX's warning.
- Heading is clockwise-positive, as in VEX.
- An IMU's own scale error, if measured, can be given in the robot config (`scale_error`); it then replaces the random per-device draw, under every preset.

**Distance sensor: readings that don't come from the field.** Real distance sensors also read things the field config doesn't have: someone's leg, a robot parked by the field, the robot's own lift. Team 1239E's logs had a quarter of the readings their MCL used more than 3 in off its map ([the MCL review's packet](research/1239e_mcl_sensor_packet.md), section 5.4). Two settings of a distance sensor in the robot config give it such readings, and without them it reads only the field:
- `occlusion: {share, samples, fraction}`: episodes in which something stands in front of the sensor. Each sample, an episode ends with probability 1/`samples` (30: about a second), and one starts often enough that `share` of the samples are in one; an episode reads its own fraction, drawn from `fraction` (0.15 to 0.95), of the way to what the sensor would have seen.
- `occluders: [{when, mm, size, confidence}]`: parts of the robot that come in front of it. While each mechanism `when` names is within its range of output angles, the sensor reads `mm` away, with an object size drawn from `size` and, if given, that `confidence`.

Both draw from a random stream of their own, so outside its episodes a sensor reads exactly what it would without them, and two runs, one with and one without, differ only where these readings are. The review calibrated the episodes for 1239E's six sensors (from 5% of the right sensor's samples to 40% of the left's) and the lift in front of the front sensor, as the logs show it. With the field's elements hidden past where the logs' sensors read them (`seen_within_in`), the logs leave far less to such episodes: 27%, 13% and 10% for the left, right and back sensors and none for the others ([mcl-replay.md](mcl-replay.md#what-the-replays-are-given)). The robot file that had the review's, the six-bar as the team's logs show it, is no longer in the repository ([PLAN.md section 21](../PLAN.md#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25)).

**Distance sensor: glancing walls read short.** The team's logs have field walls met far off square reading short: a median of 3.3 in short at 50–60° from square-on and 13.7 in past 60°, and the side sensors often short already at 35–50° (the packet, section 4.5). Why isn't known (the near edge of the beam's cone would explain it only past about 65°), so it's modeled as measured: past 50° a wall reads `sensor.distance.grazing_50` of its distance, past 60° `grazing_60` (0.90 and 0.72 as the review calibrated them), and at 35–45° and 45–50° a sensor's `glancing_short: [p35, p45]` is the chance it reads the wall short, 0.5 to 0.95 of the way. Only the field's walls do this; elements and pieces read as before. Without them (1, 1 and none) nothing changes.

**Distance sensor: timing.** By default all distance sensors sample together every `period_ms` (33) from the start, and a reading is there to read `latency_ms` (10) later. Team 1239E's logs have a new sample every 36 ms, steadily, and the review's reference world, fitted to them, has each sensor at its own random phase, 36 ms ± 1 between samples, and 4 ms from the scene to the reading (the packet, section 4.2). `sensor.distance.period_jitter_ms` makes each period that much longer or shorter, uniformly, in whole ms, and `sensor.distance.phase: random` gives each port its own initial phase. With jitter or random phases, each sensor samples on a clock of its own, drawn from a stream of its own (`sensor.distance.<port>.timing`), so the readings' noise is the same, sample by sample. `period_ms: 36` is the rest. The review's 4 ms is the delay behind a tracking wheel that has none, though: what the logs measure is how far the readings trail the wheel's (`vexsim mcl-stats`' delay: 19.6, 24.9 and 21.5 ms for the front, back and back-left sensors on logs 99–169, 22.3 ms together with the back-right), and vexsim's wheel is half its period plus its latency old on average. On this robot the wheel's value also changes every 20 ms, not the 10 PROS documents (each 30 ms tick's travel in the logs is 20 or 40 ms of motion), so the robot as logged has `sensor.rotation.period_ms: 20` and `latency_ms: 19`: half of 36 plus 19, less half of 20 plus 5, is 22 ms, and L_5P reads 24.5 ± 3.1.

**Distance sensor: confidence.** By default a reading's confidence is 63, less `confidence_per_m` and `confidence_per_deg`. On the robot, a wrong reading tends to come with less confidence, though not always: the team's MCL review tabled the chance of each confidence bucket (63, 40–62, 20–39, 10–19, 0–9) given how far the target is and how far the reading is off it, over logs 99–158 (`vexsim/devices/confidence.py`, from the packet's section 4.7). `sensor.distance.confidence: table` draws each reading's confidence from that table, taking what the sensor would have read of the field alone as the target's distance, so a reading made wrong by something off the field, a glancing wall or the noise gets less confidence as often as on the robot; at 200 mm or less it's 10, as the real sensor says. With it, `sensor.distance.gross_errors: table` puts the review's share of gross errors per bucket in the readings' place (three in four short, 0.15 to 0.85 of the way, the rest 3 to 30 in long), which it fitted so each bucket is as often wrong as in the logs.

**Distance sensor: bias and noise.** Team 1239E's sensors have little white noise (about 2 mm standing still, ±3 mm on the bench) and mostly a bias of their own: fits of reading = a + b × distance on bare walls run from 0.93 to 1.03 in b and −0.65 to +1.42 in in a (the packet, section 4.3). A distance sensor's `scale` and `offset_in` in the robot config make it read (1 + `scale`) × the distance + `offset_in`, and `sensor.distance.noise_floor_mm` keeps its noise past 200 mm at least that, so `long_noise_fraction: 0.003` with a floor of 1.5 mm is the logs' max(1.5 mm, 0.3%). By default there's no bias and no floor.

**Distance sensor: object size.** By default a reading's object size is 400, whatever it sees (and −1 with nothing in range, as the real sensor says). The real sensor's is a measure of returned light: on 1239E's logs, walls read 89 (97 square on, 71 at 45–55°), wall stacks 58, loaders 49, pins and cups 37, alliance bases 20, and a reading has no size (−1) on 1% of confidence-63 readings, 51% at 10–19 and every one under 10 (the packet, section 4.8). `sensor.distance.object_size: model` draws it so (`vexsim/devices/confidence.py`): −1 as often as the logs for the reading's confidence, otherwise its confidence bucket's size scaled to a wall square on, by the distance (rising past 1 m), the angle, the target's `reflectivity` (a field element's, against a wall's 1) and the sensor's `size_gain`, with the logs' spread. On six seeds of L_5P with the robot and field as logged, the medians by target come out 86, 55, 43, 37 and 21, and the share of −1 by confidence within a point of the logs'.

**Distance sensor: the beam.** By default the sensor reads along one ray. The real one has a cone of view, and reads one surface in it, never between two: in team 1239E's logs a pin up to about 8° off the axis wins the reading over the wall behind it (the packet, section 4.6). `sensor.distance.beam: cone` casts `beam_rays` rays across ±`beam_half_deg`, weights each by a Gaussian of `beam_sigma_deg` off the axis and by cos(incidence) / distance^`beam_power`, puts their distances in bins of `beam_bin_in`, and reads the heaviest ray of the heaviest bin. If that's a field wall, the wall reads along the axis instead: the cone's near edge would read every glancing wall short, where the logs have walls reading true to 50° (how glancing walls read is `grazing_50` and the rest's, as measured). The cone's numbers (σ 7°, ±8°, distance to the first power, 25 rays, 1.5 in bins) are fitted to the logs' table of how often a pin is read by its angle off the axis: with the field's 4 in pins, from 0.97 on the axis and 0.89 at 0.5–2.5° to 0.49 at 6.5–8.5°, 0.23 at 8.5–12.5° and 0.03 past it, against the logs' 0.95, 0.89, 0.54, 0.04 and 0 (and 0.74 at 4.5–6.5°, where they have 0.98). A reading costs about 0.6 ms instead of 0.08.

### GPS
The V5 GPS Sensor is a camera that reads the code strip around the field perimeter.
- **Fix.** The field must have a code strip. The `gps_strip` field setting defaults to true for Skills runs and false elsewhere. Without one, a run's console, a benchmark, `vexsim odometry` and the app say that the GPS gets no fix. With a strip, the legacy sensor has a fix while its camera's line of sight meets a wall between `min_range_m` (0.3 m) and `max_range_m` (4 m) away, unblocked by an obstacle. Closer, it sees too little strip; farther, the strip is too small to read. Both limits are estimates.
- **What hides the strip.** The camera is taken to be in line with it, as VEX recommends mounting it: 10.28 in up, the middle of the strip on the Override manual's drawing ([research](research/v5rc_override_field.md), section 4). An obstacle hides it if it's there at that height, between its `bottom_in` and its `height_in`, or has no height. So the Toggles, from 10.67 in up, don't, nor do the goals, 8.77 in at most. The loaders do, and the pin in the center goal. Facing random ways from 4,000 random places on either Override field, the camera has the strip in view and in range 90% of the time. When every obstacle hid it, whatever its height, that was 49%, and 35% with the Toggles. The real sensor needs about 17 in of strip in view at once ([its patent](https://patents.google.com/patent/WO2020219788A1/en)), so this one ray is an approximation.
- **Noise.** Position noise grows with the distance to the strip. Legacy heading noise is constant. The `uncalibrated` and `calibrated` [models](sensor-presets.md#gps) lose the fix below 13.5 in and increase both noise terms up to 20 in from the strip and during motion. The error reported by `get_error` is the resulting position σ.
- **Without a fix.** Its internal gyro carries the heading, the position holds at the last fix, and the reported error grows by 5 cm per second (an estimate). Before its first fix, readings come from the pose the code gave (`set_position`), else `PROS_ERR_F`.
- **Units and frame.** Meters from the field center, heading degrees clockwise from +y, as PROS reports them ([conventions.md](conventions.md#sensor-readings)). The reading is the sensor's own position; the robot code applies its offset (`set_offset`), as on the robot.

VEX publishes no accuracy figures, so every number above is an estimate. Compare a logged run (calibration below) to tune them.

## Localization baselines: `vexsim/algorithms/localization/`
**Interface:** `Localizer.reset(pose, frame)` and `Localizer.update(frame) -> Pose`. Poses are in inches and degrees, counter-clockwise, in the field frame.

**`ArcOdometry`** is the standard arc method used by LemLib-style odometry. Between updates the robot moves along a circular arc:
- a vertical tracker at lateral offset `y` that rolled `dV` means the center moved `dV + y*dθ` forward;
- a horizontal tracker at longitudinal offset `x` that rolled `dH` means it moved `dH - x*dθ` sideways;
- each becomes an arc chord rotated by the mid-step heading.

Heading comes from the IMU, or from two parallel vertical wheels. It's exact for constant-curvature motion (tested to 0.01 in).

**Baselines built from a config** (`baseline_localizers`):
| Name | Needs |
|---|---|
| drive encoders | differential drive |
| drive encoders + IMU | + IMU |
| tracking wheels + IMU | ≥1 vertical tracking wheel + IMU |
| tracking wheels (no IMU) | ≥2 vertical tracking wheels |
| tracking wheels + IMU + GPS | tracking wheels + IMU, and a GPS |

X-drive, mecanum and H-drive robots slide sideways on purpose, so drive encoders can't follow them. Give them a vertical and a horizontal tracking wheel (as in the examples) for the tracking-wheel baseline.

![Odometry baselines on the aggressive drive](img/odometry_aggressive.png)

`vexsim odometry examples/robots/full_omni_6m.yaml --out odom.png` regenerates this chart. It calibrates, drives a scripted path (`--script gentle|aggressive`) and compares every baseline the robot supports. Use `--noise ideal|default|harsh` to apply one preset to every sensor.

**Typical results on the example robot:**
- On the aggressive drive, drive encoders end 70–80 in off, because they can't see the sideways slide. Adding an IMU doesn't help, since the slide is the problem, not the heading.
- Tracking wheels + IMU end 1–3 in off with default noise and 0.01 in with ideal sensors.
- While the robot moves, the estimate trails it by the sensor latency (about an inch at 60 in/s).

**GPS correction** (`GpsCorrected`) is a complementary filter: every fresh GPS fix pulls the odometry position a fraction `dt / 0.5 s` of the way toward the GPS. Position errors then decay over about half a second while GPS noise averages out; heading stays with the IMU. A fix shows where the robot was 30 ms earlier, so it is compared with the odometry from then. Fixes with a reported error above 5 cm are ignored. On the aggressive drive it cuts the tracking-wheel baseline's final error by about half (`tests/test_gps.py`), and on long runs it keeps odometry drift from growing.

**Distance sensors that miss.** Real distance sensors lose a surface the beam meets at a glancing angle far away, and report less confidence with distance and angle (team 1239E's MCL logs showed it, beside replays of their paths in the simulator). `sensor.distance.glancing_miss` is how often a beam more than `glancing_deg` off square, meeting something more than `glancing_mm` away, reads nothing; the confidence (0 to 63) is 63, less `confidence_per_m` per meter past 0.2 m and `confidence_per_deg` per degree off square. The angle is the beam's against the surface it hits: the wall, element or piece nearest the hit. With the defaults (no misses, no loss of confidence) nothing changes; a calibration session's distance sweeps measure them.

## Calibrating against a real robot
A calibration session ([calibration.md](calibration.md#a-calibration-session-the-plan-and-the-program)) measures most of these on your robot: the motors (with whether voltage mode is capped), the IMU's scale error and noise, the wheels' diameters, the drive's friction and rolling resistance, the tracking wheels' positions and the distance sensors. `vexsim calibrate` also fits the wheel parameters (and the battery's resistance) to a log of a short routine. The quick experiments below measure other estimates directly.

1. **Voltage-mode free speed.** Run `move_voltage(12000)` on a motor with nothing attached and log `get_actual_velocity()` for 3 s.
   - About 113% of rated speed confirms the model.
   - About 100% means voltage mode is also capped, so set the cap in the model (`motor.voltage_cap: 1.0`).
2. **Thermal timing.** Stall a motor against a hard stop with `move_velocity(max)` and log `get_temperature()` and `is_over_temp()` every second until it derates. Fit the thermal capacities and the derating onset.
3. **Battery sag.** Log `pros::battery::get_voltage()` and `get_current()` while all drive motors push against a wall. Fit the internal resistance.
4. **Velocity loop.** Step `move_velocity` from 0 to max on the robot's drivetrain and log the velocity. Fit `velocity_kp` and `velocity_ki`.
5. **Roller friction (`wheel.omni.lateral_mu`).** Hook a luggage scale to the side of the robot at about CG height and pull it sideways across the tiles at a slow, steady speed. Divide the force by the robot's weight. Cross-check with `vexsim drift` against a video of the same arc on the real robot.
6. **Coast-down (`wheel.omni.rolling_resistance`).** Drive at full speed, release in coast mode, and measure how far the robot glides. Adjust until the sim's coast distance matches.
7. **Launch traction (`wheel.omni.longitudinal_mu`).** Log `get_actual_velocity()` during a full-power launch. If the wheels spin, the acceleration is about `longitudinal_mu * g`.
8. **IMU scale error (`sensor.imu.scale_error`).** Spin the robot 10 full turns in place and compare `get_rotation()` with 3600°. Most teams then correct it in code; to simulate your sensor as-is, set the override to the measured fraction.
9. **Tracking wheel diameter.** Push the robot exactly 10 ft in a straight line and compare the distance the tracking wheel reports. That gives the effective diameter to put in the robot config.
10. **Traction grip (`wheel.traction.mu`).** Pull a traction-wheel robot sideways with a luggage scale, as in item 5. With traction wheels only in the middle, the reading combines their grip with the omni wheels' roller friction, weighted by the loads each set carries.
11. **Mecanum rollers (`wheel.mecanum.roller_mu`).** Log the drive speed on `move_voltage(12000)` straight ahead and strafing. Raise `roller_mu` until the sim's strafe/forward ratio matches.
12. **Wall bounce (`field.wall_restitution`).** Film the robot coasting into a wall at a known speed, then measure the rebound speed from the video.

[fit]: https://www.vexforum.com/t/v5-smart-motor-estimating-performance-parameters/135200
[kb55]: https://kb.vex.com/hc/en-us/articles/10002101702932-Understanding-V5-Smart-Motor-5-5W-Performance
[p55]: https://www.vexrobotics.com/276-4842.html
[sig]: https://wiki.purduesigbots.com/vex-electronics/vex-electronics/motors
[first55]: https://www.vexforum.com/t/first-look-at-vex-5-5w-v5-smart-motors/89682
[curves55]: https://www.vexforum.com/t/11w-5-5w-v5-motor-torque-speed-curves-based-on-real-world-data/145625
[test55]: https://www.vexforum.com/t/testing-v5-motor-performance/122610
[pros55]: https://www.vexforum.com/t/defining-pros-small-motor/117654
[vexos113]: https://www.vexforum.com/t/vexos-version-1-1-3-for-v5-issues/122428
[kb]: https://kb.vex.com/hc/en-us/articles/360044325872-Understanding-V5-Smart-Motor-Performance
[derate]: https://www.vexforum.com/t/v5-overheating-threshold/64984
[share]: https://www.vexforum.com/t/10-motor-current-limiting-question/113733
[rot]: https://pros.cs.purdue.edu/v5/pros-4/group__c-rotation.html
[rot-rs]: https://uk.rs-online.com/web/p/stem-electronic-components/2097751
[imu]: https://api.vex.com/v5/home/blocks/inertial_gyro.html
[imu-drift]: https://www.vexforum.com/t/what-is-the-normal-drift-of-an-inertial-sensor/139591
[dist]: https://www.vexrobotics.com/276-4852.html
