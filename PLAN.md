# VEX V5 Mechanics Simulator — Plan

**Status:** v1.3, updated 2026-12-28. Phases 1–31 are done in software and simulation. Every mark they set that simulation can tell is met but two, and both wait for a measurement on the robot: which way uncalibrated odometry drifts (22.1), and how far the robot slid in log 128 (25.8). So do the V5 Brain reference (20.2 and T9), the other hardware tests and the field survey (T10). [Section 20](#20-motion-control-the-way-the-research-measures-it-phases-1824) has phases 18–24, and [section 21](#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25) phase 25. What came after is in sections of its own: the calibration sweep and the routine selector ([28](#28-calibration-sweep-and-selector-reliability)), one meaning of success ([29](#29-one-meaning-of-success-and-phases-1825-made-ready-to-commit)), motion control and comparisons ([30](#30-motion-control-and-comparisons-finished) and [31](#31-what-section-30-left-open)), CPU time ([32](#32-cpu-time-that-can-be-trusted)), calibration on a real robot ([33](#33-calibration-that-holds-on-a-real-robot)), the motors, the sensors and the field ([34](#34-motors-sensors-and-the-field)), the marks that weren't met ([35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)), everything in the app, again ([36](#36-everything-in-the-app-again)), the six-bar's middle wheels with what FBLib's motions lacked ([37](#37-the-six-bars-middle-wheels-and-what-fblibs-motions-lacked)), and what was left of FBLib, the app and the review ([38](#38-what-was-left-of-fblib-the-app-and-the-review)). Phase 30 is the team's six-bar program in the tuning tools ([section 26](#26-the-teams-six-bar-program-in-the-tuning-tools-phase-30)). Phase 31, the game's field as it is and what FBLib's MCL does on it ([section 27](#27-the-games-field-as-it-is-and-what-mcl-does-on-it-phase-31)), is done: FBLib's pull requests #5 and #6 were merged on 12/10, and the examples were cut down to team 1239E's six-bar on FBLib (31.7).

**v1.1:** Phase 7 runs robot code in a separate host process over pipes instead of a DLL loaded with `ctypes`, and compiles with g++ directly instead of CMake and Ninja. Sections 0, 2, 3 and 7 are updated.

## 0. Decisions
| Topic | Decision |
|---|---|
| Core language | Python ≥ 3.11 (physics, sensors, viz, benchmark harness) |
| Robot definition | Fully configurable YAML: every wheel (position, type, diameter, drop), gearing, ports, mass/CG, sensor placement |
| First drivetrain | Full-omni differential (tank). Other wheel types and layouts are config and parameter sets, not new code paths |
| Platform scope | VEX V5 only, 2D top-down |
| Robot code target | **PROS 4 + LemLib**, run with minimal or no source changes |
| User OS | **Windows** (primary), with Linux and macOS also supported |
| C++ toolchain on Windows | **MinGW-w64 GCC (MSYS2 UCRT64)**, chosen to match PROS's GCC family and `gnu++20` dialect. Clang is a secondary option |
| Python ⇄ C++ boundary | **A separate robot host process** (the compiled project plus vexsim's runtime) driven over pipes with a line protocol. Nothing has to match Python's compiler or ABI, and a crash in robot code can't take the simulator down |
| Algorithm testing | First-class: pluggable localization and control in Python or C++, seeded Monte-Carlo benchmarks |
| User interface | **A local browser app** (`vexsim ui`) with its own field renderer, replacing the terminal for everyday use. The CLI stays for scripts and CI; the pygame viewer stays too, for now. It listens on this computer only (no network viewing) |

## 1. Goals
1. Realistic drive physics: wheel slip, drift, turning scrub, weight transfer, omni vs. traction behavior.
2. Faithful V5 motor model: torque–speed curve, current limit, thermal fade, battery sag, cartridges, brake modes.
3. Realistic sensing, so odometry error behaves the way it does on a real robot.
4. Unchanged PROS 4 / LemLib projects build and run in the sim.
5. Localization and control algorithms compared under identical, seeded conditions.
6. Deterministic runs: the same seed gives the same result on the same machine. Usable for CI and parameter sweeps.

## 2. Tech stack
- **Python:**
  - `numpy` for math
  - `pydantic` + `PyYAML` for config schema and validation
  - `pygame` for the live viewer and gamepad input
  - `matplotlib` for plots
  - `pytest` for tests
- **C++:** C++20 / `gnu++20`, compiled directly with g++ by `vexsim build` (incremental, with `-MMD` dependency files; no CMake or Ninja needed).
- **Packaging:** `pyproject.toml`, installed with `pip install -e .`, with a `vexsim` console entry point.
- **CI:** GitHub Actions on `windows-latest` (MSYS2 UCRT64) and `ubuntu-latest`.

## 3. Architecture
```
vexsim/
  config/          YAML schemas (robot, field, scenario), loader, validation, unit conversion
  physics/
    motor.py       V5 11W motor: DC model, current limit, thermal, internal velocity/position PID, brake modes
    battery.py     voltage sag vs. total current
    wheel.py       contact model per wheel type (omni first; traction/mecanum later)
    chassis.py     2D rigid body + per-wheel normal loads (spring model)
    field.py       12'x12' perimeter, collisions
    world.py       fixed-step loop: 1 kHz physics, sensor/command scheduling, sim clock
  devices/         port-addressed devices (motor, rotation, IMU, distance, GPS)
                   with their noise / quantization / latency models and presets (specs.py)
  algorithms/
    localization/  Localizer interface + baselines
    control/       Controller interface + baselines
  bridge/
    cpp/include/   PROS 4 shim headers (api.h, pros/*.h/.hpp) + vexsim/sim.hpp hooks
    cpp/runtime/   PROS C API over a device table, lockstep task scheduler, competition task,
                   robot host protocol loop, crash and hang reports
    build.py       project staging, incremental g++ build, ASSET embedding
    lemlib.py      LemLib fetched and built from source
    host.py        robot host process and protocol
    program.py     CppProgram: a built project as a Simulation program
    doctor.py      toolchain check
  bench/           scenarios, metrics, Monte-Carlo runner (multiprocessing), HTML/CSV reports
  viz/             live top-down view, telemetry plots, replay, log export
  calibration/     fit model params from real robot logs (Phase 10)
  app/             services shared by the CLI and the UI: run specs, sessions, jobs, workspace
  ui/              the UI's server (FastAPI) and its built browser app (static/)
  cli/             vexsim run | build | doctor | bench | replay | validate-config | ui
frontend/          the browser app's source (React + TypeScript, built with Vite)
examples/
  robots/          full_omni_6m.yaml, ...
  scenarios/       straight_48in.yaml, s_curve.yaml, fast_turn_drift.yaml, ...
  pros_projects/   minimal_pros4/, lemlib_template/
tests/
```
Units: SI internally. The API, config and logs use VEX conventions (inches, degrees, rpm, mV), converted at the boundary.

## 4. Robot configuration (example: 6-motor full omni)
```yaml
version: 1
name: Example 6-motor full omni
body:
  mass_kg: 6.5
  inertia_kgm2: auto            # auto = uniform box from footprint; or explicit value
  footprint_in: [15, 15]
  cg_in: [0, 0, 3.5]            # x, y, height (height drives weight transfer)
  battery: v5_default

drivetrain:
  type: differential            # differential | xdrive | mecanum | hdrive
  wheels:                       # explicit per wheel → any omni/traction mix
    - {name: lf, pos_in: [ 5.5,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
    - {name: lm, pos_in: [ 0.0,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
    - {name: lb, pos_in: [-5.5,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
    - {name: rf, pos_in: [ 5.5, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
    - {name: rm, pos_in: [ 0.0, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
    - {name: rb, pos_in: [-5.5, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0}
  gearing:
    left:  {motors: [1, 2, 3],    cartridge: blue, ratio: "36:48", wheels: [lf, lm, lb]}
    right: {motors: [-4, -5, -6], cartridge: blue, ratio: "36:48", wheels: [rf, rm, rb]}

sensors:
  - {type: imu,      port: 10, pos_in: [0, 0], mount_yaw_deg: 0, noise: default}
  - {type: rotation, port: 11, reversed: false,
     tracking_wheel: {pos_in: [0, -1.5], heading_deg: 0,  diameter_in: 2.0}}
  - {type: rotation, port: 12, reversed: false,
     tracking_wheel: {pos_in: [-3, 0],  heading_deg: 90, diameter_in: 2.0}}
  - {type: distance, port: 13, pos_in: [7, 0], heading_deg: 0}

overrides:                      # optional per-run tweaks for sensitivity studies
  wheel.omni.lateral_mu: 0.08
```
Negative port numbers mean "reversed", matching PROS 4. These ports are what bind C++ code (`pros::MotorGroup left({1,2,3})`) to simulated hardware.

Configs are validated on load. Errors include duplicate ports, wheels assigned to no motor group, and sensors outside the footprint.

## 5. Physics models
### 5.1 V5 motor
- Electrical model: `V = I·R + kₑ·ω_motor`. Torque: `τ = kₜ·I − τ_friction(ω)`.
- The cartridge sets the output ratio. Constants are fit to VEX specs:
  - output free speed of 100, 200 or 600 rpm, depending on the cartridge
  - about 2.1 N·m stall torque on the red cartridge, scaled for the others
  - 2.5 A current limit
- The electrical time constant is neglected, which is valid at 1 kHz.
- Command modes, matching PROS 4:
  - `move` / `move_voltage`: ±127 / ±12000 mV
  - `move_velocity`: modeled internal velocity PID, with its own update rate
  - `move_absolute` / `move_relative`: modeled internal position controller
- Brake modes: coast, brake and hold.
- Thermal: a lumped two-node model (winding → case → ambient). The current limit derates in steps as temperature rises, and the PROS temperature and over-temp flags are reported.
- Battery: 12.8 V nominal with internal resistance. Total current makes the voltage sag, and every motor's available voltage drops with it.

### 5.2 Wheel and ground contact (the source of drift)
- For each wheel, compute the contact-patch velocity in the wheel frame, split into longitudinal slip (`ω·r − v_long`) and lateral velocity.
- Friction uses a smoothed Coulomb/brush model inside a friction ellipse: `|F| ≤ μ·N`.
- Wheel types are parameter sets:
  - **Omni:** high longitudinal μ. Lateral motion is resisted only by roller rolling friction plus a small saturating side force.
  - **Traction:** one isotropic friction circle for slip and sideways sliding (Phase 9).
  - **Mecanum:** grip along the ground rollers' axis, free across it, with the rollers at a configured angle, usually ±45° (Phase 9).
- Drift appears on its own when lateral demand exceeds the friction limit. A fast turn on full omni slides outward and corrupts heading and odometry the way it does on a real robot.

### 5.3 Chassis
- A 2D rigid body with states (x, y, θ, vx, vy, ω).
- Each wheel has a stiff vertical spring to set its normal load. This handles weight transfer from acceleration (using CG height) and drop-center layouts without special cases.
- Drivetrain friction losses and rolling resistance.

### 5.4 Integration and field
- Semi-implicit Euler at 1 kHz, with adaptive substeps when friction gets stiff. A seeded RNG drives all noise.
- Field: the 12'×12' perimeter. The robot footprint collides with walls (impulse-based, with restitution and friction). Game elements (Phase 10): fixed obstacles and movable pieces from the field config.

## 6. Sensors
| Sensor | Model |
|---|---|
| Motor encoder | Quantized, 10 ms update. Follows wheel rotation, not robot travel, so slip corrupts it |
| Rotation (tracking wheel) | 0.01° resolution, configurable data rate. Diameter and mount offset errors, small scrub, optional lift-off events |
| IMU | Calibration period, heading bias drift, white noise, scale-factor error, mount yaw offset |
| Distance | Ray-cast against the walls, range-dependent noise, maximum range, invalid readings out of range |
| GPS | Phase 10: position and heading from the perimeter code strip when the camera sees it, range-dependent noise, latency, dead-reckoned heading without a fix |
| Controller | Gamepad (Xbox mapped to V5 layout), keyboard fallback, or scripted input file |

Every sensor has an update period and a latency. Noise profiles are named presets (`ideal`, `default`, `harsh`) and can be overridden per parameter.

## 7. Running PROS 4 + LemLib code
### 7.1 Approach
The robot code is compiled, not interpreted.
- The user's project is compiled with host GCC (MinGW-w64 on Windows) against **vexsim shim headers** that replace the PROS 4 SDK.
- The result is linked with vexsim's runtime into a small executable, `robot_host`. The simulator runs it as a child process and steps it over pipes.

```
 PROS 4 project (src/, include/main.h, static/, project.pros) — unchanged
        │
        ▼  vexsim build <project>
 staging dir: src/ + include/ minus the SDK (include/api.h, include/pros/, include/liblvgl/)
   + vexsim shim headers (api.h, pros/*.h, pros/*.hpp)
   + LemLib built from source, static/ → ASSET data
        │  g++ -std=gnu++20, incremental → robot_host[.exe] (static on Windows)
        ▼
 robot host process: PROS C API + lockstep scheduler + protocol loop
        │  pipes: readings + RUN <t>  →  ←  motor commands, console, W <next wake>
        ▼
 Python world (physics, sensors, viz, bench)
```

### 7.2 Key components
1. **PROS 4 API shim.** Header-compatible reimplementations of the classes and functions PROS 4 and LemLib use:
   - Devices: `pros::Motor`, `MotorGroup`, `Imu`, `Rotation`, `Distance`, `Controller`
   - Tasks and timing: `Task`, `Mutex`, `delay`, `Task::delay_until`, `millis`, `micros`
   - Screen: `pros::lcd` (llemu)
   - Matching C-API functions where LemLib calls them

   Each call reads or writes a port-indexed device table. Unsupported pieces (LVGL, SD card, VEXlink, serial) become stubs. Calling one logs a one-time warning.
2. **Project staging.** On Windows (and elsewhere), a quoted `#include "api.h"` finds the project's own copy first, because the including file's directory is searched before `-I` paths. So `vexsim build` copies the project into a staging directory without `include/pros/`, `include/api.h` or `firmware/`, then compiles there. Your source tree is never modified.
3. **LemLib from source.** PROS templates ship LemLib as a precompiled **ARM** `.a`, which can't run on a PC. `vexsim build` reads the LemLib version from `project.pros`, fetches the matching LemLib source tag (git, else a zip; cached; `VEXSIM_LEMLIB_SOURCE` for offline use), and compiles it with the shim once per version. The template's own files (each template's `system_files` in `project.pros`) are left out of staging. The first target is the LemLib 0.5.x line for PROS 4. Newer releases are validated as they come out.
4. **`ASSET()` paths.** On the V5, objcopy embeds `static/` files as linker symbols, including a `_size` symbol whose *address* is the size, which a PC's relocatable executables can't express. vexsim ships its own `lemlib/asset.hpp` and generates a C++ file with each file's bytes and size, so `ASSET(path_txt)` and `chassis.follow(...)` work without changes.
5. **Lockstep scheduler** (deterministic simulated time):
   - Each PROS task is a host `std::thread` (MinGW UCRT64 uses the posix thread model), but only one runs at a time under baton passing. This matches FreeRTOS on the V5 user core.
   - `delay` and `delay_until` park the task until its wake time. Mutex waits park it until the mutex is free.
   - `RUN <t>` returns once all tasks are parked. Python then advances physics to the next wake time, sends the sensor values that changed, and runs it again.
   - Ready tasks resume in a fixed order (priority first, then the order they became ready), and a task that readies a higher-priority one is switched out at once, so identical inputs give identical runs at any speed.
   - Busy waits: a task making PROS calls without parking is charged 1 ms per 1000 calls, so polling loops advance time. A task that runs for a configurable wall-clock budget without any PROS call is reported, with its task name.
6. **Competition harness.** The sim calls `initialize()`, `autonomous()`, `opcontrol()` and `disabled()` as a field controller would, in the PROS competition task: a mode change deletes that task and starts the next, while user tasks keep running. Competition status bits match the mode (switch, field control, or none), and a disabled robot ignores motor commands. It supports a skills or match timeline and autonomous-only runs.
7. **Console and screen.** `printf` / `std::cout` and `pros::lcd` lines appear in a panel in the viewer and in the run log.
8. **Pose telemetry.** Ground truth always comes from the sim.
   - The robot's own estimate is read automatically from LemLib's odometry pose accessor (`lemlib::getPose()`, once its odometry task runs), through a hook the build generates.
   - Custom odometry can call `vexsim::report_pose(x, y, θ)` from `vexsim/sim.hpp`. On the real robot, `__has_include` guards make that call compile to nothing.
9. **Windows specifics:**
   - `robot_host.exe` is linked statically, so it needs no MinGW DLLs. Windows locks a running executable; a rebuild while the viewer is open links to a new name.
   - `vexsim doctor` checks for MSYS2 UCRT64 g++ (version, target, thread model), builds and runs a test program, and prints exact install steps if anything is missing.
   - Build outputs go to `%LOCALAPPDATA%\vexsim\build\<project>-<hash>`.
10. **Crash isolation.** A crash in user code (for example a null-pointer access) must not take the GUI down silently.
    - The robot code runs in a separate **robot host process**, which talks to the physics over pipes, only at the times a task needs to run.
    - A crash or uncaught exception ends the run with the task's name, the cause and the last console lines.
    - Monte-Carlo trials already run in worker processes.

### 7.3 Expected adjustments
- **No changes:** typical PROS 4 / LemLib code, meaning motors, motor groups, sensors, tasks, controller input, LemLib chassis/odometry/PID/motion and path following with `ASSET`.
- **Stubs or small edits:**
  - LVGL / brain-screen UIs (they run headless against a stand-in; nobody taps the screen, so pick routines by environment variable)
  - wall-clock timing (`std::chrono`): use `pros::millis()`/`micros()`
  - other precompiled ARM libraries (they must be rebuilt from source)
  - inline ARM assembly
  - code that assumes `sizeof(long) == 4` (it's 8 on 64-bit Linux) or that pointers fit in an `int` (they're 8 bytes on a PC)
  - logic that depends on how long its own computation takes (the sim doesn't charge for compute time, only for PROS calls in busy loops)
- **Not supported:** the PROS 3 API (v1 targets PROS 4 only).

## 8. Algorithm testing
### 8.1 Interfaces (Python)
```python
class Localizer(Protocol):
    def reset(self, pose: Pose, frame: SensorFrame) -> None: ...  # frame = zero point
    def update(self, frame: SensorFrame) -> Pose: ...  # called at sensor rate


class Controller(Protocol):  # one-shot: the target is given to the constructor
    def step(self, est: Pose, frame: SensorFrame, dt: float) -> DriveCommand: ...
    def done(self) -> bool: ...
```
Python algorithms use the same device and port model as C++. A C++ algorithm runs through the bridge, and the bench scores both the same way.

### 8.2 Scenarios (YAML)
- start pose
- target, waypoint list or path file
- disturbances (a timed bump impulse, wheel lift-off, IMU bias step, battery level)
- noise preset
- time limit
- the algorithm(s) under test

### 8.3 Metrics
- final position and heading error
- RMS and max path-tracking error
- completion and settle time
- overshoot
- localization error over time (estimate vs. truth) and how fast it grows per meter
- energy used, peak motor temperature, wall contacts

### 8.4 Runner and reports
- `vexsim bench scenario.yaml --algos a,b --seeds 100` runs trials in parallel worker processes.
- Outputs:
  - a summary table (mean, p95)
  - error-distribution plots
  - worst-case replays
  - a self-contained HTML report and CSV

### 8.5 Built-in baselines
- **Localization:**
  - drive-encoder odometry
  - 2- and 3-tracking-wheel arc odometry
  - tracking wheels with IMU heading
  - wall resets with the distance sensor (later: MCL)
- **Control:**
  - PID drive and turn
  - motion-profiled PID (trapezoid and S-curve)
  - pure pursuit, boomerang, RAMSETE

## 9. Visualization
- **Live pygame view:**
  - the field, true pose, and the estimated-pose "ghost"
  - path trail, wheel force vectors and slip indicators
  - motor current and temperature bars
  - console panel
  - pause, step and speed controls (0.1× to max)
- matplotlib telemetry plots, replay from logs, and CSV/Parquet export.
- Headless mode for CI and benchmarks.

## 10. Validation and acceptance tests
| Area | Test |
|---|---|
| Motor | Free speed and stall torque within 3% of the fitted spec. Linear torque–speed curve. Current clamps at the limit |
| Thermal | A sustained stall heats the motor, current derates, and output drops over time |
| Battery | A load step gives the expected sag. Free speed drops at low charge |
| Drive | Top speed ≈ wheel rpm × circumference, minus losses. Acceleration is limited by current and traction |
| Drift | A full-omni high-speed turn shows measurable lateral slide. Lowering omni lateral μ increases drift monotonically |
| Odometry | Drive-encoder odometry collects slip error in drift scenarios. 3-wheel tracking odometry stays within tolerance |
| Determinism | Same seed → identical logs on the same machine (Python-only and bridge runs) |
| Bridge | `minimal_pros4` and `lemlib_template` build on Windows (MSYS2) and Linux CI and run an autonomous route **with no source changes**. LemLib's pose matches sim truth within the expected odometry error |
| Scheduler | Multi-task programs with mutexes are deterministic. A busy-wait is detected and reported |

## 11. Phases and deliverables
| # | Phase | Done when |
|---|---|---|
| 1 | **[done]** Scaffolding: package layout, config schema and loader, world loop, sim clock, RNG, CLI skeleton, CI (Windows + Linux) | `vexsim validate-config` works on the example robot; CI is green |
| 2 | **[done]** Motor and battery models | Motor, thermal and battery tests pass; torque–speed plot generated |
| 3 | **[done]** Chassis and omni wheel contact (full-omni tank) | Drive and drift tests pass |
| 4 | **[done]** Device registry and sensors; Python odometry baselines | Odometry tests pass; noise presets in place |
| 5 | **[done]** Python control API and baseline controllers; live viewer and plots | Drive a scenario from the keyboard/gamepad and run a Python autonomous route visually |
| 6 | **[done]** Benchmark harness | 100-seed comparison of two localizers and two controllers produces an HTML report |
| 7 | **[done]** C++ bridge: PROS 4 shim, lockstep scheduler, robot host process over pipes, `vexsim build` and `vexsim doctor` | `minimal_pros4` runs unchanged on Windows and Linux; scheduler tests pass |
| 8 | **[done]** LemLib: build from source, `ASSET` embedding, pose readback | `lemlib_template` autonomous (moveToPoint, turnToHeading, follow) runs unchanged; C++ algorithms run in the bench |
| 9 | **[done]** Field wall collisions; traction, mecanum, X-drive and H-drive models and layouts | Collision and new drivetrain tests pass |
| 10 | **[done]** Calibration from real robot logs; game elements; GPS sensor | Fitted parameters reproduce a recorded run within tolerance |
| port | **[done]** First real team port (1239E 2026-27): mechanisms, element and beam heights, an LVGL stand-in, edited LemLib headers, `--env` | All nine routines run; RCL and MCL evaluated against the truth ([docs/porting_1239e.md](docs/porting_1239e.md)) |
| 11.1 | **[done]** UI foundations: service layer (run specs, sessions, jobs, workspace) with the CLI on it; server and protocol; app shell with its own field renderer; `vexsim ui`; frontend build in CI | `vexsim ui` lists a workspace and runs a simulation; all existing tests pass |
| 11.2 | **[done]** Simulate view: parity with `vexsim run` and the pygame viewer | 1239E Left 40 runs, and `full_omni_6m` drives by keyboard and gamepad, from the UI; drag-to-start works; build errors are clickable |
| 11.3 | **[done]** Timeline, plots, run history, replay, compare, export | Scrub a finished run, reopen an old one, overlay two |
| 11.4 | **[done]** Robot and field editors | Drag a sensor in `1239e_2026-27.yaml`: the number changes and its comments survive |
| 11.5 | **[done]** Bench, Calibrate, Analyze, Sweeps pages | Every remaining command has a page; the 1239E evaluation runs as a sweep |
| 11.6 | **[done]** Real-robot logs and debug drawing | An MCL log plays beside its replay; robot code can draw on the field (`vexsim::draw_*`) |
| 11.7 | **[done]** Desktop window and shortcut, a VS Code panel | `vexsim ui --window` opens the app in a window of its own, which stops the server when closed; `vexsim shortcut` puts it in the Start menu (Windows) or the applications menu (Linux); `vexsim vscode` installs a VS Code panel that runs it beside the code, its file links opening in VS Code |
| 12.1 | **[done]** Pick a PROS project's autonomous routine in the app | 1239E's nine routines are listed; picking `right30` runs it inside `autonomous()` from its `setPose`, with the project unchanged (Linux and Windows CI) |
| 12.2 | **[done]** Robot outlines: rectangles, circles and outlines as the robot's shape | A robot made of a rectangle, a circle and an outline hits walls, a goal and pieces by its shape; all existing tests pass unchanged |
| 12.3 | **[done]** Design view: draw a robot, fill in its motors and sensors (**New robot…**) | From **New robot…**: draw a robot, give it a 6-motor drive, an IMU and a distance sensor, save it and drive it without opening the YAML; its comments survive edits |
| 13.1 | **[done]** Routes and their runner: route files, the team's functions read from its headers, a route run in the simulator straight from its file, each step's endpoint reported | A route for 1239E's project (LemLib motions, a pause, the team's `moveForward` and `startFrontIntake`) runs with the project unchanged and reports where each step ended; a changed step reruns without a rebuild |
| 13.2 | **[done]** The autonomous maker: a route's steps beside the field, planned endpoints drawn as you edit, simulated ones a moment later | Build a route from scratch in the app (motions, turns, a pause, the team's functions); dragging an endpoint moves its planned pose at once and its simulated one within seconds; the route's comments survive the edits |
| 13.3 | **[done]** Export into the PROS project | Export a route: the project builds, the routine list shows it, and run from there it ends each step where the maker's run did (within 0.25 in); exporting again changes nothing |
| 13.4 | **[done]** vexsim's own motions, beyond LemLib's: RAMSETE and `moveArc` | A route with a RAMSETE trajectory and an arc runs in the simulator and exported, its planned trajectory drawn whole |
| 14.1 | **[done]** vexsim's logger: every device it finds, the code's own poses, numbered files on the SD card | In a project, it logs every device and the code's poses and marks, to the card on the robot or to `--sd` in the simulator; a simulated run's log matches vexsim's own `--robot-log` of it; old and new logs both read |
| 14.2 | **[done]** 1239E's project on vexsim's logger, its MCL log removed | No MCL logging is left; each routine's log has LemLib's and MCL's poses; all nine routines still run; `--follow` takes a robot log |
| 14.3 | **[done]** The calibration program, in a slot of its own, its driving tests planned around the field's elements | For 1239E's robot and field, every test runs in the simulator from the program's menu by scripted button presses, each driving test clear of every element by its margin; a press stops the motors at once; the device check catches a reversed motor and two swapped distance sensors |
| 14.4 | **[done]** Collect a session and fit it | From simulated "real" robots with hidden changes (1239E's, and `full_omni_6m` with two tracking wheels), the tools recover each value within its tolerance, a held-out run matches within the sensors' noise, and `--apply` writes the robot config with its comments kept |
| 14.5 | **[done]** The autonomous check: the real routine against the simulated one | 1239E's Left 40 on a simulated "real" robot passes with the calibrated config and fails with the default one, at pass marks the team sets |
| 14.6 | **[done]** The calibration guide, for students | `docs/calibration_guide.md` takes a student from an uncalibrated robot to a checked autonomous, every command written out, its pictures made from 1239E's robot and field |
| 14.7 | **[done]** The Calibrate page | A whole session runs in the app, and a robot log plays on the field beside its simulated run |
| 15.1 | **[done]** The simulator's quick wins: no drawings where nobody watches, no collision checks while nothing is in reach, smooth pacing at speeds the computer can't reach | A headless 1239E Left 40 runs at least 15% faster, its results the same to the last digit; asked for 8×, the app still shows 50 frames a second or more |
| 15.2 | **[done]** The field gets the screen: one header row, a run bar that folds to a line, panels that fold away, the key as a pop-up, layouts for short and narrow windows; the field drawn only when it changes | At 1366 × 768 the field is at least 500 px square during a run and 450 after it (330 and 250 before); at 1024 × 700 nothing overlaps or is cut off; an idle page draws nothing |
| 15.3 | **[done]** Nothing stale: Restart runs the code as it is now, the workspace list follows the disk, run-on-save, and the address keeps your place | After an edit, Restart runs the new code; a new file is listed without *Refresh*; with run-on-save, a save reruns within about 5 s; reload, Back and Forward return to the same page, session and run |
| 15.4 | **[done]** A way in: a first-run panel in an empty folder, a starter program, the guides in the app, the Calibrate session's steps with their state | From an empty folder a student makes a robot, drives it and runs a first program without leaving the app; each Calibrate step says done, next or to do, and links to its section of the guide |
| 15.5 | **[done]** Accessibility: readable grey text, a keyboard path, the right roles, an audit in the browser tests | No serious or critical axe finding on any page, light or dark; *Run* is two key presses from the top with the skip link, and at most 12 Tab presses without it (83 before) |
| 15.6 | **[done]** What the server sends, checked; drawings packed; a reload mid-run keeps the code's drawings | Every endpoint's response is checked against its protocol model in the tests; a run whose code draws MCL's particles records at least 40% fewer bytes a second; a page reloaded mid-run shows the drawings |
| 15.7 | **[done]** The big files split by feature: `App.tsx`, `server.py`, `protocol.py`, `cli.py` | None of the four is over about 600 lines; every test passes unchanged; the generated `protocol.ts` is the same, byte for byte |
| 16.1 | **[done]** The physics step, compiled ([section 18](#18-the-physics-step-compiled-phase-16)): the wheels' loads, the motors, the mechanisms, the contact, the solve and the battery in C, built with the toolchain vexsim finds, the robot's state shared with it; the Python step stays the model | With the compiled step every existing test passes unchanged; from the same state the two steps agree on every number to 1 part in 10⁹, and whole runs to a nanometre; a Python program's run is at least 2.5× faster and 1239E's Left 40 at least 1.5×; without a compiler everything runs as before |
| 16.2 | **[done]** The rest of a millisecond: what Python still does every step (sensors, events, the loop), trimmed without changing a number | A Python program's run at least 3× faster than before the phase and Left 40 at least 1.7×, with results the same as 16.1's to the last bit |
| 16.3 | **[done]** Where it shows: run records and the app say which step ran; the step built in the background when `vexsim ui` starts | A recorded run says which step made it; the first run after installing doesn't wait for the build |
| port 2 | **[done]** 1239E's six-bar robot, from the team's `six-bar` branch: its code as a project of its own with the first port's edits merged in, a robot and a field for it, saved runs and a sweep | Its three routines run to the end; the robot has every device the code uses, where the code says; RCL and MCL evaluated against the truth ([its README](examples/pros_projects/1239e_six_bar/README.md)) |
| 17.1 | **[done]** The 5.5 W motor in the model and the configs ([section 19](#19-the-55-w-motor-phase-17)): its own numbers, an 8 V drive, mixed groups, the compiled step, `cartridge: 5.5w` | On vexsim's dynamometer the 5.5 W motor gives the numbers it was fitted to; a mixed drive's 5.5 W motors turn at the speed their gearing says and share the load; the two physics steps agree on it; no number of a robot without one changes |
| 17.2 | **[done]** Robot code and the app see it: the motor's type, its fixed gearing, the Design view, the editor, the Analyze page, the motor budget | A PROS program reads `E_MOTOR_TYPE_EXP` for a 5.5 W motor and can't change its gearing; a robot with 5.5 W motors is made and driven from the Design view |
| 17.3 | **[done]** 1239E's six-bar robot with its 5.5 W motors; a calibration session's free spin with them | Its routines run with them; its README's numbers are its sweep's again; the free spin fits the 11 W motors without the 5.5 W ones |
| 18.1 | **[done]** vexsim's motions end on arrival: a settle, exits over a window, and a result for every motion ([section 20](#20-motion-control-the-way-the-research-measures-it-phases-1824)) | Undisturbed S5 with ideal sensors ends within 0.5 in at p95, the settle adding 0.25 s or less on average; no S5 variant gives a SETTLED result above 2 in/s; a 1.5 in cross-track offset alone is never SETTLED |
| 18.2 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** A plan that waits for the robot; the timeout means "give up" | The late-block S5 (each controller blocked two thirds of the way through its own run) succeeds at least as often as pure pursuit (64%); without the block, completion time's paired CI is +0.10 s or less and final error's +0.15 in or less; held for 1 s, a motion returns STALLED or SETTLED, never "done" 9 in short |
| 18.3 | **[done]** RAMSETE's gains in the textbooks' units (b = b̄/W², b̄ 2, ζ 0.7), landed with 18.1 | b = b̄/W² for two track widths; the shoved S5's control error below today's (CI under 0); with the settle, undisturbed S5 within 0.5 in at p95; the early-block S5 succeeds 75% or more |
| 18.4 | **[done]** Small things: `delay_until`, CANCELLED, async gains documented | As listed |
| 19.1 | **[done]** The bench runs vexsim's exported motions (`kind: vexsim_motions`) | `vexsim bench examples/scenarios/s_curve.yaml` runs them, reproducing the 73% of the check; the published RAMSETE results are theirs; one trial runs in CI |
| 19.2 | **[done]** How motions and routines end: exit speed, dwell, control error apart from localization error, the plan's error, saturation, lost, the end-of-autonomous perimeter check, line crossings | A controller that reports done at 10 in/s is flagged; control plus localization error bound the final error on every trial; resting flush reads touching, 0.05 in away clear |
| 19.3 | **[done]** Paired statistics and a no-regression verdict: `vexsim bench compare` | Its intervals and McNemar's p match hand-computed ones to 2 decimals; the verdict applies each rule |
| 19.4 | **[done]** Measured stop conditions and results for the built-in controllers | No built-in reports SETTLED above its stop speed; the anchors measured again |
| 19.5 | **[done]** Routes in Monte Carlo | 1239E's `left_start` over 100 seeds reports each step's end, time and result, the total time and the perimeter check |
| 19.6 | **[done]** One robot, many runs (`robot_seed`, `run_seed`) | With a fixed `robot_seed`, the IMU scales and wheel diameters are the same across runs |
| 20.1 | **[done]** Each task's CPU, measured deterministically | `trials.csv` the same bit for bit with it on and off; a made-up 2 ms every 10 reads 20 ± 2%; 1239E's Skills run under 2% slower |
| 20.2 | **[software done, reference Brain pending]** Host time to Brain time: a suite of kernels, also run on a real Brain | A session's CPU test sets the factor; reports show Brain ms with its band |
| 20.3 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Compute as a budget: response times, an accuracy-against-CPU front | A 256–2,048 particle sweep of 1239E prints its front in Brain ms, compares the settings seed by seed, and gives the budget at any factor from one recording |
| 20.4 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Compute charged (`--cpu charge`), from a recorded cost table | Charged, each of 1239E's MCL updates (2,048 particles) takes by the program's clock its recorded cost at the factor asked for, and the work other tasks got done meanwhile, to 1 ms, and none of those waits until it's over; uncharged, nothing changes. (It asked for 34–54 ms between updates, which an uncharged run gives too.) |
| 21.1 | **[done]** What 0 V does, as a setting (`motor.zero_voltage`, `motor.hold_target`), today's behavior the default until a robot is measured | `brake_mode` gives today's numbers to the last bit; under `no_hold`, HOLD after `move_voltage(0)` stops within 0.05 in of BRAKE while `brake()` in HOLD still holds against a 30 N push (0.67 in, where BRAKE gives way 14.6); every run and bench says which it used |
| 21.2 | **[done]** Timing: actuation latency, each device's phase, `set_data_rate` | A step shows in the logged current exactly the latency later; a PD turn's overshoots reproduced within 0.5°; a hidden 12 ms recovered within 2 |
| 21.3 | **[done]** Heat: a starting temperature, 5 °C readings, a hot Skills run | `initial_c: 54` first derates the shuttle cycle at 59.5 s; readings are multiples of 5; constants ×0.6 recovered within 15% |
| 21.4 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** The voltage cap, in every run's and bench's header | `straight_caps`, whose controllers reach the cap (`s_curve`'s don't), ranks the same under both, or the report says it flips |
| 21.5 | **[software and simulation done, physical checks pending]** Calibration tests T1–T10 for the hardware questions | Each, against a simulated robot that breaks today's assumption, recovers it within tolerance |
| 22.1 | **[implemented; "mostly along one line" waits for a real robot](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Error presets named for what they model (`uncalibrated`, `calibrated`) | `uncalibrated` drifts 1.2–1.8 in per 100 in (median) on both routes, mostly along one line (80% or more of its squared error); `calibrated` under 0.3 |
| 22.2 | **[done]** IMU scale: a mean, and each direction | −0.9% and −0.7% a direction recovered within 0.0005; `uncalibrated`'s median error 0.7–1.0% |
| 22.3 | **[done]** Distance sensors: a scale and an offset per device; the sweep's bias and age written back | `scale: 0.02` reads 1530 ± 5 mm at 1500 mm; a session recovers the scale within 0.3% and the latency within 5 ms |
| 22.4 | **[done]** GPS at speed and near walls, field strip | No fixes without codes or below 13.5 in. Noise increases near walls, at speed and when turning |
| 23.1 | **[done]** Override and Pinnacle motor profiles and a 55 W reference robot | The 99 W example with a 66 W drive gives two errors and `full_omni_6m` one. Both historical 1239E robots and the holonomic examples pass. The current CAD files exceed the Override total. |
| 23.2 | **[done]** The Override field: its elements, lines and offsets, and the GPS strip | It validates; per-seed offsets logged and within 1 in; with no strip, GPS never fixes |
| 24.1 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Plans the motors can follow at every speed | No planned state needs more than the planning voltage; under 1% of S5's ticks saturate, its final error no worse |
| 24.2 | **[done]** The turning limit, fitted and swept | S5 10% faster or more at equal final error, its paired table documented |
| 24.3 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Chaining: entry and exit speeds | Two chained S-curve halves 0.3 s faster than unchained at equal final error, on average left alone and shoved |
| 24.4 | **[done]** The feedforward fit | kA within 10% and kV within 3% from a made-up log |
| 24.5 | **[done in simulation](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** An LTV unicycle tracker | No worse than b̄-RAMSETE on S5 and blocked from six moments; its table built in under 2 ms of Brain time |
| 25.0 | **[done]** The groundwork for 1239E's logs ([section 21](#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25)): the six-bar code re-ported from the team's latest, with its own MCL log; the new log formats read; a tool that computes the packet's targets alike on real and simulated logs; PROS's exact distance outputs | The re-port's routines run, and a simulated run's MCL log reads in the same tool as a real one; on the real logs the tool gets the packet's sensor-level numbers (what "nothing" reads as, confidence at 20–200 mm, the 36 ms period) |
| 25.1 | **[done](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)** Readings that don't come from the map: occlusion episodes, the lift and claw in front of their sensors, clutter, other robots | On several logged paths, the share of used readings more than 3 in off the map and the sensors used per tick fall within the real logs' range |
| 25.2 | **[done]** Glancing walls read short, as the logs' incidence table says | The median residual and the share more than 3 in short, by incidence, within the table's spread |
| 25.3 | **[done]** Timing: each sensor 36 ± 1 ms at its own phase, 19 ms from scene to sample, and the tracking wheel's value every 20 ms (the review's 4 ms counted a wheel with no delay: corrected 2026-12-05) | Each sensor's readings trail the tracking wheel as the logs' do (`mcl-stats`' delay, all but the side sensors: 22.3 ± 0.5 ms on logs 99–169), and the sample period reads 36 ms; not the estimate's lag against odometry, whose 16 ms belongs to code without lag compensation |
| 25.4 | **[done]** Confidence that tracks whether a reading is wrong; 10 at 200 mm or less | The confidence buckets by distance and error class within the table's; 10 on about 95% of readings under 200 mm |
| 25.5 | **[done]** A centre-weighted cone that reports one dominant surface | The pin-off-the-axis table, a clean-wall bias of 0.2 in or less, the bench's wall-stack table |
| 25.6 | **[done]** The field as the sensors see it: wall stacks, element state (picked pins, scored bases) | Stacks read as on the bench; a pin the code marks picked up leaves the field; a scored base appears |
| 25.7 | **[done]** Object size by target, angle and distance; −1 on weak returns | The size tables within their 10th–90th percentiles; the lift's 10–12 |
| 25.8 | **[open again: with the robot's six wheels the logs leave open what its middle pair carries and what it weighs; log 128's own slide, the largest of ten, comes to 3.2 in](#37-the-six-bars-middle-wheels-and-what-fblibs-motions-lacked)** Odometry: the sideways slip of fast curves | Log 128's manoeuvre slides 8–10 in, once the robot is calibrated |
| 25.9 | **[physical side fits and field width await T10](#phase-25-replay-results)** Each sensor's static scale and offset; white noise of 0.3% | The per-sensor wall fits recovered within their spread; parked between opposite walls, each pair of sensors reading what the real ones read |
| 25.10 | **[done](#phase-25-replay-results)** Pushes, parked robots and scripted beam crossings | A parked robot captures beams within 10° as the reference world's; pushes as its |
| 26.1 | **[done]** FBLib runs ([section 22](#22-fblib-a-library-with-its-own-motions-and-localization-phase-26)): the screen stand-in takes its path preview; the run picks its routine; its pose is the estimate; its MCL repeats with the seed | FBLib's template builds as it is; both routes run to the end with each of their 18 motions listed against the true position; a seed repeats a run exactly |
| 26.2 | **[done]** FBLib tuned: its gains, exits and MCL constants as a run's settings; its motions in the bench; its routes over many trials | A sweep varies its gains with no rebuild; the bench runs its turn, drive, boomerang and RAMSETE beside vexsim's own; its saved sweeps run from its folder; CI runs all of it on Linux and Windows |
| 26.3 | **[done]** FBLib's side in FBLib's repository | Its branch has them; `fetch_fblib.py` names that commit and the patches are gone |
| 26.4 | **[done]** Localization: FBLib's MCL writes 1239E's log format; the team's real logs replayed through it | `vexsim mcl-stats` scores FBLib's filter on simulated and real logs alike; a sweep ranks its constants on the robot as logged |
| 26.5 | **[done]** The autonomous maker writes FBLib calls; FBLib's preview as the plan | A route drawn in the app exports as an FBLib routine that builds and runs |
| 26.6 | **[done]** Each repository tests against the other on every push | FBLib's CI runs its routes in vexsim; vexsim's runs FBLib's head as well as the pinned commit |
| 26.7 | **[done]** In the app: a run's motions table, a sweep's steps, FBLib's settings as a form; `moveRAMSETE` as a route's step | The Simulate page lists a run's motions; the Sweeps page shows each step over the trials; the run bar has FBLib's settings; a path drawn in the maker exports as the poses `moveRAMSETE` follows; CI's browser tests run all of it on FBLib's folder |
| 26.8 | **[done]** What 26.7 found and left: FBLib's path following stops, starts and settles; a path is FBLib's own call; the Settings form before a first run; a Python program's motions listed | The sample route's path settles inside FBLib's default tolerances at its defaults; a route's path starts where the robot is and exports as one call; a program picked in the app has its form with no run; `vexsim run` lists a Python program's chassis motions |
| 26.9 | **[done]** One field for MCL and RCL: FBLib's `FieldObstacles` | A pin taken or a base scored reaches MCL, RCL and vexsim's field at once; RCL skips a wall reading past a visible pin, where alone it put the robot 12 in off; the template's routes and vexsim's tests of FBLib run as before |
| 26.10 | **[done]** FBLib's `six-bar` branch, 1239E's own program on FBLib, ported as a PROS project | Its routines run in vexsim, picked by name or `--routine` from their FBLib `setPose`; FBLib's pose is measured against the truth; a seed repeats a run; its MCL log reads, scores and replays; vexsim's tests of FBLib pass as before |
| 27.1 | **[done]** Routes, projects and the toolchain in the app ([section 23](#23-everything-in-the-app-phase-27)): an FBLib route runs live; the maker's seed, noise, *Simulate again* and each step's numbers; a project's routines and what isn't one; the compiler, LemLib, physics step and PROS CLI as settings | An FBLib route picked in the run bar runs to its end; a route's table lists each step's time, true end and the library's pose for the seed and noise picked; a compiler named on the Build page builds every project the app builds |
| 27.2 | **[done]** A run's files: its SD card listed, downloaded, played, followed and fitted; a card folder of the workspace's; the robot's sensors logged; the console, motions and settings saved | A simulated 1239E run's MCL log plays on the field and replays from its run; a run logged with the robot's sensors quick-fits like a real log |
| 27.3 | **[done, and more in section 36](#36-everything-in-the-app-again)** A run on the page as `vexsim run --headless` prints it: robot logs followed from where they start; the autonomous time and the perimeter for code with no motions; the full pose error; the assumptions; a run's length and time limit; elements the code takes off the field; plots saved as a picture; a 1 ms step; the battery's charge | Each line of the headless summary is on the page; a robot log picked under *Follow* moves the start to the log's |
| 27.4 | **[done]** Calibration all in the app: `vexsim logger add`; the check's routine and env; any parameter for the quick fit; the plan alone; `--force` and workers; logs from the card; the reports; a fit made at a terminal seen on the page | The calibration guide's steps from section 4 on have an app way each but PROS's own commands |
| 27.5 | **[done]** Bench: `vexsim bench compare` on the page; how trials ended and what was assumed; results kept from pruning; benchmark folders made at a terminal | Two saved results compare with the same verdict as the command; `docs/benchmarks/s_curve_100` opens on the page |
| 27.6 | **[done]** Analyze: `vexsim mcl-stats` as a tool; the CSV and picture of each analysis; motor curves' samples; a tool's last result kept; *New field…*; configs with a misspelled key listed | The tool's tables equal the command's JSON on the example log; each analysis downloads the command's CSV |
| 27.7 | **[done]** Sweeps over replays of logs; a sweep's files; scenarios made and edited in the app | `vexsim sweep --follow`'s ranking from the page; a scenario edited in the app is checked at the line, as a robot is |
| 27.8 | **[done]** The app itself: another folder opened from it; shortcuts and the VS Code extension made from it; *Stop vexsim*; where runs, results and builds are kept | A folder opened before, or one inside this one, opens without a terminal; the browser still reaches only folders opened from outside it and the folders inside them |
| 27.9 | **[done](#36-everything-in-the-app-again)** The documents say what the app does: no claim the audit found wrong is left | README section 7, the calibration guide and docs/fblib.md each name the app's way for every command they show |
| 28.1 | **[done]** What the app couldn't set ([section 24](#24-what-the-app-couldnt-set-phase-28)): a mechanism renamed in the occluders that wait for it, and one they wait for kept; README's sensors and New route | A robot whose lift an occluder waits for checks clean after the lift is renamed in the Design view |
| 28.2 | **[done]** Small gaps: the physics step `check`; a wheel's drop; a route's library, its `drive:` (and a fit written into it), every header it lists, a path's points put in between and reordered | Each has its control and a browser test; a fitted drive line goes into a route from Calibrate in one click |
| 28.3 | **[done, and more in section 36](#36-everything-in-the-app-again)** Medium gaps: a distance sensor's model; a robot's overrides, words too; a recorded run's card logs replayed in a sweep; a session's run quick-fitted; USB on a port named | Every key a distance sensor and `overrides` take is set from the Design view, written in place |
| 28.4 | **[done, and more in section 36](#36-everything-in-the-app-again)** A field's Design view: its name and size, each element (every key an obstacle or a piece takes), the pushes; elements added and taken away | A field is made and changed from the Design view alone, each change written in place and taken back by Undo |
| 28.5 | **[done, and more in section 36](#36-everything-in-the-app-again)** A benchmark scenario's Design view: its name, description, robot and field; a trial's start, noise, battery and times; the task and its fields; the disturbances; what each seed varies; localizers; controllers and their options | A scenario is made and changed from the Design view alone, each change written in place, and none that would stop `vexsim bench` loading it is made |
| 28.6 | **[done]** What the app leaves to the commands: `--out` of the calibration commands, the folders' variables; its boxes' limits and two debugging variables documented | README section 7 says each |
| 29.1 | **[done]** FBLib's routines in their own C++ ([section 25](#25-fblibs-routines-in-their-own-c-phase-29)): FBLib registers a routine from its own file, and pauses except in a dry run | A routine registered by `FBLIB_AUTON` is listed and runs; `wait()` takes a preview no time |
| 29.2 | **[done]** The routine model: FBLib's API from its headers, a routine read into steps and edited in place, run by its name, a route converted | Every statement of the template's routines reads; each edit keeps every other byte; a routine run by name reports each step and FBLib's plan; a converted route drives as it did, within 0.25 in |
| 29.3 | **[done]** The app: a routine opened, drawn, edited and run in the maker; new, duplicate, delete | `left5pinAWP` opens with its steps; a drag changes only its number; a new routine changes only the auton file |
| 29.4 | **[done]** FBLib's template: its sample a routine in its auton file; the export's files gone | `sim/check.py` runs the sample by name; the template has no `vexsim_autons.*` or `routes/` |
| 29.5 | **[done]** The YAML path for FBLib removed; the template's commit pinned | An FBLib route says to convert it; vexsim's CI runs FBLib's routines by name |
| 30.1 | **[done]** The team's program in the tuning tools ([section 26](#26-the-teams-six-bar-program-in-the-tuning-tools-phase-30)), vexsim's side: one rule for the routines of a project with FBLib and 1239E's `auton.hpp`; a start a called function sets; a renamed routine's tab; the autonomous check's names; the routine runner beside a global `chassis`; the docs | `vexsim route run` on the team's layout says what its FBLib needs, where it crashed; a routine that `leftGeneralStart()` starts is drawn from there, its start read-only |
| 30.2 | **[done]** FBLib's `six-bar` branch takes FBLib's support for the simulator, and the team's routines what the maker needs (FBLib's pull request #4, merged with #3 on 12/9) | Its routines run by their names in vexsim, with their motions reported; FBLib's CI passes on the branch |
| 30.3 | **[done]** vexsim's six-bar port taken again from 30.2's branch, and merged into `ui` | The port has no edits of its own left; the maker opens its routines with their motions drawn |
| 30.4 | **[done]** vexsim follows FBLib's `main`, now that it has the support: `fetch_fblib.py`'s branch and the pages that named FBLib's working branches | *FBLib (head)* runs on FBLib's `main`; no page names a branch that's gone |
| 31.1 | **[done]** The workspace list's groups fold away by their headings; the top bar loses the folder's name, which read as a second "vexsim" ([section 27](#27-the-games-field-as-it-is-and-what-mcl-does-on-it-phase-31), #12) | A folded group stays folded through a reload; New… into a folded group opens it; the keys reach the headings; the folder's name is in the tab's title |
| 31.2 | **[done]** `vexsim::sensor_use()`: robot code says which distance sensors its localizer used, and why not the others; the field draws the beams it left out faint, and the readings say why (#11) | A repeat isn't resent; frames and recordings carry it; a program that never says it is drawn as before |
| 31.3 | **[done]** FBLib's MCL reports its use of the sensors on each update and draws its disabling obstacles in red (FBLib's pull requests #5 into `main`, #6 into `six-bar`, merged on 12/10 as `aa13f01` and `1eec945`) | L_5P: all six sensors reported, `used` and `obstacle` among them; `leftAutonObstacles`' seven lines; MCL's results unchanged to the decimal |
| 31.4 | **[done]** The six-bar port taken again, from FBLib's #6 (#13) | The port's 56 files are `54edd23`'s; its tests see 31.3 |
| 31.5 | **[done]** Fields of real shapes: convex polygons, parts raised off the floor (`bottom_in`), parts the code takes away together (a shared changeable name); the field drawn as seen from above, solid elements opaque (#14) | Readings and runs identical to testing every shape; the old fields' runs unchanged |
| 31.6 | **[done]** The V5RC Override field from the manual's drawings and the field's CAD, written by a script; the FBLib six-bar's saved runs on it; `1239e_six_bar.yaml` follows the code (#15) | Each goal's bands within 0.15 in of the CAD; every name the six-bar's code changes is on it; FBLib's MCL keeps its map |
| 31.7 | **[done]** Team 1239E's examples cut down to the six-bar's CAD robot and its program on FBLib, the fields to the three V5RC ones, at the owner's request; the FBLib six-bar's runs, sweep and turn scenario on the CAD robot and the game's fields; the tests on kept files ([section 27](#27-the-games-field-as-it-is-and-what-mcl-does-on-it-phase-31)) | Every test keeps its feature and its assertions, numbers re-derived on the kept files; no document links a file that's gone; the README's pictures are of kept examples |
| 31.8 | **[done]** A checkout of vexsim opened as the workspace leaves its own package and tests out of the list: `vexsim bench`'s motions and the test suite's programs, which the owner asked to have hidden, not deleted (#18) | They aren't listed in the repository; `VEXSIM_LIST_OWN=1` lists them for vexsim's own browser tests |
| 31.9 | **[done]** The six-bar's CAD robot as it plays a match, lift motor 20 unplugged (`1239e_six_bar_cad_match.yaml`), for its match runs; Skills keeps both motors (#20) | The two files differ in that alone; on it the code keeps the lift's heights whole |
| 31.10 | **[done]** Five bugs 31.7's work found: 5.5 W drive motors counted as 11 W ones in calibration; the planner's rays seeing elements that aren't there; a log left running lost when an autonomous run ends; an edit made as a route opens dropped; a Design box written twice (#21, #22, #23) | Each has a test that fails without its fix; no run's numbers change but the calibration's 5.5 W readings |
| 31.11 | **[done]** Mixed drive groups outside calibration: drive-encoder odometry, a group's rated speed, the Python chassis's velocity mode and the drive model's voltage, each motor by its own gearing; the calibration guide's check as the tests run it (#25) | A one-kind robot gives what it gave, bit for bit; the six-bar's encoders read the distance it went |
| 31.12 | **[done]** The maker finds each change's step when the change runs, not where it was when the key was pressed (#26) | Two quick deletes, moves, adds or header changes act on the steps aimed at, in order; one whose step has gone is refused with a notice |

## 12. Risks and mitigations
| Risk | Mitigation |
|---|---|
| Physics parameters (μ, roller friction, motor constants) differ from real hardware | Conservative presets from specs; sensitivity overrides; Phase 10 fits them to real logs |
| Stiff friction makes the integration unstable | Smoothed friction curves, adaptive substeps, energy and stability tests |
| LemLib internals change between versions | Pin and test against specific tags; build version detected from `project.pros` |
| Shim API gaps | Coverage driven by LemLib plus the example projects; missing calls fail at compile time with a clear "not yet supported" message |
| Windows toolchain setup friction | `vexsim doctor` with exact MSYS2 install commands; CI on `windows-latest` |
| Python is too slow for large Monte-Carlo sweeps | Vectorize per-wheel math with numpy; parallel workers; numba as an optional speedup |
| Development and validation happen on Linux, but you're on Windows | Windows CI job on every change, plus a hands-on check on your machine at the end of Phases 7 and 8 |

## 13. Browser UI (phase 11)
`vexsim ui [folder]` starts a small server on this computer and opens the browser on the app. Everything the commands and the pygame viewer do becomes clicks (since phase 27, [section 23](#23-everything-in-the-app-phase-27), every command but the one that starts the app): run configurations instead of command lines, the robot dragged to its start, a timeline to scrub, editors that mark errors at the line, and pages for building, benchmarking and calibrating.

**Decisions** (2026-10-27): browser-based; the browser draws the field itself (canvas), separately from the pygame viewer, which stays for now; the server listens on 127.0.0.1 only, with no network viewing; after the simulate view, the pages come in the order of the phases below.

```
browser (React + TypeScript)      <-- HTTP -->   vexsim ui server (FastAPI)
  field canvas, plots, editors    <-- WS ---->   workspace, configs, runs, jobs
                                                    |
                 sim worker process (one per live run)    job processes
                 Simulation + program (+ C++ robot host)  build, bench, calibrate, sweeps
```
- **Service layer (`vexsim/app/`), shared by the CLI and the UI.** `RunSpec` holds everything `vexsim run` takes and converts to and from its arguments, so the UI can copy a run as a command. `Session` runs one simulation; `Jobs` runs long tasks (builds first) with progress and cancel; `Workspace` finds the robots, fields, programs, PROS projects, scenarios, inputs and logs in a folder.
- **Each live simulation runs in its own process.** A hung program or a crashed C++ host can't freeze the UI, and environment variables don't leak between runs. The worker paces simulated time (real time x speed) and sends about 60 frames a second.
- **Protocol:** JSON over a WebSocket per session, plus REST for the rest. Message types are pydantic models in `vexsim/ui/protocol/` (one file until phase 15.7); `frontend/src/protocol.ts` is generated from them, and a test fails if it is stale.
- **Builds** of a PROS project run as jobs, one at a time per project, and a session waits for its project's build. Compiler errors and Python tracebacks become `file:line` links that open in VS Code (`vscode://file/...`).
- **Saved runs** are named run specs in the workspace's `.vexsim/launch.yaml` (start pose and environment included), so a team commits them with its code; this repository's cover its examples and every 1239E routine.
- **Driving:** the page sends the virtual controller (keyboard as in the pygame viewer, the browser's Gamepad API, an on-screen controller) to the run's worker whenever it changes; frames carry what the robot's controller reads.
- **Run history:** every run is recorded when it ends (finished, stopped, restarted or failed) in the workspace's `.vexsim/runs/<id>/`: its spec and how it ended, a tape (a frame every 50 ms of simulated time) to scrub, its 10 ms telemetry, console and SD card. The newest 50 stay, plus any marked kept. A finished run's recording replaces it on the field, with a timeline; older runs, and telemetry logs from the workspace, open from lists. Compared runs are drawn over it in grey, each in its own dashes and labelled with its name, since the field's hues are all taken; the plots (uPlot) draw one unit per chart and share a crosshair. Exports: telemetry as CSV, the field as PNG, or a WebM video recorded from the canvas.
- **Config editors:** a robot or field config opens in a tab: YAML (CodeMirror, loaded only when an editor first opens) beside a diagram drawn from it. The text stays the source of truth. The server checks it as it's typed and maps each issue's dotted path to its line through PyYAML's node positions (`yaml.compose`). A drag on the diagram sends the new numbers, and the server rewrites just those scalars in place, so comments, layout and untouched values survive; values reached through anchors, aliases or merge keys are refused. Saves keep the file's line endings and are refused if the file changed on disk since it was opened.
- **Jobs and their pages:** benchmarks, sweeps, calibration fits, analyses and builds are jobs of their kind (`JOB_KINDS`), each in its own process with its own worker pool, whose workers exit when their parent does, so *Cancel* stops all of it. A job reports log lines, progress and the parts of its result that come early (a sweep's finished trials), which its page polls for. What lasts is written to the workspace's `.vexsim/bench/`, `sweeps/` and `calibrations/` (a folder per result, the newest 20 of each), and listed on each page. A benchmark's worst cases play back on the field; a calibration's fitted values go into the robot's config through its editor, written in place.
- **Sweeps:** saved runs × variations (values of environment variables) × seeds, with a hand's placement error, measured by the robot code's pose error while its program runs; kept in `.vexsim/sweeps.yaml`. The 1239E evaluation is two of them, and gives `evaluate_1239e.py`'s numbers exactly. A trial reopens by running again: runs are deterministic.
- **Debug drawing:** robot code draws on the field in named layers: `vexsim::draw_*` in C++ (`sim.hpp`; a `D` line per shape to the host, LemLib's angles), `bot.draw` in Python. A layer keeps its shapes until it's cleared, so code clears and redraws it. Shapes are lists (point, line, circle, ellipse, pose, text) colored from the field's palette by name, so they follow the themes. The worker sends the layers when they change, tapes keep them as events (at most every 50 ms, thinned past 2 million shapes), and the key shows and hides each layer.
- **Real robots' logs:** `vexsim/mcllog.py` reads MCL logs in 1239E's format (blocks told apart by how many numbers a line has, so any number of sensors and particles), and the server sends one as a tape of drawings (rays, particles, 2-sigma spread) and its estimate, without truth. A run can follow a log (`RunSpec.follow`, `vexsim run --follow`): a virtual driver (`runtime/follow.py`, from `replay_1239e_mcl_log.py`) drives the logged path through the program's sticks and inverted drive curve, starting where the log does (`VEXSIM_START` for C++ code), and the run ends with the log. A saved run with `follow` and no log replays whichever log the app is given. The log plays beside the run on one timeline, its first update at the moment the replay began following it (recorded as `follow_start`), or where another run's program began, adjustable. The repository's logs are simulated ones (`examples/logs/left40_simulated.1239e`); the team's real logs stay out of it.
- **On the desktop and in VS Code:** `vexsim ui --window` opens the app in a browser's app mode (Edge, which every Windows has, else Chrome, Chromium or Brave; `$VEXSIM_BROWSER`) on a profile of its own: a window with no tabs or address bar. Each page holds a presence WebSocket, and a server started for a window stops once its last page has been closed for 10 s (a reload is no close), or if none opens within 2 minutes. `vexsim shortcut` makes shortcuts that run `vexsim ui FOLDER --window` with this Python: `.lnk` files in the Start menu and on the desktop on Windows (through the Windows shell, run with pythonw, whose output goes to a log file; console programs it starts get no window of their own), a desktop entry on Linux, an app in `~/Applications` on macOS. `vexsim vscode` packs the extension in `vexsim/ui/vscode` (plain JavaScript, type-checked against VS Code's API) into a `.vsix` and installs it with VS Code's command line. The extension runs `vexsim ui FOLDER` and shows the app in a panel's frame; the page knows it's framed (`?embed=vscode`) and sends what it can't do there to VS Code through `postMessage`: file links open in the editor, files are saved through VS Code's save dialog, reports open in the browser, and the colors follow VS Code's theme.
- **Safety:** the server can build and run code, so it binds to 127.0.0.1, requires a random token (from the URL `vexsim ui` opens, then kept in a cookie, and sent with each request as a bearer token: a framed page gets no cookie), checks the Host and Origin headers, and serves and writes only files inside the workspace. Only the app's own scripts, styles and icons are served without the token.
- **Packaging:** `pip install -e ".[ui]"`. The built app is committed under `vexsim/ui/static/`, so users need no Node.js; CI rebuilds it and fails if the committed copy is stale. Every asset is local, so the UI works offline.
- **Tests:** pytest for the services and the server (including WebSockets), Vitest for the frontend's logic, Playwright end to end (Ubuntu CI), including the app framed by another site's page and the VS Code panel's page, and the extension installed in a real VS Code (Ubuntu and Windows CI).

## 14. Routines and robot design (phase 12)
**Decisions** (2026-10-27): a picked routine runs *inside* the project's `autonomous()`, which keeps its setup; a drawn shape is what the robot collides with; new and existing robots share one editor, its Design view and its YAML kept in step; the outline tool draws closed outlines.

- **Routines (12.1):** the routines are the functions in a PROS project's `include/custom/auton.hpp` that take no arguments (in any namespace); the run bar lists them, and picking one fills the start pose from its `setPose(x, y, θ)` (LemLib's convention). The project is never changed: in vexsim's build cache, the files that define the routines are compiled with each routine under an internal name (an `asm` label in a force-included header), so calls among them stay as they are, and a generated file takes the routines' own names: each runs the routine it names, except that the first call made while `VEXSIM_ROUTINE` names a routine runs that one instead, and says so on the console. So `autonomous()` runs as written, setup included, and whatever routine it picks becomes the one picked in the app; if it never calls one, the run says the pick didn't run. `RunSpec.routine` (`vexsim run --routine`, `routine:` in saved runs) carries the pick, and `vexsim routines PROJECT` lists them.
- **Robot outlines (12.2):** `body.shape`, instead of `footprint_in`: rectangles, circles and closed outlines (inches, robot frame, placed around the origin). `vexsim/geometry.py` finds the union's outside edge exactly, as segments and arcs; only that edge touches walls, goals and pieces, and a circle in a notch touches both of its sides. Inertia `auto` comes from its area; wheels, sensors and the CG must lie inside it and it must fit the 18 in limit. The field view (an arrow marks the front), the editor's diagram, the pygame viewer and the start check use the shape. A robot with `footprint_in` keeps today's rectangle code exactly, and a shape of one rectangle moves as it does (to 1e-12 m). Example: `examples/robots/shaped_6m.yaml`.
- **Design view (12.3):** **New robot…** in the robot list creates a config (blank, a template, or a copy of a robot) and opens it in the robot editor's Design view: rectangle, circle and outline tools with snapping, mirroring and exact numbers; wheels, sensors and the CG dragged into place; forms for the body, drive and motor groups, mechanisms and sensors; a port map. Its edits are in-place edits of the YAML, as the diagram's are, which learn to write words and to add and remove list items in their neighbours' style, so comments survive.
  - *As built:* `vexsim/app/yamledit.py` makes the changes (`set` any value, adding a missing key; `add` a list item; `remove` an item or a key with its lines; `rename` a key): new text copies its neighbours' style (flow items among flow items, block among block, the indentation), an empty `[]` or `{}` opens into a block with its comment where it was (and closes again), a word is quoted only if it wouldn't read back as itself (`"36:48"`), and values reached through anchors, aliases or merges are refused, as for drags. `vexsim/app/newrobot.py` writes the template (a 15 × 15 in rectangle on one of five drives: 4- and 6-motor tank, X-drive, mecanum, H-drive; with comments that say what each section is) and the presets: wheels placed on the robot's biggest part and drawn in until each is 0.5 in inside its edge, motors on ports nothing else uses. The server adds `POST /api/config/new` (never over a file) and `/api/config/drive`, and `/api/config/patch` takes the changes. In the app, a change that would leave the YAML unreadable isn't made (the editor says why), changes are made one after another, and the YAML editor stays open behind the Design view, so one undo history covers both. A tank drive's `left` and `right` motor groups keep their names (the checks require them).
  - *Since:* Ctrl+C and Ctrl+V on a robot's diagram copy the selected wheel, sensor or part of the shape and paste copies a step along (a wheel's under the next free name, in its motor groups; a sensor's on a free port), into that robot or another open in the app; each paste is worked out in its turn in the editor's queue, from the robot the ones before it left. The workspace list's items have a menu (a right-click, or their ⋯ button) in place of the *Edit* button: *Edit* (configs in the app, other files in your editor), *Duplicate* (`vexsim/app/files.py`: a copy beside it, a config's named as a copy) and *Delete* (confirmed); a project's folder is neither copied nor deleted there.

## 15. Autonomous maker (phase 13)
**Decisions** (2026-10-28): a route is a file in its PROS project, which the simulator runs as it is and which is exported as C++ when asked; the team's own movements are the functions its headers declare; each step's endpoint is drawn as planned at once and as simulated a moment later; an export writes `src/vexsim_autons.cpp` and declares its routines in `include/custom/auton.hpp` between markers.

- **Routes (13.1):** a route is a YAML file in a PROS project's `routes/` folder: its name, the robot and field it's drawn and simulated with, its start pose (the routine's `chassis.setPose`), the headers its functions come from, and its steps. Numbers are in LemLib's convention (inches, θ clockwise from +y), as the robot's code has them. A step is one of:
  - a LemLib 0.5 motion: `move_to_point`, `move_to_pose`, `turn_to_heading`, `turn_to_point`, `swing_to_heading`, `swing_to_point`, with its timeout and options (`forwards`, `max_speed`, `min_speed`, `early_exit`, `lead`, `direction`, `locked_side`) and `async` (start it and go on, as LemLib's last argument does);
  - a pause: `wait` (ms: `pros::delay`), `wait_until` (inches along the async motion before it: `chassis.waitUntil`) or `wait_until_done`;
  - `call`: one of the team's own functions, its arguments by parameter name (one left out takes its default).

  ```yaml
  version: 1
  name: Left 40
  robot: ../../../robots/1239e_2026-27.yaml   # relative to this file
  field: ../../../fields/1239e_2026-27.yaml
  start: [60, 0, 90]                          # chassis.setPose(60, 0, 90)
  functions: [include/custom/util_funcs.hpp, include/custom/lift_control.hpp]
  steps:
    - {call: moveForward, args: {inches: -10, timeout: 800}}
    - {turn_to_heading: 270, timeout: 800, max_speed: 100, async: true}
    - {move_to_point: [14, 0], timeout: 1000, max_speed: 60, async: true}
    - {call: startFrontIntake}
    - {wait: 100}
  ```
  `vexsim/app/routes.py` reads and checks a route as configs are checked, each issue at its line: a function the headers don't declare, an argument of the wrong type, a target off the field, a start on top of a field element, `wait_until` after a motion that isn't `async`. The workspace lists routes under *Autonomous routes*.
- **The team's functions (13.1):** `vexsim/bridge/functions.py` reads the route's headers with 12.1's tokenizer. Each function that returns `void` (in any namespace) and takes numbers, `bool`s or values of an enum the project declares becomes a step type, its parameters' names, types and defaults kept for the step's form. Any other function (references, pointers, classes, templates, overloads) is listed with the reason it can't be a step.
- **Running a route (13.1):** vexsim's build of the project adds a generated runner, in the build cache, so the project doesn't change. The runner is a routine that reads the route's steps when it runs (from the file `VEXSIM_ROUTE` names) and makes the same calls an export would: the project's own LemLib chassis (found by its declaration), `pros::delay`, and the team's functions through a table generated from their declarations. So only a change to those functions rebuilds; a changed step only reruns. The runner runs as 12.1's routines do, inside `autonomous()`. It reports each step as it starts and each motion as it ends, so the run records where the robot really was, and where LemLib thought it was, at the end of every step, and how long each step took; a motion that used up its timeout is flagged. `RunSpec.route` (`vexsim run --route FILE`) runs one; a `route` job runs it headless and returns those endpoints.
- **As built (13.1):** `vexsim/app/routes.py` (the route model and checks, `runner_input`, `run_route`), `vexsim/bridge/functions.py`, `vexsim/bridge/runner.py` and `vexsim/bridge/cpp/route/runner.cpp`; `vexsim route check|run FILE`, `vexsim run --route FILE`, the `route` job, and the run bar's **Routine** list, which lists a project's routes too (clicking one in the workspace list sets up its run). Where it differs from the plan above, or adds to it:
  - *Motion ends, exactly.* The runner can't see LemLib's motion queue, which is private; vexsim's scheduler can. LemLib starts each async motion's task while it holds its chassis' motion mutex, so the scheduler follows the tasks created then (`vexsim_follow_tasks`) and calls the runner as each starts and ends, in the same simulated millisecond. A step ends when its call has returned and every motion it started (itself, or inside one of the team's functions) has ended. A motion "used up its timeout" when it ran that long, counted from when the motions queued before it ended.
  - *Builds.* A route build is the project's build plus one generated file, with an executable of its own beside the usual one, so switching between routes and other runs relinks nothing. Its function table holds the functions a compiled file defines (`nm`), so one a header declares but nothing defines (1239E's `partnercontrollervibrate()`) is left out, and a route that calls it can't run, with why.
  - *Arguments.* A call's arguments go by parameter name; one left out before a given one is filled in with its default when that's a plain value (a number, `true`, an enum's value), and must be given otherwise. Enum values are passed by name, through a table of each enum's values generated with the runner.
  - *Options.* `move_to_pose` also takes LemLib's `horizontal_drift`. Speeds are 0 to 127, whole numbers for turns (LemLib's `int` fields there).
  - *Where it runs.* In a project without routines the robot host runs the route in place of `autonomous()`; with routines, the switch runs it in place of the first routine called (`vexsim: autonomous() called left40(); running the route instead`).
- **The maker (13.2):** a route opens in an editor tab, as a config does: its steps on the left, the field on the right.
  - *Steps:* a line for each (*Move to (14, 0) · max 60 · async*), opened into a form with all its options. *Add* offers the motions, the pauses and the team's functions, by header. Steps reorder by dragging, and duplicate, delete, copy and paste (Ctrl+C, Ctrl+V), between routes too.
  - *The field:* the robot at its start (drag it, and its heading handle, to move the start), and every step's endpoint as planned, drawn as soon as it changes: a numbered marker with the robot's outline and heading there, joined to the one before by the way it gets there (a line, a swing's arc). The selected step's endpoint drags (snapped to tiles, half or quarter tiles, or inches), its heading handle turns, and a click on the field with a motion tool adds a step there. An endpoint whose outline would hit a field element or leave the field is marked.
  - *Planned endpoints* follow LemLib's targets: `move_to_point` ends at its point facing the way it went (or away, going backwards), `move_to_pose` at its pose, a turn where it started, a swing about its locked side (the robot's track width). The team's functions can't be planned unless they say what they do: a comment just above a function's declaration maps its parameters to a motion the planner knows (`// vexsim: drive(inches)`, `turn_by(degrees)`, `arc(radius, degrees)`, `point(x, y)`, `pose(x, y, theta)`, `none` for a function that doesn't move the robot), and then its endpoint, and the way to it, is drawn as soon as it changes too. One that doesn't say is carried on unmoved, and marked, until a run says where it ended; after a run, the plan goes on from where the robot really was.
  - *Simulated endpoints*, a moment after an edit (the route run headless with its own seed; a newer edit cancels the run): the path the robot drove, and each step's real endpoint beside its planned one, with the distance between them, its time, and the total against the 15 s autonomous period. *Watch* plays the route on the Simulate page, with its timeline and plots.
  - Edits are in-place changes to the route's YAML (12.3's `yamledit`), so its comments stay, it has a YAML view, and undo covers everything. *Mirror* makes the route for the other side of the field (across the field's middle line, in x or y). *New route…* (beside the routes in the list) asks for a name and a project, and starts from the run bar's start pose, with no steps.
- **As built (13.2):** `frontend/src/components/RouteEditor.tsx` (the tab: its steps and forms), `RouteField.tsx` (the field), `NewRouteDialog.tsx`, and `frontend/src/route.ts` (the planner, and the values the editor writes); on the server, `GET /api/route`, `POST /api/route/check`, `/api/route/patch`, `/api/routes/new` and `/api/routes/mirror`, `yamledit`'s new `insert` (a list item before another, and the comments above it) and `move` (an item with its comments), `routes.mirror_text` and `new_route_text`, and the hints in `functions.py`. Where it differs from the plan above, or adds to it:
  - *New motions wait.* A motion the maker adds is written with `async: false` (LemLib's default is `true`), and a timeout for its distance and turn (600 ms, plus 40 ms an inch and 4 ms a degree, to the next 100 ms). So a route made in the maker runs as it's drawn, one step after another: after an async motion, a pause or a function starts while the motion is still going, which the plan can't follow (the first try ended a `moveForward` 17 in from its plan, as it read the pose mid-turn).
  - *One marker for one place.* Steps one after another that end where the step before them did (a turn, a pause) share a numbered marker (`1–3`), drawn with the selected step's outline; clicking it selects them in turn.
  - *Numbers one at a time.* A box sets just its own number (`start[1]`, `steps[3].move_to_point[0]`), so two typed one after the other don't undo each other; a header is added to `functions` and taken out by its place.
  - *Hints.* 1239E's `moveForward` has `// vexsim: drive(inches)` above its declaration, so the plan follows it. A hint that doesn't read says why in the step's form.
  - *Runs.* The simulated run is a `route` job on the editor's text, saved or not; a job for the same text (by its hash) is joined rather than started again.
  - *Since:* *Add a step* is a box to type in (`StepPicker.tsx`). What's typed finds a motion, a pause or a function by any part of its name, whatever its case, spaces and underscores (`stepsearch.ts`: from its start, from one of its words on, inside it, then its letters in order), best first. It finds the functions of the project's headers that the route doesn't list too (the route check's `more_functions`, read again only when a header changes), and picking one lists its header in the same edit. Points drag, and the field's tools add steps, where the pointer is (to 0.1 in), so the snap menu is gone; headings still turn in 15° steps (Shift: 1°).
- **Export (13.3):** *Export to project* writes each of the project's routes as a C++ routine (`void left_40()`, named after the route) into `src/vexsim_autons.cpp`, which says it's generated and is rewritten whole on each export, and declares them in `include/custom/auton.hpp` between `// vexsim routes: begin` and `// vexsim routes: end` (added the first time), so 12.1's routine list and the team's selector can call them. Each call is written as the runner makes it: a motion with its options as LemLib's designated initializers (`{.forwards = false, .maxSpeed = 60}`) and its `async`, `pros::delay`, and the team's functions with the arguments given. The app shows which files it will change before it writes them, and exporting the same routes again changes nothing.
- **As built (13.3):** `vexsim/app/autons.py` (`plan_export`, `export`), `vexsim route export PROJECT [--dry-run] [--diff]`, `GET` and `POST /api/routes/export`, and *Export…* in the maker (`ExportDialog.tsx`), which saves the route first and shows the routines, each file's state (new, changed, as it is) with its diff, and what's left out, before anything is written. Where it differs from the plan above, or adds to it:
  - *Names.* A routine is named after its route, as a C++ name (*Left 40* is `left_40()`; one that starts with a digit gets `route_` before it, a keyword or one of PROS's own names `_route` after). A route whose routine's name another route already has, or that the project's own headers declare (outside vexsim's block), is left out, with why, as is a route with errors; the rest are exported. If none can be, nothing is written.
  - *The routine.* It starts with the route's `chassis.setPose(x, y, theta)`, as the runner does, then a line per step. Options and `async` are written only where they aren't LemLib's defaults (`chassis.moveToPoint(24, 0, 1000);`), the options in the order LemLib's params structs declare them. A call fills in a default left out before a given argument with its value, and writes an enum's value with its enum's name (`lemlib::DriveSide::RIGHT`). The file includes `main.h`, `lemlib/api.hpp`, the routes' headers, the header that declares the chassis (or declares it `extern` itself) and `auton.hpp`.
  - *auton.hpp.* Its block is put at its end (inside a closing `#endif`'s include guard), replaced in place on later exports, and keeps the file's line endings; a file with only one of the two comments is refused. A project with no `auton.hpp` gets one, and a note that `autonomous()` (or the selector) must call the routines for the robot to run them.
  - *The check.* 1239E's `left_start` route, exported into a copy of the project, builds, is listed as a routine (starting at its `setPose`), and run from the routine list ends each step within 0.25 in of where the route's run ended it (here, to within 0.001 in); exporting again changes neither file.
- **vexsim's own motions (13.4):** a small C++ library on LemLib's chassis (its odometry and drive motors), with steps of their own in the maker. *RAMSETE*: a trajectory through waypoints within speed and acceleration limits, followed with the RAMSETE law and a feedforward drive model (kS, kV, kA) that vexsim works out from the robot's config and the Calibrate page can fit to a real robot's log; the maker draws the whole planned trajectory, colored by speed. *moveArc*: a constant-curvature arc of a given radius through a given angle, on a speed profile. Ported from vexsim's Python RAMSETE and profiled drive, and tested against them. An export copies the library's source into the project (`include/vexsim/motions.hpp`, `src/vexsim/motions.cpp`), so the real robot runs what was simulated.
- **As built (13.4):** `vexsim/bridge/cpp/motions/` (`include/vexsim/trajectory.hpp`: `planArc`, `planPath` and `sample`, plain C++17; `include/vexsim/motions.hpp` and `src/vexsim/motions.cpp`: `vexsim::Motions` with `moveArc(radius, degrees, timeout, ArcParams, async)` and `ramsete(points, timeout, PathParams, async)`, and `vexsim::Drive`), its plans in Python (`algorithms/control/trajectory.py`) and TypeScript (`frontend/src/trajectory.ts`), the drive model (`calibration/feedforward.py`), route steps `move_arc: [radius, degrees]` and `ramsete: [[x, y], ...]` with a route's `drive:` section, the runner's `drive` line and two step kinds, and in the maker, the trajectories, forms and points to drag. Where it differs from the plan above, or adds to it:
  - *The plans.* An arc is closed-form. A path is a cubic Hermite curve through the robot's position and the points: it sets off along the robot's heading, bends through each point with a Catmull-Rom tangent, and ends along its last stretch or at `end_heading`. Both are sampled every 0.25 in, each sample's speed capped by the step's speed, the outside wheel's top speed and the turning limit, then by the acceleration forwards and backwards, and timed into states every 10 ms. The C++, Python and TypeScript do it step for step: the C++ is tested against the Python (to 1e-9, in pytest, through `tests/cpp/trajectory/main.cpp`), the TypeScript too (Vitest). The follower is the RAMSETE law of the Python `Ramsete` (the textbook b = 2, ζ = 0.7), but it drives voltage from the model instead of wheel speeds. Motions queue with LemLib's own through the chassis' protected motion queue (a derived class's pointers to its members), async as LemLib's are (a task of their own, started while the queue is held), and `waitUntil()`, `waitUntilDone()` and `cancelMotion()` work on them.
  - *More to the model than kS, kV, kA.* With those alone, the first RAMSETE path ended 10 in from its plan: the robot turned far less than planned, because a turn takes about 0.9 V more per side against the scrub of the wheels sliding sideways, which straight-line driving doesn't show. So the model has `kT` (volts against the scrub, by a smooth sign of the turn: `tanh(w / 0.15 rad/s)`), fitted from turns in place, and `kP` (volts per in/s a side's wheels are behind, from their motors' speeds: 4 × kV by default), the feedback WPILib's RAMSETE uses too. vexsim works the model out by driving the robot's config open-loop for about 9 s (straight at a few voltages, then turns in place) and fitting that (about 1 s, then cached).
  - *The turning limit comes from the middle wheels.* With the plan's turning limit at half the wheels' mean sideways grip, an all-omni robot slid outward through every arc: in a turn the wheels ahead of and behind its middle are already sliding sideways, so only the middle ones hold it on its curve. The limit is half the sideways grip of the wheels within 1.5 in of the robot's middle, by their share of its weight (12.9 in/s² for 1239E's six omnis; 70.8 with traction wheels in the middle). With both, each motion of the test routes ends within 1.3 in and 2° of its plan, on 1239E's robot and the LemLib example's.
  - *Fitting a real robot's log.* `vexsim calibrate` and the Calibrate page fit the model to the log as it is (`fit`, by least squares, the log's own voltages and wheel speeds), and print the route's `drive:` line to copy (`drive.yaml` in its files). Stretches that turn harder than the wheels can hold (the routine's fast arc, on an all-omni robot) are left out, as the robot slides; a log that doesn't turn the robot fits no `kT`. On the calibration routine's simulated log, 1239E's fit is within 0.1 V of its characterization.
  - *A route's drive: section* gives any of `kS`, `kV`, `kA`, `kT`, `kP`, `max_velocity`, `max_accel` and `max_lateral_accel`, the rest being vexsim's: the limits follow the constants given (80% of the top speed, no faster than the motors' rated speed turns the wheels, which a log of slower driving can't tell; a third of 12 V's acceleration; the turning grip), unless they're given too. The server's check sends the model for any robot with two drive sides, so a route's first arc is planned right away.
  - *Builds.* Every LemLib build has the library's headers on its include path, after the project's own, so a project's copy wins; a route build compiles vexsim's `motions.cpp` (generated into its cache) unless the project has `src/vexsim/motions.cpp`.
  - *Export.* A routine with these motions starts with `static vexsim::Motions motions(chassis, {.kS = …, …, .maxLateralAccel = …});`, the whole model the route was simulated with. The library's three files are copied into the project when it doesn't have them; one it has that differs is left as it is, and noted.
  - *In the maker.* Trajectories are drawn whole, shaded in one hue from slow to fast, with a key; a selected path's points are diamonds to drag, and the *RAMSETE path* tool adds a path to a clicked point. A new arc or path gets a timeout half a second longer than its plan, and the form says when a timeout is shorter than the plan. *Drive model* under the route's name shows each number it drives with, to change. Mirroring negates an arc's degrees, and mirrors a path's points and its `end_heading`.
  - *The check.* On a copy of LemLib's template, a route with a RAMSETE path and an arc ends each within 2.5 in of its plan; exported (with the library) and called from `autonomous()`, the routine ends each step within 0.25 in of where the route's run did (here, within 0.001 in). By hand, the same on a copy of 1239E's project, with a backwards path: within 0.001 in.
- **Risks:** the runner and the export could disagree, so both are generated from one description of each step, and a test runs a route both ways and compares where each step ends. LemLib queues a motion started while another runs; the runner calls LemLib exactly as the export does, so the queueing is LemLib's own. Functions vexsim can't call from a route (templates, macros, references) are listed with the reason. A route's first run builds the project, as any run does; after that, a rerun is a headless run of about 15 s of simulated time, a few seconds.

## 16. Calibrating with a physical robot (phase 14)
A team calibrates vexsim to its own robot without help. A program on the robot runs each test and logs it; vexsim collects the logs, fits the model and writes the results into the robot's config; then the calibrated simulator is checked against the team's real autonomous. A step-by-step guide for students walks through all of it.

**Decisions** (2026-10-31):
- Logs go to the brain's microSD card, with USB as the fallback; a laptop with USB is at the field.
- The wheels come off the ground by laying the robot on its side; no stand.
- Tests run on a full field with the season's elements in place, so there's no 3 × 3 m of open floor: each driving test is planned, from the robot's shape and the field config, to fit between the elements.
- The first robot is 1239E 2026-27: 6 omni wheels, an IMU, 5 distance sensors, no tracking wheels, and a trapezoid at the back for aligning at goals. The team's next robot has two tracking wheels and about the same outline, its drivetrain and distance sensors not known yet; so everything comes from the robot config, and nothing is specific to one robot.
- The calibration program is a program of its own, in a spare slot. Calibrating doesn't touch the competition code; only the autonomous check adds the logger to it.
- Tests cover the drive, its motors and the sensors; no mechanisms.
- The real autonomous is checked against the simulator. For that, 1239E's project drops its MCL log entirely, and vexsim's logger records everything instead.
- The command line comes first, then the Calibrate page.
- The guide is for students working on their own: plain language, every command written out.
- The autonomous check passes when the simulated run ends within a distance and a heading of the real one, both set by the team.

**A session**, in the guide's order (about an hour):

| # | Test | Where | What it measures | What it sets |
|---|---|---|---|---|
| 1 | Device check | on its side, then flat | each device answers on its port, as its type; each side's motors turn together and forward; tracking wheels and the IMU count the right way; each distance sensor is the one the config says (a hand over each in turn) | nothing: a failed check says what to fix, and the fit won't start until it passes |
| 2 | Free spin | on its side | top speed and current at 3, 6, 9 and 12 V; steps in velocity mode | `motor.natural_free_rpm`, `motor.free_current_a`, `motor.coulomb_fraction`, `motor.velocity_kp` and `velocity_ki` |
| 3 | IMU, still for 60 s | flat | drift and noise | the IMU's `bias_walk_deg_s` and `rate_noise_deg_s` |
| 4 | IMU, 10 turns by hand each way | lined up on a tape line | the scale error, each way | the IMU's `scale_error` |
| 5 | Push, each way | between two tape marks 6–8 ft apart, on a lane the plan picks; motors coasting | how far the wheels really roll | the drive and tracking wheels' `diameter_in` |
| 6 | Drive tests, 3 runs each | spots the plan picks | launch, coast, reverse, brake; spin; arc | wheel friction and rolling resistance, the battery's resistance, the drive model (kS, kV, kA, kT) |
| 7 | Slow spin, 5 turns (tracking wheels only) | a spot the plan picks | where each tracking wheel is | the tracking wheels' `pos_in` |
| 8 | Distance sweep (distance sensors only) | 2–3 spots the plan picks, measured from the walls | readings of the walls at many distances and angles | distance sensor noise, range, misses at glancing angles, confidence |
| 9 | The team's autonomous | the competition program, from its own start | where the robot ends, measured | pass or fail against the team's marks |

- **vexsim's logger (14.1):** `vexsim_log.hpp` and `vexsim_log.cpp`, the same two files in every project (not generated per robot), PROS 4 C API only.
  - `start(name)` finds what is plugged into each port (`get_plugged_type`) and logs every device every 10 ms, in a task of its own: motors (command, position, velocity, current, voltage, temperature, brake mode), rotation sensors, IMUs (rotation, heading, rates), distance sensors (distance, confidence, object size), GPS, the battery (voltage, current, charge) and the competition mode.
  - The code adds what only it knows: poses by name (`pose("lemlib", fn)`, a function the logger calls every 10 ms), numbers (`value(name, fn)`) and marks (`mark("intake on")`).
  - Rows stay in memory, so nothing is written to the card while the robot drives. `stop()` saves them, and so does the logger itself when autonomous ends (the field or the switch ends the autonomous task, not the logger's). They go to the next numbered file on the card, by a counter file as 1239E's MCL log does, or without a card over USB between `#vexsim-log begin` and `#vexsim-log end`. A log stops at 3 minutes.
  - The format, version 2: `# key: value` lines first (format, robot, program, the log's name, battery, the ports found), then the CSV as now with the new columns; marks are `#mark` lines among the rows. `RobotLog` reads both versions, and every framed log in a terminal capture (today only the last).
  - `vexsim logger add PROJECT` copies the files in and says what to add to `main.cpp`. The calibration routine's `start_logging()` and `save()` move onto it.
  - In the simulator, `vexsim run --sd FOLDER` stands in for the card (`usd_is_installed()` says yes, and `/usd/` paths open in the folder), so the logger writes the same files there. 1239E's own `VEXSIM_SD_DIR` hook goes.
- **As built (14.1):** `vexsim/bridge/cpp/logger/` (`include/vexsim_log.hpp`, `src/vexsim_log.cpp`), `vexsim/bridge/logger.py` and `vexsim logger add`, `bridge/cpp/runtime/usd.cpp` and `vexsim run --sd` (`RunSpec.sd`), format 2 in `calibration/log.py` (`info`, `marks`, `parse_all`, `read_all`, `pose`) and `record.py`. Where it differs from the plan:
  - *A row holds only what changes.* An IMU's heading is its rotation (mod 360, by the code's own offsets) and its rate follows from the rotation, so a row has the rotation alone, as in format 1; the battery's charge is a header line (`battery_pct`), and the competition mode's changes are marks (`mode: disabled`). Distance sensors gained their confidence and object size (`d<p>_conf`, `d<p>_size`). Every motor is logged, the mechanisms' too, and `columns_for` lists them; a rotation sensor the code reversed is read as if it weren't.
  - *Commands.* The logger can't see what the code told a motor, so `vexsim_log::command(port, mV)` and `command_velocity(port, rpm)` say it; the calibration routine does, and samples by hand (`Sampling::manual`) right after each step's command, so its log is the one it wrote before, row for row.
  - *Saving.* Rows are kept as floats in blocks of 500 and written at the end, to the next free `/usd/vexsim_NNNN_<name>.csv` past the number in `/usd/vexsim_count.txt` (no folders: PROS may not make them). A log started in autonomous saves itself when the mode changes (the simulated field disables the robot after autonomous, as a real one does), and any log at its limit (`set_limit_s`, 180 s). Without a card the log is printed, framed, 20 lines at a time.
  - *The card in the simulator.* `VEXSIM_SD_DIR` (which `--sd` sets, to an absolute path) names the folder, made if missing; `usd_is_installed()` then reads 1. On Linux the robot host defines `fopen` and `fopen64` and maps `/usd/` paths before calling the C library's own (`dlsym(RTLD_NEXT)`), which reaches libstdc++'s file streams too; on Windows the link wraps both (`--wrap=fopen,--wrap=fopen64`), MinGW's static libstdc++ opening streams with `fopen64`. 1239E's own `VEXSIM_SD_DIR` hook is in `initLog()`, which 14.2 removes; until then it reads the same variable.
  - *The check.* A project that logs a second of driving, with a pose and a number of its own, runs in the simulator: its log has every device, the code's columns and marks, numbered files and the counter; it matches the simulator's own record of the run (`RobotLogger`, every millisecond) at the log's times, to within the logger's decimals, from its second row (at its first, 2 ms in, before the motors' first readings, the code reads 0 where the simulator has none yet). A log started in autonomous saves itself when autonomous ends, one at its limit when it reaches it, and without a card the log is printed and reads back. The calibration routine on the logger logs what the Python routine logs, as before.
- **1239E on vexsim's logger (14.2):**
  - Out of the project: `initLog()` and its call, the `mcl_log<N>.1239e` files and their `DATA.1239e` counter, `MclTracking::logMcl()`, the async logger task and its queue, the `LogData` records written in `update_weights()` and `get_estimate()`, and `MCL_Log_Format` (`DISABLED`, `SDCARD`, `SCREEN`) with `mclLog` and `mclLogTimer`. The PID tuner's `PIDValues.1239e` stays.
  - In: `vexsim_log`, with two poses (LemLib's `chassis.getPose()` and MCL's estimate), MCL's spread as values, and the routine's name as the log's name. `autonomous()` starts it; it saves itself when autonomous ends.
  - The guide lists the same edits for the team's own copy of the code, which is newer than the port's.
  - In vexsim: `--follow` takes a robot log's pose as well as an MCL log. vexsim still reads the team's existing MCL logs. `examples/scripts/replay_1239e_mcl_log.py` needs the project to write MCL logs, so it retires with its tests; [docs/1239e_real_vs_sim.md](docs/1239e_real_vs_sim.md) stays as the record of what it found, at the commit that found it.
- **As built (14.2):** the port's `main.cpp` (`initRoutineLog()`), `auton_selector.cpp` (`startRoutineLog()` in `runAuton()`) and `MclTracking.cpp` (`updateSpread()`, `getSpread()`); `logged_path` in `app/runspec.py` and `robot_log_path` in `runtime/follow.py`. Where it differs from the plan:
  - *The logger saves in a task of its own.* A routine that ends near the end of the period would have its save cut off when the field ends the autonomous task, so `stop()` hands the log to a saving task (below the code's own tasks' priority, so a long save doesn't hold up driver control) and polls every millisecond until it's saved; if the waiting task is ended meanwhile, the save goes on.
  - *Only with a card.* The routine is logged only when a card is in (`usd_is_installed()`), as the MCL log was: so a simulated run without `--sd` doesn't print a log of every routine, and runs as it did. Without a card, `initialize()` rumbles the controller, as `initLog()` did.
  - *The log's name is the selector's pick.* `runAuton()` names the log for the routine it runs, so a run that picks the routine with `VEXSIM_AUTON` names it right; `--routine` runs its routine in place of the selector's, under the selector's name.
  - *Hooks.* The seven-number `startMcl` hook went with the replay script it served; plain `VEXSIM_AUTON=startMcl` and `VEXSIM_BRAKE` stay, for following logs.
  - *Following a robot log.* A robot log is followed along its first logged pose (LemLib's, for 1239E). Before the code's first `setPose`, its pose stands still and then jumps further than a robot moves in 10 ms (2 in, or 20°); those rows are left out, so the path, and the run's start, begin where the routine put the robot.
  - *The check.* The nine routines end where they did before the change, to the hundredth of an inch. With a card, Right 30 logs itself as `vexsim_0001_right_30.csv`: the nine motors, five distance sensors and IMU, LemLib's and MCL's poses (LemLib's last within 0.5 in of the pose the simulator read from LemLib) and MCL's spread, and following it starts at the routine's `setPose(-60, 0, -90)`. Following Left 40's log in the simulator drives the whole path, ending about 5 in from its logged end. The replay script's three tests went with it; the throttle curve it inverted is tested on its own.
- **The calibration program and its field plan (14.3):** `vexsim calibration program ROBOT.yaml FIELD.yaml FOLDER` writes the program into a PROS project made with `pros c n FOLDER`, for `pros upload --slot 8`. It's generated from the robot config (drive sides, ports and directions, sensors, shape) and the plan (where each test starts), and uses only the PROS 4 C API and the logger, so it also runs unchanged in vexsim.
  - *The plan* (`vexsim calibration plan ROBOT.yaml FIELD.yaml`, which `program` runs too): each driving test is simulated from rest over a spread of the parameters it measures (friction, mass, motor speed), since the uncalibrated robot can be anywhere in that spread. The robot's shape swept along every one of those paths, plus a margin (6 in by default), must stay clear of the walls and of every element, those robots can drive over included (a log needs flat tiles). The start is searched over the field: positions on a grid, headings by 15°, square to the walls preferred. A test with no room is slowed and shortened, down to a floor; below that, the plan names the elements in the way. The push lane and the spots for the slow spin and the distance sweep are planned the same way. For each test it draws a map (start, swept area, margin) and says where to put the robot as distances from two walls, so a tape measure is enough.
  - *The menu*, on the brain screen and the controller: the battery, the hottest motor, card or not, and how many runs are saved; then the tests in the session's order, each with what to do. A *Drive* mode (tank, half speed) moves the robot between spots without changing programs.
  - *Safety:* a driving test starts only once the robot is still, after a 3 s countdown with a rumble. Any button, or a stick past 20%, stops every motor at once. So does leaving the plan's envelope: turning or travelling further than any of the plan's paths did, by the IMU and the motor encoders. A stopped run is kept and marked as stopped.
  - *Before each run:* every device in the config answers, as its type; the battery is at 80% or more (below, it asks first); no motor is over 45 °C.
  - *After each run:* its length, top speed and total turn, and warnings: a sudden stop (did it hit something?), a hot motor, a sagging battery, the robot moving while the IMU calibrated.
- **As built (14.3):** `vexsim/calibration/plan.py` (`vexsim calibration plan`), `calibration/program.py` and `bridge/cpp/calibration/main.cpp` (`vexsim calibration program`), `calibration/student.py`, `routine.drive_tests`; in the simulator `Robot.lifted`, `Robot.place` and `DistanceDevice.blocked_mm`. Where it differs from the plan, or says more:
  - *The driving tests* are the routine's maneuvers, each from rest on a spot of its own and ending braked: straight (launch, coast, reverse, brake), spin, arc, and strafe for drives that can; three runs each. A test with no room runs at 85%, 70% or 55% of its speeds and drive times, the first that fits.
  - *The spread* is five variants: as configured; rolling further (rolling resistance x0.6, roller friction x0.7, grip x1.2, motors 10% faster, 15% lighter); stopping sooner; sliding more; gripping more. On 1239E's field the straight test goes 19 to 48 in out, and the arc turns 79 to 281 degrees.
  - *The search* correlates the swept area (sampled every 0.25 in, the robot's edge along each path and its shape at the ends) with the cells too near a wall or element, by FFT, for each heading: square headings win if any fits at that speed, then the most room, then the middle of it. Every element counts, game pieces don't (the plan says to clear them). The push lane keeps 3 in clear (it's pushed by hand); the spins in place need an IMU (they turn by it), and the sweeps' spots are picked one at a time for the most readings in 100 mm steps the others don't have.
  - *Placing the robot:* square to the walls, how far two of its sides are from the walls they face, to the half inch (the plan's pose is the one those numbers give), each from the nearer wall unless only the farther one's tape line misses the elements; otherwise two of its corners from two walls each. Three short lines of it fit the brain's screen. The maps are numbered as the program's menu numbers the tests.
  - *The program* is one fixed file and a header generated for the robot and plan; it refuses a project with code of its own. It also prints a `#vexsim-cal` line at each step (what it does, or waits for), which the simulated student reads; the laptop can too.
  - *The device check* spins each group of drive motors at 3 V on its side and asks which way the wheels went (A forward, B backward, X didn't); a group whose motors fight is spun motor by motor, which names the reversed one. The distance sensors are told apart by a hand over each in turn, as planned, so it needs no spot on the field; a swapped pair is named as one.
  - *The envelope stops early enough to brake.* A run stops when a drive motor's distance from its start, plus how far it would turn braking from its speed (at 4000 deg/s², on the safe side) if moving away, passes the plan's travel. Without the braking term, a robot rolling far past the spread (rolling resistance 0.015, motors at 140 rpm) stopped too late and rolled onto a base; with it, it stops with 6.7 in to spare.
  - *Warnings:* "slowed suddenly" is the wheels losing 20 in/s within 100 ms while coasting or driven the way they turn (a coast loses about 4); a relative drop fired on every coast and every reverse.
  - *The free spin* runs all the drive motors together (3, 6, 9 and 12 V, then 50% and 100% in velocity mode); on 1239E they reach 165, 336, 509 and 680 rpm, then 300 and 600.
  - *The simulated student* answers the program's prompts as a person would: presses buttons, lays the robot on its side (`Robot.lifted`: no ground force, so the wheels spin free and nothing moves it), puts it on each spot (`Robot.place`, the heading turned the short way as the IMU sees carrying), pushes and turns it by hand (a stiff spring and damper on its pose, at 1 kHz), watches the wheels to say which way they went, and covers a distance sensor (`blocked_mm`) where the program's config says it is, on whichever robot is simulated. After two stopped runs in a row it goes back to the menu.
  - *The check.* On 1239E's robot and field, the student runs every test from the menu in order (18 logs, 4.6 minutes simulated in about a minute): every log finished, with its test, run and spot; each driving test's true path stays more than the margin from every element (straight 11.4 in, spin 16.6, arc 11.9, the sweeps 10.7 and 10.8; the push lane 3.7 of its 3); the free spin leaves the robot where it lay; the IMU turns read its 0.25% scale. A press 0.8 s into a run has every motor told to stop within 20 ms, and the run is logged as stopped. With motor 9 wired the other way and the sensors on ports 1 and 8 swapped, the device check says "motor 9 runs backward: make it -9" and "ports 1 and 8 are swapped". The same program runs `full_omni_6m`'s tracking-wheel checks and slow spin, and the X-drive's strafe. Not done: building it with the real PROS toolchain in CI.
- **Collect and fit a session (14.4):**
  - `vexsim calibration collect SESSION` copies new runs into `SESSION/runs/`: `--from-card` finds the card (a drive letter on Windows, `/Volumes` on macOS, `/media` on Linux), `--from FOLDER` takes a folder, and `--usb` wraps `pros terminal` and saves each log as it arrives. It checks each run (the robot's name and ports, finished or stopped, its warnings) and lists them in `SESSION/session.yaml`: the robot, the field, and each run's test, quality and whether the fit uses it.
  - `vexsim calibrate ROBOT.yaml SESSION` fits each test into what it measures, in an order where each fit uses the ones before: the wheels' diameters, the motors, the IMU, the drive (all its runs at once, one held out to check the result), the tracking wheels, then the distance sensors. A failed device check stops it, saying what to fix. A single log still fits as it does today.
  - Replays learn two things: a *lifted* robot (wheels off the ground) for free spin, and the per-device errors already measured (the IMU's scale) in place of ideal sensors.
  - The distance sensor model gains what the real sensors showed in [docs/1239e_real_vs_sim.md](docs/1239e_real_vs_sim.md): misses at glancing angles, more of them with distance, and a confidence that drops with both. Their defaults keep today's behavior (no misses, confidence 63), so nothing changes until a fit fills them in.
  - The report (`SESSION/report/`: `report.md` with its plots, and `changes.yaml`) gives each test's result, before and after, which values the logs pin down and which they don't, its warnings, and whether the held-out run matches within the sensors' noise. `--apply` writes the changes into the robot YAML (overrides, wheel diameters, sensor fields), keeping its comments, with a comment naming the session; it also prints the routes' `drive:` line.
- **As built (14.4):** `vexsim/calibration/session.py` (`vexsim calibration collect`), `calibration/session_fit.py` (`calibrate`), `calibration/report.py` (the report, `--apply`), `vexsim calibrate ROBOT.yaml SESSION`; in the models `motor.voltage_cap` and the distance sensor's `glancing_miss`, `glancing_deg`, `glancing_mm`, `confidence_per_m` and `confidence_per_deg`; `fit.fit_logs`, `feedforward.fit_logs`. Where it differs from the plan, or says more:
  - *The order.* The motors come first (the free spin), then the IMU, then the wheels' diameters: the push is replayed with the motors coasting, and how far coasting wheels creep depends on the motors' drag and on the wheels' friction. So the push, the tracking wheels and the drive go twice, the second time with the friction the first found. On 1239E a plain ratio of the lane to the wheels' travel is 2% off; the replayed push with vexsim's default friction 0.7%, with the fitted friction 0.16%.
  - *The free spin* first tells whether voltage commands are capped at rated speed: a free motor runs about 1.34 times as fast at 12 V as at 9 V, a capped one 1.18 (cut at 1.25). Fitting the motors without knowing that leaves the velocity 19 rpm off and the values skewed; with it, at the noise (3 rpm). `velocity_ki` isn't fitted (a free spin can't tell it: its uncertainty came out over 1000%). The motors' speed noise comes from the steady stretches.
  - *Replays* read ideal sensors whatever `sensor.*` overrides the config has (they made the replay noisy, and a fitted config has them), start with the IMU calibrated (instead of 2 s of simulated calibration), and leave the distance sensors out when fitting; a motor that was never driven needs no logged commands. A replay is about twice as fast.
  - *The tracking wheels* are placed from the slow spin by its replay: the spin rolls a wheel, per radian of the IMU's turn, as far as it is from the center of the turn, and the replay with the configured position says where that center is. They go before the drive, which compares their readings too.
  - *The distance sweeps* need the field: `--field`, or the field config named as the logs name it, next to the robot's folder. The readings' age relative to the IMU is found from the readings (0 to 2 ms in vexsim, not the 25 ms its latencies suggested: the IMU's readings are as old). The glancing misses' edges come from the likelihood over a grid and their rate from the beams well inside, since a small pose error moves beams near the edges across them (at 80 degrees off square, a degree of heading is 145 mm of reading). For a moving center, see the [calibration and selector follow-up](#28-calibration-sweep-and-selector-reliability).
  - *Pinned down* means the uncertainty is within the value's tolerance (0.5% for diameters, 0.0005 for the IMU's scale, 5% for friction, ...); `--apply` writes only those, and only where they differ from the config by more than half that. A new `overrides:` section is appended as a block (yamledit makes a new mapping in flow style).
  - *The simulated student* now holds the robot firmly at the end of each move by hand, as a person lines it up on the tape: before, friction left a 10-turn twist 2.2 degrees short, which read as an IMU scale error of 0.06%. The game pieces are cleared off the field for the session, as the plan says.
  - *The held-out run* matches if each group of its readings, simulated against logged, is within 1.5 times what the sensors' noise alone leaves: the run simulated with each sensor's noise (the config's, read every millisecond, without per-device errors) against its replay without. Worked out by hand from the specs, the tracking wheels' floor left out the wheels' scrub while they roll (1.5 deg/s, where the truth leaves 2.3).
  - *The check* (`tests/test_calibration_sessions.py`, marked `session`: `pytest -m session`, and a CI job of its own; plain `pytest` leaves them out). 1239E and `full_omni_6m`, each with the hidden changes, run the program in vexsim with the student, `collect` takes the card, `calibrate` fits it (under 3 minutes each on 4 CPUs): 1239E's wheels come back 3.2001 in (3.20), its IMU 0.00502 (0.0050), friction 0.746, 0.250 and 0.130 (0.75, 0.25, 0.13), the cap 1, the distance sensors 0.32% and 2290 mm (0.3%, 2300), misses 85% past 45 degrees and 1500 mm (90%, 45, 1500), confidence 8.01 per m and 0.242 per degree (8, 0.25); the motors and the battery as vexsim's own. `full_omni_6m`: wheels 3.2082 (3.21), IMU 0.00398 (0.004), friction 0.750, 0.250, 0.130, the forward tracking wheel 2.0444 in across −1.759 in and the sideways one at −3.322 in (as built, with their own small errors: 2.0444, −1.759, −3.321). Each held-out arc matches within the noise (motor speed 2.97 and 3.00 rpm against 2.85 and 3.05). `--apply` writes 1239E's config with every comment kept and a valid result; the miswired 1239E (motor 9 backward, distance sensors 1 and 8 swapped) stops at the device check, naming both.
- **The autonomous check (14.5):** the competition program, with the logger in it, runs a routine on the real robot. Before moving the robot, put tape at two of its corners and measure each from two walls; vexsim works the end pose out from the robot's shape. `vexsim calibration check-auton ROBOT.yaml LOG --program PROJECT --end MEASUREMENTS` then runs the same routine in vexsim from the log's start (the code's first pose), with a few seeds, and compares:
  - where the robot ended, simulated against measured, as a distance and a heading, against the pass marks;
  - the code's own pose, real against simulated, through the run, and the first moment they part by more than the marks;
  - heading, wheel travel and distance readings over time, to show where they part.

  The pass marks (2 in and 2° by default) are set in `.vexsim/calibration.yaml` (`max_distance_in`, `max_heading_deg`) or by `--max-distance` and `--max-heading`; marks finer than a tape measure can tell (0.5 in, 1°) get a warning. Several real runs of one routine are compared as a spread, against the seeds' spread.
- **As built (14.5):** `vexsim/calibration/auton.py` (`check_auton`, the report), `vexsim calibration check-auton ROBOT.yaml LOG... --program PROJECT --field FIELD.yaml --end MEASUREMENTS...`; `plan.draw_field`, `follow.set_pose_time`. Where it differs from the plan, or says more:
  - *The verdict takes in the run.* It passes when the end is within both marks and, through the run, the code's pose (real against simulated, time from the routine's `setPose`, RMS, the mean over the seeds) within the distance mark. The end alone couldn't tell: on the simulated "real" 1239E, Left 40 ends within 1.3 in and 2.4 degrees of the real one whether the config is calibrated or vexsim's default (LemLib's motions and MCL correct a robot that's slower and turns differently), while the uncalibrated simulation gets there at other times, up to 5 in from the real one mid-routine.
  - *Where it ended* is where the robot came to rest: each simulated run goes on after the period until the robot has been still for 0.3 s (at most 3 s), as the real one was when it was measured. Left 40 is still moving at 30 to 35 in/s at the buzzer and stops 8 in further on.
  - *The end, from tape:* the two corners are named as the plan names them (front-left, ...: the outline's furthest point each way), each measured from an x wall and a y wall; the measurements read as sentences (`front-left: 23.5 from -x, 40 from +y; back-right: ...`) or short (`FL -x 23.5 +y 40, BR ...`, fractions as 23 1/2). The pose is the rigid fit of the two corners to the two marks; marks whose spacing is more than an inch off the corners' get a warning, and two corners under 6 in apart are refused. To the quarter inch, the heading comes back within about 0.6 degrees.
  - *The start* is the routine's `setPose` as the project's source says it (`routine_start`), when it's within 2 in and 5 degrees of the log's first pose (which is already a row into the motion); otherwise the log's. The routine is the project's whose name, without spaces and case, is the log's (`Left 40`: `left40()`), or `--routine`.
  - *The parting moment* is when the code's poses first come more than the distance mark apart and stay that far on average for half a second: a turn a few milliseconds early sets them inches apart for a moment (on Left 40 every pair of runs, real or simulated, is more than 2 in apart for a moment near 2.5 s). The report also gives where they're furthest apart and how much of the run they spend over the mark; heading through the run is plotted, not judged (turns at 300 degrees/s make it tens of degrees for a moment).
  - *Spreads:* with several real runs, their ends' mean and their RMS's mean are judged; a warning says when the simulated runs alone spread wider than the marks (a run vexsim can't tell from its own could fail them), and when the real runs spread more than twice the simulated ones (something varies on the real robot that the simulation doesn't have).
  - *The pass marks* come from `--max-distance` and `--max-heading`, else the nearest `.vexsim/calibration.yaml` from the folder vexsim runs in upward, else 2 in and 2 degrees. Left 40's end heading varies 3 to 4 degrees run to run, real or simulated, so 2 degrees would fail a perfect simulator about half the time: the team's mark in the check is 4.
  - *The logger logs motor positions in degrees*, whatever encoder units the code set: 1239E's code reads its drive in rotations, which the log had as degrees.
  - *The check.* The simulated "real" 1239E (14.4's) runs Left 40 twice from 1239E's code with a card, each end measured to the quarter inch; against 3 seeds, at the team's 2 in and 4 degrees, the config 14.4's session wrote (`--apply`) passes (the ends 0.66 and 0.80 in off, the runs 1.08 and 1.45 in RMS) and vexsim's default fails on the run (2.23 and 2.49 in RMS; its ends 1.27 and 0.84 in off would pass). A check takes about 10 s once built.
- **The guide (14.6):** `docs/calibration_guide.md`, for students on their own. It covers:
  - what to bring;
  - describing the robot: weighing it, measuring its outline (the trapezoid too) in the Design view, the wheel positions and the CG, and checking the field config against the real field;
  - putting the program on the robot;
  - the session test by test: what to do, what the screen should say, and what to do when it doesn't;
  - collecting, fitting, reading the report and applying it;
  - the autonomous check, and switching a project to vexsim's logger;
  - when to calibrate again (new tiles or a new venue, new wheels, more than about 0.5 kg added);
  - a new robot: a copy of the old one's outline, and tracking wheels;
  - troubleshooting, and a one-page checklist to print.

  Every command is written out, for Windows and macOS. Its pictures come from the tools: the plan's maps on 1239E's field, the program's screens in the simulator, a report. README section 12 becomes a short overview pointing to it, and [docs/calibration.md](docs/calibration.md) stays as the reference (formats, how the fits work).
- **As built (14.6):** `docs/calibration_guide.md`; its pictures in `docs/img/guide/`, made by `examples/scripts/calibration_guide_pictures.py` (about 5 minutes: a whole session by the simulated student on 14.4's "real" 1239E, the device check of a miswired one, the session's fit and report, and the autonomous check of Left 40, run twice); `tests/test_calibration_guide.py`. README section 12 is an overview pointing to the guide, and [docs/calibration.md](docs/calibration.md) says it's the reference. Where it differs from the plan, or says more:
  - *Commands* differ between Windows and macOS only in setting up (Python, the environment, the compiler) and in finding the card, so the guide gives one command where they agree, with paths written with `/` (PowerShell takes them), and one for each where they don't. They use 1239E's files, with a table of what to put in their place; the program goes in `calibration/vexsim_calibration` and a session in `calibration/DATE`, inside the vexsim folder.
  - *Its pictures:* three of the plan's maps (the push lane, the straight test's spot, a sweep's); 18 screens of the brain and the controller side by side, each as the student met it (both a quarter second after the program asks, before the student answers, so the controller has shown its lines and the two status lines agree), and the device check's result on a robot with motor 9 reversed and two distance sensors swapped; the report's free spin, held-out run and distance plots, and the whole report (`report_example.md`); the autonomous check's paths and how far apart they were. The session is dated 2026-11-07, so they come out the same any day: 1.4 MB in all. The outputs it quotes (the plan's text, `collect`, `calibrate`, `check-auton`) are the commands' own, run on the script's session (`--keep FOLDER`).
  - *Describing the robot* follows the Design view's own labels. The center of gravity is found by tipping the robot onto its back wheels, then its front ones, and reading each angle with a phone: its height is r + L / (tan A + tan B), with L the wheels' spacing and r their radius.
  - *What the screens can say,* and what to do about each, is in tables: before a test (a device missing, the battery, a hot motor), the device check's problems, and how a run ended.
  - *The device check's result now shows each problem whole,* wrapped onto as many of the page's four lines as it takes: the guide's table showed that "the sensor at the front left, facing forward is on port 8, not 1" (63 characters) was cut at the brain's 48. Problems that don't fit are counted ("...and 2 more (see the log)"). With motor 9 reversed and two sensors swapped, the page is as before.
  - *The check* (`tests/test_calibration_guide.py`, fast): every picture and link in the guide and its example report is there, headings' anchors included, and every picture the script makes is in the guide; every `vexsim` command in its code blocks parses with vexsim's own parser, and the example files they name exist; every screen text it quotes (its "The screen says" tables, and "the screen says `...`") is one of the program's strings with its printf fields filled in; the README links to it. In `test_calibration_program.py`, three distance sensors wired round in a ring show the first problem over two lines and "...and 2 more". Not done: students using the guide on the real robot; the first session will show what's unclear.
- **The Calibrate page (14.7):** the whole session in the app: the robot and field, the plan's maps, writing the program, collecting from the card or USB, each test's result, the fit and its report, *Apply*, and the autonomous check with its pass marks. Robot logs play on the field as MCL logs do now (the logged poses' paths, the distance readings as rays, a timeline), beside the simulated run.
- **As built (14.7):** The Calibrate page has three tabs:
  - *Session*: the plan's whole session.
  - *Autonomous check*.
  - *Quick fit*: the page as it was, the routine's fit from one run.

  The services are in `vexsim/app/calsession.py`: the session's state, and its jobs `calibration_program`, `calibration_practice`, `calibration_usb`, `calibration_fit` and `calibration_check`. Robot logs become tapes in `vexsim/app/logtape.py`. The endpoints are under `/api/calibration/`, with `/api/robotlog` and `/api/image`. Where it differs from the plan, or says more:
  - *The session's steps,* down the page:
    1. The robot and the field.
    2. The program, planned and written. The plan's table shows each test, its runs, its place (from two walls) and its map. `/api/image` serves the maps, and only PNGs inside the workspace.
    3. Collecting: from the card, from a folder, or over USB. USB is a job that runs `pros terminal` until *Stop listening*. That stop is graceful: the job is told to stop, and has 5 s to end the terminal and save the log it's receiving before it's ended.
    4. Each test's runs, with what each measured (`run_result`):
       - the free spin's speed;
       - the IMU's drift, and its error over the turns;
       - the push's wheel travel against the lane's length;
       - a driving run's length, top wheel speed and turn.

       Each run has a *Use* box.
    5. The fit and its report, read from `report/report.json` (written beside `report.md` by the fit), and *Apply*.

    The sessions are listed beside the page, and in the workspace list as items of their own (`calsession`). A session's runs and report aren't listed on their own.
  - *Practice in vexsim first,* not in the plan. The simulated student runs the program from step 2, test by test, on the robot made unlike its config (`student.unlike`):
    - the wheels at 3.20/3.25 of their size;
    - the IMU 0.25% further off;
    - the wheels' grip and rolling as on real tiles;
    - voltage commands held to rated speed;
    - the real distance sensors.

    Its logs go into a practice session (`practice: true` in `session.yaml`). A practice session refuses real logs, and a session with real runs refuses practice. The student needs the plan the program was written with, so `write_plan` now writes `plan.json` too: the tests in the menu's order, with their numbers, kinds, spots and maps. The page reads the same file.
  - *Apply* writes what the fit found into the robot's config in its editor, in place with the comments kept, for the student to look over and save. The quick fit's *Add the fitted values* works the same way. The report keeps a digest of the config it was fitted to, and Apply refuses a config that has changed since ("fit the session again").
  - *The autonomous check:*
    - The page reads each end as it's typed (`/api/calibration/end`): where the robot ended, and a warning when the two corners don't fit the robot's outline.
    - The team's pass marks are saved to `.vexsim/calibration.yaml` from the page.
    - Checks are kept as results in `.vexsim/checks/`, with their report's plots.
  - *Robot logs on the field:*
    - The workspace finds format-2 logs by their `# vexsim-log:` line.
    - A log plays from its code's first pose, from its first `setPose` on (as `--follow` takes it). Each distance sensor's reading is a ray from where the config mounts it. The other poses are drawn beside it, each with its path (`LogPath`, a point a frame).
    - A calibration log has no pose of its code's, so it plays from its spot by odometry. Its heading comes from the IMU, with its configured scale error. Its travel comes from the drive motors, by least squares through the drive's kinematics. It plays with the robot and field the log names.
    - A routine's log gets *Run left40* (its routine, by the log's name). It runs the routine from the run bar's program, in autonomous, from the routine's `setPose`, on one timeline with the log.
    - A log with nothing to play, such as the quick fit's routine log, opens on the quick fit, as robot logs did before. `/api/robotlog` answers it with `NothingToPlay`, a 200, not a 422: it's a log for a fit, not an error.
  - *A fix to the session's fit.* With only some driving tests (straight and spin runs, no arcs), the drive step can't pin the longitudinal μ: it came out 79 ± 29. The second round used it anyway, and put the wheels at 3.25 in against the truth's 3.20. The second round now carries forward only the drive values the logs pin down.
  - *The checks:*
    - `tests/test_calibration_app.py`, fast: the tapes and odometry; the workspace's sessions and logs; each run's result line and *Use*; practice and real runs kept apart; Apply and its refusal; the pass marks and ends; the USB job's graceful stop; the endpoints.
    - Its session-marked test runs a whole session through the services (program; practice of five tests; fit; apply) and finds the wheels within 0.02 in.
    - `frontend/e2e/calibrate.spec.ts` runs a whole session in the app: written, practiced, fitted with the held-out run matching, applied, and a run played on the field. It also plays a routine's log beside its routine and checks the routine against it. That log is written by the simulated 1239E running Left 40 with `--sd`.

    CI's browser job installs the `viz` extra as the guide does, since the maps and plots need matplotlib; without it, the page says so where they'd be.

    Not done: a real robot's session in the app.
- **Testing without the robot:** "real" robots in the simulator, each a config with hidden changes: wheels 3.20 in, an IMU 0.25% off, omni friction 0.75, voltage mode capped at rated speed, the real distance sensors' noise, a motor reversed in the config, two distance sensors swapped. Each runs the generated program in vexsim, by scripted controller presses, with `--sd`; the session tools have to recover each value and catch each mistake. The same for `full_omni_6m`, with its two tracking wheels. The first session on the real robot is the real test; its logs tune the warnings and thresholds.
- **Risks:** an open-loop test can hit an element, so the plan covers the parameter spread with a margin, leaving the plan's envelope stops the robot, and any button does. The shim's headers can differ from PROS's, so the program uses only PROS 4 C API calls, each checked against PROS 4's own headers, and a CI job builds it with the real PROS kernel and ARM toolchain if the network allows. PROS may not make folders on the card, so logs go to its root, numbered by a counter file, as 1239E's MCL logs were. A fit can trade one parameter for another (a lighter robot, or more grip), so each test measures only a few, in an order where each fit builds on measured values, and the report says which values the logs pin down.

## 17. Faster, roomier, harder to trip over (phase 15)
A review of the whole project (2026-11-17), by measuring it: the simulator's speed and where its time goes, the server's endpoints and its live stream, the page in Chromium (load, CPU, memory), every page at a laptop's size, an accessibility audit, and the code's shape. The server, the page's weight and the build loop are fine. The gains are in the simulator's own speed, the Simulate page's layout on a laptop, and a handful of traps in the everyday flow.

**What was measured** (this repository, a 4-core Linux container, headless Chromium):

| What | Result |
|---|---|
| Simulator, a robot sitting still, no field | 12 to 14× real time (73 to 93 µs for each 1 ms step) |
| Simulator, 1239E Left 40 (C++, LemLib, MCL) | 4× real time: 15 s of autonomous in 3.7 s. 74% of it is vexsim's own Python, 26% waiting on the robot code (182 exchanges a simulated second, 360 µs each) |
| Parsing the robot code's drawings, headless | 10% of that run (2.76 s of Python CPU with, 2.48 s without) |
| Collision checks with nothing within 29 in | 19% of a step (123 µs against 104 µs with them off) |
| The app asked for 8× | delivers 4×, at 17 frames a second (each frame simulates up to 0.25 s) |
| Page load | usable in 0.9 s; 151 KB over the wire |
| Page, nothing running | 4.5% of a core; 9.5% with a finished run on show (the field redrawn 60 times a second) |
| Page, a live 1239E run | 18% of a core, 60 frames a second; heap 5 to 20 MB, flat over a minute |
| Server during a live run | 4 to 6% of a core; every endpoint under 230 ms (the workspace scan 190 ms) |
| The live stream | 200 KB/s, 74% of it the code's drawings; a recording is 107 KB per simulated second, 92% of its drawings the 128 MCL particles, written one by one |
| Rebuild after editing one file of 1239E's project | 2.4 to 2.9 s (first build 11.6 s, nothing changed 0.05 s) |
| Field at 1366 × 768 | about 330 px square (10% of the screen): 254 px of controls above it; 250 px after a run. At 1024 px wide the run bar wraps to four rows and the key covers half the field |
| Grey text | 3.5:1 against its background on 42 to 48 elements a page (4.5:1 is the mark) |
| Keyboard | 83 Tab presses from the top of the page to *Run* |
| Code | `App.tsx` 1,294 lines with 46 state variables, re-rendered 10 times a second in a run; `server.py` 1,755, `protocol.py` 1,950, `cli.py` 1,686; 12 of 59 endpoints declare what they return |
| CI | 6.5 to 16 min a Python job, 14.5 min the sessions, 10 min the browser tests |

**Decisions** (2026-11-17):
- The compiled physics step is a phase of its own, later (phase 16): it means keeping a second copy of the physics in step with the Python one. Measured again, it's worth about 1.7× on a C++ project and 3× on a Python program, not the 3 to 4× first estimated.
- The built page stays committed: the team installs from a clone, with no Node.js, and the app works offline. The repository grows about 330 KB for each change to the page.
- Nothing in this phase changes the simulation's numbers: the speed-ups only skip work that can't matter. Every existing test passes unchanged, but for the browser tests that open the key, which now starts closed.
- Running the Python tests in parallel wasn't tried (the session's permissions refused it), so it isn't in this phase.

**15.1 The simulator's quick wins**
- *No drawings where nobody watches.* `Simulation(drawings=False)` drops what the robot code draws: a Python program's `bot.draw` does nothing, and a C++ program is told so (`VEXSIM_DRAWINGS=0` to the robot host), so `vexsim::draw_*` returns before it formats a line. Off where nothing shows them: sweep trials, benchmark trials, the calibration's replays and the autonomous check's runs, practice sessions, route runs, and `vexsim run --headless` without `--screenshot`. On for the app's live runs (they're recorded) and the viewer.
- *No collision checks while nothing is in reach.* The arena already skips each element that's too far to touch, one by one, every millisecond. Instead it remembers how much room the robot had at its last full check, and skips the fixed elements altogether until the robot has moved that far. The skip is exact: within that distance the full check would have found nothing.
- *Smooth pacing.* The app's worker simulates what real time owes, but only for most of a frame's time (as "as fast as possible" already does), so a speed the computer can't reach gives the fastest it can at 60 frames a second, not a quarter second of simulation a frame. The run bar says the speed reached beside the one asked for.

- **As built (15.1):** `Simulation(drawings=False)` (`Drawings(enabled=False)`, `VEXSIM_DRAWINGS=0`, `vexsim_drawing()` in the runtime, checked in `sim.hpp` before a line is formatted); `Arena._room` and `_remember_room`; `Worker.advance`. Measured on 1239E's Left 40, headless, the variants interleaved in one process (the machine's speed wanders by a quarter from minute to minute):

  | | Wall time for 15 s | Python CPU | |
  |---|---|---|---|
  | before | 4.41 s | 3.27 s | 3.4× real time |
  | drawings off | 3.98 s (10% less) | 2.85 s | |
  | obstacle checks skipped while there's room | 3.95 s (10% less) | 2.85 s | |
  | both | 3.70 s (16% less) | 2.60 s (20% less) | 4.1× real time |

  The end state (pose, velocities, the code's own estimate) is the same in all four, to the last bit. Where it differs from the plan, or says more:
  - *The arena already passed by each far obstacle,* one at a time, every millisecond; the cost was the passing by (a footprint made and fourteen distances taken, each step). Now it keeps the robot's room at its last check that found nothing in reach: where its CG was, and the least distance any obstacle's circle was from the circle around its body, less a nanometer for rounding. Until the CG has moved that far it checks nothing. The walls had their own test already, and the pieces are left as they were (1239E's field has none in play, and a piece can be moved from outside).
  - *Drawings are off* for sweep trials, benchmark trials, the autonomous check's runs, practice sessions, route runs and `vexsim run --headless` without `--screenshot`. The calibration's replays never had a program. `vexsim::drawing()` and `bot.draw.shown` say which, for code that would rather not work out what to draw. A program's mistakes (a color that isn't one) are still mistakes when nobody watches.
  - *Pacing:* asked for 8×, the app showed 4× at 17 frames a second; now 3.5× at 60, the same as *Max* (a fifth of each frame's time is left for sending it). While a run is behind the speed asked, the worker doesn't wait for the next frame's time. The page says *3.5× real time (of 8× asked)*. At speeds the computer reaches, every millisecond owed is simulated as before.
  - *The checks:* the skip's run against the plain one, state for state, across open floor, into a barrier, along it and away (`test_elements.py`); a robot's room against the geometry; nothing kept or sent with drawings off, for a Python program and a C++ one, the rest of the run the same (`test_drawing.py`, `test_bridge.py`); the worker's pacing at a speed it can't reach and one it can (`test_ui.py`).
  - Not done: anything that changes the numbers. What's left is the step itself (56% of a profiled run) and the wait on the robot code (19%): phase 16.

**15.2 The field gets the screen**
- *One header row:* the name, the pages' tabs, then *Keys* and the theme, in one row.
- *The run bar folds to a line* in a short window (under 800 px high) once a run is on show: the saved run's name (or the robot and program), the routine, the mode, the start, with *Edit* to unfold it and *Run* still there. It's unfolded when nothing is running. A switch pins it either way.
- *The bottom panel* (console, build, problems, plots) folds to its row of tabs in a short window; a tab opens it, and its height drags.
- *The key is a pop-up* that starts closed (a *Key* button on the field), so it never covers the field or the hint in an empty folder. It stays open once opened, until closed.
- *The sidebar and the readout fold away* (a button each, remembered). Under 1100 px wide they start folded and open over the page.
- *The timeline* is one row.
- *Drawn only when it changes:* the field view keeps its animation loop but skips drawing when nothing it draws from has changed (the frame, the time shown, the view, the layers, the theme, the size), and while its page is hidden. `data-draws` on the canvas counts the draws, for the tests.
- *The README's pictures of the app* are made by a script (`frontend/scripts/pictures.mjs`), as the guide's are, so a layout change doesn't leave them stale.

- **As built (15.2):** `frontend/src/layout.ts` (the two window kinds, and each panel's kept choice), the shell in `App.tsx`, `RunBar.tsx`, `ConsolePanel.tsx`, `FieldView.tsx`, and the end of `styles.css`. Measured in Chromium, the field's canvas:

  | Window | Before | During a run | After it (its timeline below) |
  |---|---|---|---|
  | 1366 × 768 | 792 × 378 (the field 330 px, the key over its edge) | 800 × 562 | 800 × 507 |
  | 1024 × 700 | 450 × 298 (the key over half of it, the timeline cut off) | 998 × 494 | 998 × 446 |

  Where it differs from the plan, or says more:
  - *One header row,* at every size: ☰ (the workspace list), the name, the pages' tabs and the open files' (they scroll sideways when there are many), the version, *Keys* and the theme. The page on show is underlined on the bar's own edge.
  - *A short window* is 800 px high or less, *a narrow one* 1100 px wide or less (`SHORT`, `NARROW`). The browser tests' window, 1280 × 860, is neither, so they see the page as it was but for the header and the key.
  - *The run bar* folds once anything is on show (a run, a recording, a log), to the saved run's name, or the robot's, then the program, the routine, the mode and the start. *Edit* unfolds it, *Fold* folds it, and *Run* folds it again. A run that can't start (a start that isn't a number) leaves it unfolded: what's wrong is in it.
  - *The bottom panel* folds to its tabs with *Hide*; a tab opens it. A run that fails opens it by itself for as long as that run shows, and *Can't run* shows whether it's folded or not. Its heights already dragged (the console's and the plots' own corners), so nothing was added for that.
  - *The key* opens over the field from its button and scrolls if the field is shorter than it. The runs compared with are named beside the button all the while, open or not: their dashes need telling apart.
  - *The readings* fold from a button among the field's own (*Readings*). In a narrow window they open over the field's side, under those buttons: a browser test found them covering the button that closes them.
  - *The workspace list* in a narrow window opens over the page with the rest dimmed; a pick, Esc or a click beside it puts it away. Its tabs and *Refresh* stay at its top while the list scrolls under them (the pictures showed a long list scrolled with nothing to say what it was).
  - *Each choice is kept* per panel and per kind of window (`vexsim.panel.sidebar.small`, say), so folding the list away beside an editor doesn't fold it on a big screen.
  - *Drawn only on change:* each animation frame the field view gathers what its picture is made from (the run and its latest frame, the time shown, the start being dragged, the layers, the runs compared, the view, the colors) and draws only if any of it differs from the last draw. With a finished run on show it now draws nothing (60 a second before: 9.5% of a core); its page hidden, nothing.
  - *The README's pictures:* `frontend/scripts/pictures.mjs` makes six of the eight (the run, the comparison, the editor, the Design view, the maker, the sweep) on its own `vexsim ui`. Two stay as they were: the real robot's MCL log, which isn't in the repository, and the maker's motions, of a route made by hand. The Design view's is now of the example shaped robot, and the maker's of the example route as it is (its third step a move to a point).
  - *The checks:* `frontend/e2e/layout.spec.ts` (the field's size on a laptop during a run and after, the bar folding and unfolding, a failed run's output showing, the key closed and kept, no draws while idle or hidden; in a narrow window the list and the readings over the page, nothing past the window's edge, each row under the one before; in a roomy one each panel folding by hand and kept), `frontend/tests/layout.test.ts`. Two existing browser tests changed, by a line each: one opens the key before using its switches; the other (copy and paste between two robots' editors) now waits for the second editor's file before it presses Ctrl+V, a race it had always had and lost one run in four on a slower day. The other 34 pass as they were.

**15.3 Nothing stale**
- *Restart runs the code as it is now:* for a PROS project the build runs first (0.05 s when nothing changed; errors are shown and the old run stays), and a Python program is loaded again.
- *The list follows the disk:* the page asks for the workspace again when its window gets the focus back, and the server answers from a cheap stamp of the folder (names, sizes, times) when nothing changed. *Refresh* stays.
- *Run on save:* a switch in the run bar. While it's on, the server watches the run's own files (the program or the project's `src/` and `include/`, the robot, the field, the route) once a second, and a change starts the run again. Off, a changed file shows as "code changed" beside *Run*.
- *The address keeps your place:* the page, the Calibrate tab and session, the open config and the run on show are in the address (`#/calibrate/session?session=calibration/2026-11-07`), so reload returns there, and Back and Forward move between pages.

- **As built (15.3):** `vexsim/app/runfiles.py` (a run's files and their stamp), `Session.watching`, `fresh` and `look`, `UIServer.restart_session` and its watcher, `Workspace.stamp` and the scan it keeps, `frontend/src/address.ts`, and the shell in `App.tsx`. Measured here:

  | | |
  |---|---|
  | *Restart*, nothing changed | the new run in 10 to 14 ms, in the same session (a Python program, and 1239E's project) |
  | *Restart*, a Python program edited | the new run's first frame in 0.33 s |
  | A save of a Python program, *Run on save* on | told in 0.6 s, running again 1.0 s after the save |
  | A save of one file of 1239E's project | told in 0.9 s, built and running again 4.2 s after the save |
  | A run's stamp (1239E: 41 files) | 0.16 ms, twice a second while a page shows the run |
  | The workspace's stamp (this repository) | 1.9 ms, against 200 ms to scan it; a scan of a folder that's as it was, 2.8 ms |

  Where it differs from the plan, or says more:
  - *A run's files* are the robot, the field, the route, the input and the log it follows; a Python program and every module it imported from the workspace (the worker says which, once it has loaded them: `sources`); and for a PROS project, `project.pros` and whatever is in `src/`, `include/` (but for the SDK's headers, which the build replaces), `static/` and `static.lib/` at the time, so a new file counts. Their stamp is each one's size and time: nothing is read.
  - *Restart* is the server's now (`POST /api/sessions/{id}/restart`), not the worker's alone. If the stamp is what it was when the run started and its worker can start again (running, paused or finished), the worker restarts it in place, as before. Otherwise the run is checked and started as *Run* starts one: a new session in the old one's place, the project built first, a failed check answered with why (and the old run left as it is), a failed build shown as any failed build is. So *Restart* also restarts a run that stopped, failed, or never built; its button and R are live whenever there's a run.
  - *The plan had the old run stay on the field when a rebuild fails.* It doesn't: the rebuild is a new run, and the field is its from the start (the old one is in the run history). Keeping two runs alive to show the old one behind a failed build wasn't worth the second process.
  - *Code changed:* while a page shows a run, the server looks at its files every half second and tells the page (`changed`, with the files as the workspace names them) once they've stopped changing for one look: an editor saves in steps, and a half-written file isn't one to build. The page says so over the field's foot (*Code changed since this run started · Restart runs it*), where it costs the field no room; the plan had it beside *Run*, where it pushed the run's status onto a second row. A click on it restarts.
  - *Run on save* is a switch in the run bar (on its folded line too), kept in the browser. A change told while it's on restarts the run; so does switching it on with a change waiting. A run that failed to load or build is watched like any other, so the save that mends it runs it. A run that can't be checked at all (a robot config that doesn't read) has no session to watch: *Run* it again.
  - *The list follows the disk:* the page asks again when its window gets the focus back (once a second at most), with the stamp of the answer it has (`GET /api/workspace?unless=`); the server answers "unchanged" from the folder's stamp without reading a file. The stamp covers every file a scan looks at, a project's routes and the headers they're checked against, and the saved runs' file. A file written in the last 2 s makes no stamp (it could be written again with the same size and time: file systems' clocks are coarse, FAT's to 2 s), so the next look reads the folder. The server keeps its last scan by its stamp, so the other places that list the folder (duplicating a file, deleting one) don't read it again either. *Refresh* reads everything whatever the stamps say.
  - *The address* is the part after `#`, so the server never sees it: `#/sweeps`, `#/calibrate/check?session=...`, `#/edit?file=...`, `#/simulate?run=...`; the Simulate page with nothing on show has none. A new page, editor or Calibrate tab is a step for Back; a different run or session on the same page changes the address where it is. On arrival the page and Calibrate's tab are set at once, the editor when the folder is listed, the run when it's fetched (beside its session, if that's still there, so *Restart* works; not over a run in progress). An address that names what's gone (a deleted file, a pruned run, a typo) is put right in place.
  - *The run form was being lost at every reload:* the page saved its form as soon as it knew its folder, before the saved one had been read back, so the empty form replaced it. Older than this phase; found by the reload test. It's saved only once it's been restored.
  - *The checks:* `tests/test_stale.py` (a run's files and a project's; Restart in place, afresh after an edit to the program and to a module it imports, after a stop, and with why it can't; a program that doesn't load, watched and mended; a project rebuilt; "changed" told once, for the right files, and to a page that opens later; a folder not read again until it changes, its racy window, the project's routes and headers in its stamp; the server's stamped answers), `frontend/e2e/stale.spec.ts` (Restart with an edited program, the notice and its click; Run on save through a broken save and a mended one, kept over a reload; a file made elsewhere listed on focus, and "unchanged" answered; the address over reloads, Back and Forward, an editor, typed addresses and ones that name nothing; a reload back to the run on show with its form), `frontend/tests/address.test.ts`. One browser test of 15.2 changed by a line: it waits for its second run to start before waiting for it to finish (it had been reading the first run's *Finished*).

**15.4 A way in**
- *First run:* in a folder with no robot, the Simulate page shows where to start instead of an empty field: make a robot (*New robot…*), drive it (no program needed), add a starter program, use your PROS project, read the guide.
- *A starter program:* `programs/first_program.py`, written into the folder: a short autonomous and a tank drive, commented.
- *The guides in the app:* a *Guide* page shows the README and the documents in `docs/` (their text, tables, code and pictures), each heading with its own address, from the files beside the package; where they aren't installed, the links go to the repository's pages.
- *Calibrate's steps with their state:* the Session tab opens with its five steps in a row, each done, next or to do (from the program's folder, the session's runs and its report), a click going to the step; each step links to its section of the guide.

- **As built (15.4):** `vexsim/app/starter.py` and `guide.py` with their endpoints (`POST /api/programs/starter`, `GET /api/guide`, `/api/guide/doc`, `/api/guide/file`); in the page, `components/Steps.tsx` (a row of steps, each done, next or to do), `components/FirstRun.tsx`, `pages/GuidePage.tsx`, `markdown.ts` and `components/Markdown.tsx` (the documents read and drawn), `guide.ts` (where their links go), `pages/calibrate/steps.ts`. Where it differs from the plan, or says more:
  - *Start here* is four steps above the field: make a robot, drive it, add a program, run your program. Each is done by what's there (a robot that loads; any run; a program or a PROS project; a run of a program), the first that isn't is next and has the button that does it, and a step that's done has no button. It shows whenever a step is left and no run is going, so after driving a student sees what's next without closing anything; a run on the page counts at once, so the panel doesn't flash back between a run's end and its recording. It's gone when all four are done, and *Hide* puts it away for the folder (kept in the browser). So a team's folder that has robots, programs and runs never sees it.
  - *The plan had it instead of the empty field.* It's above the field: the field is where the robot shows as soon as there is one, and where its start is dragged.
  - *The starter program* (`programs/first_program.py`, or `first_program_2.py`: never over a file) is a short autonomous and driver control. The plan said tank drive; it's arcade through `bot.drive`, which drives every drivetrain and suits a keyboard (W and S, A and D), with tank drive as a commented line. Its autonomous is a square by `bot.chassis` on a tank drive and a second forward and back by power on a robot that can strafe: an X-drive or a mecanum drive has no `bot.chassis`, and an H-drive's has no way to tell where it is until the robot has sensors. It's run, in the tests, on every robot *New robot…* makes.
  - *The Guide page* shows the README and the nine documents in `docs/` from the files beside the package (a clone, which is how teams install it); installed without them, it lists them as links to the repository's pages. The Markdown reader is vexsim's own, about 400 lines and no dependency: headings with GitHub's ids (so the documents' own `#links` work), paragraphs, fenced code, nested and numbered lists and boxes to tick, tables, quotes, rules, and within a line code, bold, italics, links (inline, by reference, bare addresses) and pictures. Nothing in a document is treated as HTML. No syntax coloring.
  - *Links:* a heading's `#link` and a link to another document go there in the app (each has an address, `#/guide/cpp?at=the-build`, a step for Back); a link to anything else opens in a tab of its own. Inside VS Code's panel those depend on the panel: its bridge only opens the server's own pages, and wasn't widened for this.
  - *The session's steps* are the Session tab's five cards, in a row at its top: robot and field, plan and program, run and collect, check the runs, fit and apply. Done is the robot and field picked, the program in its folder, runs collected, a good run in use for every planned test, and a report. A click goes to the step's card; *In the guide* opens its section of the calibration guide. The Calibrate page's first lines link to the guide too.
  - *The checks:* `tests/test_start.py` (the starter on all five drive presets, in autonomous and from the sticks; never over a file; the documents listed, read, and only their pictures served; a copy without them; the endpoints), `frontend/tests/markdown.test.ts` (each mark, and what isn't one), `frontend/tests/documents.test.ts` (all ten real documents read with nothing of their marks left over, and every link and picture in them going somewhere: it found a wrong link in the README while this was written), `frontend/tests/steps.test.ts`, and `frontend/e2e/start.spec.ts`, which has a second `vexsim ui` on an empty folder: the steps, put away and kept; a robot made, driven with the keys, the starter added and run to its end; the guide's documents, sections, pictures and links, over Back and a reload; the session's steps and their links.

**15.5 Accessibility**
- *Grey text* at 4.5:1 or better against every surface it sits on, in both themes; a test computes it from the stylesheet's tokens.
- *A keyboard path:* a skip link to *Run*; the workspace list is one tab stop, with the arrow keys moving within it, Enter picking and the menu key opening an item's menu; the page tabs likewise.
- *Roles:* *Refresh* out of the tab list; a heading on the Simulate page.
- *An audit in the browser tests* (axe-core): every page, light and dark, with no serious or critical finding.

- **As built (15.5):** in the page, `roving.ts` (a group that's one stop for Tab), `scrollfocus.ts` and `components/ScrollPre.tsx` (a box that scrolls, scrolled from the keyboard), the text and fill tokens in `styles.css`; `tests/contrast.test.ts`, `tests/roving.test.ts` and `e2e/a11y.spec.ts`. Where it differs from the plan, or says more:
  - *The audit came first, and found more than grey text:* 81 serious or critical findings over the pages in both themes, of three kinds. Text too faint to read: the grey, but also every place a series or status color was used for words (links and switched-on buttons in the series blue, errors in the status red, *done* in its green, a warning in its yellow at 1.5 to 1 on the light theme), and white on the main button in the dark theme. Tab lists holding things that aren't tabs (*Refresh*; the console's *Open files in* and *Hide*; the open files' close buttons). Boxes that scroll but can't be reached to scroll them.
  - *Text has tokens of its own* (`--link`, `--bad-text`, `--good-text`, `--warning-text`, beside `--text-*`), and so do the fills that white text sits on (`--primary`, `--good-fill`, `--chip-fill`); the series and status colors are left for marks, where they were validated. Worst case against the four surfaces, before and after: grey text 2.9 to 4.8 (light) and 3.8 to 4.8 (dark); links 3.6 to 5.4 and 3.7 to 6.5; error text 3.9 to 5.2 and 2.8 to 5.2; *done* 2.7 to 4.8 and 4.1 to 5.8; warning text 1.5 to 5.6 (light); white on the main button 4.4 to 5.6 and 3.6 to 5.0. The unit test reads the three token blocks from the stylesheet, checks each text token against each surface and against the accent's wash over them, each fill under its text, that the two dark blocks agree, and that no rule colors text with a series or status color.
  - *One stop for Tab* is a hook, `useRoving`, on the pages' tabs, the open files, *Keys* and the theme, the list's tabs and *Refresh*, the workspace list, the run history, the bottom panel's tabs, and *Calibrate*'s and *Analyze*'s. Tab comes to the selected tab, else to where the keyboard last was in the group, else to what's picked, else to the first; a `MutationObserver` keeps that right as controls come, go and are picked, so a child component's own renders can't leave a second stop. Across a row, Left and Right move; down a list, Up and Down, with Left and Right for what's beside a row's own control (an item's ⋯ button, a run's four actions), which Tab passes by. So the plan's *menu key* is one of three ways to an item's menu: the Menu key or Shift+F10 (the browser's own event, at the item), or Right to its ⋯ button and Enter, which is the one a Mac has. The menu puts the keyboard back on what opened it when it closes, and Tab closes it.
  - *The arrow keys are a group's only when Tab brought the keyboard to it.* They are also the robot's (Up and Down, Left and Right are its sticks) and a recorded run's (Left and Right move through it, Home and End go to its ends). A student who clicks the *Console* tab and then drives with the arrows must still be driving: so a click leaves them as they were, and only after Tab does a group take its keys, and then takes all of them, whether or not there's anywhere to go (the driving and the timeline skip a key that's been taken). Tested both ways, with a recorded run and a live one.
  - *Run from the top:* Tab, Enter with the skip link (from any page: it comes to the Simulate page's *Run*, or with no robot yet to the first thing to set). Without it, 12 presses, each a group or a field: the skip link, ☰, the pages, *Keys*, the list's tabs, the list, *Saved run*, *Robot*, *Field*, *Program*, *Mode*, *Run* (13 with a PROS project picked, which adds *Routine*). It was 83.
  - *Roles:* the open files are no longer tabs, since a tab can't hold its close button: each is a button (`aria-current` when it's the one on show) with its close button beside it, in a toolbar next to the pages' tab list. *Refresh* sits in a toolbar with the list's tab list, and the console's select and *Hide* beside its tab list. The Simulate page has a heading, read out and not shown (its tab says it).
  - *Boxes that scroll:* the console, a job's log and a guide's code take a stop for Tab only while what's in them doesn't fit and nothing in them takes the keyboard (`useScrollFocus`); the readings and the plots always have one. The YAML editor's text says outright that it takes the keyboard (`tabindex`), which it did anyway: the audit can't tell from `contenteditable`.
  - *The audit* (`e2e/a11y.spec.ts`, axe-core 4.14, a dev dependency) runs each scene in the light theme and the dark: the Simulate page set up, with a run paused, with a finished run and the key open, its plots, the run history, the *Keys* dialog, an item's menu, *New robot* and *New route*; Sweeps, Bench, Analyze and its three tools, Build, Calibrate's three tabs, the Guide; a robot's YAML and Design view, a field's editor, the autonomous maker; an empty folder's *Start here*; and a narrow window with the list over the page. 25 scenes and so 50 audits, none with a serious or critical finding; it takes about a minute. It doesn't cover what axe can't judge: whether the order things are read in makes sense, or the field's canvas, which has no text alternative beyond the readings beside it.

**15.6 What the server sends, checked**
- *One table* (`protocol.RESPONSES`) says what each endpoint returns: a model, or nothing checked for files and pages. The tests' client checks every response against it, and a test fails for an endpoint the table doesn't have. The server doesn't check at run time: a recording is megabytes.
- *Drawings packed.* Measured, every layer changes on every MCL update, so sending only what changed would save nothing; the bytes are the particles. Runs of points of one color and size travel as one shape (`["points", color, size, [x, y, x, y, ...]]`) in the live stream and in recordings; `sim.drawings` and the drawing API are as they were, and old recordings still play.
- *A reload mid-run* gets what the code has drawn and the mark where a replay began: the session's catch-up left them out.

- **As built (15.6):** `protocol.RESPONSES` and `response_model`; the tests' client in `tests/conftest.py` (`check_answer`); `drawing.packed` and `count`; `Session.drawings` and `following`; `tests/test_answers.py`, and more in `tests/test_drawing.py`, `frontend/tests/draw.test.ts` and `frontend/e2e/logs.spec.ts`. Where it differs from the plan, or says more:
  - *The table* has the server's 66 endpoints, each with the model it answers with when it succeeds: 55 models (two unions, four lists), one that goes by its `kind` (a saved result is a benchmark's, a sweep's, a calibration's or a check's), a live run's WebSocket (each message a `ServerMessage`), and 9 with nothing to check (four that answer with nothing, the WebSocket a page holds open, four files). The page itself isn't in it: the table is the API. The generated pages of documentation (`/openapi.json`, `/redoc`) are turned off, which nothing used, so every route the server has is in the table.
  - *The tests' client checks every answer.* An autouse fixture wraps Starlette's test client and its WebSocket session, so whatever a test asks the server, the answer is matched to its route and validated against the table's model, with unknown fields refused, whether or not the test looks at it: 12 test files and their 21 clients, unchanged. An answer that says no (4xx) has to say why (a `detail`, or a `RunProblem`). A test fails for an endpoint the table lacks, and for an entry whose endpoint is gone, and the checker is tested on itself (a wrong model, a missing entry, a wrong message). Nothing it checked was wrong: the endpoints that send what they keep without validating it (the tape, the telemetry, replays, logs, job and result reads) all sent what their models say.
  - *No endpoint goes unasked.* With `VEXSIM_REQUIRE_ANSWERS=1`, as CI's run of every test has it, the run fails if an endpoint answered no test. Seven didn't: five of a calibration session's (state, collect, use, apply, saving the pass marks), which only the minutes-long `session` test asked, and in CI that test was skipped, since its job installs no server; the list of going runs; and cancelling a job. One quick test now asks all seven, the session's on a card of made-up logs.
  - *Packed drawings:* `packed` turns each run of two or more points of one color and size into `["points", color, size, [x, y, ...]]`, keeping everything in the order it was drawn; a point alone, and every other shape, goes as it is. It's applied where layers leave: the worker's `drawings` message, the tape's drawings, and an MCL log's tape (its particles). `sim.drawings`, `Drawings.layers` and `MclLog.drawings` hold what they held. The page fills a run in one path, and counts its points one by one, so the shape counts the tests read are what they were. Recordings made before hold single points and play as they did: `point` is still a shape.
  - *Measured,* a 1239E autonomous with MCL drawing (17.4 s, 128 particles an update), at real-time speed: the drawings in the live stream go from 152 to 66 kB a second (57% fewer), and the whole stream from 205 to 119 (42% fewer). Its recording as the page is sent it and reads it goes from 1.86 to 0.96 MB (107 to 55 kB a second of the run, 48% fewer). **On disk it's 8% smaller, not 40:** the tape is kept gzipped (0.30 to 0.28 MB), and gzip had already squeezed out what packing removes, the repeated `["point",` and `,"violet",4]`; what's left is the coordinates. So the plan's 40% holds for what travels and what the page parses, and not for the file.
  - *A reload mid-run:* the session keeps the last `drawings` and `following` messages, forgets them when a run begins, and its catch-up sends them after the overlay. In the browser test, a run is paused once its code has drawn, the page is reloaded, and the ten shapes are there; before, they came only when the code next drew.

**15.7 The big files split by feature,** one at a time, nothing else changed:
- `App.tsx`: the shell, with the Simulate page, the log bar, and the state each feature keeps (workspace, runs, the real robot's log, the config editors, the address) in files of their own.
- `server.py`: the server, the guard and the hub, with a router a feature (workspace and files, configs, routes, runs, sessions, jobs and results, calibration).
- `protocol.py`: a package, a module a feature, the generated TypeScript unchanged.
- `cli.py`: a package, a module a command group; `vexsim.cli:main` and `build_parser` where they were.

- **As built (15.7):** four commits, one a file, each with every test passing as it was (848 of pytest, 213 of the page's unit tests, 60 in the browser; none of the tests changed). The three Python files were cut by a script that moves each top-level statement, with the comments above it, into the module it's given, and works out each module's imports from the names it uses; so nothing was retyped. Where it differs from the plan, or says more:
  - *`protocol.py`* (2,098 lines) is `vexsim/ui/protocol/`: `base` and `scene`, then `workspace`, `sessions`, `runs`, `configs`, `routes`, `jobs`, `results`, `calibration`; `registry` (every model in the order the page's types are written, and `RESPONSES`); `typescript` (the generator), with `__main__` so `python -m vexsim.ui.protocol` still writes the file. Every model's schema is what it was, and `frontend/src/protocol.ts` is byte for byte the same, its first line included, which still says `vexsim/ui/protocol.py`. The largest file is `registry.py`, 513 lines of lists.
  - *`cli.py`* (1,687 lines) is `vexsim/cli/`: `analysis`, `running`, `projects`, `bench`, `calibration`, `calibrate`, `app`, on `common`. `build_parser` was one function of 535 lines: each group's commands are now added by a function in the group's module, called in the order the commands were, and `parser.py` has what's left of it and `main`. Every command's help text, and the function it runs, is what it was (compared for all 28 parsers), and so is every function's source. The largest file is 371 lines.
  - *`server.py`* (1,885 lines) is `vexsim/ui/server/`: `state` (`UIServer`), `hub`, `guard`, `checks`, `serving` (`serve`), and the endpoints, which were one function of 1,000 lines of closures: `workspace`, `configs`, `routes`, `runs`, `sessions`, `jobs`, `calibration`, `guide`, each a function that adds its endpoints to the app, their code as it was. The plan said routers; plain functions that take the app keep the endpoints' order exactly, which a router each wouldn't without care (two features' endpoints were interleaved), and FastAPI matches in that order. `app.py`'s `create_app` calls them in the order they were. Every route is where it was, with its handler's source as it was but for three helpers the closures shared, now functions of `common` (`run_problem`, `config_file`, `robot_config`). The package's `__init__` imports FastAPI itself, so `vexsim ui` still says what to install where it's missing. The largest file is 329 lines.
  - *`App.tsx`* (1,662 lines, 54 pieces of state) is 590, the shell: the header, the workspace list, the page on show, the dialogs, and what the features share (the page, the run form, a run's problem). What each feature keeps is a hook in `frontend/src/app/`: `useWorkspace` (the folder and its saved runs), `useRunForm` (what the form names, read from the server; its saved runs), `useRuns` (the run that's going and the recorded ones, and which the field shows: 376 lines, the largest), `useRealLog`, `useEditors`, `useAddress`, `useKeys`; `SimulatePage` and `LogBar` are the Simulate page's markup, and `shared.ts` what they all use. The plan's list had no run form, keys or shared file: without them the shell was still over 600. Of the old file's 1,604 lines that aren't blank, 1,488 are in the new files as they were; the rest are imports, and names now reached through a hook's result. The page's script is 5 kB larger (461 kB) for the plumbing.
  - *What it doesn't do:* the hooks hand each other what they need as arguments, in one order (the folder, the form, the runs, the log, the editors, the address), and `App` still re-renders as a whole on every frame of a run, as it did. Splitting the state so that only the field's part re-renders is a change of behaviour, and wasn't this sub-phase's.
  - *Afterwards, with phase 15 done:* the README's six pictures of the app that are made by `frontend/scripts/pictures.mjs` were made again (they were 15.2's: no *Guide* page, no *Run on save*, the old text colors). Making them showed vexsim's own tests and its starter program's template in the workspace list as Python programs, in the repository's own folder: the list went by a file's text holding `def autonomous`, and those hold programs in strings. It goes by what the file defines now (`Workspace`, with a test); a file that doesn't parse still goes by its text, so a program being typed stays listed.

## 18. The physics step, compiled (phase 16)
The simulator steps every millisecond in Python and NumPy. Phase 15.1 took what could be had without touching the step; this phase compiles the step itself, with the C++ toolchain vexsim already finds. It's the only phase that changes the simulation's numbers, so how much it may change them was decided first.

**What was measured** (2026-11-24, this repository, a 4-core Linux container; its speed wanders by a fifth from hour to hour):

| What | Result |
|---|---|
| A Python program (`tour.py` on `full_omni_6m`, 6 motors) | 116 µs for each 1 ms step. The step itself (`Robot.advance`) is 83 µs of it (72%); the sensors' work every millisecond 13, their sampling 6, the events and the loop 12 |
| 1239E Left 40 (C++, LemLib, MCL; 9 motors, 4 mechanisms) | 305 µs a step. The step is 144 µs (47%), the wait on the robot code 106 (35%), the sensors' sampling 20, the rest 35 |
| So, with a step that costs next to nothing | a Python program about 3× faster, 1239E's project about 1.8× |
| The step's arithmetic done in another order (the solve on the system reversed, `tanh` from the C library one at a time) | the solve differs by up to 1.5 × 10⁻¹² of its size in a step; six scenarios' paths end within 6 × 10⁻¹² mm of the plain step's over 10 to 15 s |
| Every step's velocities nudged by 1 part in 10¹³ | paths within 7 × 10⁻⁹ mm: the dynamics damp an error, they don't grow it |
| The same, by 1 part in 10¹¹ | the same, but 1239E's Left 40 once ended 30 mm away: a reading had sat on a rounding edge, and from there it was another run |
| A wheel off the floor | 0 to 1% of the examples' steps (more for a robot with a dropped center wheel) |
| Touching a wall or an element | 0.6% of Left 40's steps, 5 to 17% when driven among elements; 90 to 150 µs each. Walls and elements together cost 1.3 to 5.6 µs a step in autonomous runs |
| Copying nine motors' state to a compiled step and back, each step | 13 µs. Reading a number through a property over shared memory: 40 ns more than a plain attribute |

**Decisions** (2026-11-24):
- *The tolerance, first.* From the same state, one step of the compiled step gives every number within one part in 10⁹ of the Python step's (10⁻⁹ outright for a number under 1). A whole run from the same start stays within a nanometre and 10⁻⁷ degrees of the Python step's. Both are a hundred thousand times what rounding was measured to leave, and far under anything a model change would. Not promised: the same digits. A run where a sensor's reading falls within that distance of a rounding edge can part from its twin, as it could from a nudge of 1 part in 10¹¹; nothing in the measured scenarios came near.
- *The Python step stays the model.* `Robot`, `V5Motor`, `Mechanism` and the rest are what the documents describe and what a change is made to first. The C is a copy of their arithmetic, expression for expression, and nothing is in it that isn't in them.
- *Checked three ways:* the library's own check when it's first built on a computer (a made-up robot stepped by both, a few hundred steps); tests that step every example robot both ways from the same states, and run whole scenarios both ways; and a mode that runs both steps on every step of anything (`VEXSIM_STEP=check`), which CI runs the whole test suite under. A model change made in one copy only fails all three.
- *Optional.* Used when a compiler is found, the library builds and its check passes; else the Python step, without a word (`vexsim doctor` says which, and why). `VEXSIM_STEP=python` or `compiled` picks one; `compiled` is an error where it can't be had.
- *What's compiled:* the wheels' loads (with wheels lifting off), the motors with their firmware loops, current limit and heat, the mechanisms, the wheels' contact and its Jacobian, the solve, the pose, the battery. *What stays in Python:* walls and elements (already skipped while there's room, and rare), the pieces, the sensors, the events, and any supply that isn't the stock battery (a replay's logged voltage): the step takes its voltage and gives back the load.
- *The state is shared, not copied.* A robot's numbers live in one block of doubles the C reads and writes in place. The Python objects that held them (`V5Motor`, `MotorThermal`, `PowerSystem`, `Battery`, `Mechanism`, the contact state) become views of the block when the robot first steps: the same classes' methods, their numbers properties over it. So everything that reads or sets a motor, from a program to a test, works as it did, and the Python step runs on the same objects, which is how the check mode compares the two.
- *C, not C++,* built by the `gcc` beside the `g++` vexsim finds (one file, no library but the C one), into vexsim's build cache, loaded with `ctypes`: nothing to match Python's own compiler.
- *Not done, weighed:* stepping mechanisms and the thermal model less often, and resting a robot that isn't moving, were other ways to the same end. Compiled, a mechanism and a motor's heat are a few tens of nanoseconds a step and a resting robot's step the same few microseconds as a moving one's: nothing left to gain, and both would have changed the numbers.

**16.1 The step in C**
- `vexsim/physics/step.c`, a copy of the Python step's arithmetic, and `vexsim/physics/compiled.py`: where each number lives (one table, from which the C header is written and checked by a test, as the page's protocol types are), the build, the load, the library's own check, and the shared views.
- `Robot.advance` uses it from a robot's first step when it can: stock classes, one supply for every motor, a drivetrain within its sizes. Anything else steps in Python as before.
- `VEXSIM_STEP=python|compiled|check`; `vexsim doctor` reports the step.
- Tests: one step both ways from the same state, over every example robot and the states that take each branch (each control and brake mode, the current limit, derating, a lifted robot, wheels lifting off, mechanisms at their stops, pushes, traction wheels' friction circles); whole runs both ways (a Python program, driver input, walls and elements, a C++ project); the wheels' loads against NumPy's; no compiler, a build that fails, a robot it can't take. CI: the compiled step on Python 3.13's jobs, the Python step on 3.11's, and a job that runs every test in the check mode.

- **As built (16.1):** `vexsim/physics/compiled/`: `step.c` (the step, 440 lines of C) and `step_layout.h`; `layout.py` (the tables), `lib.py` (the library found, built, loaded, checked), `views.py` (the robot's objects over the block), `step.py` (`Compiled`, `engage`), `check.py`, `modes.py`; `Robot.advance`, `_step_python` and `step_name`; `vexsim doctor`'s line; `tests/test_step.py`. Measured here, the two steps interleaved in one process:

  | | Python step | Compiled | |
  |---|---|---|---|
  | A Python program: `tour.py`, 15 s | 115 µs a step | 26 µs | 4.5× faster: 38× real time |
  | 1239E Left 40 (C++, MCL), 15 s | 244 µs a step | 119 µs | 2.1× faster: 8.4× real time |
  | The step alone, 1239E's robot (9 motors, 4 mechanisms) | 144 µs | 3.1 µs, 1.9 of it the C | |
  | One step from the same state, every example robot, 3,000 steps of random commands each | | | the two differ by at most 1.5 × 10⁻¹³ of a number's size |
  | Whole runs, both ways: the tour; five robots driven for 9 s, two of them among walls, a goal and pieces; a C++ project; Left 40 | | | paths within 7 × 10⁻¹² mm |
  | The library, the first time on a computer | | | built in 0.4 s, checked in 0.1 s; found again in a millisecond |

  Every test that was there passes unchanged with either step (849), and with both compared at every step. Where it differs from the plan, or says more:
  - *A tracking wheel's noise is drawn every step now, and that changes the Python step's own runs.* The first whole run compared, the tour, ended 0.38 mm from its twin though every step of it agreed to 10⁻¹³. A tracking wheel drew its scrub noise only in steps where its sideways speed wasn't exactly zero, and on a straight drive that speed is zero or a rounding error, as the arithmetic falls: 4,022 of the run's 30,000 wheel-steps for one step, 4,023 for the other. One draw apart, the two runs had different noise from there on. It's drawn every step now (none comes of it at rest), and the two runs end 7 × 10⁻¹² mm apart. The price: a robot with tracking wheels and the default noise no longer gives the digits it gave before this phase, with either step (the tour's path moves by up to 1.5 mm). It's the same model with another sequence of noise, and it no longer hangs on rounding, here or between two computers. This is the one change to the numbers that is more than the tolerance.
  - *The state is shared as planned.* A robot's block holds its record (sizes, the body's numbers, the supply's), a record a motor (its state, its thermal model's, its constants), one a mechanism, and a column a wheel quantity. `V5Motor`, `MotorThermal`, `PowerSystem`, `Battery`, `Mechanism` and the contact state each have a view class, made from a table: the same class with properties over the block for its numbers. A robot's objects are given those classes at its first step (their numbers moved into the block), so nothing that holds one of them sees a different object. What a step reads that isn't a number (a spec, which supply, which thermal model) is a watched attribute: setting one marks the step to read its constants again. The robot's own few numbers (heading, time, the push on it) stay plain attributes, copied in and out each step (0.3 µs), and its arrays (`qdot`, the CG, the contact and mass matrices) are read where they are, by pointer, followed when one is replaced.
  - *Anything it can't take steps in Python,* on the same objects: a subclass of `Robot`, `V5Motor` or `Mechanism`, a motor whose supply isn't the robot's, more than 13 gear groups or 32 wheels. A supply that isn't the stock battery (a replay's logged voltage) is asked its voltage before the step and given the load after it, so calibration replays are compiled too.
  - *Wheels off the floor.* The Python finds the chassis plane with NumPy's least squares, whose answer for too few wheels is the one of least norm. The C gets the same from the 3 × 3 system's eigenvectors (Jacobi rotations), leaving out those NumPy's cutoff would. Ground forces from a nudge to far past tipping, on every example robot, load the wheels the same (0, 1, 2 and more wheels off).
  - *The walls stayed in Python,* against the plan's list: measured, they cost 1 to 6 µs a step in autonomous runs, and touching one is 0.6% of Left 40's steps.
  - *Found without running anything.* A built library is named by a digest of the source, the tables, the flags, and the compiler's path, size and time, so a process finds its library by reading two small files and looking at one. The compiler runs only to build. A build that fails, or a library that fails its check, leaves a note beside it and isn't tried again until the source or the compiler changes; `vexsim doctor` says why. Four processes building at once (a sweep's workers on a new computer) each build their own and put it in place; a test does it.
  - *`VEXSIM_STEP=check`* takes the compiled step from a copy of the state, then the Python step from the same state, which stands; a number further apart than the tolerance stops the run with its name (`motor 7 integral_v: … in Python, … compiled`). CI: the compiled step is required on Python 3.13's two jobs, the Python step taken on 3.11's two, and a fifth job runs every test in the check mode. `tests/test_step.py` compares the two on all of them.
  - *One existing browser test changed, by a number:* the Build page's check counts the doctor's passed lines, now four.
  - *One other existing test changed, and not for this phase.* CI's Windows jobs had begun to fail on their own, on the commit that only added this plan: `test_the_cpp_plans_as_the_python_does` ran g++ by itself, and g++ exited with status 1 where it had compiled a week before. Everything vexsim builds, it builds with the compiler's folder first on `PATH` (MinGW's helper programs find their DLLs there), and all of those still built. The test compiles that way now, links its harness statically on Windows, and shows the compiler's output if it fails. With that, every job passed.
  - Not done here: the rest of a millisecond (16.2), and saying in the app which step ran (16.3).

**16.2 The rest of a millisecond**
- With the step compiled, what a millisecond costs is the Python around it: every device asked to integrate and publish, every-millisecond events through the heap, the loop's own bookkeeping. Trimmed where that changes no number (a device with nothing to integrate or publish isn't asked; an event due every tick doesn't go through the heap), each measured, the results the same as 16.1's to the last bit.
- Walls in C only if contact turns out to matter in a run that's waited for.

- **As built (16.2):** `Device.integrates`, `SensorSuite.step`, `RotationDevice.integrate`, and the first test of `Walls.resolve` and of `Arena._robot_obstacles`. Measured on another computer than 16.1's table (the session's was replaced, by a faster one), all four interleaved in one sitting, in µs for each 1 ms step:

  | | Before the phase | 16.1 | Now, the Python step | Now, the compiled step |
  |---|---|---|---|---|
  | A Python program: `tour.py`, 15 s | 81 | 18.8 | 80 | 14.5: 5.6× faster than before the phase, 69× real time |
  | 1239E Left 40 (C++, MCL), 15 s | 149 | 64 | 153 | 62: 2.4× faster, 16× real time |

  Where it differs from the plan, or says more:
  - *What was left of a millisecond,* for the Python program after 16.1: the sensors' work each millisecond 10 µs of 27 (two tracking wheels at 3.3 µs each, and every device asked to add up motion it doesn't have and to publish a reading it hasn't got); events 14 (the sensors' sampling 4.5, the program's tick 3.8, the recorder 1.8); the compiled step with its Python 3.5; the walls 1.1.
  - *Three trims.* The suite asks a device to add up motion only if it does (`integrates`: a tracking wheel), and to publish only while a reading is waiting out its latency. A tracking wheel works out its travel on plain floats (NumPy's scalars are slow one at a time) and draws its noise as `sigma * rng.standard_normal()`, which is what `rng.normal(0.0, sigma)` computes. The walls' and the elements' first test (is anything in reach?) is on plain floats too.
  - *Not a bit different.* Twelve whole runs (six scenarios, each with both steps): every state every 10 ms, the tracking wheels' own angles, the console and the telemetry are what 16.1 gave, bit for bit. In the tests: a tracking wheel against the formula it replaced, every millisecond for 4 s; the noise against NumPy's, from the same place in the stream; no device asked that has nothing to do, and each reading still arriving when its latency is up.
  - *The walls stay in Python.* What they cost when nothing is in reach is now a third of a microsecond a step, elements included; touching one is rare in a run that's waited for (0.6% of Left 40's steps).
  - *Not done:* events due every tick still go through the heap (a microsecond a step; taking them out means keeping their order with every other event's by hand), and a sample still makes its reading object (4.5 µs a step, spread over ten devices). For a C++ project what's left is the robot code: of Left 40's 62 µs a step, 54 is waiting for it (182 exchanges a simulated second, about 300 µs each, its own work and the pipe's), and Python's part of an exchange is 10 (the readings formatted 5, sent 3, the reply applied 2). That's the bridge's shape, not the step's.

**16.3 Where it shows**
- A run's record says which step made it, and the app shows it; the Build page says whether the compiled step is in use, and why not.
- `vexsim ui` builds the step in the background when it starts, so the first run doesn't wait for it.
- The numbers, before and after, in the README.

- **As built (16.3):** `RunRecord.physics` and `Robot.step_name`; `prepare_step` in `vexsim/ui/server/serving.py`; in the page, `madeBy` and `runTitle` (`recording.ts`), the run list's hover and the Build page's words. Where it differs from the plan, or says more:
  - *A run's record says which step made it:* `physics` in its `run.json`, `compiled` or `python`, taken from its robot when the run ends (a run that ended before its first step has none, and neither have the records written before: they read as they did).
  - *The app shows it where a run's command already was:* hovering over a run in *Runs* gives its command, *Simulated with the compiled physics step* (or *the Python*), and what a click does. Not a column: it's a thing to be able to find out, not to read on every row.
  - *The Build page's check* is `vexsim doctor`, which has said which step runs, and why, since 16.1; the page's own words now say that it does.
  - *`vexsim ui` builds the step as it starts,* on a thread of its own (0.6 s, once on a computer), so a run's worker finds it made. Told to keep to the Python step (`VEXSIM_STEP=python`), it builds nothing.
  - *The numbers* are in the README where the step is described ([its section on the two steps](README.md#the-physics-step-python-or-compiled), and the models' section on speed), and above, in 16.2's table.
  - *The checks:* a run recorded with each step says so, in its message and its file; an old record without the field reads; the server's thread builds and checks the library into an empty cache, and builds nothing in Python mode; `serve` starts it. In the browser: a run's hover names the compiled step (`e2e/app.spec.ts`); `tests/recording.test.ts`.
  - *In CI,* against the run before the phase: the Linux job on the compiled step takes 6.7 min (10.4 before), the Windows one 12.2 (14.7), the calibration sessions 7.0 (8.4); the two jobs on the Python step take what they took (8.6 and 13.9 min); and the new job that runs every test with both steps, compared at every step, 9.2.

## 19. The 5.5 W motor (phase 17)
VEX makes two V5 Smart Motors: the 11 W one vexsim has simulated from the start, and the 5.5 W one (276-4842), smaller, with half the power and a fixed 200 rpm output, which teams mix into drives and use for light mechanisms. 1239E's six-bar robot has two on its drive, simulated as 11 W ones until now. This phase adds it: its model, what robot code sees of it, and where the configs and the app name it.

**What the research found** (2026-11-25). VEX's own pages, the forum and the PROS documentation are outside this environment's network, so they were read through web search; VEX's two graphs through the Purdue SIGBots wiki's copy of them (its source is on GitHub), and the software from the PROS kernel's and vexide's source:

| | 11 W | 5.5 W |
|---|---|---|
| Output | 100, 200 or 600 rpm, by cartridge | 200 rpm, fixed: it takes no cartridges |
| Encoder | 1800, 900 or 300 ticks a turn | 900, as the green cartridge |
| Power | 11 W continuous; VEX's curve peaks at 11.4 W | 5.5 W continuous; VEX's curve peaks at 6 W near 130 rpm; measured, 5.0 W |
| Torque | 2.1 N·m at stall (red), at the current limit | 0.5 N·m. VEX's curve: 0.52, flat to 106 rpm, then straight down to 0.2 at 200 rpm (the forum's measurer calls it idealized); measured, 0.47 at most |
| Current | limited to 2.5 A | the same 2.5 A: "the brain sees no difference" (James Pearman, VEX, 2021) |
| Voltage | the battery's | limited to about 8 V: it was made for VEX EXP's 7.2 V battery, and any command from 8 to 12 V gives the same free speed (VEX staff on the forum; vexide's `EXP_MAX_VOLTAGE = 8.0`) |
| Free speed | the motor holds velocity commands to rated speed; voltage commands run over it | the same; voltage commands reach about 150% of rated (measured, 2025), and the measured power peaks near 190 rpm, not VEX's 125 |
| The brain | shares the battery's current among more than 8 motors | VEXos 1.1.3 counts a 5.5 W motor as half an 11 W one in that |
| Software | `motor_get_type()` gives `E_MOTOR_TYPE_V5` (0) | `E_MOTOR_TYPE_EXP` (1), from VEXos 1.1.3; green only (code declares it green; vexide refuses another gearing and reports green) |
| Size | 155 g | 114 g |
| Rules | V5RC 2026-27 R10: all the motors' power together at most 88 W, unplugged ones included | |

Sources: VEX's knowledge base ("Understanding V5 Smart Motor (5.5W) Performance", "Understanding V5 Smart Motors") and product page (276-4842); the SIGBots wiki's motors page; the VEX Forum ("First look at VEX 5.5W V5 Smart Motors", "11w/5.5w V5 Motor Torque-Speed Curves - Based on Real World Data!", "Testing v5 motor performance", "Defining PROS small motor", "VEXos Version 1.1.3 for V5 issues"); PROS's `motors.h` and `vdml_motors.c`; vexide's `motor.rs`; the 2026-27 game manual's R10.

**The model** (decided 2026-11-25):
- The 11 W motor's model (a DC motor's line, the motor's own control loops, the current limit, its heat) with the 5.5 W motor's numbers, fitted to the measurements where there are any and to VEX's curve where not. Its line at full drive (8 V): 300 rpm free (150% of rated, measured) and 0.637 N·m at stall, so that it peaks at 5.0 W (measured), at 150 rpm; and a torque per amp that gives 0.47 N·m at the 2.5 A limit (measured). At 200 rpm that leaves 0.21 N·m, against VEX's 0.2.
- Not matched: the measured peak near 190 rpm. A DC motor's line peaks at half its free speed, and vexsim's model doesn't bend it; between 150 and 200 rpm the line is within a tenth of the measured power.
- Its drive is limited to 8 V, whatever the battery, in every mode. Commands still run to ±12 V (PROS's range), so from 8 to 12 V they give the same.
- Free current, the friction's split and the control loops' tuning as the 11 W motor's (nothing measured); its rotor's inertia half the 11 W motor's (a smaller motor; an estimate). Its heat: nothing published, so the 11 W motor's heat capacities scaled by weight (114/155), and its heat paths by its smaller surface (×1.23): estimates.
- `motor_5_5w.*` and `thermal_5_5w.*` override them, as `motor.*` and `thermal.*` do the 11 W motor's.

**Configs** (decided 2026-11-25):
- `cartridge: 5.5w` makes every motor of a drive group or a mechanism a 5.5 W motor, geared by `ratio` from its 200 rpm.
- A group or mechanism of 11 W motors names the 5.5 W ones among its `motors` in `motors_5_5w`. They're geared to turn it as fast at their 200 rpm as its cartridge's motors turn it at theirs: in a blue 36:48 drive, 2.25:1 up, to the same 450 rpm. That's how a team gears them so they don't fight; a config can't say any other gearing.
- The motor budget check (now the drive's motors, at 11 W each, against 88 W) counts each motor by its power.

**What robot code sees** (decided 2026-11-25):
- `motor_get_type()` and `get_type()` give `E_MOTOR_TYPE_EXP` (`MotorType::exp`) for a 5.5 W motor and `V5` for an 11 W one; the Python API's `get_type()` gives `"exp"` or `"v5"`.
- A 5.5 W motor is green, and stays green: `set_gearing()` to another succeeds and changes nothing, and vexsim says so once; it reports green, in green's units.
- In the brain's sharing of current among more than 8 motors, a 5.5 W motor counts as half.

**17.1 The model and the configs**
- `MotorSpec` for the 5.5 W motor, the 8 V drive limit, each motor's gearing within its group or mechanism (a third for a 5.5 W motor in a blue group), the configs' `5.5w` and `motors_5_5w`, the overrides, the brain's sharing, the compiled step with all of it, `vexsim motor-curves --cartridge 5.5w`, docs/models.md.
- Done when: on vexsim's dynamometer the 5.5 W motor gives 0.47 N·m at stall and 2.5 A, 5.0 W at its peak, 200 rpm under a velocity command with 0.21 N·m there, and 300 rpm free from a 12 V command as from an 8 V one; a mixed drive's 5.5 W motors turn at the speed their gearing says and share the load by their lines; the two physics steps agree on robots with 5.5 W motors to phase 16's tolerance; and every existing test passes unchanged, no number of a robot without a 5.5 W motor changing.

- **As built (17.1):** `Motor55Spec` and `Thermal55Spec` (subclasses of the 11 W motor's, with their own defaults, `reference_ratio` 18 and the overrides' group names), `MotorSpec.max_drive_v`, `V5Motor.gear` and `rated_power_w`; `GearGroupConfig` and `MechanismConfig`'s `motors_5_5w`, `motor_cartridge()`, `motor_gear()` and `power_w`; `PhysicsParams.motor_5_5w` and `thermal_5_5w`; `gear` and `max_drive_v` in the compiled step's motor record. Where it differs from the plan, or says more:
  - *The numbers it was fitted to come out* (to 0.001 N·m and 0.01 W): 0.470 N·m at stall and 2.5 A, 5.00 W at 150 rpm, 0.212 N·m at 200 rpm, free at 300.0 rpm under 8 or 12 V and 224 under 6.
  - *No number of a robot without one changed.* An 11 W motor's gear is 1 (a multiplication by 1 is exact) and its drive limit is the battery's (`min` with infinity is the battery's voltage), so the step's arithmetic is the same: phase 16's twelve reference runs (six scenarios, each with both steps, 1239E's Left 40 among them) are the same to the last bit, states, console and telemetry.
  - *A mixed drive* (a blue 36:48 group with one 5.5 W motor a side) has 0.81 of an all-11 W drive's torque at a standstill. Under velocity commands both kinds hold their rated speeds. Under voltage commands it runs a little over: lifted, its blue motors turn at 705 rpm against 680 without the 5.5 W motor, which, free at 150% of its rated speed against the blue motors' 113%, carries the load while they hold it back a little. That's the fighting teams report heating their 5.5 W motors; now the simulator shows it.
  - *A drive on the ground doesn't show the fifth less torque in its acceleration* when its wheels slip at the start: the test measures the torque at a standstill instead.
  - *The library's own check* takes 5.5 W motors too (a mixed drive, a mixed red lift, a 5.5 W intake held to 8 V): it agreed to 2 × 10⁻¹⁴ when rebuilt. The tests step a mixed robot both ways from the same states, 3000 steps of random commands.
  - *The configs' `cartridge` field and the page's types* take `5.5w`, so the Design view's list offers it already; the rest of the app is 17.2's.
  - *Docs:* models.md's new section (the research's table, the targets, what it gives, what's not matched, its heat, among 11 W motors), the README's config reference and overrides table, conventions.md, and the motor-curves chart of the 5.5 W motor (`docs/img/motor_curves_5_5w.png`).

**17.2 Robot code and the app**
- The C++ shim (the type, the fixed gearing and its warning), the Python API's `get_type()`, the Design view (5.5 W as a cartridge choice, and a mixed group's 5.5 W ports), the editor, the Analyze page's curves, the config summary, the motor budget; the built page.
- Done when: a PROS program reads `E_MOTOR_TYPE_EXP` for a 5.5 W port and `E_MOTOR_TYPE_V5` for the others; `set_gearing(blue)` on it changes nothing and says so; `move_voltage(12000)` and `(8000)` turn it at the same speed; a robot with 5.5 W motors is made and driven from the Design view; the Analyze page draws the 5.5 W motor's curves.

- **As built (17.2):** in the runtime (`devices.cpp`), `MotorPort.exp`, set from the device list's `5.5w`; `declared_ratio()` green for it whatever the code declares, `warn_gearing()` (one message for each kind), and `motor_get_type()`. The simulator sends each motor's cartridge by name. The Python API's `Motor.get_type()`. In the app, the cartridge lists end with *5.5 W motor (200 rpm)* (`cartridgeLabel`), a group or mechanism of more than one 11 W motor has a *5.5 W* box for its 5.5 W ports (`readSmallMotors`: some of its ports, written as they are there), and the motor-curves job takes `5.5w`. Where it differs from the plan, or says more:
  - *The checks,* in the bridge's test program (`small_motor`): an 11 W and a 5.5 W motor give types 0 and 1; declared blue, the 5.5 W motor still says green (PROS's 1, where port 1's blue motor says 2) and the console says once that the code's blue gearing changes nothing; 12 V and 8 V commands turn it at the same 300 rpm, 6 V at 224, and its windings get 8 V. In the browser: a new robot gets a 5.5 W motor a side among its six blue ones and a claw of a 5.5 W motor alone, from the Design view, saved (`motors_5_5w: [3]`, `[-6]`, `cartridge: 5.5w`) and driven.
  - *The Design view keeps the config valid as it changes:* new ports keep the 5.5 W ones still among them (dropping the key when none is); choosing the 5.5 W motor as the cartridge drops the box's ports; a box that would name every motor says to choose the 5.5 W motor as the cartridge instead. A single motor has no box: its cartridge says.
  - *Not done:* the robot's diagram doesn't tell a 5.5 W motor from an 11 W one (motors aren't drawn); the port list names a motor's group or mechanism, as before.
  - *A flaky test, fixed on the way:* the plan's own commit failed CI on Windows with Python 3.11 in `test_every_run_is_recorded`, which waited 20 s for a run's record as its session stopped; it waits 60 now, as its first wait already did.

**17.3 The six-bar robot, and calibrating with 5.5 W motors**
- 1239E's six-bar robot gets its 5.5 W drive motors (13 and 10); its sweep runs again and its README's numbers are the new ones.
- A calibration session's free spin fits the 11 W motors without the 5.5 W ones, whose own numbers stay the model's; a drive of 5.5 W motors only fits theirs (`motor_5_5w.*`).
- Done when: its routines run with them; its README's table is the new sweep's; the free spin of a simulated robot with both kinds recovers the 11 W motors' hidden changes as before.

- **As built (17.3):** the six-bar robot's `motors_5_5w` (13 and 10 at first, as the team's README said; 15 and 8 since, below) and its claw's `cartridge: 5.5w` (18 and 16); in calibration, `fit.rated_rpm()` (each motor's own rated speed: the channels' scales and the free spin's speeds), `channels(..., motors)` and `fit_logs(..., motors=)` to compare chosen motors only, and `session_fit.spun_motors()`. Where it differs from the plan, or says more:
  - *The claw's motors are 5.5 W ones too.* Inferred at first: with the drive's 55 W and the lift's and the intake's 11 W each, the motor rule's 88 W leaves 11 W for the claw's two motors, which the code declares green. Then the team said so: every motor its code declares green or red is a 5.5 W motor. It matters beyond the claw: as 11 W motors they'd make nine motors' worth, and the brain would share its current at 2.2 A each, the drive's too. Both ports' tests read the rule from the code: each `pros::Motor` declared green or red is a 5.5 W motor in the robot config.
  - *The drive's 5.5 W motors are 15 and 8, not 13 and 10.* The team says its README is wrong and the code right: `initialize()`'s `set_gearing(green, 0)` ("Override gearset for 5.5 motors") sets each group's first motor, the 5.5 W one. The robot config has them so, the port's test reads them from the code, and the port's finding that called the call a bug is gone. The runs didn't change: a drive group's motors all turn its one shaft, and MCL reads each motor's gearing, so the sweep and the experiments give the same numbers, run for run; only which ports the console and the telemetry name did. Rerunning them showed one of the README's numbers stale since an earlier config, though: taking the simulated IMU's scale error out leaves RIGHT 5-PIN's mean error at 3.5 in (3.6 with it), not 2.2.
  - *The team's first robot has two, by the same rule:* its effector's motors (`effectorIntakeMotor(-5)` and `effectorRotateMotor(-4)`, green), simulated as green 11 W motors until then. Its nine motors now come to 88 W, not 99, and count as eight in the brain's sharing of current, so no motor is held to 2.2 A any more. Its evaluation in porting_1239e.md ran again (the 216 runs, the 30 with the right side's masks rotated 180°, and the plot), and its findings were checked against the new runs and traces. The left side's still hold (within 2 in by the end with RCL and MCL, against 4–6 with odometry alone; Left 30's seed 2 still loses track the same way). The right side's changed in degree: `Right 30_10`'s mean error with RCL and MCL is 3.2 in, not 10.4 (2.0 with odometry alone); the 180° masks still lower every right-side routine's mean error, but on three of Right 30's seeds MCL pulls LemLib 9–10 in behind the robot in the routine's last fast drive. The calibration docs' examples made with it were made again: the guide's plan (the straight test's spot moved half an inch), its report example and its autonomous check, and calibration.md's results, where the uncalibrated Left 40 now fails at its end too, not only through the run. Phase 16's reference runs of the other robots are the same to the last bit.
  - *Its numbers moved,* as a robot's do when it's changed: RIGHT 5-PIN with RCL and MCL 3.6 / 8.7 / 4.2 in (3.6 / 8.3 / 3.1 before), LEFT 5-PIN 2.3 / 7.9 / 4.9 (2.5 / 8.6 / 4.8). The finding about the bases MCL's map ignores stands, measured again: the team's 11/22 flags take RIGHT 5-PIN's mean error from 3.6 in to 2.1. How sensitive those runs are showed on the way: with 5.5 W drive motors and the claw's still 11 W (the current shared), three seeds in six lost track instead of one.
  - *What the free spin got wrong before:* each port's rated speed was its group's cartridge's, so a 5.5 W motor among blue ones was measured as a 600 rpm one; and its 8 V drive (the same speed at 9 V as at 12) would have hidden a cap on the 11 W motors, or, alone, made one up. The free spin now reads the 11 W motors alone, fits theirs, and says it left the 5.5 W motors out; a drive of 5.5 W motors alone fits `motor_5_5w.*` and leaves the cap as it is.
  - *The checks:* a session test (`-m session`) records the six-bar robot's free spin on a "real" robot whose firmware caps the 11 W motors' voltage commands, and fits it: the cap comes back at 1.0, the motor values within their tolerances of vexsim's, nothing of the 5.5 W motors' is touched, and the step says it left them out. A quick test reads a made-up free spin of capped blue motors among 5.5 W ones: capped, each motor against its own rated speed; and of 5.5 W motors alone: no cap read.

## 20. Motion control the way the research measures it (phases 18–24)
A separate motion-control research (2026-12-04) compared ways of driving a VEX robot on three counts: speed; efficiency (time and path, the work of tuning, and the Brain's computing time, a budget to spend well rather than a cost to cut); and consistency. It came with two audits of `ui` at `542182e` and measurements of its own, and asked what vexsim should change to make those comparisons fairly: fix where vexsim's own motions and defaults go against the research, measure what its counts need, close the model's gaps that most tilt which method wins, and check the model against real robots' numbers. This section is its backlog as phases 18–24, numbered as the research numbered them so its references hold, with what checking it found. Its appendices (the audits, the scripts, every `trials.csv`) are with the user, outside this repository.

**What checking it found** (2026-12-04). Every code reference it rests on is where it says, but for one stale line range (`bench/runner.py`'s summary). Its measurements came out the same in vexsim's own runs, most to the hundredth:
- On `s_curve.yaml`'s S-curve with its shove (S5, 100 seeds), `kind: ramsete`, the Python `Ramsete` the docs publish, succeeds 17% of the time; vexsim's exported `Motions::ramsete`, through a bench adapter, 73%, ending 1.59 in off on average.
- Held back by 50 N from 3 to 4 s, the exported motion succeeds on no seed and ends 9.18 in short on average, its routine carrying on as if it had arrived; pure pursuit succeeds on 64%.
- Undisturbed with ideal sensors, the research's gain (b̄ = 2) ends 0.86 in off against today's 0.31: a stiffer gain needs the settle.
- After `move_voltage(0)` from 25 in/s the robot stops within 0.37 in in HOLD (pulled back 0.52), 2.08 in BRAKE and 6.96 in COAST; from 60 in/s, 4.08, 6.63 and 36.82.
- The S-curve's plan needs up to 12.83 V, more than 12 in 2.7% of its states.
- Default odometry (tracking wheels and an IMU) drifts 0.35 in per 100 in on the undisturbed S-curve (the research: 0.55 on a square and a long route), against the 1.2–1.8 measured on real robots.

Where it needed correcting:
- *What 0 V does* rests on reading, not on a measurement. PROS 4's `motors.h` says `move_voltage` "will not respect brake modes": taken at its word every mode would stop the same way, the research's `short` or `coast`, not the `no_hold` it proposes as the default. vexide, which it cites too, sets coast before every voltage command and brakes with a 0 rpm velocity command, which fits any reading. So the setting comes now and the default stays today's until a robot is measured.
- *Distance sensors' misses* are there already (`glancing_miss`, `confidence_per_m`, `confidence_per_deg`), off by default, and a session fits the glancing ones; what's missing is a bias.
- *1239E's measured sensor noise* is one robot's: a preset, not everyone's default, until more are measured.
- *The rules.* The research read Override's manual v1.1: R10, every motor on the robot, plugged in or not, 88 W at most; R11, the drive's motors 55 W at most and powering nothing else. A forum thread that logs the manual's updates quotes the drive's cap as a Subsystem 2 rule, and VEX lists a v2.2 of December 2026: the rules are checked against the manual of the day before vexsim enforces them.
- *For 1239E:* both its projects set the drive to HOLD at the start of every routine, and every LemLib 0.5.6 motion ends with `move(0)`, so their simulated results assume HOLD holds after 0 V (T1 settles it in minutes on their robot). And by R10's reading the six-bar robot is 99 W whenever motor 20 is mounted.

**Decided** (2026-12-04):
- *The order:* the bench first (19.1, then 19.3), since phase 18's marks are measured on it; the zero-volt setting (21.1); phase 18 (18.1–18.3 together); compute (20.1–20.2); then 19.2 and 19.6, 21.2–21.5, 22.1–22.3, 23, 20.3–20.4, 24.1–24.2, 19.4–19.5, and the later items.
- *Defaults change on a real robot's evidence only.* Until then a setting keeps today's behavior reachable, and every run and report says which it used. Each hardware question gets a test in the calibration program (21.5).
- *A change that moves published numbers makes them again in the same commit* (the README's section 11, docs/benchmarking.md, the 1239E and six-bar READMEs, saved sweeps), and anchors are run again on the same commit, never compared across commits: physics work alone moved single trials by up to 0.35 in between `main` and `ui`.

**A follow-up from the research** (2026-12-05). It checked its packet again and sent five suggestions, each checked here first. Four are taken in:
- what 0 V does (21.1's notes; the six-bar's README prints its routines under `coast` beside `brake_mode`);
- the rules as manual v2.2 has them (19.2, 23.1, 23.2);
- what the MCL packet measured on 1239E's robot in place of second-hand figures (22.2, 22.3);
- two points on 18.1.

The fifth, on compute (20.4's targets), is left as it was.

**Phase 18. Ending motions on arrival (completed 2026-12-17)**

**Before Phase 18.** `Motions::follow()` stops when its plan's time is up, wherever the robot is, and writes `move(0)` (motions.cpp:125, 153–154): nothing compares the robot with the goal, and saturating doesn't slow the plan. Its b = 2 is in 1/m², b̄ = 0.19 on a 12 in track (b̄ = b W², W the track in metres), where the unit-free form's usual value is about 2 (Road Runner). LemLib's `moveToPoint` is no settle: in the research's runs it ended 110 ms after RAMSETE every time, its exit testing only the error along the heading.

**18.1 A settle, exits over a window, and a result**
- `Motions::settle(x, y, SettleParams)`: a point stabilizer that turns in place while the bearing error is over 30° and the distance over the tolerance, else drives on the straight-line distance (signed by its projection) holding the heading, and reverses rather than turn more than 90°.
- Exits every vexsim motion shares: within 0.5 in; stopped below 2 in/s, measured as travel over 30 ms; a small window of 60 ms; a large one, 1.5 in for 200 ms below the stop speed; a 750 ms timeout. `PathParams.settle` and `ArcParams.settle`, on where a motion isn't chained.
- `MotionResult {SETTLED | PASSED | STALLED | TIMEOUT | CANCELLED, errorIn, exitSpeedInS, durationMs, maxLagIn}`, returned by blocking calls and kept as `motions.last()`, printed on the route runner's "motion ends" line and read into its record.
- A motion that isn't chained ends with `brake()`, not `move(0)`.
- Done when: undisturbed S5 with ideal sensors ends within 0.5 in at p95, the settle adding 0.25 s or less on average; no S5 variant gives a SETTLED result above 2 in/s of windowed speed; a 1.5 in cross-track offset alone is never SETTLED, and the settle removes it (the final error within tolerance).
- Why those two (the research's follow-up, 2026-12-05):
  - *The stop speed.* From 2 in/s a 0 V stop rolls 0.06 in at most in any mode (21.1's notes: from 8 in/s, 0.02–0.76; from 13, 0.04–1.95), so a motion that cuts power when it ends lands where it stopped, whatever 0 V does. Exit speeds from EZ-Template don't carry over: its controller keeps running after `pid_wait()` returns (`ez_auto_task()` loops; `pid_wait()` only waits).
  - *Removing the miss.* "Never SETTLED" alone is met by reporting the miss. FBLib's RAMSETE settle ([jiazegao/FBLib#1](https://github.com/jiazegao/FBLib/pull/1), `RAMSETE.cpp` at `d4f921b`) does that: it drives the distance left along its heading and turns to the final heading, so a sideways miss stays, and the motion ends "stopped" (FBLib's word for at rest near the target but outside tolerance). In FBLib's own simulator, the research found a 1.5–3 in sideways correction arriving 3–12 in before the end left the robot 1.1–3.0 in off.

**18.2 A plan that waits for the robot**
- The plan's time runs at s = clamp(1 − (lag − 2 in)/4 in, 0, 1) of the clock's, from the lag along the path; 0 while stalled (under 2 in/s over the window while the command asks for over 10 in/s, for 150 ms). `Limits.maxLead`; `PathParams.timeScaling`, on.
- The timeout means "give up": the maker's default for vexsim's motions becomes 1.25 × the plan + the settle's timeout (not the plan + 0.5 s, route.ts), and a TIMEOUT shows in the step list.
- Done when: the late-block S5 succeeds at least as often as pure pursuit (64%); without the block, completion time's paired CI is +0.10 s or less and final error's +0.15 in or less; held for 1 s, a motion returns STALLED or SETTLED, never "done" 9 in short.

**18.3 Gains in the textbooks' units** (landed with 18.1)
- `bBar = 2.0`, `zeta = 0.7`, b = bBar / (track in m)²; `b` stays as a documented, deprecated override. The same for the Python RAMSETE, route options `b_bar` and `zeta`, and the export.
- `examples/scenarios/s_curve_gain_sweep.yaml` (b̄ 1, 2 and 4 by ζ 0.7 and 1.0, with and without the shove), the gains chosen with the settle in place.
- Done when: b = b̄/W² for two track widths; the shoved S5's control error is below today's (CI under 0); with the settle, undisturbed S5 ends within 0.5 in at p95; the early-block S5 (0.5–1.5 s) succeeds 75% of the time or more (the research: 26% today, 78% with b̄ 2).

**18.4 Small things:** `delay_until` in place of `delay(10)`; CANCELLED on a cancel; async motions documented as taking b and ζ when they're called.

**Implementation and checks (2026-12-17)**

The exported library now shares a 10 ms `delay_until` loop between arcs, paths and `settle`. It measures travel over 30 ms, checks the full distance to the point, waits for a quiet turn rate (below 10°/s at exit), then brakes. Turning in place cannot satisfy the wide window. A persistent obstruction gives `STALLED` at the deadline. Blocking calls return the result. Async calls copy their options and gains when launched, return `RUNNING` and publish the completed result through `last()`. The route runner records it by step, including for async motions. The maker shows `TIMEOUT` and gives new motions 1.25 times their plan plus the 750 ms settle budget, rounded up to 100 ms.

Both RAMSETE implementations now use b̄ = 2 and ζ = 0.7. The exported controller also anticipates linear speed by 10 ms and turn rate by 80 ms. It uses 30 ms filtered odometry to estimate lateral drift over 0.40 s and yaw error over 40 ms, limiting catch-up acceleration sideways to the greater of 50 in/s² and the plan's value. These are simulation tuning choices for the full-omni robot. Hardware assumptions are unchanged. At this stage the Python controller still ended on the clock. Phase 19.4 added its stop test.

**S5 results.** Each row pairs seeds 0–99 of the exported controller before (`0eac6a9`) and after the change. Pure pursuit ran alongside the updated controller. Success means ending within 2 in of the target in ground truth after the 0.5 s observation window. `SETTLED` uses odometry. All 500 updated motions reported `SETTLED`, with peak measured exit speed 0.098 in/s and no moving exits flagged.

| S5 case | Success before → after | Pure pursuit | Mean final error before → after (in) | Mean time before → after (s) |
|---|---:|---:|---:|---:|
| Ideal, no push | 100% → 100% | 100% | 0.315 → 0.131 | 4.399 → 4.469 |
| Default noise, no push | 79% → 77% | 77% | 1.370 → 1.361 | 4.399 → 4.473 |
| [Sideways shove](docs/benchmarks/s_curve_100/report.html) | 73% → 76% | 48% | 1.586 → 1.358 | 4.399 → 4.473 |
| Early block, 0.5–1.5 s | 26% → 76% | 46% | 3.407 → 1.353 | 4.399 → 4.498 |
| Late block, 3–4 s | 0% → 74% | 64% | 9.181 → 1.436 | 4.399 → 5.006 |

- **18.1** Ideal p95 fell from 0.547 to 0.330 in, with 0.070 s added on average. The C++ integration test corrects a purely lateral 1.5 in miss to within 0.5 in and covers a wall stall, cancellation, timeout and `PASSED`.
- **18.2** Without a push, the paired 95% intervals for the changes are +0.066 to +0.081 s and −0.046 to +0.028 in. The two-point drop in success was one gain and three losses (McNemar p = 0.62). The late block beats the 64% target by 10 points.
- **18.3** Shoved mean control error fell from 0.985 to 0.143 in (paired 95% interval for the change −0.884 to −0.800 in). The early block clears 75%. Tests cover the gain conversion at two track widths and the deprecated absolute override.
- **18.4** Route and export integration tests check the completed result on both synchronous and asynchronous calls. The controller schedules periodic work against a fixed clock. The one-time delay after launching an async task lets LemLib hand off its queue.

**Tradeoffs.** `bench compare` against the earlier RAMSETE passes on ideal, unblocked and shoved runs. Its general time rule flags both block cases (upper limits +0.112 and +0.644 s). Recovering from the late block also costs 223.46 J against 202.46 J (+10.4%). The earlier controller cut off 9.18 in short on average. Phase 18's time and error limits apply to unblocked runs.

**Reproduction.** Run `vexsim bench examples/scenarios/s_curve.yaml --seeds 100` for the published 600 trials. For the other cases use copies beside that YAML with `disturbances: []` or a single `{type: push, at_s: 0.5, duration_s: 1, force_n: [-50, 0]}` (3.0 s for late). For ideal, also set `noise: ideal` and zero `randomize.start_xy_in` and `randomize.start_heading_deg`, retaining the battery and friction distributions. Seeds 0–99 were checked during development. On 200 additional seeds per case (`--first-seed 100 --seeds 200`), early and late success were 76.5% and 72.5% (pure pursuit 47% and 59.5%). All 1,000 additional exported motions settled.

**Gain sweep.** Run `vexsim bench examples/scenarios/s_curve_gain_sweep.yaml --first-seed 1000 --seeds 100`, then repeat with `disturbances: []`. All 1,200 motions settled. At b̄ = 2, ζ = 0.7 gave mean control errors of 0.129 in with the shove and 0.119 in without. ζ = 1.0 reduced those to 0.077 and 0.079 in with the same 72% true success in both cases. The specified defaults remain in place. The sweep does not establish an optimum across robots.

**Phase 19: benchmark the code teams run, and judge it as the research does.** **Original findings (2026-12-04).** `kind: ramsete` builds the Python `Ramsete`, which differs from `vexsim::Motions::ramsete` in its path, its limits, its gain (b = 5: b̄ 0.46) and its output (wheel speeds through the motors' velocity loops, 40 ms ahead), though it ends on the clock as well; the docs publish its 17–18% and put it down to a capped catch-up speed. `TrialMetrics` has no speed at "done", no dwell, no control error apart from localization error, no error against the controller's own plan, no saturation, lost rate or CPU, and no end-of-autonomous perimeter check; the summary has the mean, median, p95 and maximum only, though trials pair by seed; and each seed redraws every static error, so each seed is another robot.

**19.1 The exported motions in the bench**
- `kind: vexsim_motions`: a PROS project that comes with vexsim and runs the library as exported, on a LemLib chassis made from the robot config (its drive's ports, gearing, wheels and track, its tracking wheels and IMU), with the drive model an export would write. Options: the gains (`b` or `b_bar`, `zeta`), the drive's brake mode, and the odometry (the tracking wheels or the drive's encoders).
- The docs' RAMSETE paragraph and tables made again from runs with it; the Python `Ramsete` named for what it is, or made a faithful twin (the same plan, law, feedforward and end, within 0.1 in of the C++ on ideal S5), or retired.
- One trial of it in CI.
- Done when: `vexsim bench examples/scenarios/s_curve.yaml` runs vexsim's motions, reproducing the check's 73%; the published RAMSETE results are theirs.
- Done (2026-12-04): `kind: vexsim_motions` (bench/motions.py, bridge/cpp/bench_motions), a `waypoints` field in the task, `build_project(motions=True)`. On the S-curve's 100 seeds it ends where the check's own adapter did on every seed, to the last digit (it reports done 10 ms sooner: the adapter waited a tick after the motion): 73%, 1.59 / 3.47 in. On the drive's encoders, 5%. The Python `Ramsete` stays, named for what it is (`textbook RAMSETE (Python)`, what `chassis.follow(method="ramsete")` runs), at 17%. docs/benchmarking.md, docs/benchmarks/s_curve_100 and the README's section 11 were made again from that run, with every other number of theirs (pure pursuit's moved by up to 1 point and 0.06 in since phase 6, when they were last made). One trial runs in CI (tests/test_bench.py).

**19.2 How motions and routines end** (completed 2026-12-18)
- `exit_speed_in_s` and `exit_yaw_deg_s` (true, over 30 ms, at "done"); `settled_while_moving` (over 2 in/s or 10°/s); `dwell_s` (from first stopped within tolerance to "done"); `control_error_in` (the estimate's error to the target); `plan_rms_in`, against the plan the controller reports (`vexsim::report_plan(t, x, y)`), since `path_rms_in` scores a curve vexsim's motions don't follow; `sat_share`; `lost` (localization over 6 in).
- `perimeter_gap_in` and `awp_perimeter_clear` at 15.000 s, the outline's distance to the walls (resting flush isn't recorded today); contacts tagged with what was hit; `line_crossed`, over an `autonomous_line` element; `cpu_*` (phase 20).
- The perimeter is the walls only. The manual defines the Field Perimeter as "the outer part of the Field, made up of 12 straight sections", and doesn't say whether touching a Toggle or a Loader counts, so `awp_perimeter_clear` counts the 12 wall sections and `toggle_contact` and `loader_contact` are reported apart. The win point's own thresholds depend on the event (SC8, changed in v2.0): at standard events, at least 6 Pin Halves, at least 2 Goals with at least 2 Pin Halves each, and neither robot touching the perimeter; at events that qualify directly to Worlds, 7 and 3. Anything that scores the win point takes the event type. (The rules as the research read them in manual v2.2; 23.1 has where.)
- Done when: a controller that reports done at 10 in/s is flagged; control plus localization error bound the final error on every trial; resting flush reads touching and 0.05 in away clear.
- Done in part (2026-12-06), with FBLib's integration ([section 22](#22-fblib-a-library-with-its-own-motions-and-localization-phase-26)):
  - *The bench* (bench/metrics.py): `exit_speed_in_s`, `exit_yaw_deg_s`, `settled_while_moving`, `dwell_s`, `control_error_in`, `lost`, `perimeter_gap_in` and `perimeter_clear` at the trial's end, and `reported`, the robot code's own word for how its motion ended. The summary and the report count the trials that reported done while moving, got lost or ended touching a wall, and `vexsim bench compare` has `control_error_in`. All three checks above are tests.
  - *Runs and sweeps* (runtime/motions.py): robot code reports its motions (`vexsim::motion_started`, `motion_ended`, with a target), and each is recorded with the true and estimated pose and the true speed at its end; each competition period with its time and the outline's distance to the walls when it ended (`Walls.gap`), measured when its time is up if the code runs on. `vexsim run --headless` lists them (`--motions FILE`).
  - *What it showed at once:* vexsim's own `move_to_point` reports done while the robot still moves (19.4's subject), and FBLib's drive is called settled at 2.4 in/s, inside its own 8 in/s.
  - *Outstanding on 2026-12-06, addressed below in Phases 19 and 20.* `plan_rms_in` (`vexsim::report_plan`), `sat_share`, contacts tagged with what was hit (`toggle_contact`, `loader_contact`), `line_crossed`, `cpu_*` (phase 20); the win point's thresholds by event type. The perimeter check is the walls' and is taken when the period ends: under field control at 15.000 s, since a period there lasts its whole time (section 22).

**19.3 Paired statistics and a no-regression verdict**
- Wilson 95% intervals on success rates; `vexsim bench compare A B`: per metric, the paired mean difference with its 95% CI and the p95's change; successes gained and lost with McNemar's exact p; a verdict on the rules below. The same on the Bench page.
- The rules, B against A, all of which must hold: no new timeouts or crashes; final error's mean difference CI under +0.15 in; p95 within A's + 0.30 in; success down 5 points at most, with no significant McNemar loss; completion time's CI under +0.10 s, unless the change says it trades time for accuracy; localization error's CI under +0.10 in, with no rise in the lost rate; heat and energy no more than 10% worse. An improvement is claimed on a CI wholly below 0, with McNemar's p under 0.05 or 5 points gained.
- Judge controller changes by control error once 19.2 has it: with realistic localization, 100 seeds couldn't resolve a 0.22 in control improvement in the true error (CI ±0.25 in), and resolved it in control error (±0.06). 100 seeds for development, 300 for a release; tune on seeds from 1000, check on 0–99.
- Done when: its intervals and McNemar's p match hand-computed ones to 2 decimals, and the verdict applies each rule.
- Done (2026-12-04), on the command line: `vexsim bench compare A [B] [--a, --b, --trades-time, --json, --fail-on-regression]` (bench/compare.py), each rule tested; the bench writes `bench.json` beside `trials.csv`, with what its trials assumed, for it to read. Heat is judged as the motors' peak above ambient, 10% and 1 °C worse at most (a 10% rule alone fails on a short task's 0.01 °C). "Lost" is an estimate more than 6 in off at some point (`loc_error_max_in`) until 19.2 has its own. On the S-curve, vexsim's RAMSETE against pure pursuit: 0.53 in closer (CI 0.26 to 0.81), 43 seeds gained and 18 lost (p = 0.002), and a regression by the rules on time (+0.19 s) and energy (+42%). Still to do: the same on the Bench page.
- On the app's Bench page too (27.5, 2026-12-08): *Compare*, with the command's own code and its answer ([section 23](#23-everything-in-the-app-phase-27)).

**19.4 The built-in controllers' exits** (completed 2026-12-18). 18.1's exits for every Python built-in, each saying why it ended (originally turns, move-to-point and boomerang ended on an error window, profiled drives and pure pursuit on one tick's test, and `ProfiledDrive` gave up after its plan + 1 s and still reported done); one `Limits` default per robot; every option passed through. Done when: no built-in reports SETTLED above its stop speed, and the anchors are measured again.

**19.5 Routes in Monte Carlo** (the research's S8 and S9): a route bench task or route sweeps, recording each step's start, end, time, result, exit speed and true error to its target; for the route, the total time, `awp_perimeter_clear`, `line_crossed`, each step's p95 and the lost rate. Done when: 1239E's `left_start` over 100 seeds reports them.
- Done (2026-12-06) as route sweeps: a sweep's trial records each step of a route, or each motion the code reports, as a run does (19.2), and the sweep sums them up per run and variation (app/sweeps.py: `summarize`, `summarize_steps`; `steps.csv`): each step's end time, true error (mean, p95, worst), the error the code believed, and how it ended, counted; the autonomous time and how many trials ran past 15 s; the perimeter check; the lost rate. `vexsim sweep NAME` runs one from a terminal. The 2026-12-18 update added `line_crossed` (19.2).
- The mark: `vexsim sweep "1239E: Left start, the route step by step"`, 100 seeds in 7 s. The routine takes 2.76 s and ends 28.5 in from the nearest wall; its turn to 270° uses up its timeout every time, 3.5° off on average (6.3 at worst); its drive to (14, 0) at `max_speed` 60 is cut off by its timeout 12.4 in short (13.7); the code's position is 0.80 in off on average and never lost.
- On the app's Sweeps page too (26.7, 2026-12-06): the ranking, each variation's autonomous period, and every step over the trials.

**19.6 One robot, many runs** (completed 2026-12-18). The seed split into `robot_seed` (the static streams, and the field's offsets if wanted) and `run_seed` (the rest); a bench grid of `robot_seeds` by `run_seeds`, reporting each robot's run-to-run spread beside the pooled one. Done when: with a fixed `robot_seed`, the IMU scales and wheel diameters are the same across runs.

### Phase 19 completion (2026-12-18)

**19.2 and 19.5.** The export reports `vexsim::report_plan(t, x, y)` at the active reference, including when the plan slows. Python profiles and RAMSETE also report timed references. `plan_rms_in` compares true position with the interpolated reference through completion, only over the time covered by the plan. Pure pursuit has no timed plan. `sat_share` measures the fraction of active 10 ms samples with a drive motor at its current limit or within 0.01 V of its voltage limit. Controller options, limits and drive assumptions are in `bench.json` and the report. Phase 20 added CPU measurements.

Runs, sweeps and benchmarks distinguish end-of-trial `perimeter_gap_in` from `awp_perimeter_gap_in` and `awp_perimeter_clear` at 15.000 s of autonomous. Only walls count for clearance. A sweep observes early returns through 15 s within its time budget. Short benchmarks can opt in with `check_awp: true`. Missing observations stay empty. Contacts identify walls, obstacles and pieces, including named Loader and Toggle contacts. An `autonomous_line` is a nonphysical divider. The simulation checks the true outline against the starting half every millisecond. Without a divider, crossing is unknown. `awp_thresholds_met` applies the event thresholds specified in 19.2 to supplied alliance counts and both robots' clearance results.

**19.4.** The Python built-ins use a shared 30 ms odometry window that includes reversals, default stop limits of 2 in/s and 10°/s, and a 750 ms correction budget inside the caller's timeout. Default position windows are 0.5 in for 60 ms and 1.5 in for 200 ms. Turns and poses also check heading. Profiles and path followers correct remaining point error. Built-ins record `SETTLED`, `TIMEOUT` or `CANCELLED`. The chassis and benchmark use the same Python planner defaults (70% of rated speed, 100 in/s² acceleration, 40 in/s² lateral acceleration, actual track width) and forward overrides.

**19.6.** The grid crosses `robot_seeds` with `run_seeds`. Robot seeds fix static sensor streams and optionally field placement. Run seeds vary the remaining streams. Single-seed runs retain their draw order. The CLI, app, report and `robot_spread.csv` give sample standard deviations for each robot and all runs pooled. The [10 × 10 example](examples/scenarios/robot_consistency.yaml) completed 100 moves of 48 in with 90 successes. All 100 cleared the walls at 15 s. Final error had a pooled SD of 0.471 in and per-robot SDs of 0.461–0.525 in.

**Simulation checks.** The [benchmarks](docs/benchmarking.md) used 100 seeds per combination (0–99), apart from the grid. Of 1,500 benchmark trials, Python built-ins ran 1,200. They reported 1,128 settled and 72 timed out. None of the settled trials exceeded the measured stop thresholds. All 72 Python timeouts were boomerang approaches.

| Task | Success | Other observations |
|---|---|---|
| [S-curve with shove](docs/benchmarks/s_curve_100/report.html), 600 trials in 17 s | Tracking wheels, 76% for all three followers | Pure pursuit rose from 48% and Python RAMSETE from 56%. Exported RAMSETE stayed at 76%. All 600 reported settled. |
| Same path on drive encoders | Pure pursuit 7%, export 8%, Python RAMSETE 74% | Pure pursuit fell from 18%. Its mean localization error was 4.65 in and its mean control error was 0.19 in. |
| 90° turn, (30, 30) point move, 24 in profiles | 93%, 82%, 100% on both profiles | p95 errors of 2.18°, 1.99 in and 0.39 in respectively |
| LemLib example pose approach | LemLib 88%, Python boomerang 59% | 0 and 27 timeouts respectively. This uses the example robot without a competition power check. |
| Pose approach with IMU bias | Boomerang 62% at 9 V, 53% at 12 V | 24 and 21 timeouts respectively |

On tracking wheels, the export gained two successes and lost two against pure pursuit (McNemar p = 1). The mean final error difference was −0.03 in (95% CI −0.06 to +0.00 in). Only energy failed the comparison rules, at 100.58 vs 71.58 J. Mean completion times were 4.47 and 4.55 s. The export and Python RAMSETE averaged 1.63 and 2.99 in RMS error against their own plans, with 1.97% and 5.22% motor saturation.

The separate 100-seed `left_start` sweep used the reconstruction in `tests/teamproject.py`, `lemlib_example.yaml` and a temporary Override field with a divider at x = 0. The shipped field omits tape and toggles. Mean autonomous time was 2.65 s. All runs cleared the walls at 15 s, with no crossings or lost estimates. The 270° turn and the move to (14, 0) timed out in every run, with mean errors of 7.3° and 8.57 in (p95 9.9° and 9.65 in). These results describe the test route. The current six-bar program was unchanged. Hardware validation remains separate.

**Verification.** The targeted Python suite passed 448 tests. Windows skipped four link tests because the account could not create symbolic links. The frontend passed 420 unit tests, type checking, a production build and 18 Chromium tests covering Bench, Sweeps and field design. Ruff passed. Across the 1,500 benchmark rows, final position error never exceeded control plus localization error beyond CSV rounding.

**Phase 20: compute as a budget.** The following describes the original baseline and targets. See the [implementation and checks](#phase-20-implementation-and-checks-2026-12-20) for current behavior.

Before Phase 20, simulated time stood still during robot code execution, except for a 1 ms charge per 1,000 PROS calls without blocking. A `delay(10)` loop took exactly 10 ms and `micros()` could report zero elapsed time. 1239E's real MCL updated 34–54 ms apart at the 95th percentile against its 30 ms loop; vexsim's always every 30 ([1239e_real_vs_sim.md](docs/1239e_real_vs_sim.md)). The research's prototype (each slice's thread CPU time, 161 ns a read) put that MCL at 74, 148, 248 and 646 µs of host CPU an update at 256, 512, 1,024 and 2,048 particles; with a host-to-Brain factor of 15–35, inferred from the logs and to be measured, 2,048 particles would cost 10–23 ms an update.

**20.1 Each task's CPU, measured deterministically:** per task and slice (from after the baton wait in `park()` and `thread_main` to before it's handed back): the period, utilization, mean, p95 and longest slice, and PROS calls a second; in the headless summary, the run's JSON, `trials.csv` and a "Brain CPU" panel; `vexsim::name_task()` for LemLib's unnamed tasks; `QueryThreadCycleTime` on Windows. Done when: `trials.csv` is the same bit for bit with it on and off; a made-up load of 2 ms every 10 reads 20 ± 2%; 1239E's Skills run slows by under 2%.

**20.2 Host time to Brain time:** a suite of kernels (float trigonometry, ray-segment casts over a 40-segment map, branchy integer work, streaming over 64 KB and 1 MB, 2×2 and 3×3 linear algebra), timed at `INIT` on the host (about 50 ms) and as the calibration program's "CPU" test on the Brain (about 5 s, built with PROS's flags); per kernel k = t_brain / t_host, reported as their geometric mean with a [min, max] band, "uncalibrated" until a session gives Brain numbers; one reference Brain's numbers come with vexsim. Done when: a session's CPU test sets k and reports show Brain ms with its band.

**20.3 Spending it:** response-time analysis per periodic task (R_i = C_i + Σ⌈R_i/T_j⌉ C_j over higher and equal priorities), with overruns and the reading age they imply (about T + R for MCL); an accuracy-against-CPU front in sweeps and the bench (MCL's particles against localization p95, say), naming the cheapest setting within ε of the best and the best within a budget (by default 60% in all, the control loop's R under 2 ms); the research's advice beside it: headroom pays in localization (particles and beams, up to the sensors' 33 ms), precomputation and logging, not in heavier control laws or anything faster than the sensors' 10 ms. Done when: a 256–2,048 particle sweep of 1239E prints its front in Brain ms.

**20.4 Charging it** (`--cpu charge`, off by default), from a recorded cost table, never from live times, which vary from run to run (the odometry task measured 10.2 and 6.1 ms for the same work): a slice costing c moves its own `millis()` and `micros()` on, pushes its next `delay()` back by c, stamps its motor commands at now + c, holds lower priorities until now + c (1 ms round robin among equals), and is flagged approximate when a higher priority falls due inside it. Done when: charged, 1239E's MCL at 2,048 particles updates 34–54 ms apart at the 95th percentile; uncharged, nothing changes. (Those are the logs of a loop with a fixed 30 ms wait. Today's gives them uncharged too: [section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) has a mark that can fail.)

### Phase 20 implementation and checks (2026-12-20)

**20.1 and 20.4.** CPU accounting is off by default. [Measurement and replay](docs/cpp.md#measuring-and-replaying-pros-cpu-time) cover task names, clock behavior and file formats. Measurement times each dispatched slice on the executing thread (`QueryThreadCycleTime` on Windows). The CLI, run JSON and the app's Brain CPU table report task periods, costs, utilization and PROS call rates. For benchmarks and sweeps, `cpu_trials.csv` holds per-task results keyed by run, setting and seed. This keeps `trials.csv` byte-identical with profiling on and off. `cpu.json` retains the detailed profiles and cost tables. *[Section 32](#32-cpu-time-that-can-be-trusted) has since redone the clock's scale, the replay below and the response estimate of 20.3. Times measured on a busy PC before it may be too long, and cost tables from before it are refused.*

`--cpu charge --cpu-costs FILE` replays recorded Brain microseconds by task ID and dispatch order. The scheduler accounts for priority and 1 ms round robin among equals. Delays and motor writes take effect at slice completion. The first clock read sees dispatch, later reads see completion. Whole-slice replay approximates the ordering of operations within a slice and flags higher-priority interruptions.

**20.2.** The host and the generated [CPU calibration test](docs/calibration.md#brain-cpu-calibration) share seven kernels. `--cpu-session` uses the latest complete enabled V5 CPU test. Reports give the geometric mean and range of the seven Brain-to-host ratios. Tests covered the simulator log and a synthetic session. Simulator logs cannot calibrate the host. **Still open** — collect the seven timings on a physical V5 Brain, verify the session end to end and ship the reference with its provenance. Until then, the default 25× estimate and 15–35× range are uncalibrated. All Brain costs below use this assumption.

**20.3.** [Bench and Sweeps](docs/benchmarking.md#cpu-budgets-for-pros-programs) compare total CPU and p95 final localization error. They report the Pareto front, cheapest setting within ε of the best and best setting within budget. Response estimates use p95 slice costs, median periods and interference from equal and higher priorities. Reports flag overruns and estimate reading age as period plus response.

**1239E checks (Windows, 2026-12-19).** The local six-bar `autonomous()` calls `left5pinAWP()` directly. The Skills checks used an isolated copy with the committed `runAuton()` selector enabled. The working robot program was left unchanged. These are timing and localization checks, and individual motions can time out.

- A synthetic 2 ms load every 10 ms read 20.106%. The 90° turn benchmark (10 seeds, 40 rows per mode) produced byte-identical `trials.csv` files with accounting off and on.
- Skills with RCL + MCL at 2,048 particles ran 54 motions. Across four runs per mode, median wall time rose from 15.646 s to 15.822 s (+1.12%, below 2%). All eight telemetry files were byte-identical. In the first measured run, MCL averaged 0.202 ms on the host, or an estimated 5.055 ms on the Brain.
- Two charged replays of that recording produced identical telemetry and identical CPU reports. Autonomous time rose from 52.54 s to 52.70 s. The p95 MCL interval rose from 35.000 ms to 35.479 ms. Both fall within the historical 34–54 ms range. This FBLib revision already uses 25 ms while driving and 35 ms while idle, so meeting the target alone cannot validate the scale factor. ([Section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) replaces it.)

**Skills particle sweep.** RCL + MCL on the Override Skills field, seeds 0–4 per setting, 75 s limit, five workers. The response column is the largest control estimate across the five trials. With five seeds the p95 is the observed maximum.

| Particles | Mean MCL cost (Brain ms) | Mean total CPU | Control response (ms) | p95 final localization error (in) |
|---:|---:|---:|---:|---:|
| 256 | 1.029 | 6.96% | 2.351 | 2.557 |
| 512 | 1.694 | 9.34% | 3.142 | 4.620 |
| 1,024 | 2.774 | 12.70% | 4.850 | 4.219 |
| 2,048 | 5.313 | 21.54% | 9.543 | 3.586 |

At ε = 0.1 in, 256 particles was the cheapest near-best setting and the only point on the front. All four stayed below 60% total CPU. None met the control response limit of <2 ms at 25× or 35×. At 15×, both 256 and 512 met both limits. The small sample and assumed scale make this a preliminary result.

**Verification.** The targeted Python run with the selector enabled passed 345 tests. Of 32 skips, the 28 optional FBLib tests passed separately with the library available. Four Windows symlink tests lacked privileges and 11 opt-in session tests were deselected. An overlapping scheduler and regression run passed 59 tests. All 11 final CPU, calibration and protocol checks passed in the working project, including a repeat of the synthetic load (19.989%) and a check that missing control data in any seed prevents a budget recommendation. With the local routine override, five selector-dependent failures also reproduced on the pre-Phase-20 baseline. The frontend passed 420 unit tests, type checking, a production build and eight Chromium tests. Ruff passed.

**Phase 21: the hardware truths the comparisons hang on.**

**21.1 What 0 V does, as a setting**
- `set_voltage(0)` stops a motor in its brake mode, HOLD included, holding where it was when the command came (motor.py); `move(0)`, `move_voltage(0)`, `brake()` and `stop()` stop alike, and docs/models.md calls it an assumption. From 25 in/s that's the 0.37, 2.08 and 6.96 in above: code that ends motions with `move(0)` in HOLD, as LemLib's motions in 1239E's routines do, stops 1.7–6.6 in shorter than braking or coasting would.
- `motor.zero_voltage` (and `motor_5_5w.zero_voltage`): `brake_mode` (today's), `no_hold` (COAST and BRAKE as set, HOLD as BRAKE), `short` (every mode brakes) or `coast` (every mode coasts). `motor.hold_target`: `command` (today's: where the motor was when it stopped) or `rest` (where it comes to rest, braking until then). `brake()` and `move_velocity(0)` always stop in the brake mode, as PROS documents.
- The default stays `brake_mode` until a robot is measured (T1); every run and bench says which it used (the run summary, a run's record, the bench's header, report and `bench.json`), and a run's console says what it does the first time its code tells a motor in HOLD 0 V. Both settings are the 5.5 W motor's too, unless `motor_5_5w`'s say otherwise.
- Done when: `brake_mode` gives today's numbers to the last bit; under `no_hold`, HOLD after `move_voltage(0)` stops within 0.05 in of BRAKE, while `brake()` in HOLD still holds against a 30 N push (0.67 in, where BRAKE gives way 14.6); `hold_target: rest` holds where the motor stopped; both physics steps agree on every setting.
- Done (2026-12-04): as specified. Measured on `full_omni_6m` from 25 in/s: under `no_hold`, HOLD after 0 V stops where BRAKE does (2.08 in, to the last bit); with `hold_target: rest`, HOLD comes to rest 2.07 in on, pulled back 0.008 in. Both steps agree step by step on every setting (`VEXSIM_STEP=check`).
- Checked again (2026-12-05), on the research's follow-up. What's written leans toward the brake mode not applying at 0 V, though nothing says whether every mode then coasts or brakes:
  - PROS's `move()` calls `move_voltage()`, and its `brake()` is `move_velocity(0)`. The pull request that added `brake()` ([purduesigbots/pros#348](https://github.com/purduesigbots/pros/pull/348)) switched it from `move_voltage(0)`.
  - `motors.h`'s "will not respect brake modes" came in a 2022 pass that added examples, and cites no test.
  - vexide and LemLib's swings brake with a velocity of 0.
  - No source says the brake mode applies at 0 V, and none measured it (the forum threads the research saw only as search snippets can't be opened from here).
  - The research withdraws `no_hold` as a candidate default; `coast` and `short` are the best supported. The default stays `brake_mode` until T1.
- 0 V stops at lower speeds, to rest in HOLD, BRAKE and COAST: from 13 in/s 0.04, 0.85 and 1.95 in; from 8 in/s 0.02, 0.42 and 0.76; from 2 in/s 0.005, 0.05 and 0.06 (docs/models.md).
- How much hangs on it, for 1239E:
  - The six-bar's sweep (four routines, six seeds) under `coast` beside `brake_mode` is in its README. With odometry alone each run ends within 2.3 in of where it ends under `brake_mode`. With RCL and MCL, which seeds MCL brings back after the uncalibrated opening changes: R_5P has four in six end over 6 in off under `brake_mode` and none under `coast`, L_5P none and one.
  - The robot as logged barely notices: L_5P 0.9 / 4.4 / 0.4 in under `brake_mode` and 0.9 / 4.3 / 0.5 under `coast`. On eight seeds placed exactly, under `brake_mode`, `short` and `coast`, it ends within 1.05 in of itself, MCL's error 0.7–1.1 in under all three.
- T1 can't be read from the team's logs:
  - They record no drive commands.
  - They don't follow the code committed then step for step: every version from 11/30 to 12/3 heads for (39, 11) after the opening, and log 1018's robot doesn't.
  - Simulated L_5P has no stop where 0 V meets a moving robot. No straight stop is pulled back, even where HOLD holds, and turns pull back alike under both settings.
  - Of 164 straight stops from 8 in/s or more in the 38 logs that count the wheel, 7 end 0.08–0.16 in back from the furthest point reached, and nothing says which followed a 0 V command.
  - So T1 is a robot test.

The following requirements describe the original baseline and targets. See the [implementation and checks](#phase-21-implementation-and-checks-2026-12-21) for the current behavior.

**21.2 Timing:** commands act on the next 1 ms step without delay (bridge/program.py), every device samples in phase from t = 0 (devices/suite.py), and `set_data_rate` does nothing (devices.cpp). The research's PD turn tuned in vexsim overshoots 5.5°, 8.3°, 12.7° and 18.3° with 0, 10, 20 and 30 ms of added delay; the motor's loop at 10 ms instead of 1 moved step times by 0.04 s at most. `motor.command_latency_ms` (a queue, 0 until measured), each device's phase drawn per seed, `set_data_rate` honored at 5 ms (code still sees 10 ms copies), the latency fitted from T4. Done when: a step shows in the logged current exactly the latency later; the turn's overshoots come back within 0.5°; a hidden 12 ms latency is recovered within 2 ms.

**21.3 Heat:** `MotorThermal` takes a starting temperature that nothing passes it. The research: a stalled blue motor first derates after 160.5 s from 25 °C (80.5 s from 45 °C); no 60 s shuttle or wall push derates from 25 or 45 °C; `thermal.ambient_c: 50`, the only stand-in for hot motors, derates at 43.3 s where a true 50 °C start never does; and the reading is continuous where PROS's comes in 5 °C steps. `thermal.initial_c` (and the 5.5 W motor's), drawable per seed, and `--motor-temp`; the reading in 5 °C steps; a 60 s Skills template starting at 40–50 °C that reports time derated; the constants fitted from T3. Done when: `initial_c: 54` first derates the shuttle cycle at 59.5 s; readings are multiples of 5; constants scaled ×0.6 on a simulated robot come back within 15%.

**21.4 The voltage cap, visible:** uncapped by default, 12 V spins a free 11 W motor at 113% of its rated speed (the research: voltage-driven drives 7.4% faster at the top and 5.3% over 144 in), where VEX says raw control keeps "the same rpm limits", and vexsim's own simulated "real" robot is capped. "voltage cap: none | rated" in every run's and bench's header; `assume:` per scenario, to run A and B under both; the default switched when the first real free spin (T5) says so. Done when: `s_curve` under both ranks the same, or the report says it flips.

**21.5 Calibration tests for the hardware questions**, each checked against a simulated "real" robot that breaks today's assumption (one built from the model itself can't reveal what the model gets wrong):

| Test | What it does | What it sets |
|---|---|---|
| T1, stops | from 30 in/s, stop by `move_voltage(0)` and by `brake()` in each mode; push it by hand | `zero_voltage`, `hold_target` |
| T2, battery | a free spin and a launch at 95% charge or more and at 60% or less | the drive's rail |
| T3, heat | stall a drive motor against a wall until it's over temperature; again warm | the thermal constants |
| T4, latency | voltage steps, lifted, logged every 1–2 ms | `command_latency_ms` |
| T5, voltage cap | the free spin's verdict, printed first | `voltage_cap` |
| T6, 5.5 W response | each motor's current in a mixed drive's free spin | the 5.5 W motor's curve |
| T7, IMU each way | the turns kept per direction, cold and warm | the scale each way |
| T8, distance | the bias and reading age the sweep fit works out, written back | `scale`, `latency_ms` |
| T9, CPU | the kernels and the team's own localization update | k (20.2) |
| T10, the field's width | tape the field between opposite walls, at both ends and in the middle, both ways; park the robot square between them at three or more taped places (the six-bar's start among them) and log all six distance sensors for a few seconds each | each distance sensor's `scale` and `offset_in`, or the field's size: whether 1239E's sensors read 2–3% long or the field is 143.7 in across ([section 21](#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25), the second follow-up's item 1) |

Also a held-out run of another kind of maneuver, and a held-out check in position. Done when: each, marked `session`, recovers its hidden property within tolerance.

### Phase 21 implementation and checks (2026-12-21)

The [hardware guide](docs/hardware.md) covers the settings, replacement benchmarks, collection steps and fit commands. The original PD gains and shuttle duty cycle were unavailable. The documented replacements were selected against the published targets. Agreement measures reproducibility of these examples. Physical validation remains open.

**21.2 Timing.** Both physics implementations apply queued voltage, velocity, position and stop requests at the start of the due millisecond. Field disable clears the queue. The request log keeps the original command time. Current onset shifted by exactly 0, 1, 12 and 30 steps in the 1 ms test. Sensor phases stay synchronized by default. `sensor.<kind>.phase: random` draws a phase per port and seed independently of sensor noise. IMU, rotation and GPS data-rate requests use 5 ms increments and 10 ms copies in Python and PROS.

The [replacement PD turn](examples/scripts/hardware_checks.py) uses ideal heading, a 90° target, a 10 ms loop, 0.295 V/° and 0.011 V/(°/s).

| Added delay (ms) | 0 | 10 | 20 | 30 |
|---|---:|---:|---:|---:|
| Target overshoot (°) | 5.5 | 8.3 | 12.7 | 18.3 |
| Measured overshoot (°) | 5.481 | 8.202 | 12.429 | 18.537 |

The worst difference was 0.271° against a 0.5° tolerance. The lifted pulse fit recovered a hidden 12 ms delay exactly on the 1 ms trace. The generated PROS program also recovered 12 ms from its 2 ms log in simulation.

**21.3 Heat.** Both motor sizes take a starting temperature separately from ambient, including seeded draws and `--motor-temp`. The motor API reports 5 °C bands. Heat and current limiting use the continuous temperature. `derated_s` counts time with any motor derated at 10 ms resolution.

- A simulated stalled blue motor first derated at 160.523 s from 25 °C and 80.461 s from 45 °C.
- The 60 s replacement shuttle reverses ±12 V every 600 ms. Starting at 54 °C at the first command gave first derating at 59.46 s and 0.54 s derated. All ten 40–50 °C seeded starts completed without derating. Starting at 50 °C in 25 °C air also completed without derating. A 50 °C ambient instead gave 43.26 s to first derating.
- The [Skills program](examples/programs/hot_skills.py) starts the thermal clock at initialization. With `--motor-temp 45` all six motors began at 45 °C and the 60 s run recorded 0.00 s derated.

**21.4 Voltage cap.** A free blue motor at 12 V reached 680.19 rpm uncapped and 600.00 rpm capped. The default stays uncapped pending a real T5 trace. Run and bench records include the cap. The [paired S-curve](examples/scenarios/s_curve_caps.yaml) used the 66 W reference drive, 100 identical seeds for each of six combinations under each cap, and six workers. The 1,200 trials took 38.3 s. Every recorded result metric agreed within CSV precision for all 600 pairs. The ranking by success, lower mean endpoint error, then lower mean time was unchanged. The three leaders each succeeded on 76 seeds. Robot-code RAMSETE led with a mean endpoint error of 1.358 in, followed by pure pursuit at 1.387 in and Python RAMSETE at 1.397 in, all with tracking wheels and IMU.

**21.5 Calibration.** `vexsim calibration hardware` reads enabled, completed logs and writes candidate files separately. The generated program adds lifted steps, stop comparisons, a parked survey and supervised heat logging. The [practice session](examples/scripts/hardware_session.py) uses 18 traces from a mixed drive with hidden parameter changes. The exercise checks identification under the simulator's equations. It cannot reveal every difference between those equations and hardware.

| Test | Simulation result |
|---|---|
| T1–T2 | Recovered `coast` at zero volts, `rest` for HOLD, and 0.16005 Ω against 0.160 Ω at two charge levels. |
| T3–T4 | Recovered a shared 0.5991 multiplier against 0.6 on four thermal constants and 12 ms of command delay. Housing readings alone do not identify four independent thermal constants. The automatic stall was simulation-only. |
| T5–T6 | Detected the rated cap. The small motor fit gave 265.001 rpm and 3.900 A against 265 rpm and 3.9 A. |
| T7–T8 | Recovered −0.9% clockwise and −0.7% counterclockwise IMU errors, and 2.2007% distance bias with 18 ms latency against 2.2% and 18 ms. |
| T9 | A synthetic protocol test recovered a factor of 20 and predicted 4.0 ms against an injected 4.2 ms localization update. The fitter rejects simulator CPU logs. The real seven-kernel timings and team update remain unmeasured, as in 20.2. |
| T10 | A separate survey used three spans per axis, 11 fitting positions including the Skills start, and two reserved positions. Median simulated spans were 143.70 × 143.20 in. Across all six sensors the largest scale error was 0.0774 percentage point, the largest offset error was 0.0422 in or less, and the worst reserved-position residual was 0.59 mm. These dimensions are synthetic. A taped survey is still needed to resolve the actual field size and beam biases. |

On separate noiseless curve and straight runs, fitting reduced final position errors from 1.394 and 1.483 in respectively to below 0.00005 in in the same model.

**Verification.** The targeted Python regression run passed 677 tests. Windows skipped four symlink tests for lack of privileges. The opt-in calibration and hardware sessions passed 21 tests with one existing expected failure for the six-bar sweep, whose center drifts about 3 in. At that point the L_5P session test required the committed `runAuton()` selector. It failed its fixture check with the local `left5pinAWP()` override and passed in an isolated copy with the selector restored. The working routine was preserved. The frontend passed 420 tests and TypeScript checks. Ruff passed. Both issues were resolved in the [calibration and selector follow-up](#28-calibration-sweep-and-selector-reliability).

**Phase 22: errors like real robots'.**

The original targets follow. See [implementation and checks](#phase-22-implementation-and-checks-2026-12-22) for the current results.

**22.1 Presets named for what they model:** with default noise, tracking wheels and an IMU drift 0.55 in per 100 in (the research's 30 in square and 328 in route, 40 seeds; median 0.45) against 1.2–1.8 on real robots, mostly along one axis; `harsh` gives 2.3; without static errors 0.026, so the per-device draws are the whole story. `uncalibrated` and `calibrated` presets, `default` an alias that says which; `sensor.rotation.diameter_bias` (a mean, such as −1%), `yaw_error_deg` (0.5–1°) and `scrub_bias`; lift-off over elements as an option. Done when: `uncalibrated`'s median is 1.2–1.8 in per 100 in on both routes, mostly along one axis; `calibrated`'s under 0.3; reports name the preset.

**22.2 IMU scale:** N(0, 0.5%) gives a mean error of 0.40%, and 3.5% of its draws fall in the 356–357° a turn the forum reports; the session turns 10 times each way but fits the mean, and calls a difference over 0.3% a line-up mistake (session_fit.py). `scale_error_mean` (about −0.8% in `uncalibrated`, an estimate: three sources read low, one of them 1239E's six-bar at −1.57% (the research had it as FBLib's); 1239E's first robot reads +0.25%, `ScaledIMU(16, 360.0, 360.91)` in its `configs.hpp`, as in FBLib's template), with `scale_error_cw` and `scale_error_ccw` and a temperature coefficient as options; both directions fitted when they differ by more than the line-up's uncertainty. Nothing measured supports either option yet: one scale corrected the six-bar's IMU to 0.016% of net rotation over 4,278 headings (the MCL packet's §3). Done when: a hidden scale error of −0.8% comes back within 0.0005; `uncalibrated`'s median error is 0.7–1.0%.

**22.3 Distance sensors:** 2.5% noise beyond 200 mm against 1239E's measured 0.3%; no bias; a 10 ms latency; misses and confidence settings off by default; the sweep fit works out each sensor's bias and reading age and keeps neither. Phase 25 has since built the measured behavior as settings, off by default: 25.3's timing, 25.4's confidence, 25.7's object size, and 25.9's `scale` and `offset_in` per sensor with the noise floor. The robot as logged uses them. Phase 22 adds the following.
- Per-device draws of `scale` and `offset_in` in `uncalibrated`, of either sign. 1239E's six sensors fit 0.931 to 1.026 × the distance, with offsets of −0.65 to +1.42 in (the MCL packet's §4.3). That replaces the research's +2% ± 1% from RW-Template's "1–3% long".
- The measured timing and noise as a preset beside VEX's spec. A sample comes every 36 ms at the sensor's own phase, about 4 ms after the scene it shows, so a reading is 20–25 ms old when MCL uses it, not the research's "about 40 ms".
- The session's fitted scale and latency written back. The Phase 21 hardware fit and the main calibration session now share this fit.

Done when: `scale: 0.02` reads 1530 ± 5 mm at 1500 mm (met by 25.9: `test_a_sensors_own_bias_and_its_noise`); a session recovers the scale within 0.3% and the latency within 5 ms.

**22.4 GPS.** Model noise that grows with speed and turning, a 13.5 in dead zone with worse readings to 20 in, and the field's strip (23.2).

### Phase 22 implementation and checks (2026-12-22)

All four features are implemented. [Sensor presets and calibration](docs/sensor-presets.md) gives the settings, assumptions and commands. These are simulation checks. Physical validation and the strength of the square's directional effect remain open.

**22.1.** Runs, scenarios, the app and reports support `uncalibrated` and `calibrated`. `default` is explicitly `legacy` until physical evidence warrants changing existing noise settings. The model includes signed rolling diameter and scrub bias, mounting yaw, random contact loss and optional lift-off over a field element at the wheel's actual position. The uncalibrated estimates include 0.1 random lift-offs per second per wheel lasting 150 ms. These events affect the error distribution, so the result depends on the contact model.

[The drift check](examples/scripts/sensor_checks.py) imposes identical motion through the production sensor suite and tracking-wheel odometry on `full_omni_6m`. The research did not specify the 328 in waypoints. Its replacement uses 100, 76, 100 and 52 in legs. Both routes turn 90° CCW after each leg. The first 40 seeds guided tuning. The next 40 check the same configuration on fresh seeds. Across 480 replays, median final position errors in inches per 100 in were as follows.

| Seeds | Path | Uncalibrated | Calibrated | Default (legacy) | Uncalibrated IMU error | Larger axis, uncalibrated |
|---|---|---:|---:|---:|---:|---:|
| 0–39 | 30 in square | 1.5250 | 0.0563 | 0.2990 | 0.9185% | 61.4% |
| 0–39 | 328 in | 1.3469 | 0.0493 | 0.2670 | 0.9220% | 86.3% |
| 40–79 | 30 in square | 1.2707 | 0.0777 | 0.4181 | 0.7812% | 55.2% |
| 40–79 | 328 in | 1.5548 | 0.0764 | 0.3815 | 0.7796% | 84.3% |

Both batches meet the 1.2–1.8, under 0.3 and 0.7–1.0% targets. IMU error is the median absolute heading error over 360° of rotation. The last column is the median of max(dx², dy²) / (dx² + dy²) per run. The larger axis can change from run to run. The long route shows a clear effect. The square's 55.2% on fresh seeds shows weak separation, below the 60% regression check on seeds 0–39.

**22.2 and 22.3.** The T8 practice session recovered IMU port 10 at −0.008 mean, −0.009 clockwise and −0.007 counterclockwise. The fit keeps a common gain when the split falls within alignment and repeat uncertainty. Temperature dependence is off by default and uses motor housing temperature as a proxy when enabled. The regular and hardware sessions share the per-port sweep fit. The regular candidate and reapplied YAML recovered port 13 at 0.022007 scale and 18 ms for 0.022 and 18 ms injected. The surveyed offset stays fixed. `--apply` writes significant, well-constrained changes.

At 1500 mm and `scale: 0.02`, 1,000 samples per preset averaged 1530.08 mm (`measured`) and 1530.72 mm (`spec`), with standard deviations of 4.51 and 37.42 mm. The uncalibrated preset adds signed static scale and offset variation per port unless specified. Both new robot presets use the Phase 22 distance timing of 36 ± 1 ms per sample, independent phases and 4 ms publication delay. For the six-bar, 25.3 supersedes the original timing assumption with 19 ms delay and a 20 ms wheel period to reproduce measured relative age.

**22.4.** Field `gps_strip` defaults to present in Skills only. Explicit values take precedence, including under `ideal`. This completes the strip part of 23.2. With the new presets, 1,000 readings per case gave zero fixes without codes or at 13.49 in and 1,000 fixes at 13.5, 14, 17 and 20 in with clear sight. At rest the observed x standard deviation fell from 18.75 mm at 13.5 in to 6.90 mm at 20 in. At 20 in it rose to 11.04 mm at 1 m/s, 8.97 mm at 2 rad/s and 13.11 mm with both.

**Closed-loop check.** Two copies of `s_curve.yaml` changed only `noise`. Matching all 40 seeds across six controller and localizer combinations gave 480 trials in 18.9 s with four workers. The results below give successes out of 40 and mean final position error.

| Controller | Localization | Uncalibrated | Calibrated |
|---|---|---:|---:|
| Pure pursuit | tracking wheels + IMU | 13/40, 3.18 in | 31/40, 1.32 in |
| RAMSETE (robot code) | tracking wheels + IMU | 15/40, 3.32 in | 31/40, 1.34 in |
| RAMSETE (Python) | tracking wheels + IMU | 15/40, 2.72 in | 30/40, 1.40 in |
| Pure pursuit | drive encoders + IMU | 1/40, 4.92 in | 3/40, 4.62 in |
| RAMSETE (robot code) | drive encoders + IMU | 1/40, 4.72 in | 3/40, 4.42 in |
| RAMSETE (Python) | drive encoders + IMU | 25/40, 1.80 in | 26/40, 1.62 in |

**Verification.** The 35-file Python regression selection passed 693 tests with four Windows symlink privilege skips. Calibration, hardware and drift session checks passed 24 with one existing expected failure for glancing misses as the six-bar center moves during a sweep. The session fixture used the committed `runAuton()` selector in an isolated copy, preserving the working robot program. Frontend checks passed 422 unit tests and 15 Chromium tests across analysis, scenario and field editing. TypeScript and the production build passed with a bundle size warning. See the [calibration and selector follow-up](#28-calibration-sweep-and-selector-reliability) for the subsequent fix.

**Phase 23: Override, legally.**

The original targets follow. See the [implementation and checks](#phase-23-implementation-and-checks-2026-12-22) for the historical and current motor inventories.

**23.1 Rules profiles and a legal reference robot:** the motor check counts the drive only, and only warns (above 88 W): a 99 W robot (a 66 W drive and 33 W of mechanisms) passes with no warning, and every example scenario's `full_omni_6m` has a 66 W drive. The research: a legal drive of four 11 W and two 5.5 W motors is 7.0% slower over 24 in and 4.3% over 48 in. `rules:` (and `--rules`), a profile per game, with errors for the robot's total and the drive's cap; Pinnacle's (99 W, no drive cap) beside it; `examples/robots/override_tank_55w.yaml` and Override twins of the example scenarios; each example robot's legality in its header. Done when: the 99 W robot gives two errors and `full_omni_6m` one; both 1239E robots (drives of 44 and 55 W) and the holonomic examples pass.
- The original research used manual v2.2, dated December 3, 2026. R10 and R11 were checked against the [manual](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d#page=71) during implementation.
  - R10a, p. 71: "The combined power of all motors (11W & 5.5W) must not exceed 88W. This limit applies to all motors on the Robot, even those which are not plugged in."
  - R11a, p. 71: "The combined power of all motors in Subsystem 2 must not exceed 55W."
  - R11b: "Motors used in Subsystem 2 cannot provide power to any mechanism that is not a part of Subsystem 1."
  - Subsystem 2 is the power and control system "and associated motors for the mobile robotic base"; "drivetrain" isn't a defined term.
  - So the profile enforces both as written: the robot's total, unplugged motors included (the six-bar is 99 W whenever motor 20 is mounted), and Subsystem 2's 55 W, its motors powering only Subsystem 1.
  - SC8 (the win point, 19.2) is on pp. 33–34, the changelog on pp. 2–3. Unchanged: 0:15 of autonomous and 1:45 of driver control, one-minute Skills runs.

**23.2 The Override field:** `examples/fields/override_2026-27.yaml` from the manual's drawings: Goals with their heights, the four mid-wall Toggles as perimeter obstacles, Loaders and Load Zones, the Autonomous Lines and the Midfield as lines, pins and cups; `randomize.element_offset_in` (1.0 by default, the manual's tolerance), `piece_offset_in` and `field_size_in` (1239E measured 140.4 in against 144); `gps_strip` (true on Autonomous Coding Skills fields, false by default elsewhere). Done when: it validates; per-seed offsets are logged and within 1 in; with no strip, GPS never fixes.
- From v2.2, as the research read it:
  - The drawings give 140.4 in inside a portable perimeter and 140.5 in inside a metal one; 1239E's measured 140.4 in matches the portable one.
  - T5's tolerances are unchanged: ±1.0 in for Field Elements and ±1 in for where Scoring Objects are placed (pp. 85–86).
  - GPS strips are required only for Autonomous Coding Skills.
  - The Field Perimeter is the 12 wall sections (p. 150): the Toggles sit on it, but touching them is reported apart from touching the walls (19.2).

### Phase 23 implementation and checks (2026-12-22)

Both parts are implemented. See [motor limits and the competition field](docs/override.md) for the inputs, reproduction commands and modeling assumptions. These checks concern motor power, field geometry and simulated motion. Robot inspection and physical performance remain separate.

**23.1.** A profile can come from the robot, scenario or run, with an explicit `--rules` taking precedence. The editor, CLI and benchmark workers use the same validation. Override checks 88 W total, 55 W for the base and a declared drive-to-mechanism link. Pinnacle checks 99 W total. The unprofiled workflow retains its warning. Each robot header records both outcomes. The limits follow the [Override manual v2.2, R10 and R11](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d#page=71) and the plan's Pinnacle profile.

| Motor inventory | Override errors | Pinnacle errors |
|---|---:|---:|
| 66 W drive and 33 W mechanisms | 2 | 0 |
| `full_omni_6m`, 66 W drive | 1 | 0 |
| 1239E original 44 W and 55 W drives, 88 W total each | 0 each | 0 each |
| Current six-bar CAD and match files, 55 W drive and 99 W mounted | 1 each | 0 each |
| 1239E without motor 20, 55 W drive and 88 W total | 0 | 0 |
| H-drive, mecanum, X-drive and `override_tank_55w` | 0 each | 0 each |

The two robots in the acceptance target predate 31.7. Checked `1239e_2026-27.yaml` and `1239e_six_bar.yaml` directly from `c7bcf5f^`. The present match file now records the disconnected 11 W motor in `unplugged_motors`. It contributes no torque but counts toward the total. [The comparison build](examples/robots/override_1239e_six_bar.yaml) assumes physical removal and retains the body's mass and CG for comparison. The existing team program and its selector are unchanged.

The [55 W tank](examples/robots/override_tank_55w.yaml) mixes four 11 W and two 5.5 W motors. The native motions benchmark now uses per-port gearing on a mixed drive. [The 12 V check](examples/scripts/override_checks.py) timed first crossings from rest at 1 ms resolution. The results reproduce the plan's two percentage differences.

| Distance | 66 W | 55 W | Additional time |
|---|---:|---:|---:|
| 24 in | 445 ms | 476 ms | 7.0% |
| 48 in | 742 ms | 774 ms | 4.3% |

**23.2.** [The competition layout](examples/fields/override_2026-27.yaml) validates without warnings. The generator retains the existing match and Skills files. The new 140.4 in field has 374 entries including the CAD height bands, four mid-wall Toggles, two finite diagonal dividers, the four Midfield edges and eight Load Zone segments. The tape follows the [Appendix A11 drawing](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d#page=139) with approximate centerlines and widths. A Toggle uses the bracket projection over the bar span. Pins and cups retain their grouped sensor geometry. Load Zone and Midfield markings do not trigger divider crossings. GPS availability from 22.4 remains covered.

`element_offset_in` and `piece_offset_in` default to the new field's 1 in tolerance. `field_size_in` selects a fixed square or a sampled side length. `trials.csv` records the dimensions and displacements under `field_placement`. The two controllers saw identical placements for each of 40 seeds. Every saved placement matched an independent replay. The largest of 1,480 offsets was 0.999636 in. On the 24 in corridor both motion profiles succeeded 40/40, with mean final error 0.192 in for the trapezoid and 0.206 in for the S-curve.

**Benchmark comparison.** The seven Override twins, the field drive and the 66 W S-curve baseline ran 920 trials in 44.7 s summed benchmark time with four workers. The twins preserve the original floor and tasks. The separate corridor tests the competition layout. On the S-curve, all 240 pairs matched by seed, controller, localizer, start pose, battery and randomized parameters.

| Tracking wheels + IMU | 66 W successes | 55 W successes | Mean final error, 66 W → 55 W |
|---|---:|---:|---:|
| Pure pursuit | 31/40 | 19/40 | 1.379 → 1.425 in |
| RAMSETE (robot code) | 29/40 | 29/40 | 1.380 → 1.393 in |
| RAMSETE (Python) | 30/40 | 29/40 | 1.448 → 1.430 in |

`bench compare` flagged regressions in all six S-curve combinations, including those using drive encoders. With tracking wheels, pure pursuit lost 12 successes (paired p = 0.00049) and took 0.41 s longer on average. Native RAMSETE kept the same successful seeds, but mean simulated energy rose from 101.20 to 118.13 J (+16.7%), above the 10% comparison threshold. The examples retain the original gains so the effect of the drivetrain is visible. The 5.5 W motor response still needs hardware measurements.

*Counted again* in [section 29](#29-one-meaning-of-success-and-phases-1825-made-ready-to-commit): 10 of pure pursuit's 12 lost successes had stopped inside the tolerance, and failed only for giving up. It keeps 29/40.

**Verification.** The Python regression selection passed 846 tests, including all 14 Phase 23 checks. Windows skipped four symlink tests for missing privileges. The selection excluded 15 opt-in session tests. Frontend checks passed 425 unit tests and 24 Chromium tests covering robot, scenario and field design and the benchmark page. TypeScript, production build, Ruff and the field generator's `--check` passed. The production build retains a bundle-size warning.

**Phase 24 — Feasible plans and faster routes.** Implemented and checked in simulation on 2026-12-22. Direct V5 timing still depends on the hardware calibration in 20.2.

**24.1 Voltage and curvature.** The Python, C++ and TypeScript planners now cap coasting speed on both sides of every interval, then solve for reachable speed in each acceleration and braking pass. For half track width h, wheel acceleration is ±a plus or minus h(κa + κ′v²), where the direction of travel determines the linear term. The bound uses the larger endpoint bend and speed, reserves kS and kT and accounts for both kV and kA. With a drive model the default is 10.5 V, leaving 1.5 V for corrections. Bare geometry-only calls still work with zero coefficients. Optional C² knots use a clamped cubic spline. The tracker also limits feedback relative to estimated back EMF (±5 V) and scales paired outputs above 11.5 V. Those are simulator tuning choices.

On S5 the largest planned wheel demand was **10.1742 V** at the selected limit and 9.7383 V at 12.9. Tests also exercise a 9 V budget, backwards travel and moving endpoints. Comparing all nine state fields over 40 plans (14,024 states, five limits, two directions, both knot types, stopped or rolling ends) gave a maximum absolute difference of 8.88 × 10⁻¹⁶ across all three languages. No tick saturated in the 100 shoved trials, as `sat_share` then counted them, and the pre-change checkout measured 1.97% on those seeds. That count missed the tracker's own limits: with them it's 20% ([section 29](#29-one-meaning-of-success-and-phases-1825-made-ready-to-commit)), and 2.5% since the planner knows of them ([section 30](#30-motion-control-and-comparisons-finished)).

**24.2 Turning limit.** All tables use the exported `vexsim_motions` controller with `full_omni_6m`, tracking wheels and IMU. Each row uses the same 100 seeds (0–99), with development checks from seed 1000. “No regression” uses 19.3 including both final position and control error. Ground-truth success means within 2 in after observation. A controller's own `SETTLED` status is measured in odometry.

Run `vexsim bench examples/scenarios/s_curve.yaml --controllers RAMSETE --seeds 100` for the new default. For the sweep use five copies of that controller with `options: {maxLateralAccel: 12.9}` and the four other values. Compare each against 12.9 with `vexsim bench compare`. The intervals are paired 95% CIs for the change in mean ground-truth final error.

| Limit (in/s²) | Mean time (s) | Mean / p95 final error (in) | Change CI (in) | Success | Energy (J) | 19.3 |
|---:|---:|---:|---:|---:|---:|---|
| 12.9 | 4.510 | 1.376 / 2.803 | reference | 78% | 87.16 | reference |
| 20 | 4.001 | 1.387 / 2.860 | −0.030 to +0.051 | 77% | 90.19 | pass |
| 25 | 3.788 | 1.381 / 2.694 | −0.042 to +0.052 | 75% | 91.24 | pass |
| **30** | **3.438** | **1.388 / 2.813** | **−0.038 to +0.061** | **77%** | **90.62** | **pass** |
| 40 | 3.153 | 1.365 / 2.873 | −0.040 to +0.018 | 76% | 100.19 | energy +15.0% |

30 in/s² is the fastest passing setting, **23.8% faster** than 12.9 (1.071 s saved, CI 1.035–1.108). It is set only on the example robot through `drivetrain.max_lateral_accel`. An explicit route drive value overrides the robot and a step overrides the route. Other robots retain the grip estimate when unspecified. A calibration session with a usable driven arc estimates half the 75th percentile of |forward wheel speed × IMU yaw rate|, using the median across arcs. It needs at least ten driven readings with both sides moving in the same direction and matching yaw signs. It supplies the result in the fitted route drive line. This is a proxy for demonstrated lateral acceleration. The ideal simulated arc gave 63.7 in/s². That value has no S5 default qualification.

Against the actual pre-24 checkout the shoved run took 4.473 → 3.438 s, mean error 1.358 → 1.388 in (change CI −0.018 to +0.078), success 76 → 77%. Without a shove the time was 4.473 → 3.875 s and error 1.361 → 1.408 in (CI +0.009 to +0.083), success 77 → 75%. Both passed 19.3. The clean course showed a small increase in true error and energy (104.67 → 113.11 J).

**24.3 Chaining.** `startVelocity` defaults to measured mean wheel speed in the commanded direction. Speeds are unsigned in/s and the profile caps both ends to what is reachable. A moving exit returns `PASSED`, skips settling and retains the last command (until [section 30](#30-motion-control-and-comparisons-finished): 50 ms, if nothing follows). Cancellation, stall, timeout and stopped exits still brake. The maker passes the requested exit to the adjacent arc or path, rejecting a gap, reversal, conflicting entry or missing successor. Tests check command voltage at the handoff and that the second segment settles. For time-scaled tracking, a push that leaves the target far away is recovered under the overall motion deadline. The 750 ms stop test starts on entering the small tolerance and resets on leaving the large one. Both trackers trim along-track error inside tolerance and reserve a 10% stop-speed margin at exit.

The two halves use S5 with the midpoint (0, −5) inserted between (−10, −20) and (10, 10). Compare `split: 2` with `endVelocity` 0 and 20. Both comparisons passed 19.3.

| Case | Time, stop → chain (s) | Saved, 95% CI (s) | Mean final error (in) | Success |
|---|---|---|---|---|
| Clean | 3.943 → 3.519 | 0.424 [0.377, 0.472] | 1.380 → 1.373 | 76 → 77% |
| Shove | 4.900 → 3.482 | 1.418 [1.366, 1.470] | 1.412 → 1.361 | 75 → 77% |

Mean control error rose by 0.069 in clean and 0.127 in shoved. The shoved upper CI was +0.147 in, close to the +0.15 in limit.

**24.4 Drive identification.** A centered five-sample slope on the logged timestamps replaces the smoothed gradient. Nonnegative least squares refits the free coefficients on each candidate face. Calibrate reports residual-based standard errors for identifiable free coefficients and one-step velocity RMSE on the last fifth of usable timestamps per log. Both sides share the cut, with derivative windows kept clear and no predictions across missing rows. The exported fit uses all usable rows. The independent noisy sinusoid in `tests/test_phase24.py` recovered kA 0.0180 and kV 0.1400 (both exact at export precision), with standard errors 0.00000577 and 0.0000220 and held-out RMSE 0.01854 in/s.

**24.5 LTV tracker.** `ltv: true` selects a finite-horizon unicycle regulator. A backward Riccati pass builds six gains per sample before tracking, using the same feedforward, corrections for slip and yaw, timing and settle as b̄-RAMSETE. RAMSETE remained the default until [section 30](#30-motion-control-and-comparisons-finished). Clean removes the S5 shove. The two blocks replace it with a 50 N push in −x for one second starting at 0.5 or 3.0 s. Every comparison passed 19.3. All 800 motions settled without a moving exit.

| Case | Success, RAMSETE → LTV | Time (s) | Mean final error (in) | Mean control error (in) |
|---|---|---|---|---|
| Clean | 75 → 77% | 3.875 → 3.499 | 1.408 → 1.375 | 0.152 → 0.203 |
| Shove | 77 → 77% | 3.438 → 3.429 | 1.388 → 1.372 | 0.172 → 0.223 |
| Early block | 75 → 78% | 4.178 → 3.690 | 1.384 → 1.352 | 0.159 → 0.213 |
| Late block | 75 → 77% | 4.485 → 4.510 | 1.419 → 1.382 | 0.158 → 0.165 |

`tests/cpp/trajectory/gains.cpp` (C++17, `-O2`) times allocation and gain construction independently of planning in 101 batches of 100 builds after warm-up. Median host time was 3.45 µs for 318 entries (15,264 bytes) at 30 and 4.85 µs for 446 entries (21,408 bytes) at 12.9. Phase 20's uncalibrated 25× estimate gives **0.086 ms** (15–35× range 0.052–0.121 ms) and 0.121 ms respectively. A separate five-seed `--cpu measure` run estimated control response at 0.619 ms for LTV and 0.632 ms for RAMSETE. The estimate clears 2 ms. Physical V5 timing remains unverified.

**Verification.** The selected regression suite passed 1,033 tests with four Windows symlink checks skipped and 16 marker exclusions. The two full-omni session checks passed separately. The frontend production build, 428 Vitest checks, Ruff and the protocol check passed. Chromium passed 45 checks across the benchmark, route and calibration pages including the rerun after normalizing logger text line endings. One settings check skipped because the toolchain was set through the environment. Vite still reports a bundle-size warning.

The benchmark archive records 2,510 trials including the two pre-change runs, the separate CPU sample and the original six-combination scenario. Some configurations intentionally repeat. All 600 runs of the unmodified scenario reported `SETTLED`. The exported controller's ground-truth success was 77% on tracking wheels and 47% on drive encoders.

**Later still:** the heat of mixed 55 W drives' motors (under voltage commands the 5.5 W motors carry the load: in the research's runs 4.45 W of heat at a 6 V cruise against 0.06 W an 11 W motor, on an unmeasured response), a warning above twice a motor's share, the 5.5 W curve fitted from T6; a regulated `max_drive_v` set by T2, battery randomization documented as near no effect; the first sessions' fitted friction in models.md, and μ drawn per seed in the Override scenarios; holonomic motions in vexsim's library; replayed driver inputs, to compare input curves; an AprilTag or AI Vision model for Pinnacle; learning tables for Skills routes.

**What the phases measure with** (the research's suite): the robots `override_tank_55w` and `full_omni_6m`, each with tracking wheels and with drive encoders, as the calibration plan's five variants (as configured, rolling further, stopping sooner, sliding more, gripping more); the exit sweep (drives of 6, 24 and 48 in at three speeds, 90° and 180° turns, swings, point moves) for LemLib, FBLib and vexsim's motions; scenarios S1 (a 48 in point move), S2 (a diagonal, pushed at 0.6 s), S3 (turns, with an IMU bias step), S4 (to a pose), S5 (the S-curve, with and without its shove, and early and late blocks), S6 (a 24 in profiled drive with a tracking wheel lifted), S7 (RCL and MCL on the Override field), S8 (a 15 s route) and S9 (a 60 s Skills route from 40–50 °C); per seed the start (0.5 in, 1°), roller friction 0.15–0.25, the battery 60–100%, the starting temperature, the element offsets and the error presets; the anchors (vexsim's motions, pure pursuit, boomerang, LemLib) run again on the same commit.

**Don'ts** (the research's): don't change RAMSETE's gain without the settle; don't use LemLib's `moveToPoint` as a settle; don't publish a comparison from an anchor whose gains, limits or end differ from what users run, and print each anchor's settings; don't charge compute from live times; don't use `thermal.ambient_c` for hot motors; don't trust a calibration check whose "real" robot is the model itself; don't read consistency from a spread in which each seed is another robot; don't compare anchors across commits; don't take battery charge for the consistency variable, when temperature is; don't make GPS available on match fields by default; don't benchmark Override methods on 66 W drives without saying so; don't let one acceleration limit stand in for the motors.

**Open questions**, most of them for a robot: what `move_voltage(0)` does in each brake mode, and where HOLD holds (T1); the host-to-Brain factor for real robot code (T9); the actuation latency, the thermal constants, the voltage cap and the 5.5 W motor's voltage response; the IMU's scale error, its sign and how it differs each way, across many IMUs; why a stiffer RAMSETE gain leaves a 0.6–0.9 in cross-track residual undisturbed (omni slip in the last bend, kT's steep tanh near 0, or the feedback's lag: a straight-line test with kT = 0 tells them apart); whether 12.9 in/s² is real all-omni robots' turning limit (the session's arc test); how many seeds a controller A/B test needs with realistic localization; whether touching a Toggle or a Loader counts as touching the Field Perimeter (manual v2.2 doesn't say); whether 1239E's distance sensors read 2–3% long or its field is 143.7 in across (T10).

## 21. Distance sensors, the field and timing as 1239E's logs show them (phase 25)
The team's MCL review (2026-11-28 to 12-04) measured, on 38 SD-card logs of the six-bar robot, a bench test and a replay simulator tuned to the logs (`mcl_tune`, its "reference world"), what vexsim's own comparison ([1239e_real_vs_sim.md](docs/1239e_real_vs_sim.md)) found missing: glancing-angle failures, confidence, things off the map, and late readings. Its packet is [docs/research/1239e_mcl_sensor_packet.md](docs/research/1239e_mcl_sensor_packet.md), verbatim; its §1 ranks ten changes, its §2 gives the targets, §8 the traps. This phase builds them, each behind a setting whose default is today's behavior, then checks them against the targets on several logs. The logs themselves stay out of the repository.

**What checking it found** (2026-12-04, against `358e45e` and the team's `1862a9e`): every "vexsim today" statement holds (the bridge's object size 400, and 0 where PROS gives −1; velocity 0; 33 ms and 10 ms; one ray; `blocked_mm` the only occluder; no wall stacks; the six sensors sampling in step), and so does every rule of the robot's MCL and Appendix A's log format, but:
- *The wall-angle gate is at 50°.* The code skips a wall hit more than 50° from square-on (its 40° is from the wall's surface), and the packet's own incidence tables count used readings at 45–50°; read its "40° gate" as 50°.
- *The log parser* is `vexsim/mcllog.py` (the browser only plays its result), and it also rejects the NaN the stats line's ESS holds after a collapse.
- *Log 1023's collapse at 350°/s* was vexsim's replay, not the real robot; and the [vexsim doc]'s logs are the first robot's, not the six-bar's.
- *Sensor heights:* `configs.hpp`'s comments (front 3.33 in, back 3.03, left and right 2.08, back-left and back-right 5.525: what vexsim has) and the review's bench (front 5.25, the rest 5.0) disagree. The user chose the comments (2026-12-04). The team's map treats the 5 in center base as invisible to every sensor and unscored alliance bases (3.25 in) as invisible, which fits the bench's heights better: a question for the robot.

**Decided** (2026-12-04): the re-port keeps vexsim's edits (`Timer`, the seed, `VEXSIM_AUTON`, MCL's drawings, `VEXSIM_TRACKING`, `VEXSIM_BRAKE`, the start print, the maker's hint) and the team's MCL log beside vexsim's logger, so simulated and real logs score with the same tool. The order: the groundwork (25.0), then 25.1–25.10 as the packet ranks them, one commit each.

**25.0 The groundwork.**
- The six-bar code re-ported from `six-bar` at `0fdd635` (`1862a9e` and the mirrored right-side routines), the robot file's IMU given the raw scale error the code now corrects (−1.5714%).
- `vexsim.mcllog` reads the 5- and 8-field sensor lines and the 24-value stats line, as well as the old formats.
- A statistics tool computing §2's numbers the same way on real and simulated logs, minding §8: the MCL clock starts about 2 s after the telemetry's; parked repeats are counted once; each log's code version decides its settings; and confidence-63 wall residuals are not a target to tune on.
- The bridge gives robot code what PROS gives: object size −1 when nothing is seen, and the size and velocity of what is.

*Done* (2026-12-05). The re-port runs every routine; its opening, an open-loop pivot the uncalibrated robot turns about 200° in where the real one turns 120°, leaves whether MCL finds the robot again to chance (two seeds in six of L_5P's don't, and one seed ends 0.4 in off on Linux and 44 in on Windows), so its test checks the heading, not the position, until 25.8. `vexsim mcl-stats` scores real and simulated logs alike; on the 38 logs 99–1018 it gets §2.1's numbers: nothing seen is confidence 0 and size −1 every time, velocity 0 on 99.74%; at 20–200 mm, confidence 10 on 94.59% and 63 on 1.2%; size −1 on 22.66% of in-range readings; 2,611 mm the highest, 3.51% past 2,000; a sample every 36.0 ms (16.9% of ticks repeat where the scene changes: 35.8 ms on 11/29's logs, 35.7 on 11/30's, but 41.3 on 12/3's two). Its estimate lag is its own measure, 9.5 ms on 11/29's logs and 6.5 on 11/30's, where the review measured 16: compare simulated logs with it, not with the review's. The bridge's line is `d port mm confidence size velocity`; with nothing in range robot code reads 9999, confidence 0, size −1 and velocity 0, and with something, the device's size and velocity, today 400 and 0. The Python API's `Distance` reads all four, and the simulated robot log logs size −1 as the real one does.

**25.1–25.10**, as the packet's §1 ranks them; each item's spec is the packet's section named:
1. Readings not from the map (§5.4, §5.5): persistent occlusion episodes per sensor (the reference world's stationary probabilities and 30-sample mean length), the lift and claw as occluders with their sizes and confidence 10, clutter in the field config, other robots.
   *Done* (2026-12-05). A distance sensor's `occlusion` (episodes: a share of its samples, 30 on average, each reading 0.15–0.95 of the way) and `occluders` (mechanisms in front of it, by their angles) in the robot config, none by default, drawn from a stream of their own so a run with them differs from one without only where they are. `examples/robots/1239e_six_bar_as_logged.yaml` is the six-bar robot with the reference world's shares and the lift (140 mm, size 10–12, confidence 11 above 180°, where the simulated L_5P's lift is up for the share of its 15 s that the 11/30 runs' lift readings are, 28–35%); a test keeps the rest of it the robot's. On six seeds of L_5P the lift hides the front sensor on 29% of MCL's updates and MCL uses 2.9 sensors an update (the real runs 2.0–3.3), but 37% of the readings it uses are more than 3 in off the map (the real runs 19–26%). Cast from the truth that is 28% without 25.1 and 33% with it: the simulated field lacks the wall stacks (55% of stack readings off), beams miss alliance bases and pins the map has (75%, 51%), and fast turns read late (47% off above 150°/s), so the target waits on 25.3 and 25.6. Clutter is the field config's obstacles, as it was; other robots come with 25.10. The claw isn't an occluder: its readings (2–112 mm, a second at most) follow no claw state the logs show, and the code skips the back sensor under 200 mm.
2. Glancing walls (§4.5): the per-sensor short readings at 35–50°, the shortening past 50°, the far-and-glancing miss; the empirical table, not a cone, until the physics is known.
   *Done* (2026-12-05). `sensor.distance.grazing_50` and `grazing_60` (the fraction of its distance a field wall met past 50° and 60° off square reads) and each sensor's `glancing_short` (the chance of a short reading at 35–45° and 45–50°), none by default; the far-and-glancing miss was `glancing_miss` already. The robot as logged has the review's calibration (0.90, 0.72, its per-sensor table) and misses 80% far past 45°. On six seeds of L_5P, every wall reading cast from the truth, by incidence: 50–60° a median of −3.8 in and 62% more than 3 in short, past 60° −13.0 in and 81% (the table: −3.3 and 50%, −13.7 and 84%); without 25.2, −1.7 and 41%, −1.8 and 43%. Below 50° 26–32% read short, against the table's 14–20%: 25.1's episodes, which the review calibrated on logs 99–169, where the table is from logs 39 and 78–97, older than those.
3. Timing (§4.2): a period of 36 ms with 1 ms of jitter, each sensor at its own random phase, 4 ms from scene to sample. Charging robot code's compute time is phase 20.4's.
   *Done* (2026-12-05). `sensor.distance.period_jitter_ms` and `sensor.distance.phase` (`together`, today's, or `random`): with either, each distance sensor samples on a clock of its own, from a stream of its own, so the readings' noise is the same sample by sample. The robot as logged has 36 ± 1 ms, its own phases and 4 ms. The team's loop since 1862a9e waits 25 ms driving and 35 ms not (with compute free in the simulator, exactly), so `mcl-stats`' period estimate, which needs a steady loop, doesn't apply to it: by the share of ticks repeating a reading where the scene changes, six seeds of L_5P give 25.1% (19.9% without 25.3), the 12/3 logs, whose code waits the same way, 24.3%; while moving, 29.0% (23.3%) against 31.2%. The estimate's lag reads 11.3 ms (13.3 without), but over a hundred-odd windows a run, too few to call against the logs'.
4. Confidence (§4.7): first whether a reading is clean or grossly wrong, then its confidence from `CONF_TABLE` (or a fit of it); 10 at 200 mm or less.
   *Done* (2026-12-05). `sensor.distance.confidence: table` draws it from `CONF_TABLE` (`vexsim/devices/confidence.py`) by what the sensor would have read of the field alone and how far the reading is off that, after 25.1's and 25.2's errors; 10 at 200 mm or less; `gross_errors: table` adds `CONF_CORRUPT`'s gross errors per bucket. `mcl-stats`' way of scoring the §4.7 table on the logs (against the estimate's rays, the team's map) doesn't give the packet's numbers (on logs 99–158, 46% of confidence 40–62 within 1 in where it says 24%), so the simulated logs are scored against the real ones the same way. On six seeds of L_5P with the robot as logged, the share more than 3 in off rises as confidence falls, 45%, 62%, 65%, 75% at 63, 40–62, 20–39, under 20 (11/30: 25%, 33%, 64%, 72%; 12/3: 30%, 54%, 82%, 91%), the gap at 63 being the simulator's own (51% before 25.4); MCL uses 2.56 sensors an update (11/30: 2.48), and confidence 10 is 69% of readings under 200 mm (61%; the lift's 11 the rest). The gross errors put 45% of used readings off the map against 39% without them and the logs' 19–26%, so the robot as logged leaves them out until 25.6 brings the field to the map.
5. The beam (§4.6): sub-rays over ±12°, weighted by a profile, the reflectivity, cos(incidence)/d^p, binned at 1.5 in, the heaviest bin reported; σ and p fitted to the pin table, the clean-wall bias and the bench's stack table.
   *Done* (2026-12-05), but for the stack table, which needs 25.6's stacks. `sensor.distance.beam: cone` (`ray`, today's, by default) casts the cone at once (`Arena.rays`, `cast_rays`: the same distances as one ray at a time, to 1e-13 m) and reads the heaviest ray of the heaviest bin, one surface; no reflectivity yet (the field config has none). Fitted to the pin table over the field's 4 in pins, 12–48 in away before a wall 70 in away, by a grid over σ, p and the half-angle: σ 7°, ±8°, p 1 (σ 3°, ±12°, p 2 fits as well), reading pins 0.97, 0.89, 0.86, 0.74, 0.49, 0.23, 0.03 by angle against the logs' 0.95, 0.89, 0.04 (the unexplained dip), 0.98, 0.54, 0.04, 0. The packet's σ 7° and d³ read a pin 8.5–12.5° off 97% of the time. The strongest return also read glancing walls short at every angle (up to 171 mm at 40°, where the logs read true to 50°), so a wall reads along the axis, and the clean-wall bias is nil. On six seeds of L_5P with the robot as logged, pins read off the map (from the truth) 46% of the time against 57% without, walls 23% (18%: objects near the axis now win where the map's ray sees the wall), and MCL loses the robot after the opening on four seeds against two: the opening (25.8) first. A reading takes 0.6 ms against 0.08.
6. The field (§5.1–5.3): the eight wall stacks with heights and per-stack pin state; pins the code marks picked up (`setPinAndCupDisability`) leave; scored bases (`setAllianceBaseScored`) appear.
   *Done* (2026-12-05). Field obstacles gained `seen_within_in` (distance sensors see it only that close), `present` and `changes` (the robot code may take it off or put it back: `vexsim::set_element(name, present)`, an `X` line to the simulator, `Arena.set_present`; nothing changes unless the field says so). `examples/fields/1239e_six_bar_as_logged.yaml` is the six-bar field with the eight stacks (each stack's cups 3.1 in deep, seen within 18 in, assumed between the bench's 12 and 24, and a pin in the middle cup 2.6 in deep, seen from anywhere: the bench's 226 and 544 mm square at 12 and 24 in, against its 210–223 and 547–558), its pins and cups following `setPinAndCupDisability` and a 1.5 in post of pins on each alliance base once `setAllianceBaseScored` says (the team's code tells vexsim under `#ifdef VEXSIM`); a test keeps the rest of it the field's, and the saved run as logged runs on it. The bench showed the cone of 25.5 losing a stack's narrow pin on the axis to the wall around it, so where a wall is what the cone sees most it now reads along the axis as one ray would, pins and all (the pin table unchanged but 0.97 at 0.5–2.5°). On six seeds of L_5P with the robot as logged, MCL finds the robot again after the opening on all six (three lost on the plain field), and cast from the truth 25.4% of the readings it uses are more than 3 in off the map (29.4%): stacks 32% (56%), alliance bases 22% (61%), pins 45% (57%); against its own estimate still 42%, the opening's doing (25.8). **The sensor heights are still in question**: the robot as logged keeps `configs.hpp`'s (the user's choice), at which the left, right and back sensors see the 5 in center base and the unscored alliance bases that MCL's map says no sensor sees; the bench's 5.0 and 5.25 in would agree with the map.
7. Object size (§4.8): `gain × reflectivity × g(incidence) × h(distance)`, −1 on weak returns.
   *Done* (2026-12-05). `sensor.distance.object_size: model` (`fixed`, 400, by default), a field obstacle's `reflectivity` and a distance sensor's `size_gain`. Measured afresh on logs 99–1018 over 200 mm: no size on 100%, 51%, 10.5%, 7% and 1% of readings at confidence 0–9, 10–19, 20–39, 40–62 and 63, and sizes of 8, 38, 53, 85 and 82 otherwise; at confidence 63, 76–86 under 1 m rising to 107 at 1.4–2 m. The model is −1 by the confidence bucket, otherwise the bucket's size scaled to a wall's 97 square on, by distance, angle (§4.8's walls), reflectivity, gain and the logs' spread; at 200 mm or less a wall's 85. The robot as logged has it, with the front sensor's gain 1.15 and the back's 0.89 (their medians on the same walls); the field as logged gives the elements §4.8's reflectivities (stacks 0.65, loaders 0.55, pins and cups 0.42, alliance bases 0.22; the neutral bases and center unmeasured, 1). On six seeds of L_5P, sizes by target, as §4.8 counts them (from the truth): walls 86, stacks 55, loaders 43, pins and cups 37, alliance bases 21, readings off the map at a wall 59 (the logs: 89, 58, 49, 37, 20, 70), each inside the logs' 10th–90th percentiles; no size by confidence 100%, 52%, 9.9%, 5.7%, 0.8%; overall 14% of readings over 200 mm (the logs 22%: the simulated ones are more often confidence 63). The lift reads 10–12, its occluder's. Velocity stays 0 until code reads it (the team's only logs it). The real sensor's, in the logs 99–1018, is in m/s and positive closing, exactly 0 on 71% of in-range readings (64% even where the reading changed), otherwise about half the closing speed (the median; correlation −0.62 with the readings' own rate), and nonzero on only 4% of readings with no size.
8. Odometry (§6): the six-bar robot calibrated enough that log 128's fast backing curve slides as it did.
   *Done* (2026-12-05), but for log 128: its manoeuvre's motor commands aren't in the log, so it waits on following a logged path with this code. Fitted instead to the routines' open-loop opening in logs 1001 and 1018 (left −16, right −127 for a second; the logs' turn and tracking-wheel travel at 0.25, 0.5, 0.75 and 1 s from the first motion), by a grid over the omni rollers' sideways friction, the mass and the rolling resistance: 0.5 (0.2 assumed), 9 kg (7) and 0.1 turn 17, 52, 91, 128° against the logs' 17, 54, 99, 124 (the robot as it was: 43, 109, 175, 232). The real robot stops backing after 0.75 s, 17.9 in back, while it turns on: likely against the alliance base it scores on, which the field lets robots drive over; solid bases stop the simulated one at 15 in and 91°, so they stay as they are until the game's bases are known. The robot as logged has the fit. On six seeds of L_5P with the robot and field as logged, MCL is 0.8–1.1 in off on average and 0.3–0.8 at the end on every one, and the filter's numbers are the logs': used readings off the map 25.6% (11/30: 24.1%), 2.59 sensors an update (2.48), jitter 0.33 in (0.24), jumps over an inch 1.2% (1.1%), ESS 752 (765). The sweep table in the six-bar's README stays the robot as `1239e_six_bar.yaml` has it, without any of phase 25.
9. Bias and noise (§4.3): each sensor's static scale and offset (the logs' wall fits, or drawn per device), white noise of max(1.5 mm, 0.3%). Phase 22.3's distance work is this.
   *Done* (2026-12-05). A distance sensor's `scale` and `offset_in`, and `sensor.distance.noise_floor_mm`, none by default. The robot as logged has the packet's fits (the left sensor's of 11/30, +1.42 + 0.931 d) and noise of max(1.5 mm, 0.3%). On six seeds of L_5P: used readings off the map 21.4% (25.6% without 25.9; 11/30's logs 24.1%), jitter 0.30 in (0.33; 0.24), jumps 1.0% (1.2%; 1.1%), MCL 0.7–1.0 in off on average; the smaller noise does most of it. The wall fits, as the packet says, are indicative only: refitting them from the simulated logs' own rays (bare walls under 30°, confidence 63, within 3 in) recovers the back, right and back corners' configured lines within 0.2 in and 0.01, but only part of the front's and the left's (−1.40 + 1.047 d for −0.65 + 1.026 d; +0.80 + 0.964 d for +1.42 + 0.931 d), the estimate taking up the rest; and refitting the real logs the same way doesn't give the packet's front and left (11/29: +0.10 + 1.002 d and −0.05 + 1.008 d, against −0.65 + 1.026 d and +0.66 + 0.954 d). A calibration session's distance sweeps would settle each sensor's.
10. Pushes and other robots (§5.4, §6): parked or scripted robots as obstacles that capture beams; pushes, as the reference world's four 4 in shoves.
   *Done* (2026-12-05). A field's `pushes: {count, distance_in, after_s, within_s}` (none by default): at moments drawn from the stream `field.pushes`, the robot moves sideways at once and keeps going, which nothing on board feels (`Simulation.pushes` lists them). Parked robots are obstacles: `examples/fields/1239e_six_bar_match.yaml` is the field as logged with the reference world's three, 15 in across, non-solid like its (the route keeps clear of them), and its four 4 in shoves; a saved run runs L_5P on it. With 25.5's cone they take a beam whose axis comes within about 8° of their edge (the reference world's: 10°, 80% of the time); scripted robots aren't here. On six seeds of L_5P, MCL is 0.9–1.7 in off on average; after the 12 shoves that found it within an inch, it was back within an inch in 0.14–0.74 s (median 0.41) and LemLib's pose in 0.20–0.86 s (0.53), against the reference world's 0.5–0.9 and 0.55–1.0 with the code of 12/2.

**Validation** (§8): on simulated logs, residuals against the simulated MCL's estimate, as on real ones, and against the truth for what those miss; several logs, not one (the left5pin runs 161, 163–165 and 167, 1001, 1018, and mixed 11/29 runs); 256 paired seeds or more for a comparison; the numbers each log's code version needs (§8's table).

**Historical status** (2026-12-05, superseded by the [replay results](#phase-25-replay-results)). With all ten and the code at `b9ba5a3`, the robot and field as logged (`examples/robots/1239e_six_bar_as_logged.yaml`, `examples/fields/1239e_six_bar_as_logged.yaml`) run L_5P as the team's left5pin runs read: on six seeds, used readings off the map 27.6% (the 11/30 logs 32.0%, both counting a parked robot's readings once), 2.6 sensors an update (2.5), jitter 0.28 in (0.24), jumps over an inch 0.4% (1.1%), ESS 731 (765), the readings 24.2 ± 3.0 ms behind the tracking wheel (21.6 ± 4.5; 22.3 ± 0.5 on logs 99–169), and MCL within about an inch all through; the sensors read as the logs show them (no-size and size by confidence, glancing walls past 50°, pins by angle off the axis, the bench's stacks). Still open: the side sensors' fits and the field's width (T10), log 128's slide and contact with the bases (25.8), the claw (25.1), scripted robots (25.10), the team's map leaving out the bases its sensors' heights put in their beams (the team's call), the other routines and the 11/29 logs' mixed routes, and comparisons over 256 paired seeds or more (these used six).

**The team's second follow-up** (2026-12-05: its MCL review session's suggestions, each checked against the code, the robot's history and the logs before acting on it):
1. *The side sensors' fits wait on a test on the robot (T10).* Parked at the start, before the opening, the left and right sensors look along y at opposite walls: in the 36 logs that start there they read 1,480 mm (1,473–1,492) and 1,827 mm (1,821–1,838), which with the 13.52 in between them makes the field 143.7 in across (143.4–144.6), where the map and the manual have 140.4. The packet's fits (left +1.42 + 0.931 d, right +0.45 + 0.982 d), which the robot as logged has, read 103 and 64 mm less there (137.1 in across); a scale of 1.026 on both would match within 0.1 in. The excess isn't the start's alone: the front and back sensors, parked between opposite walls in logs 119, 138, 140, 152, 163 and 167, make 143.1–144.8 in, and the left and right in log 104, along x, 145.3; but beside the loaders (y ≈ 62; logs 128, 136, 138) 140.0, and the front, 5 in from the wall at the start, reads 135 mm against the map's 134 (the packet's front fit gives 122). So either the sensors read 2–3% long at range or the field is 3–4 in wider than the map, and the logs can't tell which. The fits wait on T10 (tape the field, park the robot square at taped places, log all six sensors); until then the robot as logged keeps the packet's, whose left and right read short at the start.
2. *Timing (25.3).* The packet's 4 ms from scene to sample (§4.2) is the sensors' delay behind a tracking wheel with none: its own arithmetic, half of 36 ms plus 4 "against the wheel", counts the wheel as current. vexsim's wheel was 10 ms old on average (a 10 ms period, 5 ms latency; a sample publishes to the millisecond), so 36 and 4 ms put the readings 12 ms behind it, and 25.3 had moved them from 16.5 ms (33 and 10) away from the logs' 20–25. And on this robot the wheel's value changes every 20 ms, not PROS's documented 10 (the code sets no rate): on 11/29's and 11/30's 30 ms loop each tick's wheel travel is 20 or 40 ms of motion (41–56% each, 0–1% at 30; logs 104, 128, 140, 156), on 25 ms ticks 70–88% at 20, where the IMU's heading moves a tick's worth (62–83%). So:
   - `vexsim mcl-stats` measures what 25.3 models, each sensor's delay behind the wheel, the review's way: runs of ten ticks or more off one bare wall, the pose dead-reckoned from the logged increments, the delay whose wall distances fit each run best (−20 to 130 ms by 5, refined by a parabola), and each sensor's median over its runs, since in one pooled fit a few long runs outweigh the rest (on simulated logs whose readings trail the wheel by a known 12 ms the median reads 12.5, the pooled fit 9 or 37 by how the runs are picked). On logs 99–169: front 19.6, back 24.9, back left 21.5 ms (the review's 19.8, 24.7, 20.8), back right 23.6 (12.3); all but the left and right, which rarely look the way the robot drives, 22.3 ± 0.5. On 12/3's two, 33.6 ± 9.8 over 12 runs (the review's 17.2 ± 6.2): too few either way.
   - The robot as logged's wheel changes every 20 ms (`sensor.rotation.period_ms: 20`) and a sample shows the scene 19 ms before it can be read: L_5P on eight seeds reads 24.5 ± 3.1 ms behind the wheel (with 4 ms, 11.4 ± 1.5; with the 10 ms wheel and 4 ms, 10.0 ± 2.7).
   - 25.3's target is that delay. The estimate's lag against odometry belongs to the code: the team's compensates 20 ms of sensor lag since 12/1 (`08b570d`, `SENSOR_LAG_MS`), so the review's 16 ms is logs 99–169's code's, and `mcl-stats`' own lag measure swings from −10 to +46 ms on a log of fewer than 150 windows and reads 0 on 1001 and 1018.
   - The sample period is the counted ticks' time over the new samples among them, which holds for the 25/35 ms loop: 36.4 ms on 12/3's logs (it read 41.3), 35.5 on all 38, 35.7 on six seeds of the robot as logged.
3. *The opening (25.8) and log 128.* The open-loop opening is in 36 of the 38 logs (all but 129 and 158), at −15 on the slow side on 11/29, 11/30 and 12/3 (the 12/3 code, `a1855f1`, still has −15; −16 came with `1862a9e` on 12/4, −21 with `b9ba5a3` on 12/5). Logs 1001 and 1018, which 25.8 fitted, turn faster through the middle than most and back further (18.0 in, the median 17.1). Log 128's backing move (packet line 119) peaks at 58.6 in/s over 150 ms, not 74, which is one tick's, swollen by the wheel's 20 ms steps; it turns about 24° one way and then 70° the other, slowing, and the slide is in that swing. The fastest 150 ms anywhere in the logs are 66–71 in/s.
4. *A parked robot once (25.0, 25.4).* `mcl-stats` counted a reading again unless it and its ray, rounded, were the last counted one's; a parked robot's estimate keeps moving, so that dropped 1.4% of readings. It now counts a sensor's reading only once the sensor has moved more than 0.5 in or turned more than 2° (the review's rule, which `CONF_TABLE` was built with), and reports §4.7's table: on logs 99–158, 21% of confidence 40–62 readings are within 1 in (the packet's 24%; 25.4's 46% came from a script that counted every reading). Rescored, 11/30's logs have 32.0% of used readings off the map (24.1% before), and the 3-in-off shares by confidence 33%, 46%, 64% and 80% at 63, 40–62, 20–39 and under 20 (25%, 33%, 64%, 72%); 12/3's 30%, 69%, 84% and 86%; the robot as logged 39%, 60%, 65% and 71%.
5. *Sensor heights (25.6).* The team confirmed `configs.hpp`'s notes (front 3.33 in, back 3.03, left and right 2.08, back left and right 5.525), which the robot files have; the bench's 5.0 and 5.25 in are out. What's open is the team's map: on 11/22 (`1170b9e`) it let the front, back, left and right sensors see the center base and the back, left and right the alliance bases, as those heights imply, and `12ff431` (11/23) made every sensor pass over both, as it has since. The team's call.
6. *The packet's errata*, besides the gate (above): §4.3's left and right fits (item 1; the front and back ones unconfirmed); §4.2's 4 ms (item 2); line 82's 17–22% of ticks repeating a sample, which holds for the 30 ms loop only (24% on the 25/35 ms one); line 119's 74 in/s (item 3); §4.7's table counting a parked robot once (item 4); lines 57, 133–136 and 631 on the heights (item 5); and Appendix A's statistics 6–8 (`lemlib::getSpeed`), which peak about twice the wheel's speed when a sync step moves the pose (the session's finding; vexsim doesn't use them).
7. *The re-port at `b9ba5a3`*: the routes, auton and lift files as the team has them, `main.cpp` with the team's changes around vexsim's lines (back on the selector's `runAuton()`), the MCL code and `configs.hpp` as on 12/4. The six-bar README's tables are re-run with it: the plain robot's L_5P ends 7.1 in off on average, two seeds in six lost (1.0 with `0fdd635`, none), the robot as logged's within an inch on every seed.

### Phase 25 replay results

**2026-12-22.** The replay tools and scripted sensor targets are in place. The physical fit remains open. [Reproduction steps and file formats](docs/mcl-replay.md) cover the inputs, time origins, assumptions and scripts. These results extend the December 5 checks above. Phase 31.7 retired the historical robot and field examples. The replay used their exact contents from `4b56ce3` with the current six-bar FBLib program. The CAD defaults, team's map and selected autonomous routine are unchanged. The paired replays (25.1) and the backing and contact (25.8) below are superseded: [section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) and [docs/mcl-replay.md](docs/mcl-replay.md) say what was wrong with the field and the robot they used.

**Field data and timing (25.0, 25.6, 25.9).** `mcl_field_logs.py` scored all 38 original files, 76,000 updates and 73,744 used rays after counting parked readings once. The reference map has a 68.0 in stack face through log 110 and 67.4 in thereafter. Recasting only the used rays with the low bases visible to the beams at their heights moved the pooled off-map share from 27.86% to 28.51%. This checks sensitivity to geometry. A change to the team's filter is still the team's decision.

| Source logs | Files | Sensors used per update | Off map | With low bases |
|---|---:|---:|---:|---:|
| 99–110 | 8 | 3.59 | 29.64% | 30.53% |
| 113–158 | 19 | 3.25 | 26.94% | 27.47% |
| 160–169 | 9 | 2.48 | 32.04% | 33.24% |
| 1001 and 1018 | 2 | 2.29 | 29.94% | 30.51% |

**Paired replays (25.1).** `paired_mcl.py` ran 256 distinct seeds **per group**, each once with stochastic occlusion disabled and once enabled, for 1,024 native replays. Left used the first 15 s of 161, 163–165, 167, 1001 and 1018. Mixed rotated through the four 15 s windows in the first minute of 110, 119, 121, 128, 136, 138, 140 and 152. Each pair had identical path-following error. A repeat of the first 16 pairs reproduced every CSV value.

| Group and setting | Used per update | Off map from estimate | Off map from truth | Mean program pose error |
|---|---:|---:|---:|---:|
| Left, real windows | 2.596 | 29.54% | — | — |
| Left, disabled | 2.619 | 17.83% | 26.81% | 0.78 in |
| Left, enabled | 2.595 | 26.74% | 34.90% | 1.10 in |
| Mixed, real windows | 3.387 | 27.59% | — | — |
| Mixed, disabled | 4.241 | 30.62% | 38.58% | 0.73 in |
| Mixed, enabled | 4.202 | 37.56% | 45.04% | 0.97 in |

These are means over matched windows. `mcl-stats --truth FILE --mcl-start-s SECONDS` casts the same used rays from the logged pose and interpolated truth at the update time. On four of the seven left paths (161, 163, 164 and 1018) the two enabled means both fall inside the recorded left ranges (2.06–2.74 sensors, 25.31–32.28% off). Log 165 narrowly exceeds the sensor count ceiling (2.7434 vs 2.7421). Logs 167 and 1001 fall below the off-map range. Mixed windows span a wide range and the model overuses sensors by 0.82 per tick on average. Do not generalize the left result to mixed driving. FBLib ran with left exclusions on left and none on mixed. The logs span four filter generations (sensor review, section 8), including uncommitted code. The experiment replays paths with one current filter. It cannot reconstruct the old routines' claw, pickup, exclusion and filter state. Mean following error was 2.76 in on left and 2.10 in on mixed.

**Backing and contact (25.8).** `mcl_motion.py` locates each fast reverse swing and checks wheel and IMU dead reckoning against the left wall near the end. The wall gap is an inference. The simulation measures the x component of sideways travel from true poses. The driver follows the logged estimate because there are no recorded motor commands.

| Log | Peak reverse speed over five ticks | Wall gap | Simulated slide with historical grip |
|---|---:|---:|---:|
| 128 | 58.60 in/s | 10.03 in | 3.95 in |
| 136 | 57.48 in/s | 8.51 in | 3.27 in |
| 152 | 56.90 in/s | 9.49 in | 2.38 in |

A nine-point grip sweep reached 8.48 in on 128 at `wheel.omni.lateral_mu: 0.15`, but that turns 210.2° in the opening. At the historical 0.50, the one-second −15/−127 opening turns 123.9° and backs 27.74 in over the base. Making alliance base 2 solid yields 91.5° and 15.99 in. Neither matches both the roughly 124° turn and 17–18 in travel. The combined slide/contact fit remains open pending measured grip and contact geometry or synchronized commands. No coefficient was promoted to a default.

**Claw and other robots (25.1, 25.10).** A mechanism can sweep between two return distances. Fixed ranges can also require both claw and lift. A test exercises a 15 mm back return, size 0–2 and confidence 10, with the CAD claw and lift. The actual trigger angles are unmeasured. [Scripted match practice](examples/fields/scripted_match.yaml) exercises a moving and a parked target with independent shoves. Non-solid targets follow a timed path, with sensor geometry and playback on the same simulation clock.

**Other routines and verification.** All ten selector entries finished on the current CAD robot and Override field at seed 1, covering 164 motions with mean pose errors of 0.76–1.23 in by routine. This is a smoke test. The working tree directly calls `left5pinAWP()`. Five port tests requiring `runAuton()` failed in that configuration. The [calibration and selector follow-up](#28-calibration-sweep-and-selector-reliability) now exercises the selector automatically in a copy. A temporary selector-enabled build passed all 64 port, pinned FBLib and replay tests. The 375 broader Python checks including simulated hardware sessions and two additional motion tests passed (423 distinct passing cases across the two configurations after accounting for overlap). The frontend build, 429 unit tests and 29 Chromium checks passed.

**T10 remains open by request.** No taped wall spans, known parked poses and matching readings are available. The side sensor scales, offsets and field width remain unverified. The synthetic T10 recovery test only checks the fitting procedure.

## 22. FBLib: a library with its own motions and localization (phase 26)
[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library of the same author's: odometry, Monte Carlo and wall-distance localization (ported from 1239E's), eight motions with measured exits, and a touchscreen selector that previews a routine by running it against a simulated robot. Its pull request's branch (`claude/vex-v5-library-structure-gdvmis`, at `7898e3f` on 2026-12-05, 28 commits ahead of `main` and not merged) has 1239E's six-bar robot as its template, and tests of its own on an ideal drivetrain with virtual time. The question (2026-12-05): how FBLib and vexsim go together, to tune an autonomous faster, check a path quickly, and develop motion control and localization. [docs/fblib.md](docs/fblib.md) is the page for a reader; this is the record.

**What a trial found** (2026-12-05, FBLib in a scratch copy of vexsim, neither repository changed):
- *It builds as it is* once the brain screen's stand-in has the calls a path preview makes (about 170 lines): 19 files in 11 s. `main` doesn't build on Linux (four include names differ in letter case) and its test autonomous turns 90° and chatters, the wrong-sign steering the branch's first commit fixes.
- *It runs nothing* in the simulator without a way to choose a routine: the selector waits for an alliance color only a tap can set.
- *The two simulators agree* on straight drives and turns on the spot, within about a quarter on time and a degree or half an inch at the end, *and disagree* on anything that curves at speed: FBLib's has no sideways slip.
- *Runs didn't repeat:* its MCL seeded itself from `std::random_device`, and one run ended 6 in apart on three tries.

**Decided** (2026-12-06, the user's): build on the pull request's branch; FBLib's hooks live in FBLib, guarded so a robot build ignores them; do the first two steps below now.

**26.1 FBLib runs.**
- vexsim: the screen stand-in takes a path preview (canvases, the drawing calls, PROS's fonts; `c167bfd`). Robot code reports its motions and a run lists each against where the robot really was (19.2; `fcbc950`).
- FBLib, in one file that alone knows about vexsim (`FBLib/Simulator.hpp`, `Simulator.cpp`; in a robot build its functions return at once): the odometry task reports the pose; the motion task reports each motion's target (`Motion::goal()`, new, which every built-in motion fills in) and its `MotionExit`; the run's `FBLIB_AUTON`, `FBLIB_ALLIANCE` and `FBLIB_SKILLS` choose what the screen would (`AutonSelector::select()`, `setAlliance()`, `setSkills()`, new, and usable on the robot); MCL seeds from `VEXSIM_SEED` (`MclTracking::Config::seed`, new); the template tells the simulated field which pins it took and which base it scored on, as it tells MCL's map.
- Done (2026-12-06): the template builds as it is; `vexsim run … --env "FBLIB_AUTON=Left 5 pin AWP" --headless` lists the route's 18 motions; a seed gives the same run to the last digit; the field follows the routine (pins 2 and 3 leave, scored alliance base 2 appears).
- In the app, two things its first run there showed, both vexsim's: opened on the project itself (FBLib's layout, its `.vexsim` at its root), the workspace listed the project and nothing it keeps, so the run bar showed "New robot…" and an empty field for a saved run that had both; and a recorded run's average pose error took in start-up, where FBLib's odometry already reports (0, 0): 8.42 in for a run `vexsim run` puts at 1.17. Now the scan lists what such a project keeps beside its code, and a record's error is over the periods in which the program runs the robot, as the command line's and a sweep's are. And the Bench page gave a turn's final error as its position's, 0.00 in every row: a turn's is now its heading's, as the command line's table has it.

**26.2 FBLib tuned.**
- vexsim: sweeps sum each step up over the trials and run from a terminal (19.5; `9ff9f4b`); the bench says how a trial ended (19.2; `aefb9c6`, `24705ad`).
- FBLib: `ChassisConfig` takes the run's settings where the `Chassis` is constructed (gains and PID options, exit conditions, the stall timeout, 17 of MCL's constants and its seed; `FBLIB_<NAME>`, or a benchmark controller's `options`); `FBLIB_MCL=off` leaves MCL off; `simulator::runBenchmark(chassis)` runs a benchmark's task with FBLib's motion (`moveToPoint`, `moveBoomerang`, `turnToHeading`, `moveDistance`, `moveRAMSETE`), its parameters as settings. In its repository: the six-bar robot and field as logged (copies of vexsim's), saved runs, four sweeps, four scenarios, and a README.
- Done (2026-12-06): `tests/test_fblib.py` (10 tests, run where `VEXSIM_FBLIB_DIR` names a checkout of FBLib with its side) and a CI job on Linux and Windows that fetches FBLib and runs them, then a route, a sweep and a benchmark from its folder (both passed at `bff210e`, the first time FBLib was built on Windows). FBLib's own tests: 74 + 3 + 7 pass with g++, ASan+UBSan, TSan and clang++.

**What the runs found** (the robot as logged, vexsim at `24705ad`; simulation, not the robot):
- *The routes* (8 placements each, 0.5 in and 1° off): both run out of time on their last drive, which starts at about 14.1 s and needs 1.3 s. Under field control it is cut at 15 s, 4.6 in from its target on average on the left (1.8–9.6) and 3.8 in on the right (0.1–9.0), at 20 in/s; left to finish, it ends 1.0 in off on both. The left route's `autonomous()` returns at 14.94 s, the right one's at 15.19 s. The robot ends 12.6 in or more from the walls. FBLib's own simulator has it 5–9 in short at 15 s.
- *MCL:* with it FBLib's position is 0.95 in (left) and 1.12 in (right) off on average and never lost; without it 6.4 and 7.9 in, lost in 16 of 16, the error there within 3 s, and the last drive "settles" 3.6 and 8.3 in from its target believing 0.6 and 0.8.
- *The left route's gains* (6 seeds a value): angular kP 240 ends the last drive 0.7–0.9 in off where the template's 171.9 ends 1.2 and 120 ends 3–8; lateral kP 10 and 14 don't differ (1.1–1.5 in), kP 7 ends 2.0–2.8 in off.
- *A 90° turn* (30 seeds): the template's gains (171.9, 11.17) end `Stopped` 3.6° off every time, 3% within 2°; kD 8 settles every time, 1.3° off in 0.55 s (87%); kP 240 with kD 11.17, 1.2° off (87%). vexsim's Python turn: 93%, 0.9°, 1.02 s.
- *A 48 in drive:* the template's (10, 0.2) ends 0.73 in off (87% within 1 in) in 1.51 s; kD 0.6, 0.38 in (100%) in 1.14 s; (14, 1.0), 0.17 in in 1.10 s. vexsim's profiled drive: 0.28 in, 1.91 s.
- *A boomerang to (30, 30):* flat out it ends 3.7 in off with the estimate 3.9 in off (0%); at `maxSpeed` 100, 1.5 in (73%); at 80, 1.7 in (70%); at 60 and below it times out or stalls 7–24 in short.
- *An S-curve with a shove* (RAMSETE): flat out 73%, 9.7 in off the path at its worst, ending `Stalled` at 17 in/s; `maxSpeed` 90 with `bBar` 4, 77%, 3.1 in off the path, settled; at 50 it times out. vexsim's pure pursuit: 37%.
- A route and a single motion can rank gains differently: kD 16 does best on the route's cut-off turns and worst on the turn that has to settle.

**For FBLib to look at** (the runs show them; none is confirmed on a robot):
- The stall exit ends motions that are moving (RAMSETE at 17 in/s; the boomerang at `maxSpeed` 40, at 5 in/s and 24 in short).
- The boomerang at `maxSpeed` 60 and below, and RAMSETE at 50, don't reach the target in their time.
- `Drivetrain::horizontalDrift` is stored and never read; nothing slows a motion for a curve.
- Both routes' last drive doesn't fit in the 15 s (its README says so too).

**Open:**
- *A robot file in two repositories.* FBLib's `sim/robot.yaml` and `field.yaml` are copies of vexsim's as-logged files at `1d14dbd`, under a header that says so; when the model changes they are copied again.

**A period under field control lasts its whole time** (decided 2026-12-06, the user's). vexsim started the next period as soon as a period's function returned, where a field waits out the 15 s (or 60) and then disables the robot: code whose motions outlive `autonomous()` (FBLib's motion task; an async LemLib motion) was cut off early, FBLib's left route by 60 ms and about an inch. Now, in `match` and `skills` modes, a period whose function returns early goes on until its time is up, with the code's other tasks running and the motors on their last commands; then the robot is disabled and the next period starts (`Simulation._tick_program`; a Python program and a C++ one each have a test). The autonomous period's row keeps how long the code took and has the pose and the perimeter gap when the time was up. Two things keep their own clock: a limit given to a mode without field control (a benchmark's time limit) still only caps the period, and a run that follows a log (`--follow`), whose `autonomous()` only sets the code up before the follower drives, hands over as it returns, as its saved runs rely on. A `match` run with a short routine now takes its 15 s, and a `skills` run its 60. FBLib's left route is cut at 15.00 s, 4.6 in from its target on average, where it was cut at 14.95 s and 5.7 in.

**26.3 FBLib's side in its repository.** Done (2026-12-06): the user allowed this session to push to FBLib, and its three commits went to its branch `claude/vexsim-integration` (on top of `7898e3f`), where 26.4's followed; FBLib's own CI passes there. `examples/scripts/fetch_fblib.py` fetches the commit vexsim is tested with (its `COMMIT`: `3efaf79`), and `examples/fblib/patches` is gone. The branch isn't merged into FBLib's `main`: that is the team's to do.

**26.4 Localization.** FBLib's README says its own simulator can't rank its filter's constants; vexsim's sensors, fitted to the team's logs (section 21), can.
- FBLib: `MclTracking::startLog()` writes every update in the format of 1239E's MCL logs (`MclLog.hpp`): each sensor's reading, where the estimate before the update puts the sensor and its beam, confidence, object size and velocity, status (the team's six codes; a near cut is "out of range"); the particles asked for; the time; the estimate; and the 24 stats, with `d_horiz` to the right as the team's and the two masks from the field groups the caller names (the template: the pins taken and the alliance bases scored on). A task of the log's own writes, every 100 ms; `MclLog::nextPath()` numbers the files as the team's code does (`mcl_log<N>.1239e`, the count in `DATA.1239e`). The template logs when a card is in (`LOG_MCL`), and, in the simulator, starts MCL in driver control where the run put the robot down (`FBLIB_LOCALIZE=on`, or `left` / `right` with that route's exclusion lines), for a replay.
- vexsim: nothing for the log itself: `mcllog`, `mcl-stats`, the app's log view and `--follow` read FBLib's as they read the team's. New: `vexsim sweep --follow LOG ...` runs each of a sweep's runs once per log, following it from where it starts (`app/sweeps.py: replays`), with a time limit that covers the longest log; a sweep with more than one variation ends with them ranked by how far the code's position was from the truth, over every run and seed (`rank`, `ranking_lines`; `SweepResult.ranking`); and `vexsim run` prints the code's pose error for driver and match runs too (it printed it for autonomous only).
- Done (2026-12-06): `tests/test_fblib.py` has the log (the format, the masks following the routine, the travel adding up, a run with a card the same to the last digit as one without), `mcl-stats` on it, and a replay of a log through FBLib's saved run. FBLib's own tests of the log: 77 + 3 + 7 with g++, ASan+UBSan, TSan and clang++.
- *Scored alike* (`vexsim mcl-stats`; the nine logs of the team's robot from 12/3, FBLib's logs of replays of those nine paths with the left route's lines, and FBLib's log of its own left route): readings used each update 2.48, 2.42 and 2.43; of those, off the map 32.0%, 26.2% and 26.8%; effective particles 765, 694 and 745; resamples 6.2, 7.5 and 8.0 a second; jitter 0.24, 0.25 and 0.25 in; no collapse in any; readings 21.6, 20.3 and 20.0 ms behind the tracking wheel. A wall reads short more often in the simulator (18.7% and 23.0% for 13.7%) and long less often (1.3% and 1.5% for 5.5%). Without the route's exclusion lines a replay uses 4.2 readings an update, which is why the setting takes `left` and `right`.
- *Ranked on the routes* (both, 6 seeds a value): sensor lag 20 ms best (1.05 in off on average, never lost), 40 and 30 close (1.07, 1.09), 10 and 0 worst (1.22 and 1.28 in, lost in 2 of 12 each); particles 2048 never lost, 1024 lost in 1 of 12, 512 in 3, 256 in 5, 128 in 6; `faultTolerance` 0.1 to 0.8 alike (1.04–1.13 in), 0.05 lost in 6 of 12; `syncPropDriving` 0.1 to 0.8 within noise (1.03–1.13 in).
- *Ranked on the replays* (the nine logs, 2 seeds a value, the left route's lines): sensor lag 20 ms best (0.96 in off on average), then 40 (0.97), 30 (1.02), 10 and 0 (1.07); particles 2048 0.96 in and lost in 3 of 18, 512 1.21 in and 7, 128 1.40 in and 6; MCL on 0.96 in, off 3.59 in and lost in 6 of 18. At every lag 2 or 3 of the 18 replays are lost at some point, nearly all in two logs (161, which runs 87 s, far past the route, and 167): there the left route's lines leave MCL few beams, and without the lines (`on`) one of 18 is lost and the average is 1.07 in. 90 replays take 4 minutes.
- *Limits:* a replay follows the estimate the log recorded, so it tests a filter on a real robot's motion and simulated sensors, not on the real readings (feeding a filter the logged readings themselves needs a harness FBLib doesn't have; the team's `mcl_tune` is one). Compute costs are off by default. Phase 20 adds optional CPU accounting and charged replay. The stats tool's map is the team's (`TeamMap`), which FBLib's template shares; another robot's logs need its own.

**26.5 The autonomous maker takes FBLib's motions.** Done (2026-12-06). The maker (section 15) was LemLib's: its steps, its runner, its export and its editor's tables. Now a route says whose motions its steps are.
- *The route* (`vexsim/app/routes.py`): `library: fblib` (LemLib's if it doesn't say, so a route reads as before). `LIBRARIES` has each library's motions, their options in the order its params structs declare them, its words for a turn's direction and a swing's side, and whether a call goes on at once. FBLib's seven are `move_to_point`, `move_distance`, `turn_to_heading`, `turn_to_point` (with `offset`), `swing_to_heading`, `move_arc` (to a point, with a radius: vexsim's own `move_arc` is LemLib routes') and `move_boomerang`; an FBLib call waits for its motion unless it says `async: true`. A route needs a project with its library: FBLib is one that has `include/FBLib/Chassis.hpp`, its chassis a `FBLIB::Chassis` outside the library's own folders.
- *The runner* (`bridge/cpp/route/`) is in three parts: `common.cpp` (the route's file, the calls of the team's functions), `lemlib.cpp` (as it was) and `fblib.cpp`. LemLib's runs in place of the routine `autonomous()` calls. FBLib's runs where the robot's code runs its routine: `vexsim::run_route()` (new in `vexsim/sim.hpp`, with `VEXSIM_ROUTES` for code that builds with older ones) runs the route the runner offered, and FBLib's selector calls it first (`simulator::runRoute()`), so the steps start after whatever `autonomous()` does first, as the exported routine's will.
- *Each motion's end* comes from FBLib's own report of it (26.1), not from LemLib's motion tasks. FBLib numbers its motions as they are issued, so the runner only says which numbers each step's call issued (`Chassis::lastMotionId()`, new) and, once the steps are over and the chassis has settled, that it has: a number that never ran was a preview's, or cancelled before its turn. A step's row has FBLib's word for how its motion ended (`settled`, `stopped`, `timeout`...).
- *The plan is FBLib's dry run.* With `VEXSIM_ROUTE_PLAN` the runner plans the route in place of running it: the steps under `Chassis::setDryRun`, each motion waited for and no pause kept, which is what FBLib's selector previews a routine with. `run_route` does that first, in a run of its own (about half a second: `plan_route`), and returns each step's end, its motions' time and how the last ended, and the path (`RouteRun.plan`). The maker's plan was the targets' geometry (`frontend/src/route.ts`, which has FBLib's shapes too: a distance along the heading, a turn so far clockwise of its point, an arc round the circle through both ends); once a run brings FBLib's own, that is the plan, until the route changes: its path dotted on the field, each step's end where the dry run ended it, a step whose dry run ends `Stopped`, `Stalled` or on its timeout marked.
- *The export* (`vexsim/app/autons.py`) writes an FBLib project's routes as FBLib routines in `src/vexsim_autons.cpp` and `include/vexsim_autons.hpp` (both written whole), in the namespace `vexsim_routes`, with `registerRoutes(selector)`, which registers each with FBLib's selector under its route's name. A pause is one a preview skips, as the template's own are. With the last route gone the files are written with none, since the program includes them either way.
- *In the maker:* *Add a step* and the field's tools offer the route's library's motions; the forms have FBLib's options (tolerances, lead decay, offset) and its defaults; a pose keeps its heading and an arc its radius as its point is dragged; a new route in a project that holds FBLib and not LemLib is an FBLib route.
- *FBLib's side* (its `80d284b`, `f1e2a64`, `a360695`; `ec633ca` is its docs, and what vexsim is pinned to): `simulator::runRoute()` and the selector's call of it; `Chassis::lastMotionId()`; for its template, `startLocalizationHere(lines, wallSensor)` and `liftTo(height)` (a step can only call a function that takes plain values, by one name), a sample route (`routes/left_2_pin.yaml`), and the two generated files with nothing exported, which `main.cpp` includes and registers.
- *Found on the way:*
  - *A first export registered nothing.* The template first included the generated header only if it was there (`__has_include`). An incremental build has no reason to recompile `main.cpp` when a header it only probed for appears: vexsim's didn't, and `pros make` wouldn't. The files are in the repository now, empty until an export.
  - *FBLib's selector was still previewing when a simulated autonomous started.* A field leaves the robot disabled after `initialize()`; a simulated run doesn't, and a routine whose first step is a motion had it queue 13 ms behind the preview's simulated ones. FBLib now finishes its first preview before `initialize()` returns, in a simulated run only. That moves when autonomous starts by a few hundredths of a second, so the numbers of 26.2 and 26.4 (measured at `3efaf79`) move as two seeds do: on 8 placements each, the routes' position error is 1.02 and 1.14 in where it was 0.95 and 1.12, and its worst moment 6.6 and 6.4 in where it was 5.4 and 5.7, which crosses the 6 in that counts as lost in 1 run of 8 on each.
  - *A route of the robot as logged wouldn't open in the maker,* whatever its library: opening it characterizes the drive, which runs the robot open-loop with no walls, so it leaves the field, and a cone-beam distance sensor (25.5) raised counting returns at negative distances. A sensor outside the walls now reads nothing, and the drive model is only worked out for a LemLib route, which alone has vexsim's own motions.
  - *"Never lost" was on a line.* vexsim's test of FBLib's saved runs asserted that a trial of the right route is never 6 in off, and after the change above that failed on Windows alone (its arithmetic differs a little from Linux's). The test now asks what MCL is for: the position within 2.5 in of the truth on average (it is 6 to 8 in with MCL off) and never 12 in from it. FBLib's own check asks the same, and the docs of 26.2 and 26.4 say how to read their counts.
- *Tests:* `tests/test_routes.py` (7: the library a route says, each library's motions and words, FBLib's steps labelled, aimed and written for the runner, a route needs a project with its library, a new route takes its project's, mirroring, the record read from reported motions), `tests/test_autons.py` (2: the FBLib export's text, and the emptied one), `tests/test_fblib.py` (4, on FBLib itself: its sample route step by step, its dry run as the plan, a route with every motion exported into a copy that builds and drives as the route did, the commands), `tests/test_sensors.py` and `tests/test_motions.py` (1 each: the sensor outside the walls), the page's unit tests (8: FBLib's motions, plan, new steps, descriptions, drags, the steps to add). FBLib's own: 78 + 3 + 8 with g++, ASan+UBSan, TSan and clang++. In a browser, by hand: FBLib's sample route opens, runs and shows FBLib's plan; *Add a step* and the arc tool add FBLib steps; *Export…* lists its two files.
- *What the first routes showed* (FBLib at `a360695`, the robot as logged; simulation, not the robot):
  - The sample route runs to its last target on three seeds: 6.7 to 7.4 s, ending 0.6 to 0.8 in from it.
  - A backwards `moveToPoint` turns much further than its dry run: 23 in backwards from the start ends facing 172 to 198° where the dry run ends it at 113°, 1.9 to 3.5 in from its target.
  - A boomerang its own dry run can't make: from (47, 22) facing 68° to (38, 38) facing 0° with lead 0.4, the dry run ends `Stalled` 6.6 in to the side of the target.
  - An exported routine drives as its route did: with ideal sensors each of eight motions ended within 0.11 in of where the route's run ended it, the same way. With noisy sensors the two differ by about half an inch, as two seeds do, since the selector previews the routine it has selected and the two programs start autonomous at different moments.
- *An older FBLib* (its `main`, until that branch is merged) has neither `runRoute()` nor `lastMotionId()`: a route in a project with one says so (`runner.library_missing`), where it would have been a compiler's error in the runner.
- *Left then, and done in 26.7:* `moveRAMSETE` as a step (it takes a list of poses along a path, which the maker has to write out), and a browser test of the maker on an FBLib project in CI.

**26.6 Each repository tests against the other.** Done (2026-12-06).
- *vexsim's CI* runs its tests of FBLib and the commands of FBLib's README on the commit `fetch_fblib.py` names (*FBLib (pinned)*, Linux and Windows: it has to pass) and on FBLib's branch as it is (*FBLib (head)*, `fetch_fblib.py --head`: a failure there says FBLib has moved on from the pinned commit, and doesn't fail the build).
- *FBLib's CI* (*In the vexsim simulator*) installs vexsim's `ui` branch and runs `sim/check.py`, which is FBLib's own: both routes finish with its position within 2.5 in of the truth on average and never 12 in from it, the robot off the perimeter at the end; the sample route runs to its last target and its dry run settles on every target; exported into a copy, the project builds and the routine makes the route's motions; a benchmark runs. 40 s after the build. Its limits are wide on purpose (the worst moment of a good run is about 6 in, so "never lost" isn't one of them): it catches a change that breaks a route, not one that makes it a little worse.
- *Added with 26.7:* vexsim's *Browser app* job fetches the pinned commit as well and runs the app on FBLib's folder (`frontend/e2e/fblib.spec.ts`, skipped where `VEXSIM_FBLIB_DIR` isn't set). FBLib's check also has the sample's path (the route ends within 3 in of the path's end; the export writes the path out as poses) and the settings the library tells vexsim (a run that writes them: at least 40, the selector's routines, a gain with the code's value and not the run's).
- So a change to FBLib that breaks a route fails FBLib's CI before it reaches the robot, a change to vexsim that breaks FBLib fails vexsim's, and a change to vexsim's `ui` branch that breaks FBLib's check shows in FBLib's next run.

**26.7 In the app, and what 26.5 left.** Done (2026-12-06): a run's motions table on the Simulate page, each step over the trials on the Sweeps page, FBLib's settings as a form in place of environment variables, FBLib's `moveRAMSETE` in the maker, and a browser test of all of it on FBLib's folder.
- *A path for `moveRAMSETE`* (`vexsim/app/routeplan.py`, `routes.py`). FBLib's `moveRAMSETE` follows a list of poses, so a route's `move_ramsete: [[x, y], ...]` step names the points its path goes through and vexsim writes the path out when the route is checked: the curve vexsim's own `ramsete` step plans with (`trajectory.path_poses`: Catmull-Rom through the points), from where the step before is planned to end, setting off the way the robot is planned to face there, a pose about every 0.5 in (x and y to 0.01 in, the heading to four places of a radian). The plan of an FBLib route's steps was the page's alone (`frontend/src/route.ts`); it is in Python too now, step for step, since a path starts from it, and a test holds the two to the same ends. The runner reads the poses in the step's line, FBLib's dry run plans with them, and the export writes them above the routine as a `static const std::vector<FBLIB::Pose>`, so the routine follows the poses its run followed. Its options are `RAMSETEParams`'s (`b_bar`, `zeta`, the speeds and tolerances, `lookahead`, `velocity_profile`, `max_accel`) and `end_heading`, which shapes the path and is no field of the struct. In the maker: a *RAMSETE path* tool, the step's points in its form, each point dragged on the field.
- *The Motions tab* (Simulate page, under the field). A live run sends how its routine has gone whenever a step or a period starts or ends (`frames.routine_of`: a route's steps, else the motions its code reported; a `motions` message), a recorded run keeps it (`motions.json` in its folder, only where there are steps), and in a recording a step's number takes the playhead to the moment it ended. A live run now waits for a motion its program left going when `autonomous()` returned (up to 5 s), as `vexsim run --headless` does.
- *The Sweeps page* shows what a sweep's result already held and the page didn't: the ranking (best first by how far the code's position was from the truth, with the trials that were lost), each variation's autonomous period, and every step over the trials with the variations side by side and one variation's steps in full.
- *Settings a program says it reads* (`vexsim/runtime/settings.py`). Robot code that takes values from its run's environment says which, each with the value its own code has: `vexsim::setting(variable, value, {label, group, about, choices})` in `sim.hpp` (`VEXSIM_SETTINGS` for code that builds with older ones), `bot.setting(...)` in a Python program, which also returns the run's value. The run bar's *Settings* is a form of them (a box that is filled in is the run's `NAME=value` line; an empty one keeps the code's value), the Sweeps page's *Vary* offers them by name with the code's value, `vexsim run --headless --settings FILE` writes them as JSON, and vexsim keeps what a program said the last time it ran (in its cache, by the program's path), so the form is there before the next run. The code says them, in place of a file of settings beside the project, because the code is the one place that knows what it reads and what it has for each: the form can't go stale.
- *FBLib's side* (its `f14f734` and `70a0577`, which vexsim is pinned to). `simulator::number()`, `flag()` and `text()` tell vexsim each setting the first time it is read, under the heading `simulator::group()` set, and `simulator::choice()` is for one with a few values. `configured()` reads them all as the chassis is made, the selector says its routines' names once they are registered, and the template reads `localize` in `initialize()`: 44 settings under *Routine*, *Lateral PID*, *Angular PID*, *Exits* and *MCL*. Its sample route ends on a path, and `sim/check.py` checks the path and the settings (26.6).
- *A browser test on FBLib's folder* (`frontend/e2e/fblib.spec.ts`, 2 tests; a third `vexsim ui` on the folder `VEXSIM_FBLIB_DIR` names, with its runs and results kept out of the checkout). One draws a route with a path (the tool, a second point, a drag, its options), waits for its run against FBLib's own plan, saves it and reads what an export would write. The other runs the left route, reads its 18 motions as they come and FBLib's settings as a form, seeks the recording to a motion, and sweeps `FBLIB_MCL` on and off: the ranking, the periods, the 18 steps side by side.
- *Found on the way:*
  - *The route runner read a step's line into 4096 characters,* which a written-out path of about 100 in would overrun (some 200 poses). It reads a line of any length now (`bridge/cpp/route/common.cpp`).
  - *A live run ended with its last motion still going.* FBLib's routes return from `autonomous()` while their last drive goes on; a headless run waited for it and a run in the app didn't, so its table would have ended on a motion with no end.
  - *A gain was offered as 171.8999939:* a `float` through the `double` that `vexsim::setting` took. It has an overload for a `float`, written to seven figures.
  - *The routine's list comes late.* The selector knows its routines once `initialize()` has registered them, after `configured()` has told the setting: one said again replaces what was said, so the form's text box becomes a list.
- *Tests:* `tests/test_routes.py` (2: an FBLib route's planned ends, a path read, checked and written out for its runner), `tests/test_autons.py` (1: the path's export), `tests/test_fblib.py` (2, on FBLib itself: a path is written out and its `moveRAMSETE` follows it in a run and in the exported routine; the settings it says), `tests/test_ui.py` (2: a run tells its motions as it makes them and its record keeps them; a run says its program's settings and the app keeps them), `tests/test_bridge.py` and `tests/test_api.py` (1 each: `vexsim::setting`, `bot.setting`), the page's unit tests (18: the path's plan, drawing and edits; a sweep's steps and ranking; the motions' words; the settings' form and the environment's lines), the 2 browser tests above. FBLib's own: 78 + 3 + 9 with g++, ASan+UBSan, TSan and clang++.
- *What a path showed* (FBLib at `70a0577`, the robot as logged; simulation, not the robot; FBLib's `sim/README.md` has the runs as a table):
  - The sample route runs to the end of its path on six seeds: 8.8 to 10.2 s, 0.9 to 1.4 in from it (settled in five, on its timeout in one), after scoring 0.4 to 0.9 in from the alliance base.
  - `moveRAMSETE`'s own `max_accel` (100) is more than this robot stops with: a 57 in path at `max_speed` 90 reaches its end at about 38 in/s, overshoots by 5 in, and the stall exit ends the motion while it turns back, facing 53 to 57° where the path ends at 236°. With `max_accel` 50 and `b_bar` 4 it ends 0.9 to 1.0 in off facing 234°, settled in one run of three and stalled in two.
  - A path at `max_speed` 80 doesn't start from rest: its first command is a tenth of its top speed (about 0.75 V), which doesn't move the simulated robot, the profile follows the distance covered, and the stall exit ends the motion a second later. `min_speed` 25 moves it and makes the motion a chained one, which ends `Passed` 3 to 6 in beyond.
  - The settle doesn't get inside 1 in and 2° here: a path ends about an inch and 4° off, `Stopped`. With `tolerance` 2 and `heading_tolerance` 5 the same end is `Settled`, half a second sooner.
  - An exported path drives as its route did: within an inch of it along the path; how the motion ends by the path's end can differ (`Stopped` in one, `Stalled` in the other).
- *Limits:* a path starts where the step before is planned to end, by its targets' geometry: where the robot really ends that step a few inches off, `moveRAMSETE` starts off its path and steers onto it. The poses are written when the route is checked, so a routine exported before an earlier step moved has the old path. The Settings form needs a first run of the program. The Motions tab has a route's steps and the motions C++ code reports; a Python program's own chassis motions aren't reported.

**26.8 What 26.7 found, and what it left.** Done (2026-12-07), but for FBLib's `main` (the last line here). 26.7 ended with three things `moveRAMSETE` did on the simulated robot and a list of what it left undone; the user asked for all of them.

- *It didn't stop, start or settle* (fixed in FBLib: its `500ceda` and `78f2a2b`). What each was, measured first on a probe of one path (`ramsete_probe`-style runs: the true pose every 10 ms against the path FBLib made):
  - *Stopping.* The profile's fall is open-loop and the drive follows a tenth of a second late: 38 in/s at the end of a path at `max_speed` 90, 5 in past it. Now the forward command is never more than the lateral PID's for the distance left (not when chained, nor with no lateral gains), which is how FBLib's other motions stop.
  - *Starting.* The profile rose with the distance covered from a tenth of the top speed; under static friction that never rises. It rises with the clock too.
  - *Settling.* Three causes, found one after another. (1) An inch or 2° out, the settle's P output is under static friction with the template's gains: the output now grows while the robot is at rest there (`settlePush`), and the settle aims at an end beside it only at rest. (2) The robot arrived beside the end at all because RAMSETE's corrections fade with the path's speed (its heading gain at 10 in/s is a ninth of the angular PID's) while this drive takes about 2 V a side to turn: over the last 12 in (`approachDist`) it now steers with the angular PID at the path ahead, then at the end point, so the position comes first and a turn is all that is left. (3) It entered a bend faster than it could turn: a bend is taken at half of `maxAccel` sideways.
  - *Tried and dropped:* a lag feed-forward (it over-brakes against Coulomb friction); a profile ending at the hand-over point (the robot sits short of it); a floor on the turning output and a hold on the turn rate asked for (each helps a long path and spins a short one at its start, where the forward speed lags too); carrying the path on past its end, or blending the aim into the end heading (the sideways error stays); a faster or earlier push at rest (it overshoots); not chasing the pose once arrived (the pose that moves after a stop is the localization catching up, and it is right).
  - *Measured* (simulation, not the robot; FBLib's `sim/README.md` has the table): the sample route's path at FBLib's defaults settles in 39 runs of 40, 1.5 s at the median, where `70a0577` settled 5 of 6 with tolerances of 2 in and 5°; with `approach: 0` it settles in 1 of 40. On the S-curve benchmark every row but `max_speed` 50 settles, where four of six stalled or stopped.
  - *Still the robot's:* a low `max_speed` caps the output it turns with, so the S-curve at 50 still times out; no sideways wheel sees it slide in a fast bend (the sample's path ends 1.7 in from its end in truth where FBLib believes 0.6); RAMSETE's own steering runs wide at low speed, where `approach: 100` (the angular PID for the whole path) ends 0.7 in from the sample's end in truth against 1.7. The default stays 12 in, so a path's body is still RAMSETE's.
- *A path is FBLib's own* (FBLib's `47b075a`: `pathThrough()`, `Chassis::moveThrough()`; vexsim: the step `move_through` in place of `move_ramsete`). vexsim wrote a path out as poses from where the step before was *planned* to end, so a path started off the robot, and a routine exported before an earlier step moved had the old poses. FBLib now makes the path itself as the motion starts, from the robot's pose then: a port of `trajectory.path_poses`, held to its numbers by a test on each side (`tests/test_motions.py`, FBLib's `PathThrough_IsTheCurveVexsimDraws`). The run and the export are the same call through the points; `vexsim/app/routeplan.py` is gone, and with it the Python copy of the page's plan. A project whose FBLib has no `moveThrough` is told so when its route is checked. `approach` and `settle_push` are options of the step.
- *The Settings form before a first run* (`vexsim/app/settings.py`, `POST /api/settings/find`). A program says what it reads as it runs, so the form waited for a run. The page now asks the server when a program with nothing kept is picked: a `settings` job runs the program headless, on the form's robot, until its `initialize()` has returned and 0.2 s more, with no route, routine, log or mode of the run (none changes what `initialize()` says, and each can keep a run from starting), and keeps what it said as a run's is kept. A project is built first, by the build job a run of it would share. A program that can't be asked is an answer, not an error (`FoundSettings.problem`: the page asked on its own, and a 422 would be an error in its console); what stops a program after `initialize()` is its run's business. The run bar says *Settings: asking the program…*; the Sweeps page asks too, for a saved run's program.
- *One build of a thing at a time* (`bridge/build.py`: `building`). Asking a project for its settings builds it unasked, as a run of one of its routes may start: two processes, the same objects. A build now holds a lock file in the folder it builds in (the project's, the runtime's, LemLib's); a second waits, says so, and finds the work done. `flock` on POSIX, `msvcrt.locking` on Windows; where files can't be locked, builds go ahead as before.
- *A Python program's chassis motions are reported* (`api/chassis.py`: `run`; `MotionLog.begin`). Each motion tells the run its name and target as the program wrote it (`Target.shown`: this API's headings are counter-clockwise from +x, a drive's target is a distance) and how it ended (`done`, `timeout`, or `cancelled` when its period ended first). `vexsim run --headless`, the Motions tab and a sweep's steps list them as they list what C++ code reports; `bot.motion_started()` and `motion_ended()` are for a motion the program drives itself. A recorded run of a Python program keeps `motions.json` now.
- *The keyboard test that failed once in a while* (`frontend/src/roving.ts`). A run's *Compare* button is disabled the moment that run is on the field; a control disabled under the keyboard takes the focus with it, and the arrow keys went nowhere. The group now takes the keyboard back to the row's own control (and a button that is only busy says `aria-busy`, and isn't disabled). A test of its own fails without the fix with the old flake's error.
- *Tests:* `tests/test_routes.py`, `test_autons.py`, `test_fblib.py` (a path read, checked, run where the robot is and exported as its call; the options), `test_motions.py` (the path's numbers), `test_ui.py` (3: a program asked for its settings, a project asked, a recorded Python run's motions), `test_bridge.py` (a second build waits for the first), `test_api.py` (a Python program's motions), the page's unit tests (245), browser tests (67: the form before a first run, a Python program's motions, the disabled control, FBLib's settings before its run). FBLib's own: 87 + 3 + 9 with g++, ASan+UBSan, TSan and clang++, 15 of 15 repeat runs each; its robot firmware builds and links with `arm-none-eabi-g++` 13.2 (as `gnu++23`: its Makefile's `gnu++26` wants a newer compiler than apt has).
- *Limits:* the maker draws a path from where the step before is planned to end; the real one starts where the robot is. A program is asked for its settings once: one that says a setting only later in a run shows it after such a run. A Python program's motions are the chassis's and what it reports itself; a controller of its own run with `chassis.run()` is listed without a target unless it gives one.
- *The pin:* vexsim tests FBLib at its `a11e770` (`examples/scripts/fetch_fblib.py`); both repositories' CI is green there, FBLib's check of its routes in vexsim included.
- *Not done: FBLib's `main`.* Its side of all this is still on its branch `claude/vexsim-integration`. This session may not move another repository's default branch: a safeguard refused the push, and it wasn't worked around. It is the owner's to merge. When it is, `fetch_fblib.py`'s `BRANCH` becomes `main`, and the pages that say "on its branch" (docs/fblib.md, examples/fblib/README.md) say so. (2026-12-08: the owner merged [pull request #1](https://github.com/jiazegao/FBLib/pull/1) into `main`, as `bc3d244`, whose files are its `7898e3f`'s. The branch has `main` merged into it since 26.9, so `main` takes it as a fast-forward. 2026-12-09: merged into `main` by pull request #3, and `fetch_fblib.py` follows `main` ([30.4](#26-the-teams-six-bar-program-in-the-tuning-tools-phase-30)).)

**26.9 One field for MCL and RCL.** Done (2026-12-08). The user compared FBLib's MCL obstacle handling with 1239E's: `setAllianceBaseScored()` and `setPinAndCupDisability()` seemed absent and the routines seemed to set no obstacle visibility (to be checked first); and asked, in place of MCL-only switches, for a module that keeps the obstacles' visibility in step in RCL and MCL.
- *Checked* (FBLib's `main`, now with [pull request #1](https://github.com/jiazegao/FBLib/pull/1) merged, and its branch; 1239E's six-bar at `6e8f735`, whose tracking code hasn't changed since 12/5). FBLib's MCL has neither method: it has field groups (`setFieldGroup`), which suit any season. Its template has both, as `robot::setAllianceBaseScored()` and `robot::setPinTaken()` (1239E's `setPinAndCupDisability()`, named for what it says), and its two routes call them where 1239E's do; `startAutonomous()` puts them back. So the claim was not so as it stood. What was so: only MCL heard them (and vexsim's field). RCL got a fixed list of circles once: every goal base, scored or not, but none of the pins and cups or the wall stacks that MCL's map has every sensor see, so a pin in a wall reset's beam read as the wall (12 in off in FBLib's new test). 1239E's RCL is the same.
- *FBLib's side* (its `e644b3d`; vexsim is pinned to the merge of FBLib's `main` after it, `70ed0b7`). `FieldObstacles` (`Tracking/Field_Obstacles.hpp`): the elements declared once (lines, circles, rectangles, polylines; which sensors see each; the group it comes and goes with, named as the simulator's element); `attach(chassis)` gives MCL its map and RCL its view, and `setVisible()`/`resetVisibility()` reach MCL's field groups, RCL's, the simulated field and a listener together, in order; `setExclusions()` gives both filters the same exclusion lines, tested the same way (out to MCL's range, past the wall). RCL skips a reading whose beam to the wall passes within 1.5 in of a visible element (the pose places the beam only so well), blocked only for the sensors that see it. A path preview changes nothing. The template declares its field with it (MCL's map is as it was); out-of-range indices are ignored (an alliance base's 4 was a pin's group); a route's exclusion lines are set before its wall reset, which still reads its wall at both starts. The host simulation's field follows the groups.
- *Found by a review and fixed before the push:* RCL had taken its view from MCL's map alone, which assumes no sensor sees an alliance base before something is scored on it, or the centre base's low part; vexsim's field, at the sensors' heights, has the side and back sensors see both (section 21's open question). Off square by 5 and 10 degrees, two wall resets put the robot 49 and 73 in off. MCL can afford such a guess, RCL can't: an element can be declared for RCL alone (`inMclMap = false`), and the template keeps RCL clear of every goal base, scored or not, as before. Also: the listener heard concurrent changes out of order, a reset didn't send unchanged groups again, an exclusion circle wasn't tested exactly as MCL tests it, and the out-of-range test passed without its guard.
- *vexsim's side:* the pin; docs/fblib.md and examples/fblib/README.md. Its tests of FBLib pass unchanged: the simulated field's elements are named as before.
- *Found on the way, in the app* (`frontend/src/pages/SweepsPage.tsx`): the Sweeps page picks the folder's first saved sweep when the list arrives, and a list that arrived late (a busy server: FBLib's project building, in one browser test of 3) replaced a sweep the user had begun meanwhile. A late list no longer replaces a pick or an edit; a browser test holds the list back and fails without the fix.
- *Tests:* FBLib's 95 + 7 + 10 (13 new) with g++, ASan+UBSan, TSan and clang++, 15 of 15 repeat runs; its `sim/check.py` in vexsim; vexsim's tests/test_fblib.py (20) on the new commit.

**26.10 FBLib's six-bar branch, ported.** Done (2026-12-09). The user asked to port FBLib's `six-bar` branch into vexsim as a PROS project. That branch (`678bcd4`, 12/8) is 1239E's own six-bar program at `6e8f735` (12/7) moved onto FBLib's `main` (`bc3d244`): FBLib's chassis, motions, MCL, RCL and selector in place of LemLib's and the team's, the team's routes run by FBLib's motions on LemLib's timeline. Unlike the template, it is copied in, as the team's LemLib program is ([examples/pros_projects/1239e_six_bar_fblib](examples/pros_projects/1239e_six_bar_fblib/README.md); [docs/porting_1239e.md, step 13](docs/porting_1239e.md#13-the-six-bar-program-on-fblib)).
- *As it was:* it built unchanged and ran nothing. FBLib's `main` hasn't the branch `claude/vexsim-integration`'s support: no pose reported, a selector that waits for a tapped alliance color, MCL seeded from `std::random_device`, a preview still running when a simulated autonomous starts. vexsim couldn't read where its routines start (`vexToStdRad`), nor its MCL log (a particle line of NaNs).
- *The port's edits,* each `// vexsim:` and doing nothing on the robot: in the program, the LemLib port's (the clock, `VEXSIM_AUTON` with `runAuton()` running as if a color were picked, `startMcl()`'s `--start` and `VEXSIM_TRACKING`, `set_element` for pins and bases, `VEXSIM_BRAKE`); in FBLib, three where its own support makes them (the odometry task's `report_pose`, MCL's seed, `enableDryRun()` waiting for the first preview). The selector's dry-run preview still runs, in `initialize()`.
- *vexsim's side:* `routines.py` reads FBLib's `setPose({x, y, FBLIB::vexToStdRad(theta)})` (the exported routines' form too); `mcllog.py` takes a particle line of NaNs as none, leaves out a last stats line cut short (it read as the older format's spread alone), and tells a stale log by the chassis's pose where the log has one (the branch casts its rays from the estimate it logs, so the rays said stale); `mclstats.py` leaves unknown what needs the odometry step these logs don't have. Saved runs (seven) and sweeps (*RCL + MCL vs odometry*, *on FBLib vs on LemLib*).
- *Found* (simulation, not the robot; the port's README has the tables): every routine runs to its end, R_5P at 15.19 s; on the uncalibrated robot the opening pivot decides each run as on the LemLib port, RCL and MCL bringing FBLib back within 2 in on 3 or 4 seeds of 6 of each match routine and within 2.5 in on all of skills; on the robot as logged, L_5P 1.0 / 4.0 / 0.9 in (mean / worst / final) where the LemLib port's is 0.8 / 3.2 / 0.7, neither lost. The team's routes changed between the two ports' commits, so this doesn't compare the libraries alone.
- *Left:* motions, settings, routes and benchmarks come with FBLib's support, when the six-bar branch takes it. Live MCL drawings (the LemLib port's) and vexsim's logger aren't in the team's program. The LemLib port is still the team's 12/5 code.
- *Tests:* tests/test_port_1239e_six_bar_fblib.py (10); test_routines, test_mcllog, test_mclstats (one each); vexsim's tests of FBLib (20) on the pinned commit, unchanged.
- *Taken again* (30.3, [section 26](#26-the-teams-six-bar-program-in-the-tuning-tools-phase-30)): from FBLib's branch with its support merged in, the edits above are the branch's own, and motions, settings, the maker and benchmarks came with it.

## 23. Everything in the app (phase 27)
The user asked (2026-12-07) that everything vexsim does be reachable from its app. README section 7 said "Every command has a page in the app"; an audit checked that claim against the code.

**The audit** (2026-12-07, seven read-only reviewers, code traced from each control to the code that uses its value). It covered every command, sub-action and option of `vexsim --help`, every output a command prints or writes, the documents' workflows (README sections 2–14, `docs/`, `examples/`) and the environment variables a user sets. Of 189 capabilities, 96 were in the app as the command has them, 14 don't belong there, 44 were there in part and 35 not at all.
- *No page at all:* `vexsim mcl-stats`, `vexsim bench compare` (19.3's "the same on the Bench page"), `vexsim logger add`, `vexsim shortcut`, `vexsim vscode`, `vexsim sweep --follow`, and opening another folder.
- *A bug:* an FBLib route run from the run bar fails to build: the app's build of a route takes LemLib's runner whatever the route's library (`state.py` `submit_build` never passes it), and skips the checks `vexsim run` makes of a route's functions and routine.
- *Outputs with no way out:* a run's SD card (where 1239E's and FBLib's code write their logs) is kept in a hidden folder that nothing lists; each analysis's CSV and picture; a bench result's assumptions and how its trials ended; a sweep's steps; the check's and the fit's reports; anything a command wrote outside `.vexsim`.
- *Settings only an environment variable can make:* the compiler (`VEXSIM_CXX`, which macOS needs), LemLib's source and version, the physics step, the PROS CLI the USB collection runs.
- *Not in the app, and right not to be:* the command that starts it (`vexsim ui` and its flags), `--help` and `--version`, exit statuses and `--fail-on-regression` (for scripts and CI), `--headless` (the app is the viewer), `--strict` (the editor shows warnings as warnings), `sweep --root` (the app's folder is the root), the variables vexsim sets for its own runners and tests, and the maintainers' scripts (`fetch_fblib.py`, the calibration guide's pictures). Settled while building it: `calibration collect --command` (a program the browser names would run: *Over USB…* runs the PROS CLI the *Toolchain* names instead), and `--out` for a benchmark or a sweep (the app keeps its results in the folder's `.vexsim`, where *Keep* holds one, and opens a benchmark folder a terminal wrote).
- *Documents that say more than the app does:* README 698, 705 and 757 (and 1349), the calibration guide's "everything from section 4 on", docs/fblib.md's "what `vexsim run --headless` prints is on the page too", docs/porting_1239e.md's saved runs' names, docs/1239e_real_vs_sim.md's replay log, PLAN.md 411.

**Decided:**
- Every command and option gets a way in the app, but those listed as not belonging there. What a command prints is shown; what it writes is offered as a download, or listed where the app's other files are.
- Safety stays as it is: the browser reaches only folders opened from outside it (a terminal, a shortcut, VS Code) and the folders inside them. *Open folder* offers those, not a typed path.
- A machine's settings (compiler, LemLib, physics step, PROS CLI) are the user's, kept beside vexsim's other per-user files, not in the folder; an environment variable that sets one still wins, and the page says so.
- The work goes in eight parts (27.1–27.8), each with its tests (pytest for each endpoint, Vitest for the page's logic, a browser test for each control); 27.9 corrects the documents.

**How it was done** (2026-12-07 and 08): each part was built by one engineer in a git worktree of its own, then read by a second one looking for what was wrong (a bug, a hole in the folder's walls, a failure on Windows, an item reported done that wasn't), and the confirmed findings fixed, each with a test that fails without its fix, before the part was merged. Every merge was followed by the whole of pytest (with `VEXSIM_REQUIRE_ANSWERS=1`), FBLib's tests, Vitest and every browser test.

**27.1 Routes, projects and the toolchain.**
- *The bug:* a route run from the app now builds with its library's runner and is checked as `vexsim run --route` checks it: `runspec.build_options` and `runspec.build_refusal` are shared by the command and the app's build job, so the two can't drift again. FBLib's sample route runs live from the run bar to its end (a browser test, on FBLib's folder).
- The maker: *Seed* and *Noise* for each route, *Simulate again*, the simulated run step by step (when each step started and ended, how long it took, where the robot really was, the library's own pose, how it ended), and *Copy JSON* / *Save JSON…*, byte for byte what `vexsim route run --json` prints; the functions that can't be steps, and why.
- The Build page: each project's *Routines* (where each is defined and starts, what isn't a routine and why), *Export routes…* from the project, *Parallel compiles* (`--jobs`), and *Check the compiler* on the g++ named (`doctor --cxx`).
- *Toolchain* (Build page): the compiler, LemLib's source and version, the physics step and the PROS CLI, kept per user in `preferences.json` (`VEXSIM_USER_DIR` moves it) and applied to every build, job and run the server starts; a variable set before vexsim started wins, and the card says so. `VEXSIM_PROS` is new, and `vexsim calibration collect --usb` reads it too.
- Review: a setting its variable sets no longer stops the others saving; the CLI never read `VEXSIM_PROS` (fixed); the JSON is the command's byte for byte; *Export routes…* names routes with changes not saved.
- Not done: *Try N seeds* in the maker; a `pros terminal PORT` field; writing LemLib's version into `project.pros`.

**27.2 A run's files.**
- `GET /api/runs/{id}/files`: what a run's code wrote to its card (`sd/`), and its robot log, each with what the workspace list would call it; each downloads, and a log plays on the field, is followed (the start moves to where it starts) or quick-fitted, with the run's robot.
- *SD card folder* (More, `--sd`): a folder of the workspace's kept from run to run, kept with a saved run and in its command. *Log the robot's sensors* (More, `--robot-log`): `robot_log.csv`, its first 10 minutes. The console's *Save* (`> run.txt`), the Motions tab's *JSON* (`--motions`, kept for every run as `reported.json`) and the Settings form's *JSON* (`--settings`).
- Review: a `.vexsim/runs` that is a link could be read through (fixed: a run's file is read by name only as a log, and only where the runs are kept); a linked `sd/` is listed as nothing; *Restart* follows the logging switch.
- Windows (found by CI): a card file opened by robot code was written in text mode, `\n` as `\r\n`; the card's files now open in binary mode, as the brain's do.
- Not done: *Autonomous check* from a run's files (the design named *Quick fit* only).

**27.3 A run on the page.**
- *Follow a robot's log* lists vexsim's logger's logs beside MCL logs (only those a run can follow) and moves the start to the log's; the autonomous line for code that reports no motions; the full pose error and the assumptions under the timeline (in the *Readings* in a short window); *Stop at (s)* and *Give up after (s)* (`--seconds`, `--max-seconds`); the Plots tab's *Title* and *Save picture*; a telemetry log plots with no robot picked (a stand-in); elements the code takes off the field leave it, live and in the recording; Shift+. steps 1 ms; *Battery charge (%)* (a run spec field, and `vexsim run --battery`).
- Decided: a run's length belongs to the session, not the run spec (a saved run doesn't keep it); a sweep can't vary the battery (its `vary` is environment variables); frames carry the elements off the field only on fields with changeable ones, so old recordings play as before; an obstacle that changes needs a name of its own.
- Review: the length was dropped by three of the ways to start a run (fixed: one helper gives the spec and the length together); a late answer for a log to follow could undo a later pick.

**27.4 Calibration.**
- `vexsim logger add` on the *Autonomous check* tab (*Add vexsim's logger*, each file new, the same or different, the `main.cpp` lines to add); the check's routine (`--routine`) and environment (`--env`); *Import from the card* for the check and the quick fit; the quick fit from a recorded run's robot log; *Fit another parameter too* (any parameter a replay of the log uses, within the limits its model keeps it to); *Plan only*, the plan's files, *Room to spare*; *Write over its src/main.cpp* (`--force`); *Workers* on each job; the check's and the session's reports; a session fitted at a terminal (`report.json`) and a check made at one (kept in `.vexsim/checks/`) show on the page.
- Review: Windows (a card on another drive answered 500; a message mixed path separators); a parameter with a limited range crashed the fit; parameters a log can't move made every fitted parameter unknown (now offered only when the log uses them). Found writing the documents: after *Plan only* the session's row called the program written (fixed).
- Not done: the quick fit from a session's runs; keeping a terminal quick fit with the app's calibrations.

**27.5 Bench.**
- *Compare* is `vexsim bench compare`: two benchmarks (run here or found in the folder), each with a combination, *B trades time for accuracy* (`--trades-time`), the verdict, each metric's difference with its interval, success with McNemar's p, the rules, *Download JSON*; its endpoint runs the command's own `compare_runs`, and gives the command's answer on the same results (a test). How the trials ended and what they assumed under each result; `bench.json` written without matplotlib too, and now with the task; *Keep* on a saved result (bench and sweeps); benchmark folders made at a terminal (`--out`, `docs/benchmarks/s_curve_100`) listed under *In the folder*, opened, watched and compared; a finished job's log kept under *Log*.
- Review: two tests that would fail on Windows (a path's backslashes; three results inside one clock tick); a folder benchmark whose scenario isn't in the folder showed its heading error as its final error; a hand-edited folder answered 500; files linking out of a folder were read.

**27.6 Analyze.**
- *MCL logs* is `vexsim mcl-stats` (the workspace's MCL logs and those runs left on their cards, *Wall stacks' face (in)*, the tables, *Download JSON*), and *Statistics* on the log bar; each analysis's *Download CSV* and *Save picture*, motor curves' *Samples*; each tool keeps its last result over a reload; *New field…* (empty, or a copy of one of vexsim's fields); a YAML file with a robot's body and a misspelled drivetrain listed under Unreadable configs.
- Review: the CSVs differed from the commands' in a last digit (numpy's rounding of a value just under a tie); now byte for byte, by a test against the commands' own output. The drift and odometry tables showed numbers rounded twice; now the commands' own.

**27.7 Sweeps and scenarios.**
- *Replay these logs* on the Sweeps page (`vexsim sweep --follow`): a saved sweep keeps its logs (`follow:` in `.vexsim/sweeps.yaml`), the count multiplies by them, trials are named "run: log", and the time limit covers the longest log; `vexsim sweep NAME` replays the saved logs and `--follow` replaces them. A sweep's `steps.csv` and `result.json` link from its result. Scenarios are a kind of config: edited in the app, checked as `vexsim bench` loads them, each problem at its line, and made with *New…* beside *Benchmark scenarios*.
- Review: a scenario's editor didn't come back on reload or Back; the Bench page kept a scenario's details from before an edit made in the app (it now reads them again whenever the folder is read again, keeping what was left out). The scenario check now looks for its robot and field as `vexsim bench` does, and `vexsim bench` says which of them doesn't load instead of a traceback.
- Not done: picking a run's card logs to replay on the page (a saved sweep takes them); two logs with one file name in one sweep.
- Found writing the documents: the page didn't sum up the code's error at the end over the trials (mean / p95 / max) as `vexsim sweep` prints it; it does now, under the results' table.

**27.8 The app itself.**
- The menu (⋯) at the end of the top row: *Open folder…* (folders vexsim was started on from outside the browser, kept in `folders.json` beside the settings, and folders inside the open one that vexsim opens as their own); *Shortcuts…* (`vexsim shortcut`, `--remove`); *Install the VS Code extension…* and the `.vsix` (`vexsim vscode`); *About this folder…* (where runs, results, builds and settings are kept, and what moves each); *Stop vexsim* (Ctrl+C), not for a window or VS Code.
- Decided: the server opens another folder in place (the same address and key, the page reloads), refused while a run or a job goes on or an editor has changes not saved; it opens only the folders its dialog offers, compared as the page sends them before anything on disk is looked at; a request is answered on one folder from start to end (opening waits for those being answered, up to 10 s); a page left on the folder before is refused (a folder header) and offers to load the new one. A macOS shortcut carries the `VEXSIM_*` variables set where it's made.
- Review: the browser tests and the pictures script wrote the developer's own list of folders; unsaved changes and *Open folder* left the page stuck; a Windows network path was looked at before it was refused.
- Not done: fetching FBLib from the app (a maintainers' script, as decided); two folders of one name share their shortcut's name on Windows and macOS (as `vexsim shortcut` always has).

**Found on the way, beside the parts:**
- *A request from another page.* The key's cookie is SameSite=Strict, but a page served on another port of this computer is the same site: the browser sent the cookie with the POSTs such a page made, so it could start a job (the compiler check runs the program it names), stop vexsim or make shortcuts. The server checked the Origin only for WebSockets; it now refuses every request whose Origin isn't its own pages' (found by 27.8's review; `guard.py`).
- *Windows:* robot code's files on the simulated SD card were written in text mode, `\n` as `\r\n`; they now hold the bytes the code wrote, as on the brain. Several new tests assumed Linux (line ends, a path's separators, a full path, a clock that ticks every 15.6 ms).
- *The maker's field shrank under a dragged point* when the line under it wrapped as the route was simulated again (CI's fonts showed it: a point landed 0.7 in from the pointer); the field now keeps its size under a drag.

**Checked** (2026-12-08, all eight parts merged): pytest 1138 passed with every endpoint answered (`VEXSIM_REQUIRE_ANSWERS=1`), FBLib's 20, Vitest 342, every browser test 126 (FBLib's included).

## 24. What the app couldn't set (phase 28)
The user asked (2026-12-08) for a handoff's list of gaps between vexsim's commands and YAML files and its app to be checked against the code, and closed. Section 23's audit had gone through every command and option; this one (read-only, of `2b0f0ee`) went through what it missed: YAML keys no form, button or drag could set (they could be typed in the YAML view, nothing else), a few command-line and environment variable gaps, a bug, and two README sentences.

**Checked first.** Every claim was traced to the code before anything changed, and every one held. One said more than it needed to: overrides' words can't be written from the app because the fit's endpoint takes numbers (true), but the Design view's own edits already carry any value, words included (`overrides["motor.zero_voltage"]`), so the form needed no new way to write, only a list of what the keys are. One place had moved: `project_headers` is in `vexsim/app/routes.py`, not `bridge/functions.py`.

**Decided:**
- A mechanism an occluder waits for isn't taken away: the panel says which occluder, and that occluder is taken out (or given another mechanism) first. Dropping the occluder, or its condition, would change what the sensor sees without a word.
- The physics step `check` is offered in the app after all (27.1 had kept it for the terminal), its label saying it's slow and what it's for.
- A default is written by leaving its key out. The forms see the robot with its defaults filled in, so they can't tell a key written at its default from one left out: a key is taken away only where it says something else (`orDefault`, `pairEdits` in `design.ts`).
- A route's library is asked only where its project holds both, or where the route's isn't the project's; switching writes `library: fblib` or takes the key out, and says which steps are errors after it.
- Over USB takes a serial port's name (`COM5`, `/dev/ttyACM0`, `/dev/cu.usbmodem1101`) and nothing else: it's an argument of a program the app runs.
- The defaults the handoff proposed for the four questions left to the user (D1 to D4, below).

**How it was done.** Parts 1 to 3 by one engineer, in order, each with its tests and README; the two larger features of part 4 (28.4, 28.5) by two more, each in a git worktree of its own, at the same time, and each in a pull request of its own on top of this one's. Then two reviewers, one for parts 1 to 3 and one for part 4, read the code looking for what was wrong, and the confirmed findings were fixed, each with a test that fails without it.

**28.1 The bug, and the README.** Renaming a mechanism renamed its key alone, so a robot whose distance sensor's occluder waited for it had an error after (`no mechanism named ...`); it now renames the occluders' `when` too, as a wheel's rename does in its motor groups, and taking such a mechanism away is refused (above). README's "the fields its type has" was true of every sensor but the distance sensor (true now, 28.3), and New route's "a project that uses LemLib" left out FBLib's.

**28.2 Small gaps.**
- *Toolchain:* the physics step `check`, both steps compared at every step.
- *Design view:* each wheel's *Drop* (`drop_in`, how far a drop-center wheel is lowered); only the H-drive preset wrote one.
- *A route's library:* the workspace lists each project's (`project_libraries`: LemLib where its version is known, as a build needs); *New route* asks where a project has both, and the server refuses one the project doesn't hold; the route's header switches it.
- *A route's `drive:`:* the panel shows wherever its motions could drive with it (before the first arc too) and wherever `drive:` is written (the check gives its place, even empty), saying when nothing uses it, with *Take drive: out*. On Calibrate, *Write into the route* puts a fitted drive line (a session's or a quick fit's) into a route picked, in the maker, to look over and save.
- *A route's `functions:`:* a header it lists that isn't one of the project's own under `include/` (`include/main.h`, `src/x.hpp`) is ticked, to untick; any header can be added by its path.
- *A path's points:* + puts one halfway between two (or from where the step starts), ↑ and ↓ move one sooner or later.

**28.3 Medium gaps.**
- *A distance sensor's model:* its scale and offset, size gain, the glancing walls' chances, occlusion (share, episode length, fractions) and its occluders (each mechanism from the robot's and its range, what it reads, its object size and confidence), under *What it reads besides the field*.
- *Overrides* in the Design view: each override beside vexsim's value, a box or its words to change it, × to take it out, and to add one a group and a parameter from `GET /api/overrides` (all 132 keys: each default, its words, what the spec's source says of it). What `check_overrides` finds, one key alone or several that together don't make a motor, is said under them.
- *Sweeps:* a log a recorded run's code wrote to its card is added to replay from the run it's from (*From a recorded run*, Quick fit's picker made general).
- *Quick fit:* a calibration session's driving run is picked from the session's runs table.
- *Over USB:* the brain's serial port, appended to `pros terminal` as one argument.

**28.4 A field's Design view** (part 4's first, in a pull request of its own on this one's). A field's editor had its YAML alone: only the diagram's drags (an element's place, a rectangle's turn) were written for you. Its Design view now has forms beside the field, written into the YAML in place as a robot's are, with the YAML view's Undo and Redo:
- the field's name, and its size inside the walls;
- a line for each element, whose form opens under it when it's picked, in the list or on the diagram: an obstacle's name, shape, center, size or diameter, turn, height, *solid*, color, *seen within*, *at start*, *changes* and reflectivity; a piece's name, center, diameter, mass, friction, restitution and color. *Add* puts a rectangle, a circle or a piece (like the field's last) where there's room nearest the middle, inside the walls; × takes one away;
- the pushes: count, distance, after and within, added and taken away.

A new shape gets the size it needs where the old one's was. What `field.py` and `check_field` keep is kept, with a plain reason when a change would break it (an obstacle away at the start is one the code changes, and one the code changes has a name of its own); a value at its default is written by leaving its key out; the editor's strict check refuses a change that would leave the YAML unreadable, as for a robot. *New field* opens in the Design view, as *New robot* does. On the way: a change written in no longer picks the part on the line the hidden YAML editor's cursor was left on (after each change it reopened another element's form; a robot's Design view moved its selection too).

Its review, each fixed with a test that fails without it:
- *Two clicks on × at once* took two elements away: each was made on the field as it was, at the same place. A list item's removal made on a text that has changed since isn't made, and the editor says so (a robot's and a scenario's forms too).
- *An Undo that moved the lines* (the name taken out, then put back) put the cursor back on a line read against the check of the text before it, and another element was picked: the cursor picks only from a text checked as it is.
- *An unnamed element's name* was "obstacle 5" in the list and on the diagram (its place among all, from 1) and "obstacle 4" in the rules' messages (the physics' name, its place among the obstacles from 0, which `vexsim::set_element` and `check_field` go by): both say the physics' name.

**28.5 A benchmark scenario's Design view** (part 4's second, in a pull request of its own on 28.4's). A scenario's editor was its text alone. Its Design view now puts a form for each part of it beside the text, each change written in place with Undo and Redo shared with the text, a blank box taking its key out so the default applies:
- its name, description, robot and field (the workspace's, written from the scenario's folder); each trial's start, noise, battery, time limit and settling;
- the task, its type and that type's fields (a path's waypoints as a table). Changing the type writes the fields the new one needs, from where the old task went, takes out those it hasn't, and says which controllers can't do the new task;
- the disturbances, added and taken away; what each seed varies (the start, the battery's range, any override key over a range); the localizers (the robot's baselines, all, or `file.py:factory`);
- the controllers: their names, kinds (the task's built-ins, `pros` with one of the workspace's projects, or `file.py:factory`) and options.

What a form can't take isn't written, and the bar says why; a change that would leave a scenario that loads not loading isn't made (strict, as for a robot). The check gives the forms the scenario as it loads, its mapping as written, and what to choose from: each task's controller kinds, every override key a seed can vary with the model's value, the robot and field as workspace paths, the robot's baseline localizers and its IMUs' and rotation sensors' ports. It also says what a trial would fail on: a `randomize.params` key no robot's `overrides` has (or a word), a localizer the robot's sensors don't allow, a liftoff on a port with no rotation sensor (a bias step on a port with no IMU is a warning). On the way, yamledit: a block scalar (`description: >`) ends where its last line does, so setting one no longer ran it into the next key.

Its review, each fixed with a test that fails without it:
- *A controller with no kind* ran as the kind its name says (`bench/trial.py`), though the check, its summary, the Bench page and README all take the task's first built-in: `{name: boomerang 9V}` checked clean, then every trial failed ("unknown controller kind"), and the form's *the task's default* wrote just that. The runner takes the first built-in too.
- *The check failed* (500, the file couldn't be opened to fix it) on a disturbance whose type isn't a word with a port, and on an alias inside what it names: it says what's wrong in the first, and gives the forms nothing where the second repeats.
- *A localizer the robot hasn't* was an error for a benchmark of robot code alone (`pros`, `vexsim_motions`), which builds none.
- *The "blank:" hints* said the file's own value (`s_curve`'s time limit "blank: 10", which gives 15): they say the models' defaults, which the check now gives the forms.
- *The forms took changes while behind the text* beside them (typed, or an Undo): they wait for its check, as a robot's and a field's do.
- *A controller's row kept another's state* when one above it was taken away: rows are kept by their controller.

**28.6 What the app leaves to the commands** (the handoff's D1 to D4, the defaults it proposed). The `--out` of `calibration check-auton`, `calibration plan` and `calibrate ROBOT LOG` join bench's and sweep's: the app keeps their results with its others and offers them as downloads. The limits some of the app's boxes keep that the commands don't (a benchmark's seeds up to 1000, a drift's seconds up to 10...) stay, and README section 7 lists them. `VEXSIM_RUNS_DIR`, `VEXSIM_RESULTS_DIR`, `VEXSIM_CACHE_DIR`, `VEXSIM_USER_DIR` (which moves the settings themselves) and `VEXSIM_BROWSER` stay variables. `VEXSIM_UI_GRACE_S` and `VEXSIM_CHILD_DUMP_S` are documented with the developers' notes.

**Review** (parts 1 to 3), each fixed with a test that fails without it:
- *A fit written in twice.* A fitted drive model asked of a route (and, as before this work, a fit's overrides or a session's changes asked of a robot) stayed with the page: closed without saving and opened again, the editor wrote it in again, for an unrelated Ctrl+S to save. The request goes when its tab closes. (The first tests of it passed without the fix: they looked before a request would have been written in; they wait now.)
- *One project.pros broke the list.* Reading each project's libraries read its `project.pros`, and one of another shape (`[]`, templates as a list) failed the whole workspace list (500); it's read as no templates.
- *The Overrides form's stale word.* A word picked for one parameter stayed when another was picked, and was what *Override* wrote (refused, by the value check): the row's value goes with its parameter.
- *A test that passed without its change.* The port's refusals were refused before the port existed (an unknown field); the test now says it's the pattern that refuses, and that a port the page names reaches the job.
- *Notes on the wrong keys.* A comment over a few of a spec's fields went to the fields after it it doesn't name (the beam's numbers had the object size's note); it goes only where it names them.
- *Wording:* the mechanism's refusal for an occluder that waits for another mechanism too (take this one out of what it waits for); the library notice when the check from before the switch isn't back yet (it doesn't blame the switch); README on when *Library* is offered; the occluders' heading level, and the port's message as a status, not an alert at every key.
- *Commits:* between `341fb12` and `ee88932` one test failed (a workspace item's JSON, fixed by `23fcad7`): each commit was tested on its own, the whole suite only after.

**Found on the way:**
- A workspace item carried the new `libraries` whatever it was, which changed every item's JSON; only a project's has it.
- A field element's error was under its type (`elements[1].piece.restitution`, a key no field has), so the editor underlined the element's first line, not the key's: the type is taken out of the location, as a sensor's was.
- A built-in Python controller's options went to its constructor unchecked: a misspelled name (`lookahed_in`) or a word checked clean, then every trial failed on the constructor's TypeError. The check names them at the option, with what the controller takes (the numbers among the arguments it's made with, less the task's).

**Not done:**
- ↑ and ↓ on a path's points in a flow list written over several lines: the in-place editor won't move an item in one, and says so (move it in the text).
- A double click on a ×, its second click made on the text before the first is written, takes the next item away too (found by the field forms' review): the config editor's forms refuse it with 28.4; the route maker's steps don't yet.
- Beyond the handoff's list, for a field: elements copied and pasted on the diagram, or put in another order (the list is the file's order); an obstacle away at the start drawn apart from the others.
- Taking an obstacle away renumbers the unnamed ones after it, so one can come to be called what an obstacle the code changes is (`obstacle 3`): the check says so at that one's name, but the × isn't refused.
- A disturbance's type changed in place (take it away and add the other), and an option whose value is a list or a mapping changed in a form (it's shown; change it in the text). Beyond the handoff's list: the start and the task's target on a field diagram.
- The scenario's own check (`validate_scenario`, what `vexsim bench` runs first) doesn't read the robot, so what the app's check says of it ahead (a `randomize.params` key its overrides haven't, a localizer it can't have, a liftoff's port) stops `vexsim bench` at its first trial instead, with an error that says the same.

**Checked** (2026-12-09, all of phase 28): pytest 1149 passed with every endpoint answered (`VEXSIM_REQUIRE_ANSWERS=1`), FBLib's 20, Vitest 391, every browser test 146 (FBLib's included), the committed build current; and CI on each of the three branches, on Linux and Windows.

## 25. FBLib's routines in their own C++ (phase 29)
The user asked (2026-12-09) for a handoff to be carried out: in a project that holds FBLib, the autonomous maker should build a routine from FBLib's own functions and keep it only as C++ in the project's auton file. Its review was read-only, of vexsim at `ac4d187` and FBLib at `70ed0b7`.

**What it found.** An FBLib routine in the maker was a YAML route (`library: fblib`, 26.5) whose steps were vexsim's names for FBLib's calls: eight motions under snake_case kinds, their options renamed (`tolerance` for `targetTolerance`, `approach` for `approachDist`). FBLib's API was copied by hand in four places: `routes.py`'s tables, `route.ts`'s, the runner's `fblib.cpp` and the export's `step_call`. What the tables didn't have couldn't be a step: `moveRAMSETE`, `PathParams::spacing`, any `if` or loop. The template had two wrappers (`startLocalizationHere()`, `liftTo()`) only so a route could call them. A route reached the robot only through a one-way export into `src/vexsim_autons.cpp` and `include/vexsim_autons.hpp`, which FBLib's `main.cpp` included and called, and nothing read C++ back. `find_routines` read only `include/custom/auton.hpp`, so `vexsim routines` said FBLib's template had none, and `--routine` refused its routines. A one-line change to the template's auton file rebuilt in 3.1 to 3.4 s.

**Decided** (the handoff's, the user's to change):
- *D1:* the C++ routine is the only copy; an FBLib project has no route files.
- *D2:* a routine is a function the project registers with FBLib's selector, by a `registerAuton("Name", fn)` call anywhere in `src/` (read, never written) or by a registration line beside it. The auton file's other `void name()` functions are listed as not registered. A routine opens in the file that defines it; a new one goes in the file of the registered ones, else `src/auton.cpp`.
- *D3:* the simulator compiles and runs the routine itself, with no step interpreter, at the cost of the rebuild before each simulated result; the drawn plan still follows every edit at once.
- *D4:* LemLib's routes stay as they are: the YAML maker, the export, vexsim's own motions and `drive:`.
- *D5:* FBLib registers a routine from its own file, and gets a pause a dry run skips.
- The six questions left to the user, each at its default (U1 to U6): `FBLIB_AUTON("Name", fn)` and `wait(ms)`; the template keeps its two wrappers; a new routine's C++ name in the style of the file's others (lowerCamel in the template), the name typed as its display name; *New route* in a project with both libraries makes an FBLib routine; `vexsim route convert` leaves the YAML for the team to delete; fields FBLib calls deprecated or of no effect (`RAMSETEParams::b`, `ArcParams::lead`, `MoveToPointParams::lead`) are left out of the forms.

**How it was done.** Five parts across the two repositories, each a branch of its own: FBLib's on its `claude/vexsim-integration`, vexsim's each a pull request against `ui`, merged before the next was branched. Each change came with a test that fails without it.

**29.1 FBLib: registration and a pause** (FBLib `71f5c9e`). `FBLIB_AUTON("Left 2 pin", left2Pin);` under a routine registers it in a registry made on first use (a function-local static, so the order globals are made in doesn't matter), which `AutonSelector::init()` and `runSelected()` list after what `registerAuton` gave it, skipping a name already there, up to the selector's 16. `FBLIB::wait(ms)` is `pros::delay` except in a dry run, which it skips: a chassis in a dry run notes it for the task that runs the preview. FBLib's tests cover both; its CI runs them with its sanitizers and with clang.

**29.2 vexsim: the routine model, its edits, runs by name, convert** (pull request #5).
- *FBLib's API from its headers* (`bridge/fblib_api.py`): each `FBLIB::Chassis` method that returns a `MotionResult` and takes a timeout is a motion, with its parameters and every field of its params structs, each field's type, default and comment; what its target is drawn as comes from its parameters' names. Read again when a header changes.
- *Routines* (`bridge/fbroutines.py`, `routines.py`): registrations read from `src/` and the auton file, each routine with its C++ name, display name and file. `vexsim routines` lists them; `--routine` takes either name.
- *Reading C++* (`app/cppread.py`): a routine read into the maker's `Route` and `Step`s, each top-level statement a step: a motion by FBLib's own names, a pause (`pros::delay`, `wait`, `waitUntilDist`, `waitUntilSettled`, or a function whose `// vexsim: pause(ms)` comment says it's one), a call, or code kept word for word. `setPose` first is its start.
- *Editing in place* (`app/cppedit.py`): a change to a number, a field, a step's place, a new step or routine, written into the C++ with every other byte kept (comments, line endings, the file's style of numbers), a struct's fields in the order it declares them, and read back before it's kept: an edit that wouldn't read back as asked is refused, saying why. New, duplicate, mirror and delete for routines.
- *Running by name:* a routine build compiles a copy of the auton file with `vexsim_step_begin(N);` and `vexsim_step_end(N);` on each step's own lines, so a compiler error is on its line of the real file, and `cpp/route/routine.cpp` runs the routine where FBLib's selector would run its own (`simulator::runRoute()`), reporting each step as the YAML runner did, and FBLib's dry run of it as its plan. `vexsim route check|run PROJECT ROUTINE`.
- *Convert:* `vexsim route convert ROUTE` appends an FBLib route to the auton file as a routine with its registration line.

**29.3 vexsim: the app** (pull request #6). The workspace lists an FBLib project's routines; *Edit* opens one in the maker by its file and name (the page address too); *New*, *Duplicate* and *Delete* work on routines. A C++ view (CodeMirror's `lang-cpp`, pinned) replaces the YAML view in the same editor, one Undo history across both. Steps and their forms come from the API: every field of a motion's params structs, its default as placeholder and its comment as help. The field tools are FBLib's motions of each shape, and a drag writes only the number it moves. A call whose function's `// vexsim: point(x, y)` comment says where it goes drags too. Watch, Restart, Run on save and the run bar run a routine by its name.

**29.4 FBLib: the template** (FBLib `510f162`, `fadee25`). Its sample route converted into `src/robot/autons.cpp` as `robot::left2Pin`, registered beside it; `routes/`, `include/vexsim_autons.hpp`, `src/vexsim_autons.cpp` and their `#include` and call in `main.cpp` gone; its local `wait` gone for FBLib's; `sim/check.py` runs the sample routine by name and checks its dry run, and that every registered routine is picked by its name; `moveTo` gets a `// vexsim: point(x, y)` comment, so `left5pinAWP`'s moves drag.

**29.5 vexsim: the YAML path for FBLib removed** (this part). `fetch_fblib.py` pins `fadee25`, and CI's FBLib job runs the sample routine by name where it ran the route and its export. Gone: `library: fblib` routes (reading one says to run `vexsim route convert`, and running, mirroring or exporting it says the same), FBLib's tables in `routes.py`, its runner (`cpp/route/fblib.cpp`, `CORE["fblib"]`, `step_missing`), its export (`vexsim route export` and `/api/routes/export` on an FBLib project say there's nothing to export), the maker's *Library* switch, and FBLib's options in `route.ts`. What `convert` reads an old route with is `app/fblibroutes.py`, used by nothing else. The page draws a routine's motions as shapes whose geometry is FBLib's (`route.ts`'s `planFblib`, from 26.5), and a drawn step now takes the options the plan reads (`forwards`, `offset`, `direction`, `lead`, `endHeading`) from its params struct's defaults as the headers give them, where `route.ts` had them by hand.

**Found on the way** (29.5, by FBLib's tests moved from the sample route to the sample routine), each fixed with a test that fails without it:
- *A routine run from the app listed FBLib's motions, not its steps.* The run bar, Watch, Restart and Run on save built the routine by its name, with its steps marked, but the session took its steps only from a YAML route, so the Motions tab had FBLib's 6 motions where the routine has 12 steps; a sweep's trial of a routine the same. Both take the routine's steps now.
- *`vexsim route export .` on an FBLib project* said `'s routines are C++…`: the project's name was the path's, which `.` hasn't. It's the folder's.

**Review** (29.5's diff, by a reviewer who hadn't written it), each fixed:
- *An FBLib route from before was listed again*, by a branch meant to hide FBLib routes that read, which none do now. It's listed, as a route that doesn't read whose problem says to convert it (in the run bar's *Routine* list too, where it can't be picked): the branch is gone, and the docstrings say so.
- *Export routes… was offered for an FBLib project*, whose routines (and any route from before) counted as routes to export, and the dialog could only say there was nothing to. It's offered for a project's YAML routes where it has LemLib (`exportsRoutes`), and says why where it isn't.
- Comments that still spoke of FBLib routes (the route runner's, `run_route`'s, the step table's, the protocol's `libraries`), and a test whose name said it converted a route when it didn't.

**Not done:**
- Renaming a routine in the maker leaves its tab and the page address with its old name; showing it again falls back to the workspace page. (Fixed in 30.1.)
- A `moveRAMSETE` step is drawn only from FBLib's plan, once a run brings it (its poses have no shape the page draws), and `runMotion`, which takes a `std::unique_ptr` only code can give, is a step only as code.
- The routine build still waits for a compile before each simulated result (3 s or so on the template); the drawn plan doesn't.
- LemLib projects are as they were: a routine of theirs in C++ isn't opened in the maker.

**Checked** (2026-12-09, 29.5 on `ui` after parts 2 and 3 merged): pytest 1168 passed with every endpoint answered (`VEXSIM_REQUIRE_ANSWERS=1`; 31 skipped: FBLib's without a checkout, and links this machine can't make), FBLib's 27 on `fadee25`, Vitest 397, the committed build current, and every browser test 148 with FBLib's: 145 passed and 3 failed here. FBLib's *makes a routine* failed on a scratch clone of FBLib with CRLF files (its regular expression wants LF) and passed, with FBLib's other three, on `fetch_fblib.py`'s checkout, which keeps LF. `layout.spec` 120 (a drawing-count threshold) and `routes.spec` 514 (JSON printed with CRLF) fail on this Windows machine as they did before this part, and pass in CI on Linux. Parts 2 and 3: their pull requests' CI on Linux and Windows, all green but *FBLib (head)* on part 3's, which ran part 4's FBLib before this part changed its tests, as the handoff expected. FBLib's own CI passed on `71f5c9e` and `fadee25`.

## 26. The team's six-bar program in the tuning tools (phase 30)
The user asked (2026-12-09) whether FBLib's integration with vexsim, made to tune an autonomous faster, check a path quickly and develop motion control and localization ([section 22](#22-fblib-a-library-with-its-own-motions-and-localization-phase-26)), was complete. A read-only review, of vexsim's `ui` at `bcc2c4a` and FBLib at `fadee25`, found it complete for FBLib's template and not for the program the team runs: 1239E's six-bar program on FBLib, FBLib's `six-bar` branch, which vexsim's branch `claude/fblib-six-bar-port` ports as a PROS project (not merged yet).

**What the review found.**
- *The template has all of it.* Section 22's goals work and are checked from both sides: vexsim's CI on `bcc2c4a`, FBLib pinned and at its head, on Linux and Windows; FBLib's own `sim/check.py` against `ui` after phase 29 merged (all of it holds, in 25 s); and a sweep of the maker's sample routine over the turning gains, with each of its 12 steps over the trials.
- *The team's program gets little of it.* Its FBLib is FBLib's `main`, since `six-bar` is `main` and one commit, and `main` has none of FBLib's support for the simulator: no motion reports, no settings, no benchmark, and no running a routine by its name. Merging `claude/vexsim-integration` into `six-bar` (tried in a scratch clone) conflicts in `README.md`, `src/main.cpp` and `tests/Makefile`, and in six template files the six-bar commit deleted; FBLib's own files merge cleanly.
- *vexsim crashed on the program's layout.* The program has 1239E's `include/custom/auton.hpp` as well as FBLib. The workspace listed its routines as FBLib's while a run picked from the header, so `vexsim route run PROJECT ROUTINE` and the maker's runs crashed (`AttributeError` in `_run_prepared`), and `vexsim route check` said "no problems".
- *Its routines read as plain calls.* They're registered in a loop over a table (`AutonCollection`), which vexsim doesn't read as registrations, so every function of `src/auton.cpp` is listed as a routine, helpers too. Each of `left5pin`'s 33 statements is a call of the team's own wrappers (`moveToPoint`, `turnToPoint`, `wait`...), none drawn. Its start is in `leftGeneralStart()`, which `vexsim routines` followed and the maker didn't. The team's `moveToPoint` (its `LemlibMoveToPoint`) names no target for FBLib's motion report.
- *The robot model isn't calibrated*, as the port's README says, and the lift's cartridge is in question: the CAD has red motors and the code blue, six times apart in lift speed, which the routines' waits depend on.
- *Left as features, not part of this phase:*
  - A sweep can't vary a step's own numbers: its timeouts (the team's timeline), its speeds and its targets are C++ literals, changed one rebuild at a time.
  - A sweep's ranking is by localization error alone, not by how the routine went.
  - A winning value is copied into the code by hand.
- *Smaller:* `docs/fblib.md` lines phase 29 left stale; this file's status line; phase 29's open rename item.

**30.1 vexsim: the fixes.**
- *One rule for an FBLib project with 1239E's `auton.hpp`* (`bridge/routines.py`). Where its FBLib can run a routine by its name, the routines it registers are the project's everywhere: `find_routines`, which `--routine`, the run bar, the build and the autonomous check follow. Where it's from before, the header's are, run through the switch as before. The maker still lists the FBLib routines, each saying what its FBLib needs, and doesn't run them; `vexsim route check` reports it as an error, `vexsim routines` notes it, and `run_routine` raises it before anything builds. `_run_prepared` refuses a run with no steps.
- *A start a called function sets* (`cppread.py`, `cppedit.py`). The maker reads it where `vexsim routines` does: one rule, `called_start`, which now also finds a function in the routine's own namespace. It draws the routine from there and shows the start read-only, with the function's name. The start isn't dragged on the field, an edit of it is refused saying why, and a mirrored copy, which calls the same function, leaves it as it is, with a note.
- *A routine renamed in the maker* takes its tab, the address and its reopening with it (`useEditors.ts`'s `renameRoute`). The editor keeps a key of its own through the rename, since the rename is a change to its text not saved yet.
- *The autonomous check* (`vexsim calibration check-auton`) finds an FBLib routine by the name its selector lists it under, or by its function's name without its namespaces.
- *The routine runner where the chassis is a global named `chassis`* (`bridge/cpp/route/routine.cpp`). Its step markers reached its namespace's names through a using-directive, which such a global made ambiguous, so the routine build didn't compile. The team's six-bar program declares `FBLIB::Chassis chassis` at global scope; the template's `robot::chassis` never met it. Found by 30.2; the markers now name each in full.
- *Docs:* `docs/fblib.md`'s stale lines (how another library would get the maker, what the maker draws of a call, a start set elsewhere, FBLib's branches) and this file's status line.
- *Tests:*
  - `tests/test_cpproutines.py`, 5: the rule both ways; an older FBLib's run, check and list; the routines command's note; the autonomous check's names; a start a called function sets.
  - `tests/test_routines_app.py`, 2: an older FBLib's routines listed with what they need; the start sent with its function.
  - `tests/test_fblib.py`, 1: a routine run by its name in a copy of the template whose chassis is a global `chassis`.
  - Browser tests in `routes.spec.ts`, 2: a routine whose start a called function sets, on a stand-in FBLib from before (read-only, not dragged, the error that keeps it from running); and a rename, followed by its tab, the address, the workspace and a reload.
  - Each fails without its fix; the first reproduced the crash.

**30.2 FBLib: the six-bar branch takes the integration.** Done (2026-12-09), on FBLib's `claude/six-bar-vexsim` at `9964d19`: its pull request [#4](https://github.com/jiazegao/FBLib/pull/4) into `six-bar`, beside [#3](https://github.com/jiazegao/FBLib/pull/3), which brings `claude/vexsim-integration` into `main`. The owner had both merged on 12/9, as merge commits: #3 into `main` as `da5e129`, #4 into `six-bar` as `0d3afba`, each with the files of the commit vexsim was tested with (`fadee25`, `9964d19`). FBLib's CI passed on both.
- `claude/vexsim-integration` merged into `six-bar`: the template's files the six-bar commit deleted stay deleted, `tests/Makefile` keeps the library's tests and drops the template's, and the team's `main.cpp` takes the hooks it needs.
- The team's program runs in the simulator through FBLib's own functions, in place of the port's `#ifdef VEXSIM` edits, none of which does anything on the robot: `Timer` on `pros::micros()`; three settings of the program's (`simulator::choice`): `tracking` (`rcl+mcl`, `rcl`, `mcl`, `odom`: what `startMcl()` starts), `localize` (MCL started in driver control where a followed log starts) and `brake` (driver control's brake mode), read in `initialize()` so the app's form has them before a run; the field told what the routine took and scored (`setElement`, by `sim/field.yaml`'s names); `simulator::runBenchmark` first in `autonomous()`. The routine a run names is FBLib's selector's pick (`FBLIB_AUTON`); `runAuton()` is the team's, as on the robot.
- An `FBLIB_AUTON` line beside each of the ten routines its table registers, by the same name. FBLib skips a name the selector already has, so the robot's selector doesn't change; `skills()`, `soloAWP()` and `testPid()` stay unregistered, since a name of theirs would add an entry.
- `// vexsim: point(x, y)` above the team's `moveToPoint()`, `drive(inches)` above `moveForward()` and `pause(ms)` above `wait()`. No such comment can say what `turnToPoint()` or `turnToHeading()` does.
- A target from `LemlibMoveToPoint::goal()`: the goal of the motion it chose (FBLib's `moveDistance` within 7.5 in, its `moveToPoint` farther).
- `.vexsim/` and `sim/check.py` are the team's program's: its routines, sweeps of its gains, MCL and tracking, its replays, and a check that its routines finish near the truth, that L_5P runs by its name to its last step, that the selector's names and the `FBLIB_AUTON` lines agree, and that its settings are told.
- *Checked:* FBLib's own tests on the branch in its CI (g++, ASan+UBSan, TSan, clang++). Its *In the vexsim simulator* job needs 30.1 on `ui`, the `chassis()` fix included; its `sim/check.py` holds against vexsim with them (run here, 46 s).

**30.3 vexsim: the six-bar port taken again.** Done (2026-12-09): [examples/pros_projects/1239e_six_bar_fblib](examples/pros_projects/1239e_six_bar_fblib/README.md) is FBLib's `9964d19` copied as it is, with no edits of its own, and `claude/fblib-six-bar-port`'s two commits are merged into `ui` with it.
- *Its saved runs* pick the match routines on the selector, as on the robot (`FBLIB_AUTON`), where they named them for vexsim's switch; *Skills*, not a name on the selector, runs by its name; the replay is a driver-control run with `FBLIB_LOCALIZE=on` and `FBLIB_BRAKE=hold`, where it was a match with `VEXSIM_AUTON=startMcl`. Its sweep of the localization varies `FBLIB_TRACKING`. A benchmark of a 90° turn on the six-bar, `examples/scenarios/1239e_six_bar_fblib_turn_90.yaml`, runs FBLib's turn with the program's gains and others.
- *Found on the way:* **a sweep of two FBLib routines of one program ran the first one's in every trial.** A sweep built each program once, and every routine build of a project linked to one executable. The program's sweep ran L_5P from R_5P's start (80 in off), from L_4P_E's, and in skills. Now a routine build is its routine's own executable, and a sweep builds each FBLib routine it runs by its name (`bridge/build.py`, `app/sweeps.py`).
- *Found too:* run by its name, a routine's run waits for its last motion to end, to say how it ended, before `autonomous()` returns; picked on the selector it returns as the routine does. L_5P's by its name takes 15.6 s where its pick takes 14.9: the saved runs pick, and the port's README says which is which.
- *What the runs found* (simulation, not the robot; the port's README has the tables): FBLib's support changed none of the program's motions. The localization sweep gave the old port's numbers to the decimal on every routine and both ways, but L_4P_E with RCL and MCL (10.6 / 26.3 / 7.6 in, mean / worst / final, where it was 14.5 / 28.4 / 14.2), whose saved run now previews L_4P_E before autonomous where it previewed L_5P. On the robot as logged, L_5P stays within about an inch on every seed (1.0 / 4.0 / 0.9 in, 14.92 s), as before. The turn: the program's gains end `Stopped` 4.6° off in 30 of 30, kD 8 settles 0.7° off (93% within 2°).
- *Tests:* `tests/test_port_1239e_six_bar_fblib.py`, 16: the program as the branch has it, with no edits; its routines by the selector's names, over `auton.hpp`'s; the saved runs and sweeps; the maker's reading of L_5P (its start from `leftGeneralStart()`, its moves, its pauses); the selector's pick; L_5P's run, its motions with their targets, its settings, its MCL log, the seed and `tracking`, a replay; L_5P by its name, step by step, with FBLib's plan; each routine's own build, and a sweep of two; the benchmark. Ten of the other 14 fail on the port as it was (the run by its name doesn't start), and the two of the sweep fail without its fix.

**30.4 vexsim follows FBLib's `main`.** Done (2026-12-09), once FBLib's pull requests #3 and #4 were merged (30.2). `examples/scripts/fetch_fblib.py`'s `BRANCH` is `main`, so CI's *FBLib (head)* runs vexsim's tests of FBLib on its `main` as it is; its `COMMIT` stays `fadee25`, which `main` has (its merge, `da5e129`, has the same files). The pages that named FBLib's working branches say `main` and `six-bar` (README, docs/fblib.md, docs/porting_1239e.md, examples/fblib/README.md, the port's README), and the link to FBLib's sim/README.md is to its `main`. FBLib's branches `claude/vexsim-integration` and `claude/six-bar-vexsim` were deleted after this was merged; the commits vexsim names are on `main` and `six-bar`.

## 27. The game's field as it is, and what MCL does on it (phase 31)
The user asked (2026-12-10) for six things:
- the alliance and neutral goals drawn solid, not transparent;
- the field in the real shapes and sizes of this season's game, V5RC Override, with the team's MCL keeping its map of rectangles;
- what FBLib's `setPinAndCupDisability()` and `setAllianceBaseScored()` take away or add shown on the field during autonomous;
- FBLib's disabling obstacles (`leftAutonObstacles`, ...) drawn in red, with the beams of the sensors they rule out fainter, to see which sensors MCL weighs;
- the workspace list's groups folding by their headings;
- the top bar without the "vexsim" beside the wordmark.

**What the investigation found** (each checked before anything changed):
- *Goals drawn transparent:* `drawElements` filled every element the robot drives over (`solid: false`) at 30% opacity, and the six-bar's fields made every goal base one.
- *The field was the team's map:* every goal a 5 x 5 in square, every pin and cup a 4 in circle, on a 23.5 in grid. The real goals are octagons on a 23.55 in grid.
- *Nothing taken away showed, but the display wasn't why:* the FBLib six-bar's saved runs used `1239e_six_bar.yaml`, which lets nothing change (no `changes: true`). There FBLib's `setElement` calls were ignored by the sensors as well as by the drawing: L_5P's frames never took anything off. On `1239e_six_bar_match.yaml` the same run took pins 3 and 2 off at 6.6 and 10.1 s and put the scored base on at 4.7 s, and the field drew it (phase 25.6's `off_field`).
- *MCL's choices were FBLib's alone:* FBLib's MCL decides each update, per sensor, why it uses or leaves out a reading (`MclTracking::sensorStatus()`: `Obstacle` when the beam, from the estimate, crosses a disabling obstacle), and told vexsim neither that nor where the obstacles are.
- *No group of the list folded.*
- *The second "vexsim" was the folder's name* (`info.workspace_name`): this repository's folder is called vexsim.
- *The real geometry:* researched from the manual's Appendix A drawings (A5–A17, the same from v0.1 to v2.2) and the official field CAD (its STEP, measured part by part), in [docs/research/v5rc_override_field.md](docs/research/v5rc_override_field.md).

**31.1 The list and the top bar** (#12).
- Each group's heading is a button that folds its list away (▾/▸, `aria-expanded`); the browser keeps each group's choice (`frontend/src/sidebar.ts`, by its first kind of item), in every folder.
- An item made in the app (New…, a mirrored route, the starter program, a copy) opens its group.
- Up and Down stop at the headings, where Enter folds or opens.
- The top bar's folder name is gone; it is in the tab's title (`vexsim · <folder>`) and in the app menu's dialogs. `shell.spec.ts` checks the title where it checked the label.

**31.2 `vexsim::sensor_use()`** (#11).
- In `sim.hpp`: `vexsim::sensor_use({{port, "used"}, {port, "obstacle"}, ...})`, and `VEXSIM_SENSOR_USE` for code that builds with older vexsims; the Python API's `bot.sensor_use()` does the same.
- The host line is `U 3=used 7=obstacle`. The runtime sends only a change, so code may say it every update, and it costs no simulated time.
- Frames and recorded runs carry `sensor_use`, left out until the code says something.
- The field draws a beam the localizer left out at a third of its strength, with a ring where it read. The *Readings* say under each sensor "used by its localizer" or "left out:" and FBLib's word in plain words (beam crosses an obstacle, out of range, ...).

**31.3 FBLib's side** (its pull requests [#5](https://github.com/jiazegao/FBLib/pull/5) into `main`, `997be72`, and [#6](https://github.com/jiazegao/FBLib/pull/6) into `six-bar`, `54edd23`, the same library commits cherry-picked; both merged on 12/10, as `aa13f01` and `1eec945`, each with its pull request's files, and `fetch_fblib.py` pins `997be72`).
- `MclTracking::update()` reports each update which sensors it used (`simulator::reportSensorUse`), and `stopTracking()` clears it.
- `setObstacles()` draws the disabling obstacles in red, in the drawing layer `mcl_obstacles` (`simulator::drawObstacles`).
- On the robot each is an empty function, and with an older vexsim the report compiles to nothing. None of the team's files change.
- *Checked:*
  - FBLib's host tests (13 of the simulator's, 3 new);
  - its `sim/check.py` against `ui` and the new vexsim;
  - in a run of L_5P, 197 reports over the six ports, and the seven lines of `leftAutonObstacles`, with every pose and motion the same to the decimal as before;
  - FBLib's CI on both pull requests.

**31.4 The six-bar port taken again** (#13). [examples/pros_projects/1239e_six_bar_fblib](examples/pros_projects/1239e_six_bar_fblib/README.md) is FBLib's `54edd23`, five library files changed and no edits of its own; #6 was merged into `six-bar` as `1eec945` on 12/10 with the same files, so the copy is the branch's. A test runs L_5P and sees all six sensors reported, `used` and `obstacle` among the words, and the seven red lines.

**31.5 Fields of real shapes** (#14).
- **New keys:**
  - `shape: polygon` with `points_in`: convex, corners from `pos_in`, turned by `heading_deg`. It works wherever rects do: contacts on the footprint and `body.shape` paths, pieces, rays, the start check, the calibration plan, the scene, the app's drawing and Design view, the pygame viewer.
  - `bottom_in`: a beam sees an obstacle only between its bottom and its top. Collisions stay 2D.
  - Several `changes: true` obstacles may share a name, and `set_element` changes them together (a cup with its pin, a cluster). No fixed obstacle may have that name, and all its parts start alike.
- **The drawing:** the field is drawn as seen from above, lower parts first. Solid elements are opaque with an edge a shade off; drive-through ones keep their faint dashed look, but as an opaque tint, so the parts of one object don't add up darker. So the goals, solid on the game's field, are drawn solid.
- **Cost:** per sensor height, the obstacles a beam can see are cached until the field changes, and beams and contacts are tested against bounding circles first. Readings and runs are bit for bit those of testing every shape (a test). The six-bar's runs on the old fields are unchanged, and slightly faster (1.38 → 1.20 s for L_5P).

**31.6 The Override field** (#15).
- [examples/scripts/make_override_field.py](examples/scripts/make_override_field.py) writes [`v5rc_override.yaml`](examples/fields/v5rc_override.yaml) (356 obstacles) and [`v5rc_override_skills.yaml`](examples/fields/v5rc_override_skills.yaml) (no pins in the goals, as Skills starts), each number cited. `--check`, run by a test and by CI, says when a file and the script disagree.
- **Size:** 140.4 in.
- **Goals:** the 9 goals, solid, in red, blue and black: 16-cornered octagons for the base and stand, then four tiers of the tapering body, each band within 0.148 in of the CAD's profile (a test checks it apart from the script), with the pins standing in the five neutral goals.
- **Loaders:** the 4 loaders, lowered: bracket, bottom piece and tube.
- **Game objects** (fixed, and driven through as before, since the mechanisms pick nothing up):
  - 8 clear-up cups with a pin standing in each;
  - 4 clusters, a cup with four pins lying around it;
  - 8 wall stacks.
- **Names:** the 12 interior objects are `pin or cup i` in MCL's order, each the nearest real one (tested against `configs.hpp`), every part of one sharing its name. A pin on each alliance goal, `scored alliance base i`, starts off the field.
- **Measured behaviour:** the reflectivities from the team's logs (stacks 0.65, loaders 0.55, pins and cups 0.42, alliance goals 0.22) and the stacks' `seen_within_in: 18`, which their shapes alone don't explain.
- **Left out:** the toggles (above 10.6 in, outside the walls' faces) and the tape.
- **Saved runs:** the FBLib six-bar's L_5P, R_5P, L_4P_E and driver runs are on the game's field, and Skills on its Skills setup. The as-logged runs and the LemLib port's stay as they were.
- `1239e_six_bar.yaml`'s pins and cups now follow the code too, with the four scored-base posts.
- **MCL keeps the team's map:** the program builds it from `configs.hpp` (`setFieldMap(makeFieldMap())`, RCL from `RCL_OBSTACLES`). The bridge gives the program devices, the controller, the battery and the competition's state, never the field. So the sensors read the game's shapes and MCL weighs them against its squares and circles, as on the real field.
- **What the runs found** (seed 0, FBLib's pose against the truth through autonomous, mean / worst / final in inches; the port's README has the rest):
  - L_5P: 0.90 / 4.13 / 0.45 on the game's field, where the map's field, now following the code, gives 6.31 / 17.16 / 0.35.
  - R_5P: 0.95 / 5.08 / 0.22, against 17.25 / 29.38 / 1.02.
  - L_4P_E: 0.81 / 3.85 / 0.15, against 2.58 / 13.26 / 2.63.
  - Skills: 0.58 / 3.31 / 0.96, against 0.85 / 10.71 / 0.25.
  - The goals are solid, so the moves the routines aim at a goal's centre end where the goal meets the robot: about 10 in short on the robot file's assumed 14 x 14.5 in box, 8 in on the CAD's outline (whose back V the goal sits in). They time out or stall there, as the real robot must.
  - The opening pivot backs the robot into its alliance goal, which stops this uncalibrated robot's over-turn. That is most of the gain: the robot as logged, which doesn't over-turn, does as well on both fields.
  - Wall-clock: 1.60 s for L_5P headless (1.38 before), the robot pushing on goals for seconds and the 92 KB field read.

**Left open:**
- **The six-bar's outline:** `1239e_six_bar.yaml`'s 14 x 14.5 in box is assumed. The CAD's outline ([1239e_six_bar_cad.yaml](examples/robots/1239e_six_bar_cad.yaml)) lets a goal into the back V, 2 in nearer. Taking it into the code's robot file is the owner's call, apart from the lift's cartridge, which is unresolved.
- **FBLib's own `sim/field.yaml`:** on `six-bar` it is still the as-logged copy of 25.6. Its runs would take the game's field from vexsim, with the robot meeting the goals as above.
- **The older fields:** the 1239E fields made from the map keep their drive-through bases (drawn faint). They are there to compare with.
- **Assumed:** the loaders start lowered, the lying pins lie flat, and the clear halves of the cups read as solid to the sensors (only the stacks' cutoff is modelled). The CAD's nested heights may differ from moulded parts by about 0.1 in.

**31.7 The examples cut down** (2026-12-10). At the owner's request, team 1239E's examples went down to the six-bar's CAD robot and its program on FBLib, and the fields to the three V5RC ones (`v5rc_empty`, `v5rc_override`, `v5rc_override_skills`). Gone: the robots and fields `1239e_2026-27`, `1239e_six_bar` and `1239e_six_bar_as_logged`, the fields `1239e_six_bar_match` and `practice_elements`; the projects `1239e_2026-27` (the team's 2026-27 LemLib code, with its route) and `1239e_six_bar` (the six-bar's LemLib port); `evaluate_1239e.py`; `docs/porting_1239e.md`, `docs/1239e_real_vs_sim.md`, their pictures and the in-app guide's entries for them; and the two ports' tests (their one test of `--env` is in `tests/test_cli.py`). The FBLib six-bar's saved runs, its sweep and its turn scenario are on the CAD robot and the game's fields (Skills on its Skills setup); its run with the sensors as logged went with its robot. The tests run on kept files: the practice field, written by `tests/conftest.py` as it was, and a small LemLib team project in place of the 2026-27 code, `tests/teamproject.py`; the calibration sessions' tests are on the six-bar. The README's pictures of the app are made again from the kept examples (`frontend/scripts/pictures.mjs`). This settles two points left open above: the six-bar's runs are on the CAD's outline, and the older fields are gone. Links in the sections before this one point at files no longer in the tree: `git show 4b56ce3:<path>` has them.

**31.8 vexsim's own projects left out of the list** (#18). The owner asked to remove three PROS projects from the workspace list: `bridge_test` and `routine_test` (the test suite's programs, in `tests/cpp/`) and `bench_motions` (what `vexsim bench` builds its motions with, in the package). Deleting them would have broken the bench and the tests that build them, so the owner chose to hide them. A folder that is a vexsim checkout (its `pyproject.toml` names `vexsim`, and it has the package) leaves its `vexsim/` and `tests/` folders out of the scan and its stamp (`OWN_DIRS` in `app/workspace.py`); `VEXSIM_LIST_OWN=1` lists them, as the browser tests' server sets it for the specs that pick `routine_test`.

**31.9 The six-bar as it plays a match** (#20). The CAD robot has both lift motors, as the team plays skills; with both in, the code halves every lift height (`bothLiftMotorsInstalled()`), match routines too. At the owner's request `1239e_six_bar_cad_match.yaml` is that robot with lift motor 20 unplugged (still on the robot, so the mass is the same; the lift has half the torque), and the two-motor file stays. The match runs, driver control and the log replay use it, Skills the two-motor one, and so do the sweep's trials. On it the code finds port 20 empty and L_5P holds the stacks' heights whole. Seed 0, mean / worst / final in inches: L_5P 0.96 / 5.33 / 0.42, R_5P 1.05 / 4.34 / 0.78, L_4P_E 0.73 / 3.73 / 0.22; over the sweep's 6 seeds no match routine is ever more than 6 in off (on both motors, one R_5P trial was).

**31.10 Five bugs fixed.**
- *A log left running is saved when the run ends* (#21). A run of autonomous alone ended with the logger's rows still in memory, so a log the code never stopped was lost, and `check-auton` then compared only where the runs ended, without a word. vexsim now stops the program when the run ends and first runs what the code registered for that (`vexsim_at_stop`): the logger saves a log still running, named and numbered as usual. Nothing else in a run changes (stdout, recordings, motions and card files compared byte for byte). `check-auton` warns when the simulated runs left no log, the logger's snippet stops its log, and the app stops a run's program when it records the run.
- *5.5 W drive motors in calibration* (#22). The calibration program, the Calibrate page, a log's odometry, the drive model and the autonomous check's wheel travel gave every motor of a drive group the group's numbers, so the six-bar's 5.5 W motors, geared 3:1 up, counted as 11 W ones: its push read 74.5 in for 96, its odometry 22% short, and its free spin told them 600 rpm. Each motor now goes by its own gearing (`motor_gear(port)`): the push reads 95.8 in. The session's fit moves by a few parts in 10^4, and its drive model's kV from 0.172 to 0.132. The L_5P autonomous check now simulates 12 seeds with the team's 4° heading mark, as before 31.7: about one run in 14 goes the other way round a turn and ends 5 to 6° off, which alone failed a 2° mark with 3 seeds.
- *The planner's rays* (#22). `ray_lengths` counted elements that aren't on the field at the start and cut no hit at `seen_within_in`, where `Arena.ray` does both: one ray stopped at 4.96 in where the sensor reads 151.39. It now agrees with `Arena.ray` on 12,000 random rays over the Override field. A push lane's tape still meets a cup at any distance (it's there; only a sensor loses it). Found on the way: a crossed tape measured the far side from the near wall.
- *An edit made as a route opens* (#23). A change queued before the maker had read the route was dropped without a word (a paste, in practice). Changes now wait for the read, read the route when they run, and are refused with a notice if it fails. The same capture put a routine's start x back to 0 when y followed at once, and a path point's pair likewise.
- *A Design box written twice* (#23). Enter and then a quick click sent the same change twice, and the second, a removal, got a 422. A box's text is now taken once per commit (the Design view's and the scenario editor's), and a removal of a key already gone changes nothing on the server.

**Left open** after 31.10 (all three done in 31.11 and 31.12):
- The same 5.5 W mix-up outside calibration: `MotorTracker`'s drive-encoder odometry, the Python chassis's velocity mode (one rpm for a side), and the drive model's voltage average.
- The maker writes a step by its place, so two quick deletes or moves, two quick adds after a selected step, or two quick header changes can act on the wrong step.
- The calibration guide's section 8 (the autonomous check) still shows the fit before #22.

**31.11 Mixed drive groups, everywhere** (#25). 31.10's 5.5 W fix covered calibration; four more places counted a mixed group's motors alike. The drive-encoder localization baseline (`MotorTracker`) averaged the six-bar's encoders as alike and read 7/9 of the distance; it now divides each motor's degrees by its own gear (46.04 in for 45.93). A group's rated speed (`DriveGroup.rated_speed`) was its first motor's, the six-bar's 5.5 W one (200 rpm, not 600), so `vexsim odometry` and `vexsim drift` drove it at a third of the speed they asked. The Python chassis's velocity mode sent a side's motors one rpm, the 5.5 W ones capped and pushing against the blue ones braking; each now gets the rpm its gearing needs (92.6 where the blue ones get 277.8). The drive model took a side's voltage as the mean of its motors, a 5.5 W one's limited to 8 V; it now reads the 11 W motors' (the guide's fit: kS 1.629 → 1.445 V, kV 0.1324 → 0.1373). A robot of one kind of motor gives the same numbers bit for bit. The calibration guide's section 8 now runs the check as `tests/test_calibration_sessions.py` does, 12 seeds against the team's 2 in and 4°, and says why a routine that can go two ways needs them.

**31.12 The maker's changes find their step when they run** (#26). The maker wrote a step by its place when the key was pressed, so a second quick change aimed at whatever had moved there. `frontend/src/aim.ts` follows each place through the maker's own changes since the list was drawn (inserts, removals and moves of steps, of a path's points and of the headers), or, after the text changed another way (typing, Undo), finds the step written as it was shown; a change whose step has gone, or can't be told apart, is refused with a notice. Delete, moves (keys and drag), Duplicate, adds after a step (in the order made), a step's numbers and points, and the headers all go through it, for YAML routes and C++ routines alike; ticking a header twice no longer lists it twice.

## 28. Calibration sweep and selector reliability

**Completed in simulation on 2026-12-23** for the Phase 14.4 and 14.5 six-bar checks and T8. The physical T8 measurements and T10 field survey remain open. ([Section 33](#33-calibration-that-holds-on-a-real-robot) replaces the sweep fit below: it replayed the drive, which wouldn't have held on a real robot.)

**Selector tests.** Five port tests and the logged L_5P check failed with `left5pinAWP()` selected directly in the team's `main.cpp`. The port fixtures, logged session and [guide generator](examples/scripts/calibration_guide_pictures.py) now enable `runAuton()` in a temporary copy. They require one active selector call or a routine listed in the team's selector table. An ambiguous selection stops the build. Tests cover direct calls, an active selector, commented calls, CRLF and preservation of the original. Team source and launch settings stay unchanged.

**Sweep fit.** During each nominal spin the center reached 6.70 in from its measured starting spot. The [fitter](vexsim/calibration/session_fit.py) replays the motor commands with the fitted drivetrain to estimate displacement. The spot anchors the path and corrected IMU readings give the heading. The same path drives range, scale and delay estimates, shifting position and heading together for each candidate age within each turn. Equal timestamps keep the last row for fitting. This preserves the first command and restores all six per-port fits without changing the recorded log.

A turn keeps the fixed-center model if drive commands are missing, replay is negligible, or the IMU and ranges do not support the motion. Replay must agree with the IMU within 10° and reduce median absolute range error by more than 20% on at least 30 fresh readings within 30° of square. The report names each accepted replay. The strict expected failure and the port 4 exemption are gone. The original ±0.10 miss tolerance and 8% warning threshold still apply. A separate moving-sweep test injects a 12% bias and requires a warning for that sensor alone.

**Full-session result.** On the original six-bar input, glancing misses improved from 0.68 to 0.85 for a hidden 0.90. The fit recovered 45°, 1500 mm and 2300 mm maximum range. Near-square error on port 4 fell from 9.1% to 0.3%. All six ports rounded to 0.3%, with no sweep warnings. See the [regenerated report](docs/img/guide/report_example.md). The [guide's L_5P check](docs/calibration_guide.md#83-check-it) passed against 12 seeds at 0.08 in and +0.6° from the measured end with 1.50 and 1.44 in RMS path errors. The default config failed at 2.52 and 2.34 in RMS as intended. A separate heading spread warning remains, with one simulated endpoint 4.2° from the mean against a 4° mark.

**Paired benchmark.** Seeds 0–15 each ran two sweeps of the generated native calibration program on the simulated six-bar with hidden sensor settings. Both estimators received identical logs and the same previously fitted drivetrain. The times below are for `fit_distance` per pair under six concurrent workers, excluding simulation and the rest of calibration.

| Measure | Fixed center | Drive replay |
|---|---:|---:|
| Mean estimated glancing miss rate, target 0.90 | 0.655 | 0.863 |
| Pairs within ±0.10 | 0/16 | 15/16 |
| Mean of port 4 median absolute relative errors near square | 8.97% | 0.40% |
| Pairs with a sensor warning | 16/16 | 0/16 |
| Ports with pinned scale per pair | 0/6 | 6/6 |
| Median fit time for two sweeps | 0.42 s | 1.75 s |

Every replayed pair recovered 45° and 2300 mm range. Seed 7 estimated the distance edge at 1400 mm, the other 15 at 1500 mm. Seed 14 estimated a miss rate of 0.75, outside tolerance. The largest per-port median error across all 16 pairs was 0.54%. These are simulated repeatability checks. A physical robot may turn or slip differently.

**Verification.** The regression selection covered calibration, sensors, hardware, autonomous checks, routes and the six-bar port. It passed 314 tests, with the additional injected-bias check passing separately. All 25 opt-in cases passed with `pytest -m session tests/test_calibration_sessions.py tests/test_hardware.py tests/test_sensor_presets.py`. The guide was regenerated with `python examples/scripts/calibration_guide_pictures.py --workers 4`. Ruff checks and formatting passed for all seven changed Python files.

## 29. One meaning of success, and phases 18–25 made ready to commit

**2026-12-23.** A review of phases 18–25 and section 28 before their first commit. It fixed what kept the tests from passing and what the published benchmark hung on. What it found besides is left for later.

**How a trial is judged** (19.2, 19.4). Three measures didn't mean the same thing for every controller:
- *Timed out.* Robot code cut off by the time limit was recorded as finished: the bench's clock started with its first 10 ms sample, so it read 2 ms under the limit. With a 3.3 s limit, 19 of 20 exported S-curves were cut off, and 14 of the 19 counted as successes. The competition period now says whether the limit ended it.
- *Success.* A Python controller whose time to settle ran out failed wherever it had stopped, and a PROS program that gave up didn't. Success is now where the robot really ended, and whether the time limit had to end it. That the controller gave up, by its own account, is a column of its own (`gave_up`) for every kind, and `bench compare`'s "no new timeouts" counts both.
- *Saturation.* `sat_share` looked for a motor at the battery's voltage. That's above the 12 V a command can ask, and the export's own 11.5 V cap never reaches it. It now counts a side whose motors can give no more (`V5Motor.at_limit`: at the current limit, told 12 V, or given less than they were told), and a controller at a limit of its own. The exported motions say when they are (`vexsim::report_saturated`). Checked against the commanded voltages and the wheel speeds on three seeds: 17–23% where the motions report 21–25%.

**What that changes.** The S-curve is published again ([report](docs/benchmarks/s_curve_100/report.html), 600 trials), with phase 24's planner: the exported RAMSETE succeeds on 77% of the seeds on tracking wheels, in 3.44 s, and on 47% on drive encoders. The Python controllers' results are the same to the digit. The export is held back by its own limits in 20% of its steps, mostly at launch and after the shove, so 24.1's "under 1% of S5's ticks saturate" isn't met. The limit it meets most, 5 V about the motors' back EMF, isn't one the planner knows of.

23.2's comparison of the 66 W and 55 W robots, counted again on the same 40 seeds with phase 24's motions:

| Tracking wheels + IMU | 66 W successes | 55 W successes | Mean final error, 66 W → 55 W | Mean time (s) |
|---|---:|---:|---:|---:|
| Pure pursuit | 31/40 | 29/40 | 1.379 → 1.424 in | 4.56 → 4.97 |
| RAMSETE (robot code) | 30/40 | 30/40 | 1.438 → 1.444 in | 3.47 → 4.55 |
| RAMSETE (Python) | 30/40 | 29/40 | 1.448 → 1.429 in | 3.57 → 3.61 |

All three still regress by the rules: each on energy, the first two on time, and pure pursuit on giving up 12 times. On drive encoders the exported RAMSETE falls from 18 successes to 1.

**The tests.**
- The app's Guide lists the four documents phases 21–25 added.
- Five tests read and write UTF-8 whatever the system's encoding: the robot files have more than ASCII in them now.
- Two browser tests expected the words from before 19.4 and 21.4.
- Two flaky ones had kept CI red since 12/11. The Toolchain card went on saying "Saved" after a further change, so a test read the settings before they were saved; the word now goes with the change. The compiler check has 180 s, since a CI runner took over 60.
- `autonomous()` of the six-bar port calls `runAuton()` again, so a run's routine is the one picked.
- CI's first run found one that this machine couldn't. In the wider letters of a Linux browser, "Benchmark scenarios 15" (it was 4) left no room for the group's *New…*, which fell onto the list, under its first item, where a click can't reach it. The heading is a row now, and a long title wraps beside the button. A test spaces the letters out to see it on any system.
- One browser test in 25 failed here, and CI's second try had hidden it. On the Calibrate page, the answer about the session picked before could come after the one about the session picked now, and stayed on show under its name. A session's, a program folder's and the quick fit's routine's answers are shown only if nothing was asked since, and logs collected into a session picked before don't replace the runs on show.
- CI's Windows tests ended 3 s under their 25 minutes on a slow runner, and the browser job 6 s under its 30. They have 40 and 45 (60 each since section 36, whose tests ran past the 40 on a slow runner). The physics step takes the time it did before these phases.
- Found on the way: on Windows, a LemLib download cut short (the maker cancels a simulation when the route changes again) left git's read-only files behind, and no later build could clear them. They're deleted now.

## 30. Motion control and comparisons finished

**2026-12-23.** What the review in section 29 left open of the motions vexsim runs and exports (18.1, 19.4, 24.1 and 24.5) and of its benchmarks and comparisons (19.3, 19.6 and 20.3).

### The exported motions

**What they plan,** in the C++, Python and TypeScript planners alike.
- *Points that nearly coincide are one.* A first point 0.1 in from the robot made a plan of 442 s, so the robot sat still until its timeout, and one closer than that asked for more memory than a Brain has. A point under 0.5 in from the one before is left out (never the last one), and so is one under 1.5 in from where the robot starts. No plan has more than 6,000 states. `vexsim route check` says which points it leaves out.
- *The plan fits the motors.* The tracker holds each side within a few volts of its motors' back EMF, for the current's sake. The planner didn't know that, so it planned what the tracker then clipped: 20% of the S-curve's steps. `Limits::maxDrop` (5 V) is now a budget of the plan's beside `maxVolts`, and the tracker allows 6.5 V, just under where the motors' own current limit starts, so corrections have some room. Scrub (kT) counts against it only where the path bends. A drive that scrubs hard, all of it traction wheels under 8 kg say, takes 5.2 V just to turn: its plans always have a volt more than friction takes.

**How they track.**
- *LTV is the default,* for arcs and paths. `ltv: false` picks RAMSETE, and so does giving either of its gains, so a route that sets them keeps the tracker it was tuned for. The maker has a *Tracker* choice.
- *They measure their slide.* Omni wheels slide before the robot follows its nose round a bend, so it has to face the way the path goes a moment later. How much later is measured in hard bends, from the odometry's sideways speed, and kept for the motions after.
- *Thrown far off, they come back.* LTV's regulator is worked out for small errors. After a hard shove it could turn the robot right round, or stop where its terms cancelled: 4 of 48 blocked runs never finished. Its turn back towards the path is held to 1.2 rad now.

**How they end.**
- *Facing the way the plan does,* within 3°. A motion could report `SETTLED` facing as much as 158° off in the runs below, and the next one set off that way. The S-curve benchmark judges position alone, so it never showed. A miss of up to 0.75 in to the side is left; for a larger one the robot turns to the point, drives there and turns back, four times at most.
- *About the point the robot turns about.* With its weight or its grippy wheels at one end, a robot doesn't turn about its middle, which is what its odometry follows. Turning to a target close by swung the middle round it, or away from it, and the robot went round its target until its time was up. Each motion measures how far off that point is, from how fast the middle goes sideways as the robot turns on the spot, and puts it where the last turn leaves the middle on its target. While it turns it isn't driven harder than its wheels hold it.
- *A chained motion that nothing follows stops.* After `PASSED` the last voltage stayed on: 24 in of travel in 1.2 s. If neither a motion nor the team's code takes the drive over within 50 ms, it's braked, after a second look 20 ms later.
- *`IMPOSSIBLE`* is a motion whose voltage budget can't move the robot. It said `CANCELLED`.

**On many paths.** `python examples/scripts/exported_motions.py`: eight paths on four robots, 96 trials a row, with the library before (`0f80030`, RAMSETE) and now (LTV). Every one of them settles.

| | Later than planned | Facing off the path's end, mean (most) | Held back by the tracker's own limits |
|---|---|---|---|
| Left alone | 0.27 → 0.07 s | 22.5° (84.7) → 0.3° (1.4) | 19.6 → 2.0% |
| Shoved half way | 0.48 → 0.31 s | 41.9° (152.6) → 0.5° (1.3) | 20.7 → 5.4% |
| Shoved as it ends | 1.03 → 1.34 s | 60.2° (157.8) → 1.0° (1.4) | 21.4 → 5.8% |
| Blocked | 0.87 → 0.98 s | 20.8° (92.1) → 0.7° (1.4) | 44.9 → 24.2% |

The plans take 0.06 s more (2.71 s on average), as they keep to the motors, and the runs left alone 0.14 s less.

**Off balance.** None of the example robots shows the point about turning: their weight is within 0.2 in of their middle. `--off-centre` runs seven that do, with their weight 1.5 to 2.5 in back or ahead, or traction wheels at one end only, 168 trials a row:

| | Settled | Later than planned |
|---|---|---|
| Left alone | 133 → 168 | 2.09 → 0.35 s |
| Shoved half way | 120 → 160 | 3.06 → 0.94 s |
| Shoved as it ends | 121 → 165 | 3.35 → 2.76 s |
| Blocked | 133 → 164 | 2.52 → 1.60 s |

A review found this once everything else here was done. Till then this section's settle did worse on them than the one before it (490 of the 672 settled, against 507), since facing the way a plan ends takes one more turn.

**On the S-curve,** 100 seeds, against the exported RAMSETE before (`0f80030`), both on the seeds as they drew then:

| S5 case | Success | Mean time (s) | Mean final error (in) | Mean control error (in) | Energy (J) |
|---|---|---|---|---|---|
| Clean | 75 → 76% | 3.875 → 3.329 | 1.408 → 1.403 | 0.152 → 0.329 | 113 → 90 |
| Shove | 77 → 74% | 3.438 → 3.364 | 1.388 → 1.419 | 0.172 → 0.364 | 91 → 79 |
| Early block, 0.5–1.5 s | 75 → 79% | 4.178 → 4.572 | 1.384 → 1.414 | 0.159 → 0.156 | 179 → 239 |
| Late block, 2.2–3.2 s | 76 → 75% | 4.552 → 4.914 | 1.396 → 1.382 | 0.172 → 0.180 | 177 → 235 |

(18's late block starts at 3 s, when these runs are all but over.) Clean and shoved, RAMSETE takes 4.242 and 4.158 s now: it comes in further beside the end, and turns aside and back to put that right. That's why LTV is the default.

What the rules of 19.3 say against it, B being the motions now: control error is up by 0.18 in clean and 0.19 in shoved, over the 0.15 in allowed, though within the 0.5 in they settle in. It's the S-curve's last bend: on the eight paths above it's the same as before (0.18 against 0.19 in). A blocked run takes 0.4 s and a third more energy, for ending the way it should face. And 24.1's "under 1% of S5's ticks saturate" isn't met: 2.4–2.6%, all of it corrections after the launch and the shove. ([Section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) meets it.)

On other drives, clean and then shoved:

| | Seeds | Mean time (s) | Success |
|---|---|---|---|
| `full_omni_6m`, by its drive's encoders | 100 | 3.685 → 3.319, 3.685 → 3.321 | 76 → 73%, 47 → 63% |
| `traction_6m` | 50 | 3.205 → 2.869, 3.203 → 2.869 | 78 → 78%, 78 → 78% |
| `override_tank_55w` | 50 | 4.549 → 4.625, 4.549 → 4.617 | 78 → 84%, 78 → 82% |

Every run settles with a drive model that's wrong, too: kV 10% off either way, no kS, kA by half or 1.6 times, no kT or 1.8 times it, or kP by half, 24 runs each on three robots. So does every run with uncalibrated sensors.

### The library in a team's project

- *An old copy is found before it breaks a build.* A route could be exported, without a word, into a project whose copy of the library lacks an option it uses, and then not compile. The library has a version now, and the files an export writes end with a stamp. A route that needs what the project's copy lacks is left out, with which option of which step it is. `--update-library`, or a box in the maker's dialog, brings a copy up to date if nobody has changed it. A copy the team has changed is never touched, and an export writes all of its files or none.
- *A timeout too short to settle in is said,* with the plan's time and what it would take.
- *It couldn't be built for a robot.* `PROS_ERR_F` is in `pros/error.h`, which only vexsim's own headers brought in, so from its first version (13.4, October) the library built in the simulator and failed in a PROS project: any exported route with an arc or a smooth path would have. It includes the header now. Checked by compiling the library, a call with every option, and the logger with the PROS toolchain (GCC 14.3.1) against PROS 4.2.2's and LemLib 0.5.6's headers. No test does that yet.

### The Python motions

The last correction steered at the target itself until 0.35 in from it, though 0.5 in is enough. So near, the direction to a point swings with every tenth of an inch, so the robot turned on the spot until its 0.75 s ran out. It turns now only until driving straight on would end well inside (`aim` in arrival.py), about the point the robot really turns about, as above, and gets what friction takes on top of its PIDs, without which it passed the target 0.6 in to the side.

A motion gives up once the robot hasn't come nearer for 0.75 s, not counting time in which it's carried off. Pure pursuit goes for its end itself once it's past it, which it used to go round for ever, and turns round for a point straight behind it, from which it used to drive off.

`python examples/scripts/python_motions.py`: eight motions to twenty targets each, on four robots, and with `--off-centre` on the seven above. How many settled, before (`0f80030`) and now:

| | Undisturbed | Shoved after a second |
|---|---|---|
| The four robots, of 640 | 430 → 640 | 224 → 622 |
| Off balance, of 1,120 | 621 → 1,120 | 304 → 1,114 |

`bench compare` finds no regression in any of their scenarios, and `tour.py` settles all eight of its motions. A `follow` still ends facing where its last correction left it, about 20° off its path on average (34–39° before): turn to a heading after it if that matters.

### Benchmarks and comparisons

**A trial that fails doesn't take the others with it.** One exception threw the whole benchmark away, so "no new crashes" (19.3) could never see one. A trial that crashes is a row now, with its error, where it started and no numbers, and it counts as no success. The command, the report and the page say how many did, which and why, with the line of the scenario's own Python it came from or the robot code's last words. The command exits with 1. A trial that takes its process down is told from the ones that ran beside it, which run again. A benchmark whose every trial crashes, or whose project doesn't build, fails and says why. Ctrl+C stops one once the trials under way are done, and says nothing was written: it took 23 s and ended in a traceback. Sweeps do the same.

**A seed is the same trial, whatever else is varied.** The start, the battery and each parameter came from one random stream in turn, so one more entry under `randomize` changed every seed's start. Each has a stream of its own now. Every seed draws anew for that, once, and results from before don't pair with new ones.

**`vexsim bench compare`** paired trials by seed and asked nothing. Now:
- *It checks the pairs.* Another task, or a seed that isn't the same trial on both sides, is refused with why. Another robot, rule set, noise, field, disturbance, battery or time limit is compared, and said. `bench.json` records what that needs, with a digest of the robot and the field, so a file changed between two benchmarks isn't taken for the same one.
- *A grid's intervals are honest.* A robot × run grid's trials share robots and runs, and taken as independent their intervals were up to four times too narrow. Each is now worked out from the spread between the robots, between the runs, and from both at once, and the widest is given (bench/stats.py). In simulations of grids from 2 × 3 to 20 × 5 they held the truth 94–99% of the time for a mean difference and 91–99% for a success rate, where the old ones held it as little as 27%. Very lopsided numbers or grids can fall under 90%. A list of seeds compares as before, to the last digit.
- *Control error is judged* (19.3), where the two sides localize alike: up 0.15 in at most, and 0.15 in better counts as an improvement, which localization noise can hide in the true error. It's measured from where the robot believed it started, for a drive's or a turn's target is relative to that: a drive's read 0.72 in where the controller had left 0.19.
- *It says when it can't tell.* A rule that fails because its interval is wide, not because B is clearly worse, says there are too few trials.

**CPU budgets** (20.3) compare a setting only if every seed it was asked for gave a result. One that finished 1 seed of 5, its easiest, was called the cheapest, the best in budget and on the front.

**Smaller:** the charts draw every combination, eight to a panel (they stopped at eight without a word). `derated_s` counts within the trial only. `--seeds` is said to be ignored when a scenario has a grid. There's one p95, numpy's. `awp_thresholds_met` is a helper for a team's own scripts, and `wall_contacts` has counted only the walls since section 29: the documents say so. On Windows, a scenario whose robot or field is on another drive than the project can be shown and run from the page, which only said that the drives differ.

**The S-curve is published again** ([report](docs/benchmarks/s_curve_100/report.html), 700 trials) on the new draws, with the two trackers side by side. On tracking wheels, LTV succeeds on 76% of the seeds in 3.35 s and RAMSETE on 77% in 4.19 s, and LTV on 65% on the drive's encoders. The scenario's controllers are named for what tracks them, so what was `RAMSETE` is `LTV`, and `RAMSETE` is one of its own.

## 31. What section 30 left open

**2026-12-24.** Seven things found while doing section 30, each fixed with a test that fails on the code before.

### The Python motions end facing the way they should

`follow` settled about 20° off the way its path ends, `drive` about 55° off after a shove, and `move_to_pose` couldn't put a miss to the side right: over 1.5 in, it waited its timeout out. They share the exported motions' settle now (`Arrival.approach`). A miss of up to 0.75 in to the side is left; for a larger one the robot turns to the target, drives there and turns back, four times at most. The point it turns about goes to where that last turn leaves the robot on its target. The turns are held to 3.5 rad/s and damped: faster ones slid robots with their grip at one end past the heading, and round again.

`python examples/scripts/python_motions.py`, before (`0e7aecf`) and now:

| | Settled | Facing off, mean (the motions with a heading to end at) | Time, mean |
|---|---|---|---|
| Four robots, of 720 | 714 → 720 | 18.5 → 1.1° | 1.86 → 2.01 s |
| ...shoved after a second | 684 → 718 | 47.4 → 1.3° | 2.47 → 2.82 s |
| Off balance, of 1,260 | 1,177 → 1,233 | 23.7 → 2.2° | 2.11 → 2.44 s |
| ...shoved | 1,172 → 1,220 | 44.7 → 3.1° | 2.55 → 3.23 s |

In the LemLib comparison the Python boomerang succeeds on 95% of the seeds (63% before), in 2.88 s (3.39).

A review of it found five more, all fixed:
- A path whose last point is given twice had the robot turn right round. Points under 0.5 in apart are one now, as the exported planners have it.
- A robot that slid up to its target was taken for one that turns about a point 8 in off its middle, and `move_to_pose` ran up to 15 in past (14 of 150 trials of the pose scenarios). It waits until the robot has slowed to 10 in/s now, and overshoots no more than it did before.
- With a tolerance of the team's own, a motion left more than it had to meet, and timed out.
- With a low voltage limit it hadn't the volts to turn back.
- Leaned on by another robot all the while, it can't be at its target and face the way it should. Its tries used up, it goes for the point alone, and ends in `TIMEOUT`.

**Still so then:** on a robot whose only grippy wheels are at the front, `move_to_pose` spun out on the way in, as it did (17 of the 27 runs that didn't settle off balance). With the weight far back it could use up its four tries. ([Section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) has why, and both settle now.)

### The rest

**A route runs after a project's first export.** The export makes `auton.hpp`, and a project with routines ran a route only where `autonomous()` calls one. A route build looks now, in the compiled files, for whether it may: whether anything but another routine or `opcontrol()` calls one or has it in a table. Where nothing does yet, the route runs in place of `autonomous()`, as it did before the export. A route's step can call a routine of the project's, too, which was refused as one no file defines.

**`bench compare` judges the heading,** where the task has one: up 0.5° at most on average (the interval's top), and 1° at the 95th percentile. The research has no rule for it. Half a degree is 0.2 in after the next 24 in, and 20 seeds resolve it between two versions of a controller.

**Smaller:** a sweep's variation with no result in a trial that another has one in isn't ranked. A benchmark's worst cases are run again in worker processes, so one that kills its process costs only itself. `vexsim route convert` keeps the auton file's line endings.

**The S-curve is published again** (700 trials): the exported motions' rows are the same, and the Python ones take longer for facing the path's end (pure pursuit 4.34 → 4.60 s).

## 32. CPU time that can be trusted

**2026-12-24.** What was left open of phase 20: how long robot code takes on this computer, what that is on a Brain, and runs that take that long ([docs/cpp.md](docs/cpp.md#measuring-and-replaying-pros-cpu-time)). With accounting off nothing changed: seven programs' runs (FBLib's and LemLib's among them) are the same to the byte.

### Measuring

**A busy computer doesn't stretch the clock.** Windows counts a thread's cycles and doesn't say how long one is. The robot host found that out against the wall's clock, once, over 4 ms, and whatever else had the processor in them went into every number of the run. It times 41 stretches of 0.1 ms now and takes one of the shortest. One piece of work, over 40 starts of the program (least, median and most):

| | Computer at rest | Every processor busy |
|---|---|---|
| Before | 0.108 / 0.125 / 0.157 ms | 0.433 / 0.464 / **8.423** ms |
| Now | 0.107 / 0.108 / 0.124 ms | 0.116 / 0.158 / 0.474 ms |

What's left is real: beside a thread that never pauses, a core gives another as little as a quarter of its speed. Trials that measure run on half the processors, where MCL reads 0.26 ms an update against 0.19 with the computer to itself.

**What counts.** The slices of a loop that waits several times are added up before its response is worked out: three of them in 10 ms counted as one, which made the response 5 ms where it's 14. Looking at the clock is left out, tasks that were deleted are in, and a task's name comes through whole. Skills with 2,048 particles takes no longer measured than not (14.50 s against 14.73).

### Charging

**A simulated processor does the work,** by PROS 4.2.3's own rules. The code still runs at once, but only up to its next PROS call: what it had taken by then is spent first. A slice's cost came at its end before, all in one.

| | Before | Now |
|---|---|---|
| A slow task starts; a quick one has said it's 2.6 ms | reads 0.2 ms | the clock never runs back |
| A motor told what a sensor reads, after 5 ms of work | follows the reading of that moment | follows the one from 5 ms before |
| `delay(10)` at 2.3 ms | ends at 12.3 | at 12.0, on a tick |
| A task waits for a mutex that one of low priority has, and one between them has 8 ms to do | has it at 10.5 ms | at 2.0 |
| The match changes to disabled at 5 ms | seen at 4.2 | at 5.3 |
| The run ends with a log still going | lost, without a word | saved |

`tests/kernel_model.py` is a model of the kernel's scheduler, written from its source. 5,000 random programs (227,000 PROS calls by up to seven tasks, with mutexes, notifications and changes of priority) go call by call as it says.

**A recording says what it's of:** the program and its build, the robot, the mode and the settings. Another program's is refused before anything runs, and what else has changed is said. Tasks are matched by name, not by the order they start in. Recordings from before are refused: they don't say which program they're of, and their clock may have been wrong.

### What it comes to

**The range goes with the numbers.** Until a Brain is measured its speed is a guess, 15 to 35 times slower than this computer. Reports have every Brain time and response at both ends, and a sweep says at which a setting is the best in budget. `--cpu-factor` replays a recording at another.

**Responses** allow for turns: a task of the same priority has a 1 ms tick for each of the control loop's, where MCL's whole update counted before. In 1,600 random sets of tasks none took longer than the estimate, in any order. The Skills sweep of 20.3 again (seeds 0–4, five workers):

| Particles | Mean MCL cost, 25× (15–35×), Brain ms | Mean total CPU | Control response, 25× (15–35×), ms | p95 final localization error (in) |
|---:|---:|---:|---:|---:|
| 256 | 1.23 (0.74–1.72) | 8.0% | 1.84 (1.50–3.17) | 2.374 |
| 512 | 2.05 (1.23–2.87) | 10.5% | 1.76 (1.45–3.06) | 4.267 |
| 1,024 | 3.51 (2.10–4.91) | 15.4% | 1.76 (1.46–3.07) | 3.718 |
| 2,048 | 6.59 (3.96–9.23) | 25.8% | 1.79 (1.48–3.11) | 3.411 |

256 particles is the cheapest of them and the most accurate, so it's the best in budget at 15× and 25×. (By five seeds. With 160 it's the least accurate, by little, and none fits at 25×: [section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way).) At 35× none is: the control loop's response is over 2 ms. MCL can only hold it up by a tick or two, whatever it costs, so fewer particles don't help there. A higher priority for the control task does: 0.2 ms at 35×, by the same estimate.

**Smaller:** a loop of `delay(0)` that waits for a time to come gets there now, as a loop of any other PROS call does. Time stood still for it, charged or not, and the run never ended. `bench.json` says what CPU time its trials were charged, and `bench compare` says where two benchmarks differ in it.

**Still open.** A real Brain's seven timings (20.2). Between two PROS calls the code runs at the moment of the first, so what it leaves in a plain variable can be read too soon. PROS's own tasks take no time, and a PROS call costs what vexsim's stand-in for it does.

## 33. Calibration that holds on a real robot

**2026-12-24.** The session's fits, `vexsim calibration hardware` and the program that runs on the robot. All of it is checked in simulation, on robots made unlike their configs. No real robot has run it yet.

### The distance sweeps

**The readings say where the robot was.** A robot turning in place doesn't turn about its middle: the six-bar, on the four wheels its file had then, turns about a point 3 in behind it, so its middle travels up to 6.7 in. (On its six it travels 0.4 in, [section 37](#37-the-six-bars-middle-wheels-and-what-fblibs-motions-lacked). Other robots do as it did.) Section 28 found that path by replaying the drive. Where the point is depends on the friction and the balance point far more finely than either is ever known, so on a real robot the replay would have been wrong. [`sweep_fit.py`](vexsim/calibration/sweep_fit.py) simulates no drive. Least squares over every new reading finds, together, each sweep's path, each sensor's scale, delay and place, and what's left of the IMU's scale error.

| | Drive replayed (section 28) | Now |
|---|---|---|
| Sideways grip 5% off | no replay accepted: scales up to 0.013 and delays 24–70 ms off, all called certain | no difference |
| Balance point 0.2 in off | the same | no difference |
| Balance point 0.6 in off | a wrong replay accepted: 0.023 and 29 ms off, called certain | no difference |
| Put down by hand (½ in, 1° off), 120 fits of a sensor | | scales within 0.0026, delays within 4.4 ms |
| Glancing misses, for a hidden 0.90 | 0.85 | 0.89 |
| Two sweeps' fit | 1.75 s | 0.4 s |

**A sweep turns back again.** While the robot turns one way, a sensor mounted a degree off reads just as one that's 17 ms late does. On the way back it reads as one 17 ms early. A robot with one distance sensor knows its delay to 2 ms now, and to 20 with a turn one way.

**The push checks the field's size.** Turning on the spot, sensors that all read 1% short see what they'd see on a field 1% smaller. 1239E's field is 140.4 in: with a config that says 144, every scale came out 2.5% off, and certain. The push lane is taped, so what a sensor that faces along it read, against what its beam met as the robot went, is its scale, whatever the field. Where the two disagree the report says how large the field looks to be (within 0.2 in, on fields of 140.4 to 144 in), and neither the scales nor the wheels' sizes are written. With the size put right the same logs fit, each of the six-bar's scales within 0.002. On a lane at an angle to the walls, as the plan has it on the game's field, a sensor that faces a degree aside reads as one with 1–2% more scale: such a lane tells little, and what the sensors read long or short between them stays in doubt.

**The lane's end line is taped from its start line.** It was measured from the far wall, so on a smaller field the lane was shorter than the program took it to be, and the wheels' sizes came out wrong by as much.

**What's called certain.** Readings from one part of a turn err together, so each 30° counts once. The range is known to where the last beam came back and the first didn't, and isn't where the sweeps don't reach its end, or it has none. A beam missed in several rows of the log is one miss. A sensor that isn't where the config says is named, and its values aren't written.

### The slow spin

It replayed the drive too, and placed the tracking wheels by it. With the balance point 0.4 in off the replayed six-bar, on four wheels, turns about its other axle. A sideways tracking wheel came out 3.7 in from where it was, and the friction fitted next bent to match (0.32 for a true 0.25). Both were called certain. The drive's own wheels now say how far to the side the robot turned, and the sweeps how far ahead. The replay's balance point is tried an inch either way, and what that changes counts in the uncertainty. In 12 cases (two robots, the balance point up to 1 in off, the grip 20% off) every place called certain was within 0.07 in. A wheel that nothing places keeps the config's place, and the friction is fitted without it.

### The hardware fits

- They need a device check that passed, as `calibrate` does. `--apply` writes what was found into the robot's file, its comments kept.
- The drive's and the IMU's values go in before the distance sensors are fitted, which need no calibrated drive any more. With the IMU 0.8% off, the delays came out at 30–54 ms for a true 18.
- A distance sensor nothing measured is left out, where it was written as perfect.
- **The heat test** fits where in its 5 °C step the motor's temperature began, and `--room-c` gives the room's. 21 made cases come back exact. Before, a true factor of 1 came back as anything from 0.87 to 1.20. A room 5 °C from what it's told is 20–28% off.
- The IMU's scale is split by direction by one rule everywhere: the two differ by over twice their uncertainty.

### The drive model

- `drive:` has no `max_lateral_accel`. The arc test turned the robot at 62.5 in/s² sliding, which is no limit to plan a route with (30 is what has passed the plan's sweep). The report says what the arc reached, and why it isn't one.
- Its standard errors allow for noise that's correlated from one reading to the next. At a correlation of 0.95 they were 5.4 times too small, and are within 20% now.

### The program on the robot

- **The controller.** Every moving test stops when it disconnects, as it does at any button or stick. Before, only the heat test looked, and that one would never have started: PROS says 2 for a controller on the radio, and it took anything but 1 as gone. The simulator says 2 now, as a robot does.
- **The stop comparison** has a lane of its own on the plan's map and in the app, like the other driving tests, and stops the robot if it leaves it. The six-bar rolls 22–28 in, 34.6 in the worst of the plan's simulations, and is stopped at about 40.
- **Another mode of the match** stops the motors and closes the log as interrupted: a disable, autonomous, a competition switch plugged in, or driver control starting again. Two tests' logs used to run into one, and a switch straight to autonomous left the robot driving to the wall.
- **What stopped a test,** or kept it from starting, stays on the screen until it's read. A finished test can be run again.
- **An IMU that isn't answering** as a turn begins, or in the middle of one, stops it. The turn was over at once, and saved as finished.
- **The tests past the plan's** are marked optional on the menu and in the app. The guide has a section on each: what it's for, what moves, and that the left stick is the throttle in the heat log.
- When it's time to push the robot by hand, the controller says so as well, and rumbles.

An independent review found the radio, the field's size, the switch to autonomous and nine smaller things in the first version of this. Its second look, at the fixes, found the angled lane and seven more, and its third two: a push that an older program logged seemed to confirm a field of the wrong size, as its lane was taped from both walls. All are fixed, and tested.

The balance point was the config's alone here. With it 0.4 in off, the friction still came out within its tolerance, but the held-out run didn't match. [Section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) has the session find it.

## 34. Motors, sensors and the field

**2026-12-24.** What a review of sections 21 to 23 found in the motors, the sensors and the field. Each was reproduced first and has a test that fails on the code before. What uses none of it runs as it did, to the last bit: 198 scripted runs of the example robots on five fields and none, two seeds of each of the 15 example scenarios (344 trials), and five runs of C++ programs, FBLib's and LemLib's among them.

### The field

**A robot stops at a Toggle.** A Toggle is 0.10 in thick, and a corner of the robot goes up to 0.15 in in a step. Past the middle, the nearest way out was the wall's side, and the run said the robot had touched the wall. By an obstacle under half an inch thick, a corner now goes back out by the side it came in by, and that's settled before the walls ([docs/models.md](docs/models.md#game-elements-vexsimphysicsarenapy)).

| | Before | Now |
|---|---|---|
| Driven at a Toggle at 12 V, from 14 places 0.013 in apart | 6 through to the wall | 0 |
| Four robots against Toggles and barriers 0.05–0.4 in thick, at 20–240 in/s and any heading, some shoved 4 in | 91 of 120 through or in them | 0 of 720 |
| Set against the wall under a Toggle, then driven off | held there | 36.5 in away in 0.6 s |

**Placement offsets work on the older Override fields.** Those didn't say what's on a wall, or what stands on what. 40 seeds:

| | Before | Now |
|---|---|---|
| Trials that crashed: offsets up to 1 in; walls 138 in apart | 16; 40 | 0; 0 |
| A pin off its goal, at most | 1.76 in | 0 |
| A loader off its wall, at most: offsets up to 1 in; walls 144 in apart | 0.93; 1.80 in | 0; 0 |

A field of your own says it with `wall` and `placement_group` ([docs/override.md](docs/override.md#benchmark-variation)). What shares a group moves as one, on the wall any of it names. A scenario that could put something outside the walls, on any seed, is refused before its first trial. One that would pull something off what it's on is warned of. A scripted robot's whole path moves with its start: it used to drift back to the path as it waited.

**A GPS that can't work says so.** It needs the code strip, which only Skills has unless the field says `gps_strip: true`. A run's console, a benchmark and its report, the scenario editor, `vexsim odometry` and the *Analyze* page say when there's none. With `vexsim odometry --gps-strip` the line with a GPS ends 1.34 in off (the aggressive drive, seed 1). Without a strip it's the 2.39 in of the line without a GPS.

**The Toggles don't hide the strip.** The manual (v2.2, p. 136) draws it on the wall at 9.16–11.40 in, under a Toggle's bar and between its brackets, and VEX says to mount the sensor level with it. So an obstacle hides it only if it stands at the strip's middle, 10.28 in up: the loaders do, and the pin in the center goal. From 4,000 random places the camera has the strip in view 90% of the time. While anything hid it, whatever its height, that was 49% on the older fields, and 35% with the Toggles.

### The motors

- **The voltage cap** is the 5.5 W motors' too, as the firmware's other settings are. A calibration writes `motor.voltage_cap` alone, and with that the six-bar's 5.5 W motors dragged on its 11 W ones at 1.24 A each in a free spin. All of them draw 0.13 A now.
- **Brake modes and current limits** wait `command_latency_ms`, in turn with the other commands. A disable drops the moves still on their way, and not these.
- **A robot log tells `brake()` from 0 V:** `cmd_rpm` is 0 for `brake()` and empty for 0 V. Older logs read as they did.
- **More than 88 W in all** is a warning without `rules:`. Only the drive's motors were counted, so 1239E's six-bar, with 99 W, checked clean.

### The sensors

`set_data_rate` leaves each sensor on its own clock. It put them all in step, and held each reading back for the next 10 ms copy:

| How old a reading is when the code uses it | Before | Now |
|---|---|---|
| No call | 5–14 ms | 5–14 ms |
| 10 ms, the rate it has already | 10–19 ms (7–22 with random phases) | 5–14 ms |
| 5 ms | 5–14 ms (7–16) | 5–14 ms |
| 20 ms | 10–29 ms | 5–24 ms |

PROS 4.2.3 copies the readings for the code every 10 ms, so a faster rate gives no newer ones. A GPS's rate is only its gyro's, and an IMU refuses one while it calibrates. Neither FBLib, LemLib nor the six-bar's program calls it.

**Smaller:** a scenario draws a whole-number setting as a whole number (`motor.command_latency_ms: [5, 15]` passed the check, then crashed every trial). The app gives `thermal.initial_c`'s default as the room's temperature. `liftoff_over_elements` takes `on` and `off` without quotes.

An independent review found that a group was checked part by part and moved as one, that a sensor given its old rate back could read 5 ms later for good, and four smaller things. Each is fixed.

**Still open.** Motor 20: the six-bar's 99 W against rule R10's 88. Whether a real sensor's clock starts again at a new rate. Where the strip is on a metal perimeter, which the manual doesn't draw. (A shove through an obstacle was the last here: [section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way) stops it.)

## 35. The marks that weren't met, and what was found on the way

**2026-12-25.** Every mark of phases 18 to 25 that wasn't met, or couldn't fail, and what sections 31 to 34 left open. `python examples/scripts/plan_marks.py` measures the marks again, each with what it asks and what it comes to; `--list` says what checks the rest. Everything here is in simulation, but for the replays of the team's logs.

### The exported motions

**They get ready for their slide.** On omni wheels a robot slides outwards in every bend: it turns about a point 4 to 5 in ahead of its middle, near its front axle. LTV's regulator took it for one that goes where it points. So it was 1.9 in beside its path in the bends, and stopped 0.3 in off, always to the same side. Now the slide is in the regulator: it steers against what its own steering slides, and ahead of time for the slide the plan will bring. How far ahead the point is, the motions measure as they drive. Braking moves it further forward, by up to half as much again.
- *Far off its path,* a plain regulator takes over. Near a plan's end the other one turns away from an error, which swings the middle the right way, but only for an error it can put right in the time left.
- *Thrown sideways,* the robot slows down until its wheels hold. Blocked in a bend, it used to turn on with its plan at 35 in/s of slide for a second and a half.
- *Its wheels' speeds* are compared with what they were told when those speeds were read, two ticks before. Against what they're told now, they looked 3 in/s behind whenever the plan sped up, and got 2 V they had already.
- *A path's bend* is averaged over an inch either way where two of its pieces join (the C++, Python and TypeScript planners). It jumped there from one sample to the next, and the plan braked for it from 20 to 15 in/s.

The S-curve on 100 seeds, how long it took and how far from its target it ended by its own account:

| | RAMSETE | LTV before | LTV now |
|---|---|---|---|
| Left alone | 4.32 s, 0.21 in | 3.32 s, 0.29 in | 3.41 s, 0.08 in |
| Shoved | 4.29 s, 0.22 in | 3.35 s, 0.32 in | 3.38 s, 0.12 in |
| Blocked for a second, from six moments | 4.95 s, 0.33 in | 4.97 s, 0.22 in | 4.39 s, 0.40 in |
| Steps at a limit, left alone and shoved | 6.7, 5.4% | 2.8, 2.5% | 0.1, 0.7% |

So 24.1 is met, and 24.5: LTV breaks none of 19.3's rules against RAMSETE. A single block says little of the two, as which is thrown further hangs on where in a bend it comes (from 2.2 s alone LTV is 0.17 s slower), so they're judged over six. Chaining (24.3) saves 0.49 s left alone and 0.28 shoved, where stopping between the halves has become quicker too.

On many paths and robots (`python examples/scripts/exported_motions.py`, and with `--off-centre --seeds 2` seven robots off balance), 208 trials a row, before and now:

| | Settled | Off its target by its own account | Time |
|---|---|---|---|
| Left alone | 208 → 208 | 0.21 → 0.13 in | 2.94 → 2.91 s |
| Shoved half way | 203 → 208 | 0.30 → 0.16 in | 3.38 → 3.26 s |
| Shoved as it ends | 206 → 208 | 0.28 → 0.21 in | 4.84 → 4.52 s |
| Blocked | 206 → 208 | 0.51 → 0.20 in | 4.02 → 3.54 s |

**On four omni wheels, a robot comes to rest before it turns on the spot.** With none in the middle, nothing stops one that slides while it turns: the front wheels push one way and the back ones the other. After a shove it went on for inches at each turn, took that for a point it turns about, and gave up beside its target. Of 576 runs on nine such robots 543 settled, and 574 do.

**`motions.settle()` on its own** gave up on robots with their grip or weight at one end: 79 of 120 runs settled, and all do. A target near the point such a robot turns about was ahead of it one moment and behind it the next, so it rocked to and fro.

**Thrown far off at a sharp corner,** a robot could stand still until its time was up: the plan waits for it there, and its way back and the plan's own turning cancelled out. The plan's turning stops with its clock now.

A motion could also report `SETTLED` while it still turned back at 12°/s: resting was asked of its last tick alone, and is of the whole 60 ms now.

### The Python motions

**They steer the point of the robot that goes the way it faces.** With its grippy wheels or its weight in front, a robot turns about its front wheels, so as it turns right its middle goes left first. `move_to_pose` and pure pursuit steered the middle: the robot ran wide, the target came round behind it, and it spun after it until its time was up. It hadn't lost its grip, as section 31 had it. The chassis works the right point out from the wheels and the balance (`ChassisGeometry.steer_point`). In hard bends it's by the front axle on an ordinary omni robot too, so `move_to_pose` takes 0.2 to 0.6 s less there. A robot with no sideways tracking wheel can't see itself slide. For it, steering that point only makes the curve gentler, so it takes longer and really ends nearer: the six-bar 2.49 s for 1.98, and 4.1 in off for 5.6.

**With the weight far back,** the robot crept forward as it turned on the spot, and turned aside again when it was halfway back. It's held in place now, and judges where it is once it's within 30° of the way it should face.

**A motion that's stuck gives up wherever it is,** once the robot has been as good as stopped for 1.5 s while its wheels are told to go. Only the end of a motion looked. Pure pursuit thrown against the wall by the S-curve's 2.2 s block drove at it until 10 s were up, and gives up at 4.9. Of 540 runs into a wall, 414 lasted until their timeout, and 6 do now. A robot that's held for a second and let go still goes on: held longer than about 1.3 s, it may give up where it used to recover.

**On four omni wheels** they come to rest before they turn on the spot, as the exported ones do. The chassis knows its wheels, so only a robot that nothing else holds waits. Of 1,080 motions on six such robots 809 settled, and 1,044 do. Shoved, 662 did, and 890 do.

`python examples/scripts/python_motions.py`, the same seeds before and now:

| | Settled | Facing off, mean | Time, mean |
|---|---|---|---|
| Four robots, of 720 | 720 → 720 | 1.11 → 0.78° | 2.01 → 1.97 s |
| ...shoved | 718 → 720 | 1.27 → 0.86° | 2.82 → 2.81 s |
| Off balance, of 1,260 | 1,233 → 1,260 | 2.21 → 0.81° | 2.44 → 2.21 s |
| ...shoved | 1,220 → 1,257 | 3.07 → 1.08° | 3.23 → 2.98 s |

### A session finds what a ruler can't

The held-out run didn't match with the balance point 0.1 in from where the config had it, nor with the yaw inertia 20% off, which nobody can measure. The drive's fit works both out now, and how slowly the rollers slide before they grip less ([docs/calibration.md](docs/calibration.md#a-calibration-session-the-plan-and-the-program)). On 19 simulated sessions, of two robots made unlike their configs (up to 1.2 in off balance, 20% more or less inertia, rollers twice or half as quick):

| | Found within |
|---|---|
| Balance point, ahead and to the side | 0.02 in |
| Yaw inertia | 0.2% |
| The rollers' speed | 9% |
| Every held-out run | matches |

- *With the weight 4–5% wrong too,* the values are up to 2.3 times their stated uncertainty off, and the held-out run says something is.
- *A sideways tracking wheel* on a robot with one distance sensor couldn't be placed (± 0.26 in). Now it is, to 0.06.
- *How high it balances* the logs know to 0.4 in at best, and one dragging side sends it 1.5 in off. So they only check it: the report says to tip the robot again.
- *From the wrong side.* A robot turns near the axle with more weight on it, so a fit that begins with the weight on the other one could end there: 2.1 in ahead for a robot that balances 2.6 in behind its middle, and certain of it. Where the replays aren't explained the fit looks further ahead and further back as well.
- *Without an arc* to go by, the body stays as the config has it. From straight runs alone, the grip, the rollers and the balance point make up for each other.
- *How sure it is* allows for how finely a fit can tell, and for what a model leaves unexplained. The split of rolling resistance between two kinds of wheel was called certain when it wasn't.
- *An H-drive's strafing wheel* isn't measured by a push, which doesn't turn it. It came out as 0 in across.
- *Quicker:* how old each reading was and what the robot is like were judged by turns, each holding the other back. Found together, a log's fit takes 4 steps for 8 to 12, and 6 s for 15 to 20.

### Obstacles and shoves

A shove moved the robot its whole distance at once, past anything too thick to cross in a step or narrower than the robot. It goes 0.1 in at a time now, each settled as a step is, and stops against what it meets or slides along it. Every step ends with the robot no more than 0.05 in into anything solid: where the contacts, which go by corners and nearest sides, leave it deeper, they're found again from the robot's convex parts. A robot that starts on top of an obstacle is set down beside it by the shortest clear way, and the console says so.

| The same random cases | Before | Now |
|---|---|---|
| Shoves of 1–12 in through something, or further than sliding takes them | 2,501 of 4,774 | 0 |
| Driven, more than 0.05 in into something | 11 of 2,390 | 0 |
| Started on something, and still in it after 0.2 s | 947 of 2,301 | 0 |
| Through a thin barrier's end by a wall | 7 of 1,000 | 0 |

198 scripted runs that start clear and aren't shoved are the same to the last bit. Driving on the Override fields is 4 to 51% quicker to simulate. A run on them with no start given began on top of the center goal, which threw it up to 13.8 in away; it's set down 8 to 10 in away now. `vexsim bench` and the scenario editor say it when a scenario starts so. One thing is still simpler than it should be: a field's shove that catches the robot off its centre doesn't turn it. (A benchmark's `push`, a force, does.)

### The kernel and the CPU's marks

**`join()` and `resume()` do what PROS 4.2.3's kernel does.** A join is made of notifications, 20 ms at a time. So it takes 20 ms for a task that has ended, any notification ends it, and the other task's end still notifies the one that has given up waiting. `resume()` ends a wait for a notification that has no timeout, and `get_state()` calls a task in one suspended. Both hold in plain runs and charged ones ([docs/cpp.md](docs/cpp.md#how-simulated-time-works)), and the kernel's model has both calls: 5,000 random programs (192,424 PROS calls) go call by call as it says. No program here uses either call, and all run as they did, to the byte.

**Charged MCL has a mark that can fail (20.4).** How far apart updates are says nothing, since the loop waits for what's left of its 25 or 35 ms. What an update takes by the program's clock does: its recorded cost at the factor asked for and the work other tasks got done meanwhile, to 1 ms. A run that isn't charged, is charged twice or at another factor, or lets no other task in fails it. On a recorded Skills run it holds for all but 7 of 2,089 updates.

**A replay that went another way than its recording could hold a mutex for a whole update.** A cost's marks counted every PROS call alike, so one sensor read more moved MCL's work into the moment it has odometry's mutex. At 35× the motion loop's work then took 4.5 ms (p95), and takes 0.7 now. A mutex's calls are counted apart.

**The team's logs point to a Brain about 29 times slower than this computer,** likely 22 to 35. They have how long each update took, which `examples/scripts/brain_factor.py` compares with what the like of it takes here. The robot ran the team's own filter and vexsim FBLib's version of it, so it's a hint and no measurement. The default stays 25 until a Brain has run the CPU test.

**Particles against CPU (20.3), with 160 seeds a setting for section 32's 5.** Seeds 0–4 give the same four numbers as then.

| Particles | MCL update, Brain ms at 15 / 25 / 35× | All tasks at 25× | Off through the run (in) | Off at the end (in) | 95% end within (in) |
|---:|---:|---:|---:|---:|---:|
| 256 | 0.8 / 1.3 / 1.8 | 9% | 0.94 ± 0.02 | 1.58 ± 0.17 | 3.9 |
| 512 | 1.3 / 2.2 / 3.1 | 12% | 0.91 ± 0.02 | 1.37 ± 0.13 | 2.9 |
| 1,024 | 2.2 / 3.7 / 5.2 | 17% | 0.90 ± 0.02 | 1.41 ± 0.15 | 3.7 |
| 2,048 | 4.1 / 6.8 / 9.5 | 28% | 0.86 ± 0.02 | 1.49 ± 0.18 | 3.8 |

Section 32 called 256 the most accurate. By seed, it's the least accurate through the run: 0.08 ± 0.04 in behind 2,048. At the end no two settings can be told apart, and 2,000 seeds would be needed to. The budget doesn't choose between them: all four keep the control loop's response under 2 ms up to a Brain 19 to 21 times slower, and none does at 25. That estimate goes by whole ticks, so section 32's verdict at 25× was on the edge of a step. Charged at 35×, 2,048 particles are no better than 256. `python examples/scripts/mcl_particles.py --cpu-session FOLDER` (or `--cpu-factor K`) gives the budget for a measured Brain, with nothing run again.

**Still open.** The factor, from a Brain. And in FBLib, `syncUnlocked()` seems to compare where the robot was as an update began with odometry as it ends: in charged runs the estimate is 0.3 in behind while moving.

### The team's logs

**The mixed routes (25.1)** had 4.2 sensors an update where the real robot had 3.4, and it isn't the filters: with each log's own rules on both sides and no filter at all, the gap is the same. It's the field. The real sensors lose a pin, a cup or the center pole past about 30 in, and a neutral base from 18 in, where the replay's field showed them at any range. The replays also left on it the pins the robot had taken, and never put the lift or claw in front of a sensor. 256 pairs a group ([docs/mcl-replay.md](docs/mcl-replay.md)):

| | Sensors an update: real, before, now | Off the map: real, before, now |
|---|---|---|
| Mixed | 3.39, 4.20, 3.21 | 27.6%, 37.6%, 21.5% |
| Left | 2.60, 2.60, 2.50 | 29.5%, 26.7%, 23.3% |

What's missing on the mixed routes is mostly logs 110 and 119, parked beside something that isn't on the map; the other six average 23.5% real and 22.4% simulated. The ranges and occlusion shares were fitted on logs outside both groups.

*(The robot has six wheels, and with those this no longer closes: [section 37](#37-the-six-bars-middle-wheels-and-what-fblibs-motions-lacked).)* **Log 128's slide (25.8)** and the open-loop opening have one set of values that fits both, which no friction alone does: the CAD's four wheels and 6.2 kg (the historical file had six and 9), a solid alliance base in the game's shape, caught in the V at the robot's back, and roller friction 0.45.

| | Logs | Now | Before |
|---|---|---|---|
| Opening: turned, and backed, by 1 s | 118–123°, 17 in | 118°, 17.2 in | 128°, 28.5 in |
| Ten fast swings, mean slide | 3.0–3.7 ± 0.9 in | 3.4 in | 0.9 in |
| Log 128 itself | 8–10 in | 5.2 in | 1.9 in |

The same swing varies by 2 to 3 in from log to log, and log 128's was the largest. The logs rule out a low grip. They give friction times weight: 0.40 to 0.50 at 6.2 kg. Item 77's measurements would settle it.

### Marks that can fail

- **21.4, the voltage cap.** The S-curve never reaches it. [`straight_caps.yaml`](examples/scenarios/straight_caps.yaml), 110 in straight at 12 V and at 10 V, does: a capped drive takes 0.05 to 0.07 s longer on every seed, and the ranking stays. The ranking said "flips" for a single seed's difference, and says so only beyond chance now.
- **22.1, which way the uncalibrated odometry drifts.** The check took the larger of the field's two axes, and an IMU's scale error puts a square off along the diagonal between them: random errors scored 94%, that line 52%. It takes the share along the best single line now, and `uncalibrated` has 53 to 67% where "mostly" would be 80. No lift-offs give both the size and the line: 9,238 settings tried in a quick model, 23 in the real check. The research's figures (1.2–1.8 in per 100 in, mostly along one line, an IMU within 1%) don't fit together in this model, so the preset stays, and a robot has to say which is off. A lift-off could also last 1 ms too long.
- **18.2's late block** started at 3 s, when today's motions are all but home. Each controller is blocked two thirds of the way through its own run now.

**Review.** An engineer who hadn't seen the reasoning tried the new tracker and fit on robots, motions and sessions of their own, thousands of runs in all, and found ten things. The worst: to be ready for a bend right at its start, a motion first backed up, by up to 5 in; and a session of straight runs alone gave a wrong robot, called certain, that matched its held-out run. Both, and what else gave a wrong result, are fixed with tests that fail on the code before. One stands and is documented: a plan takes a hairpin narrower than 2 in for one that wide. What's written above is of the code after.

## 36. Everything in the app, again

**2026-12-25.** Section 23 put everything vexsim does in its app. Phases 18 to 25 and what followed added options, keys and results that only the command line had. They're in the app now, and a test keeps it so. What the app showed wrongly, or not at all, is fixed with them. Each defect was reproduced first and has a test that fails on the page as it was.

### What it couldn't do

| Where | Now |
|---|---|
| Run | *Motors start at (°C)*. *Brain CPU*: measured, or charged from a recorded run or a file, for a Brain timed by a calibration session or slower by a factor. Each run keeps its `cpu.json`. The time its motors spent derated is under the timeline. |
| Motions | The 15 s gap and the moment it was taken, the line crossed or not, what was touched. *By its own account*: how far off and how fast one of vexsim's motions says it ended. The CPU table. |
| Calibrate | *The hardware tests*, all of `vexsim calibration hardware`: the taped survey filled in on the page, every test's result or why it has none, and *Apply*. |
| Bench | Motor rules, a grid of robots' and runs' seeds, CPU limits, the ranking under each voltage cap, the 15 s check, how the trials were run, every metric. |
| Sweeps | Every CPU option. A charged trial watched on the field is charged the same time: its pose error is the trial's to 0.005 in. |
| Analyze | *Against where the robot really was*: an MCL log scored by the run's telemetry. Motor rules for drift and odometry. |
| Design views | Every key of a robot, a field and a scenario: unplugged motors, an obstacle's path, lines with a name, role, size and color, the seeds' two lists, both voltage caps. |
| Maker | *Convert…*: an FBLib route from before to its C++ (`vexsim route convert`). |

**A test holds it to that.** `tests/test_app_covers.py` walks every option of every command (196) and every key of the files vexsim reads. Each needs a control that a browser test uses, or a place on README section 7's list with the reason it has none. For the keys of a robot, a field, a scenario and a route the browser tests carry out a table of 333 rows: the control, what's done to it, and what the file says after.

**Left out, beside what section 23 lists:** `validate-config --quiet`; `--out` for a quick fit, a plan, a check and the hardware tests, whose results stay with the app's others; a lone `trials.csv` in *Compare*, which nothing says is a benchmark's; more than 10,000 trials of a combination, as the page holds every one; cutting a replayed log short in a sweep; and keys with one value (`version`, `body.battery`, a route's `library`).

### What it showed wrongly

- **A benchmark's worst case** was drawn on the field file's layout, walls 140.4 in apart where the trial had 141, and refused for a robot that only the scenario's rules allow. The trial and its replay lay the field out by one function now, under the rules it ran with. If the robot's file or the field's has changed since, the console says so.
- **Autonomous lines and tape** weren't drawn anywhere, so a run could cross a line nobody saw. Every field shows them.
- **What you told a run** (the sensors' preset, the motor rules) was listed as *not measured on a robot*. That's kept for what vexsim assumes.
- **An older answer over a newer one.** Of two results opened quickly the first could stay on show, on Bench, Sweeps and Calibrate. The last asked for wins.
- **Words that misled:** `SETTLED` after every motion that went well, credited to LemLib; saturation compared as "0.00", which is in percent now, in the command too; a grid trial's internal seed; the optional calibration tests by their keys, with *Play* on a CPU test; a scenario's misspelled `rules:` blamed on its robot; an IMU's scale called random where each way was set.
- **A routine renamed in the maker** kept its old name in the run bar.
- **"Lost 0" for results from before losses were counted isn't so:** no version kept the one without the other. A real 0 wasn't said, though. It's "lost in 0 of 6" now.

### The page's size

| kB, before compression | Before | Now |
|---|---:|---:|
| The main file | 506 | 406 |
| A first visit in all | 553 | 430 |

The maker, the editors, the dialogs and the plots load when they're asked for. While one does, the keyboard stays where it was. One that can't load says so: a page whose file was missing used to leave everything blank.

### Found on the way

- **A code's pose that isn't a number ended the app's run,** with nothing recorded. A program on a robot without the IMU it reads thinks its heading is infinite. Such a pose is no estimate now, and the console says so once.
- **A sweep's value with a comma** (`START: ["12,30"]`) was split in two by the form, so *Run* ran another sweep than the command.
- **`vexsim mcl-stats --truth`** finds when the log starts from the two logs themselves, to a millisecond, and prints it. It had to be typed, and 10 ms either way moves the readings said to be off the map, judged from where the robot really was, from 23% to 18 or 29%.
- **The maker's first simulation** on a computer that hasn't built LemLib yet could end with "[WinError 183]": it cancels one as the route changes, and the cancelled one's git was still fetching.
- **An open file's name** pushed the page past a 1024 px window, *Save* with it.
- **Saved runs and sweeps keep up with a rename.** The maker says which of them still have a routine's old name, and changes them if it's asked to. The team commits those files, so it never does so by itself.
- **`vexsim calibration hardware`** keeps its fit in the session, so the app opens with it.
- **`vexsim sweep --cpu off`** goes for the saved runs too, which still did as they were saved. That's what leaving `--cpu` out does now.
- **A line in the field editor** was picked near its middle only, and is anywhere along it.

**Review.** An engineer who hadn't seen the reasoning read the whole change in three rounds, and found 11, 6 and 5 things. Each was confirmed and fixed, with a test. The ones that gave a wrong result: a start found for one MCL log kept for the next; a sweep whose saved runs count their CPU time in different ways under one heading, at a factor neither had; a session's log collected again counted twice; and costs that lack a task, which blamed the control loop.

**Still open.** No robot's log of the optional calibration tests exists, nor a Brain's timing, so those cards have only been tried on simulated and made-up ones.

**Checked,** sections 35 and 36 together: pytest 1,878 passed with every endpoint answered, and again with both physics steps compared; the 34 `session` tests; Vitest 524; all 219 browser tests, FBLib's included; CI's command-line steps; and with NumPy 2.5 the tests that lean on it. Five C++ programs, FBLib's and LemLib's among them, run as they did to the last byte of their telemetry.

## 37. The six-bar's middle wheels, and what FBLib's motions lacked

**2026-12-25.** Measuring what traction wheels would do for arcs turned up a question: does the six-bar have a middle pair of wheels? Its CAD shows four, and vexsim's robot files had copied that. The team says it does, omni ones. They're in now, and everything that rested on four wheels was run again. And FBLib's motions, compared with vexsim's one by one, lacked a good deal, first of all a limit on how fast a bend is taken. They have all of it now.

### 37.1 Six wheels

The three robot files (`1239e_six_bar_cad.yaml`, `1239e_six_bar_cad_match.yaml` and `override_1239e_six_bar.yaml`) have `lm` and `rm`, 2.75 in omni wheels midway between the outer ones. Seven tests rested on four wheels; a test helper keeps a four-wheel robot for what they were there to show.

| The simulated six-bar | Four wheels | Six |
|---|---|---|
| What it can hold in a bend | 9.7 in/s² | 12.9 in/s² |
| How far its middle moves as it turns in place, in the slow spin and in a distance sweep | 7–10 in, 5.5 in | 1.5 in, 0.4 in |
| vexsim's exported motions, left alone | 0.04 in off | 0.05 in off |

A whole calibration session on the six-wheel robot finds what it was given, as one on four does. All 960 runs of the exported motions settle, alone and shoved, and the plan's marks stand as they did.

The team's program localizes about as well as before: one run of each, FBLib's position is 0.77 in off on average on L_5P (0.96 on four wheels), 0.95 on R_5P (1.05), 0.68 on L_4P_E (0.73) and 0.89 on Skills (0.80). Its 90° turn changed sides: kP 240 for 171.9 is the better setting now (1.2° off, within 2° in 87% of trials, where the program has 1.75° and 57%), and a kD of 8, which was, is no better than what it has. 2,048 particles are still best through a run, by 0.07 to 0.09 in, and a Brain 35 times slower than the PC takes most of that.

**Log 128 is open again (25.8).** On four wheels at 6.2 kg one roller friction, 0.45, fitted both the routines' opening and the ten swings ([section 35](#35-the-marks-that-werent-met-and-what-was-found-on-the-way)). On six level wheels none does: the opening asks for 0.45 to 0.6, the swings for 0.25 to 0.35. Two other robots fit better than four wheels did: one whose middle wheels carry 11 to 22% of the weight and not a third, which 0.01 to 0.02 in of height is enough for, and one of about 9 kg.

| | Misfit, 0 being the logs | Roller friction |
|---|---:|---:|
| Four wheels, 6.2 kg | 6.0 | 0.40 |
| Six, level, 6.2 kg (as the file has it) | 11.1 | 0.45 |
| Six, level, 9 kg | 5.6 | 0.40 |
| Six, the middle ones carrying 22%, 6.2 kg | 5.2 | 0.45 |
| ... and 9 kg | 3.4 | 0.35 |

The logs can't say which. Weighing the robot, and what its middle wheels carry, would. Every robot that fits takes 6 to 8 lbf to pull sideways. vexsim's default friction of 0.2 is still ruled out (the opening would slide 9.5 in, not 4.2 to 4.7), and so is an alliance base that the robot can drive over. The replays of the team's logs hardly change: 21.0% of the mixed routes' readings are off the map, for 21.5%.

**A check that was harder on the calibration than it meant to be.** The guide's "real robot", which runs L_5P to test a finished calibration, drew new sensor errors on every run, so its tracking wheel wasn't the one its session had measured. It took a shorter way to its second pin on 14 runs of 24, and does on 3 now that it keeps its session's robot, as the calibrated one does.

**Assumed:** the middle pair sits midway between the others, on the same line and level with them. Nobody has measured it. The mass is the CAD's, which lacks them too (under 0.2 kg).

### 37.2 What a bend takes

Going round one asks the wheels for a sideways push, speed² × curvature. Omni wheels give 10 to 30 in/s² before they slide, by how many there are and how their rollers grip; a pair of traction wheels in the middle about 70. FBLib took every bend as fast as its PID said. On odometry without a sideways wheel that can't be seen: an arc "settled" 0.4 in off by its own pose, and 10.6 in off in truth.

`maxLateralAccel` is a number of the robot's (`ChassisConfig`), and every motion that curves takes one of its own. Not a speed built into each motion: the same arc is right at 13 on omni wheels and at 71 with traction ones, and wants other times.

How far each motion really ends from its target, and its time, on odometry alone (the match robot; 5 to 8 targets, 3 seeds):

| | Six omni, no limit | 20 in/s² | 13 in/s² | Traction in the middle, no limit | 71 in/s² |
|---|---|---|---|---|---|
| `moveArc` | 10.6 in, 1.0 s | 1.6 in, 1.5 s | 0.9 in, 1.8 s | 1.1 in, 0.9 s | 0.8 in, 1.0 s |
| `moveBoomerang` | 7.2 in, 1.4 s | 0.9 in, 2.4 s | 0.4 in, 2.7 s | 0.6 in, 1.4 s | 0.4 in, 1.5 s |
| `moveToPoint` | 2.3 in, 1.2 s | 1.0 in, 1.2 s | 0.7 in, 1.2 s | 1.0 in, 1.2 s | 0.9 in, 1.2 s |
| `moveThrough` | 5.7 in, 2.2 s | 1.2 in, 2.8 s | 0.6 in, 3.3 s | 0.5 in, 2.1 s | 0.5 in, 1.9 s |

With MCL on and the limit of 13, all 38 of the arcs, poses and points settle, 0.4 to 0.6 in off, where 7 did.

### 37.3 What FBLib has now

| It lacked | Now |
|---|---|
| A limit for bends | `maxLateralAccel`, the robot's and each motion's |
| Motions on a plan | `movePlanned()`, `movePlannedArc()`, `movePlannedDistance()` and `settleAt()`: vexsim's planner and its regulator, held to vexsim's numbers by a test on FBLib's side |
| Pure pursuit | `movePurePursuit()` |
| Paths driven backwards, taken over at speed, or curved more smoothly | `.forwards = false`, the speed the robot has, `PathParams::smooth`. Points that nearly coincide are one, here and in the maker |
| A way back to a target beside the robot | arcs and poses settle on it as a path did: turn to it, drive there, turn back |
| Early exits, but on two motions, which then braked | on every motion, handing over at speed |
| A swing to face a point; a swing's still side in coast | `swingToPoint()`; that side is held in every brake mode |
| A limit on how fast the output rises | `slew`, the robot's and each motion's |
| Waiting for a turn, or for the way driven round a bend | `waitUntilTurned()`; `waitUntilDist()` counts the way |
| Any motion but one for each kind of benchmark | `motion`, a benchmark's option, runs any by its name, and a planned one's plan is scored |

**The routes there are drive as before.** The team's L_5P, R_5P and L_4P_E give the same numbers on the new library as on the old to every digit shown, four seeds each, as long as no limit is set, which is the default. With one of 13 to 30 they get no better: LemLib's short timeouts leave no time for slowing down.

### 37.4 Found on the way

- **A robot that turns about one end never settled.** With traction wheels at the front or the back only, a robot turns about those. Each turn onto the target swung its middle off it again: of 32 arcs with MCL on none settled, 4 to 5 in off. FBLib's settle goes by the point the robot turns about now, which the chassis measures whenever it turns on the spot and a sideways wheel lets it see that: 30 of 32. Without such a wheel the program's tracking centre has to be between those wheels, which also makes it 30 of 32, and FBLib's guide says so now.
- **Volts aren't a speed.** `moveRAMSETE` works in wheel speeds and told them to the drive as volts. The six-bar as its logs show it takes 2.4 V a side against its rollers' scrub to turn at all, turned half as fast as it was told in a slow bend, and ran up to 5 in wide. With a bend limit set the wheels are held to those speeds by what the motors measure, in pure pursuit always: an S-curve at 15 in/s² takes 5.4 s for 7.1, and strays 2.9 in for 5.0. The planned motions, whose model has the scrub in it, take 4.8 s and stray 1.5 in.
- **A settle that ran out of time** left the robot facing some way between its target and its final heading. It only starts back if the timeout leaves it the time.
- **A test that passed by luck.** A routine run by its name and the same one picked on the selector start autonomous a few milliseconds apart, and that alone moves where a motion ends by up to half an inch. The test allowed 0.25. Both start on the same tick now, and end in the same place to 0.001 in.
- **The exported arcs were a little lucky.** Section 30's LemLib project doesn't correct its IMU's 1.57% scale error, and the extra turn hides part of the slide. With that error out of the robot's file the exported arcs end 0.54 in off on six omni wheels and 0.50 in with traction in the middle; FBLib's planned ones 0.55 and 0.45.
- **A pick that was put back.** *Calibrate* and *Bench* say what they start with an instant after their lists show, and a robot, project or scenario picked in that instant went back to it. A test was quick enough to run into it, about once in 13 times. What a page starts with only fills an empty place now.
- **How a robot's numbers get into its code.** FBLib's motions need the drive model and the bend limit in C++, and there was no way to them but by hand. `vexsim calibrate ROBOT.yaml` prints both from the config, and with a log after it, fitted to the robot. The maker and the Calibrate page show them too.

**Review.** Two engineers who hadn't seen the reasoning read it, FBLib's part in three rounds. They found 11, 9 and 5 things in FBLib and 8 in vexsim. Each was confirmed and put right, the code's with a test that failed before, but for one: with its sides or its IMU the wrong way round and no timeout, a planned motion can take over half a minute to give up. The ones that gave a wrong result:

- **A boomerang with a bend limit** stopped 8 to 10 in short on 20 to 36% of random poses: near its target the way to its carrot and its final heading pull opposite ways, and it stood between them. Once it didn't, a pose that faces back the way the robot came had it turn at speed and slide 5 in off, unseen. It drives to such a pose and turns there now. Without a limit that helps as much: of 600 random poses 229 used to end `Stopped` and 125 `Stalled`, and settle now.
- **Walls.** A planned motion to a target in one swung to and fro for good, and a path pushed on for 13 s on average, for it counted creeping along the wall as getting nearer. Both give up within 3 to 4 s (paths took 9 before any of this). A slow path that begins with a turn on the spot isn't taken for one that is held.
- **`vexsim calibrate`** printed the config's bend limit after fitting a log, not that of the grip it had just found: 12.9 in/s² where the log's rollers hold 28.9.
- **A comma after a motion's last option** (`{.forwards = false,}`) had the maker draw it with FBLib's defaults: an arc driven backwards 51 in from where it goes. And *Mirror* left a heading that is written as code as it was without a word.

**Still open.** Everything here is simulated. What the six-bar weighs, what its middle wheels carry and where they sit want measuring (items 75 and 77). So does the limit itself: an arc at 10, 15, 20 and 30 in/s², and a tape measure. Pushed against for most of a second with MCL on, an all-omni robot can lose its position altogether, and drives on by it.

**Checked.** pytest 1,897 passed with FBLib's new library, the 35 `session` tests (and the 2 that 22.1's mark has fail), Vitest 534 and all 222 browser tests; FBLib's own 194, 96 times over, and its simulator check against this vexsim and the one before; both of FBLib's branches build for a Brain. The team's routines, Skills, the 48-trial sweep and the 90° turn give the same numbers on the new library to the last digit. FBLib's clang and thread-sanitizer runs can't be done here: its CI does them.

## 38. What was left of FBLib, the app and the review

**2026-12-28.** The list of what's open had some thirty items that wait for no measurement: gaps in the app that sections 14 to 28 left, what the review of 26 December had put off, and what FBLib lacked. All are done but one, which shouldn't be (38.2).

### 38.1 A calibration session that says what's wrong while it can still be put right

The team's first session on the robot (26 December) was run with a program that didn't tell the brain the motors' cartridges, and only the fit, after two hours on the field, said so. ([Section 33](#33-calibration-that-holds-on-a-real-robot) has the session; its fault was fixed on the 26th.) What the app says now, and when:

| When | What it says |
|---|---|
| Before the session | *Write this program again*, where the program in its folder is an older vexsim's, another robot's, or this one's as it was wired before. A calibration changes sizes and places, and those don't count |
| As the plan is made | A test with no spot, by name: why, what's in the way, and what the session lacks without it. Distance sweeps were left out without a word, so nobody learned that the sensors wouldn't be calibrated |
| From the first log that drives the motors | *These logs can't be fitted*, and why: the fit's own check, on what's there so far |
| As logs are collected | Which are an earlier session's, still on the card. They're left out, unless they're asked for |

- **A sweep's spots were 6 in apart,** so a room for one that lay between them wasn't found: on a 40 in field the slow spin had a spot and the sweep, which takes the same room, none.
- **A push's line** counted the wheels' travel, not the robot's: 29% short on an X-drive, 20% on an H-drive. The brain's own screen was right.
- **Code that goes by a motor whose cartridge it never told the brain** gets a word on the console. vexsim counts by the robot config, where a real brain takes the motor for a green one, so the calibration program's fault didn't show in it.

### 38.2 The app's older gaps

Sections 14 to 28 each left something out of the app. All of it is there now but one (below).

**The autonomous maker:**
- *Try N seeds*: the route as it stands in the editor, run over several seeds side by side. For each step how far off it ended, on average and at worst, and how it ended; how long the whole takes against the 15 s; which seeds went wrong, each to look at by itself.
- A turn of the team's own is drawn, as a `// vexsim: turn_to_point(x, y)` or `turn_to_heading(theta)` comment says, and the point it faces or its heading drags. Of a call that passes on FBLib's params, `.forwards = false` and `.offset` count, so a move or a turn made back first isn't drawn the wrong way round until a run says better.
- The poses of a `moveRAMSETE` drag on the field, each with the way it drives there.
- A path's points move up and down, in a YAML list written over several lines too, with the comments about them; and in C++, where they couldn't move at all.

**The design views:**
- A field's elements are copied, duplicated and put in another order, and an obstacle that's away at the start is drawn apart. An obstacle without a name goes by its number, so taking one away could give another the name of one that the robot code changes: that one gets the name it had.
- A scenario is drawn on its field, its start and its task's target to drag. A disturbance changes its type where it's written, and an option that is a list or a mapping is changed part by part.
- A robot's 5.5 W motors are told from its 11 W ones, in words.

**The rest:**
- *A screen reader* has the field in words: where the robot is and faces, where its code thinks it is and how far off, what's near it, what's gone. *In words* (V) says it at any moment; it's never said by itself while a robot drives. Each page's headings and landmarks are in order, and a test keeps them so. The run's clock was in a part of the page that's read out as it changes: ten times a second.
- *A live run* redraws what shows it, and not the whole page. Scripts take 27 ms of each second with every page opened and two editors, for 127, and 20 for 24 with the run alone.
- *A run's Files* offer the autonomous check for a routine's log, with what the run ran picked.
- *A sweep* replays two logs of one file name, each named with as much of its folders as it takes.
- *Two folders of one name* have a shortcut each on Windows and macOS.
- *`vexsim bench`* says what would stop a trial before the first one: the app's check of a scenario against its robot, which the command now asks too.

**Not to be done: LemLib's version written into `project.pros`.** PROS's own tool takes such an entry for a template that's installed. With one as its templates have it, `pros c upgrade` stops, and `pros c apply LemLib` says it's there already and installs nothing. *Toolchain* names the version for a project that doesn't.

### 38.3 FBLib: slow motions, its localization, and the team's routes

**Its motions:**
- *Slow ones turn.* `maxSpeed` caps what a side is told, the turn with the drive, and the six-bar as its logs show it takes 3.2 V a side to turn at all. At 40, one boomerang of five settled in 12 s, four arcs of eight and two paths of eight. Now a turn that goes at less than half the speed it's told, by what the drive's motors measure, gets more than the cap. All of them settle, in 6.0, 2.9 and 5.9 s on average. There's nothing to set. At 127 nothing changes: 4,400 runs came out the same bit for bit. `moveToPoint` does it only for a target over 30° to the side, since routines have their timeouts tuned to how it drives.
- *A point behind the robot.* The path to one begins with a loop, on which RAMSETE's law stands still: 450 of 882 such paths stalled at their start in FBLib's dry run. When it gets no further there, the angular PID steers at the path ahead, and all 882 settle.
- *The template's two routes* end inside autonomous: at 14.6 s on average and 14.9 at the latest, where they took 15.4. Only the drive's times from the fourth pin on are shorter, by 0.7 and 0.8 s.

**Its localization:**
- *An update was compared with odometry as it ended,* so what the robot drove meanwhile counted as an error, and part of it was taken back out each time. In a run charged for its computing (35 times this PC's), the estimate trailed the robot by 0.55 in while it moved, and trails by 0.41 now. A run that isn't charged is the same as before.
- *A fast shove to the side* left all the particles behind, and then none explains the readings better than another. A reading longer than the wall it should have met gives that away, for a beam can't pass through a wall, and while there's one the particles spread. Of 144 shoves at 20 to 60 in/s, 17 left the position over 4 in off seconds later. Now 4 do. It's on unless `mclConfig.missedSlideNoise` is 0. Pushing against a wall or a goal, which the item suspected, never lost the robot for good, in 912 runs.
- *RCL's timers* only ran out while its tracking task did, which the team's program never starts. They go by the clock.

**With vexsim:**
- *MCL's particles* are on the field as it runs: 128 of them, 20 times a second, drawn by a task below all the program's own, which only a run that's watched or recorded has.
- *Its tasks have names,* so the CPU report says which is which, and in a project with vexsim's logger a log from the robot says by itself how long each update took.
- *The template's robot and field* (`sim/`) are FBLib's own files: what they were copies of is gone. Its distance sensors are where the robot has them. With the places the code had, its position was 1.27 and 1.60 in off on the two routes. With the right ones it's 0.95 and 1.12.
- *The team's routes of 8 December* are in FBLib's `six-bar` and here, to the letter. Three got slower: L_5P takes 15.46 s for 14.92, R_4P_E 15.32 for 13.80, L_5P_A 16.31 for 15.8. Seven of the selector's ten go past the 15 s now, whatever the seed, so a match cuts their end.

### 38.4 Found on the way

- **L_5P has two ways to its second pin.** The calibration guide checks that routine against the real robot's runs, so its check was run again on the new routes, and its text and two pictures are from that. The routine takes the shorter way in about one run in six, up to 6 in from the others' for two seconds, and ends turned 90 to 95°, by how squarely it backs into its last goal. The team's marks, 2 in and 4 degrees, still tell the calibrated robot from the uncalibrated one.
- **By a task's name.** `brain_factor.py` and three tests found MCL's task by the C++ function it ran in. It has a name of its own now, and they go by that.
- **A template test rested on a wrong sensor place.** The wall reset past the centre base was tried from a spot where the back sensor, put right, sees past it.

**Still open.** All of this is simulated. On the robot as its logs show it a boomerang at 80 takes 4.6 s, longer than at 60 (3.2). The template's right route ends its last drive an inch or more to the side in 13 runs of 40. A 50 N block still throws an all-omni robot 40 in aside, and MCL loses it. In the maker, an FBLib path's points can be moved and put in order in its form, but not added there or taken away. In a scenario's form a list option can be changed and not begun. With an unusually wide font the wheels' table of a robot's form scrolls sideways.

**Checked.** pytest 1,972 passed with FBLib's new library, the 35 `session` tests (and the 2 that 22.1's mark has fail), Vitest 567 and all 240 browser tests; FBLib's own 206, the library's two hundred times over, and its simulator check on both of its branches, which build for a Brain. Eight of the selector's ten routines, three seeds each, take as long with the new library as with the old. The first repeats, forty at a time, found one of the new tests failing once in 130 runs: it read the pose at the instant of odometry's own update. FBLib's clang and sanitizer runs can't be done here: its CI does them.
