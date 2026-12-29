# vexsim

A VEX V5 robot simulator for testing localization and motion-control code before it runs on the robot. It models:
- **drive physics**: wheel slip and drift on omni, traction and mecanum wheels; tank drives, X-drives, mecanum drives and H-drives; weight transfer; collisions with the field walls;
- **the V5 motor**: its torque-speed curve, firmware velocity, position and hold loops, current limiting, heating and thermal derating, and battery sag;
- **mechanisms**: lifts, intakes and arms, with loads, friction and hard stops;
- **sensors**: motor encoders, IMU, rotation sensors (tracking wheels), distance sensors and the GPS, with realistic latency, noise and per-device errors;
- **game elements**: fixed obstacles (some low enough to drive over) and pieces the robot pushes around.

You can write robot programs in Python against a PROS 4-style API, or **run your PROS 4 C++ project, LemLib included, without changing it**. You can benchmark algorithms over hundreds of randomized trials, and calibrate the physics to your own robot with a session of tests on your field ([a step-by-step guide](docs/calibration_guide.md), for students).

This README is the complete guide: how to use every feature, and what every module does. The [`docs/`](docs/) folder goes deeper on a few topics (where each physics parameter comes from, worked examples, a real team's port, the calibration guide), and each section links to it.

![The viewer after the example tour](docs/img/viewer_tour.png)

## Contents
1. [Install](#1-install)
2. [Quick start](#2-quick-start)
3. [Concepts: units, frames, time, randomness](#3-concepts-units-frames-time-randomness)
4. [Describing a robot](#4-describing-a-robot)
5. [Describing a field](#5-describing-a-field)
6. [Running a simulation: `vexsim run`](#6-running-a-simulation-vexsim-run)
7. [The browser app: `vexsim ui`](#7-the-browser-app-vexsim-ui)
8. [Writing robot programs in Python](#8-writing-robot-programs-in-python)
9. [Running PROS 4 and LemLib C++ code](#9-running-pros-4-and-lemlib-c-code)
10. [Analysis commands: motor curves, drift, odometry, MCL logs](#10-analysis-commands-motor-curves-drift-odometry-mcl-logs)
11. [Benchmarking algorithms: `vexsim bench`](#11-benchmarking-algorithms-vexsim-bench)
12. [Calibrating to your robot](#12-calibrating-to-your-robot)
13. [Porting a team's code](#13-porting-a-teams-code)
14. [Using vexsim as a Python library](#14-using-vexsim-as-a-python-library)
15. [Module reference: what each part does](#15-module-reference-what-each-part-does)
16. [The physics models](#16-the-physics-models)
17. [Limits: what isn't modeled](#17-limits-what-isnt-modeled)
18. [Developing vexsim](#18-developing-vexsim)

---

## 1. Install
vexsim needs **Python 3.11 or newer**.

**Windows (PowerShell)**
```powershell
py -3.11 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -e ".[dev,viz,ui]"
```

**Linux / macOS**
```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[dev,viz,ui]"
```

| Extra | Adds | Needed for |
|---|---|---|
| (none) | numpy, pydantic, PyYAML | everything headless: configs, simulation, benchmarks, calibration fits |
| `viz` | matplotlib, pygame | the live viewer, screenshots, every plot and chart |
| `ui` | FastAPI, uvicorn, websockets | the browser app, [`vexsim ui`](#7-the-browser-app-vexsim-ui) |
| `dev` | pytest, ruff, and the browser app's server packages | running the tests and the linter |

The `vexsim` command is installed with the package (`python -m vexsim` works too).

### C++ toolchain (only for running PROS C++ code)
vexsim compiles PROS projects for your PC with g++ 11 or newer. With the same compiler it also compiles its own physics step, which makes every simulation faster: about twice as fast for a C++ project, five times for a Python program. Without a compiler everything but C++ code still runs, on the Python step: [the same numbers](#the-physics-step-python-or-compiled), more slowly.
- **Windows:** install MSYS2 from https://www.msys2.org (default folder `C:\msys64`). In the "MSYS2 UCRT64" terminal, run `pacman -S --needed mingw-w64-ucrt-x86_64-gcc`. vexsim finds it in `msys64` or `msys2` at the top of any drive. Otherwise add `...\ucrt64\bin` to your PATH, or set `VEXSIM_CXX` to the full path of `g++.exe`. For the app, *Compiler* under *Toolchain* on its *Build* page does the same.
- **Linux:** `sudo apt install g++` (or your distribution's equivalent).
- **macOS:** `brew install gcc`, then set `VEXSIM_CXX=g++-14` (or the version you installed). For the app, you can set *Compiler* under *Toolchain* on its *Build* page instead: the app uses it however it's opened, a shortcut too. The commands at a terminal read only the variable.

Then check it:
```
vexsim doctor
```
```
[ ok ] compiler   /usr/bin/g++
                  g++ 13.3.0, target x86_64-linux-gnu, thread model posix
[ ok ] build      test program compiled and linked in 2.0 s
[ ok ] run        tasks, delays and mutexes run in lockstep with simulated time
[ ok ] physics    the compiled step, built in 0.4 s: on its check it agreed with the Python step to 2e-14
```

| Environment variable | Effect |
|---|---|
| `VEXSIM_CXX` | the g++ to use |
| `VEXSIM_CACHE_DIR` | where builds go (default `%LOCALAPPDATA%\vexsim\build` on Windows, `~/.cache/vexsim/build` elsewhere) |
| `VEXSIM_LEMLIB_SOURCE` | a LemLib source checkout to build from, instead of downloading the release (for working offline) |
| `VEXSIM_LEMLIB_VERSION` | the LemLib version for a project that uses LemLib but whose `project.pros` doesn't say which (for example `0.5.6`) |
| `VEXSIM_STEP` | which [physics step](#the-physics-step-python-or-compiled) runs: `python`, `compiled` (an error where it can't be had) or `check` (both, compared at every step: slow). Unset: the compiled one wherever it builds |
| `VEXSIM_PROS` | the PROS CLI that collects calibration logs over USB (`pros terminal`), where `pros` isn't on PATH: its name or its full path (default `pros`). `vexsim calibration collect --usb` runs it when there's no `--command`, and so does the app's *Over USB…* |
| `VEXSIM_USER_DIR` | where the app keeps this computer's settings, `preferences.json`, and the folders vexsim was started on, `folders.json` (default `%LOCALAPPDATA%\vexsim` on Windows, `~/.cache/vexsim` elsewhere) |

The app's *Build* page sets `VEXSIM_CXX`, `VEXSIM_LEMLIB_SOURCE`, `VEXSIM_LEMLIB_VERSION`, `VEXSIM_STEP` and `VEXSIM_PROS` for the app, under *Toolchain* ([section 7](#7-the-browser-app-vexsim-ui)): saved once, they're used for every folder it opens, however it's opened. A variable already set when vexsim starts wins over what's saved there, and the commands at a terminal read only the variables.

---

## 2. Quick start
Every command below runs from the repository root, with the example files.

**Or use the browser app** for the same runs, picked from lists instead of typed ([section 7](#7-the-browser-app-vexsim-ui)):
```
vexsim ui            # in your browser; or --window, in a window of its own
vexsim vscode        # once: then "vexsim: Open the app" in VS Code shows it beside your code
```

**Check a robot config and see what the simulator builds from it:**
```
vexsim validate-config examples/robots/full_omni_6m.yaml --field examples/fields/v5rc_empty.yaml
```
```
Robot  examples/robots/full_omni_6m.yaml
  name        Example 6-motor full omni
  body        6.50 kg (14.3 lb), footprint 15.0 x 15.0 in, CG (0.0, 0.0, 3.5) in
              yaw inertia 0.157 kg*m^2 (auto: uniform box)
  drivetrain  differential, 6 wheels (6 omni)
    left      motors 1, 2, 3 | blue 600 rpm | ratio 36:48 -> 450 rpm | 3.25 in -> 76.6 in/s free speed
    right     motors -4, -5, -6 | blue 600 rpm | ratio 36:48 -> 450 rpm | 3.25 in -> 76.6 in/s free speed
    top speed forward 76.6 in/s, turning 731 deg/s (kinematic, rated motor speed)
  sensors     port 10  imu       at (0.0, 0.0) in, mount yaw 0 deg, noise default
              ...
Result: OK (0 error(s), 0 warning(s))
```

**Drive the robot yourself** in the viewer (W/S throttle, A/D turn; press H for every key):
```
vexsim run examples/robots/full_omni_6m.yaml
```

**Run the example Python program**, a tour of every chassis motion:
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py
```

**Run a PROS 4 C++ project** (needs the toolchain above):
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/pros_projects/minimal_pros4 --start 0,0,90
vexsim run examples/robots/lemlib_example.yaml --program examples/pros_projects/lemlib_template --start 0,0,90
```

**Run without a window**, log telemetry, save the last frame, and plot the log:
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py --headless --record tour.csv --screenshot tour.png
vexsim plot tour.csv --out telemetry.png
```

**Try the other drivetrains, and the game's field with its goals and game objects:**
```
vexsim run examples/robots/mecanum_4m.yaml --input examples/inputs/strafe_square.csv --start=-12,12,0
vexsim run examples/robots/full_omni_6m.yaml --field examples/fields/v5rc_override.yaml --start=-48,0,0
```

**Benchmark two path followers over 20 randomized trials each:**
```
vexsim bench examples/scenarios/s_curve.yaml --seeds 20
```

### The example files
| Folder | Contents |
|---|---|
| `examples/robots/` | `full_omni_6m` (6-motor full-omni tank with tracking wheels, IMU and a distance sensor: the main example), `traction_6m` (traction wheels in the middle), `xdrive_4m`, `mecanum_4m`, `hdrive_5m`, `shaped_6m` (a body that isn't a rectangle: a round bumper and a clamp), `lemlib_example` (the robot LemLib's example program configures), `1239e_six_bar_cad` (a real team's six-bar robot as its CAD has it, with the middle pair of wheels it leaves out, and as calibrated since: six omni wheels of 2.72 in, sold as 2.75, a tracking wheel, six distance sensors, a six-bar lift with a claw, and 5.5 W motors among its 11 W ones), and `1239e_six_bar_cad_match`, the same robot as it plays a match (lift motor 20 unplugged) |
| `examples/fields/` | `v5rc_empty` (walls only), `v5rc_override` and `v5rc_override_skills` (the 2026-27 game's field as its drawings and CAD have it, head to head and as Skills starts: below), `override_2026-27` (that field with its Toggles and tape) and `override_2026-27_no_pieces` (the same without its pins and cups, to calibrate a robot on) |
| `examples/programs/` | `tour.py`: a Python program that runs every chassis motion, and numbers its stops on the field; `tank_drive.py`: tank driver control only, to drive or to follow a log |
| `examples/inputs/` | `strafe_square.csv`: scripted controller input |
| `examples/pros_projects/` | `minimal_pros4` (its own tracking-wheel odometry, driving a square), `lemlib_template` (LemLib's own example program), `lemlib_bench` (LemLib motions as benchmark controllers), `calibration` (the calibration routine for `full_omni_6m`), `1239e_six_bar_fblib` (team 1239E's program for its six-bar robot, on [FBLib](docs/fblib.md): FBLib's `six-bar` branch, with its support for the simulator) |
| `examples/scenarios/` | benchmark scenarios: `s_curve`, `pose_approach`, `lemlib_vs_python`, `straight_caps` (full power across the field, with and without a firmware that holds the motors to their rated speed), `1239e_six_bar_fblib_turn_90` (the six-bar program's own turn, its gains varied) |
| `examples/scripts/` | `calibration_guide_pictures.py`: makes [the calibration guide](docs/calibration_guide.md)'s pictures, from a whole session on a simulated 1239E six-bar; `fetch_fblib.py`: gets [FBLib](docs/fblib.md) as vexsim runs it; `make_override_field.py`: writes the game's field from its drawings and CAD; `exported_motions.py`: runs vexsim's own motions, as an export has them, on many paths and robots, shoved and blocked, and says how they end; `python_motions.py`: the same for the Python chassis' motions; `plan_marks.py`: runs the marks of the plan's phases 18 to 25 again, and says which are met ([docs/benchmarking.md](docs/benchmarking.md#the-plans-marks)); `brain_factor.py`: how much slower than this PC a Brain is, by a robot's MCL logs; `mcl_particles.py`: what more MCL particles buy and what they cost ([docs/benchmarking.md](docs/benchmarking.md#cpu-budgets-for-pros-programs)) |
| `examples/fblib/` | how [FBLib](docs/fblib.md), which is another repository, is fetched and tested here ([section 9](#another-library-fblib)) |
| `examples/logs/` | `full_omni_routine.csv`: the calibration routine as a robot logs it, recorded in the simulator by `full_omni_6m` with its wheels' friction and its battery changed, to fit the parameters back ([section 12](#12-calibrating-to-your-robot)); `left40_simulated.1239e`: an MCL log in 1239E's format, written in the simulator by the team's 2026-27 robot running its Left 40 (that robot and its code are no longer among the examples), to play and replay ([section 7](#7-the-browser-app-vexsim-ui)) |
| `.vexsim/` | for `vexsim ui` ([section 7](#7-the-browser-app-vexsim-ui)): `launch.yaml`, the saved runs (the examples, the six-bar program's routines among them, and two that replay MCL logs), and `sweeps.yaml`, two sweeps: the six-bar program's localization against odometry alone, and its Skills run with 256 to 2,048 particles |

---

## 3. Concepts: units, frames, time, randomness
### Units
| Where | Units |
|---|---|
| Physics, sensors, internal math | SI: m, kg, s, rad, N, N·m, V, A |
| Config files, CLI output, logs, robot-code API | VEX: inches, degrees, rpm, mV; kg for mass |

Conversions happen only at those boundaries (`vexsim/units.py`).

### Frames and angles
- **Robot frame:** origin at the center of the footprint (or wherever a `shape` puts it: its parts are placed around the origin), **+x forward, +y left**, +z up. Angles are counter-clockwise from +x, seen from above. Everything you place on the robot (`pos_in`, `cg_in`) uses this frame.
- **Field frame:** origin at the field center, axes parallel to the walls, angles counter-clockwise from +x. The walls' inside faces are at `x = ±size_in[0]/2` and `y = ±size_in[1]/2` (144 × 144 in by default).
- **Poses** in vexsim (`--start`, Python programs, scenarios, telemetry) are `x, y` in inches and a heading in degrees **counter-clockwise from +x**.
- **PROS and LemLib** use heading **clockwise from +y**. Robot code never sees vexsim's frame: the IMU reads clockwise-positive as on the V5, and a pose reported by C++ code (LemLib's, or `vexsim::report_pose`) is converted. To start the simulated robot where LemLib's `chassis.setPose(x, y, theta)` says it is, use `--start x,y,(90 - theta)`. LemLib's (0, 0, 0) faces +y, so it is `--start 0,0,90`.

### Time and determinism
- Simulated time is an integer number of **microseconds**, so long runs never drift. The physics steps every **1 ms**.
- Each tick at time `t`: every due event fires in priority order (sensors at -100, controllers at 0, recorders at 100; ties in registration order), so a controller sees that tick's readings; then every physics system steps from `t` to `t + 1 ms`.
- Robot code takes no simulated time, unless a C++ program is [charged for it](docs/cpp.md#charging): Python programs run between `yield`s, and C++ tasks run until they block (`pros::delay`, mutexes, notifications). So a run is **identical every time** for the same seed, at any speed, console output included.

### Randomness
- Every random number comes from a named stream derived from the run's seed (`--seed`, default 0): `sensor.imu.10`, `sensor.rotation.11.static`, and so on. Adding or removing a sensor never changes the noise another sensor sees, which keeps comparisons between robot configs fair.
- The same seed with the same versions of numpy and vexsim, and the same physics step, gives bit-identical runs. Results can differ across platforms or library versions.

### The physics step: Python or compiled
- The 1 ms step is written in Python and NumPy: that's the model, and what the documents describe. Where there's a C compiler (the one that builds PROS projects), vexsim also compiles a copy of the step's arithmetic in C, checks it against the Python step, and uses it from then on. Nothing has to be set up: the first simulation after installing builds it (half a second), and `vexsim doctor` says which step runs and why.
- **The two give the same results.** From the same state, a step of each agrees on every number to better than one part in 10⁹ (measured: about one in 10¹³, which is rounding), and a whole run stays within a nanometre of its twin. They aren't the same digits: a compiler doesn't round a sum in the order NumPy does.
- So a result doesn't depend on which step ran, to any size that matters. If you want the very same digits on two computers, give both the same step: `VEXSIM_STEP=python` works everywhere (in the app, *Physics step* under *Toolchain* on the *Build* page). A run recorded in the browser app says which step made it (hover over it in *Runs*; `physics` in its `run.json`).
- `VEXSIM_STEP=check` runs both steps at every step and stops if they disagree: for whoever changes the physics ([Developing vexsim](#18-developing-vexsim)), or a run whose numbers look wrong (in the app, *check* under *Physics step*).

### Truth and belief
The simulator always knows where the robot really is (the **true pose**, drawn solid in the viewer). Robot code and localizers only see sensor readings and produce an **estimated pose** (the blue outline). Every comparison vexsim makes (in the viewer, telemetry, benchmarks and `vexsim run`'s headless summary) is the estimate against the truth.

---

## 4. Describing a robot
A robot is a YAML file. Copy `examples/robots/full_omni_6m.yaml`; its comments explain every field. Or let the browser app write it: its *New robot…* draws the robot and fills in its drive, mechanisms and sensors with forms ([section 7](#7-the-browser-app-vexsim-ui)). Here is every section:

```yaml
version: 1
name: Example 6-motor full omni

body:
  mass_kg: 6.5
  inertia_kgm2: auto            # auto = uniform box over the footprint, m(L^2 + W^2)/12; or a number in kg*m^2
  footprint_in: [15, 15]        # length (x) by width (y)
  cg_in: [0, 0, 3.5]            # x, y, height above the floor
  battery: v5_default

drivetrain:
  type: differential            # differential | xdrive | mecanum | hdrive
  wheels:                       # every wheel, listed explicitly
    - {name: lf, pos_in: [ 5.5,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
    - {name: lm, pos_in: [ 0.0,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
    - {name: lb, pos_in: [-5.5,  6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
    - {name: rf, pos_in: [ 5.5, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
    - {name: rm, pos_in: [ 0.0, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
    - {name: rb, pos_in: [-5.5, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25}
  gearing:                      # gear groups: motors geared to wheels
    left:  {motors: [1, 2, 3],    cartridge: blue, ratio: "36:48", wheels: [lf, lm, lb]}
    right: {motors: [-4, -5, -6], cartridge: blue, ratio: "36:48", wheels: [rf, rm, rb]}

mechanisms:                     # optional: lifts, intakes, arms
  lift: {motors: [7, -8], cartridge: red, ratio: "12:60", load_torque_nm: 2.0, range_deg: [0, 120]}
  intake: {motors: [9], cartridge: blue}

sensors:
  - {type: imu, port: 10, pos_in: [0, 0], mount_yaw_deg: 0, noise: default}
  - type: rotation              # vertical (forward-tracking) wheel
    port: 11
    reversed: false
    tracking_wheel: {pos_in: [0, -1.5], heading_deg: 0, diameter_in: 2.0}
  - type: rotation              # horizontal (sideways-tracking) wheel
    port: 12
    tracking_wheel: {pos_in: [-3, 0], heading_deg: 90, diameter_in: 2.0}
  - {type: distance, port: 13, pos_in: [7, 0], heading_deg: 0}
  - {type: gps, port: 15, pos_in: [0, -4], mount_yaw_deg: 180}

overrides:                      # optional: any model parameter
  wheel.omni.lateral_mu: 0.25
```
(The `mechanisms:`, the GPS and the override are added for illustration; the example file has none of them.)

### Body
| Key | Meaning |
|---|---|
| `mass_kg` | the whole robot, mechanisms included |
| `inertia_kgm2` | yaw inertia; `auto` treats the robot as a uniform box over its footprint (a uniform plate over its `shape`) |
| `footprint_in` | length × width, centered on the robot origin. It collides with walls, obstacles and pieces, and every wheel and sensor must be inside it. |
| `shape` | instead of `footprint_in`, for a robot that isn't a rectangle: rectangles, circles and outlines ([below](#a-robot-that-isnt-a-rectangle-shape)) |
| `cg_in` | center of gravity (x, y, height); the height sets the weight transfer |
| `battery` | `v5_default` (the only preset) |

### A robot that isn't a rectangle: `shape`
Instead of `footprint_in`, a body can have a `shape`: rectangles, circles and closed outlines, in inches in the robot frame, placed around the robot's origin. Where parts overlap they merge, and only the shape's outside edge touches walls, field elements and pieces: a goal post or a ball settles into a notch, touching both sides, and a round bumper meets a wall wherever it bulges most. From `examples/robots/shaped_6m.yaml`:
```yaml
body:
  mass_kg: 6.5
  inertia_kgm2: auto            # a uniform plate over the shape
  shape:
    - {type: rect, pos_in: [0, 0], size_in: [12, 14]}       # the drive base
    - {type: circle, pos_in: [-6, 0], diameter_in: 6}       # a round bumper at the back
    - type: outline                                         # the clamp, with its notch
      points_in: [[6, 7], [9, 7], [9, 2.5], [7, 0], [9, -2.5], [9, -7], [6, -7]]
  cg_in: [0, 0, 3.5]
```

| Part | Keys |
|---|---|
| `rect` | `size_in`: length (along its heading) by width; `pos_in`: its center (default `[0, 0]`); `heading_deg` (default 0) |
| `circle` | `diameter_in`; `pos_in`: its center (default `[0, 0]`) |
| `outline` | `points_in`: three or more points, joined in order by straight edges, and the last back to the first. The edges mustn't cross. |

- The origin is what the robot's pose, `--start` and odometry offsets refer to. It needn't be the middle of the shape.
- `inertia_kgm2: auto` is a uniform plate over the shape (for a single rectangle, the footprint's box).
- The wheels, sensors and CG must be inside the shape, and its box (in the robot's own frame) must fit the 18 in starting size. A part that touches no other part is a warning: it still moves with the robot.
- Moving mechanisms don't change the shape, and the shape has no height: it touches whatever is in the way, at any height.
- The field view, the editor's diagram and the pygame viewer draw the shape. On the field, an arrow from the origin marks its front, and the start pose is dragged by the shape itself.

### Drivetrain
**Wheels.** Each wheel has a `name`, a position `pos_in`, a `type` (`omni`, `traction` or `mecanum`) and a `diameter_in`.
- `heading_deg` is the direction the wheel rolls when its gear group turns forward. Differential wheels use 0. H-drive strafe wheels use 90, so positive strafe pushes the robot left. X-drive wheels use ±45 (front-left -45, front-right 45, back-left 45, back-right -45 in the examples, so driving ahead turns every group forward).
- `drop_in` (0–0.5) lowers a wheel, as in a drop-center drivetrain; a lowered wheel carries more weight.
- `roller_angle_deg` (mecanum only, required) is the axis of the rollers touching the ground, counter-clockwise from the rolling direction: usually -45 at front-left and back-right, and 45 at front-right and back-left. Check it in the viewer: the left stick's sideways axis should strafe the robot that way.

**Gearing groups** tie motors to wheels; all wheels in a group turn together.
- `motors`: smart ports. A **negative port means reversed**, as in PROS 4, and a group's positive direction always rolls its wheels forward.
- `cartridge`: `red` (100 rpm), `green` (200) or `blue` (600), for the 11 W motor; or `5.5w` for the 5.5 W motor, which has no cartridge (a fixed 200 rpm, half the power, [models.md](docs/models.md#v5-smart-motor-55w-the-same-model-its-own-numbers)).
- `motors_5_5w` (optional): the 5.5 W motors among an 11 W cartridge's `motors`, by port, as in a drive that mixes them. They're geared to turn the wheels as fast at their 200 rpm as the cartridge's motors do at theirs: in a blue 36:48 group, 2.25:1 up, to the same 450 rpm.
- `ratio`: wheel speed / motor speed. `"36:48"` means 36 teeth on the motor side driving 48 on the wheel side (0.75×). A bare number works too. Write it quoted or not: vexsim reads `36:48` as text, where plain YAML would read the number 2208.

| `type` | Gearing groups | Checks |
|---|---|---|
| `differential` | exactly `left` and `right` | wheels parallel to x, each side on its own side |
| `hdrive` | `left`, `right`, plus one or more strafe groups (any names) | as differential; strafe wheels perpendicular |
| `xdrive` | any, usually one per wheel | must be able to strafe; warns about non-omni wheels |
| `mecanum` | any, usually one per wheel | must be able to strafe; warns about non-mecanum wheels |

Any wheel type works in any drivetrain: a tank drive with traction wheels in the middle is `differential`.

**Turning at speed.** `max_lateral_accel` (optional, in/s²) is how hard the paths that vexsim's own motions plan may turn: speed² × curvature, for a route's `ramsete` and `arc` steps and a benchmark's `vexsim_motions`. Without it, it's half the sideways grip the wheels have as the robot turns. It changes no physics: a robot sent round a bend harder than it grips still slides.

### Mechanisms
Motors that drive something other than the wheels. Each mechanism is one output (a lift's spool, a roller, an arm's pivot) with its own motors:

| Key | Meaning (all at the output) |
|---|---|
| `motors`, `cartridge`, `motors_5_5w` | as for gearing groups; positive is the motors' positive direction |
| `ratio` | output speed / motor speed: `"12:48"` is a 4:1 reduction (default 1) |
| `inertia_kgm2` | the load's inertia (the motors' own is added) |
| `load_torque_nm` | a constant torque pulling toward negative angles: a lift's weight times its spool radius |
| `friction_nm` | Coulomb friction; a lighter load stays put |
| `range_deg` | hard stops `[low, high]`, in output degrees from the start, so `low <= 0 <= high`. A lift that starts at the bottom has `low: 0`. |
| `powered_by_drive` | `true` where the drive's motors turn it too, by gears or a chain (default false). Only the motor rules read it: `override` doesn't allow one ([below](#validation)), and the simulation doesn't model the link. |

Mechanism motors are full V5 motors on their ports: robot code drives them like any motor, they draw from the battery, and telemetry records each output's angle (`lift_deg`). A mechanism doesn't push the chassis or pick anything up.

### Sensors
Every sensor has a `type`, a `port` and a [noise preset](docs/sensor-presets.md). Use `uncalibrated` to model a new build or `calibrated` to model residual errors. The default retains the legacy noise settings.

| `type` | Keys |
|---|---|
| `imu` | `pos_in`, `mount_yaw_deg`; optional `scale_error`: this IMU's measured error, (reading − true) / true over a full turn, e.g. `0.002528` for one that reads 360.91° per real turn. Without it each simulated IMU draws a random one. Optional `scale_error_cw` and `scale_error_ccw` take priority in their respective directions. |
| `rotation` | `reversed`; optional `tracking_wheel: {pos_in, heading_deg, diameter_in}`. A tracking wheel's `heading_deg` is the direction of travel it measures: 0 for vertical (forward), 90 for horizontal (sideways). |
| `distance` | `pos_in`, `heading_deg` (where the beam points); optional `height_in`: the beam's height above the floor, so field elements no taller than that pass under it; `occlusion` and `occluders`: what it reads that isn't on the field; `glancing_short`: how often it reads walls met 35–50° off square short; `size_gain`: its object sizes against the other sensors'; `latency_ms` for this port and `scale` and `offset_in` for its bias, reading (1 + scale) × distance + offset ([docs/models.md](docs/models.md#sensors-vexsimdevices)) |
| `gps` | `pos_in` (where the sensor sits), `mount_yaw_deg` (where its camera faces; 180 = backward) |

Odometry offsets are measured from the footprint center: a vertical wheel by its `y` (+left), a horizontal wheel by its `x` (+forward).

### Overrides
`overrides:` changes any model parameter by its dotted name. Calibration writes its results here.

| Group | Parameters (defaults) |
|---|---|
| `motor` | `reference_voltage_v` 12.8, `natural_free_rpm` 121, `natural_stall_torque_nm` 3.99, `natural_stall_current_a` 4.69, `free_current_a` 0.15, `coulomb_fraction` 0.3, `current_limit_a` 2.5, `max_command_v` 12, `rotor_inertia_kgm2` 2e-6, `friction_smoothing_rad_s` 2, `velocity_kp` 2, `velocity_ki` 20, `velocity_filter_s` 0.002, `integral_gate` 0.25, `position_kp` 15 (output values are the red cartridge's); and, both motors' unless `motor_5_5w`'s say otherwise, `voltage_cap` 0 (none; 1: voltage commands held to the rated speed), `command_latency_ms` 0 and two words: `zero_voltage` `brake_mode` (or `no_hold`, `short`, `coast`: what `move_voltage(0)` does, which nobody has measured) and `hold_target` `command` (or `rest`: where `HOLD` holds), [docs/models.md](docs/models.md#firmware-behavior-modeled) |
| `thermal` | `ambient_c` 25 (the room's temperature), `initial_c` (a motor's at the start) the room's, `winding_heat_capacity_j_per_k` 12, `housing_heat_capacity_j_per_k` 50, `winding_to_housing_k_per_w` 1.5, `housing_to_ambient_k_per_w` 4, `derate_start_c` 55, `derate_step_c` 5 |
| `motor_5_5w` | the 5.5 W motor's: as `motor`'s but `reference_voltage_v` 8, `natural_free_rpm` 300, `natural_stall_torque_nm` 0.637, `natural_stall_current_a` 3.433, `rotor_inertia_kgm2` 1e-6, `max_drive_v` 8 (output values at its 200 rpm). `max_drive_v` is the most voltage a motor puts on its windings; the 11 W motor's is the battery's (`.inf`) |
| `thermal_5_5w` | the 5.5 W motor's: as `thermal`'s but `winding_heat_capacity_j_per_k` 8.8, `housing_heat_capacity_j_per_k` 36.8, `winding_to_housing_k_per_w` 1.84, `housing_to_ambient_k_per_w` 4.91 |
| `battery` | `capacity_mah` 1100, `internal_resistance_ohm` 0.1 |
| `chassis` | `wheel_stiffness_n_per_m` 20000, `gravity_m_s2` 9.81 |
| `wheel.omni` | `longitudinal_mu` 0.9, `slip_velocity_m_s` 0.03, `lateral_mu` 0.2 (**controls drift**), `lateral_velocity_m_s` 0.02, `rolling_resistance` 0.1, `rolling_velocity_m_s` 0.02, `mass_kg` 0.06 |
| `wheel.traction` | `mu` 1.1, `slip_velocity_m_s` 0.03, `rolling_resistance` 0.12, `rolling_velocity_m_s` 0.02, `mass_kg` 0.07 |
| `wheel.mecanum` | `grip_mu` 0.8, `slip_velocity_m_s` 0.03, `roller_mu` 0.15, `roller_velocity_m_s` 0.02, `rolling_resistance` 0.12, `rolling_velocity_m_s` 0.02, `mass_kg` 0.15 |
| `field` | `wall_restitution` 0.2, `wall_friction` 0.3 |
| `sensor.motor` | `period_ms` 10, `latency_ms` 5, `counts_per_core_rev` 50, `velocity_noise` 0.005 |
| `sensor.rotation` | `period_ms` 10, `latency_ms` 5, `resolution_deg` 0.088, `noise_deg` 0.02, `diameter_bias` 0, `diameter_error` 0.005, `yaw_error_deg` 0, `scrub_bias` 0, `liftoff_over_elements` `off` (or `on`), `offset_error_in` 0.05, `scrub` 0.01, `liftoff_rate_hz` 0, `liftoff_duration_s` 0.05 |
| `sensor.imu` | `period_ms` 10, `latency_ms` 5, `calibration_s` 2, `raw_bias_deg_s` 0.3, `rate_noise_deg_s` 0.05, `bias_walk_deg_s` 0.0005, `scale_error_mean` 0, `scale_error` 0.005, `scale_temp_per_c` 0, `heading_noise_deg` 0.01 |
| `sensor.distance` | `period_ms` 33, `latency_ms` 10, `min_range_mm` 20, `max_range_mm` 2000, `short_noise_mm` 7.5, `long_noise_fraction` 0.025, `scale_error` 0, `offset_error_in` 0 |
| `sensor.gps` | `period_ms` 20, `latency_ms` 20, `position_noise_m` 0.005, `range_noise` 0.004, `heading_noise_deg` 0.3, `min_range_m` 0.3, `max_range_m` 4, `near_range_m` 0, `speed_noise` 0, `turn_noise` 0, `gyro_noise_deg_s` 0.1, `error_growth_m_s` 0.05 |

The `sensor.*` values shown are the `default` preset's; an override applies on top of each sensor's own preset. [docs/models.md](docs/models.md) gives the source of every value, and simple experiments to measure them.

### Validation

Choose `rules: override` or `rules: pinnacle` to check mounted motor power, including mechanisms and disconnected motors. A motor that's on the robot with nothing plugged into it is listed in `unplugged_motors`, by its power (11 or 5.5 W) and whether it's one of the drive's: `[{power_w: 11}, {power_w: 5.5, drive: true}]`. It counts here and does nothing in a run. The [motor rules and field guide](docs/override.md) covers the 55 W [reference tank](examples/robots/override_tank_55w.yaml), the [competition field](examples/fields/override_2026-27.yaml) and the corresponding benchmark scenarios.

`vexsim validate-config ROBOT.yaml [--rules override|pinnacle] [--field FIELD.yaml] [--strict] [-q]` prints what the simulator will build, and every problem. Exit code 0 means valid and 1 means errors; `--strict` fails on warnings too, and `-q` prints only problems. The browser app's editor ([section 7](#7-the-browser-app-vexsim-ui)) runs the same checks as you type and marks each problem at its line.
- **Structure:** a misspelled key is an error that suggests the closest valid key, and duplicate keys are errors (plain YAML silently keeps the last one).
- **Errors:** a port used twice (motors, mechanisms and sensors share ports 1–21); the CG, a wheel or a sensor outside the footprint (or the shape); both or neither of `footprint_in` and `shape`; an outline that crosses itself; wheels all in a line, or the CG outside the polygon they form (the robot would tip over); a wheel in no gear group, or in two; unknown wheel names; a mecanum wheel without `roller_angle_deg`, or roller angles on other wheels; a differential drive without exactly `left` and `right`; an X-drive, mecanum or H-drive that can't strafe independently; mechanism stops that don't contain the start; unknown or inconsistent overrides.
- **Warnings:** a footprint or shape over the 18 in starting size; a part of a shape that touches no other part; more than 88 W of motors, on the drive or in all, with no rules profile; wheels geared together with different diameters (they scrub); unusual wheel types for the drivetrain.

---

## 5. Describing a field
A field YAML gives the inside-wall size and the game elements (in the browser app, *New…* beside *Fields* writes one to start from, and a field's Design view has a form for each of these: [section 7](#7-the-browser-app-vexsim-ui)). This one is an illustration, an element of each kind; a real game's field is below:

```yaml
version: 1
name: Game elements
size_in: [144, 144]               # inside the walls; real fields measure a little less, so measure yours
elements:
  - {type: obstacle, name: barrier, shape: rect, pos_in: [0, 0], size_in: [48, 3], heading_deg: 0}
  - {type: obstacle, name: goal, shape: circle, pos_in: [-48, 48], diameter_in: 10, color: "#d33f49"}
  - {type: obstacle, name: low base, shape: rect, pos_in: [47, -23.5], size_in: [5, 5], height_in: 6, solid: false}
  - {type: obstacle, name: loader, shape: polygon, pos_in: [68.33, 58.76], points_in: [[1.87, -2.12], [1.87, 2.12], [-1.23, 1.35], [-1.23, -1.35]], bottom_in: 3.4, height_in: 14.7}
  - {type: piece, name: ball, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25, friction: 0.4, restitution: 0.3}
  - {type: autonomous_line, pos_in: [0, 0], heading_deg: 90, width_in: 2}
```

| Element key | Meaning |
|---|---|
| `type` | `obstacle` (fixed), `piece` (a movable disc: a ball, ring or cylinder by its outer diameter) or `autonomous_line` (tape on the floor, which nothing touches) |
| `pos_in` | center, in the field frame |
| `shape`, `size_in`, `diameter_in`, `points_in`, `heading_deg` | obstacles: a `rect` (length along `heading_deg` × width), a `circle`, or a `polygon`: its corners, `[[x, y], ...]` from `pos_in`, in order either way round, turned by `heading_deg` about `pos_in`. A polygon must be convex: a shape with a notch is two or more of them. A round edge is a few straight ones (an octagonal goal's cut corners, say). |
| `height_in` | obstacles: their top above the floor. Distance sensors whose beam is higher see over it. Omitted: taller than any sensor. |
| `bottom_in` | obstacles: where they start above the floor (default 0, on it). Distance sensors whose beam is lower pass under them: a loader's tube above its open bottom, a pin standing on a goal. So a real object is a few obstacles, each a band between its bottom and its top: a goal's base and its tiers, a cup's rims. Robots and pieces collide in plan (from above), whatever their heights. |
| `solid` | obstacles: `false` for an element low enough to drive over (a base the robot straddles), or one vexsim's robot can't move but a real one does (a game object it picks up). Robots and pieces pass over it; sensors still see it. The viewer draws it faint, with a dashed edge. |
| `mass_kg`, `friction`, `restitution` | pieces: mass; ground friction coefficient (default 0.4); share of speed kept in a bounce (default 0.3) |
| `color` | `"#rrggbb"`, for the viewer only. The field is drawn as seen from above: an element's taller parts over its lower ones, so its widest outline shows. |
| `seen_within_in` | obstacles: distance sensors see it only this close (a low cup, lost at range) |
| `reflectivity` | obstacles: how strongly it returns a distance sensor's light, against a wall's (default 1): the object size it reads |
| `present`, `changes` | obstacles: whether it's on the field at the start (default true), and whether the robot code may take it away or put it back with `vexsim::set_element(name, present)` (default false: it stays, whatever the code says). The code changes every obstacle of that name at once, so an object of several parts (a cup and the pin standing in it) is changed whole: its parts share a name, every one `changes`, and they all start alike (`present`). No obstacle that stays may have that name too. |
| `trajectory` | obstacles that aren't `solid`: a scripted path for the sensors to see, another robot's say. `[[3, 36, -36], [5, 36, 36]]` is seconds into the run, x and y: from `pos_in` in straight lines, then it stays at the last ([docs/mcl-replay.md](docs/mcl-replay.md#a-robot-crossing-a-beam)). |
| `placement`, `placement_group`, `wall` | obstacles, for a benchmark that moves a field's elements a little each seed: whether it's placed as an `element` (the default) or a `piece`, what it moves with (a pin with the goal it stands on), and the wall it's mounted on (`left`, `right`, `top` or `bottom`), which it slides along ([docs/override.md](docs/override.md#benchmark-variation)) |
| `role`, `length_in`, `width_in`, `heading_deg` | lines: a `divider` (the default: a run says whether its robot crossed it in autonomous), or the game's other tape, `midfield` or `load_zone`; how long and wide it is (left out: across the whole field, and a line with no width); and which way it runs (default 90, along y). With no `color` it's white. |

`placement_tolerance_in` (default 0) is how far from its place a benchmark may put each element, unless its scenario says, and `gps_strip` whether the walls have the code a GPS reads (left out: in Skills only).

Beside `elements`, a field can have `pushes: {count, distance_in, after_s, within_s}`: other robots shoving yours, `count` times at random moments between `after_s` (3) and `after_s + within_s` (12) seconds into the run, each moving it `distance_in` (4) sideways at once, or as far as what's in the way lets it, which nothing on board feels but the sensors ([docs/models.md](docs/models.md#game-elements-vexsimphysicsarenapy)).

**Competition layout.** [Override 2026–27](examples/fields/override_2026-27.yaml) adds mid-wall Toggles, finite tape segments and bounded placement offsets to the match geometry. Try `vexsim bench examples/scenarios/override_field_drive.yaml --seeds 40`. [`override_2026-27_no_pieces.yaml`](examples/fields/override_2026-27_no_pieces.yaml) is the same without its pins, cups and wall stacks, to calibrate a robot on: the plan finds room there for every one of the six-bar's tests ([docs/calibration_guide.md](docs/calibration_guide.md#37-check-the-fields-config-against-your-field)).

**A real field.** [`examples/fields/v5rc_override.yaml`](examples/fields/v5rc_override.yaml) is the 2026-27 game's (V5RC Override) as it starts head to head, and `v5rc_override_skills.yaml` as Skills starts (no pins in the goals), written by [`examples/scripts/make_override_field.py`](examples/scripts/make_override_field.py) from the game manual's drawings and the official field CAD ([docs/research/v5rc_override_field.md](docs/research/v5rc_override_field.md)): the nine octagonal goals on their stands, in bands within 0.15 in of the real goal at every height; the four loaders, lowered; the cups, pins and clusters inside the field and the wall stacks along it, each a few bands, which the robot drives through (vexsim's mechanisms can't pick them up) and the sensors see. Its notes say what's left out and what's approximated; `make_override_field.py --check` says whether the YAML is still what the script writes.

Validation: elements must be inside the walls; a polygon's corners must go once round a convex shape; a part's bottom is below its top; a name the code changes is shared only by obstacles that change and start alike; a piece that starts overlapping a wall, a solid obstacle or another piece gets a warning. Without `--field`, the robot drives on an empty 144 × 144 in field.

---

## 6. Running a simulation: `vexsim run`
```
vexsim run ROBOT.yaml [--program FILE.py | --program PROS_PROJECT] [options]
```
Without `--program`, you drive the robot from the keyboard or a gamepad. To start runs from the browser instead, see [`vexsim ui`](#7-the-browser-app-vexsim-ui). If the robot would start on top of a solid field element, or partly outside the walls, `vexsim run` warns. The run then sets it down beside the element, and its console says how far it was moved.

| Option | Meaning |
|---|---|
| `--program` | a Python program file, or a PROS 4 project folder (built automatically) |
| `--routine NAME` | a PROS project's autonomous routine, from its `include/custom/auton.hpp`, to run in place of the one its `autonomous()` calls ([section 9](#picking-an-autonomous-routine)). Without `--start`, the robot starts where the routine's `setPose` puts it. |
| `--route FILE` | a route, from a PROS project's `routes/` folder, run as a routine is ([section 9](#autonomous-routes)): its project, robot, field and start, unless given (then `ROBOT.yaml` can be left out) |
| `--mode` | `autonomous`, `driver`, `match` or `skills` (default: `autonomous` for PROS projects and for Python programs with an `autonomous` function, else `driver`) |
| `--field FILE` | field YAML (default: an empty field) |
| `--start x,y,heading` | the robot's true starting pose (in, deg CCW; default `0,0,0`). Write `--start=-12,12,0`, with `=`, when x is negative. |
| `--seed N` | random seed (default 0) |
| `--noise PRESET` | one [preset](docs/sensor-presets.md) for every sensor (`ideal`, `default`, `legacy`, `uncalibrated`, `calibrated`, `measured`, `spec` or `harsh`) |
| `--battery PERCENT` | the battery's charge as the run starts, in percent (default 100: full); a battery run down gives the motors less voltage |
| `--speed X` | viewer speed, 0.1 to 8 (0 = as fast as possible) |
| `--input FILE.csv` | scripted controller input |
| `--follow LOG` | drive along a real robot's path, from its robot log (the first pose its code logged) or its MCL log ([below](#following-a-real-robots-log)); `--sticks tank\|arcade` and `--curve DEADBAND,MIN,CURVE` say how the program drives from the sticks. Without `--start`, the robot starts where the log does. |
| `--record FILE.csv` | telemetry log |
| `--robot-log FILE.csv` | a robot log: what the robot's own sensors read, as on a real robot (for calibration) |
| `--sd FOLDER` | PROS projects: a folder that stands in for the brain's SD card (made if it isn't there): files the code opens under `/usd/` go there, as [vexsim's logger](#vexsims-logger)'s logs do |
| `--headless` | no window: run, print a summary, save files |
| `--motions FILE.json` | headless: write the motions the robot code reported, and each period's time and perimeter check ([below](#6-running-a-simulation-vexsim-run)) |
| `--settings FILE.json` | headless: write the settings the robot code says it reads from its environment (`vexsim::setting`, `bot.setting`), each with the value its code has for it |
| `--seconds S` / `--max-seconds S` | headless: run exactly S seconds / give up after S (default 180). The app's *Stop at (s)* and *Give up after (s)* do the same for a run you watch |
| `--screenshot FILE.png` | headless: save the final frame |
| `--env KEY=VALUE` | an environment variable for the robot program (repeatable). `VEXSIM_SEED` is always set to the seed, and for C++ programs `VEXSIM_START` to the start pose, as LemLib has it (`x,y,theta`). |
| `--busy-timeout S` | PROS projects: stop if a task runs S seconds of real time without blocking (default 5; 0 = never) |

**Competition modes** behave as under field control:

| `--mode` | Sequence | PROS `competition::get_status()` |
|---|---|---|
| `autonomous` | `initialize` (disabled), then `autonomous`: like a competition switch | connected |
| `driver` | `initialize`, then `opcontrol`: a robot with no field connection | not connected |
| `match` | `initialize` (disabled), 15 s `autonomous`, 105 s `opcontrol`, then `disabled` | field control |
| `skills` | `initialize` (disabled), 60 s `autonomous`, then `disabled` | field control |

Under field control (`match`, `skills`) a period lasts its whole time, as on a field. If `autonomous()` returns early, the period goes on: the code's other tasks keep running and the motors keep their last commands (a motion a library's own task is still making, a motor nobody stopped) until the time is up. Then every motor stops and the next period starts. So a `match` run always has its 15 s of autonomous, and a `skills` run its 60 s. With a competition switch (`autonomous`) there is no clock: the run ends when `autonomous()` returns.

**The headless summary** compares the estimate with the truth:
```
autonomous finished at t = 17.37 s
  true pose      x   42.50  y   19.66  heading  207.6
  estimated pose x   42.37  y   21.51  heading  207.7
  the robot code's pose vs. the true one during autonomous: mean 1.66 in, max 7.00 in (at 7.3 s), final 1.78 in; heading mean 0.53, max 4.3 deg
```
In the app, the line under a recorded run's timeline gives the last of these lines, the pose error ([section 7](#7-the-browser-app-vexsim-ui)).

**Each motion against the truth.** Robot code that reports its motions ([`vexsim::motion_started`](#vexsim-extras-for-c-vexsimsimhpp); [FBLib](docs/fblib.md) does, and so does a Python program's [`bot.chassis`](#chassis-motions-botchassis)) gets a row for each: when it ended (seconds into its period) and how long it took, the code's word for how it ended, how far the robot truly was from the motion's target, how far the code thought it was, and how fast the robot still moved. A row is marked when the code called it settled while the robot moved (over 2 in/s or 10°/s), or arrived outside the tolerance it gave. The last line is the period: how long `autonomous()` took, and how far the robot's outline was from the nearest wall when it ended, or under field control when the period's time was up (the autonomous win point's perimeter rule). A run in `autonomous` mode goes on, up to 5 s, until a motion still going when `autonomous()` returned has ended.
```
  the motions the robot code reported (18), each against its own target:
      #    ended    took  motion                                       how it ended  really off        it thought        still moving
      1     2.60    0.50  moveToPoint (35, 14)                         timeout       7.04 in           9.36 in           53.7 in/s, 8°/s
     ...
     18    15.42    1.29  moveToPoint (47.5, -23.5)                    settled       0.59 in           0.70 in           1.7 in/s, 0°/s
  autonomous took 14.94 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)
```

### Many runs: `vexsim sweep`
```
vexsim sweep [NAME] [--list] [--runs RUN ...] [--vary NAME=V1,V2] [--follow LOG ...] [--seeds N]
             [--first-seed N] [--placement X,Y,HEADING] [--max-seconds S] [--workers N] [--out FOLDER]
             [--json] [--root FOLDER] [--cpu {off,measure,charge}] [--cpu-session FOLDER] [--cpu-costs FILE]
             [--cpu-factor K] [--cpu-budget PERCENT] [--cpu-epsilon IN] [--cpu-control-ms MS]
```
A sweep runs the folder's saved runs (`.vexsim/launch.yaml`) once per seed and per value of the environment variables it varies, with the robot put down a little off its start each time, as a hand does. `NAME` is a saved sweep (`.vexsim/sweeps.yaml`; `--list` shows them), and `--runs` makes one on the spot. It is the app's [Sweeps page](#7-the-browser-app-vexsim-ui) from a terminal, and its result is kept with the page's. `--cpu` is for all its runs, `off` too, which counts none of their code's time; without it each does what it was saved with ([docs/benchmarking.md](docs/benchmarking.md#cpu-budgets-for-pros-programs)).

For each run and variation it prints, over the seeds:
- **the autonomous period:** how long it took (mean, 95th percentile, worst) and how many trials ran past 15 s;
- **the perimeter:** in how many trials the robot ended the period clear of the walls, and the nearest it came;
- **the code's position:** how far it was from the truth on average and at the end, and in how many trials it was lost (over 6 in off at some point);
- **each step:** for a route, or for code that reports its motions, when it ended, how far off the robot really was (mean, 95th percentile, worst), how far the code thought it was, and how it ended, counted.
```
vexsim sweep "1239E six-bar on FBLib: RCL + MCL vs odometry"
```
```
1239E six-bar on FBLib: RCL + MCL vs odometry: 4 runs x 2 variations x 6 seeds: 48 trials in 50 s
1239E six-bar on FBLib: L_5P, rcl+mcl: 6 trials
  autonomous: 15.46 / 15.46 / 15.46 s (mean / p95 / max), 6 of 6 past its 15 s
  at its end: clear of the perimeter in 6 of 6 (the nearest wall 12.84 in away at the closest)
  clear of the walls at 15 s in 6 of 6
  the code's position: off by 0.76 in on average, 1.19 / 2.12 / 2.17 in at the end (mean / p95 / max); lost (over 6 in off at some point) in 1 of 6
    #  step                                         ended (s)  really off: mean / p95 / max    it thought    how it ended
    1  moveToPoint (35, 17)                              3.35  3.73 / 4.06 / 4.06 in           4.18 in       timeout 6
    2  turnToPoint to face (23.5, 23.5), 180° off        3.80  3.9 / 5.4 / 5.6°                2.51°         timeout 6
    3  moveToPoint (23.5, 23.5)                          4.40  3.54 / 4.53 / 4.56 in           3.24 in       timeout 6
    4  turnToHeading 240°                                4.81  1.9 / 3.2 / 3.4°                1.70°         timeout 6
    5  moveToPoint (47, 24.5)                            5.31  9.09 / 10.16 / 10.21 in         9.28 in       timeout 6
    6  moveToPoint (47, 23.5)                            5.91  8.22 / 8.27 / 8.27 in           8.13 in       timeout 6
   ...
   18  moveToPoint (47.5, -23.5)                        16.52  7.87 / 7.94 / 7.94 in           7.50 in       stalled 4, timeout 2
1239E six-bar on FBLib: L_5P, odom: 6 trials
  ...
ranked by how far the code's position was from the truth, each over 24 trials (4 runs):
   #  FBLIB_TRACKING  on average  at the end   at worst  lost (over 6 in off)
   1  rcl+mcl            0.88 in     1.09 in    6.46 in  1 of 24
   2  odom               5.45 in     6.50 in   11.30 in  20 of 24
```
Here the six-bar program's moves into a goal (step 6, to (47, 23.5)) time out some 8.2 in from the goal's center every time: the goal is solid, and the robot stops against it, as it would on the real field. With odometry alone, FBLib's position is lost in 20 trials of 24; with its MCL and wall resets, it is within an inch on average.

`result.json` has everything, `trials.csv` a row per trial and `steps.csv` a row per step of every trial. `--vary FBLIB_ANGULAR_KP=120,171.9,240` (repeatable; every combination runs) tries values without a rebuild, for code that reads its settings from the environment. `--cpu measure` times what a PROS program's code costs a Brain, for each variation beside its error, and `--cpu charge` makes it take that long ([CPU budgets](docs/benchmarking.md#cpu-budgets-for-pros-programs)).

**Ranked.** A sweep with more than one variation ends with them ranked, best first by how far the code's position was from the truth, each over all of its runs and seeds. One with no result in a trial that another has one in, because its program stopped there, say, is listed last without a place: it may have failed on the hard ones.
```
ranked by how far the code's position was from the truth, each over 12 trials (2 runs):
   #  FBLIB_MCL_SENSOR_LAG_MS  on average  at the end   at worst  lost (over 6 in off)
   1  20                          1.05 in     0.68 in    5.74 in  0 of 12
   2  40                          1.07 in     0.57 in    5.73 in  0 of 12
   3  30                          1.09 in     0.65 in    7.24 in  1 of 12
   4  10                          1.22 in     1.15 in    6.76 in  2 of 12
   5  0                           1.28 in     1.12 in    6.43 in  2 of 12
```

**Replaying logs.** `--follow LOG ...` replays logs, a real robot's MCL logs or vexsim's robot logs: each run once per log (and per variation and seed), following the log through the program's driver control from where the log starts, as [`vexsim run --follow`](#following-a-real-robots-log) does. The saved run says how the program drives from the sticks (its `follow`: the sticks and the drive curve) and whatever its code needs to start localizing in driver control (its `env`). So a localizer's settings are ranked on the paths a real robot drove:
```
vexsim sweep --runs "Replay an MCL log" --follow ~/logs/mcl_log*.1239e --vary FBLIB_MCL_SENSOR_LAG_MS=0,20,40
```
A saved sweep keeps its logs under `follow:`, by their paths in the folder (the app's Sweeps page saves them there too: [section 7](#7-the-browser-app-vexsim-ui)), and `vexsim sweep NAME` replays them; `--follow` gives it other logs in their place, as `--vary` gives a variable other values:
```yaml
  - name: MCL sensor lag, on the real logs
    runs: [Replay an MCL log]
    follow: [logs/mcl_log1.1239e, logs/mcl_log2.1239e]
    vary: {FBLIB_MCL_SENSOR_LAG_MS: [0, 20, 40]}
```
A trial's time limit is raised to cover the longest log, plus 10 s, unless `--max-seconds` gives one. Each replay is named for its run and its log (`Replay an MCL log: mcl_log1.1239e`); logs with the same file name, each match's `mcl_log1.1239e` say, by as much of their folders too as tells them apart (`Replay an MCL log: match2/mcl_log1.1239e`). A saved run with `follow: {}` replays whichever log it's given: in a sweep with no logs it's refused before anything runs. `--list` says how many logs each saved sweep replays (`18 trials, replaying 2 logs` for the one above: its run once per log, value and seed, of 3 by default).

### The viewer
It shows the field with 24 in tiles; the robot (true pose) and a blue outline where its odometry thinks it is; path trails; the active motion's target or path (orange); each wheel shaded from dark (gripping) to red (sliding), with sideways roller forces as orange ticks; wall and obstacle contacts (orange dots); obstacles, pieces and the tape on the floor (dashed down the middle where a run is judged by crossing it). The side panel shows the poses and the odometry error, speed, battery, each motor's current and temperature, the controller sticks, the brain screen (`pros::lcd` lines from C++ code) and the console.

| Key | Action | Key | Action |
|---|---|---|---|
| Space | pause / resume | W / S | left stick Y (arcade throttle) |
| `.` | one step while paused | A / D | right stick X (arcade turn) |
| + / - | speed 0.1× … 8×, max | Up / Down | right stick Y (tank) |
| R | restart | Left / Right | left stick X (strafe) |
| G / T / F | ghost / trails / wheel forces | Shift | half stick |
| H | help | Q / Z, E / C | L1 / L2, R1 / R2 |
| Esc | quit | I / L / K / J | X / A / B / Y |
| | | Ctrl + T/G/F/H | d-pad |

A connected gamepad works too, through SDL's mapping. The sticks match. The Xbox face buttons map to the V5's by position (Y→X, B→A, A→B, X→Y), the bumpers to L1/R1 and the triggers to L2/R2.

### Scripted input
`--input inputs.csv` replays controller input. Its columns are `time_s, LEFT_X, LEFT_Y, RIGHT_X, RIGHT_Y, buttons` (sticks -127..127, buttons space-separated, like `R1 A`). Each row holds until the next. See `examples/inputs/strafe_square.csv`.

### Following a real robot's log
`--follow vexsim_0001_left_40.csv` drives the simulated robot along the path a real robot took, as its log records it: a robot log from [vexsim's logger](#vexsims-logger) (the first pose the code logged, from its first `setPose` on), or an MCL log ([what such a log holds](#7-the-browser-app-vexsim-ui)). Once the program's driver control (`opcontrol`) starts, a virtual driver holds the sticks: it sees where the simulated robot really is and steers it along the logged estimate, in time, through the program's own stick mapping (`--sticks tank`, the default: both sticks' y; `arcade`: left y forward, right x turning) and drive curve (`--curve 15,20,1.05` for LemLib's `ExpoDriveCurve(15, 20, 1.05)`, if the program shapes the sticks with one). The run ends with the log. The logged estimate is the only record of where the real robot went, so where the real robot's localization was wrong, the simulated robot drives the wrong path; where the estimate wanders sideways while the robot sits still, the virtual driver stays put.
```
vexsim run examples/robots/traction_6m.yaml --program examples/programs/tank_drive.py \
    --follow examples/logs/left40_simulated.1239e --headless
```
The robot starts where the log's first estimate puts it, unless `--start` says otherwise; C++ programs can read that pose from `VEXSIM_START` to start their own localization there (the six-bar program on FBLib does, with `FBLIB_LOCALIZE=on`). A run that follows a log keeps the log's clock, not a field's: in `match` mode its `autonomous()`, which only sets the code up, hands over to `opcontrol` as soon as it returns.

### Telemetry, plots and replays
- `--record run.csv` logs a row every 10 ms: `time_s, phase`; the true pose (`x_in, y_in, heading_deg`); the estimated pose (`est_x_in, est_y_in, est_heading_deg`); `speed_in_s, yaw_rate_deg_s, battery_v, battery_soc`; each motor's `motor<p>_current_a, motor<p>_temp_c, motor<p>_volts`; and each mechanism's `<name>_deg`.
- `vexsim plot run.csv --out run.png [--title T]` plots the path, speed, motor currents and temperatures, and the battery. Motors geared together are drawn as one line.
- `vexsim replay ROBOT.yaml run.csv [--speed X]` plays a log back in the viewer (`--rules` for a robot that its own motor rules refuse, as a benchmark with rules of its own runs it); `--headless --at 5.0 --screenshot frame.png` saves one frame.

![A recorded tour: telemetry](docs/img/telemetry_tour.png)

---

## 7. The browser app: `vexsim ui`
```
vexsim ui [FOLDER] [--port N] [--no-browser | --window]
vexsim shortcut [FOLDER] [--remove]
vexsim vscode [--code CODE] [--out FILE] [--no-install]
```
`vexsim ui` opens vexsim in your web browser for a folder of robot configs, fields, programs and PROS projects (default: the current folder). It can also open in a window of its own, from a shortcut, or in a panel in VS Code ([below](#a-window-of-its-own-a-shortcut-a-vs-code-panel)). You pick what to run from lists instead of typing a command line, then watch the run live. It is the same simulation as `vexsim run`, drawn by the browser.

It needs the `ui` extra: `python -m pip install -e ".[ui]"` (the *Calibrate* page's maps and plots need the `viz` extra too, matplotlib). The page itself comes prebuilt with the package, so you don't need Node.js, and it works offline.

![The browser app after the 1239E port's L_5P autonomous on the game's field (team 1239E's six-bar program on FBLib): where the robot went (green), where FBLib thought it was (blue), and the disabling obstacles of FBLib's MCL (red)](docs/img/ui_1239e.png)

**Starting from nothing.** In a folder that's new to vexsim, the page says where to start, above the field: *Start here*, four steps, each done, next or to do.
1. *Make a robot*: *New robot…* (below) makes one and opens it to draw.
2. *Drive it*: a run with no program, which you drive: W and S, A and D, or a gamepad.
3. *Add a program*: *Add a starter program* writes `programs/first_program.py` into the folder and picks it: a short autonomous routine (a square, on a tank drive) and driver control, commented, to run, read and change. It runs on any robot *New robot…* makes, and is never written over a file.
4. *Run your program*.

Each step's button does it, and a step that's done has none. The steps are out of the way while a run is going, gone once all four are done, and *Hide* puts them away for the folder. If you have a PROS project, open vexsim on the folder that holds it instead: it's built and run as it is ([section 9](#9-running-pros-4-and-lemlib-c-code)). *Start here*'s *Open folder…* (vexsim's menu has it too, [below](#7-the-browser-app-vexsim-ui)) opens a folder vexsim was started on before; one it doesn't offer yet is opened once from outside the browser (`vexsim ui path/to/folder`, a shortcut, or *Open in vexsim* on it in VS Code's Explorer), and it's offered from then on.

**Running something:**
1. Pick a **saved run** from the first list to fill in everything at once, start pose and environment included. This repository comes with runs for its examples, the 1239E six-bar program's routines among them. Saved runs live in the folder's `.vexsim/launch.yaml`, so a team can commit them; *Save*, *Save as…* and *Delete* change them. (The app rewrites that file when it saves, so comments in it aren't kept; a renamed routine's new name is written in place.)
2. Or set the run up yourself. The **workspace** list on the left shows everything vexsim can use in the folder, recognized by content rather than name: robots, fields, Python programs, PROS projects and their autonomous routes, scenarios, scripted inputs, telemetry logs, calibration sessions, robot logs, MCL logs and Brain CPU costs. A config that doesn't load is listed with the reason; one whose YAML doesn't read, or a robot's with its `body` but no `drivetrain` (a misspelled `drivetrian:`, say), is under *Unreadable configs*, where a click opens it to fix. Click an item to use it, or pick from the run bar's lists. (A scenario opens on the *Bench* page and a calibration session on *Calibrate*; a robot log plays on the field (below), or opens on *Calibrate* if it has no path to play. On *Calibrate*, *Analyze* and *Build*, a robot or project you click is for the page, and on *Analyze* a click on an MCL log ticks it on the *MCL logs* tool, or leaves it out again.) The list follows the folder: it's looked at again whenever the app's window gets the focus back, so a file you make in your editor is there when you come back to pick it (nothing is read again while the folder is as it was; *Refresh* reads everything again regardless). The **run bar** holds the robot, field, program (a Python file, a PROS project, or none, to drive it yourself), mode, start pose and seed; LemLib's θ for the start heading is shown beside it. For a PROS project with routines in `include/custom/auton.hpp`, **Routine** picks the one its `autonomous()` runs ([section 9](#picking-an-autonomous-routine)), or one of the project's routes ([section 9](#autonomous-routes)); picking one moves the start to where the routine's `setPose` puts the robot (and a route's robot and field come with it). *More* holds the motor rules the robot is held to (`--rules`), the noise preset, the *Battery charge (%)* the run starts with (`--battery`), how hot its motors are then (*Motors start at (°C)*, `--motor-temp`), a scripted input file or a robot's log to follow (with its program's sticks and drive curve, [see below](#7-the-browser-app-vexsim-ui)), how long the run lasts (*Stop at (s)* and *Give up after (s)*), environment variables (`KEY=VALUE`, one per line, like `--env`), the busy timeout, the *SD card folder*, *Log the robot's sensors* and, for a PROS project, its code's *Brain CPU* time. The browser remembers the form for each folder.

   *Follow a robot's log* lists the MCL logs and the robot logs whose code logged a pose (`vexsim_log::pose`). Picking one moves the start to where the log starts, as `--follow` does without `--start`; a log that can't be followed after all (one pose reading, say) says why. *Stop at (s)* ends the run at that moment of simulated time, whatever its program does, as `vexsim run --headless --seconds` does: a driver run, or one with recorded input, never ends by itself. *Give up after (s)* stops a program still running after that long, and the run says so, as `--max-seconds` does (empty: never; the command gives up after 180 s). Both hold for every run started from the bar (*Run*, the maker's *Watch*, *Start here*'s steps, *Run left40* beside a robot log), and *Restart* and *Run on save* run it as long again. Unlike the battery's charge, they aren't kept with a saved run or in the copied command, and what fills the bar from a run (picking a saved run, opening a recorded run, *Replay*, a sweep trial's *Watch*) empties them.

   *SD card folder* (PROS projects) is `--sd`: a folder of the workspace's that stands in for the brain's SD card, kept from run to run, so what the code keeps on its card (a log's number, values it saved) is there for the next run, as on a robot. It's made if it isn't there, and must be inside the workspace, not the workspace itself. A saved run keeps it, and the copied command has it. Left empty, each run has a fresh card of its own, kept with its recording (its *Files*, below), unless the run's environment variables set `VEXSIM_SD_DIR`. *Log the robot's sensors (as vexsim's logger does)* has each run write `robot_log.csv`, as `--robot-log` does: what the robot's own sensors read and what its code told its motors, every 10 ms, for the run's first 10 minutes. Like *Run on save*, it's this browser's switch, not part of a saved run or of the command, and *Restart* and *Run on save* take it as it is then.

   *Brain CPU* (PROS projects) is `--cpu` ([docs/cpp.md](docs/cpp.md#measuring-and-replaying-pros-cpu-time)): what the program's code costs a Brain. Not counted, it takes no simulated time. *Measured on this computer* changes nothing in the simulation; what it comes to is in *Motions* once the run has ended, and the run keeps its costs. *Brain timed by* takes a calibration session whose CPU test timed your Brain (`--cpu-session`); without one, *Brain slower by* is how many times slower than this computer a Brain is taken to be (`--cpu-factor`; empty, 25). *Charged, from a measured run* makes the code take as long as it did in the run or the file picked under *Costs to charge* (`--cpu-costs`), or longer or shorter with *Brain slower by*, so its loops come late and its readings age. The costs are one program's, so the list has the measured runs of the program picked, and the folder's files of costs. Clicking such a file in the workspace list picks it, and so does *Charge a run with it*, among a measured run's *Files*, which sets that run up again too. A saved run keeps the choice, and the copied command has it.

   Right-click an item in the workspace list (or click its ⋯) for its menu:
   - *Edit* opens a robot or field config, or a benchmark scenario, in the app's editor ([below](#7-the-browser-app-vexsim-ui)); any other file opens in your editor (*Open files in* picks VS Code or Cursor; a PROS project opens at its `src/main.cpp`).
   - *Export routes…*, on a PROS project with routes, writes them into it as routines, as `vexsim route export` does, in the dialog the autonomous maker's *Export…* opens ([below](#7-the-browser-app-vexsim-ui)).
   - *Duplicate* makes a copy beside it: `name_copy.yaml`, a robot's or field's named "… (copy)" with everything else in it as it was, comments too.
   - *Delete* asks first, then deletes the file (and closes its editor, if it's open).

   A PROS project is a folder, so it isn't duplicated or deleted from here.

   A PROS project in the folder is one item: its sources and headers aren't looked into. Open vexsim on the project itself (`vexsim ui` in it, or *Open folder…* in vexsim's menu, which offers a project inside the folder that keeps robots, fields, scenarios or saved runs of its own) and the list also has the robots, fields and scenarios the project keeps outside its `src/`, `include/`, `firmware/`, `static/` and `routes/`. So a team's repository can hold its robot file and its saved runs (`.vexsim/launch.yaml`, with `program: .`) beside its code, as [FBLib](docs/fblib.md)'s does in `sim/`.
3. **Drag the robot to where it starts.** Before a run, the field shows the robot at its start: drag it to move it (to half inches), and drag the round handle ahead of it to turn it (to 15°; hold Shift for 0.1 in and 1°). It stays inside the walls, and turns red, with a note, if it would start on top of a field element (`vexsim run` warns about that too).
4. **Run** checks the files first; if something is wrong, the console says what, with the same messages as `vexsim validate-config`. A PROS project is built first, with the build's output in the *Build* tab. Starting a run stops the one before it.
5. **Settings**, beside *More*, is a form of what the program says it reads from its environment (`vexsim::setting` in C++, `bot.setting` in Python: [section 9](#vexsim-extras-for-c-vexsimsimhpp), [section 8](#8-writing-robot-programs-in-python)). Each setting is under the program's own heading, with the value the code has for it: a number's box shows it, a switch and a choice (a selector's routines) are lists. A box left empty gives the run nothing, so the code's value stands. What you fill in is written to the run's environment, the `NAME=value` lines under *More*, and is kept with a saved run. *JSON*, in the form, saves the list, each setting with the value its code has for it, as `vexsim run --settings` writes it. vexsim keeps what a program said the last time it ran, so the form is there before its next run. A program that hasn't run here is asked as soon as it and a robot are picked: vexsim builds it (a PROS project) and runs it until its `initialize()` is over. That is no run of yours: nothing is recorded, and a run you start meanwhile shares the build. The bar says *Settings: asking the program…* while it does. A program that can't be asked (it doesn't build, or stops before `initialize()` returns) says why under *More*, and gets its form from its first run; one that says nothing has only the lines.

**The window.** The page is built around the field, so the field gets the room there is:
- One row at the top holds the workspace list's button (☰), the pages and your open files, *Keys*, the theme and, last, vexsim's menu (⋯, [below](#7-the-browser-app-vexsim-ui)). The list's own tabs (*Workspace*, *Runs*, *Refresh*) stay at its top while it scrolls.
- In a short window (800 px or less: a 1366 × 768 laptop), the run bar folds to one line once a run is on show, saying what's set up, with *Edit* to unfold it and *Run* still there; the bottom panel folds to its tabs; the timeline is one row, and what the line under it says of the whole run is in the *Readings*, under *The whole run*. On that laptop the field is about 510 px square during a run, where it was 330.
- In a narrow window (1100 px or less: beside your editor, or the VS Code panel), the workspace list and the readings are folded away, and open over the page: ☰ and *Readings*. Picking from the list, or Esc, puts it away again.
- Each of these folds by hand in any window, and the app keeps your choice for windows of that kind.
- Each group of the workspace list folds too: a click on its heading (*▾ Robots*) folds it to the heading, which keeps its count and its *New…*, and another opens it. Every group starts open; the browser keeps the ones you fold folded, in every folder. An item made in the app (from a *New…*, or a copy from *Duplicate*) opens its group to show it.
- The field is drawn only when what it shows changes, so a page left open with nothing running uses no processor to speak of.

**While it runs:**
- **Controls:** pause, step 10 ms (the ▾ beside *Step* opens *Step by*: *10 ms*, or *1 ms: one tick of the physics*), restart, stop, and a speed from 0.1× to 8× real time, or *Max*, picked before *Run* (the run goes at it from its start, a project's too while it builds) or while it runs. The speed reached is shown beside the clock: asked for more than this computer manages (a team's C++ code with MCL runs about 4×), the run goes as fast as it can at a full frame rate, and says so (*3.6× real time (of 8× asked)*). *Copy command* copies the run as the equivalent `vexsim run` command. In `match` and `skills` modes, the time left in the period counts down beside the clock.
- **Restart runs your code as it is now.** *Restart* (R) starts the run again from its start, with the same seed. If none of the files the run is made from has changed since it started, that's at once. If one has (the program or a module it imports, anything in a PROS project's `src/`, `include/` or `static/`, the robot, the field, the route, the input or the log it follows), the run is checked and built again first, as *Run* would: a build that fails says where, as always, and nothing old is run in its place. A run that has stopped, or never started, restarts the same way.
- **Code changed.** While a run is on show, vexsim looks at its files twice a second. When one changes, the field says so along its foot (*Code changed since this run started*; point at it for which files): what you're looking at is the code as it was. Click it, or *Restart*.
- **Run on save.** With *Run on save* ticked in the run bar, saving any of those files runs the run again by itself: edit in your editor, save, and watch. A Python program is running again within about a second; a PROS project when its build is done (about 3 s for one changed file of a team's project). A save that doesn't build shows its errors, and the next save that does runs. The switch is remembered.
- **Driving:** with no program, or in `driver` and `match` modes, you drive: the keyboard as in the pygame viewer (below), any gamepad (its face buttons map to the V5's by position), or the on-screen controller in the readings, whose sticks you can drag and buttons press. The controller there shows what the robot reads, whatever drives it.
- **The field:** the robot where it really is (front edge thicker; a robot with a `shape` has an arrow to its front), its path, where its code thinks it is (dashed), the active motion's path and target, distance sensor beams, wheels turning red as they reach their grip limit, each wheel's sideways force (orange), mecanum rollers, wall contacts, obstacles and pieces. The field's tape is under them all, edged so it shows on the floor in either theme, with dashes down the middle of an autonomous line (a `divider`, [section 5](#5-describing-a-field)): crossing that one is what a run reports. It's drawn the same on a recording, a replay, a route's field and in the field's editor (a run recorded with an older vexsim has none). An element the robot code takes off the field or puts back ([`vexsim::set_element`](#vexsim-extras-for-c-vexsimsimhpp)) is drawn as it is at that moment, live and in a recording (a run recorded with an older vexsim shows the elements as they started). So is a distance sensor whose reading the robot code's localizer left out of its last update ([`vexsim::sensor_use`](#vexsim-extras-for-c-vexsimsimhpp), `bot.sensor_use`): its beam is faint, with a ring where it read in place of the dot, and the readings say why. *Key*, in its corner, opens the key over the field: what each mark is (the autonomous line and other tape only where the field has them), with switches that hide the paths, the estimate, the beams, the forces and what the robot code draws (each of its layers, too). It stays open until *Key* closes it, and the app remembers which. The wheel zooms, dragging pans, and a double-click (or *Fit*) shows the whole field again; *Follow* keeps the robot in the middle; *Save picture* saves the field as a PNG; *In words* (V) says what it shows at that moment (*Without seeing the field*, below). The pointer's field coordinates are shown in the bottom corner.
- **What the robot code draws:** robot code can draw on the field to show what it's thinking: a localizer's particles, a planned path, a target. C++ code draws with `vexsim::draw_*` ([section 9](#vexsim-extras-for-c-vexsimsimhpp)), Python programs with `bot.draw` ([section 8](#drawing-on-the-field-botdraw)); `tour.py` numbers its stops, and the six-bar program on FBLib draws its MCL's disabling obstacles. Each layer of drawings can be shown or hidden in the key, and recorded runs keep them.
- **Readings** (right; the field's *Readings* button folds them away): true and estimated pose and how far apart they are, speed, battery, the controller, each motor's current and temperature, mechanisms' angles, IMU and GPS readings, distance sensor readings (each with what the robot code's localizer did with it, where the code says: used, or why it was left out), and the brain and controller screens.
- **Console** (bottom; *Hide* folds the panel to its tabs, and a tab opens it): the program's output, the build's output, and errors with their traceback. For a recorded run, *Save*, beside the tabs, saves its console as a text file: what the program printed, as `vexsim run --headless > run.txt` has it, but not the build's output before it or the summary after it. **Problems** lists the compiler's errors and warnings and where a Python program failed, as `file:line` links that open the place in VS Code (or Cursor; *Open files in* picks); places in the console and build output are links too.

| Key | Action | Key | Action |
|---|---|---|---|
| Space | pause / resume | W / S | left stick up / down (arcade throttle) |
| `.` | one 10 ms step while paused | A / D | right stick left / right (arcade turn) |
| Shift+. | one 1 ms step while paused, as the pygame viewer's `.` | Up / Down | right stick up / down (tank) |
| R | restart, with the code as it is now | Left / Right | left stick left / right (strafe) |
| + / - | speed | Shift | half stick |
| 1 2 3 4 5 | show or hide the paths, estimate, beams, forces, drawings | Q / Z, E / C | L1 / L2, R1 / R2 |
| V | what the field shows, in words | I / L / K / J | X / A / B / Y |
| ? | every key | T / F / G / H | the arrows (up, left, down, right) |

Shift+. is Shift with the key where a US keyboard has `.`, whatever it types: > on a US keyboard, : on a German one, / on a French one.

Each run executes in a process of its own, so a program that crashes or hangs never takes the app down; *Stop* ends it.

**Without a mouse.** Everything on the page can be reached and used from the keyboard:
- The first press of Tab, from the top of the page, offers *Skip to Run*: Enter takes you to the *Run* button, whichever page you were on.
- Each row of tabs (the pages, the list's, the bottom panel's, *Calibrate*'s and *Analyze*'s), each toolbar and the workspace list is one stop for Tab, so *Run* is twelve presses of Tab from the top, where it was more than eighty. Inside one, Left and Right move along a row of tabs or a toolbar, Up and Down move through the list, Home and End go to its ends, and Enter picks. Tab comes back to the tab that's selected, or to where you left the list.
- In the list, Right reaches an item's ⋯ button, and a recorded run's *Compare*, *Keep*, *Files*, *Rename* and *Delete*; Left goes back. The Menu key (or Shift+F10) opens an item's menu where it is. Esc or Tab closes the menu, and the keyboard is back on the item. Up and Down stop at each group's heading too, where Enter folds the group or opens it.
- The arrow keys are a group's only when Tab brought you to it. After a click on a tab or an item they are what they are everywhere else: they drive the robot and move through a recorded run.
- A box that scrolls (the console, the plots, the readings, a guide's code) takes a stop of its own while what's in it doesn't fit, and then the arrow keys scroll it.

**Without seeing the field.** *In words*, over the field, or the V key, says what the field shows at that moment, over its foot and to a screen reader: where the robot is, which way it faces and how fast it goes; where its code thinks it is, against that; what's within a tile (24 in) of it, the nearest first, and where from the robot (*blue goal 1 (6 in ahead to its left)*); the elements its code has taken off the field or put on it since the start; and what the key's layers show: its motion's target, how far it has come, what each distance sensor reads and which its localizer left out, what the code draws, and the runs compared. Before a run it's the robot where it will start, and beside a real robot's log, where that robot's code thought it was. While the words are on show they're said again once the field has settled (the run paused or stepped, a recorded one taken to another moment), never by themselves while the robot drives. The field's canvas has the same words for its description, so a screen reader reads them as it comes to it.

Each page has one heading of its own and its parts have theirs, in the order they're read: on *Simulate*, setting a run up, the field, the readings and the output, each a landmark too. The run's state is said as it changes; its clock isn't.

Text and controls meet WCAG AA contrast (4.5 to 1) on every surface they sit on, in the light theme and the dark one. *Keys* lists all of this under *Getting around without a mouse*.

**The address keeps your place.** The page you're on is in the address, after the `#`: `#/calibrate/check`, `#/edit?file=robots/my_robot.yaml`, `#/simulate?run=…`. So a reload comes back to where you were: the same page, the same tab and session of *Calibrate*, the config (a robot's, a field's or a scenario's) or route you had open, the recorded run that was on the field (and the run in progress, if there is one, with what its code has drawn), with the run form as you left it. Back and Forward step between the pages you've been to, and an address can be bookmarked.

**After a run: replay, plots and the run history**

![Two runs of the tour compared: one from the middle of the field, the other from 24 in further up it (grey, dashed), scrubbed to 6 s, with their plots](docs/img/ui_compare.png)

- **Every run is recorded** when it ends: when it finishes, or you stop or restart it, or it fails. Its recording then takes its place on the field, with a **timeline** under it: *Play* and *Pause*, *To start*, the scrubber with the run's phases beneath it (click one to go to its start), the time, and a playback speed. A line under it says how far the code's pose was off while the program ran the robot, as `vexsim run --headless` prints it (on average, at most and when, at the end; its heading on average and at most), how long the motors' heat held one back, what the run was told (its sensors' preset, its motor rules, how hot its motors started), and what it assumed that nobody has measured on a robot (`motor.zero_voltage`, `motor.hold_target`). The field, the readings and the screens show the moment you scrub to. Once a run has ended, Space plays and pauses it, ← and → move half a second (with Shift, 5 s), `,` and `.` one 50 ms frame, Home and End to its start and end. *Close* goes back to the robot as the run bar sets it up.
- **Motions** (the last of the tabs beside *Console*) lists how the run's routine goes, as it goes: a route's steps, or the motions the robot code reports (`vexsim::motion_started` and `motion_ended`, as [FBLib](docs/fblib.md) does; a Python program's `bot.chassis` reports its own), the table `vexsim run --headless` prints. For each: when it ended and how long it took, how the code says it ended (in red where it gave up or was cut off), how far the robot really was from its target, how far the code thought it was, and how fast the robot was still moving. In a route, vexsim's own motions have *By its own account* beside that, as the maker's table does. Then a line for the autonomous period, which code that reports no motions gets too, once the period has ended or its 15 s are up, as `vexsim run --headless` prints it: how long it took, how far the robot was from the walls when it counted (and 15 s in, for the win point, where that's another moment), whether it crossed the autonomous line, and which of the field's elements it touched. A run that measured its code's time, or was charged, has the Brain CPU table above it all, a row for each task. In a recorded run a motion's number takes the playhead to the moment it ended, and the motion the playhead is at is marked. A live run goes on for a motion its program left going when it finished (5 s at most), as `vexsim run --headless` does, so the last motion has an end too. For a recorded run, *JSON*, beside the tabs, saves the motions its code reported and each period, as `vexsim run --motions` writes them.
- **Plots** (the tab beside *Console*): one chart per unit, so no chart has two scales. Pose error and heading error; x, y and heading, true (green) beside the code's estimate (blue); speed, turn rate and the battery; each motor's current, temperature and voltage; and the mechanisms' angles. Hovering reads every chart at that moment; clicking goes there. The upright line marks the moment shown on the field. *Save picture*, above the charts, saves them as one PNG under the *Title* beside it (the run's name, to start with), as `vexsim plot --out --title` does.
- **Runs** (the left panel's second tab) lists the recorded runs, newest first: when, how long, how each ended, and how far its code's pose was off on average while the program ran the robot (autonomous and driver control, as `vexsim run` prints and a sweep measures; not start-up, where code may report a pose before it knows where it is). Hover over one for the command that repeats it, its code's pose error in full (as under its timeline), the physics step that made it and what it assumed. Click one to open it. That fills in the run bar as the run was set up, so *Run* repeats it, and it stops a run in progress first. *Compare* draws a run over the one on the field, in grey with its own dashes and its name, and adds it to the plots of a single quantity, up to three at once. (Grey because the field already uses as many colors as everyone, color blind or not, can tell apart.) *Keep* saves a run from the cleanup: the newest 50 stay, plus every kept one. *Files* lists what it left (below). *Rename* and *Delete* do what they say.
- **Telemetry logs** in the workspace list (files from `vexsim run --record`) open the same way, drawn with the robot and field picked in the run bar, like `vexsim replay`. With no robot picked, a stand-in is drawn, an 18-inch square: the log's plots need no robot.
- **Exports:** *CSV* downloads the run's telemetry, in the `--record` format. *Video* plays the run from its start and saves the field as a WebM video, at the playback speed. *Save picture* saves the field as a PNG.
- **Its files:** *Files*, beside *CSV* and in each row of *Runs*, lists what the run left besides its recording: what its code wrote to its SD card, `robot_log.csv` if it logged the robot's sensors, and `cpu.json`, as `--cpu-out` writes it, if it measured its code's time or was charged. Each file says what it is, as the workspace list would call it (a robot log, an MCL log), and its size, and has *Download*. A log that plays on the field has *Play on the field*: it plays as a real robot's log does (below), and a robot log's rays are drawn from where the run's robot mounts its distance sensors, whatever robot the run bar has now. One with a path its code logged (an MCL log, or a robot log with a pose of its code's) has *Follow it* too: the run bar's *Follow a robot's log* takes it, and the start moves to where it starts. The program stays as it is, and following needs one with driver control. A robot log has *Quick fit*, which opens *Calibrate*'s *Quick fit* with it and the run's robot picked. A routine's log, with a pose of its code's, from a PROS project's autonomous has *Autonomous check*, which opens *Calibrate*'s *Autonomous check* with it and the run's robot, field, project, routine and environment picked: type where it ended, and check. The run's own `robot_log.csv` logs no pose of its code's, so it has *Quick fit* and *Download* only. A measured run's `cpu.json` has *Charge a run with it*. A run whose card was an *SD card folder* lists none of its card: what its code wrote is in that folder, in the workspace. One whose environment variables set `VEXSIM_SD_DIR` lists none of its card either: its card was the folder that names.

**A real robot's MCL log, beside its replay**

![Team 1239E's real robot's MCL log 1040 (left) beside the simulated robot replaying its path (right), 16 s into the run: the rays to what each distance sensor read, the particles, the 2-sigma spread, and the estimate's path](docs/img/ui_mcl_log.png)

A robot that localizes with Monte Carlo localization can log every update to its SD card. vexsim reads the logs team 1239E's code writes (the six-bar program on FBLib writes them too), and its visualizer reads: a block of lines per update with each distance sensor's reading and the ray MCL cast for it, the particles it logged, the time, the estimate and the particles' spread (`vexsim/mcllog.py` has the format; any number of sensors and particles reads). Copy them from the SD card into the folder: they're listed under *MCL logs* (`examples/logs/left40_simulated.1239e` is one, written in the simulator by the team's earlier robot, an example no longer in the repository).
- **Click one** to play it on the field, drawn as the team's visualizer draws it: each sensor's ray to its reading (grey: it read nothing), the logged particles, the 2-sigma ellipse of their spread, and where the robot's code thought it was, as the robot's outline (dashed) and its path. There's no truth: only the real robot knew where it was. The bar above the field says how many updates over how long, how often they came (the median and the 95th percentile), the particles' typical spread, and how many readings saw nothing; its *Statistics* scores the log on the *Analyze* page, as `vexsim mcl-stats` does (a run's log too, played from its *Files*, above). Alone, the log has its own timeline.
- **Replay it:** pick a saved run to replay it with, and *Replay*. The run starts where the log does, and a virtual driver drives it along the log's path through the program's driver control (`--follow`, [section 6](#following-a-real-robots-log)): a saved run says how the program drives from the sticks under `follow`. This repository has two: *1239E six-bar on FBLib: replay an MCL log* (the team's program, with FBLib's MCL started where the log starts, on the six-bar's robot and the game's field) and *Replay an MCL log (Python tank drive)* (any robot, with `tank_drive.py`). The run fills in the run bar, where *More* shows the log it follows, so *Run* repeats it.
- **Side by side:** the real robot's log on the left, the simulator on the right, on one timeline. The log's first update comes at the moment the replay began following it (or, beside another run, where its program began), shown as *The log starts at … s of the run*: change it to line the two up differently. Live, the log plays along as the replay runs; afterwards, scrub both together. Hide the true distance beams (3) to compare the two robots' MCL rays, layer for layer.

**A robot log of vexsim's logger, on the field**

The logs [vexsim's logger](#vexsims-logger) writes play on the field too. They're listed under *Robot logs*: a routine's, from your competition code, and the calibration program's tests' ([section 12](#12-calibrating-to-your-robot)).
- **Click one** to play it as an MCL log plays, with its own timeline. The first pose its code logged (LemLib's, say) is the robot's outline (dashed) and its path. Any other pose it logged (MCL's, say) has a path and a mark of its own color. Each distance sensor's reading is a ray from where the robot's config mounts that sensor (short and grey: it read nothing). The bar above the field says how many rows the log has, over how long and how often, which pose it plays, its distance sensors, and how many of their readings saw nothing.
- **A calibration test's log** has no pose of its code's. It plays from the spot the plan put the robot on, by odometry: the IMU's turn and the wheels' travel, with the robot it ran on (the log names it, and the run bar picks it). The field it names is picked too.
- **Beside its routine:** for a routine's log, *Run left40* (the routine the log is named for, `Left 40` being `left40()`) runs that routine in the simulator. It runs from the program in the run bar, in autonomous, from where the routine's `setPose` puts the robot, and both play on one timeline. *Replay* drives the simulated robot along the log's path, as for an MCL log.
- **A log with no path to play** (the [quick fit](#12-calibrating-to-your-robot)'s routine logs no pose) opens on the *Calibrate* page's *Quick fit* instead.

**Editing robots, fields and scenarios**

![Team 1239E's six-bar robot's config in the editor: its YAML beside the robot drawn from it, its outline from the CAD, with the front distance sensor just dragged forward](docs/img/ui_editor.png)

*Edit*, in a robot's or field's menu in the workspace list (right-click it, or click its ⋯), opens its config in a tab of its own, beside *Simulate*: the YAML on the left, the robot (or field) drawn from it on the right. A config that doesn't load opens the same way, from *Unreadable configs*, so you can fix it. A benchmark scenario's *Edit* opens its YAML alone, the editor's whole width (its *Design* view puts forms beside it, below), checked as you type as `vexsim bench` loads it ([section 11](#writing-a-scenario)), each problem at its line: its `robot:` and `field:` are looked for from the scenario's folder, and one that isn't there or doesn't load is an error at its line (one outside the workspace gets a warning that it wasn't checked). So is what a trial would fail on: a parameter to vary that no robot's `overrides` has, and, its robot loaded, a localizer the robot's sensors don't allow or a tracking wheel liftoff on a port with no rotation sensor (an IMU bias step on a port with no IMU, which changes nothing, gets a warning). Its *Summary* says what it runs.
- **The text:** a YAML editor with line numbers, folding, search and undo. What you type is checked as you go, with the same checks as `vexsim validate-config` (section 4), and each problem is marked at its line: underlined, with a dot in the margin, and listed below the editor, where a click goes to it. *Summary* shows what `validate-config` prints about the robot or field.
- **The diagram:** a robot from above in its own frame (+x forward, to the right): its footprint (or each part of its shape), wheels, tracking wheels, distance sensors with their beams, the IMU and GPS, and its center of gravity, labelled with their names and ports. A field shows its walls, obstacles and pieces. A part with a problem is outlined red (an error) or yellow (a warning). Click a part to select its line in the text; put the cursor in a part's line to select the part.
- **Dragging** a part moves it, in 1/8 in steps on a robot and 1/2 in steps on a field (hold Shift for 0.01 in and 0.1 in); the round handle of a selected sensor, wheel or rectangular obstacle turns it, in 15° steps (Shift: 1°). The arrow keys move the selected part a step, and `[` and `]` turn it. The numbers show beside the pointer as you drag.
- **Only the numbers you change are rewritten.** A drop rewrites just those numbers in the text, in place: every comment, blank line, alignment and key order stays as it was, and a coordinate you didn't move keeps its exact value (dragging `2.754921, 6.500079` along x leaves `6.500079` alone). A key the file doesn't have yet, such as a sensor's `heading_deg`, is added in the mapping's own style. A value that comes from a YAML anchor or alias can only be changed in the text. Ctrl+Z undoes a drag like any edit, from the text or the diagram.
- **Copy and paste:** on a robot's diagram, Ctrl+C copies the selected wheel or sensor (or, in the Design view, the selected part of the shape) and Ctrl+V pastes a copy, selected, a step right of and below it (each paste a step further). A wheel's copy takes the next free name (`lf2`, `lf3`) and joins the motor groups its original was in; a sensor's keeps its port if that's free, else takes the first free one. The copy pastes into any robot open in the app: copy in one robot's tab, paste in another's. A field's elements copy the same way (below, *Making a field*).
- **Saving:** nothing is written until *Save* (Ctrl+S). A tab with unsaved changes has a dot, and closing it (or the page) asks first. Saving keeps the file's line endings. If the file changed on disk since you opened it, the app says so and lets you keep yours or load the file's. The workspace list and the field view pick the change up at once.

**Making a robot: *New robot…* and the Design view**

![The example shaped robot in the Design view: a 12 × 14 in base, a round bumper behind and a clamp at its front with a notch, on a six-motor tank drive with an IMU, two tracking wheels and a distance sensor; the clamp's outline selected, its points in the panel](docs/img/ui_design.png)

*New…*, beside *Robots* in the workspace list (or *New robot…* at the end of the run bar's robot list), makes a robot config. Give it a name and say what it starts from: a 15 × 15 in rectangle on a 4- or 6-motor tank drive, an X-drive, a mecanum drive or an H-drive, or a copy of one of your robots. Its file goes beside your other robots (never over a file). It opens in its editor's **Design view**, and the next run uses it. Any robot's editor switches between *Design* and *YAML* in its bar.
- **Drawing its shape:** the tools over the diagram draw the robot as seen from above. *Rectangle*: drag from corner to corner. *Circle*: drag from its center out. *Outline*: click its corners, then click the first one again (or press Enter, or double-click) to close it; Backspace takes the last point back, Escape stops. Where parts overlap they merge, and the robot's edge is what touches walls, field elements and pieces ([section 4](#a-robot-that-isnt-a-rectangle-shape)). *Snap* sets what drawing snaps to (⅛ to 1 in), and *Mirror* draws each new part with its mirror image across the robot's center line. With *Select*, click a part to select it: drag it to move it, or drag its square handles to reshape it (a rectangle's corners, a circle's rim, an outline's points). The arrow keys nudge it a snap step and Delete takes it away. The panel shows its exact numbers to type over, with *Mirror copy* and *Delete*. A robot with a `footprint_in` keeps it when the panel gives the rectangle another size, and becomes a `shape` when it's moved, turned or drawn on.
- **Its parts:** the panel beside the diagram has a form for each part of the config:
  - its name, the motor rules it's checked by ([section 4](#validation)) and its motors' power as they count it. *Add an unplugged motor* puts one that's on the robot with nothing plugged into it on the books: 11 or 5.5 W, and whether it's the drive's;
  - the body: mass, inertia and center of gravity;
  - the drive: its type, how hard a planned path may turn it (*Cornering*, [section 4](#drivetrain); blank: half its grip), and every wheel's name, place, heading, type, diameter and drop (how far a drop-center wheel is lowered, up to 0.5 in; blank or 0 leaves `drop_in` out);
  - the motor groups: their ports (a negative port runs reversed), cartridge, gear ratio and the wheels each turns, with the wheel speed that gives. A tank drive's groups are `left` and `right`; an H-drive adds strafe groups. The cartridge list ends with the 5.5 W motor (a group of them), and a group of 11 W motors has a *5.5 W* box for the ports among them that are 5.5 W motors ([section 4](#drivetrain)), geared to its speed.
  - the mechanisms, each with its motors, its load and stops, and *Drive power*, ticked where the drive's motors turn it too. Renaming one renames it in the distance sensors' occluders that wait for it too; one an occluder waits for isn't taken away (the panel says which occluder) until that occluder is taken out or waits for another mechanism instead, or (one that waits for another mechanism too) no longer waits for it;
  - the sensors: each one's port and the fields its type has: its noise; an IMU's place, the way it faces and its scale error (over a full turn, or *Each way* apart); a rotation sensor's direction and tracking wheel; a GPS's place and the way it faces; a distance sensor's place, the way it faces and its height, and under *What it reads besides the field* its own scale and offset, its delay (blank: its noise preset's), its size gain, the chances that walls met at a glancing angle read short, episodes of something in front of it (their share of its samples, how long they last and how short they read), and its occluders: the robot's own parts in front of it while a mechanism is in a range of angles (each mechanism and range, what it reads and the object size and confidence it reports). A box left blank, or at its default, leaves its key out;
  - the overrides ([section 4](#overrides)): each one's value beside vexsim's own, with × to take it out; and to add one, its group and parameter (the form says vexsim's value and what the model's source says of it) and a number, or for a setting that's a word (`motor.zero_voltage`, `sensor.distance.beam`), one of its words. What the robot's check finds wrong with them, one alone or a few that together don't make a motor, is said under them.

  *Start over with a preset drive* replaces the robot's drive with one of the five. The wheels go on the robot's biggest part (its base, not an intake sticking out) and are drawn in until each is on the robot; the motors take ports the mechanisms and sensors don't use. *Add* puts a sensor on the first free port: an IMU near the middle, a tracking wheel, a distance sensor at the front looking ahead, or a GPS. Wheels, sensors and the center of gravity drag on the diagram as in the YAML view, and a part selected on the diagram is the one in view in the panel.
- **Ports:** a map of the 21 smart ports and what's on each; two things on one port are marked red (`validate-config` calls that an error). A port with a 5.5 W motor on it says *5.5 W motor*. On the diagram, where the motors themselves aren't drawn, a motor group with any says what it has beside the wheels it turns (*left: 2 × 11 W and 1 × 5.5 W*).
- **It all goes into the YAML,** in place, as a drag's numbers do:
  - a value is changed where it's written;
  - a new list item copies its neighbours' style: a flow `{...}` among flow items, a block among blocks;
  - a key is renamed where it is;
  - an empty `[]` or `{}` opens into a list or mapping, its comment staying where it was.

  So every comment and blank line stays. A change that would leave the YAML unreadable (a motor on port 30, say) isn't made, and the bar above the editor says why. One that reads but is wrong (two things on a port) is made, and listed under the diagram as in the YAML view. *Undo* and *Redo* (Ctrl+Z and Ctrl+Shift+Z on the diagram) step through every change, and *YAML* shows the text, which shares their undo history. Nothing is written to the file until *Save*.

**Making a field: *New field…* and its Design view**

*New…*, beside *Fields* in the workspace list (there even in a folder with no field), or *New field…* at the end of the run bar's field list, makes a field config. Give it a name and say what it starts from: an empty field, 144 × 144 in with its walls only, or a copy of one of vexsim's example fields (those in `examples/fields` that load, where vexsim is a clone), under the new name. Its file goes beside your other fields, or in `fields/` in a folder with none (never over a file). The next run uses it, and it opens in its editor's **Design view**: forms beside the field. Any field's editor switches between *Design* and *YAML* in its bar, as a robot's does.
- **The field:** its name, its size inside the walls (written even when it's 144 × 144 in), whether they carry a GPS's code strip, and how far from its place a benchmark may put each element.
- **Its elements:** a line each, saying what it is and where (`red goal circle ⌀ 10 in at -48, 48`). Click one, or click it on the diagram (a line anywhere on its tape; where things overlap, the smallest), and its form opens under its line, in view; Tab comes to the list once, and the arrow keys go along it, opening each in turn. An obstacle's form has its name, shape (a rectangle, a circle or a polygon), center, a rectangle's length and width, a circle's diameter or a table of a polygon's corners, its turn, its height (blank: taller than any sensor) and bottom, *Solid*, color, *Seen within* (blank: from anywhere), *At start*, *Changes* and reflectivity. Under *Its path during a run* is the way it goes for the sensors to see (seconds, x and y; drawn on the diagram while it's picked), and under *When a benchmark moves things* what it's placed as, what it moves with and the wall it's on. A line's form has its name, kind (the divider a run is judged by, or other tape), center, turn, length (blank: across the field), width and color; a piece's has its name, center, diameter, mass, friction, restitution and color ([section 5](#5-describing-a-field) says what each does). A color is picked in a color box and written `"#rrggbb"`; the × beside it takes it away (the viewer draws the element in its own color then).
- **Adding and taking away:** *Add* puts a rectangle (a 6 in square), a circle (4 in across), a polygon (a 6 in hexagon), a line (across the middle of the field) or a piece (like the field's last piece, and named after it, or else a 4 in disc of 0.1 kg) where there's room nearest the middle, inside the walls and an inch clear of every element (a line needs none), and opens its form: drag it where it goes. The × on an element's line takes it away.
- **Copies and their order:** under an open form, *Copy* (Ctrl+C) and *Paste* beside *Add* (Ctrl+V), into this field or another one open in the app; *Duplicate* (Ctrl+D), a copy just after it; and *Move up* and *Move down* (Alt+↑ and Alt+↓, or drag its line), which put it earlier or later in the file. The keys work in the list and on the diagram, on the element selected, and each change is one *Undo*. A copy goes where there's room nearest its original, inside the walls and an inch clear of the rest, its path with it, named the next number after it (`red goal 2`); it lands after the element selected, or at the end. An obstacle with no name is `obstacle <n>` to the robot code, by its place among the obstacles, so taking one away or moving one renumbers others. Where one of those would get the name of an obstacle the robot code changes, it's given the name it went by in the file, and the bar above says so; no other is touched.
- **Away at the start:** an obstacle that isn't there when a run starts is drawn hatched, inside a dotted edge, with what's under it showing through. The key under the diagram says so where a field has one.
- **Pushes:** *Add pushes* gives the field other robots' shoves, one a run with the rest at its defaults, and *Take the pushes away* takes `pushes:` out again.
- **What it keeps to:** a new shape gets the size it needs where the old shape's was (a circle as wide as the rectangle's narrower side, a square around the circle), and a circle loses a rectangle's turn. An obstacle that isn't there at the start is one the robot code puts there, so it `changes`, and one the robot code changes needs a name of its own (`vexsim::set_element` finds it by its name). Unticking *At start* before ticking *Changes*, unticking *Changes* while it's away, or a name that leaves such an obstacle with none or shares it, isn't made, and the bar above says why. Nor is a corner that would leave a polygon with a notch, a path for an obstacle that's solid, a path's time out of order, or a number the field can't hold (a restitution over 1, say).
- **Defaults are left out:** a box left blank, or a value typed at its default (a reflectivity of 1, a friction of 0.4, a turn of 0, a push's 4 in, 3 s and 12 s), takes its key out of the YAML, as does ticking a box back to its default (*Solid*, *At start*, *Changes*).

  As in a robot's Design view, it all goes into the YAML in place, every comment kept: a change that would leave the YAML unreadable isn't made, a value that comes from a YAML anchor or alias is changed in the text (the bar says so), *Undo* and *Redo* step through every change, sharing the YAML view's history, and nothing is written to the file until *Save*.

**Making a benchmark scenario**

*New…*, beside *Benchmark scenarios* in the workspace list (in a folder with a robot), makes a scenario for the *Bench* page: give it a name, the robot it drives, the field (or none: an empty field), the task (to a point, to a pose, a turn, a straight drive or a path to follow) and its file (beside your other scenarios, or in `scenarios/`). It writes one to start from, never over a file: the task for the robot on the field, with the task's built-in controllers, and what else a scenario can hold (disturbances, what each seed varies, a controller's options) written in as comments. It opens in its editor (above), and the *Bench* page has it picked.

**A scenario's Design view**

A scenario's editor switches between *Design* and *YAML* in its bar, as a robot's does. *Design* puts a form for each part of the scenario ([section 11](#writing-a-scenario)) beside its text, which shows each change where it's written:
- what it is: its name and description, and the robot it drives and the field (or none), picked from the workspace's and written from the scenario's folder;
- on its field: the robot where each trial starts, and where its task sends it, drawn on the field and dragged there: the start, a point or a pose, how far it drives (along the line it faces), the heading it turns to, or each of a path's points, numbered. They snap to half an inch, a heading to 15° by its round handle (Shift: 0.1 in, 1°), and the start stays inside the walls. The button of each under the field picks it: the arrow keys move it and `[` and `]` turn it, by the same steps. Each writes its numbers where the YAML has them, as the boxes below do;
- each trial: where the robot starts, one noise preset for every sensor (or each sensor's own), the battery's charge, the time limit, how long the robot is watched after its controller is done, whether it's watched to the check at 15 s (by the time limit, on or off), and the voltage cap its motors are assumed to have (the robot's own, none, their rated speed, or both compared);
- the seeds of a grid: its robots' and its runs', typed as `0-9` or `0, 1, 2`, with how many trials that makes. A grid has both, so the first list of one brings the other in at 0, and one taken out takes both;
- the task: its type and that type's fields. A path's waypoints are a table: change a point, add one at the end (as far on again as the last step went) or take one away. A new type gets the fields it needs, from where the old task went (its point, or its path's end) or else two feet from the start, and loses those it doesn't have; the bar says which controllers can't do the new task.
- what goes wrong: *Add* a push, an IMU bias step or a tracking wheel liftoff, a second into the trial, then change or take away each. *Type* makes one another type where it's written: it keeps when it happens, and how long it lasts where both last, and starts with the new type's own numbers. A liftoff picks one of the robot's rotation sensors, a bias step one of its IMUs (or every IMU); with a robot that doesn't load, a port is typed.
- what each seed varies: how far elements and pieces are from their places (by an offset each, or a spread for all), the field's side, whether that's drawn once for each robot of a grid, how far the robot really starts from where its odometry believes, and its heading (standard deviations), the battery's range, and the parameters: any number a robot's `overrides` sets ([section 4](#overrides)), picked from the list (its model's value beside it), over a range that starts a tenth either side of that value.
- the localizers: add the robot's baselines (or all), or one of your own as `file.py:factory`; take one away (the last leaves the default, all).
- the controllers: add one, name it, and pick its kind: the task's default, one of its built-ins, `pros` with one of the workspace's PROS projects, or your own as `file.py:factory`. Its options are names and values (a number, true or false, or a word) to add, change, rename and take away. An option that's a list or a mapping has its parts under it, each in a box of its own (*Add an item* puts another like the last at a list's end), however deep they go.

A box left blank takes its key out of the file, so its default applies (the box shows it, greyed); one with no default needs a value. It all goes into the YAML in place, as the robot's forms do, every comment kept; a folded description stays folded, its lines wrapped again. What a form can't take (a time limit of 0, a range from high to low, a name another controller has) isn't written, and the bar says why. What reads but is wrong (a controller the task can't use, an option `vexsim_motions` doesn't have) is written, and the check's words show under its form, as they do under the editor. *Undo* and *Redo* step through every change, shared with the text. Nothing is written to the file until *Save*.

**Making autonomous routes: the autonomous maker**

![Team 1239E's L_5P routine (C++, on FBLib) in the autonomous maker: its steps on the left, a move to a goal selected and open in its form; on the field, each step's planned end (the robot's outline, numbered), the way there, and where the simulated robot really went](docs/img/ui_maker.png)

*Edit*, in a route's menu in the workspace list, opens an autonomous route ([section 9](#autonomous-routes)) in the **autonomous maker**, a tab of its own: its steps beside its field. *New…*, beside *Autonomous routes*, makes one: give it a name, and pick the PROS project it's for (one that uses LemLib or holds FBLib), the robot and the field. For LemLib its file goes in the project's `routes/` folder (never over a file), with no steps yet, starting where the run bar's start is. In a project that holds FBLib it's a routine in the project's auton file, registered with `FBLIB_AUTON` under its name; for a project that has both, *Library* asks which, FBLib's routine unless you pick LemLib's route.
- **An FBLib routine** opens here from the workspace list, which lists an FBLib project's routines under *Autonomous routes* by the names they're registered under ([section 9](#picking-an-autonomous-routine)). It's the routine's C++, the only copy: each top-level statement is a step, code that isn't one (an `if`, a loop) is shown as code, *Add a step* offers FBLib's motions as the project's headers declare them (`moveRAMSETE`, which follows a list of poses, starts as a straight line ahead; each pose is x, y and the way it drives there, in radians; its ↑ and ↓ put it earlier or later in the list, as a path's points' do), and a motion's form has every field of its params structs, each empty one FBLib's default, with the struct's comment as its help. A drag on the field changes only the number it drags in the file. *C++* shows the text where *YAML* would, and *Save* writes the auton file in its own line endings. It's drawn and run with the run bar's robot, field and start, by its own name, and its plan is FBLib's own dry run of it. Its start is its own `setPose`. Where a function it calls first sets the pose instead (the team's routines call `leftGeneralStart()`), it's drawn from there, read-only, beside the name of the function to change it in. Renaming it (*Name*) takes its tab and the page's address with it, and once it's saved, what the run bar has picked of it (*Routine*, or `FBLIB_AUTON` among the environment's variables). Saved runs of its project that still have the old name are listed then, and saved sweeps of its runs that vary `FBLIB_AUTON` over it, with a button that writes the new one where they have it, the rest of `.vexsim/launch.yaml` and `sweeps.yaml` and their comments as they were. Nothing's written there unless you press it: one left alone says that the routine isn't there when it runs. Where its FBLib is from before it could run a routine by its name, the routine opens with that as an error, and isn't run.
- **An FBLib route from before December 2026** (`library: fblib`) opens with one thing to do: *Convert…* writes it into the project's auton file as a routine, as `vexsim route convert` does ([section 9](#autonomous-routes)). It shows the change to the file first, with the command's notes, then writes it and opens the routine, with the route's robot, field and start in the run bar (a routine names no robot or field of its own), so it runs as the route did. The route's file stays, for you to delete.
- **Its steps:** a numbered list, each step in a few words (its target and every option that isn't left at its default), with what the last simulated run says about it: when it ended (seconds into the autonomous period), how far from its planned end, ⏱ if a motion used up its timeout, how a motion that fell short says it ended (*STALLED*, say), and ⚠ if its end runs into a wall or a field element. Click a step to open its form: its target, timeout and LemLib's options (each left empty keeps LemLib's default), or a function's arguments (empty: the function's default). *Add a step* puts one after the selected step: type in its box to find one of LemLib's motions, one of vexsim's own (an arc, or a smooth path through points: [section 9](#autonomous-routes)), a pause, or one of the team's functions, then pick it with ↑/↓ and Enter or a click. Any part of a name finds it, in any case, with or without its spaces and underscores: `front int`, `intake` or `sfi` find `startFrontIntake()`, `moveToPoint` finds *Move to a point*, and a header's name finds its functions. With nothing typed it lists them all. A function in one of the project's headers that the route doesn't list yet says *(adds it)*: picking it ticks its header under *The team's functions* too. *The team's functions*, under the route's name, lists the project's own headers under `include/` to tick (the route's `functions:`), any other header the route names (ticked, to untick), and a box that adds any header of the project's by its path (`include/main.h`, `src/moves.hpp`); it also lists what its headers declare that a step can't call, and why, under *Can't be steps* (as `vexsim route check --functions` does). A motion added here waits until it's done (`async: false`), so the route runs as it's drawn, one step after another, with a timeout for how far it goes and turns; its form's *Then* makes it go on at once instead, as LemLib's default does. Drag a step to another place in the list (or Alt+↑/↓). Ctrl+C and Ctrl+V copy a step and paste it after the selected one, in this route or another; Ctrl+D duplicates it, Delete takes it out, ↑/↓ select.
- **The field:** the robot where it starts (drag it; its round handle turns it) and where each step is planned to end: the robot's outline there and the step's number, joined to the step before by the way there. Steps that end in one place share a number (`1–3`: a move, then a turn and a pause there); click it to select them in turn. The selected step's target (a square) drags wherever the pointer goes (to 0.1 in), and its heading (a round handle) turns in 15° steps (Shift: 1°); so do the start's. The tools above the field add a step where you click: a move to a point or a pose, a turn or a swing to face it, or a smooth path to it. An FBLib routine's are the ones its FBLib has: *Move pure pursuit*, *Move planned*, *Swing to point* and *Settle at* among them. An arc's or a path's planned trajectory is drawn whole, shaded from light to dark by its planned speed (a key in the corner says how fast); a selected path's points are diamonds to drag. So are the poses of an FBLib routine's `moveRAMSETE`, drawn as soon as the step is there: the way through them, and from each a line the way it drives there, whose round handle turns it. The wheel zooms, dragging the field pans, a double-click shows it all.
- **Planned at once, then simulated.** The plan follows LemLib's targets: `move_to_point` ends facing the way it went, `move_to_pose` is drawn as the curve LemLib's carrot point makes, a turn stays where it is, a swing pivots on its locked side; and the team's functions move as their `// vexsim:` comments say ([section 9](#autonomous-routes)). It changes with every edit, and follows a drag as it goes. A moment after each change the route runs headless, as `vexsim route run` does (a project's first run builds it): the path the robot drove is drawn, and where each step really ended, a dot joined to its planned end.
- **The simulated run.** Under the field, a line says how the last run went, with *Seed* and *Noise* beside it (`--seed` and `--noise`: as the robot's config has it, or a preset), each tab its own: a new one simulates the route again at once. So does *Simulate again*, after a change the route can't see (to the project's code, say, or a build error fixed). Untick *Simulate automatically* and nothing runs by itself, in any route's tab: the line says when the route has changed since it was simulated, and *Simulate* runs it as it is. The steps are still drawn as planned, FBLib's own plan aside, which comes with a run; the browser remembers the choice. *The simulated run, step by step*, below, is the table `vexsim route run` prints, with when each step started too: for each step, when it started and ended, how long it took, where the robot really was then, where LemLib's odometry put it (FBLib's, for an FBLib routine, and where FBLib's own plan ended the step), what an arc or a smooth path says of itself (*By its own account*: how far LemLib's odometry left it from its target, how fast it still moved, and how far it fell behind its plan where that's 2 in or more), and how it ended, in red where it used up its timeout, gave up, or didn't start or end. *Copy JSON* and *Save JSON…* give the run as `vexsim route run --json` prints it, byte for byte.
- **Over several seeds.** One run is one draw of the sensors' noise. *The same over several seeds*, below, runs the route as it stands in the editor once for each of several seeds (5, from 0 on, unless you type another number, up to 100), side by side on the computer's cores, with the *Noise* beside *Seed*. It says how long the whole takes against autonomous's 15 s, on average and at the latest, then for each step how far off it really ended, on average and at worst (from its target, a turn's in degrees; a function's, from where its comment says it ends), and how it ended, in how many of the seeds. Under that is each seed, with what went wrong with it: a step that used up its timeout, gave up or wasn't reached, or an end past the 15 s. *Show* puts that seed into *Seed*, which shows its run by itself. You can go on editing meanwhile: a change to the route stops it, and so does leaving its tab. Nothing of it is kept in the workspace; a sweep (*Sweeps*) is what keeps its results.
- **Mirror ↔ and Mirror ↕** make the route for the other side of the field, across x = 0 or y = 0: a copy beside it, named *(mirrored)*, its targets and headings mirrored, its turns the other way round, its swings on the other side, and the team's functions' arguments mirrored as their comments say. What it couldn't mirror (a function that doesn't say how it moves the robot, a routine's target or heading written as code, a motion inside its `if`) is listed.
- **Watch** saves the route and runs it on the *Simulate* page, recorded like any run, with its timeline and plots. A route runs live as `vexsim run --route` runs it, built with the route runner and checked as that checks it (a step that calls a function no file defines keeps it from starting, and the run says why). An FBLib routine runs live by its name, as `vexsim run --routine` runs it: from *Watch*, from the run bar's *Routine* list, on *Restart* and on *Run on save*.
- **Export…** writes a LemLib project's routes into it as routines, for the robot ([section 9](#autonomous-routes)); an FBLib routine is already the robot's code, so it has none. It saves the route first, then shows what it would write: the routines, each with where it starts, each file it changes (new, changed or as it is), with the change, and the routes it leaves out, and why. Where the project's copy of vexsim's motion library is from an older vexsim, the dialog says so, with a box to tick to update it in the same export. *Export* writes it, and the run bar's routine list has the new routines. It reads the routes' files, so another of the project's routes with changes not saved in the maker is exported as it was last saved, and the dialog says which. *Export routes…*, in a project's menu in the workspace list and in its row on the *Build* page, opens the same for the project.
- **It all goes into the route's YAML,** in place, as in the Design view: every comment stays. *YAML* shows the text, where a problem's place is a click away; *Undo* and *Redo* step through every change, from either view. Nothing is written to the file until *Save* (Ctrl+S).

The tabs along the top hold the pages for the other commands, *Sweeps*, *Bench*, *Calibrate*, *Analyze* and *Build*, and *Guide*, vexsim's documents; vexsim's menu (⋯) ends the row. A command with no page of its own is where it belongs: `validate-config` in the editors, `route` in the autonomous maker, `plot` and `replay` on *Simulate* (its *Plots*, and a telemetry log clicked in the list), `routines` and `doctor` on *Build*, `calibration-routine`, `calibrate` and `logger add` on *Calibrate*, `mcl-stats` on *Analyze*, `bench compare` on *Bench*, and `shortcut` and `vscode` in the menu.

**Sweeps: saved runs, many times over, measured**

![A sweep's result: team 1239E's six-bar program, its four routines with RCL + MCL and with odometry alone, 6 seeds each; the position error averaged over the seeds and at the end, the two ranked, and L_5P step by step](docs/img/ui_sweeps.png)

**Sweeps** runs saved runs many times over: each one once per *variation* (values of environment variables its program reads) and per *seed*, with the robot put down a little off its start each time, as a hand does. Every trial runs headless, in parallel, until its program finishes or the time limit passes, and is measured by how far the robot code's pose was from the truth while the program ran (autonomous and driver control): the mean, the maximum and the error at the end, the worst heading error, and how long the program ran.
- **This repository's sweeps are team 1239E's:** *1239E six-bar on FBLib: RCL + MCL vs odometry* runs the six-bar program's four routines (*L_5P*, *R_5P*, *L_4P_E* and *Skills*) with FBLib's MCL and wall resets and with its odometry alone (`FBLIB_TRACKING`), 6 seeds each: 48 runs, a little over a minute on 6 cores ([its README](examples/pros_projects/1239e_six_bar_fblib/README.md#what-the-simulation-found) has the table). *1239E six-bar on FBLib: MCL particles* makes its Skills run with 256 to 2,048 particles ([what they buy and cost](docs/benchmarking.md#particles-against-cpu-an-example)).
- **Making one:** pick a sweep, or *New sweep…*: a name, the saved runs (*Filter*, *All*, *None*), and under *Vary environment variables* one row per variable with its values separated by commas (every combination runs; a value with a comma of its own goes in quotes: `"12,30"`). A variable's box offers the settings the chosen runs' programs say they read (above), and its values' box says what the code has for it. Then the seeds (and the first one), the placement error (standard deviations in x and y, inches, and heading, degrees; a seed puts the robot down the same way for every run and variation), the time limit and the worker processes (all but one core by default, half of them when code is timed). The count below says how many trials that makes. *Save* keeps it in the folder's `.vexsim/sweeps.yaml`, for a team to commit; *Run* runs what the form says, saved or not.
- **Replaying logs:** once a chosen saved run follows a log (the list says it *replays logs*), *Replay these logs* lists the workspace's logs a run can follow (MCL logs, and robot logs whose code logged a pose), with *All* and *None*: each chosen run replays each log ticked, as `vexsim sweep --follow` does ([section 6](#many-runs-vexsim-sweep)). The count multiplies by the logs, a time limit shorter than the longest log is raised to cover it, and each replay is named for its run and its log (*Replay an MCL log (Python tank drive): left40_simulated.1239e*). A run that replays whichever log it's given doesn't run with none ticked, and the page says so. *From a recorded run*, under the list, adds a log a recorded run's code wrote to its card (one a run can follow): pick the run, then its log, and *Replay it too*; it's listed by the run it's from. *Save* keeps the logs with the sweep.
- **Brain CPU:** with a PROS program among the chosen runs, *Brain CPU* asks what its code costs a Brain. *Measured on this computer* (`--cpu measure`) changes nothing in the simulation; *Brain timed by* takes a calibration session whose CPU test timed your Brain, and *Brain slower by* a guess without one. *Charged, from a measured run* (`--cpu charge`) makes the code take as long as it did in a recorded run that was measured, or in a file of costs from the folder. Beside them is what a variation is held to: *CPU budget*, *As good as the best* and *Control within*. A saved run can bring a choice of its own: it holds under *As each saved run asks*, which is how the box starts, and the page says which runs have one. Anything picked there goes for them all, *Not counted* too (`--cpu off`). The result then has the *Brain CPU* table `vexsim sweep` prints, and *cpu_trials.csv* and *cpu.json* to download ([CPU budgets](docs/benchmarking.md#cpu-budgets-for-pros-programs)).
- **From a terminal:** `vexsim sweep NAME` runs the same sweep and prints the same result ([section 6](#many-runs-vexsim-sweep)).
- **The results** fill in as trials finish: a table with a row per saved run and a column per variation (the mean / max / final error averaged over the seeds; the lowest mean in each row in bold); once the sweep is done, under it, the error at the end as `vexsim sweep` prints it (mean / p95 / max over the trials, and the trials the code was lost in); the trials that failed, with why; the error over time, a chart per saved run with a line per variation, for one seed at a time, all on one scale; and *Every trial*, with its numbers. *Watch* runs a trial again on the *Simulate* page, exactly (same seed, same placement, and charged the same CPU time if it was), recorded like any run. Above them, *trials.csv*, *steps.csv* and *result.json* download the files the sweep wrote: a row per trial, a row per step of every trial, and everything (the summary and the ranking `vexsim sweep --json` prints, and every trial). Once a sweep is done, what it said as it ran stays under *Log*, below the form. *Results*, beside the page, lists them: the newest 20 stay, and any you *Keep*.
- **A finished sweep says how the routine went too:** *Ranked* orders the variations, best first by how far the code's position was from the truth over every run and seed (with more than one variation); one with no result in trials the others have is last, without a place, and says how many. *The routine, step by step* has, for one saved run at a time, each variation's autonomous time, how many trials ran past it, the perimeter check and the trials in which the code was lost; then each step of a route, or each motion the code reports, with a column per variation: how far the robot really was from the step's target when it ended, mean / worst, the nearest in bold, and how it ended where that wasn't as a motion should. *Each step in full* has one variation's steps with when each ended, how long it took, what the code believed and how fast the robot still moved.

**Bench: benchmarks** (`vexsim bench`, [section 11](#11-benchmarking-algorithms-vexsim-bench)). Pick a scenario (or click one in the workspace list) and the page describes it: the task, the robot, its motor rules and watts, its sensors' preset, what goes wrong, what each seed changes, whether each trial is checked at 15 s, and each controller's options (to change them, *Edit* the scenario: above). It reads the scenario again whenever the workspace list is read again (a save in the app, the window getting the focus back after a change, *Refresh*), keeping out the localizers and controllers you left out, and says before *Run* when its robot or field config doesn't load. Choose the localizers and controllers to compare, the seeds and the workers, and *Run* (while it can't be pressed, the line beside it says why); a bar counts the trials, and once it's done, what the job said stays under *Log*.
- **Motor rules** (`--rules`) hold the robot to *Override*'s motor budget or *Pinnacle*'s in place of the scenario's rules, or its own. A robot that breaks them isn't run: the page says which rule, as the command does.
- **Trials** are a list of seeds, each a robot and a run of its own, or *A grid of robots by runs* (`--robot-seeds`, `--run-seeds`), each list typed like `0-9` or `0, 1, 2`. A scenario with a grid of its own runs that, unless you type another. The page takes up to 10,000 trials of each combination, a grid's included, since it holds every one.
- **Brain CPU** (`--cpu`), for a scenario with robot code among its controllers, measures what that code costs a Brain, or charges it what a run was measured at, as the run bar's does. *CPU budget*, *As good as the best* and *Control within* are what each setting is held to in the table ([docs/benchmarking.md](docs/benchmarking.md#cpu-budgets-for-pros-programs)).
- **The result:** each combination's success rate, final position error (for a turn on the spot, its final heading error), localization error at the end and completion time (mean and 95th percentile), path error, and how much of the run its drive was at its limit. *Every metric* has the rest. Above the table, what `vexsim bench` prints there: the motor rules and the robot's watts, the sensor preset, whether the 15 s check was on, what the robot was told (motors warm at the start), what the trials assumed of what nobody has measured (`motor.zero_voltage`, `motor.hold_target`), and how the controllers rank under each voltage cap, for a scenario that compares both. *How it was run* has the report's table of settings, each controller's defaults included. Under the table, how the trials ended, as `vexsim bench` notes it: stopped with an error (how many trials, which and why), done while the robot still moved, the estimate lost, ended touching a wall, and the robot code's own words for how its motion ended (FBLib's, say). Then a chart per metric of how often each combination does at least that well, and each combination's worst trial, which *Watch on the field* plays back on the *Simulate* page, plots and all, with the scenario's robot, under the rules it ran with, and the field as that trial's seed laid it out. (If the robot's file or the field's has changed since, it's drawn as it is now, and the console says so.) The command line that runs the same benchmark is at the bottom.
- **Its files:** *Open the report* opens the HTML report `vexsim bench` writes, and the CSVs and `bench.json` download beside it. The report needs matplotlib (`pip install -e ".[viz]"`): without it the page says there's none, and `trials.csv` and `bench.json` are written all the same.
- **Kept:** *Benchmarks*, beside the page, lists those run here: the newest 20 stay, and any you *Keep*. Its × deletes one, once you say *Delete* (or *Cancel*), as on *Sweeps* and *Calibrate*.
- **Run at a terminal:** *In the folder*, below it, lists the benchmarks run at a terminal into the folder: each folder with a `trials.csv` and a `bench.json` of its own, such as a `vexsim bench --out` folder or `docs/benchmarks/s_curve_100`. One opens as one run here does: its report, CSVs, `bench.json` and Brain CPU table, and its worst cases on the field when the workspace has its scenario where `bench.json` names it (the path `vexsim bench` was given, from the folder it ran in). Without the scenario, *Worst cases* says why they can't be watched, and the final error is still the task's where `bench.json` names the task (a turn's is its heading); an older `bench.json` doesn't, and shows the position's. A folder's files must be its own: a link to a file elsewhere isn't read. It can be compared, but not deleted or kept.
- **Comparing two:** *Compare* is `vexsim bench compare` ([section 11](#11-benchmarking-algorithms-vexsim-bench)). A and B are each a benchmark run here or one in the folder, with its combination: A is the benchmark open until you pick another, and none is read until it's picked or opened. Left as *A's benchmark*, B compares two of A's combinations, both picked; two benchmarks with no combination picked compare each one they share. *B trades time for accuracy* is `--trades-time`. *Compare* shows the verdict (*Regression*, *No regression* or *Improvement*, and in what), each metric's mean difference with its 95% interval and the 95th percentile's change (the drive's saturation in percent), success with its Wilson intervals and McNemar's p, the timeouts and crashes, and each rule, *holds* or *FAILS*; it names each side as the command does (a benchmark run here by its folder, `.vexsim/bench/<id>`), and says so when the two assumed differently or ran under something else that differs (the robot, its rules, the noise). Two whose trials don't pair aren't compared, and it says why. An answer shows only while the form still asks what it answers. *Download JSON* saves what `--json` writes.

**Calibrate** ([section 12](#12-calibrating-to-your-robot); [the calibration guide](docs/calibration_guide.md) walks through it) makes the simulated robot behave like the real one. It has three tabs.

*Session* runs a whole calibration session, as `vexsim calibration program`, `collect` and `calibrate` do, in five steps down the page, and a sixth, optional: the hardware tests. A row at its top says where the session is: each step done, next or to do, by what's there (the robot and field picked, the program written, the runs collected, a good run for every test, the fit's report). Click a step to go to it; *In the guide* opens its section of the calibration guide.
1. *The robot and the field*, with the field's elements where they'll be. *Edit* opens either one's config.
2. *Plan the session, and write its program.* Give the program's folder, a PROS project made with `pros c n` (the page says so if it isn't one yet), the room to keep around each test (*Room (in)*, `--margin`) and the *Workers*, how many simulations run at once (`--workers`; empty: the computer's cores, up to 8). *Plan and write the program* finds where on the field each test fits (a minute or two) and writes the program into the project; *What it wrote* lists each file it wrote. *Plan only* writes the plan and its maps alone, into the folder's `plan/` (`vexsim calibration plan --out`), to try the field's config or the room first; a folder that has the program keeps the plan it was written with. A plan and a program asked of one folder at once don't both run: the second is refused until the first ends. The page then shows the commands that put it on the robot (`pros make`, `pros upload --slot 8`) and the plan: each test, its runs, where to put the robot (measured from two walls), its *Room to spare* and its map, with `plan.txt` and `plan.yaml` to download. The optional stop comparison's spot comes last. A test with no spot is named, with why, what's in the way, and what the session lacks without it (with no distance sweep, the distance sensors' calibration). *Write this program again* shows where the program in the folder is an older vexsim's (one from before December 26, 2026 doesn't tell the brain the motors' cartridges, and its logs can't be fitted), or for another robot, or for this one's motors and sensors as they were wired before. Click a map to open it full size, to print. A folder whose `src/main.cpp` is another program's is refused, as the command refuses it; when that file is all that's in the way, *Write over its src/main.cpp* appears, and asks once more before the program is written over it (`--force`). A folder with code of its own beside it is never written over.
3. *Run the session, and collect its logs.* Pick the session's folder (*New session*, beside the page, names one by today's date, and a number where today has one already) and collect the logs:
   - *Collect from the card* finds the brain's card and copies the session's logs into the folder. Logs that another session in the same folder has already, an earlier one's still on the card, are left out: it says how many, and *Collect them here too* takes them as well (`--again`).
   - *Collect* takes them from a folder instead, such as a copy of the card.
   - *Over USB…* listens for each log as the program sends it over the USB cable, through `pros terminal`, until *Stop listening*. Where PROS picks the wrong serial port, name the brain's in the box beside it (`pros terminal PORT`: `COM5`, `/dev/ttyACM0`, `/dev/cu.usbmodem1101`); the box takes a port's name and nothing else. Where the app can't find `pros`, name the PROS CLI under *Toolchain* on the *Build* page (*PROS CLI*, which is `VEXSIM_PROS`).

   *Practice in vexsim first* has the simulated student run the program on the simulated robot, test by test, with the same screens and spots as the real robot. Its logs go into a practice session of their own, so you can try collecting, fitting and applying before the field. By default the simulated robot is made a little unlike its config (smaller wheels, an IMU further off, a different grip), so the fit has something to find.
4. *Each test's runs:* each run's log and what it measured, such as *the IMU read 3611.2 deg for 3600: 0.31% more than it turned*. *Use* says whether the fit uses the run; a run the checks left out says why. *These logs can't be fitted*, above them, says so as the first of them show it (an older program's do from the free spin on), and why. The menu's optional tests come last, marked so, each with what it measured too: *hold, stopped with 0 V: rolled 8.4 in more, then moved 3.9 when pushed*. *Play*, on a run that starts on a spot of the plan's, plays it on the field from there (above). *Quick fit*, on one the program drove (not the push, nor the stop comparison, which are pushed by hand), picks its log on the *Quick fit* tab, to fit the simulator to that run alone (as `vexsim calibrate ROBOT SESSION/runs/LOG` does).
5. *Fit the session* fits the runs, as `vexsim calibrate ROBOT SESSION` does (a few minutes), with the *Workers* beside it (`--workers`). It shows:
   - whether the held-out run matches;
   - what *Apply* writes into the robot's config;
   - the drive model's line, for routes: *Copy* it, or *Write into the route* with a route picked, which opens it in the autonomous maker with the numbers in its `drive:` section, to look over and save there. And the same in C++ for an FBLib project's `ChassisConfig`;
   - each step's values: before, after, how well each is known, what it rests on, and why one isn't written;
   - the plots.

   *Apply them* opens the robot's config with the changes written in, its comments kept, for you to look over and save. If the config changed after the fit, Apply refuses: fit the session again first. *report.md* and *changes.yaml*, above the report, download the files the fit wrote in `SESSION/report/` (`changes.yaml` is what *Apply* writes). A session fitted at a terminal with `vexsim calibrate ROBOT SESSION` shows its report here too, and *Apply* works on it when the robot's config is in the folder.
6. *The hardware tests (optional)* fits the menu's last tests, with some of the session's own, as `vexsim calibration hardware` does: what 0 V does, the battery, how motors heat, their delay, the speed limit, the 5.5 W motors, the IMU each way, the distance sensors, the brain's speed and a taped field ([T1–T10](docs/hardware.md#measurements-for-t1t10)). It takes seconds. The session's last device check must have passed; the page says what to fix if it didn't. It opens with the session's latest fit, one made at a terminal too, and says when that was. What it asks for:
   - *Room temperature as the Heat log ran* (`--room-c`), which only the Heat log needs. The distance sweeps are read on the field picked in step 1 (`--field`).
   - For the brain's speed, two files of the folder, picked from those that are one: a CPU profile recorded on this computer (`vexsim run --cpu measure --cpu-out FILE`; `--profile`), and a log of your program that times its localization on the brain (`--localization-log`). A practice session has no brain to time, so it doesn't ask.
   - *The taped field survey* (`--tape`), a form: the field's three spans each way, and where the robot was parked for each *Tape survey* log, with what its sensors read there to know it by. *Hold out* keeps a place from the fit, to check it with. *Save the survey* checks it and keeps it in the session's `tape.yaml`, [as the command takes it](docs/hardware.md#taped-field-survey); one written by hand shows in the form, and keeps its comments when it's changed there. Fitting saves it first. Untick *Fit with the taped survey* to leave it out.

   Then each test by its number, in words: what it found, what the config has, and whether *Apply* writes it; or why it found nothing, and what it needs. Below are how the heat logs fitted, what the IMU read cold and warm, the brain against this computer, kernel by kernel, and each distance sensor the survey tells, with how far off its places are. *Apply the changes* opens the robot's config with them written in, as in step 5, and *Put the taped size into…* the field's config; either refuses if that config changed after the fit. *hardware.json* downloads all of it.

The workspace's sessions (each a folder with a `session.yaml`) are listed beside the page, and under *Calibration sessions* in the workspace list. A session's runs and report aren't listed on their own.

*Autonomous check* is `vexsim calibration check-auton`, for your real autonomous against the calibrated simulator:
- the team's pass marks (*Save as the team's* writes them to `.vexsim/calibration.yaml`);
- *The code the robot ran*: the PROS project; *Its routine*, which of the project's routines the logs are of, where their name doesn't say (`--routine`; the list follows its `include/custom/auton.hpp`); and the *Environment for the program*, `KEY=VALUE` a line, as the robot ran it (`--env`). Below them, vexsim's logger in that project, as `vexsim logger add` would find it: its two files (new, already there, or replacing what's there), *Add vexsim's logger* to copy them in, a warning while the code never starts a log (`vexsim_log::start`), and what `src/main.cpp` adds to log, with *Copy* (LemLib's pose and all, for a LemLib project). The project is read again when the app's window gets the focus back: edit `src/main.cpp`, then come back.
- *The real runs*: the robot and the field, and the routine's robot logs in the workspace. Under each log you tick, type where that run ended, from the tape marks (`front-left: 27.25 from +x, 56.5 from +y; back-right: 19.75 from +x, 39.25 from +y`); the page reads it back as you type. *Import from the card* lists the logs on the brain's card, once it's in this computer (`vexsim_NNNN_*.csv`, each with what it is), copies those you tick into `calibration/auton` (or the folder you give) and ticks them for the check: a routine's logs only, each other one named with what it is. A simulated run's *Files* have *Autonomous check* for a routine's log, which lists it here too, ticked, with what the run ran picked. *Simulated runs* is `--seeds`, and *Workers* `--workers`.

*Check it* runs the routine in the simulator a few times and compares. It shows the verdict, each real run against the simulated ones (how far apart they ended, how far apart through the run, when they first parted by more than the mark), each simulated run's end and their mean, where they started, how far the real and the simulated ends spread, and the plots; *report.md* downloads its report. Checks are kept beside the page, those made at a terminal with `vexsim calibration check-auton` too; a run's *Play* plays its log beside its routine (not a log from outside the folder, which a check made at a terminal can name).

*Quick fit* is a fit from one run of a short routine on open floor (`vexsim calibration-routine` and `vexsim calibrate ROBOT LOG`): *1. Log the routine on the robot:* pick the robot and its PROS project; the page lists the routine's maneuvers and the files it adds, the routine's two and vexsim's logger's two (new, already there, or replacing what's there), and *Add the routine* writes them. *2. Fit the simulator to the log:* robot logs in the folder are listed under *Robot logs* in the workspace list (the CSV from the SD card, or a saved terminal capture, `.txt` or `.log`, with one inside). *Import from the card* copies the card's logs you tick into `calibration/quick` and picks the first; under *From a recorded run*, pick one of the app's recorded runs (one made since the page was opened too) and its robot log, and *Fit it* picks that log; and a simulated run's *Files* have *Quick fit*, which picks the run's robot too. Pick one and the parameters to fit (the wheel parameters by default, with their values now), or *Only compare*, and *Fit*. *Fit another parameter too* adds any other parameter a replay of the robot's log uses, as `--fit` names it: its wheels', its motors', the chassis's and the battery's (not the field's, as a replay has no walls, nor one at 0 or with no limit, which a fit can't scale). A fit keeps each value where it makes a robot (a fraction up to 1, a current limit up to the stall current), and one the log doesn't move is marked "poorly determined by this log" alone: the others stay known. *Workers* is `--workers`. The result: the fitted values and how sure the fit is of each, the battery's resistance read off the log, the difference between simulated and logged readings before and after, and charts of each logged reading against the simulation's replay. *Add the fitted values* opens the robot's config with them under `overrides`, written in place (comments kept), for you to look over and save. For a two-sided drive the result has the drive model's line too, for the arcs and smooth paths of routes: *Copy*, or *Write into the route* (as a session's report has it). To try it, `examples/logs/full_omni_routine.csv` is the routine logged in the simulator by the example full-omni robot with its wheels and battery changed (longitudinal μ 0.75, lateral μ 0.28, rolling resistance 0.14, 0.15 Ω): fitting all three wheel parameters finds them again in about half a minute.

**Analyze** (`vexsim motor-curves`, `drift`, `odometry` and `mcl-stats`, [section 10](#10-analysis-commands-motor-curves-drift-odometry-mcl-logs)) has a tool for each:
- *Motor curves*: a motor's torque, current (with its limit) and output power against speed, under `move_velocity` and `move_voltage`, at as many speeds as *Samples* says (`--points`);
- *Drift in an arc*: a differential robot's arc at fixed side speeds for up to three roller frictions, its true path beside what drive-encoder odometry believes, and where each ends and how far odometry is off, as `vexsim drift` prints them;
- *Odometry*: a scripted drive, gentle or aggressive, with each baseline localizer's path and its position and heading errors over time, and its errors at the end and at worst, as `vexsim odometry` prints them. This tool and the one before it have *Motor rules* (`--rules`): a robot that breaks the budget picked isn't driven, and the tool says which rule in the command's words;
- *MCL logs*: tick the logs to score (the workspace's, and those recorded runs' code wrote to their SD cards; *All*, *None*), set *Wall stacks' face (in)* (`--stack-face`: 60 to 72 in, 68.0 for logs 99–110), and *Score*. It shows what the command prints: the sensors' and the filter's numbers, the readings by confidence, each sensor's delay behind the tracking wheel, and a row per log when there are several; *Download JSON* saves what `--json` writes. The log bar's *Statistics* scores the MCL log on the field at once.

  *Against where the robot really was* scores one simulated log against the truth too (`--truth`): how many of the readings MCL used are more than 3 in off the map from the poses in the log, and from where the robot really was. A recorded run's log needs nothing picked, as the run's telemetry has where its robot was; for a log of the workspace's, pick the telemetry of its run, a file or a recorded run. *Log starts at (s)* is when the log's clock started, on the telemetry's (`--mcl-start-s`). vexsim finds it and says how: it lines up the pose the robot's code had, which the log and the telemetry both have, so it can't tell for a robot that hardly moved, or for a log of another run. Type it there, if you know it. A few milliseconds matter: at speed the robot is half an inch further on 10 ms later.

The first three tools each have *Save picture*, their charts as one PNG under the title `--out` gives them, and *Download CSV*, what `--csv` prints, byte for byte (with LF line ends, on Windows too). After a reload of the page each tool shows its last result again, with a line saying what it was run with.

**Build** (`vexsim build`, `vexsim routines` and `vexsim doctor`): every PROS project in the folder, with *Build* and *Debug build* (`-O0 -g`, for a debugger); the compiler's errors and warnings are links, as in *Problems*. *Parallel compiles* is `--jobs`: how many files compile at once (empty: one per core).
- *Routines*, in a project's row, lists its routines as `vexsim routines` does: each one with links to where `include/custom/auton.hpp` declares it and to the file that defines it, and where its `setPose` starts the robot, as the run bar's start takes it and as LemLib's θ. What the header declares that isn't a routine is listed too, with why. A project with no `include/custom/auton.hpp` says so: it has no routines to pick, and a run runs its `autonomous()` as it is.
- *Export routes…*, in a project's row (and in its menu in the workspace list), writes its routes into it as routines, as `vexsim route export` does, in the dialog of the maker's *Export…* (above). A route with changes not saved in the maker is exported as it was last saved, and the dialog says which.
- *Check the compiler* runs `vexsim doctor` on the g++ in *Compiler* under *Toolchain*, saved or not (`--cxx`; with none there, the one builds use): whether PROS projects build and run here, and which [physics step](#the-physics-step-python-or-compiled) the simulator takes. The app builds the compiled step as it starts, so the first run doesn't wait for it.
- *Toolchain* holds this computer's settings, the same for every folder vexsim opens: *Compiler*, *LemLib source*, *LemLib version*, *Physics step* (automatic, Python, compiled, or check: both, compared at every step, which is several times slower and only for finding where the two differ) and *PROS CLI* (for *Over USB…*). Each is the environment variable shown beside it ([section 1](#1-install)), kept in `preferences.json` in vexsim's own folder (`%LOCALAPPDATA%\vexsim` on Windows, `~/.cache/vexsim` elsewhere; `VEXSIM_USER_DIR` moves it). *Save* checks each one (a program must be there to run, a LemLib source must be a LemLib checkout, a version must read as one) and saves none while one is wrong, saying why; *Revert* goes back to what's saved. Once saved, every build, job and run the app starts uses them (one already going keeps what it had); the commands at a terminal read only the variables. Another `vexsim ui` already open takes them up when it starts again, or when its *Build* page is first opened: the page reads them then, not each time you go back to it (reloading it reads them again). A variable set before vexsim started wins: its box shows its value and *set by* the variable, and can't be changed here. A program or folder saved for it that has gone since doesn't stop the others being saved.

**Guide** is vexsim's own documents, to read without leaving the app: this guide, [the calibration guide](docs/calibration_guide.md), and the rest of `docs/` (programming, PROS projects, conventions, the models and the sensors' presets, this season's rules and field, calibration, benchmarking, FBLib, replaying real logs). The documents are listed on the left, with the sections of the one you're reading; their text, tables, code and pictures are on the right. Links between the documents go from one to the next in the app, each heading has an address (point at it and click its `#`), and Back returns to where you were reading. They're read from the files beside vexsim, so they're the ones for the version you have, and they work offline; a copy of vexsim installed without them (not from a clone) lists them as links to the repository's pages instead.

**vexsim's menu** (⋯, at the end of the top row) has what needed a terminal:
- *Open folder…* opens another folder in place of this one, in this page (it loads again from its start, on the same server with the same key). It offers the folders vexsim was started on (from a terminal, a shortcut, VS Code or its window), and those inside this one that vexsim opens as folders of their own: a PROS project with robots, fields, scenarios or saved runs of its own (FBLib's checkout, say), or a folder with its own `.vexsim`. There's no path to type: a folder it doesn't offer (a plain folder, or a PROS project with nothing of vexsim's) is opened once from outside, `vexsim ui FOLDER`, a shortcut or VS Code, and it's offered from then on. It opens nothing while a run or a job is going, or an editor has changes not saved, and says which (*save it or close it first*). Another tab still on the folder left says so at its next request, with *Load it*, and does nothing to the new one. It isn't in VS Code's panel, which is its folder's: there, *Open in vexsim* on a folder in the Explorer opens it in a panel of its own.
- *Shortcuts to this folder…* is `vexsim shortcut` (and `--remove`): where this computer keeps them and which are made, with *Make the shortcuts* and *Remove them* ([below](#a-window-of-its-own-a-shortcut-a-vs-code-panel)). It isn't offered where the computer has nowhere for them.
- *Install the VS Code extension…* is `vexsim vscode --code`: it installs it in VS Code, VS Code Insiders, Cursor or VSCodium, showing what installing said; or *download vexsim.vsix* (`--no-install`) to install it from the editor's Extensions view. It isn't offered in VS Code's panel, where the extension already is.
- *About this folder…* shows the folder, where its recorded runs and results, the builds and this computer's settings are kept, each with the variable that moves it, and vexsim's version and the Python it runs on; *Toolchain, on the Build page* goes to the settings themselves.
- *Stop vexsim* stops it, its runs and jobs too, as Ctrl+C does, once you say so (its question names the files with changes not saved: they're lost). It isn't offered where vexsim stops when its window or its VS Code panel closes.

Benchmarks, sweeps, fits, checks and builds run as jobs, each in a process of its own (and its own worker processes), so the app stays responsive; *Cancel* stops one (listening over USB stops when the PROS terminal has let go). They go on while you use other pages, and a page you reload picks its job up again. Their results are kept in the folder's `.vexsim/bench/`, `.vexsim/sweeps/`, `.vexsim/calibrations/` and `.vexsim/checks/` (the newest 20 of each, and on *Bench* and *Sweeps* any you *Keep*), listed on the right of each page: click one to see it again. A sweep run with `vexsim sweep`, and a check made with `vexsim calibration check-auton`, are kept there too. Set `VEXSIM_RESULTS_DIR` to keep them somewhere else.

The recordings live in the folder's `.vexsim/runs/`, one folder per run: `run.json` (what was run, how it ended, and which physics step made it), the tape the timeline plays (a frame every 50 ms of simulated time), `telemetry.csv.gz` (every 10 ms), `console.txt`, `motions.json` (the *Motions* tab's table), `reported.json` (the motions its code reported and each period, as `vexsim run --motions` writes them), `robot_log.csv` when *Log the robot's sensors* was on, `cpu.json` when its code's time was measured or charged, and `sd/`, the run's own SD card (`/usd/`), fresh for each run, unless the run names an *SD card folder* or its environment variables set `VEXSIM_SD_DIR`. Set `VEXSIM_RUNS_DIR` to keep them somewhere else. The app still names a run's files `.vexsim/runs/<id>/...`, and plays, follows and fits a log by that name; a command that follows one works in a terminal where `VEXSIM_RUNS_DIR` is set the same.

**Safety:** the app can build and run code, so it is reachable only from your own computer. The server listens on 127.0.0.1 (port 8642, or a free port if that one is taken, or `--port`), and the link it prints carries a key (`?token=...`) that the browser then keeps as a cookie; the page also sends it with each request, which is how it works inside VS Code, where it gets no cookie. A request that carries another page's `Origin` is refused, key or not (every POST, and every WebSocket, carries one), a page served on another port of this computer included (the browser counts that as the same site, and sends the cookie with its requests). A plain GET such a page makes carries no Origin and is answered, but that page can't read the answer. Keep the terminal open while you use the app; Ctrl+C there, or *Stop vexsim* in its menu, stops it. (A window of its own, or a VS Code panel, stops vexsim when you close it.) The browser only reaches files inside the folder open, and opens only the folders vexsim was started on from outside it (a terminal, a shortcut, VS Code) and the folders inside them that vexsim opens as their own: it has no way to name another.

Every command has its way in the app but `vexsim ui`, which starts it: those above, `mcl-stats` on *Analyze*, `bench compare` on *Bench*, `logger add` on *Calibrate*'s *Autonomous check*, and `shortcut` and `vscode` in the menu. So has every option they take, and every key of a robot, a field, a scenario, a route, a saved run and a sweep, but for these, which [PLAN.md, section 23](PLAN.md#23-everything-in-the-app-phase-27) decided don't belong there (`tests/test_app_covers.py` holds the app to this list):
- **For a terminal or a script:** `--help`; exit statuses and `bench compare`'s `--fail-on-regression`; `--headless` (the app is the viewer); `validate-config`'s `--quiet`, which leaves out the summary (in the editor that's folded away under the problems), and `--strict` (the editor shows warnings as warnings). vexsim's version (`--version`) is in the top row and in *About this folder…*.
- **Where the app keeps things:** `sweep --root` (the folder that's open is the root), and `--out` for a benchmark, a sweep, a quick fit, a plan, an autonomous check and the hardware tests. Their results stay with the app's others, each file they wrote a download (*Keep* saves a benchmark or a sweep from the cleanup). A plan goes in its program's `plan/` folder, what the hardware tests found in the session's `report/`, and *Apply* stands in for their `robot.yaml` and `field.yaml`. *In the folder*, on *Bench*, lists the benchmarks run at a terminal.
- **What a browser shouldn't name:** `calibration collect --command` (*Over USB…* runs the PROS CLI the *Toolchain* names, never a command the browser gives).
- **Keys with one value:** a config's or a route's `version`, and a robot's `body.battery`, which every V5 robot has the same of. A route's `library` is only written for one from before December 2026, to convert.
- **Set before vexsim starts:** where it keeps its runs, results, builds and settings (`VEXSIM_RUNS_DIR`, `VEXSIM_RESULTS_DIR`, `VEXSIM_CACHE_DIR`, `VEXSIM_USER_DIR`) and the browser `--window` opens (`VEXSIM_BROWSER`). *About this folder…* shows the folders, and `VEXSIM_USER_DIR` couldn't be a setting in the app, as it moves the settings. The variables vexsim sets for its own runners and tests are its own.
- **The maintainers' scripts:** `fetch_fblib.py`, and those that make the calibration guide's pictures.

The commands and the pygame viewer work as before.

Some of the app's boxes take less than the command they stand for, to keep a job to a size a page waits for: *Motor curves*' supply 6 to 14 V and 5 to 401 samples; *Drift in an arc*'s seconds up to 10 and roller frictions up to 2; *MCL logs*' wall stacks' face 60 to 72 in; a benchmark's trials of each combination up to 10,000 and an autonomous check's seeds up to 10; a sweep that replays logs runs each to its end, where `--max-seconds` can cut one short; *Compare* takes a benchmark's folder, with its `bench.json`, not a lone `trials.csv`; a calibration plan's room to spare up to 24 in; the hardware tests' room from -20 to 60 °C; a quick fit's iterations up to 100; and workers (and parallel compiles) up to 64. The commands take any value. [PLAN.md, section 13](PLAN.md#13-browser-ui-phase-11) has the app's design.

### A window of its own, a shortcut, a VS Code panel
- **`vexsim ui --window`** opens the app in a window of its own, with no tabs or address bar: the app mode of Microsoft Edge (which every Windows has), Google Chrome, Chromium or Brave, on a browser profile of its own (in `%LOCALAPPDATA%\vexsim\window` on Windows, `~/.cache/vexsim/window` elsewhere), so it's apart from your browsing and keeps its size. **Closing the window stops vexsim**, 10 seconds later (a reload isn't a close). `VEXSIM_BROWSER` names the browser to use. With none of those browsers, the app opens in your default browser and stops when you close its tab.
- **`vexsim shortcut [FOLDER]`** makes shortcuts that open the folder in that window: on Windows, in the Start menu and on the desktop (they run without a console window; what vexsim would print goes to `%LOCALAPPDATA%\vexsim\ui.log`); on Linux, in the applications menu; on macOS, an app in `~/Applications`, which carries the `PATH`, the variables of [section 1](#1-install) and `VEXSIM_BROWSER`, `VEXSIM_RUNS_DIR` and `VEXSIM_RESULTS_DIR`, as they're set where it's made, since an app started from the Dock or Finder gets nothing from the shell's profile (the *Toolchain*'s saved settings aren't carried: the app reads them itself). They use the Python you ran the command with, so they work for as long as it has vexsim installed. `--remove` removes them. On Windows and macOS a shortcut is named for its folder (*vexsim (team)*); while another folder of that name has one, for where it is too (*vexsim (team in 2027)*). In the app, *Shortcuts to this folder…*, in vexsim's menu, makes and removes the folder's own.
- **`vexsim vscode`** installs vexsim's VS Code extension (it comes with the package; nothing is downloaded). Then **vexsim: Open the app** in the Command Palette (Ctrl+Shift+P), or **Open in vexsim** on a folder in the Explorer, opens the app in a panel beside your code. There, a build error's or a traceback's `file:line` opens in the editor at that line; *Save picture*, *Video* and the other files the app saves (the CSV files, a run's *Files*, its console's *Save*, the *JSON* files) go through VS Code's save dialog; *Open the report* opens your browser; and the app's colors follow VS Code's theme. A run goes on while the panel is hidden behind another tab. Closing the panel stops vexsim; so does **vexsim: Stop the app**. While the panel has the keyboard, keys go to the app (they drive the robot): click in the editor to give VS Code its shortcuts back. In the app, *Install the VS Code extension…*, in vexsim's menu, installs it too.
  - It runs vexsim with the Python `vexsim vscode` ran with; the **vexsim.python** setting changes that. If vexsim doesn't start, the *vexsim* output channel says why.
  - VS Code turns the extension off in a folder you haven't trusted (*Restricted Mode*), as it runs code.
  - `--code` installs it in another editor of VS Code's kind (`code-insiders`, `cursor`, `codium`). `--no-install --out FILE` only writes the `.vsix`, to install from VS Code's Extensions view (its `...` menu, *Install from VSIX...*).

---

## 8. Writing robot programs in Python
A program is a Python file with up to three **generator functions**. Each receives the `bot`, as PROS hands you the robot:

```python
from vexsim.api import delay


def initialize(bot):  # optional; this is what the default does
    imu = bot.Imu(10)
    while imu.is_calibrating():  # keep still until the IMU has calibrated
        yield delay(10)


def autonomous(bot):
    chassis = bot.chassis
    yield from chassis.move_to_point(24, 0)  # LemLib-style motions
    yield from chassis.turn_to_heading(90)
    bot.print("done at", chassis.pose)


def opcontrol(bot):  # optional; the default is arcade drive (plus strafing, if the robot can)
    while True:
        bot.chassis.arcade(
            bot.controller.get_analog("LEFT_Y"), bot.controller.get_analog("RIGHT_X")
        )
        yield delay(10)  # like pros::delay(10)
```
- `yield delay(ms)` waits like `pros::delay(ms)`; a bare `yield` waits 10 ms. Code between yields takes no simulated time.
- The IMU calibrates for about 2 s when the simulation starts. The default `initialize` waits for it; if you write your own, wait too, or the robot drives with no heading.
- A plain (non-generator) function runs once and returns.
- `bot.millis()`, `bot.battery_voltage_mv()`, `bot.print(...)` (to the console panel and the terminal) and `bot.pose` (the estimated pose) are always available.
- `bot.setting("TURN_KP", 2.0, group="Drive")` is a value the program takes from its run's environment (`vexsim run --env TURN_KP=3`, a sweep's `vary`): the variable's, as the default's kind (a number, `True` or `False`, or text, with `choices=[...]` one of a few), or the default where the run doesn't say. It also tells vexsim that the program reads it, so the app's run bar offers it in its *Settings* form ([section 7](#7-the-browser-app-vexsim-ui)). Call it in `initialize()`.
- `bot.sensor_use({13: "used", 7: "obstacle"})` says which distance sensors the program's localizer used on its last update, by port: `"used"`, or in one word why not. As for C++'s [`vexsim::sensor_use`](#vexsim-extras-for-c-vexsimsimhpp), the app draws the beams of those it left out faint, and its readings say why; `bot.sensor_use({})` says none (the localizer stopped).

### Drawing on the field: `bot.draw`
A program can draw on the field in the browser app ([section 7](#7-the-browser-app-vexsim-ui)), to show what it's thinking. Shapes go into named layers, each shown or hidden on its own; a layer keeps what was drawn into it until it's cleared, so clear it and draw it again whenever it changes:
```python
bot.draw.clear("plan")
for x, y in waypoints:
    bot.draw.point("plan", x, y, size=5)  # a dot, 5 pixels across at any zoom
bot.draw.line("plan", 0, 0, 24, 24, color="orange")
bot.draw.circle("plan", 24, 24, 3)  # inches
bot.draw.ellipse("plan", 24, 24, 4, 2, 30)  # half-widths along x and y, then turned 30 degrees
bot.draw.pose("plan", 24, 24, 90, color="blue")  # a dot with a heading tick
bot.draw.text("plan", 26, 26, "target")
```
Inches and degrees counter-clockwise from +x, as `bot.pose` has them. Colors are the field's palette, by name: `violet` (the default), `blue`, `orange`, `aqua`, `yellow`, `magenta`, `green`, `red`, `ink` and `muted`, so drawings show in light and dark themes alike; text is drawn in ink, with a dot of its color. A layer holds up to 2000 shapes, and a program up to 32 layers.

Where nobody watches (a sweep's trials, a benchmark, `vexsim run --headless`), nothing is kept, and drawing costs the run nothing; `bot.draw.shown` says which, for a program that would rather not work out what to draw.

### Devices (PROS 4 style)
The constructors live on `bot`. Names and units follow PROS 4, so a Python prototype maps line for line onto C++. A negative port reverses the device.
```python
left = bot.MotorGroup([1, 2, 3])
right = bot.MotorGroup([-4, -5, -6])
left.move_voltage(6000)  # mV
right.move_velocity(300)  # rpm
lift = bot.Motor(7)
lift.move_absolute(720, 100)  # degrees, rpm
lift.set_brake_mode("hold")  # coast | brake | hold
imu = bot.Imu(10)
imu.get_rotation()  # degrees, CLOCKWISE positive (VEX convention)
bot.Rotation(11).get_position()  # centidegrees
bot.Distance(13).get()  # mm, 9999 if nothing is in range
gps = bot.Gps(15, 0.0, 0.15)  # like pros::Gps(port, x_offset, y_offset), meters
gps.get_position()  # (x, y) meters from the field center
bot.controller.get_analog("LEFT_Y")  # -127..127
bot.controller.get_digital_new_press("R1")
```
| Class | Methods |
|---|---|
| `Motor` | `move` (-127..127), `move_voltage`, `move_velocity`, `move_absolute`, `move_relative`, `brake`, `set_brake_mode`, `set_current_limit`, `tare_position`, `set_zero_position`, `get_position`, `get_actual_velocity`, `get_current_draw`, `get_voltage`, `get_temperature`, `get_torque`, `get_power`, `is_over_temp` |
| `MotorGroup` | every `Motor` command, applied to all its motors; getters read the first motor; `get_position_all` |
| `Imu` | `reset` (starts a ~2 s calibration), `is_calibrating`, `get_rotation`, `get_heading`, `get_gyro_rate_z`, `set_rotation`, `set_heading`, `tare_rotation` |
| `Rotation` | `get_position`, `get_angle`, `get_velocity`, `reset_position`, `set_reversed` |
| `Distance` | `get`, `get_confidence`, `get_object_size`, `get_object_velocity` (9999, 0, −1 and 0 with nothing in range) |
| `Gps` | `initialize_full`, `set_offset`, `get_offset`, `set_position`, `set_data_rate`, `get_position`, `get_position_x`, `get_position_y`, `get_heading`, `get_heading_raw`, `get_yaw`, `get_pitch`, `get_roll`, `get_position_and_orientation`, `get_error`, `get_gyro_rate` |
| `Controller` | `get_analog`, `get_digital`, `get_digital_new_press` |

Readings come from the simulated sensors, so they lag, quantize and carry noise. Before a device's first sample, a reading returns `PROS_ERR_F` (infinity), as PROS does. `set_zero_position(p)` makes the motor's current position read `p`; the zero belongs to the motor on that port, so every object using the port sees it. The GPS follows PROS: meters, a heading clockwise from +y, and `set_offset(x, y)` with +y along the camera's direction.

### Driving any drivetrain: `bot.drive`
`bot.drive.move(forward, strafe, turn)` takes stick-style inputs (-127..127, as from `LEFT_Y`, `LEFT_X` and `RIGHT_X`): positive strafe is to the right and positive turn clockwise. Each input at 127 is the top speed in that direction alone; a combination that asks a gear group for more than its rated speed slows every group together, so the robot keeps the commanded direction. It uses voltage control, and a drivetrain that can't strafe ignores `strafe` (`bot.drive.holonomic` says whether it can). It works on every drivetrain, because the group speeds come from the robot's kinematics.

### Chassis motions: `bot.chassis`
The chassis drives the `left` and `right` gear groups, so it exists on differential drives and H-drives (X-drive and mecanum robots use `bot.drive`). It localizes with the best baseline the robot's sensors allow. Poses are inches and degrees counter-clockwise; `chassis.set_pose(x, y, heading)` re-zeros odometry, and `chassis.pose` reads it.

Each motion runs as `yield from chassis.<motion>(...)`. Each built-in stops the drive and records `SETTLED`, `TIMEOUT` or `CANCELLED`. Settling requires low travel and turn rates over 30 ms, by default below 2 in/s and 10°/s. Position moves normally hold within 0.5 in for 60 ms or within 1.5 in for 200 ms. Turns check their angle, and so do `move_to_pose`, `drive` and `follow`, which end facing the way they should, within 3°: if the robot comes in more than 0.75 in to the side, it turns to its target, drives there and turns back. `move_to_point` doesn't turn back ([how a motion ends](docs/programming.md#how-a-motion-ends)). At its target, a robot that comes no nearer for 0.75 s without settling gives up with `TIMEOUT`, and so does one that's stuck for 1.5 s on its way, at a wall or against another robot. Use `stop_speed_in_s`, `stop_yaw_deg_s` and `settle_timeout_s` (default 0.75) to change the stop test and those times. `timeout_ms` caps the whole motion.

| Motion | What it does | Key options |
|---|---|---|
| `turn_to_heading(h)` | PID turn in place, with a small static-friction term | `max_volts`, `static_volts`, `pid`, `exit` |
| `turn_to_point(x, y)` | turn to face a point | as above |
| `move_to_point(x, y)` | LemLib `moveToPoint`: turning has priority over forward output; near the target it turns only as far as it must, and may back up to settle | `forwards`, `max_volts`, `slew_volts_per_s`, `lateral`, `angular` |
| `move_to_pose(x, y, h)` | boomerang (LemLib `moveToPose`): chase a carrot point `lead` × distance behind the target, then square up, and put a miss to the side right | `lead` (0.6), `max_volts` (9 V), `settle_radius_in` |
| `drive(d)` | a straight line on a trapezoid or S-curve (jerk-limited) profile, with heading hold: it ends facing the way it started | `profile`, `max_speed_fraction`, `max_accel_in_s2`, `max_jerk_in_s3` |
| `follow(waypoints, method="pure_pursuit")` | pure pursuit along a Catmull-Rom spline through the waypoints, to end facing the way it does | `lookahead_in`, `max_speed_fraction` |
| `follow(waypoints, method="ramsete")` | the textbook RAMSETE on a speed-, acceleration- and curvature-limited trajectory, commanding wheel speeds (not vexsim's own motions for robot code, which follow a feedforward model of the drive: [benchmarked apart](docs/benchmarking.md)), to end facing the way its path does | `b_bar` (2), `zeta` (0.7), deprecated `b` (1/m²), `max_speed_fraction`, `max_accel_in_s2`, `max_lateral_accel_in_s2`, `lead_s` |

There are also `chassis.tank(l, r)` and `chassis.arcade(throttle, turn)` (-127..127, positive turn = clockwise, like LemLib), `chassis.apply(DriveCommand(...))` for raw volts or wheel speeds, and `chassis.stop()`.

**Your own controller:** any object with `step(pose, frame, dt) -> DriveCommand` and `done()` runs with `yield from chassis.run(my_controller, timeout_ms)`. `frame` holds every sensor reading (see [Sensors](#sensors-1)).

**Each motion is reported to the run,** as robot code's are: `vexsim run --headless` and the app's *Motions* tab list it with its target as you wrote it, how it ended (custom controllers use `done`, `timeout` or `cancelled`), how far the robot really was from the target, and how far the chassis thought it was ([section 6](#6-running-a-simulation-vexsim-run)). A `drive` aims for the point that far along the heading it started on, facing the same way, and a `follow` for its last waypoint, facing the way the path ends; `chassis.run` with your own controller is listed under the `name=` you give it (its class's, if none) and against the `target=` you give it (a `vexsim.runtime.motions.Target`; none, and its end isn't measured). A program that drives the motors itself reports its own motion:
```python
number = bot.motion_started("my turn", heading=90, tolerance_deg=2)  # or x=, y= for a point
...
bot.motion_ended(number, "done")  # or (number, "timeout", "gave up")
```

**Why the defaults are what they are** (measured on the full-omni example; `tests/test_control.py`): turning gets priority over forward speed, because a full-omni robot driving hard while turning slides out of the curve. Boomerang defaults to 9 V, because at 12 V it slides wide on the way in, up to 4.4 in to the side. RAMSETE trajectories are planned at 40 in/s² of sideways acceleration (about half the rollers' grip), since RAMSETE assumes wheels never slide. Turns add 1.5 V of static-friction feedforward, without which a P-only turn stalls about 7° short; `move_to_point` steers with it too, or it arrives about 0.6 in to the side.

---

## 9. Running PROS 4 and LemLib C++ code
```
vexsim build path/to/project                                     # compile only (incremental)
vexsim run ROBOT.yaml --program path/to/project                  # build if needed, then the viewer
vexsim run ROBOT.yaml --program path/to/project --mode driver    # drive it: keyboard or gamepad
vexsim run ROBOT.yaml --program path/to/project --headless --record run.csv --screenshot end.png
```
`vexsim build` options: `--debug` (compile with `-O0 -g`, for a debugger), `--jobs N` (parallel compiles), `--cxx PATH`.

![The example PROS project driving a square](docs/img/cpp_square.png)

### How your project is built
- **It isn't modified.** Build output goes to the cache folder ([Install](#1-install)). Only sources whose code, included headers or flags changed are recompiled.
- **The PROS SDK in your project is skipped.** `include/api.h`, `include/pros/`, `include/liblvgl/`, `include/display/`, `firmware/` and every header a template lists as its own in `project.pros` are replaced by vexsim's PROS 4 shim. Your own headers and sources are used as they are. Includes resolve as with PROS's makefile: a source in `src/<folder>/` finds `include/<folder>/` headers by bare name.
- **The robot config must match your ports.** A call to a device the config doesn't have on that port fails with `errno = ENODEV`, as on a robot with a missing device, and the console says so:
  ```
  vexsim: port 7: the code uses a motor here, but the robot config has nothing on this port (calls fail with errno ENODEV)
  ```
- `VEXSIM` is defined (`-DVEXSIM=1`), so `#ifdef VEXSIM` marks simulator-only code.

### Picking an autonomous routine
```
vexsim routines path/to/project                                       # list them, and where each starts
vexsim run ROBOT.yaml --program path/to/project --routine right30    # run one
```
A project's **routines** are the functions its `include/custom/auton.hpp` declares that take no arguments and return nothing (`void left40();`, in any namespace), as team 1239E's are. On the robot, a selector on the brain's screen usually picks one; in vexsim you do: with `--routine NAME`, the **Routine** list in the app's run bar, or `routine:` in a saved run.

The project's `autonomous()` runs as written, setup and all, and when it calls one of the routines, the one you picked runs instead (once). The console says so:
```
vexsim: autonomous() called left40(); running right30() instead
```
Nothing in your project changes. In vexsim's build (in its cache), the files that define the routines are compiled with each routine under another name, so calls among them stay as written, and a generated file takes the routines' own names: that file is the switch. Without a pick, the project runs exactly as before.
- Without `--start`, the robot starts where the routine's `setPose(x, y, θ)` puts it, when that call's arguments are numbers; `vexsim routines` shows where, and so does *Routines* on the app's *Build* page.
- `autonomous()` must call the routine from another file, as a selector's table does. A call from inside the file that defines the routine doesn't go through the switch, and the run says the routine you picked didn't run.
- Every function in the header that takes no arguments counts as a routine; one that takes arguments or returns a value is listed as not a routine, with why.

**FBLib's routines.** A project that holds FBLib ([docs/fblib.md](docs/fblib.md)) has the routines it registers with FBLib's selector: by a `selector.registerAuton("Left 5 pin AWP", left5pinAWP)` call anywhere in `src/`, or by `FBLIB_AUTON("Left 2 pin", left2Pin);` beside the function in its own file. That holds where it has `include/custom/auton.hpp` too, as the team's six-bar program on FBLib does, so long as its FBLib can run a routine by its name. One from before it could (FBLib's `main` before 12/9, when its simulator support was merged into it) has its header's routines, which run as a LemLib project's do, and `vexsim routines` says what its FBLib needs. `vexsim routines` lists each under the name it's registered under, with its C++ name and the file that defines it, then the other `void name()` functions of that file (its *auton file*), which aren't registered. `--routine` takes either name. A routine picked this way runs by its own name, in the selected routine's place, where FBLib's `AutonSelector::runSelected()` runs one, so it needn't be registered; one that's `static` or in an anonymous namespace can't be, as only its own file can call it.
```
vexsim route check path/to/project "Left 5 pin AWP"     # each top-level statement of it, as a step
vexsim route run path/to/project "Left 5 pin AWP"       # run it headless: where each step ended, and FBLib's plan
vexsim route convert path/to/project/routes/left.yaml   # write an FBLib route into the auton file as a routine
```
Each top-level statement of an FBLib routine is a step: one of FBLib's motions (`chassis.moveToPoint(35, 14, 2000, {.forwards = false})`), a pause (`pros::delay`, FBLib's `wait`, which a selector's preview skips, or a function whose `// vexsim: pause(ms)` comment says it's one), `waitUntilDist`, `waitUntilTurned` or `waitUntilSettled`, a call of a function the file declares or includes, or code kept as it's written (an `if`, a loop, a block). `vexsim route run PROJECT ROUTINE` runs it as `vexsim route run` runs a route, and prints the same table: vexsim compiles a copy of its file with a call before and after each step, on that step's own lines, so a compiler error is on its line of your file. The robot, field and start are `--robot`, `--field` and `--start`, else those of the project's run configuration that runs the routine (`.vexsim/launch.yaml`), and the start its `setPose` gives. `vexsim route convert` writes an FBLib route (`library: fblib`) into the auton file as a routine registered under the route's name, each step FBLib's own call, and leaves the route's file for you to delete.

### Autonomous routes
```
vexsim route check path/to/project/routes/left_start.yaml --functions   # check it; list the functions it can call
vexsim route run path/to/project/routes/left_start.yaml                 # run it headless: where each step ended
vexsim run --route path/to/project/routes/left_start.yaml               # watch it in the viewer
vexsim route export path/to/project [--dry-run] [--diff]                # write the routes into it as routines
vexsim route export path/to/project --update-library                    # and bring its old copy of vexsim's motions up to date
```
A **route** is an autonomous routine written as data: a YAML file in a PROS project's `routes/` folder that names the robot and field it's simulated with, where it starts and its steps. vexsim runs it in the project's own `autonomous()`, without changing the project, and says where every step ended. Numbers are in LemLib's convention, as the robot's code has them: inches, and θ in degrees clockwise from +y. This one is an illustration, since none of this repository's examples has a route: the start of a team's routine, as a route of a LemLib project in `examples/pros_projects/` whose team's functions are in `include/custom/util_funcs.hpp` (the tests make such a project, with this route, in `tests/teamproject.py`):
```yaml
version: 1
name: Left start
robot: ../../../robots/lemlib_example.yaml   # relative to this file
field: ../../../fields/v5rc_override.yaml
start: [60, 0, 90]                           # chassis.setPose(60, 0, 90)
functions: [include/custom/util_funcs.hpp]
steps:
  - {call: moveForward, args: {inches: -10, timeout: 800, minSpeed: 1}}
  - {turn_to_heading: 270, timeout: 800, max_speed: 100}
  - {move_to_point: [14, 0], timeout: 1000, max_speed: 60}
  - {call: startFrontIntake}
  - {wait: 100}
  - {move_to_point: [36, 0], timeout: 1000, forwards: false, min_speed: 60, early_exit: 3, async: false}
```

| Step | Makes the call |
|---|---|
| `{move_to_point: [x, y], timeout: ms}` | `chassis.moveToPoint(x, y, ms, {...}, async)` |
| `{move_to_pose: [x, y, theta], timeout: ms}` | `chassis.moveToPose(...)` |
| `{turn_to_heading: theta, timeout: ms}`, `{turn_to_point: [x, y], timeout: ms}` | `chassis.turnToHeading(...)`, `chassis.turnToPoint(...)` |
| `{swing_to_heading: theta, locked_side: left, timeout: ms}`, `{swing_to_point: [x, y], locked_side: right, timeout: ms}` | `chassis.swingToHeading(theta, lemlib::DriveSide::LEFT, ...)`, `chassis.swingToPoint(...)` |
| `{wait: ms}` | `pros::delay(ms)` |
| `{wait_until: distance}` | `chassis.waitUntil(distance)`: inches (degrees for a turn) along the motion before it |
| `wait_until_done` | `chassis.waitUntilDone()` |
| `{call: name, args: {param: value}}` | one of the team's functions |

A motion's options are LemLib's (each left out keeps LemLib's default): `forwards`, `max_speed`, `min_speed` (0 to 127; whole numbers for turns, as LemLib takes them), `early_exit`, `lead` and `horizontal_drift` (`move_to_pose`), `direction` (`cw`, `ccw` or `auto`) and `async` (`true`, LemLib's default: the motion starts and the route goes on; LemLib queues a motion called while another runs, so it starts when that one ends).

**FBLib.** A route's steps are LemLib's. In a project that holds [FBLib](https://github.com/jiazegao/FBLib) the routines are its C++, in its auton file ([above](#picking-an-autonomous-routine)): the maker opens, edits and runs them in place, and there's nothing to export. A route that says `library: fblib` is from before that. Reading, running or exporting it says so, and `vexsim route convert ROUTE` writes it into the auton file as a routine, leaving its file for you to delete (`--dry-run --diff` shows the change and writes nothing). In the app, *Convert…* in the maker does the same. [docs/fblib.md](docs/fblib.md#routines-drawn-on-the-field) has what differs for FBLib.

**The team's own functions.** `functions:` lists headers, relative to the project. Every function they declare that returns `void` and takes numbers, `bool`s or values of an enum (the project's own, or LemLib's `DriveSide` and `AngularDirection`) can be a step, its arguments given by parameter name (an enum's by its value's name: `{call: setLift, args: {target: SECOND_STACK}}`). An argument left out takes its default; when a later one is given, a default that isn't a plain value (a number, `true`, an enum's value) must be given too. `vexsim route check --functions` lists them all, and why each other one can't be a step (it's overloaded, or takes a pointer, a reference, a class...); the maker lists those under *The team's functions*, as *Can't be steps*.

**How it runs.** vexsim's build of the project (in its cache, beside its other builds) adds a runner: the route's headers, a table of their functions, and the project's chassis, found by its declaration (`lemlib::Chassis chassis(...);` in a header or a source file). The runner reads the steps when the run starts, so a changed step reruns at once, without a rebuild; only changing the headers rebuilds. In a project with routines ([above](#picking-an-autonomous-routine)) it runs in place of the first routine `autonomous()` calls, after the project's own setup, and the console says `vexsim: autonomous() called left40(); running the route instead`; in a project without, or where `autonomous()` has no way to call one yet (as just after a first export, or with only a button in `opcontrol()` for it), it runs in place of `autonomous()`. A call in the file that defines the routine doesn't count: the route can't take its place there. A function a header declares but no file defines is left out of the table, and a route that calls it can't run.

**Where each step ended.** A step ends when its call has returned and every LemLib motion it started has ended, so an async motion's step ends where the robot was when that motion finished, although the route went on. `vexsim route run` prints, for each step, when it ended (seconds into the autonomous period), how long it took, where the robot really was and where LemLib's odometry put it, and, after the step, whether a motion used up its timeout or fell short in another way, in its own word (a motion that ended as it was asked to has none):
```
Left start: 6 step(s), done 2.64 s into the 15 s autonomous period
  step  ends at  took (s)  robot (x, y, θ)       LemLib (x, y, θ)      what
     1    0.430     0.430  49.8, 0.0, 90.0       49.9, 0.0, 90.0       moveForward(inches=-10, timeout=800, minSpeed=1)
     2    1.230     1.220  47.7, 0.2, 277.6      47.8, 0.2, 277.2      turn_to_heading 270 max_speed 100 (used up its timeout)
     ...
```
`--json` prints the same as JSON. In the app, the maker's *The simulated run, step by step* is this table, with when each step started too, for the *Seed* and *Noise* it's given, and its *Copy JSON* and *Save JSON…* give what `--json` prints, byte for byte ([section 7](#7-the-browser-app-vexsim-ui)). Before it runs, a route is checked, and `vexsim route check` says what's wrong, where: a step a header doesn't declare (with the name it's likely to be), an argument of the wrong type or a missing one, an option out of range, a target off the field, a start on top of a field element, a `wait_until` after a motion that isn't async; and of vexsim's own motions (below), a voltage that can't move the robot, a timeout that doesn't cover the settling, and points of a path so close that they're planned as one.

In the browser app, a project's routes are listed under *Autonomous routes* in the workspace list, and in the run bar's **Routine** list: picking one sets its robot, field and start. *Edit*, in a route's menu, opens it in the **autonomous maker** ([section 7](#7-the-browser-app-vexsim-ui)), which draws where each step ends as you change it.

**How a function moves the robot.** The maker plans LemLib's motions from their targets. For the team's functions it needs a comment, just above the declaration, that says what the function does with its arguments:
```cpp
// vexsim: drive(inches)
void moveForward(float inches, int timeout, float maxSpeed=127, float minSpeed=1, bool async=true);
```
The comment is one of `drive(inches)` (straight along the heading; back if negative), `turn_by(degrees)` (in place, clockwise), `turn_to_heading(theta)` and `turn_to_point(x, y)` (in place, to a heading or to face a point), `arc(radius, degrees)` (along an arc, turning clockwise through the angle), `point(x, y)` (as `move_to_point`), `pose(x, y, theta)` (as `move_to_pose`) or `none` (it doesn't move the robot), each argument one of the function's number parameters, by name, or a number (`arc(18, degrees)`). A function without one is carried on unmoved in the plan, dashed, until a run says where it ended; one whose comment doesn't read says why in its step's form. Mirroring a route follows the comments too. On the robot it's just a comment. 1239E's six-bar program has this one on its `moveForward` (`include/custom/util_funcs.hpp`).

**Export: the routes, for the robot.** `vexsim route export PROJECT` (or in the app, *Export…* in the maker, or *Export routes…* in a project's menu and its row on the *Build* page) writes each of a LemLib project's routes as a C++ routine (an FBLib project's routines are its C++ already: it has nothing to export), named after the route (*Left start* is `left_start()`), into `src/vexsim_autons.cpp`, and declares them in `include/custom/auton.hpp` between two comments, `// vexsim routes: begin` and `// vexsim routes: end` (added at its end the first time; a new `auton.hpp` if there's none). Each step is the call the route runner made, so the routine drives as the route did: it starts with the route's `chassis.setPose(...)`, and a motion's options are LemLib's, as designated initializers in the order LemLib declares them:
```cpp
// Left start (routes/left_start.yaml)
void left_start() {
    chassis.setPose(60, 0, 90);
    moveForward(-10, 800, 127, 1);
    chassis.turnToHeading(270, 800, {.maxSpeed = 100});
    chassis.moveToPoint(14, 0, 1000, {.maxSpeed = 60});
    startFrontIntake();
    pros::delay(100);
    chassis.moveToPoint(36, 0, 1000, {.forwards = false, .minSpeed = 60, .earlyExitRange = 3}, false);
}
```
vexsim rewrites `src/vexsim_autons.cpp` whole on every export, so change the routes, not the file; everything else in `auton.hpp` stays as it is. Only files that change are written, so exporting the same routes again changes nothing; `--dry-run` says what would change, and `--diff` shows it. A route with errors, or whose routine's name the project already has, is left out, with why; so is one that needs something the project's own copy of vexsim's motion library doesn't have (below). The routines are then in vexsim's routine list, like the team's own (run one, and it runs in place of the routine `autonomous()` calls, [above](#picking-an-autonomous-routine)); for the robot to run one, call it from `autonomous()` or the team's selector.

**vexsim's own motions: arcs and smooth paths.** Beside LemLib's motions, a route can use two of vexsim's, which plan the whole motion ahead, on a speed profile, and then follow the plan:
```yaml
  - {move_arc: [18, 90], timeout: 3200}                          # 90° clockwise on an 18 in radius
  - {ramsete: [[24, 24], [48, 0]], timeout: 5000, end_heading: 90, max_velocity: 40, async: false}
```
| Step | Makes the call |
|---|---|
| `{move_arc: [radius, degrees], timeout: ms}` | `motions.moveArc(radius, degrees, ms, {...}, async)`: an arc of `radius` inches, turning the robot `degrees` (clockwise positive, as LemLib's θ; negative turns the other way) |
| `{ramsete: [[x, y], ...], timeout: ms}` | `motions.ramsete({{x, y}, ...}, ms, {...}, async)`: a smooth path from where the robot is through the points: it sets off the way the robot faces and bends through each point (a Catmull-Rom curve), ending facing the way its last stretch goes, or `end_heading` |

| Option | What it does | Left out |
|---|---|---|
| `forwards` | `false` drives backwards; a path then sets off the way the robot faces away from | `true` |
| `end_heading` (`ramsete`) | the way it ends facing (degrees, as LemLib's θ) | the way its last stretch goes |
| `max_velocity`, `max_accel`, `max_lateral_accel` | the limits it's planned within: speed (in/s), speeding up and slowing down, and how hard it bends at speed (in/s²; speed² × curvature) | the drive's |
| `max_volts` | the voltage it's planned within | 10.5 |
| `start_velocity`, `end_velocity` | the speeds it sets off and ends at (in/s) | the robot's own; a stop |
| `c2` (`ramsete`) | no jump in how hard the path bends where its curves join | `false` |
| `ltv` | `false` has RAMSETE keep it on its plan (below) | `true` |
| `b_bar`, `zeta` | RAMSETE's gains. Giving either has RAMSETE track it too | 2 and 0.7 |
| `time_scaling` | the plan slows once the robot is 2 in behind it, and waits at 6 in or while it's stalled | `true` |
| `settle` | it ends at rest on its target (below); `false` ends it when its plan does | `true` |
| `async` | the call returns at once, and the motion runs meanwhile | `true` |

They queue with LemLib's motions, and `wait_until`, `wait_until_done` (`waitUntil()`, `waitUntilDone()`) and `cancelMotion()` work on them as on LemLib's.

**The plan** keeps each side's wheels under the drive's top speed and within its acceleration, slows for bends so it doesn't turn harder than the wheels hold, and asks no more volts than there are: `max_volts` in all, and 5 V of them over the motors' back EMF, which are what drives their current. (A drive that takes about that much to turn, on traction wheels say, gets a volt more than it takes.) Where two pieces of a path join, its bend jumps, which no wheels can follow, so the plan has it change over 2 in there. (It takes a hairpin narrower than that for one as wide.)

**Keeping to it.** Each side gets the voltage a model of the drive says, plus a correction from its motors' measured speeds. LemLib's odometry says how far off its plan the robot is, and a regulator worked out for each plan (LTV) steers it back, or RAMSETE. (RAMSETE's steering gain is `b_bar` divided by the square of the track width in metres, as the Python controller's is; `motions.b` in C++ and `b` in Python, in 1/m², are deprecated.)

**Sliding.** On omni wheels a robot slides outwards in a bend, until the wheels at its front hold: it turns about a point some inches ahead of its middle, further ahead still while it brakes. The motions measure how far ahead from the odometry as they drive, in hard bends, and keep it for the motions after. Until its first hard bend, a program's motions take the robot for one that doesn't slide. LTV gets ready for the slide its plan will bring, so the robot ends on its line instead of beside it. It also slows a robot that's thrown sideways faster than its bend explains, until its wheels hold again. RAMSETE faces the way the path goes a moment later, up to 0.12 s. Odometry that can't see a slide (no tracking wheel across the robot) measures none.

**Settling.** With `settle` on, a motion ends at rest, on its target and facing the way its plan ends (within 3°). If the robot is more than 0.75 in to the side of its line by then, after a shove say, it turns, drives to its target and turns back, up to four times. A robot with its weight or its grippy wheels at one end turns about a point off its middle, so each turn moves its middle aside: the motions measure how far as it turns, and allow for it. It comes to rest before each of those turns, since on four omni wheels, with none in the middle, nothing stops a robot that slides while it turns. It counts as at rest under 2 in/s (over 30 ms) and hardly turning, for 60 ms within 0.5 in of its target or 200 ms within 1.5 in. Once it's there it has 750 ms to come to rest, besides the turn back, within the step's timeout. `motions.settle(x, y)` does this on its own, facing its `.heading` if it's given one.

**An exit still moving.** With an `end_velocity`, a motion ends at that speed (`PASSED`) and leaves the drive running for the arc or path right after it, which takes the speed over. If nothing takes the drive over within 50 ms, it's stopped.

**How it ended.** A blocking call returns a `MotionResult`. Async calls return `RUNNING`, and `motions.last()` gives the result after `chassis.waitUntilDone()`. A route run's `motion_result` (in `--json`) has the status, the distance left by its odometry, the exit speed, the time it took and how far behind its plan it got; `vexsim route run` and the maker's table show the distance, the speed and, where it's 2 in or more (the plan slows for it), the lag, as the motion's own account of itself beside where the robot really was. `SETTLED` means the robot met the conditions above, by its sensors' account; `PASSED`, that it ended moving, or with `settle: false`; `STALLED`, that something still held it at its deadline; `TIMEOUT`, that its time ran out; `CANCELLED`, what it says. `IMPOSSIBLE` means it didn't start, because its `max_volts` leaves nothing to drive with; a route's check catches that before it runs. Unless it ends moving, a motion brakes the drive.

**The drive model.** How each side of the drive answers voltage: `kS` volts to get it moving, `kV` volts per in/s and `kA` per in/s², `kT` more on the outside of a turn (against the scrub of wheels sliding sideways as the robot turns), and `kP` per in/s its wheels fall behind; and the limits plans keep within. vexsim works it out for the route's robot by driving its config in the simulator, and `vexsim route check` prints it. A route's `drive:` section gives its own numbers, each one left out being vexsim's: the limits follow from the constants given (`max_velocity` is 80% of the top speed `(12 - kS) / kV`, at most the speed the motors' rated rpm turns the wheels at; `max_accel` what a third of 12 V gives; `max_lateral_accel` half the grip of the wheels in the middle of the robot, the only ones a turn doesn't already slide sideways), unless they're given too:
```yaml
drive: {kS: 1.1, kV: 0.138, kA: 0.027, kT: 1.3}   # the real robot's, from the Calibrate page
```
For the real robot, fit the model to its log: `vexsim calibrate ROBOT LOG` ([section 12](#12-calibrating-to-your-robot)) and the Calibrate page print a route's `drive:` line (the calibration routine's spins and arcs fit `kT`), and the same in C++ for an FBLib project, whose [planned motions](docs/fblib.md#its-motions-beside-vexsims) drive by it too. With no log, `vexsim calibrate ROBOT` prints the model from the config.

![A route for team 1239E's earlier robot with a smooth path (driven backwards) and an arc in the autonomous maker: the path's form open beside the field, where each planned trajectory is drawn whole, shaded by its speed, the path's first point a diamond to drag, and the simulated robot's path over them](docs/img/ui_maker_motions.png)

**In the maker,** *Add a step* finds them (`arc`, `ramsete`; the list says *vexsim* beside them), and the *Smooth path* tool adds a path to wherever the field is clicked. Each one's planned trajectory is drawn whole, shaded by its speed (the key is in the field's corner); the selected path's points are diamonds to drag, and its form lists them (*Add a point* after the last; + puts one halfway between a point and the one before it, or where the step starts; ↑ and ↓ go through a point sooner or later, the comments about it in the text with it, however many lines the list is written over; × takes one out), with the arc's radius and angle, the limits (empty: the drive's, as their boxes show), its *Tracker* (RAMSETE has its two gains to set) and how long its plan takes, which must fit its timeout. New ones get 1.25 times the plan duration plus 750 ms for settling, rounded up to 100 ms. Existing timeouts stay as written, with a warning on the step if one is too short. *Drive model* under its name shows the numbers they drive with, each one's box empty for vexsim's: in a LemLib route for a differential drive or an H-drive, before its first arc too (a number typed writes `drive:`). A route whose `drive:` its motions don't use (a robot with another drive) shows it too, saying why, and *Take drive: out* takes the section out of any route that has one.

**What the check says of them.** `vexsim route check` and the maker warn of these, and change nothing in the file:
- **A timeout that ends before the robot has settled.** The step's timeout has to cover the plan and up to 0.75 s of settling after it. One that doesn't can say `TIMEOUT` though the robot got there; the warning gives a timeout that would do. Routes made before December 2026 have these, since the maker then gave a motion its plan and half a second. A motion that doesn't settle (`settle: false`, or an `end_velocity`) can be cut short on purpose, so nothing is said of it.
- **Points planned as one.** A point less than 0.5 in from the one before it is left out of the plan (the path always ends at its last point, so there the one before goes instead). So is a point at the start less than 1.5 in from where the robot is. Planned on their own, such points make the robot slow to a crawl. Where the robot is before a step comes from the targets of the steps before it. After a swing, a motion with a `min_speed` or an `early_exit`, or a function with no `// vexsim:` comment, the check doesn't know, and says nothing.

A `max_volts` that isn't more than `kS + kT`, the voltage it takes to get the robot moving and turning, is an error.

**On the robot.** Exported, a routine that uses them makes their `vexsim::Motions` first, with the drive model the route was simulated with, and the export copies vexsim's motion library into the project: `include/vexsim/motions.hpp`, `include/vexsim/trajectory.hpp` and `src/vexsim/motions.cpp`, plain C++ on LemLib's chassis, to read and change as you like:
```cpp
void sweep() {
    // vexsim's own motions, with the model of the drive the route was simulated with
    static vexsim::Motions motions(chassis, {.kS = 1.12, .kV = 0.1381, .kA = 0.0275, .kT = 1.367, .kP = 0.5524, .maxVelocity = 61.3, .maxAccel = 131.7, .maxLateralAccel = 12.9});
    chassis.setPose(60, 0, 90);
    moveForward(-10, 800, 127, 1);
    motions.ramsete({{36, 12}, {24, 36}}, 4000, {.forwards = false}, false);
    motions.moveArc(15, 90, 3000);
    chassis.waitUntilDone();
}
```
vexsim's own builds use the project's copy too, so the simulator runs what the robot runs. Code of your own can use the library the same way (a `Drive` number left at 0 takes a default: `kV` from the drivetrain's top speed, `kP` 4 × `kV`, and the limits as their comments say).

**An old copy of the motion library.** An export leaves the library a project has already as it is. If that copy is from an older vexsim, a route can need something it doesn't have (`settle`, say, which came in December 2026) and wouldn't compile. The export leaves that route out and says which option of which step it is, and running or checking the route says the same. It also drives as it did then: RAMSETE tracks its motions unless a step says `ltv: true`. What to do depends on the copy:
- **Nobody has changed it:** `--update-library`, or the box in the app's dialog, brings its three files up to date in the same export. `--dry-run --diff` and the dialog show the change first. Its motions then drive as this vexsim's do, so simulate the routes that use them again.
- **The team has changed it:** vexsim never writes over it. Merge vexsim's into it, or delete its three files and export again.

The last line of each file an export writes says which version of the library it's from. That's how vexsim tells a copy nobody has changed, so leave it there.

### What's simulated
| PROS 4 API | In the simulator |
|---|---|
| `pros::Motor`, `pros::MotorGroup` | everything: `move*`, getters (and `_all`), brake modes, current and voltage limits, encoder units, gearing, zero position. Drive motors turn the wheels; `mechanisms:` motors turn lifts, intakes and arms. |
| `pros::Imu` | rotation, heading, yaw, z gyro rate, tare/set offsets, `reset`, `is_calibrating`. Pitch and roll read 0 (flat field), acceleration 0. Clockwise-positive. |
| `pros::Rotation` | position, angle, velocity, reversal, `reset`, `set_position` |
| `pros::Distance` | distance to walls and game elements, its confidence (63, unless `sensor.distance` makes it fall with distance and angle) and an object size of 400; with nothing in range, 9999, confidence 0 and object size −1, as the real sensor gives. Object velocity 0 |
| `pros::Gps` | position (m) and heading (deg clockwise from +y) with the offset and initial position the code sets; error, raw heading, yaw, z gyro rate; it keeps its last position without a view of the code strip |
| `pros::Controller` | the master's sticks and buttons (keyboard, gamepad or `--input`), `get_digital_new_press` / `_new_release`; screen text is kept. The partner controller is not connected. |
| Tasks, `delay`, `delay_until`, mutexes, notifications, `millis`, `micros` | everything, in lockstep (below) |
| `pros::battery`, `pros::competition` | from the battery model; status per mode |
| `pros::lcd` (LLEMU), `pros::screen::print` | text lines appear in the viewer's brain-screen panel; drawing is ignored; screen buttons are never pressed |
| LVGL 9 (`liblvgl`) | a stand-in: screens, objects, labels, buttons, images (including LVGL image-converter files), event callbacks, timers, the common style setters, the Montserrat fonts PROS has, and canvases with what is drawn on them (lines, rectangles, triangles, arcs, text: a selector's path preview) compile and run. Nothing is drawn and no event fires. A missing function fails to compile: add it to `vexsim/bridge/cpp/include/liblvgl/lvgl.h` and `runtime/lvgl.cpp`. |
| `printf`, `std::cout`, `std::cerr` | console panel and terminal, stamped with simulated time |
| `pros::adi::*` | not simulated yet: outputs remember what was written (a `Pneumatics` reads back as extended); inputs read 0 |
| `pros::Optical`, `Vision`, `Link`, `Serial` | not simulated yet: calls fail with `ENODEV`, and the first one logs a note |
| SD card | not inserted: `pros::usd::is_installed()` reads 0 and files under `/usd/` don't open. With `--sd FOLDER`, the folder stands in for a card: `is_installed()` reads 1, and files the code opens under `/usd/` (`fopen`, C++ file streams) open in it, holding the bytes the code wrote, as on the brain (on Windows too). In the app every run has a card: its own, fresh, unless the run bar's *SD card folder*, or `VEXSIM_SD_DIR` in the run's environment variables, names one |

**PROS 4 behaviors reproduced, so they bite in the simulator too:** plain `MotorGroup` setters (`set_brake_mode`, `tare_position`) act on the first motor only, and the `_all` versions on every motor; `set_zero_position(p)` makes the current position read `p` and belongs to the port; declaring `green` on a `blue` cartridge makes `move_velocity(100)` spin 3× faster than meant (the console warns once); a 5.5 W motor is green whatever the code declares (`get_gearing()` says green, and the console says once that the code's gearing changes nothing), `get_type()` tells it from an 11 W one (`MotorType::exp`, `v5`), and its drive is held to 8 V, so `move_voltage(12000)` turns it as fast as `move_voltage(8000)`; reversal is per object, while brake mode, limits, units, gearing and zero belong to the port.

### How simulated time works for C++
- **Lockstep by default.** Every PROS task is a thread, but only one runs at a time, and simulated time stands still while it runs. Time moves on only when every task is blocked in `pros::delay`, `delay_until`, a mutex or a notification wait. Runs are identical every time, at any speed.
- **FreeRTOS scheduling:** the highest-priority ready task runs first; among equal priorities, the one that became ready first. Waking a higher-priority task switches to it at once.
- **Hardware assumptions.** The [timing, heat and calibration guide](docs/hardware.md) covers `--motor-temp`, device clocks, delayed motor commands, comparing voltage caps and fitting the T1–T10 observations with `vexsim calibration hardware`.
- **Brain CPU.** Use `--cpu measure --cpu-out cpu.json` on a headless PROS run, or pick *Measured on this computer* under *Brain CPU* in the app's run bar and open *Motions* after the run. `--cpu charge --cpu-costs cpu.json` (*Charged, from a measured run*) replays what it recorded on a simulated Brain, by FreeRTOS's rules: tasks take the time they took, their motors lag their sensors by it, and busy tasks hold up others. See [task timing and calibration](docs/cpp.md#measuring-and-replaying-pros-cpu-time) and [CPU budgets in benchmarks and sweeps](docs/benchmarking.md#cpu-budgets-for-pros-programs). Estimates stay labeled uncalibrated until a V5 session supplies measurements.
- **Busy loops** are charged 1 ms of simulated time per 1000 PROS calls, so `while (pros::millis() < t) {}` works. A loop that calls nothing (`while (true) {}`) can't advance time; it is stopped after `--busy-timeout` seconds of real time, with the task's name.
- **Crashes** (a bad memory access, an uncaught exception, `abort`) end the run with the task's name and its last console lines, instead of taking the simulator down.
- **Competition functions** run in the PROS competition task. When a period ends, that task is deleted (no destructors run, and held mutexes stay held), while tasks your code created keep running. While the robot is disabled, motor commands are ignored.
- **The brain has booted at time 0:** the IMU's power-on calibration is done, so it reads 0. `imu.reset(true)` recalibrates for about 2 s; keep the robot still.

### vexsim extras for C++: `vexsim/sim.hpp`
Guard its use, since the header doesn't exist on the robot:
```cpp
#if __has_include("vexsim/sim.hpp")
#include "vexsim/sim.hpp"
#endif
...
#ifdef VEXSIM
vexsim::report_pose(pose.x, pose.y, pose.theta);   // inches, theta clockwise from +y (LemLib's)
#endif
```
- `vexsim::report_pose(x, y, theta)` shows your own odometry as the estimated pose (in the viewer, telemetry and the headless summary). LemLib's pose is read automatically.
- `vexsim::benchmark_task()` returns the task of a benchmark trial (see [C++ controllers](#c-controllers-your-pros-project)).
- `vexsim::motion_started(id, name, target)` and `vexsim::motion_ended(id, result, end)` report a motion with what it aims for (`vexsim::MotionTarget`: `x`, `y`, `theta` as LemLib has them, `facing`, the tolerances) and how the code says it ended (`vexsim::MotionEnd::settled`, `passed` or `gave_up`). vexsim records where the robot really was at both moments, and a headless run and a sweep then list each motion against the truth ([section 6](#6-running-a-simulation-vexsim-run), [docs/cpp.md](docs/cpp.md)). A report costs no simulated time.
- `vexsim::run_route()` is for a motion library whose own code picks the routine (a selector): it runs the route the [autonomous maker](#autonomous-routes) is trying, where the routine would run, and says whether the run had one. `VEXSIM_ROUTES` is defined when the header has it. LemLib projects need nothing: their route runs in place of the routine `autonomous()` calls.
- `vexsim::set_element(name, present)` takes the field config's element of that name off the field, or puts it back, if the config says it `changes`: a pin the code picked up, a base it scored. The simulated mechanisms pick nothing up, so the field changes only as the code says. The app draws the field as the code leaves it, live and in a recording.
- `vexsim::sensor_use(sensors)` says, after each update of the code's localizer, which distance sensors' readings it used: a `vexsim::SensorUse` for each sensor it reads, with its `port` and its `use`, `"used"` or in one word why not. FBLib's words for why are `obstacle` (the beam crosses a disabling obstacle), `out_of_range`, `low_confidence`, `wall_angle`, `near_cut` and `disabled`, which the app puts in plain words; any other word is shown as it is. The app draws the beam of a sensor it left out faint, with a ring where it read, and the readings say why, live and in a recording. A sensor the list leaves out is drawn as usual, and so is every one once the code says an empty list (its localizer stopped). Saying it on every update is fine: only a change reaches vexsim, and it costs no simulated time. `VEXSIM_SENSOR_USE` is defined when the header has it.
  ```cpp
  vexsim::sensor_use({{3, "used"}, {7, "obstacle"}, {12, "out_of_range"}});
  ```
- `vexsim::setting(variable, value, info)` says that the code reads an environment variable, and what its own code has for it: a number, `true` or `false` for a switch, or text, with `vexsim::SettingInfo`'s `label`, `group` (the heading it goes under), `about` and `choices` (the values it can take). The app's run bar then offers the program's settings as a form ([section 7](#7-the-browser-app-vexsim-ui)), its Sweeps page offers them to vary, and `vexsim run --headless --settings FILE` writes them as JSON. Say each one as the program starts, by the end of `initialize()`; saying one reads nothing and costs no simulated time. `VEXSIM_SETTINGS` is defined when the header has it.
  ```cpp
  vexsim::setting("LATERAL_KP", 10, {.group = "Drive PID"});
  vexsim::setting("AUTON", "", {.label = "Routine", .choices = {"Left", "Right"}});
  ```
- `vexsim::draw_*` draws on the field in the browser app, in named layers, like `bot.draw` in Python ([section 8](#drawing-on-the-field-botdraw)): a layer keeps what was drawn into it until `draw_clear`. Points take LemLib's x and y, and angles are LemLib's too, degrees clockwise from +y:
```cpp
#ifdef VEXSIM
vexsim::draw_clear("mcl");
for (int i = 0; i < PARTICLES; i += 16) vexsim::draw_point("mcl", p[i].x, p[i].y);  // violet, 3 px
vexsim::draw_ellipse("mcl", x, y, 2 * std_x, 2 * std_y, 0, vexsim::Color::blue);     // half-widths, turn
vexsim::draw_line("rays", x0, y0, x1, y1, vexsim::Color::yellow);
vexsim::draw_circle("goal", 24, 24, 3);
vexsim::draw_pose("goal", 24, 24, 90, vexsim::Color::orange);                        // theta as LemLib's
vexsim::draw_text("goal", 26, 26, "goal");
#endif
```
  `draw_point` takes an optional size in pixels after the color. A layer is drawn as it stands whenever simulated time moves on, so clearing and redrawing it without a `pros::delay()` in between never shows it half drawn. FBLib draws its MCL's disabling obstacles this way (`drawObstacles()` in its `Simulator.cpp`; the six-bar program on FBLib has it in `src/FBLib/`).

  Where nobody watches (a sweep's trials, a benchmark, a calibration's replays, the autonomous check, `vexsim run --headless`), the calls return at once and nothing is sent. `vexsim::drawing()` says which, for code that would rather not work out what to draw.

**Environment variables** reach your code through `getenv()`: `vexsim run --env KEY=VALUE`, or `CppProgram(..., env={...})` from Python. Nobody taps the simulated brain screen, so this is how to choose an autonomous routine:
```cpp
#ifdef VEXSIM
if (const char* name = std::getenv("AUTON")) selected = find_routine(name);
#endif
```
`VEXSIM_SEED` is always set to the simulation's seed: seed your own random numbers with it to repeat a run exactly. `VEXSIM_START` is where the run put the robot (`--start`), as LemLib has poses (`x,y,theta`), for code that must be told where it starts, such as localization started for a [replay of a log](#following-a-real-robots-log).

### LemLib
- **Built from source.** The LemLib template installs LemLib precompiled for the V5's ARM CPU, which can't run on a PC. vexsim reads LemLib's version from `project.pros`, fetches that release's source from GitHub (with git, or as a zip), and compiles it once per version and compiler. Offline, set `VEXSIM_LEMLIB_SOURCE` to a checkout. A project with LemLib whose `project.pros` doesn't say which version takes `VEXSIM_LEMLIB_VERSION`. In the app, *LemLib source* and *LemLib version* under *Toolchain* on the *Build* page set them. LemLib 0.5.x (for PROS 4) is tested.
- **`ASSET()` works:** every file in `static/` is embedded under the name `ASSET()` expects (`static/example.txt` is `ASSET(example_txt)`).
- **LemLib's pose shows up on its own** once `chassis.calibrate()` starts its odometry.
- **Start pose:** `chassis.setPose(x, y, theta)` is `--start x,y,(90 - theta)`. Start the simulated robot there: code that resets its pose from sensors (wall resets, a particle filter) corrects LemLib to wherever the simulated robot really is, so a wrong `--start` looks like `setPose` being ignored.
- **Edited LemLib headers work as on the robot.** If the project has a complete copy of `include/lemlib/` (or `include/fmt/`) that differs from the release's, its code compiles against its own copy while LemLib itself is built from source, and the build notes which headers differ. Edits must keep class layouts the same (access and `const` changes are fine; new data members are not).

![LemLib's example program in the simulator](docs/img/lemlib_template.png)

### Another library: FBLib
A library that isn't LemLib needs nothing from vexsim to build and run, if it comes as source in the project: [FBLib](https://github.com/jiazegao/FBLib), with its own odometry, MCL, motions and screen selector, builds as it is. To be measured and tuned it needs a little of its own, which FBLib has in one file ([docs/fblib.md](docs/fblib.md)):
- **It reports** its pose and each motion's target and exit, so a run lists every motion against where the robot really was ([section 6](#6-running-a-simulation-vexsim-run)).
- **It takes settings from the run:** gains, exit conditions and MCL constants, as environment variables or a benchmark controller's `options`, so a sweep or a benchmark tries values with no rebuild.
- **The run chooses** the routine its screen selector would, and seeds its random numbers.
- **It runs a benchmark's task** with its own motion.
- **It runs a routine by its name where its selected routine runs** (`vexsim::run_route()`), so the [autonomous maker](#7-the-browser-app-vexsim-ui) opens its routines in their C++, draws them with the library's own dry run as the plan, and edits them in place.
- **Its localization logs in a format vexsim reads** (team 1239E's MCL log), so `vexsim mcl-stats` scores its filter as it scores a real robot's, a real robot's log replays through it (`--follow`), and a sweep ranks its constants ([section 6](#many-runs-vexsim-sweep)).

FBLib is another repository. `python examples/scripts/fetch_fblib.py fblib` gets it as vexsim runs it; then, from that folder:
```
vexsim sweep Routes                         # its template's two routes, 8 runs each: every motion against the truth
vexsim sweep "Left: angular gains"          # the left route with nine pairs of turning gains
vexsim bench sim/scenarios/turn_90.yaml     # one turn with seven sets of gains, beside vexsim's own
vexsim sweep "MCL: sensor lag"              # a constant of its localization, ranked over both routes
vexsim routines .                          # its routines, by the names its selector lists them under
vexsim route run . "Left 2 pin"             # its sample routine, each step against FBLib's own plan of it
```
[examples/fblib](examples/fblib/README.md) has the details, and [docs/fblib.md](docs/fblib.md) what the first runs found and how another library can do the same. Each repository's CI runs the other: vexsim's tests of FBLib on the commit it is kept in step with and on FBLib's head, and FBLib's own check of its routines in vexsim.

**A team's program on FBLib.** FBLib's `six-bar` branch is team 1239E's own six-bar program moved onto FBLib (its chassis, motions, MCL, RCL and selector in place of LemLib's and the team's); FBLib's support is merged into it, with the few lines the program needs to use it (FBLib's pull requests #3 and #4, merged 12/9), and so is its MCL saying which readings it used (#5 into `main` and #6 into `six-bar`, merged 12/10). That is in this repository as a project, copied as it is but for where four of the distance sensors sit, which the team has corrected since: [examples/pros_projects/1239e_six_bar_fblib](examples/pros_projects/1239e_six_bar_fblib/README.md), on the six-bar's robot as its CAD has it (`examples/robots/1239e_six_bar_cad.yaml`, as it plays skills, with both lift motors; `1239e_six_bar_cad_match.yaml` as it plays a match, lift motor 20 unplugged); its saved runs are on the game's field as it really is (`v5rc_override.yaml`, `v5rc_override_skills.yaml` for Skills), which the code's MCL never sees (its map is `configs.hpp`'s), only its sensors' readings of it. Its runs list their motions and take settings as the template's do (its own among them: which localization it starts, `FBLIB_TRACKING`), its routines open in the autonomous maker by the selector's names, a benchmark runs FBLib's motions on the six-bar, and it writes the team's MCL log, which vexsim reads.
```
vexsim run examples/robots/1239e_six_bar_cad_match.yaml --program examples/pros_projects/1239e_six_bar_fblib --field examples/fields/v5rc_override.yaml --start=62,6.5,0 --env FBLIB_AUTON=L_5P --sd card
vexsim route run examples/pros_projects/1239e_six_bar_fblib L_5P      # by its name, each step against FBLib's own plan
```

### Differences from the robot
- **Compute time is free, unless you [charge it](docs/cpp.md#charging).** By default a long calculation takes no simulated time; on the robot it delays every task at its priority and below.
- **Wall-clock time isn't the robot's time.** `std::chrono` and `time()` read your PC's clock. Use `pros::millis()` or `micros()`, which work the same on the robot.
- **Integer sizes.** `long` and pointers are 4 bytes on the V5, and 8 on 64-bit Linux and macOS (pointers are 8 on 64-bit Windows too). Code that stores pointers in `int` needs fixing.
- **Precompiled ARM libraries won't link.** Only LemLib is rebuilt from source; OkapiLib isn't supported.
- **newlib extras** the V5 has and PC libraries lack are provided: `infinity()`, `infinityf()`, MinGW's `isnanf`/`isinff`/`finitef`, and `std::sqrtf`-style float functions on g++ before 14.
- Not modeled, unless compute time is charged: time slicing among equal-priority busy tasks, and mutex priority inheritance.

### Troubleshooting
| Message | What to do |
|---|---|
| `no C++ compiler (g++) found` | install it ([C++ toolchain](#c-toolchain-only-for-running-pros-c-code)) and run `vexsim doctor` |
| `couldn't get LemLib 0.5.6's source` | connect to the internet once per LemLib version, or set `VEXSIM_LEMLIB_SOURCE` (in the app, *LemLib source* under *Toolchain* on the *Build* page) |
| `ASSET(name) needs a file static/...` | put the file in `static/`, named so its `.` becomes `_` |
| `... defines autonomous() with C++ linkage, so it is never called` | include `main.h` in that file; it declares the competition functions `extern "C"` |
| `robot code hung: task '...' ran for 5.0 s of real time without calling pros::delay()` | add a delay to that loop; on the robot it would starve every other task |
| `port N: the code uses ... but the robot config has ...` | make the robot YAML's ports match your code |
| `pros::Optical is not simulated yet` | expected; the call returned `PROS_ERR` |
| `'lv_...' was not declared in this scope` | the LVGL stand-in lacks that function: add it, or keep that code out of simulator builds with `#ifndef VEXSIM` |

---

## 10. Analysis commands: motor curves, drift, odometry, MCL logs
These four are also the browser app's *Analyze* page, a tool each ([section 7](#7-the-browser-app-vexsim-ui)), which saves what `--out` and `--json` write and what `--csv` prints: *Save picture*, *Download CSV* and *Download JSON*.

**`vexsim motor-curves`** measures a simulated V5 motor on a dynamometer, under `move_velocity(max)` and `move_voltage(12000)`:
```
vexsim motor-curves --cartridge red --out red.png      # torque, current, power vs. speed
vexsim motor-curves --cartridge blue --csv             # the data as CSV
vexsim motor-curves --cartridge 5.5w --out small.png   # the 5.5 W motor
```
Options: `--cartridge red|green|blue|5.5w` (`5.5w`: the 5.5 W motor), `--supply-voltage` (default 12.8), `--points` (default 61).

![Simulated V5 motor curves, red cartridge](docs/img/motor_curves_red.png)

**`vexsim drift`** drives a differential robot on an arc with fixed side speeds (fractions of rated speed) for several roller friction values, and compares the true path with what drive-encoder odometry believes. Compare it with a video of your robot to calibrate `wheel.omni.lateral_mu`:
```
vexsim drift examples/robots/full_omni_6m.yaml --left 1.0 --right 0.4 --lateral-mu 0.1,0.2,0.3 --out drift.png
```
Options: `--left`, `--right`, `--seconds`, `--lateral-mu` (up to 3 values), `--rules` (hold the robot to a motor budget), `--out`, `--csv`.

![True path vs. drive-encoder odometry in a fast arc](docs/img/drift_arc.png)

**`vexsim odometry`** calibrates the IMU, drives a scripted path, and runs every baseline localizer the robot's sensors allow:
```
vexsim odometry examples/robots/full_omni_6m.yaml --script aggressive --noise default --out odom.png
```
```
aggressive drive, default sensor noise, seed 0:
  drive encoders         final error  76.92 in   3.37 deg   worst  76.92 in
  drive encoders + IMU   final error  77.12 in   0.34 deg   worst  77.12 in
  tracking wheels + IMU  final error   1.65 in   0.34 deg   worst   1.65 in
```
Options: `--script gentle|aggressive`, `--noise`, `--seed`, `--gps-strip` (the code strip a robot's GPS reads, on the walls as Skills fields have it; without one the GPS gets no fix, and it says so), `--rules`, `--out`, `--csv`.

![Odometry baselines on the aggressive drive](docs/img/odometry_aggressive.png)

**`vexsim mcl-stats`** scores MCL logs in team 1239E's format, a real robot's and a simulated one's alike, with the numbers the team's MCL review used ([docs/research/1239e_mcl_sensor_packet.md](docs/research/1239e_mcl_sensor_packet.md), section 2). For the sensors: how they report nothing, confidence close up, object sizes, readings repeated while the robot moved, and the sample period the repeats imply. For the filter: how many readings MCL used each update, and how many of those the team's own map can't explain (more than 3 in from what their ray should read, walls short or long); the estimate's lag behind odometry, its jitter and its jumps; the particles' effective sample size, resamples, compute time and the loop's period. Then the review's table of readings by confidence (section 4.7: how many are within 1 and 2 in of the map, and over 3 in off), and how far each sensor's readings trail the tracking wheel (section 2.1):
```
vexsim mcl-stats card/mcl_log*.1239e --json stats.json
```

For one simulated log, `--truth telemetry.csv` (the telemetry of its run) scores its readings against where the robot really was as well as against the log's own poses. The command works out when the log's clock started, by lining up the pose the robot's code had, which both files have, and prints it; `--mcl-start-s` gives it instead. [Replaying the six-bar field logs](docs/mcl-replay.md) covers the comparison, moving sensor targets, claw occlusion and paired trials.

[FBLib](docs/fblib.md)'s MCL writes its log in the same format, so a library other than the team's is scored the same way, on a simulated robot or a real one. So does the six-bar program on FBLib ([its port](examples/pros_projects/1239e_six_bar_fblib/README.md#the-mcl-log)), with `nan` for what FBLib's MCL doesn't report: its particles, the odometry step it applied, its `set_pose()` count and the update's compute time. What needs those (the estimate's lag and jitter, each sensor's delay, the compute time) prints as `-` for its logs.

A parked robot's readings count once, as the review counted them: a sensor's reading counts again only once the sensor has moved more than half an inch or turned more than 2° since the last one counted. The sample period is the time of the ticks on which a sensor's scene changed over the new samples among them, which holds for any loop quicker than the sensor (the team's has waited 25 ms driving and 35 ms not since 12/4). The delay is the review's measure: runs of ten or more ticks in which a sensor read one bare wall, the pose dead-reckoned from the logged wheel and heading increments, and the delay whose wall distances fit each run's readings best; it gives each sensor's median over its runs, and all but the left and right, which rarely look the way the robot drives, together. Logs from before 11/29 have no confidence, sizes or filter stats: those print as `-`. `--stack-face` moves the wall stacks' face in the map (68.0 for the code of logs 99–110; the app's *Wall stacks' face (in)* takes 60 to 72 in from the field's middle, the walls being at 72).

---

## 11. Benchmarking algorithms: `vexsim bench`
A benchmark runs one task many times (seeds) for every combination of the localizers and controllers a scenario lists, in parallel processes, and writes CSVs and a self-contained HTML report. (The browser app's *Bench* page runs it too, plays each combination's worst trial back on the field, and compares two benchmarks: [section 7](#7-the-browser-app-vexsim-ui).)
```
vexsim bench examples/scenarios/s_curve.yaml --seeds 100
```
```
S-curve under a mid-path shove: 700 trials in 19 s
  sensor preset: default (legacy)
  assuming motor.zero_voltage: brake_mode, motor.hold_target: command, motor.voltage_cap: none (not measured on a robot)
  localizer / controller                             success  final error mean/p95  loc error mean/p95
  tracking wheels + IMU / pure pursuit                   77%     1.48 /  3.22 in      1.43 /  3.22 in
  drive encoders + IMU / pure pursuit                     7%     4.13 /  6.60 in      4.22 /  6.70 in
  robot code / LTV                                       76%     1.45 /  3.22 in      1.44 /  3.23 in
  robot code / LTV on drive encoders                     70%     1.61 /  3.52 in      1.63 /  3.54 in
  robot code / RAMSETE                                   76%     1.46 /  3.09 in      1.44 /  3.22 in
  tracking wheels + IMU / textbook RAMSETE (Python)      76%     1.49 /  3.07 in      1.43 /  3.23 in
  drive encoders + IMU / textbook RAMSETE (Python)       77%     1.43 /  3.42 in      1.52 /  3.49 in
```
`LTV` and `RAMSETE` are vexsim's own motions as an export runs them (`kind: vexsim_motions`, below), with either of their trackers; `textbook RAMSETE (Python)` is what a Python program's `chassis.follow(method="ramsete")` runs. The lines above the table say which [sensor preset](docs/sensor-presets.md) the trials used, and what they assumed of what nobody has measured on a robot ([docs/models.md](docs/models.md#firmware-behavior-modeled)).

For repeated runs on the same simulated robots, try `vexsim bench examples/scenarios/robot_consistency.yaml`. The example crosses ten robot seeds with ten run seeds. Use `--robot-seeds 0,1 --run-seeds 10,11,12` for a smaller grid. A grid runs in place of `--seeds`.

Options: `--seeds N` and `--first-seed S` for a flat list of trials; `--workers` (default CPU cores − 1, or half of them with `--cpu measure`); `--localizers` and `--controllers` (comma-separated subsets of the scenario's); `--out DIR` (default `bench_<scenario>`; the app's *Bench* page lists such a folder in the workspace under *In the folder*); `--no-worst` (don't re-run the worst cases). The scenario's robot and field are loaded before any trial runs: one that doesn't load is named, with why, and the command exits with 1. A trial that crashes doesn't stop the others: its row says why, it counts as no success, and the command exits with 1 once it has written the rest.

| Output | Contents |
|---|---|
| `report.html` | settings, summary table, distribution charts, worst cases; opens offline in any browser |
| `trials.csv` | one row per trial: every metric, what was randomized, and why it stopped, if it crashed |
| `robot_spread.csv` | for a grid, sample standard deviations for each robot and for all runs pooled |
| `summary.csv` | per combination: success rate, timeouts, crashes, and the mean / median / p95 / max of every metric |
| `bench.json` | how the trials were run: the scenario, the task, the robot and field, the seeds, the combinations, and what they assumed |
| `charts/*.png` | the report's charts |
| `worst_<localizer>__<controller>.csv` | the telemetry of each combination's worst seed; watch it with `vexsim replay` |

Without matplotlib (the `viz` extra) there's no report or charts; `trials.csv` and `bench.json` are written all the same, so the run can still be compared (the command also leaves `summary.csv`, but no worst cases; the app's *Bench* page keeps the worst cases, to watch, but no `summary.csv`).

Trials are deterministic: any row of `trials.csv` reproduces from its seed (both `robot_seed` and `run_seed` for a grid), in one process or many. [docs/benchmarking.md](docs/benchmarking.md) discusses an example 100-seed result, and its full report is [docs/benchmarks/s_curve_100/report.html](docs/benchmarks/s_curve_100/report.html).

![Final position error, all 700 trials](docs/benchmarks/s_curve_100/charts/final_position_error.png)

**Comparing two runs.** `vexsim bench compare A B` pairs two runs' trials by seed (A and B are output folders; with one folder, `--a` and `--b` pick two of its combinations) and prints, for each metric, the mean difference with its 95% interval and the p95's change; for success, each side's Wilson interval and the seeds gained and lost with McNemar's exact p; and a verdict, `regression`, `no regression` or `improvement`, on rules for timeouts and crashes, final error and heading, control error, success, completion time, localization, energy and heat ([docs/benchmarking.md](docs/benchmarking.md#comparing-two-runs-vexsim-bench-compare)). Two runs of different tasks, or whose seeds aren't the same trials, are refused. Another robot, rule set or noise is compared, and said. `--trades-time`, `--json FILE` and `--fail-on-regression` (exit 1, for CI) as needed:
```
vexsim bench compare docs/benchmarks/s_curve_100 --a "tracking wheels + IMU / pure pursuit" --b "robot code / LTV"
```
On the *Bench* page, *Compare* does the same, for a benchmark run there or one in the folder ([section 7](#7-the-browser-app-vexsim-ui)).

### Writing a scenario
In the app, *New…* beside *Benchmark scenarios* writes one to start from, and its *Edit* checks it as you type, as `vexsim bench` loads it; its *Design* view has a form for each part of it ([section 7](#7-the-browser-app-vexsim-ui)). A scenario's file:
```yaml
version: 1
name: Boomerang to a pose, 9 V vs 12 V         # shown in the report
description: ...
robot: ../robots/full_omni_6m.yaml             # paths are relative to this file
field: ../fields/v5rc_empty.yaml               # optional; game elements work
start: {x: 0, y: 0, heading: 0}                # inches, degrees CCW
noise: default                                 # one preset for every sensor (optional)
battery_soc: 1.0
time_limit_s: 6                                # per trial
settle_window_s: 0.5                           # keep recording after the controller finishes
task: {type: move_to_pose, x: 30, y: 30, heading: 90}
disturbances:
  - {type: imu_bias_step, at_s: 1.0, deg_per_s: 0.5}
randomize:
  start_xy_in: 0.5                             # std. dev. of the true start vs. the believed one
  start_heading_deg: 1.0
  battery_soc: [0.6, 1.0]                      # uniform range per seed
  params:                                      # any override key, uniform range per seed
    wheel.omni.lateral_mu: [0.15, 0.25]
localizers: [tracking wheels + IMU]            # baseline names, "all", or file.py:factory
controllers:
  - {name: boomerang 9V, kind: boomerang}
  - {name: boomerang 12V, kind: boomerang, options: {max_volts: 12}}
```

Beside those, a scenario can have:

| Key | Meaning |
|---|---|
| `rules` | the motor rules its robot is checked by, `override` or `pinnacle`, in place of the robot's own |
| `robot_seeds`, `run_seeds` | a grid in place of `--seeds`: lists of whole numbers, both or neither. Every robot does every run ([docs/benchmarking.md](docs/benchmarking.md#repeated-runs-on-one-robot)). |
| `check_awp` | whether each trial is watched to 15 s and checked there for the win point (left out: on for a `time_limit_s` of 15 or more) |
| `assume: {voltage_cap: [none, rated]}` | every controller run once with each cap on what a voltage command can do: none, or the motors' rated speed. One of them alone assumes that one. |
| `randomize.element_offset_in`, `piece_offset_in` | how far each element and each piece may be from its place (left out: the field's `placement_tolerance_in`) |
| `randomize.field_xy_in` | instead of those two, a standard deviation along each axis |
| `randomize.field_size_in` | the inside of the walls, side to side: a number, or a range |
| `randomize.fix_field_offsets` | `true`: one field for each robot of a grid, not for each run ([docs/override.md](docs/override.md#benchmark-variation)) |

| `task.type` | Fields | Built-in controller `kind`s (first = default) |
|---|---|---|
| `move_to_point` | `x, y, forwards, tolerance_in` (1.5) | `move_to_point` |
| `move_to_pose` | `x, y, heading, tolerance_in` (2), `heading_tolerance_deg` (3) | `boomerang` |
| `turn_to_heading` | `heading, heading_tolerance_deg` (2) | `turn_pid` |
| `drive` | `distance_in, tolerance_in` (1) | `profiled_trapezoid`, `profiled_scurve` |
| `follow` | `waypoints, tolerance_in` (2, at the end) | `pure_pursuit`, `ramsete` (the textbook RAMSETE in Python), `vexsim_motions` |

| Disturbance `type` | Fields | Effect |
|---|---|---|
| `push` | `at_s, duration_s, force_n: [fx, fy]` | a force at the CG in the field frame (another robot shoving) |
| `imu_bias_step` | `at_s, deg_per_s, port` (optional) | the gyro bias jumps, as after a hard hit |
| `tracking_wheel_liftoff` | `at_s, duration_s, port` | a tracking wheel stops counting |

**Localizer names** are the baselines a robot supports: `drive encoders`, `drive encoders + IMU`, `tracking wheels + IMU`, `tracking wheels (no IMU)` and `tracking wheels + IMU + GPS` (see [Localization baselines](#localization-baselines)).

### Your own algorithms
Point the scenario at a Python file and a factory function, relative to the scenario:
```yaml
localizers: [tracking wheels + IMU, my_algos.py:make_ekf]
controllers:
  - {name: my follower, kind: my_algos.py:make_follower, options: {lookahead_in: 10}}
```
```python
# my_algos.py
# A localizer: .name, .reset(pose, frame), .update(frame) -> Pose
def make_ekf(config):
    return MyEkf(config)


# A controller: .step(pose, frame, dt) -> DriveCommand, .done()
def make_follower(task, geometry, lookahead_in=12.0):
    return MyFollower(task.waypoints, geometry, lookahead_in)
```
A localizer gets the same `SensorFrame` PROS code would read; a controller gets the localizer's estimate and returns a `DriveCommand`. Neither ever sees the true pose, which is what makes the comparison honest.

### C++ controllers: your PROS project
```yaml
controllers:
  - {name: Python boomerang, kind: boomerang}
  - {name: LemLib moveToPose, kind: pros, project: ../pros_projects/lemlib_bench}
```
The project is built once, and each trial runs its `initialize()` and `autonomous()`. `vexsim::benchmark_task()` gives the task: its `type`, the start pose odometry should assume, the target, `forwards`, `distance`, `timeout_ms`, for `follow` the path as a LemLib path file and the `waypoints`, and the controller's options through `task.option(name, fallback)`. Poses use LemLib's convention. Completion is when `autonomous()` returns, and the code's own localization shows as the localizer `robot code`. `examples/pros_projects/lemlib_bench` maps every task type to a LemLib motion.

**vexsim's own motions** (`kind: vexsim_motions`, for `follow` tasks) are robot code too: a PROS project that comes with vexsim runs the motions library exactly as an export copies it, on a LemLib chassis made from the robot's config (its drive, tracking wheels and IMU) with the drive model an export writes, and follows the waypoints with `Motions::ramsete`. Options include `ltv` (`false`: RAMSETE, as either of its gains, `b_bar` and `zeta`, has it too); `brake` (`coast`, `brake` or `hold`); `odometry` (`tracking_wheels` or `drive`); and the drive model's numbers ([docs/benchmarking.md](docs/benchmarking.md#vexsims-own-motions-as-an-export-runs-them)).

### Metrics
| Column | Meaning |
|---|---|
| `success` | finished within tolerance (and heading tolerance) before the time limit, whatever the controller said of it |
| `timed_out` | the trial's time limit cut it off |
| `gave_up` | the controller ended its motion without arriving, by its own account: a timeout of its own, a stall |
| `final_error_in`, `final_heading_error_deg` | the true end pose against the target |
| `completion_time_s`, `settle_time_s` | when the controller reported done; how long the true pose had been within tolerance |
| `overshoot_in` | point tasks: the furthest past the target along the approach |
| `path_rms_in`, `path_max_in` | follow tasks: the true path's distance to the reference |
| `loc_error_final_in`, `loc_error_max_in`, `loc_error_per_100in` | the estimate against the truth |
| `energy_j`, `peak_motor_temp_c`, `wall_contacts` | battery energy used, the hottest motor, hits on the field's walls (not on obstacles: `contacts` names those) |
| `error` | why the trial stopped, if it crashed; it has no numbers then |
| `exit_speed_in_s`, `exit_yaw_deg_s`, `settled_while_moving` | how fast the robot truly moved and turned (over 30 ms) when the controller reported done, and whether that was above 2 in/s or 10°/s |
| `dwell_s` | how long the robot had been stopped inside the tolerance by then |
| `control_error_in` | the estimate's distance to the target at the end: the controller's share of the final error, apart from the localizer's |
| `lost` | the estimate was more than 6 in off at some point |
| `perimeter_gap_in`, `perimeter_clear` | on a field with walls: the robot's outline to the nearest wall at the end, and whether it was clear |
| `reported` | Python built-ins report `SETTLED`, `TIMEOUT` or `CANCELLED`. Robot code supplies its own result when it reports a motion. |
| `plan_rms_in` | RMS position error against the controller's timed reference, when available |
| `sat_share` | fraction of the run's 10 ms steps in which the drive had no more to give, or the controller was at a limit of its own ([how it's counted](docs/benchmarking.md#how-a-trial-ended)) |
| `awp_perimeter_gap_in`, `awp_perimeter_clear` | wall gap and clearance at 15.000 s of autonomous. Use `check_awp: true` to observe this even for a short benchmark. |
| `contacts`, `toggle_contact`, `loader_contact` | what the robot hit, including named toggles and loaders |
| `line_crossed` | whether the outline crossed an `autonomous_line` in the field configuration, empty without one |

`vexsim bench` prints a note for each of these that happened: which combinations reported done while the robot still moved, got lost, or ended touching a wall, and how each controller says its motions ended. The app's *Bench* page lists the same notes under its table.

The built-in Python controllers drive the `left` and `right` sides (differential drives and H-drives). Benchmark X-drive and mecanum robots with a PROS project controller, or your own Python one.

---

## 12. Calibrating to your robot
Most physics parameters are estimates: how well your wheels grip your tiles, how freely the rollers turn, how far a coasting robot rolls, how far off your IMU reads, how your distance sensors see the walls. Calibration measures them on your robot and writes them into its config.

**[The calibration guide](docs/calibration_guide.md) takes you through it, step by step.** It's written for students working on their own: describing the robot, a session of tests on a full field, fitting the logs, and checking your real autonomous against the simulator, with every command written out for Windows and macOS, and the program's screens as they look. In short:
```
vexsim calibration program ROBOT.yaml FIELD.yaml vexsim_calibration   # in a project made with pros c n; pros upload --slot 8
vexsim calibration collect SESSION --from-card                       # after the session: its logs
vexsim calibrate ROBOT.yaml SESSION --field FIELD.yaml                # fit them; --apply writes them into ROBOT.yaml
vexsim calibration check-auton ROBOT.yaml LOG --program PROJECT --field FIELD.yaml --end "front-left: 23.5 from -x, 40 from +y; back-right: 35.25 from -x, 52 from +y"
```
- **The plan and the program.** The tests run on a field with the season's elements in place, from a program of their own in a spare slot. `vexsim calibration program` plans where each test fits between the elements, as the uncalibrated robot might really drive (`vexsim calibration plan` alone draws the maps), and writes the program: the tests on a menu on the brain and the controller, each saying what to do, each logged to the SD card. They are a device check, a free spin on its side, the IMU still and turned by hand, a push along a taped lane, three driving tests three times each, and distance sweeps (and a slow spin, for tracking wheels). Any button stops the robot, and so do the controller disconnecting and going further than the plan expected.
- **The fit** goes test by test, each using what the ones before found: the motors, the IMU, the wheels' size, the drive's friction (with one run held out to check the result), the tracking wheels, the distance sensors. `SESSION/report/report.md` has each value before and after and how well the logs pin it down; `--apply` writes those they pin down into the robot's config, its comments kept, and the routes' `drive:` line is printed, with the same for an FBLib project. It writes `report.json` beside `report.md` too, so the app's *Calibrate* page shows a session fitted at a terminal, and its *Apply* works on it.
- **Optional tests** after those on the menu measure the robot's own motors, brain and sensors: what 0 V does in each brake mode, command latency, how a motor heats, the brain's speed, and a taped field. `vexsim calibration hardware ROBOT.yaml SESSION --field FIELD.yaml --room-c 22` fits them, and `--apply` writes what they found ([T1–T10](docs/hardware.md#measurements-for-t1t10)). So does the app, in the session's step 6. [Read how to run them first](docs/calibration_guide.md#59-the-optional-tests): one launches the robot six times, and one stalls a motor for minutes.
- **The autonomous check** runs a routine from your competition code on the real robot, logged with [vexsim's logger](#vexsims-logger); you measure where it stopped with tape at two corners, and vexsim runs the same routine and compares, against your team's pass marks. Its report goes in `--out` (or beside the first log), and the check is kept in the current folder's `.vexsim/checks/` too, as the app keeps its own, for the app's *Autonomous check* tab to list.

**Or in the app.** The *Calibrate* page ([section 7](#7-the-browser-app-vexsim-ui)) does all of vexsim's part without a command line: it plans the session and writes its program, collects the logs from the card or over USB, shows what each run measured, fits the session and applies the report to the robot's config, fits the optional tests, the taped survey filled in on the page, adds vexsim's logger to your competition code, copies its logs from the card and runs the autonomous check. Only PROS's own commands, which make the program's project and put it on the robot (`pros c n`, `pros make`, `pros upload`), still go in the PROS terminal. *Practice in vexsim first* runs the whole session on the simulated robot, to try every step before the field. Robot logs, a routine's and each driving test's, play on the field beside the simulator.

[docs/calibration.md](docs/calibration.md) is the reference: how each test and fit works, the log format, and how well the fits recover robots made to a known answer.

**A quicker fit, from one run.** On open floor, one run of a short drive routine fits the wheels' friction and rolling resistance. `vexsim calibration-routine ROBOT.yaml MY_PROS_PROJECT` adds the routine to your project (call `vexsim_calibration::run()` from `autonomous()`); then `vexsim calibrate ROBOT.yaml vexsim_0001_calibration.csv` fits its log, prints the `overrides:` block to paste into the robot's config, the routes' `drive:` line, and the same for an FBLib project. It's also the app's *Calibrate* page, under *Quick fit* ([section 7](#7-the-browser-app-vexsim-ui)), and [docs/calibration.md](docs/calibration.md#1-add-the-routine-to-a-pros-project) has the details. To try it without a robot, `examples/pros_projects/calibration` is the routine for `full_omni_6m`:
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/pros_projects/calibration --headless > run.txt
vexsim calibrate examples/robots/full_omni_6m.yaml run.txt
```
In the app, the same run (the robot `full_omni_6m`, the program `examples/pros_projects/calibration`) has an SD card of its own, so the routine saves its log there instead of printing it: the run's *Files* list `vexsim_0001_calibration.csv`, and its *Quick fit* opens it on the *Calibrate* page with the run's robot picked, for *Fit*.

### vexsim's logger
`vexsim logger add MY_PROS_PROJECT` copies two files into a project, `include/vexsim_log.hpp` and `src/vexsim_log.cpp`. They're the same in every project, whatever the robot, and use only the PROS 4 C API (and, built by vexsim, one function of vexsim's, below), so they build with PROS and run unchanged in vexsim:
```cpp
#include "vexsim_log.hpp"

void initialize() {
    vexsim_log::pose("lemlib", [] {  // what only your code knows, logged every 10 ms
        lemlib::Pose p = chassis.getPose();
        return vexsim_log::Pose{p.x, p.y, p.theta};
    });
}

void autonomous() {
    vexsim_log::start("Left 40");
    left40();
    vexsim_log::stop();  // or it saves itself when autonomous ends
}
```
- `start(name)` finds what is plugged into each port and logs all of it every 10 ms, in a task of its own: every motor (position, velocity, current, voltage, temperature, brake mode), rotation sensors, IMUs, distance sensors (with their confidence and the object's size), GPS sensors and the battery. `pose(name, fn)` and `value(name, fn)` add your code's own poses (as LemLib has them) and numbers, `mark(text)` notes a moment, and `info(key, value)` a line at the top of the log.
- The rows stay in memory while the robot drives, so nothing writes to the card mid-run. `stop()` saves them; a log started in autonomous saves itself when autonomous ends (even if the routine runs past it), and any log after 3 minutes (`set_limit_s`). In vexsim, a log still running when the run ends saves itself then, with every row up to that moment: a run of autonomous alone ends as `autonomous()` returns, before anything would end the period on a field. (vexsim stops the program as the run ends, and the logger asks it to run its save first: `vexsim_at_stop`, in `vexsim/sim.hpp`.)
- Logs go to the SD card as `vexsim_0001_left_40.csv`, `vexsim_0002_...` (the number goes up each time; `vexsim_count.txt` keeps it), or without a card to the terminal, framed as above.
- In vexsim, `vexsim run --sd FOLDER` stands in for the card, so the same code writes the same files there. In the app, every run has a card of its own, and the run's *Files* list them ([section 7](#7-the-browser-app-vexsim-ui)).
- In the app, the *Calibrate* page's *Autonomous check* tab does what `vexsim logger add` does for the project picked under *The code the robot ran* (*Add vexsim's logger*), says whether its code starts a log, and shows what `src/main.cpp` adds ([section 7](#7-the-browser-app-vexsim-ui)).

[docs/calibration.md](docs/calibration.md) has the log format and more detail.

---

## 13. Porting a team's code
Team 1239E's program for its six-bar robot is here as a PROS project, [examples/pros_projects/1239e_six_bar_fblib](examples/pros_projects/1239e_six_bar_fblib/README.md): the team's own code (their `six-bar` branch of 12/7) on [FBLib](docs/fblib.md) in place of LemLib and their own MCL and RCL, copied as FBLib's `six-bar` branch has it but for where the front, back, left and right distance sensors sit, which the team has corrected since. Its robot is the six-bar as its CAD has it ([examples/robots/1239e_six_bar_cad.yaml](examples/robots/1239e_six_bar_cad.yaml): the CAD's wheel places, gearing, outline and lift, the middle pair of wheels it leaves out, the code's ports, tracking wheel and six distance sensors, the team's figure for its mass, and its drive wheels' size and grip and its IMU's scale as a calibration measured them; [`1239e_six_bar_cad_match.yaml`](examples/robots/1239e_six_bar_cad_match.yaml) is the same robot as it plays a match, lift motor 20 unplugged, which its match runs use), and its saved runs are on the game's field:
```
vexsim run examples/robots/1239e_six_bar_cad_match.yaml --program examples/pros_projects/1239e_six_bar_fblib --field examples/fields/v5rc_override.yaml --start=62,6.5,0 --env FBLIB_AUTON=L_5P
vexsim sweep "1239E six-bar on FBLib: RCL + MCL vs odometry"
```
`--env FBLIB_TRACKING=odom|rcl|mcl|rcl+mcl` switches the program's localization (FBLib's odometry alone, RCL's wall resets, MCL, or both; both by default), and the sweep runs its four routines both ways from six placements each, measuring FBLib's pose against the truth: within about an inch on average with RCL and MCL, 5.7 to 9.4 in off with odometry alone. What step 3 below makes of a team's code, the branch has already, each line inert on the robot: a clock on `pros::micros()`, the routine picked by its name, MCL seeded from the run's seed, and switches of its own. Its README has what the program does for the simulator, each routine's run, and what the simulation found.

**The steps for any team's code:**
1. **Take stock** of every device, library and system call, against [what's simulated](#whats-simulated).
2. **Copy** `src/`, your own headers and `project.pros`, leaving out what PROS installs. Run `vexsim build`, and fix what doesn't compile.
3. **Make small, inert edits:** replace wall-clock timing with `pros::millis()` or `micros()`; read the routine's name from an environment variable under `#ifdef VEXSIM`; seed random numbers from `VEXSIM_SEED`; optionally, add switches for experiments (as the six-bar program's `FBLIB_TRACKING`, through FBLib's settings).
4. **Write the robot config** from your code's ports, gearing and sensor offsets (convert `chassis.setPose` and offsets as in [Frames](#frames-and-angles)). Measure the rest, then [calibrate](#12-calibrating-to-your-robot).
5. **Write the field config**, with element heights if your sensors care about them.
6. **Run each routine** headless, and compare the pose your code believes with the truth.

---

## 14. Using vexsim as a Python library
Everything the commands do is available from Python.

**A full simulation with a program** (a Python module or a C++ project):
```python
from vexsim.algorithms.localization import Pose
from vexsim.bridge.program import CppProgram
from vexsim.config import load_field, load_robot
from vexsim.runtime.program import load_program
from vexsim.runtime.simulation import Simulation

config = load_robot("examples/robots/full_omni_6m.yaml")
program = load_program("examples/programs/tour.py")
sim = Simulation(config, program=program, seed=1, start=Pose(0, 0, 0), echo=None)
sim.start("autonomous")
sim.run_until_finished(60)
print(Pose.from_si(sim.robot.pose), sim.estimated_pose)
print(sim.recorder.pose_error("autonomous"))  # mean, max and final position and heading errors
sim.recorder.write_csv("tour.csv")

# A PROS project instead (built incrementally); env reaches getenv() in the code
program = CppProgram.from_project("examples/pros_projects/minimal_pros4", env={"MY_FLAG": "1"})
field = load_field("examples/fields/v5rc_empty.yaml")
sim = Simulation(config, program=program, field=field, start=Pose(0, 0, 90), echo=None)
sim.start("autonomous")
sim.run_until_finished(30)
sim.close()  # ends the robot code's process
print(sim.console[-3:])
```
`Simulation(config, program=None, field=None, seed=0, noise=None, start=Pose(0, 0, 0), believed_start=None, battery_soc=1.0, localizer=None, input_source=None, record=True, echo=print, walls=True, drawings=True)` has `start(mode)`, `run_for(seconds)`, `run_until_finished(max_seconds)` and `close()`, and exposes `robot`, `sensors`, `arena`, `world`, `recorder`, `console`, `lcd`, `reported_pose` and `estimated_pose`. `drawings=False` is for runs nobody watches: what the robot code draws isn't kept, and C++ code isn't asked for it. `battery_soc` is the battery's charge as the run starts, from 0 to 1; `vexsim run --battery` and the app's *Battery charge (%)* set it, in percent.

**The world loop and a robot:**
```python
from vexsim.config import load_robot
from vexsim.physics import PRIORITY_SENSOR, World
from vexsim.physics.robot import Robot

world = World(seed=1)  # 1 ms physics step
robot = world.add_system(Robot(load_robot("examples/robots/full_omni_6m.yaml")))
left, right = robot.group("left"), robot.group("right")
left.set_velocity(left.rated_speed)  # motor shaft rad/s; positive = wheels forward
right.set_velocity(0.5 * right.rated_speed)
world.every(100, lambda w: print(round(w.time, 1), robot.pose), priority=PRIORITY_SENSOR)
world.run_for(1.0)
print(robot.body_velocity, robot.contacts.normal)
```

**Which physics step** a robot takes ([Python or compiled](#the-physics-step-python-or-compiled)) is `VEXSIM_STEP`'s to say, or the script's:
```python
from vexsim.physics import compiled

with compiled.use("python"):  # or "compiled", or "check": both, compared at every step
    robot = Robot(load_robot("examples/robots/full_omni_6m.yaml"))
    robot.run(0.5)  # a robot keeps the step it takes first
print(robot.step_name)  # python
print(compiled.describe())  # (True, "the compiled step, ...") where there is one
```

**Sensors and your own localizer** (readings in PROS units):
```python
from vexsim.algorithms.localization import Pose, baseline_localizers
from vexsim.config import load_robot
from vexsim.devices.suite import SensorSuite
from vexsim.physics import World
from vexsim.physics.robot import Robot

config = load_robot("examples/robots/full_omni_6m.yaml")
world = World(seed=1)
robot = world.add_system(Robot(config))
sensors = SensorSuite(robot, world.rng).attach(world)  # attach after the robot
world.run_for(2.1)  # the IMU calibrates; keep still
odom = baseline_localizers(config)[-1]  # tracking wheels + IMU
odom.reset(Pose(0, 0, 0), sensors.frame(world.time))
world.every(10, lambda w: odom.update(sensors.frame(w.time)), priority=1)
robot.group("left").set_velocity(40)
robot.group("right").set_velocity(30)
world.run_for(2.0)
print(odom.pose, Pose.from_si(robot.pose))
```

**A single motor on a test rig:**
```python
from vexsim.physics import BrakeMode, PowerSystem, V5Motor, World
from vexsim.physics.rig import ShaftRig

world = World()
power = PowerSystem()  # V5 battery + brain power distribution
motor = V5Motor("blue")
power.attach(motor)
rig = world.add_system(ShaftRig(motor, load_inertia_kgm2=1e-3))
motor.brake_mode = BrakeMode.HOLD
world.every(10, lambda w: motor.set_velocity(50.0 if w.time < 1 else 0.0))
world.run_for(2.0)
print(rig.omega, motor.current, motor.temperature_c, power.bus_voltage)
```

**Benchmarks and calibration:**
```python
from vexsim.bench.runner import run_bench

result = run_bench("examples/scenarios/pose_approach.yaml", seeds=[0, 1, 2], workers=1)
print(result.combos(), result.rows[0]["final_error_in"])
```
`vexsim.calibration.log.RobotLog.read(path)`, `vexsim.calibration.fit.fit(config, log, parameters)` and `compare(config, log, overrides)` do what `vexsim calibrate` does with a log; for a session, `vexsim.calibration.session_fit.calibrate(config, Session.open(folder), field, workers=4)` (`Session` from `vexsim.calibration.session`) returns each step's values, the calibrated config and the held-out run, and `vexsim.calibration.report.write_report` and `apply_changes` write the report and the robot YAML. Call them under `if __name__ == "__main__":`, as with any code that runs worker processes.

---

## 15. Module reference: what each part does
```
vexsim/
  cli/, __main__.py     the `vexsim` command
  units.py, v5.py       unit conversions; V5 hardware constants
  config/               robot and field schemas, YAML loading, validation, summaries
  core/                 clock, event scheduler, random streams
  physics/              the world loop and every physical model
  devices/              simulated sensors and motor encoders
  algorithms/           localization (odometry, GPS) and control (PID, motions, paths)
  api/                  the Python robot-program API
  runtime/              simulations, competition phases, programs, telemetry
  bridge/               PROS 4 C++ code in the loop: build, host process, shim
  bench/                Monte-Carlo benchmarks and reports
  calibration/          robot logs, the calibration routine and session, replays, fitting
  viz/                  the live viewer and every plot
  app/                  the services behind the browser app: run specs, the workspace, jobs, live runs
  ui/                   the browser app: its server, its messages, and the built page
```

### Top level
| Module | What it does |
|---|---|
| `cli/` | Every `vexsim` command: parses arguments, loads configs, wires the pieces below together, and prints results. A module a group of commands, each with its part of the parser: `analysis` (validate-config, motor-curves, drift, odometry), `running` (run, plot, replay), `projects` (build, doctor, routines, route), `bench`, `sweeps` (sweep), `calibration` (calibration, logger), `calibrate` (calibrate, calibration-routine) and `app` (ui, shortcut, vscode). `parser.py` puts the parser together (`build_parser`) and has `main(argv)`, which returns the exit code; both are imported from `vexsim.cli`. |
| `__main__.py` | Makes `python -m vexsim` work. |
| `units.py` | Conversions between VEX units and SI (`in_to_m`, `rpm_to_rad_s`, `mv_to_v`, ...). The simulator computes in SI and converts only at its boundaries. |
| `v5.py` | V5 constants: 21 smart ports, cartridge speeds (100/200/600 rpm, and the 5.5 W motor's 200), ±12000 mV, 11 W and 5.5 W per motor, the 88 W motor budget, the 18 in starting size. |
| `geometry.py` | Robot shapes: `Outline`, the union of rectangles, circles and polygons. Its outside edge exactly (segments and arcs, holes included), inside tests, signed distances, the contacts of discs (`discs`: a circle in a notch touches both sides), how far it reaches, bounds, area and moments (Green's theorem), overlap with a convex polygon, and loops to draw. `polygon_problem` says what's wrong with an outline. |
| `mcllog.py` | MCL logs as 1239E's code writes them: `parse` reads the updates (each sensor's reading and ray, the particles, the time, the estimate and its spread; a particle line of NaNs, as the six-bar program on FBLib writes, is none, and a last line cut off is left out), `MclLog` gives a log's path to follow (each estimate with its own time, told by the chassis's pose logged with it where the log has one, else by the rays), its summary, and each update as drawings. |
| `mclstats.py` | The MCL review's numbers over 1239E's MCL logs (`vexsim mcl-stats`): `stats` pools the logs' sensor readings and filter updates (a parked robot's readings once), and `TeamMap` casts their rays on the team's map as its MCL does (walls, wall stacks, loaders, the bases, the pins and the pole, with what's scored or picked up) to find the readings it can't explain; the readings by confidence, and each sensor's delay behind the tracking wheel from dead-reckoned runs off a bare wall. A log without the odometry step (the six-bar program on FBLib's, NaN there) has no jitter, lag or delay. |
| `mcltruth.py` | A simulated run's MCL log against where its robot really was (`vexsim mcl-stats --truth`): `find_start` works out when the log's clock started on the run's telemetry, from the pose the robot's code had in each, and `against_truth` scores the log's used readings from both poses. |
| `workers.py` | `process_pool`: worker processes for the benchmark, the calibration fit and sweeps, each of which exits when the process that made the pool ends (a cancelled job's workers don't go on simulating for nobody). `run_jobs` runs a benchmark's or a sweep's trials in them: one that kills its process is told from those beside it, which still run, and Ctrl+C waits only for those under way. |

### `config/`: robot and field configs
| Module | What it does |
|---|---|
| `robot.py` | The robot YAML schema (pydantic): `RobotConfig`, with `BodyConfig` (a `footprint_in`, or a `shape` of `RectPart`, `CirclePart` and `OutlinePart`; `body.outline` is its `Outline`), `DrivetrainConfig` (`WheelConfig`, `GearGroupConfig`), `MechanismConfig`, and the sensor configs (`ImuConfig`, `RotationConfig` with `TrackingWheelConfig`, `DistanceConfig`, `GpsConfig`). Per-field rules (port ranges, positive sizes) and `ratio_value("36:48")`. |
| `field.py` | The field YAML schema: `FieldConfig`, `ObstacleConfig`, `PieceConfig`, and `check_field` (elements inside the walls, overlapping pieces). |
| `checks.py` | Cross-field robot checks (`check_robot`): ports, footprint (or shape) containment, tipping, gearing, drivetrain layout, strafing ability, motor budget, overrides. |
| `loader.py` | `load_robot` and `load_field` (raise on errors), and `validate_robot` and `validate_field` (return a report), from a file or a mapping. |
| `yaml_io.py` | A strict YAML loader: `36:48` stays text instead of becoming the base-60 number 2208, and duplicate keys are errors. |
| `issues.py` | `ConfigIssue`, `ValidationReport` and `ConfigError`: problems with a location, a severity and a message, with "did you mean" suggestions. |
| `summary.py` | The human-readable summary `validate-config` prints (ASCII only, for Windows consoles). |

### `core/`: simulation infrastructure
| Module | What it does |
|---|---|
| `clock.py` | `SimClock`: time as integer microseconds, so long runs never drift. |
| `events.py` | `EventScheduler`: timed and periodic callbacks, fired in order of time, priority, then registration. |
| `rng.py` | `RngStreams`: independent named random streams from one seed (`world.rng.stream("sensor.imu.10")`), hashed with BLAKE2 so they match in every process. |

### `physics/`: the models
| Module | What it does |
|---|---|
| `world.py` | `World`: the fixed-step loop. Each tick fires the due events (`every`, `after`), steps every physics system (`add_system`), and advances the clock; `run_for`, `run_until`. Priorities `PRIORITY_SENSOR`, `PRIORITY_CONTROL`, `PRIORITY_RECORD`. |
| `motor.py` | `V5Motor`: the 11 W motor. The electrical model, the firmware's velocity, position and hold loops, voltage mode, brake modes, the current limit, thermal derating and power draw. `MotorSpec`, `BrakeMode`, `ControlMode`. |
| `thermal.py` | `MotorThermal`: the two-node (winding, housing) heat model and the firmware's current derating steps. |
| `battery.py` | `Battery`: open-circuit voltage against charge, internal resistance, charge counting. |
| `power.py` | `PowerSystem`: sums every motor's draw into battery current, sags the bus voltage, and shares a 20 A budget beyond 8 motors. `IdealSupply` for tests and rigs. |
| `wheel.py` | Wheel-ground contact: `OmniWheelSpec`, `TractionWheelSpec`, `MecanumWheelSpec`; smoothed Coulomb friction on three channels; the traction friction circle. |
| `chassis.py` | `NormalLoads`: each wheel's share of the weight, with weight transfer under acceleration and turning, drop-center rocking and lift-off. |
| `robot.py` | `Robot`: the drivetrain built from a config. Gear groups (`DriveGroup`), wheels, chassis, mechanisms and power; the implicit integrator (`_step_python`: the model's step); the pose, velocities and contacts; wall and obstacle contacts. `advance` takes the compiled step where there is one. |
| `compiled/` | The step in C, for the robots it can take. `step.c`: a copy of the Python step's arithmetic. `layout.py`: where each of a robot's numbers lives in its block of doubles (`step_layout.h` is written from it). `lib.py`: the library found in the build cache or built there, loaded, checked. `views.py`: the robot's motors, battery and mechanisms as views of the block. `step.py`: `Compiled`, a robot's compiled step, and `engage`, which gives a robot one at its first step. `check.py`: the library's own check. `modes.py`: `VEXSIM_STEP`, `use`, the tolerance. |
| `kinematics.py` | `DriveKinematics`: which gear-group speeds produce a body motion (forward, sideways, turn), for any drivetrain; whether it can strafe; top speeds. |
| `mechanism.py` | `Mechanism`: a lift, intake or arm: its motors through a ratio, inertia, load, friction and hard stops. |
| `field.py` | `Walls` and `FieldSpec`: the perimeter. Footprint corners past a wall (and a shape's round edges' furthest points) are resolved with impulses (bounce, wall friction), then pushed back inside. `robot_impulses` is shared with obstacles. |
| `arena.py` | `Arena`: game elements. Robot contacts with solid obstacles, by footprint or by shape; pieces (`Pieces`) sliding, bouncing and being pushed; ray casts for sensors (`ray`, with a beam height). `Shape` is a rectangle or a circle. |
| `starts.py` | `start_blocked`: what a robot would start on top of (solid elements, or the walls), said before a run or a benchmark. |
| `params.py` | `PhysicsParams` and `resolve_params`: every parameter group with the config's `overrides` applied; `check_overrides` validates the keys. |
| `rig.py` | `ShaftRig` (a motor driving an inertia), and the dynamometer behind `motor-curves` (`torque_speed_curve`, `free_speed`, `hold_speed`). |

### `devices/`: simulated sensors
| Module | What it does |
|---|---|
| `devices.py` | One class per device: `MotorDevice` (encoder counts, velocity, current, ...), `RotationDevice` (a tracking wheel's true travel, with diameter, mounting and scrub errors), `ImuDevice` (gyro bias, noise, scale error, calibration), `DistanceDevice` (a ray to walls and elements), `GpsDevice` (fixes from the code strip, its gyro between fixes). Each samples the physics on its period and publishes after its latency. `ray_to_walls`. |
| `specs.py` | Timing and error parameters per sensor type. `sensor_spec(kind, preset, overrides)` combines [presets](docs/sensor-presets.md) with explicit settings. |
| `suite.py` | `SensorSuite`: one device per port from the config (motors included), wired into the world; `frame(time)` collects every reading. |
| `frame.py` | `SensorFrame` and the reading types: what robot code sees, in PROS units and sign conventions. |

### `algorithms/`: localization and control
| Module | What it does |
|---|---|
| `localization/base.py` | `Pose` (in, deg CCW; `from_si`, `distance_to`, `heading_error`) and the `Localizer` interface (`reset`, `update`). |
| `localization/odometry.py` | `ArcOdometry`, the arc method LemLib uses, over `RotationTracker`s (tracking wheels) or `MotorTracker`s (drive encoders), with heading from an IMU or two parallel wheels. |
| `localization/gps.py` | `GpsCorrected`: odometry pulled toward GPS fixes by a complementary filter, with latency compensation. |
| `localization/baselines.py` | `baseline_localizers(config)`: every baseline the robot's sensors support, best last. |
| `localization/runner.py` | `run_odometry`: the scripted drives (`gentle`, `aggressive`) behind `vexsim odometry`. |
| `control/base.py` | `DriveCommand` (volts or wheel speeds), `ChassisGeometry`, and the `Controller` interface. |
| `control/pid.py` | `PID` (with an integral zone, and an integral reset when the error changes sign) and LemLib-style `ExitCondition`s. |
| `control/profiles.py` | `TrapezoidProfile` and `SCurveProfile`: 1-D motion profiles. |
| `control/motions.py` | `TurnToHeading`, `MoveToPoint`, `Boomerang` (moveToPose) and `ProfiledDrive`, with LemLib-like gains. |
| `control/paths.py` | `PurePursuit`, `Ramsete`, and path tools: `spline` (Catmull-Rom), `densify`, `smooth`, `generate_trajectory`. |

### `api/`: Python robot programs
| Module | What it does |
|---|---|
| `__init__.py` | `delay(ms)`, what programs yield to wait. |
| `devices.py` | PROS-style `Motor`, `MotorGroup`, `Imu`, `Rotation`, `Distance`, `Gps` and `Controller`, backed by the simulated devices. |
| `drive.py` | `Drive`: forward, strafe and turn for any drivetrain, from its kinematics. |
| `chassis.py` | `Chassis`: LemLib-style motions as generators, tank and arcade drive, and its own odometry. `run` tells the simulation's `motions` of each one: its name, its target, and how it ended. |

### `runtime/`: running programs
| Module | What it does |
|---|---|
| `simulation.py` | `Simulation`: the world, robot, arena, sensors, a localizer, a program, inputs and telemetry, with the competition phases (`MODES`). `Bot` (what programs receive: `setting`, `motion_started`, `motion_ended` and `sensor_use` among its calls), `ScriptedInput` (`--input`), and the default `initialize` and `opcontrol`. |
| `program.py` | `load_program`, and the coroutine runner that turns generator functions into competition phases. |
| `recorder.py` | `Recorder`: the 10 ms telemetry log, and `pose_error` (the estimate against the truth). `Log` reads a CSV back for plots and replays. |
| `drawing.py` | What robot code draws on the field: `Drawings` (layers of shapes, from `vexsim::draw_*` commands or `bot.draw`, a `Pen`). `packed` is how layers travel to the page and into a recording: a run of points of one color and size (a cloud of particles) as one `points` shape, less than half the bytes. |
| `follow.py` | `PathFollower`: the virtual driver of `--follow`, which drives along a logged path through the program's sticks and drive curve (`ExpoCurve`, LemLib's, inverted). |
| `settings.py` | The settings a program says it reads from its run's environment (`vexsim::setting`, `bot.setting`): `Settings` (a simulation's `settings`), each `Setting` with the value the code has for it; `remember` and `recall` keep what a program said the last time it ran, by its path, for the app's form of them. |
| `motions.py` | `MotionLog` (a simulation's `motions`): the motions robot code reports (`vexsim::motion_started`, `motion_ended`; a Python program's chassis through `begin`, and its own with `bot.motion_started`), each with the true and estimated pose and the true speed when it ended, so its real error to its target is known beside the one the code believed (`Motion.row`); and each competition period's time and distance to the perimeter (`Period.row`). `motion_lines` and `period_line` print them; `run_to_the_end` runs a simulation until its program is done and its last motion has ended. |

### `bridge/`: PROS 4 C++ code in the loop
| Module | What it does |
|---|---|
| `build.py` | `vexsim build`: finds g++ (`find_toolchain`), stages the project without the PROS SDK, compiles incrementally with dependency tracking, embeds `static/` for `ASSET()`, builds the shared runtime, and links `robot_host`. Reads the templates in `project.pros`. One build of a thing at a time (`building`, a lock file in its cache folder): a second build of the same project, in another process, waits for the first and finds its work done. |
| `lemlib.py` | Finds the project's LemLib version, fetches and caches its source, and compiles it once per version; detects edited LemLib headers. |
| `host.py` | `RobotHost`: starts `robot_host` and speaks its line protocol over pipes. Readings and `RUN <time>` go in; motor commands, console text, LCD lines, the reported pose and the next wake-up time come out. |
| `program.py` | `CppProgram`: a built project as a simulation program. It sends readings, applies commands, maps competition modes to status bits, and sets `VEXSIM_SEED`, `VEXSIM_START`, `VEXSIM_ROUTINE`, `VEXSIM_ROUTE` (a route's steps, written to a file for its runner) and `--env` variables. |
| `cpu.py` | What PROS tasks' code takes on a Brain: the `--cpu` options (`config`); a run's profile from what its robot host timed or replayed (`summarize`: periods, costs, responses, and the table of costs to replay); that table read back (`read_table`, `charge`) and whether it's of this program (`refusal`, `differences`); and the settings of a benchmark or a sweep compared within a budget (`frontier`, `write_trials`). |
| `routines.py` | A project's autonomous routines (`find_routines`: the no-argument functions in `include/custom/auton.hpp`, read with a small C++ tokenizer, each with the file that defines it and its `setPose` start, LemLib's or FBLib's `setPose({x, y, FBLIB::vexToStdRad(theta)})`), and the switch that runs the one picked (or a route build's route): `rename_header`, force-included in each file that defines routines, renames them with `asm` labels; `switch_source` takes their own names. |
| `functions.py` | The team's functions a route can call (`find_functions`): the `void` functions a route's headers declare that take numbers, `bool`s or enum values, with their parameters' names, types and defaults, how each moves the robot (its `// vexsim:` comment, a `Hint`), and why each other one can't be called; the enums they take (`find_enums`, from the headers and the project headers they include). |
| `runner.py` | Route and routine builds: `find_chassis` finds the project's `lemlib::Chassis` (or `FBLIB::Chassis`, for an FBLib routine) by its declaration; `runner_source` generates a route build's extra file (the headers, `cpp/route/common.cpp` and `lemlib.cpp`, a call wrapper for each function and a table of each enum's values), and `routine_runner_source` a routine build's (`cpp/route/routine.cpp`, with the step markers its copy of the auton file calls); `RouteRecord` reads the runner's console lines (and, for FBLib, the motions FBLib itself reports) into when, and where, each step ended, and FBLib's dry run of a routine into its plan. `library_missing` says why a project's library can't run a route or a routine (an FBLib from before `runRoute()`). |
| `motionlib.py` | vexsim's motion library in a team's project: `project_copy` says whether the project's copy is vexsim's as it is now, an older version nobody has changed, or one the team has changed, and which options its motions have; `stamped` is the three files as an export writes them. |
| `doctor.py` | `vexsim doctor`: toolchain checks, a test build and run, and which physics step the simulator takes. |
| `cpp/include/` | The PROS 4 shim headers robot code compiles against: `api.h`; `pros/*.h(pp)` (motors, IMU, rotation, distance, GPS, rtos, misc, llemu, screen, adi, and stubs for unsimulated devices); `liblvgl/` (LLEMU and the LVGL stand-in); `vexsim/sim.hpp` (`report_pose`, `benchmark_task`, `draw_*`, `set_element`, `sensor_use`, `motion_started`, `run_route`); `vexsim/newlib_compat.h` (newlib extras). |
| `cpp/route/` | The route runner, compiled into route builds, in two parts (`common.cpp`, then `lemlib.cpp`): it reads the steps from the file `VEXSIM_ROUTE` names, makes LemLib's calls, vexsim's own motions' and the team's, and says on the console as each step starts and its call returns, and as each motion starts and ends. `routine.cpp` runs an FBLib routine by its name where the robot's code runs its selected one (`vexsim::run_route()`), saying as each step starts and ends, and with `VEXSIM_ROUTE_PLAN` plans it in place of running it: FBLib's own dry run of it. |
| `logger.py` | vexsim's logger: `logger_files` (its two files, as a project gets them), `add_logger` (`vexsim logger add`), `starts_a_log` (whether a project's code starts a log), and what `src/main.cpp` adds to log: `MAIN_CPP`, as the command prints it, and `MAIN_CPP_LEMLIB`, with LemLib's pose, for the app's *Autonomous check* on a LemLib project. |
| `cpp/logger/` | vexsim's logger, `include/vexsim_log.hpp` and `src/vexsim_log.cpp`: finds the devices on every port, logs them every 10 ms with the code's own poses, numbers and marks, and saves the log to the next numbered file on the SD card or prints it. |
| `cpp/motions/` | vexsim's own motions for a LemLib chassis: `include/vexsim/trajectory.hpp` (plans: an arc, or a smooth path through points, timed on a speed profile within the drive's limits), `include/vexsim/motions.hpp` and `src/vexsim/motions.cpp` (`vexsim::Motions`: `settle`, plus `moveArc` and `ramsete`, followed with a feedforward model of the drive and an LTV regulator or RAMSETE, queued with LemLib's motions). A LemLib project's builds can include them, a route build and the bench's `vexsim_motions` build compile them (unless the project has its own copy), and an export copies them into the project. |
| `cpp/bench_motions/` | The PROS project behind `kind: vexsim_motions`: a LemLib chassis made from what the task says of the robot, following the task's waypoints with `vexsim::Motions::ramsete`. |
| `cpp/runtime/` | The C++ side, linked into every build: `host.cpp` (process setup, the protocol loop, console capture, crash reports; a route build's runner in place of `autonomous()`), `scheduler.cpp` (the lockstep FreeRTOS-style scheduler: tasks, delays, mutexes, notifications, the CPU time tasks take, measured or replayed on a simulated processor, and the tasks the route runner follows: those LemLib starts for its async motions), `devices.cpp` (the PROS device C API over a device table), `lvgl.cpp` (the LVGL stand-in), `usd.cpp` (the `--sd` folder that stands in for the SD card: on Linux the robot host defines `fopen` and `fopen64` itself, on Windows the link wraps them), `defaults/` (empty competition functions, used only when the code has none, like PROS's weak defaults). |

### `bench/`: benchmarks
| Module | What it does |
|---|---|
| `scenario.py` | The scenario YAML schema: tasks, disturbances, randomization and controllers; `load_scenario`. |
| `trial.py` | One trial: builds the robot with the seed's randomization, runs the localizer and controller (or the PROS project), applies disturbances, and records. |
| `placement.py` | Where a seed puts a field's things (`place_field`), what a scenario can't ask of a field (`placement_problems`), what its robot would start on top of (`start_problems`), and a field laid out as a trial's row says it was (`lay_out`), for the app to draw its worst case on. |
| `check.py` | What a scenario asks for that its robot hasn't, each at its key: a parameter to vary (`unknown_params`), a localizer (`localizer_problems`), a disturbance's port (`disturbance_problems`). `trial_problems` is all of it with the layout's and the start's, which a benchmark asks for before its first trial; the app's editor asks as a scenario is typed. |
| `metrics.py` | `score`: the metrics, from a trial's true and estimated poses. |
| `runner.py` | `run_bench`: every seed × localizer × controller in parallel processes (a trial that crashes is a row with its error); the trials summed up; what they ran under and assumed. |
| `motions.py` | `kind: vexsim_motions`: what vexsim's bench project (`bridge/cpp/bench_motions`) is told of the robot, from its config (`robot_options`), and which robots it can drive. |
| `report.py` | `trials.csv`, `summary.csv`, `bench.json`, the charts, and the self-contained `report.html`. |
| `compare.py` | `vexsim bench compare`: two runs' trials paired by seed (`read_run`), checked to be the same trials on both sides; what else the two ran under that differs; each metric's mean difference with its interval, success, and the verdict on the no-regression rules. `compare_runs` is the command's choice of what to compare (the combination named on each side, or each one the two runs share), which the app's *Compare* calls too. |
| `stats.py` | What the comparison rests on: Student's t, a success rate's Wilson interval, McNemar's exact test, and the same for a grid of robots by runs, whose trials aren't independent. |

### `calibration/`: fitting the model to a robot
| Module | What it does |
|---|---|
| `routine.py` | The calibration maneuvers (launch, coast, reverse, strafe, spin, arc) as fixed-voltage steps, scaled to the robot; `drive_tests`: the same maneuvers as a session's driving tests, each from rest, slowed where a field has less room. |
| `cpp.py` | Generates the routine as PROS 4 C++ for one robot config; it logs with vexsim's logger (`bridge/logger.py`). |
| `plan.py` | A session's field plan (`vexsim calibration plan`): each driving test simulated over a spread of the robot's parameters, and a spot found where all those paths stay a margin clear of the walls and elements (an FFT search over positions and headings); the push lane, the spins' spots (with room for how far a slow turn wanders) and the stop comparison's lane; where to put the robot, from two walls; the maps; the program's whole menu. |
| `program.py` | Writes the calibration program into a PROS project (`vexsim calibration program`): the fixed `bridge/cpp/calibration/main.cpp`, and a header with the robot's devices and the plan's tests. |
| `student.py` | `Student`: a simulated student who runs the program in vexsim by what it prints: presses buttons, lays the robot on its side, puts it on its spots, pushes and turns it by hand, covers its distance sensors. Its controller can drop out in a test. |
| `log.py` | `RobotLog`: the robot-log CSV format (2: with a log's `# key: value` lines, marks, and the code's own poses and numbers; 1 reads too), read from a file or cut out of terminal output (`parse_all`: every log in it); `read_head` reads only a log's `# key: value` lines and its columns. |
| `record.py` | `RobotLogger`: writes the same log from a simulation (`--robot-log`, and the app's *Log the robot's sensors*, up to a time limit), named for the run's program (`named`, `program_name`). |
| `replay.py` | Replays a log's commands in the simulator, with ideal sensors and the logged battery voltage, at the log's reading age. |
| `fit.py` | A Levenberg-Marquardt fit of any parameters to a log, each kept where the config stays valid (`search_range`); the battery's resistance from voltage against current; `compare`. `check_parameters` refuses a name it can't fit, and `fittable_parameters` lists those a replay of a robot's log uses (`replayed_groups`), for the quick fit's *Fit another parameter too*. |
| `session.py`, `session_fit.py`, `report.py` | A session's folder and its collected logs; the fit, test by test; its report, and the changes `--apply` writes into the robot's file. |
| `cartridges.py` | Whether the brain counted a log's motors by the config's cartridges, by their voltage and current; and whether a push agrees with the gear ratio and wheels. |
| `sweep_fit.py` | Where the robot was as it turned in the distance sweeps, and each distance sensor's scale and delay, together, from what the sensors read (`locate`). |
| `hardware.py` | `vexsim calibration hardware`: the T1–T10 fits, and what they write. |
| `feedforward.py` | The drive model vexsim's own motions drive with (`DriveModel`: kS, kV, kA, kT, kP and the limits plans keep within): `fit` to a robot log by least squares, or `characterize` a robot config by driving it in the simulator and fitting that. |

### `viz/`: viewer and plots
| Module | What it does |
|---|---|
| `viewer.py` | The pygame viewer: live simulations (`LiveSource`) and log replays (`ReplaySource`), keyboard and gamepad input, the side panel. |
| `motor_curves.py`, `drift.py`, `odometry.py`, `telemetry.py`, `calibration.py` | The plots behind `motor-curves`, `drift`, `odometry`, `plot` and `calibrate`. |

### `app/`: the services behind the browser app
| Module | What it does |
|---|---|
| `routes.py` | Autonomous routes: `read_route` and `check_route` read a route's YAML and check it against its project, robot, field and functions (`check_text` places each issue at its line, for the editor, and reads what it can of a route half typed); `runner_input` writes its steps as the runner reads them; `run_route` runs one headless (the `route` job, `vexsim route run`) and returns where each step ended, and the path driven; `run_json` is that run as `vexsim route run --json` prints it, which the route job returns too (`json_text`, the maker's *Copy JSON*). For the autonomous maker: `new_route_text` (*New route…*) and `mirror_text` (*Mirror*). |
| `runspec.py` | `RunSpec`: everything `vexsim run` takes (a log to follow, `Follow`, a route, a folder for the SD card and the battery's charge, `battery_soc`, included), converted to and from its arguments (`from_args`, `to_args`, `command_line`). `check` loads and checks the files (and warns, through `start_blocked`, when the robot would start on top of a field element), `build` builds a PROS project, and `program_factory` and `simulation_factory` make the program and the simulation. `vexsim run` uses them too. `build_options` (a route's headers and its library, whose runner it's built with) and `build_refusal` (why a run can't start on its build: a step whose function no file defines, a routine it can't switch to) are shared by `build` and the app's build job, so a run from the app is built and checked as `vexsim run` does it. `followed` finds a run's file to follow by the name the app gives it, where the runs are kept. |
| `settings.py` | A program's settings before its first run: `find_settings` runs the program of a run for a moment (headless, until its `initialize()` is over; `asking` leaves out the run's route, routine, log and mode) and keeps what it said, as a run's is kept (`runtime/settings.py`). `settings_job` is that as a job, which the app's server waits for (`UIServer.find_settings`, `POST /api/settings/find`). |
| `launch.py` | Saved runs: the workspace's `.vexsim/launch.yaml`, named run specs the app's *Saved run* list reads and writes (`read_configurations`, `write_configurations`). |
| `workspace.py` | `Workspace`: finds what vexsim can use in a folder, by content (robots, fields, scenarios, Python programs, PROS projects and their routes, inputs, telemetry logs, calibration sessions, robot logs, MCL logs), and refuses paths outside it. A PROS project is one item and its own folders aren't looked into; when the project is the folder itself, what it keeps beside them (`PROJECT_DIRS`) is listed too. A checkout of vexsim itself opened as the workspace leaves out its own package and tests (`OWN_DIRS`: `vexsim bench`'s motions, the test suite's programs), which aren't a team's to run; `VEXSIM_LIST_OWN=1` lists them, as vexsim's own browser tests need. A session's runs and report are the session's, not listed on their own. A Python file is a robot program by what it defines (`initialize`, `autonomous` or `opcontrol`, at its top level), not by text it only holds: a test with a program in a string isn't one. A log a run can follow is `followable`: an MCL log, or a robot log with a pose its code logged (`logtape.how_it_plays`). `path` with `run_file` (for a log to read) takes a run's file by the name the app gives it (`.vexsim/runs/<id>/...`) wherever the runs are kept (`runs.kept_elsewhere`); everything written goes in the workspace. |
| `jobs.py` | `JobManager`: long tasks (builds, analyses, benchmarks, fits, sweeps, route runs, a route over several seeds, a program asked for its settings, the VS Code extension installed; `JOB_KINDS` names each kind's function), each in a process of its own, with their output, progress and the parts of their result that come early (a sweep's finished trials), cancel, and one job at a time per key (a second build of a project joins the first). A build's result has what a run is checked against before it starts: its routines, the route functions it left out, and its notes (`runspec.build_refusal`). |
| `preferences.py` | This computer's settings for builds and runs (the *Build* page's *Toolchain*): the compiler, LemLib's source and version, the physics step and the PROS CLI, each an environment variable vexsim reads (`VARIABLES`). They're kept in `preferences.json` in vexsim's folder for the user (`user_dir`; `VEXSIM_USER_DIR` moves it), each checked before it's saved (`check`). `Preferences` is a server's: it sets them in its own environment as it starts and when they're saved, so every build, job and run it starts inherits them. Those a variable set when it started (`fixed`) win, and a save checks them only for their shape. |
| `results.py` | What the long jobs found, kept in the workspace's `.vexsim/bench/`, `sweeps/`, `calibrations/` and `checks/`: a folder per result with its `result.json` and files; the newest 20 of each kind stay, and any marked kept (`keep_result`: the pages' *Keep*). |
| `sweeps.py` | Sweeps: `.vexsim/sweeps.yaml` (`read_sweeps`, `write_sweeps`), a sweep's trials (`expand`: saved runs × variations × seeds, with placement errors drawn from each seed, the same for every run and variation), one trial run headless and measured (`run_trial`, `measure`: the estimate's error, each step or reported motion, the autonomous period), the trials summed up per run and variation (`summarize`, `summarize_steps`, `summary_lines`), and the sweep as a job (`run_sweep`), which also writes `trials.csv` and `steps.csv`. `try_seeds` is the maker's *The same over several seeds*: a route or a routine as its editor has it, each seed a trial, with nothing kept. A sweep's logs to replay (`follow`): `replays` makes each of its runs once per log, named for both; `as_run` is the sweep as it runs (refused while a run that replays whichever log it's given has none); `replay_seconds` is a time limit that covers the longest log; `trial_count` says how many trials a sweep makes. |
| `benchmarks.py`, `calibrate.py`, `analyze.py` | The *Bench*, *Calibrate* (its quick fit) and *Analyze* pages' jobs: `vexsim bench`, `calibration-routine`, `calibrate`, `motor-curves`, `drift`, `odometry` and `mcl-stats`, returning what their charts draw (and saving their results), with `describe_scenario` (which loads the scenario's robot and field, so one that doesn't load is said before a run), `describe_randomized` and `routine_plan` for what the pages show before a run. `bench_folders` finds the benchmarks run at a terminal in the workspace's folders, and `read_bench_folder` reads one as the page shows a saved one; `compare_benchmarks` is `vexsim bench compare` for the page. |
| `calsession.py` | The *Calibrate* page's session and autonomous check: the jobs that write the program (`program_job`) or the plan alone (`plan_job`), run a practice session with the simulated student (`practice_job`, on a robot made unlike its config by `student.unlike`), collect over USB (`usb_job`, stopped gracefully; `calibration.session.from_usb` runs `$VEXSIM_PROS` or `pros`, and its `name_it` says where to name another: the Toolchain card for the app, `VEXSIM_PROS` or `--command` at a terminal), fit (`fit_job`; `write_session_report` writes the report and a `report.json` for the page, for `vexsim calibrate ROBOT SESSION` too) and check the autonomous (`check_job`; `keep_check` keeps it with the results, for `vexsim calibration check-auton` too); `session_state` (each run's result line, from `run_result`), `collect_logs`, `set_use`, `apply_session` (refused when the config changed since the fit), `program_info` (with another program's code in the way, if there is), the card's logs (`card_state`, and `import_card_logs` to copy them in), vexsim's logger in a project (`logger_state`, `add_project_logger`), the pass marks (`pass_marks`, `save_marks`) and `end_found`, an end read from tape marks. |
| `calhardware.py` | The *Calibrate* page's hardware tests: the job over `calibration/hardware.py` (`hardware_job`, and `keep`, which the command calls too: `report/hardware.json`, and `hardware_report.json`, what the page shows), the session's `tape.yaml` read for the form and written back in place (`read_survey`, `save_survey`), the files that tell the brain's speed (`cpu_profiles`, `localization_logs`), and applying what was found (`apply_hardware`, `apply_field_size`). |
| `logtape.py` | `robot_log_tape`: a robot log of vexsim's logger as a tape to play on the field, its code's first pose (or, for a calibration test, the pose by `odometry` from its spot) with each distance sensor's reading as a ray, the other poses drawn beside it with their paths; a log with no path to play says so (`NothingToPlay`). `how_it_plays` tells from a log's opening lines alone whether it plays, and whether a run can follow it (for a run's *Files*). |
| `chartdata.py`, `jsonsafe.py` | Series for the browser's charts, thinned, and rounded as the commands' CSVs round them (so the *Analyze* page's CSVs are theirs, digit for digit); data made JSON-safe (no NaN, no numpy values). |
| `runfiles.py` | The files a run is made from (`run_files`: its robot, field, route, input and log, a Python program and what it imported, a PROS project's sources, headers and assets) and their sizes and times (`RunFiles.stamp`, `changed`): how *Restart* knows whether to build again, and how a run says its code has changed. |
| `guide.py`, `starter.py` | vexsim's own documents for the *Guide* page (`documents`, `read`, `picture`, from the files beside the package), and the first program *Start here* writes into a folder (`write_starter`). |
| `child.py` | `ChildProcess`: a function run in a new Python process, connected by an authenticated pipe, with its output captured. |
| `session.py`, `worker.py` | A live run. `Session` (in the server) starts a worker process, sends it commands (pause, step, speed, restart, input, stop) and numbers its messages, so a viewer that connects late catches up exactly. The worker runs the simulation at real time × speed (for most of a frame's time at most, so a speed it can't reach still shows 60 frames a second) and sends the scene, about 60 frames a second, the motion overlay, what the robot code draws, when a replay began following its log, and the console. A page that joins in the middle of a run (a reload) is sent the latest of each, so it shows what the others do. Each run's SD card is a fresh folder in its record, unless it names one of the workspace's; asked to (`robot_log`), the worker also logs the robot's sensors as `--robot-log` does (`RobotLogger`, the run's first 10 minutes). A session's runs, restarts too, end at its `seconds` or give up on their program at its `max_seconds`, as `--seconds` and `--max-seconds` do; neither is part of the run's spec. |
| `runs.py` | The run history. `TapeRecorder` writes each run's folder when it ends (`run.json`, the tape with the robot code's drawings, the telemetry, the console, its routine for the *Motions* tab, its code's motions as `--motions` writes them, and the robot log it was asked for); `list_runs`, `read_tape`, `telemetry_columns` and the rest read them back for the server; `list_files` lists what a run left besides its record (its card's files, its robot log), each found as the workspace's list finds it, and `run_file`, `read_reported` and `console_path` serve them; `prune` keeps the newest 50 and the kept ones; `kept_elsewhere` finds a run's file by the name the app gives it (`.vexsim/runs/<id>/...`) where `VEXSIM_RUNS_DIR` keeps the runs, never outside that run's folder; `replay_of` turns a telemetry log into a tape (with no robot, drawn as a stand-in: `frames.stand_in_robot`), and `mcl_tape` an MCL log into one to play beside a run (`logtape.py` does a robot log). |
| `yamledit.py` | The Design view's and the autonomous maker's changes to a config's or a route's text: a `Change` sets a value of any kind (a missing key is added), adds a list item, inserts one before another, moves one (with the comments about it: `flowlist.py` does it for a list in brackets, on one line or several, and for a C++ path's points in `cppedit.py`), removes an item or a key with its lines, or renames a key, each written in place in its neighbours' style with every comment kept (a folded or literal paragraph, `description: >`, stays one, its lines wrapped again). `apply` makes them, and the diagram's numbers (`configs.Edit`), in order. |
| `files.py` | The workspace list's *Duplicate*: `duplicate` copies a file beside itself, never over one, a robot's or field's named as a copy in its own text. |
| `autons.py` | Routes exported into their project (`vexsim route export`, *Export…*): `plan_export` works out the routines (`routine_source`, each step's call as `step_call` writes it) and what they change in `src/vexsim_autons.cpp` and `include/custom/auton.hpp` (`declarations`), and the routes it leaves out; `export` writes the files that change. Both take `update_library`. `convert` writes an FBLib route from before FBLib's routines were C++ into its project's auton file as one (`vexsim route convert`, *Convert…*). |
| `routeplan.py` | What a route's check works out from the plans of vexsim's own motions: `short_timeout`, `merged_points`, and `poses_before`, where the robot is before each step. |
| `newrobot.py` | New robots: `robot_text` writes the commented template (a rectangle on a drive preset), `create` writes it (or a copy of a robot) where no file is, and `preset_changes` puts a preset's drive on a robot: on its base, inside its shape, its motors on free ports. |
| `newfield.py` | New fields (*New field…*): `field_text` writes an empty field (144 × 144 in, its walls only, with how elements are written in comments), `examples` lists vexsim's example fields that load, and `create` writes a new field, empty or a copy of an example under its new name, never over a file. |
| `folders.py` | The folders the app can open (*Open folder…*): `record` keeps each folder vexsim is started on from outside the browser in `folders.json`, beside the settings, and `recent` reads them back (the latest 12 that are still there); `inside` finds the folders inside the one open that vexsim opens as their own (a PROS project with robots, fields, scenarios or saved runs of its own, or a folder with its own `.vexsim`); `openable` is the rule: one of those, by the path the page was given, and no other. |
| `configs.py` | Robot and field configs, and benchmark scenarios, for the editors: `kind_of` tells which a file is by its keys (a robot by its `drivetrain` or its `body`, a scenario by its `task` and `robot`), even when its YAML doesn't read; `check_text` validates YAML text as `validate-config` does (a scenario as `vexsim bench` loads it, and given the file's folder, its robot and field too, looked for inside the workspace, and what a trial would fail on: a parameter no robot has, a localizer or a sensor its robot hasn't) and places each issue at its line and column, with a scenario's YAML as it's written and what its Design view's forms offer (`scenario_choices`: the tasks' controller kinds, the numbers a seed can vary, its robot's localizers and ports); `scenario_summary` says what a scenario runs, and `new_scenario` writes one to start from (never over a file); `patch_text` rewrites numbers in place (or adds a missing key in its mapping's style) using PyYAML's node positions, and refuses values that come through anchors, aliases or merges; `set_overrides` writes a calibration's fitted values under `overrides` the same way; `read_config` and `write_config` keep a file's line endings and byte order mark. |
| `frames.py` | A run as messages: the scene (robot and field), each frame (poses, wheels and their forces, the controller, sensors, motors, mechanisms, pieces, screens, the period's time left) and the active motion's path and target. On a field whose elements the robot code changes, the scene has those off the field as it starts, and each frame which are off it now (`off_field`). A frame also says which distance sensors the robot code's localizer used on its last update, once the code says (`sensor_use`). `preview_of` gives the robot and field before any run, to drag the robot to its start; `stand_in_robot` is the robot drawn with no config (an 18-inch square). |

### `ui/`: the browser app
| Module | What it does |
|---|---|
| `server/` | The FastAPI app behind `vexsim ui`: the workspace, previews, saved runs, live runs, the run history (tapes, telemetry, CSV, replays of logs; a run's files, console and motions: `GET /api/runs/{id}/files`, `/files/{name}`, `/console.txt` and `/motions.json`), where a log to follow starts (`GET /api/logstart`), config editing (robots, fields and scenarios: open, check, patch, save, with a check for changes made on disk; a scenario's check, given its path, looks for its robot and field too; new robots, fields and scenarios, and drive presets), the workspace's files duplicated and deleted (only those it lists, not a project's folder), jobs of every kind with their progress, the results they keep (kept from the cleanup with `PATCH /api/results/{kind}/{id}`; their files: a benchmark's report is served sandboxed), saved sweeps, scenarios, the benchmarks run at a terminal in the workspace's folders (`/api/bench/folders`, `/folder`, `/file`, `/replay`) and two benchmarks compared (`/api/bench/compare`), the calibration routine and calibration sessions (their programs, state, collecting, use, apply, pass marks, ends from tape marks, the plan's maps, a plan's and a report's text files: `/api/calibration/file`), the logs on the brain's card (`/api/calibration/card`) and vexsim's logger in a project (`/api/logger`) over HTTP, robot logs as tapes, this computer's settings for builds and runs (`/api/preferences`), the app itself (the folders it can open, `GET /api/folders`, and `POST /api/folders/open`, which opens only one of those, by the path it gave (422 for any other), and answers 409 while a run or a job is going, when another folder was opened since the request was checked, or a request still being answered after 10 s keeps it from opening; `/api/quit`; the folder's shortcuts, `/api/shortcut`; the VS Code extension's package, `/api/vscode/vexsim.vsix`; where things are kept, `/api/about`), each run's messages over a WebSocket, and the page. `Guard` checks every request's key, Host and Origin, and refuses any Origin but the app's own (`guard.py`). `FolderCheck` (`desktop.py`) refuses a request from a page loaded on a folder that isn't open any more (409), and answers each request on the folder it was checked against. `serve` listens on 127.0.0.1 and prints the link (`serving.py`). The endpoints are in a module a feature (`workspace`, `configs`, `routes`, `runs`, `sessions`, `jobs`, `bench`, `calibration`, `guide`, `preferences`, `desktop`), each a function that adds its own to the app; `app.py`'s `create_app` adds them in order. `state.py` has the server's state (`UIServer`: the folder open, which `open_folder` changes once no run or job is going, its live runs and jobs, the watch on a run's files, this computer's settings as `Preferences` holds them) and `hub.py` fans a run's messages out to the pages watching it. |
| `protocol/` | Every message and request as a pydantic model, in a module a feature (`workspace`, `sessions`, `runs`, `configs`, `routes`, `jobs`, `results`, `calibration`, `preferences`, `desktop`, on `base` and `scene`), all imported from `vexsim.ui.protocol`. `python -m vexsim.ui.protocol frontend/src/protocol.ts` writes them as TypeScript for the page (`typescript.py`); a test fails while that file is stale. `registry.py` lists them in the order they're written, and its `RESPONSES` says what each endpoint answers with (its model, or nothing to check for a file); the tests check every answer they get against it. |
| `window.py` | `vexsim ui --window`: `find_browser` finds a browser with an app mode (or `$VEXSIM_BROWSER`), `open_window` opens the app in it on a profile of its own, else in the default browser. The server knows the app's pages by a WebSocket each holds open (`/api/presence`), and `serve(stop_when_closed=True)` stops once the last one has closed. |
| `shortcut.py` | `vexsim shortcut`: a `Shortcut` runs `vexsim ui FOLDER --window` with this Python; `make` and `remove` put it in, or take it out of, the Start menu and desktop (a `.lnk`, made through the Windows shell), the applications menu (a desktop entry) or `~/Applications` (an app, which carries the `PATH` and vexsim's own variables that are set: `carried`). `places` says where this computer keeps them, for the app's *Shortcuts to this folder…*, and `opens` which folder one there opens, so two folders of one name have one each. |
| `vsix.py` | `vexsim vscode`: `build` packs `vscode/` into a `.vsix` with this version and this Python as the default of its `vexsim.python` setting; `install` installs it with VS Code's command line. |
| `vscode/` | The VS Code extension, in plain JavaScript: `extension.js` runs `vexsim ui FOLDER` for a panel and does what the page asks (open a file at a line, save a file, open a report in the browser); `panel.js` is the panel's page, the app in a frame. The page knows it's in VS Code (`?embed=vscode`; `frontend/src/host.ts`). |
| `static/` | The built page (from `frontend/`, by `npm run build`), shipped with the package, and its icons (from `frontend/scripts/make_icons.py`). |

### Outside the package
| Folder | What it holds |
|---|---|
| `examples/` | robot and field configs, Python and C++ programs, inputs, scenarios, scripts ([the table above](#the-example-files)) |
| `docs/` | deep dives: [models.md](docs/models.md) (every parameter's source, measurement experiments), [conventions.md](docs/conventions.md), [programming.md](docs/programming.md), [cpp.md](docs/cpp.md), [benchmarking.md](docs/benchmarking.md) (a worked 100-seed example), [calibration.md](docs/calibration.md), [calibration_guide.md](docs/calibration_guide.md) (calibrating, step by step, for students), [fblib.md](docs/fblib.md) (a library with its own motions and localization, measured and tuned in vexsim), [sensor-presets.md](docs/sensor-presets.md), [override.md](docs/override.md) (this season's motor limits and field), [hardware.md](docs/hardware.md) (motor timing and heat, and the tests that measure them), [mcl-replay.md](docs/mcl-replay.md) (real robots' logs, replayed); images and an example report |
| `frontend/` | the browser app's source (React and TypeScript, the field drawn on a canvas), its unit tests (`tests/`, Vitest) and its end-to-end tests (`e2e/`, Playwright). `src/App.tsx` is the shell (the header, the workspace list, the page on show); what each feature keeps is a hook in `src/app/` (`useWorkspace`, `useRunForm`, `useRuns`, `useRealLog`, `useEditors`, `useAddress`, `useKeys`), beside the Simulate page (`SimulatePage.tsx`); the other pages are in `src/pages/`, and what they're made of in `src/components/`. The other pages, the editors, the dialogs and the plots each load when they're first used (`src/components/later.tsx`), so the built page's main file stays under the 500 kB `vite build` warns of |
| `tests/` | the test suite, including a C++ test project for the bridge (`tests/cpp/bridge_test`) |
| `PLAN.md` | the design plan and the phase history |

---

## 16. The physics models
This is a summary; [docs/models.md](docs/models.md) gives every parameter's source (VEX, a curve fit, a community report, or an estimate) and how to measure it.

### Motor
- Modeled at the motor core: `I = (V − ke·ω)/R`, clamped to the current limit; torque `kt·I` minus Coulomb and viscous friction; the cartridge multiplies torque by 36, 18 or 6 (red, green, blue). Fitted to VEX's published curve: about 2.1 N·m stall at the 2.5 A limit (red), rated speed held up to about a third of stall torque, about 12.7 W peak.
- The 5.5 W motor is the same model with its own numbers, fitted to what's been measured of it: 0.47 N·m at the 2.5 A limit, 5.0 W at its peak, 200 rpm under velocity commands, 300 rpm free under voltage commands, its drive held to 8 V ([models.md](docs/models.md#v5-smart-motor-55w-the-same-model-its-own-numbers)).
- **Firmware:** `move_velocity` is capped at rated speed and runs a feedforward plus PI loop that can use the full battery voltage, so it holds speed under load. `move_voltage` isn't speed-capped (12 V spins about 13% past rated). Position mode and `HOLD` add a position loop. A zero command stops with the brake mode: `COAST` (windings open), `BRAKE` (shorted: back-EMF braking) or `HOLD`.
- **Heat:** I²R heats a winding node that leaks to the housing, where the temperature sensor is. Above about 55 °C the firmware cuts current to 1/2, 1/4, 1/8, then 0. A stalled motor reaches the first step after about 160 s.

### Battery and power
1100 mAh, 13.5 V full to 11.2 V empty, 0.1 Ω internal resistance. Motors see the bus voltage under the total draw (plus the brain's 0.3 A) from the previous 1 ms step. Beyond 8 motors, each motor's current limit becomes 20 A ÷ N. Regeneration feeds other motors but never charges the battery.

### Wheels
Each wheel has three friction forces, each `coeff · N · tanh(velocity / smoothing)`:
- **grip**, along the wheel's grip direction: it drives the robot (`longitudinal_mu`, `mu` or `grip_mu`);
- **free**, across it: the rollers' resistance (`lateral_mu`, `roller_mu`), or a traction wheel's sideways grip;
- **rolling**: rolling resistance, so a coasting robot slows down.

Omni wheels grip along their rolling direction and roll freely across it, which is why X-drives work. Mecanum wheels grip along their ground rollers' axis (`roller_angle_deg`), so driving one pushes the robot diagonally. Traction wheels share one friction circle between grip and sideways slip, so a scrubbing wheel loses drive traction.

**Why omni robots drift:** a turn needs a sideways force of mass × speed × yaw rate, and only roller friction supplies it, up to `lateral_mu · g` (about 2 m/s²). Past that the robot slides outward, and a fast arc becomes a spiral, while drive-encoder odometry believes it traced the tight circle.

### Chassis and robot dynamics
- Each wheel sits on a stiff spring under a rigid chassis. The loads carry the weight and balance the pitch and roll moments of the ground forces below the CG: weight transfer, drop-center rocking, wheel lift-off.
- The degrees of freedom are the body's forward, sideways and yaw velocities, plus one shaft speed per gear group. Contact velocities are linear in them, and each 1 ms step solves a linearly implicit Euler update, stable even though tire friction is far stiffer than the step. Motor torques are explicit.
- A step of the 6-motor example takes 50 to 85 µs in Python and 2 to 3 µs [compiled](#the-physics-step-python-or-compiled). With its sensors and a program, a whole simulation runs about 10 times faster than real time on the Python step and 50 times on the compiled one, on one core; team 1239E's six-bar program on FBLib, on the game's field, about 3.5 and 4 times (its L_5P, 18 s from the start, in 5.3 and 4.3 s, the command's own start of about 0.6 s included).

### Walls, obstacles, pieces, mechanisms
- **Walls and solid obstacles:** footprint corners inside them are contacts, resolved with impulses: a bounce (`wall_restitution`, none below 5 cm/s) and friction (`wall_friction`); then the robot is moved out. A robot driving into a wall stalls with its wheels slipping, and an angled approach squares it up (a wall reset).
- **A robot with a `shape`** collides by its outside edge: its corners, and each round piece of the edge where it bulges most, against walls and obstacles; obstacle corners inside it; and every piece of its edge that a round goal or a piece reaches into, so something in a notch touches both sides. A shape of one rectangle moves exactly as the same footprint.
- **Pieces** slide with Coulomb ground friction, bounce off walls, obstacles, each other and the robot, and get pushed; a piece pinned against something stops the robot. They don't spin, and robots can't pick them up.
- **Mechanisms:** see [Mechanisms](#mechanisms). Friction is implicit (exact stiction), and hard stops are inelastic.

### Sensors
Every device samples on its period and publishes after its latency, in PROS units. See [sensor presets](docs/sensor-presets.md) for tracking wheel, IMU, distance and GPS options. GPS needs a code strip. Skills runs include one by default and field YAML can set `gps_strip` explicitly. Static errors are drawn once per device.

| Sensor | Default model |
|---|---|
| Motor encoder | 10 ms, 5 ms latency; 1800/900/300 counts per output rev (red/green/blue); velocity noise 0.5% of rated |
| Rotation (tracking wheel) | 10 ms; 0.088° resolution; 0.02° noise; per-wheel diameter error 0.5% and mounting error 0.05 in; scrub 1% of sideways travel; `harsh` adds lift-offs |
| IMU | 10 ms; a 2 s calibration that removes the gyro bias (0.3°/s); 0.05°/s rate noise; per-device scale error 0.5%, not removed by calibration; clockwise-positive |
| Distance | ~30 Hz, 10 ms latency; 20–2000 mm; σ 7.5 mm below 200 mm, 2.5% above; a ray to walls, obstacles (respecting heights) and pieces |
| GPS | 20 ms, 20 ms latency; a fix while the camera sees the code strip 0.3–4 m away, with nothing as high as the strip in the way; σ 5 mm + 4 mm per meter; heading σ 0.3° |

A tracking wheel integrates the true contact velocity at its true mounting point with its true diameter. Localizers only know the configured geometry, so per-device errors show up as odometry error, as on a real robot.

### Localization baselines
| Name | Needs |
|---|---|
| drive encoders | a differential drive |
| drive encoders + IMU | + an IMU |
| tracking wheels + IMU | ≥1 vertical tracking wheel + an IMU |
| tracking wheels (no IMU) | ≥2 vertical tracking wheels |
| tracking wheels + IMU + GPS | tracking wheels + an IMU, and a GPS: odometry pulled toward GPS fixes (time constant 0.5 s), heading from the IMU |

All use the arc method, which is exact for constant-curvature motion. X-drive, mecanum and H-drive robots slide sideways on purpose, so they need tracking wheels.

---

## 17. Limits: what isn't modeled
- Robots don't pick up, carry or score pieces; mechanisms move but touch nothing.
- A robot's outline (its footprint or `shape`) is flat and fixed: it has no height, and doesn't change as mechanisms move.
- There are no other robots: a parked one is an obstacle, and a benchmark's `push` disturbance or a field's `pushes` stand in for a shove.
- The field is flat: no ramps, nothing to climb, no pitch or roll.
- The distance sensor is a ray unless `sensor.distance.beam: cone`, its confidence 63 and its object size 400 unless its settings model them from team 1239E's logs (phase 25), and its object velocity always 0.
- Not simulated: ADI devices (outputs only remember what was written), the optical, vision and AI vision sensors, serial and radio links, the SD card (unless `--sd` names a folder for it, as the app does for every run), and touch input on the brain screen (LVGL runs headless).
- Compute time on the brain is an estimate, and isn't charged [unless you ask](docs/cpp.md#charging). Precompiled ARM libraries other than LemLib can't run.
- Many physics parameters are estimates until you [calibrate](#12-calibrating-to-your-robot). Voltage-mode speed and thermal timing are the least certain; [docs/models.md](docs/models.md#calibrating-against-a-real-robot) lists experiments to measure them.

---

## 18. Developing vexsim
```
pytest          # every test (the C++ bridge tests skip without g++, unless VEXSIM_REQUIRE_CXX is set)
ruff check .    # lint
ruff format .   # format
```
CI (`.github/workflows/ci.yml`) runs on Windows (with MSYS2 g++) and Linux, with Python 3.11 and 3.13: lint, every test with the C++ bridge required (on the compiled physics step with 3.13, on the Python one with 3.11), validation of every example config, and every example command, uploading the plots and telemetry as artifacts. A Linux job runs every test once more with both physics steps, compared at every step. A Linux job checks the browser app: types, unit tests, a fresh build that must match the committed one, and the end-to-end tests. Another, on Windows and Linux, installs the VS Code extension in a real VS Code and opens the app in its panel. Another, on both, fetches [FBLib](docs/fblib.md) (`examples/scripts/fetch_fblib.py`) and runs `tests/test_fblib.py` on it, which plain `pytest` skips: set `VEXSIM_FBLIB_DIR` to a fetched copy to run them yourself.

**The browser app** (`frontend/`, with Node.js 22):
```
cd frontend
npm ci          # once: the exact versions in package-lock.json
npm test        # unit tests (Vitest)
npm run build   # type-check, then build into vexsim/ui/static: commit the result with the source
npm run e2e     # end-to-end, in Chromium (Playwright): starts its own `vexsim ui` on port 8653
                # (and the two after it; VEXSIM_E2E_PORT moves them, for a second checkout),
                # with the Python named by VEXSIM_PYTHON (default `python`)
npm run vscode-test   # the VS Code extension, installed in a VS Code it downloads (on Linux, run
                      # it under xvfb-run); also with VEXSIM_PYTHON
```
`npm run typecheck` checks the VS Code extension (`vexsim/ui/vscode`, plain JavaScript) against VS Code's API too. The icons are drawn by `python scripts/make_icons.py` (with Pillow) into `public/icons`. `tests/analysis.test.ts` builds the *Analyze* page's CSVs and compares them with the commands', byte for byte, from `tests/fixtures/` (each analysis's result and the command's CSV, kept LF by `.gitattributes`): after a change to what the analysis commands write, write them again with `VEXSIM_WRITE_FIXTURES=1 pytest tests/test_analysis_app.py`, from the repository's root.

The tests leave your own settings alone (the *Build* page's *Toolchain*, and the folders vexsim was started on, which *Open folder…* offers): `tests/conftest.py` points `VEXSIM_USER_DIR` at a folder of the tests' own, and the browser tests' servers use theirs (`USER` in `playwright.config.ts`, emptied by `e2e/setup.ts` before they run), as do `npm run vscode-test` and `scripts/pictures.mjs` (which makes the README's pictures of the app): neither adds this repository to your list, and the pictures' server doesn't read your saved *Toolchain* either (it needs g++ on the PATH, or `VEXSIM_CXX`). What would change this computer or stop the tests' server (making a shortcut, installing the extension, *Stop vexsim*), `e2e/shell.spec.ts` answers itself; `tests/test_desktop.py` and `tests/test_folders.py` test the server's side. The browser tests' servers inherit the environment `npm run e2e` runs in, so where it sets `VEXSIM_CXX`, `VEXSIM_STEP`, `VEXSIM_LEMLIB_SOURCE`, `VEXSIM_LEMLIB_VERSION` or `VEXSIM_PROS`, the *Toolchain* card's test is skipped, and says which.

The page is checked for accessibility as it's tested. `e2e/a11y.spec.ts` audits every page with axe-core, in the light theme and the dark one: a serious or critical finding (text that's hard to read, a control with no name, a role used wrongly) fails it, and so does an outline out of order: a page with no heading or two, a level skipped, a landmark there twice. It also walks the keyboard's way to *Run*, stop by stop. `tests/contrast.test.ts` computes the contrast of every text color in `src/styles.css` against every surface. So a new color for text goes in as one of the text tokens (`--text-*`, `--link`, `--bad-text`, `--good-text`, `--warning-text`), never as a series or status color (those are for marks and fills); a new row of tabs, toolbar or list takes `useRoving` (`src/roving.ts`), which makes it one stop for Tab; and a new box that scrolls takes `useScrollFocus` (`src/scrollfocus.ts`).
Two variables are for finding what's wrong in the app's own machinery: `VEXSIM_UI_GRACE_S`, the seconds a `vexsim ui --window` (or `--stop-when-closed`) waits after its last page closes before it stops (10; a reload is no close), and `VEXSIM_CHILD_DUMP_S=N`, which has a run's or a job's worker process that hasn't sent a message in N seconds print where each of its threads is, for finding where one is stuck.

To work on the page with live reloading, run `vexsim ui --dev --no-browser` (on the default port, 8642) and open the link it prints once, for its cookie; then run `npm run dev` and open http://127.0.0.1:5173. Messages are defined once, in `vexsim/ui/protocol/` (a new model goes in its feature's module, in `registry.py`'s `MODELS` and in `__init__.py`): after changing them, run `python -m vexsim.ui.protocol frontend/src/protocol.ts`. The registry also says what each endpoint answers with (`RESPONSES`): a new endpoint goes in there, and a test fails until it does. The server doesn't check its answers as it runs (a recording is megabytes); the tests do, for it: every answer a test gets from the server, and every message of a live run, is checked against its model (`tests/conftest.py`), whatever the test itself looks at. With `VEXSIM_REQUIRE_ANSWERS=1`, as in CI, a run of all the tests also fails if there's an endpoint none of them got an answer from.

**The physics step is written twice.** The model is the Python: `Robot._step_python`, `V5Motor.update`, `MotorThermal`, `Mechanism.advance`, the contact functions in `wheel.py`, `NormalLoads`, `PowerSystem.end_step` and `Battery`. `vexsim/physics/compiled/step.c` is a copy of their arithmetic, function for function, each naming the one it copies. A change to the physics is made in the Python first, then there:
- *A change to an expression:* the same change in the C function of the same name, the operations in the same order.
- *A new number* (a motor's, a mechanism's, the robot's): its name in the table in `compiled/layout.py`; `python -m vexsim.physics.compiled` to write `step_layout.h` again; if a program can read or set it, its property in `compiled/views.py`; if it's a constant, its line in `Compiled.refresh` (`compiled/step.py`).
- *Then:* `pytest tests/test_step.py` steps every example robot both ways from the same states and runs whole scenarios both ways; `VEXSIM_STEP=check pytest` runs every test with both steps, compared at each step. Both fail on a change made in one copy only, and name the number that differs. The tolerance is one part in 10⁹ for a step and a nanometre for a run ([PLAN.md](PLAN.md), section 18): if a change can't keep to it, the copy is wrong, not the tolerance.
- What isn't in the C stays as it was: walls, game elements and pieces, the sensors, any supply that isn't the stock battery. A robot the C can't take (a subclass of `Robot` or `V5Motor`, more than 13 gear groups) steps in Python without a word.

**Adding to vexsim:**
- *A model parameter:* add a field to the spec dataclass (`MotorSpec`, `OmniWheelSpec`, ...). It becomes an override key automatically. Document its source in `docs/models.md`. A parameter the step itself reads (a motor's, a wheel's, the battery's) also goes to the compiled step: see above.
- *A sensor type:* a config class in `config/robot.py`, a spec in `devices/specs.py` (in every preset), a device in `devices/devices.py`, the suite in `devices/suite.py`; for C++, the shim header, `runtime/devices.cpp`, and a reading line in `bridge/program.py`.
- *A PROS function:* declare it in the shim header under `vexsim/bridge/cpp/include/pros/`, implement it in `runtime/devices.cpp` or `scheduler.cpp`, and exercise it in `tests/cpp/bridge_test`.
- *A benchmark task or controller:* `bench/scenario.py` (the schema and `CONTROLLER_KINDS`) and `bench/trial.py`.
- *A long task for the browser app:* a function in `app/jobs.py` (`JOB_KINDS`), which runs in its own process and reports through its connection.
