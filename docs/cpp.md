# Running PROS 4 C++ code

vexsim compiles your PROS 4 project for your PC and runs it against the simulated robot. You don't edit the project, and the source is the same code you upload to the V5:

```
vexsim run examples/robots/full_omni_6m.yaml --program examples/pros_projects/minimal_pros4 --start 0,0,90
```
![The example PROS project driving a square](img/cpp_square.png)

The example project's `autonomous()` drives a 24 in square using its own tracking-wheel odometry. Green is the true path. Blue is the pose the code reports.

LemLib projects work too: vexsim builds LemLib from source (see [LemLib](#lemlib)).

## Setup (once)
**Windows:** install MSYS2's MinGW-w64 g++ (the UCRT64 toolchain).
1. Install MSYS2 from https://www.msys2.org into the default folder, `C:\msys64`.
2. In the "MSYS2 UCRT64" terminal, run `pacman -S --needed mingw-w64-ucrt-x86_64-gcc`.
3. Add `C:\msys64\ucrt64\bin` to your PATH, or set `VEXSIM_CXX` to the full path of `g++.exe`. vexsim also finds MSYS2 on its own in `msys64` or `msys2` at the top of any drive (for example `D:\msys2\ucrt64\bin`).

**Linux:** g++ 11 or newer (`sudo apt install g++`). **macOS:** Homebrew's g++, with `VEXSIM_CXX=g++-14` (or whatever version you install).

**In the app** (`vexsim ui`), the *Build* page's *Toolchain* sets these for it: *Compiler* is `VEXSIM_CXX`, *LemLib source* is `VEXSIM_LEMLIB_SOURCE` ([below](#lemlib)), and *LemLib version* is `VEXSIM_LEMLIB_VERSION`, for a project whose `project.pros` doesn't say which. Saved once, they're the app's for every folder, however it's opened; a variable set before vexsim started wins, and the commands at a terminal read only the variables. *Check the compiler*, on the same page, is `vexsim doctor`.

Then check everything works:
```
vexsim doctor
```
```
[ ok ] compiler   /usr/bin/g++
                  g++ 13.3.0, target x86_64-linux-gnu, thread model posix
[ ok ] build      test program compiled and linked in 2.0 s
[ ok ] run        tasks, delays and mutexes run in lockstep with simulated time
```
On Windows the compiler line shows `C:\msys64\ucrt64\bin\g++.exe` and target `x86_64-w64-mingw32`.

## Build and run
```
vexsim build path/to/project                      # compile only
vexsim run ROBOT.yaml --program path/to/project   # build if needed, then open the viewer
vexsim run ROBOT.yaml --program path/to/project --mode driver    # drive it: keyboard or gamepad
vexsim run ROBOT.yaml --program path/to/project --headless --record run.csv --screenshot end.png
```
- **Builds are incremental.** Only sources whose code or included headers changed are recompiled. The first build also compiles vexsim's runtime once, which takes a few seconds.
- **Your project is never modified.** Build output goes to `%LOCALAPPDATA%\vexsim\build` on Windows, or `~/.cache/vexsim/build` elsewhere (set `VEXSIM_CACHE_DIR` to change it). `vexsim build --debug` compiles without optimization, for a debugger.
- **The PROS SDK in your project is skipped.** `include/api.h`, `include/pros/`, `include/liblvgl/`, `include/display/` and `firmware/` are replaced by vexsim's PROS 4 shim, and so is every header a template lists as its own in `project.pros` (except LemLib headers you edited: see [LemLib](#lemlib)). Your own headers and sources are used as they are.
- **Includes work as in PROS.** A source in `src/<folder>/` can include a header in `include/<folder>/` by its bare name, as PROS's makefile allows.
- **The robot config must match your ports.** If the code uses a device on a port where the robot YAML has something else, the call fails with `errno = ENODEV`, as on a robot with a missing device, and the console says what's wrong:
  ```
  vexsim: port 7: the code uses a motor here, but the robot config has nothing on this port (calls fail with errno ENODEV)
  ```
- **The default mode for a PROS project is `autonomous`.**

| `--mode` | What field control does | `competition::get_status()` |
|---|---|---|
| `autonomous` | `initialize` (disabled), then `autonomous`: like a competition switch | connected |
| `driver` | `initialize`, then `opcontrol`: like a robot with no field connection | not connected |
| `match` | `initialize` (disabled), 15 s `autonomous`, 105 s `opcontrol`, then `disabled` | field control |
| `skills` | `initialize` (disabled), 60 s `autonomous`, then `disabled` | field control |

**From Python**
```python
from vexsim.algorithms.localization import Pose
from vexsim.bridge import CppProgram
from vexsim.config import load_robot
from vexsim.runtime.simulation import Simulation

program = CppProgram.from_project("path/to/project")  # builds incrementally
sim = Simulation(load_robot("robot.yaml"), program=program, start=Pose(0, 0, 90))
sim.start("autonomous")
sim.run_until_finished(30)
sim.close()  # ends the robot code's process
print(sim.console, sim.estimated_pose, Pose.from_si(sim.robot.pose))
```
**Environment variables.** `vexsim run --env KEY=VALUE` (repeatable), or `CppProgram(..., env={"AUTON": "left"})`, passes environment variables your code can read with `getenv()`. Nobody taps the simulated brain screen, so this is how to pick an autonomous routine. `VEXSIM_SEED` is always set to the simulation's seed: seed your own random numbers with it and a run repeats exactly.
```cpp
#ifdef VEXSIM
if (const char* name = std::getenv("AUTON")) selected = find_routine(name);
#endif
```

**How well does your odometry do?** After a headless run, `vexsim run` compares the pose your code reports (LemLib's, or `report_pose`) with the true one, over the periods in which the code ran the robot (autonomous; in `driver` mode, driver control; in a `match`, both):
```
  the robot code's pose vs. the true one during autonomous: mean 1.66 in, max 7.00 in (at 7.3 s), final 1.78 in; heading mean 0.53, max 4.3 deg
```
In the app, the line under a recorded run's timeline says the same ([README, section 7](../README.md#7-the-browser-app-vexsim-ui)).

## LemLib
```
vexsim run examples/robots/lemlib_example.yaml --program examples/pros_projects/lemlib_template --start 0,0,90
```
![LemLib's example program in the simulator](img/lemlib_template.png)

`examples/pros_projects/lemlib_template` is LemLib's own example program, unchanged except for one `moveToPoint` back to the start. Its autonomous runs `moveToPose`, `turnToPoint`, `turnToHeading` and `follow` along `static/example.txt`. `examples/robots/lemlib_example.yaml` describes the robot that program configures.

- **LemLib is built from source.** The LemLib template installs LemLib precompiled for the V5's ARM CPU, which can't run on a PC. `vexsim build` reads LemLib's version from `project.pros` and fetches that release's source from GitHub (with git, or as a zip). It then compiles it once per version and compiler, with LemLib's own headers replacing the template's copies. Offline, point `VEXSIM_LEMLIB_SOURCE` at a LemLib checkout (in the app, *LemLib source* under *Toolchain* on the *Build* page). LemLib 0.5.x (for PROS 4) is tested.
- **`ASSET()` paths work.** Every file in `static/` is embedded under the name LemLib's `ASSET()` expects: `static/example.txt` is `ASSET(example_txt)`.
- **LemLib's pose shows up on its own.** Once `chassis.calibrate()` starts LemLib's odometry, the viewer's blue estimate and telemetry's `est_*` columns show LemLib's pose, with no `report_pose` call needed.
- **Start pose:** LemLib's (0, 0, 0) faces +y, so start the simulated robot with `--start 0,0,90`. Otherwise LemLib thinks it faces 90° away from where it really does. In general, `chassis.setPose(x, y, theta)` is `--start x,y,(90 - theta)`. Start the simulated robot there: code that resets its pose from sensors (wall resets, a particle filter) corrects LemLib to wherever the simulated robot really is, so a wrong `--start` looks like `setPose` being ignored.
- **Edited LemLib headers work as on the robot.** Some teams change their copy of a LemLib header, say to make `PID`'s gains public. On the robot their code compiles against the edited header and links the unchanged precompiled library. vexsim does the same: if the project has a complete copy of `include/lemlib/` (or `include/fmt/`) that differs from that LemLib release's, its code compiles against its own copy, the library is built from LemLib's source, and the build notes which headers differ. The edits must keep class layouts the same (access and `const` changes are fine; new or reordered data members are not), as on the robot.

## Measuring and replaying PROS CPU time

`--cpu measure` times what each task's code takes on this computer, estimates what that is on a Brain, and saves it if asked. `--cpu charge` replays what was saved, so that the code takes that long in the simulation.

```sh
vexsim run examples/robots/1239e_six_bar_cad.yaml --program examples/pros_projects/1239e_six_bar_fblib --headless --cpu measure --cpu-out cpu.json
vexsim run examples/robots/1239e_six_bar_cad.yaml --program examples/pros_projects/1239e_six_bar_fblib --headless --cpu charge --cpu-costs cpu.json
```

### Measuring

Measuring never changes the run. It times *slices*: a slice is the work a task does between two waits (`delay`, `delay_until`, a notification, `join`). Giving way to a task of a higher priority, or waiting for a mutex, doesn't end one. Each is timed on its thread's own clock, which stops while another program has the processor, and what the timing itself takes is left out. Tasks that were deleted are counted too.

For a task without a descriptive name, call `vexsim::name_task("control")` from its body inside `#ifdef VEXSIM`. This changes only its label in the report. For unnamed C++ lambda tasks the shim also uses the creating function where the compiler identifies it.

In the app, pick *Measured on this computer* under **Brain CPU**, in the run bar's *More*. After the run ends, open **Motions** for the per-task table. The run keeps what `--cpu-out` writes as `cpu.json`, among its *Files*, and *Charge a run with it* there sets the run up to be [charged](#charging) with it. The CLI includes the report in `--motions FILE` too. The console lists each task's period (median and p95), its mean, p95 and longest slice, instrumented PROS calls per second, utilization, and [how long its work can take to be done](benchmarking.md#cpu-budgets-for-pros-programs) from when it's due (*response*) and how old its readings are by then (*age*). A task that doesn't come round at least three times lacks a period, and with it a response.

**A quiet PC measures best.** Time that other programs take isn't counted, but the same work does take longer on a core that another thread shares, or with caches that others use. In a sweep of the six-bar example's Skills run, an MCL update read 0.19 ms with one trial at a time, 0.26 with trials on half the processors and 0.27 on all but one. Beside another program's threads that never pause, a piece of work can read four times as long. So a benchmark or a sweep that measures runs on half the processors, unless `--workers` says otherwise: with 1, it reads the least.

### From the PC to a Brain

By default the report labels the 25× factor and 15–35× range from the plan **uncalibrated**. `--cpu-factor K` sets an explicit assumption. With `--cpu-session FOLDER`, the latest complete enabled [Brain CPU test](calibration.md#brain-cpu-calibration) supplies the seven V5 timings. The host runs the same kernels at initialization, and takes the quickest of several goes at each. For each kernel, k is Brain time divided by host time. The report gives their geometric mean and the smallest and largest ratio. The range measures variation by workload. No physical V5 kernel measurements are bundled yet.

The range goes with the numbers: the report has each task's Brain mean and response, and the total, at both ends of it, and [a benchmark's recommendations](benchmarking.md#cpu-budgets-for-pros-programs) say at which end they hold.

**What a robot's logs say.** Team 1239E's MCL logs have how long each update took on their Brain (`compute_ms`). A script follows such a log here, and compares each of the robot's updates with what the like of it takes on this PC (as many sensors used, resampled or not):

```sh
python examples/scripts/brain_factor.py mcl_log1001.1239e mcl_log1018.1239e
```

By two logs of 3 December 2026 (1,492 updates of 2,048 particles, 4.7 ms on average), a Brain is about 29 times slower than the PC the plan's numbers are from. It's 22 by the tenth of the updates that took the least, and 32 if all the turns that other tasks had in them are counted as MCL's. That's in the assumed range, above its middle, and it's no measurement: that robot ran the team's own filter, and the script FBLib's version of it. A log that FBLib's writes on a robot (its template does, with a card in) would compare the same code. The default stays at 25 until a Brain has run the [CPU test](calibration.md#brain-cpu-calibration).

### Charging

**Charge** takes the `cpu.json` of a single run (`--cpu-out`). In the app it's *Charged, from a measured run*, with *Costs to charge* listing the measured runs of the program picked and the folder's files of costs.
- **What's in it.** Each task's slices, by the task's name: the microseconds each takes on a Brain, with how many were gone at its PROS calls (marks at least some 50 µs apart; a mutex's calls are counted apart, so that work done before one is taken stays there in a run that makes other calls). Also how many waits its loop has, and what it was all recorded from: the program and its build, the robot, the mode, and the settings the run gave the program.
- **What it fits.** Another program's table is refused, unless it's the same build in a folder of another name. Another build, robot, mode or setting is said, and charged as recorded: record again if it changes what the code has to do. Tasks are matched by name, those of one name in the order they're created. A task the recording doesn't have costs nothing, and the report says *no recorded cost*. One more of a name than was recorded costs what the last of them did. A task that goes on after its last recorded slice costs what its median one did, each time.
- **At another speed.** `--cpu-factor 35` replays the same recording as if a Brain were 35 times slower than the PC, not 25. Until a Brain is measured, try both ends of the range.
- **Older tables are refused,** those with `costs_us`. They don't say which program their costs are of, or where in a slice its time went, and a busy PC could make them many times too long. Record them again.

**When it takes the time.** The code still runs at once, up to its next PROS call. If time was gone by then in the recording, a simulated processor first does that work, and only then does the call take place. So a slice reads its sensors as it starts, drives its motors once it has had the time to work out how (from the next millisecond on, which is the simulation's step), and sees with `pros::micros()` what it took. The processor goes by PROS 4's FreeRTOS (its kernel's `src/rtos` and `FreeRTOSConfig.h`, read at 4.2.3):
- The ready task of the highest priority has it. Equal priorities take turns of a 1 ms tick, in the order FreeRTOS lists them.
- Delays and timeouts end on a tick, counting from the last one: `delay(10)` takes between 9 and 10 ms.
- A task that holds a mutex has the priority of the highest one waiting for it, until it has given back every mutex it holds. One it gives is free until the task that waited for it has the processor. So a loop that gives it and takes it again at once can keep out others of its priority.
- A loop that never waits keeps the processor. Its equals get their ticks, and lower priorities nothing.
- The competition status changes at its moment, whatever a task is in the middle of. A period's end cuts its function short there.

**Is it right?** Look at what an update takes, not at how far apart updates are. A loop that waits for what's left of its period comes round every 25 ms whatever its work takes, until that's more than there's time for. What the program's own clock says of one of the team's MCL updates is its recorded cost and the work that other tasks got done meanwhile. In a Skills run (2,048 particles, at 25×) that holds to 1 ms for all but 8 of 2,095 updates. They took 7.0 ms (median), of which 0.4 was the others'. FBLib's MCL logs have it in `compute_ms`, as the team's from a robot do, and `vexsim mcl-stats` sums it up.

The run's first period has to get to its first wait before the code's pose is compared with the true one. Its function may take some milliseconds to say where the robot starts, and what the code thought before that is no estimate.

**What isn't as on a Brain:**
- Between two PROS calls the code runs at the time of the first. What it leaves in a plain variable can be read before its time by a task that has the processor meanwhile: an equal in its turn, or one of a higher priority (then the task is marked `approximate`). What it hands over with a mutex or a notification can't.
- PROS's own tasks take no time. Its daemon runs every 2 ms, above all of the program's, and passes on readings and commands.
- A PROS call costs what vexsim's stand-in for it does.
- A task that's removed in the middle of a `join` is forgotten. PROS's kernel still notifies it when the other task ends, in memory that may be another task's by then.
- Costs go by order. Where a run takes another turn than the recording did, a slice can get its neighbor's.

Replays of a table are the same every time. No live timing is ever consulted in one.

## How simulated time works
The robot code runs in its own process, in **lockstep** with the physics:
- **By default, code takes no simulated time.** Only one task runs at a time. Simulated time stands still while a task runs, and moves on only once every task is blocked in `pros::delay`, `Task::delay_until`, a mutex or a notification wait. So a run is identical every time with the same seed, at any speed, console output included.
- **Scheduling follows FreeRTOS.** The highest-priority ready task runs first. Among equal priorities, the one that became ready first goes first. A task that makes a higher-priority task ready (by giving a mutex, notifying it, or creating it) is switched out at once.
- **`join()` and `resume()` do what PROS 4's kernel does,** which its documents don't say:
  - `join()` waits for a notification, 20 ms at a time. The other task's end is one, but any other ends the wait too, one from before included, though that task still runs. Its end then notifies yours all the same, whatever it waits for by then.
  - `join()` on a task that has already ended takes 20 ms, as that one notifies no more.
  - A task that waits for a notification with no timeout counts as suspended: `get_state()` says so, and `resume()` ends its wait (`notify_take` gives 0).
  - When a period ends in the middle of a `join()`, the notification goes to the next period's function.
- **Busy loops.** A task that keeps calling PROS functions without blocking is charged 1 ms of simulated time per 1000 calls, as a busy CPU would be. So `while (pros::millis() < t) {}` works, and so does the same loop around `pros::delay(0)`. (Other tasks run meanwhile, lower priorities included, unless [CPU time is charged](#charging).) A loop that calls nothing at all (`while (true) {}`) can never advance time. It is stopped after 5 s of real time with the task's name (`--busy-timeout`; 0 turns this off, for example while paused in a debugger).
- **Crashes don't take the simulator down.** An invalid memory access, an uncaught exception or an `abort` ends the run with the task's name and its last console lines:
  ```
  error: robot code crashed in task 'User Autonomous (PROS)': segmentation fault (invalid memory access)
  ```

**Competition functions behave as on the V5**
- They run in the PROS competition task.
- When a period ends or the mode changes, that task is deleted. Like FreeRTOS, deleting it doesn't run destructors, and a mutex it holds stays held.
- Tasks your code creates keep running across modes.
- While field control has the robot disabled, motor commands are ignored, but the code keeps running.

**The brain has booted at time 0.** The IMU's power-on calibration is already done, so it reads 0° at the start. `imu.reset(true)` recalibrates. That takes about 2 s, so keep the robot still.

## What's simulated
| PROS 4 API | In the simulator |
|---|---|
| `pros::Motor`, `pros::MotorGroup` | Everything: `move*`, getters (and `_all`), brake modes, current and voltage limits, encoder units, gearing, zero position. See the PROS 4 behaviors below. Drive motors turn the wheels; motors under `mechanisms:` in the robot config turn lifts, intakes and arms ([conventions.md](conventions.md#robot-config-semantics)). |
| `pros::Imu` | Rotation, heading, yaw, z gyro rate, tare/set offsets, `reset`, `is_calibrating`. Pitch and roll stay 0 (flat field); acceleration reads 0. Heading is clockwise-positive, as on the V5. |
| `pros::Rotation` | Position, angle, velocity, reversal (negative port), `reset`, `set_position`. |
| `pros::Distance` | Distance to the field walls and to game elements (obstacles and pieces, from the field config). Confidence reads 63 and object size 400 when something is in range; object velocity reads 0. |
| `pros::Gps` | Position (meters from the field center) and heading (degrees clockwise from +y), with the offset and initial position the code sets (`set_offset`, `set_position`, `initialize_full`, constructors). `get_error`, `get_heading_raw`, `get_yaw`, z gyro rate. Pitch and roll read 0, acceleration 0. Without a view of the code strip it keeps its last position. See [models.md](models.md#gps). |
| `pros::Controller` | Master sticks and buttons from the keyboard, a gamepad or `--input`, with `get_digital_new_press` / `_new_release` as in PROS. Screen text is kept (`sim.controller_screen`). `is_connected()` gives 2, as a controller on the radio does on a robot (1 is by cable, though PROS's documents say 1 for either): code should ask whether it's 0. The partner controller is not connected. |
| Tasks, `delay`, `delay_until`, `Mutex`, `RecursiveMutex`, `MutexVar`, notifications, `millis`, `micros` | Everything (see above). |
| `pros::battery`, `pros::competition` | Battery voltage, current and charge from the battery model; competition status per mode. |
| `pros::lcd` (LLEMU), `pros::screen::print` | Text lines appear in the viewer's "brain screen" panel. Drawing calls are accepted and ignored. Screen buttons are never pressed. |
| `printf`, `std::cout`, `std::cerr` | Console panel and terminal, stamped with simulated time. |
| `pros::adi::*` (pneumatics, encoders, ...) | Not simulated yet. Outputs remember what was written, so a `Pneumatics` reads back as extended. Inputs and encoders read 0. The first use logs a note. |
| `pros::Optical`, `Vision`, `Link`, `Serial` | Not simulated yet. Calls fail with `errno = ENODEV`, and the first one logs a note. |
| LVGL 9 (`liblvgl`) | A stand-in: screens, objects, labels (`set_text`, `set_text_fmt`), buttons, images (including `lv_image_dsc_t` files from LVGL's image converter), event callbacks, timers, the common style setters, the Montserrat fonts PROS's liblvgl has (10 to 48), and canvases with what is drawn on them (`lv_canvas_*`, `lv_draw_line`, `_rect`, `_triangle`, `_arc`, `_label`: a selector's path preview) compile and run. Nothing is drawn, and no event or timer ever fires, since nobody touches the screen; `lv_tick_get()` reads simulated time. Other LVGL functions won't compile: add them to `include/liblvgl/lvgl.h` and `runtime/lvgl.cpp`. |
| SD card | Not inserted: `pros::usd::is_installed()` reads 0, and files under `/usd/` don't open, as on a brain without a card. With `vexsim run --sd FOLDER` (or `VEXSIM_SD_DIR`), the folder stands in for a card: `is_installed()` reads 1, and a file the code opens under `/usd/`, with `fopen` or a C++ file stream, opens in the folder (`runtime/usd.cpp`). It holds the bytes the code wrote, as on the brain, on Windows too (where it opens in binary mode, so a `\n` stays one byte). In the app every run has a card of its own, kept with its recording, unless the run bar's *SD card folder* (under *More*) names one, or the run's environment variables there set `VEXSIM_SD_DIR`. |
| AI Vision | Not available. Code using its headers won't compile. |

**PROS 4 behaviors that are reproduced, so they can bite in the simulator too**
- **Plain `MotorGroup` setters act on the first motor only.** `group.set_brake_mode(...)` and `group.tare_position()` change only the first motor; the `_all` versions change every motor.
- **`set_zero_position(p)` makes the current position read `p`.** The zero belongs to the motor on that port: every object using the port sees it. Like the PROS C API, the zero ignores reversal.
- **The gearing your code declares scales what the motor reports and does.** Declaring `green` on a `blue` cartridge makes `move_velocity(100)` spin it 3× faster than meant, and the motor reports a third of its true speed. The console warns once per port. If the code never declares a gearing, the motor uses the cartridge from the robot config. A real brain doesn't know it, and takes the motor for a green one: always declare it. The console says so, once per port, when the code first goes by the speed or position of a blue or red motor it hasn't declared.
- **A 5.5 W motor is green, whatever the code declares.** Its gearing is fixed (200 rpm): `set_gearing()` changes nothing, `get_gearing()` says green, and the console says so once when the code declares another. `get_type()` (`motor_get_type()`) gives `MotorType::exp` (`E_MOTOR_TYPE_EXP`) for it and `v5` for an 11 W motor. Its drive is held to 8 V, so `move_voltage(12000)` turns it as fast as `move_voltage(8000)` does ([models.md](models.md#v5-smart-motor-55w-the-same-model-its-own-numbers)). Which motors are 5.5 W is the robot config's to say (`cartridge: 5.5w`, `motors_5_5w`).
- **Reversal is per object.** A negative port flips that object's commands and readings. Brake mode, limits, units, gearing and zero belong to the port.

**Show your own odometry in the viewer.** Call `vexsim::report_pose(x, y, theta)` from your odometry loop. The viewer's blue "estimated pose" and telemetry's `est_*` columns then show your code's estimate. It uses the LemLib convention: inches, with θ in degrees clockwise from +y. The example's `src/drive.cpp` shows the guard that keeps it out of robot builds:
```cpp
#if __has_include("vexsim/sim.hpp")
#include "vexsim/sim.hpp"
#endif
...
#ifdef VEXSIM   // defined by vexsim build
vexsim::report_pose(pose.x, pose.y, pose.theta);
#endif
```
Robot code sees field coordinates as it defines them. The x and y axes are vexsim's, but θ = 0 faces +y. If your code starts at θ = 0, start the simulated robot facing +y with `--start x,y,90`.

**Say which distance sensors your localizer used,** and the app shows it. After each update, a localizer that reads distance sensors (a particle filter, wall resets) says for each sensor whether that update used its reading, or in one word why not:
```cpp
#ifdef VEXSIM
vexsim::sensor_use({{3, "used"}, {7, "obstacle"}, {12, "out_of_range"}});
#endif
```
- The field draws the beam of a sensor it left out faint, with a ring where it read in place of the dot, and the readings say why under the sensor's reading (*left out: beam crosses an obstacle*), live and in a recorded run.
- **The words** are the code's own. FBLib's are `obstacle` (the beam crosses a disabling obstacle), `out_of_range`, `low_confidence`, `wall_angle`, `near_cut` and `disabled`, which the app puts in plain words; any other is shown as it is (a space in it becomes an underscore).
- A sensor the list leaves out is drawn as usual, and so is every sensor after an empty list (`vexsim::sensor_use({})`: the localizer stopped).
- Saying it on every update is fine: only a change reaches vexsim, and saying it costs no simulated time. `VEXSIM_SENSOR_USE` is defined when the header has `vexsim::sensor_use`, for code that builds with older ones too.

**Say what each motion aims for,** and vexsim says how far off it really ended. A motion library, or your own code, reports a motion when it starts and when it ends:
```cpp
#ifdef VEXSIM
vexsim::motion_started(id, "moveToPoint", {.x = 24, .y = 24, .tolerance_in = 1});
// ... the motion ...
vexsim::motion_ended(id, "settled", vexsim::MotionEnd::settled);
#endif
```
- **The target** (`vexsim::MotionTarget`) is in LemLib's frame, like `report_pose`: `x`, `y` in inches and `theta` in degrees clockwise from +y. Leave out what the motion doesn't have: a turn gives only `theta`. A turn to face a point gives `x`, `y` and `facing = true`, with `theta` then how far clockwise of the point to face (180 to back up to it). `tolerance_in` and `tolerance_deg` are what the code counts as arrived, if it says.
- **`id`** is any number that is new for each motion. **The name** and **the result** are the code's own words, shown as they are.
- **`MotionEnd`** says which kind of end it was: `settled` (arrived and stopped), `passed` (reached its target without stopping, chained into the next) or `gave_up` (a timeout, a stall, a cancel, stopped short).
- For a timed path, call `vexsim::report_plan(t, x, y)` in the follower's update loop inside `#ifdef VEXSIM`. Use elapsed seconds since the benchmark motion started and the current reference in field inches. If the follower slows the plan, report the slowed reference at the actual elapsed time. The bench interpolates between samples to compute [`plan_rms_in`](benchmarking.md#how-a-trial-ended).
- If your code holds its drive to a limit of its own, below what its control law asked for, call `vexsim::report_saturated()` in that update, inside `#ifdef VEXSIM` too. The bench counts it in [`sat_share`](benchmarking.md#how-a-trial-ended).
- A report costs no simulated time, and without it nothing changes.

`vexsim run --headless` then lists the motions (`--motions FILE` writes them as JSON), and `vexsim sweep` sums each one up over many runs:
```
  the motions the robot code reported (18), each against its own target:
      #    ended    took  motion                                       how it ended  really off        it thought        still moving
      1     2.60    0.50  moveToPoint (35, 14)                         timeout       7.04 in           9.36 in           53.7 in/s, 8°/s
     ...
     18    15.42    1.29  moveToPoint (47.5, -23.5)                    settled       0.59 in           0.70 in           1.7 in/s, 0°/s
  autonomous took 14.94 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)
```
The browser app lists them as the run goes, in the *Motions* tab under the field, and its *JSON* saves a recorded run's as `--motions` writes them.

"Really off" is the true distance to the target when the motion ended; "it thought" is the same from the pose the code reports, which is what its exit conditions saw. A row is marked when the code called a motion settled while the robot still moved (over 2 in/s or 10°/s, over 30 ms), or settled or passed outside the tolerance it gave. [FBLib](fblib.md) reports every motion this way from one place in its motion task.

**Say which settings the code reads,** and the app offers them as a form. Code that takes a value from its environment (a gain to tune, the routine to run) says so as it starts, with the value its own code has:
```cpp
#ifdef VEXSIM
vexsim::setting("LATERAL_KP", 10, {.group = "Drive PID", .about = "volts per inch"});
vexsim::setting("USE_MCL", true);
vexsim::setting("AUTON", "", {.label = "Routine", .choices = {"Left", "Right"}});
#endif
const char* kp = std::getenv("LATERAL_KP");  // the run's value, if it gives one
```
- **The value** is the code's own: a number, `true` or `false` for a switch (`on` and `off` in the form; the code decides which other words it takes), or text. With `choices`, the form is a list of them.
- **`label`** is what the form calls it (its variable's name, if left out), **`group`** the heading it goes under, **`about`** a line of help.
- Say each one by the end of `initialize()`. One said again replaces what was said (a selector that knows its routines only once they are registered says its routine twice). Saying one reads nothing and costs no simulated time.

The run bar's *Settings* then has them, each box showing the code's value; what is filled in becomes the run's `NAME=value` lines. vexsim keeps what a program said the last time it ran, and asks a program that hasn't run here yet: the app builds it and runs it until its `initialize()` is over, so the form is there before a first run. `vexsim run --headless --settings FILE` writes them as JSON (so does the form's *JSON*), and the Sweeps page offers them as the variables to vary. `VEXSIM_SETTINGS` is defined when the header has `vexsim::setting`, for code that builds with older ones too.

## Differences from the robot
- **Compute time is free, unless you charge it.** By default a long calculation takes no simulated time. On the robot it delays everything at its priority and below. [`--cpu charge`](#charging) replays what a recorded run's code took, estimated for a Brain.
- **Integer sizes.** `int` is 4 bytes everywhere. On the V5 `long` and pointers are 4 bytes. On 64-bit Windows `long` is 4 bytes and pointers 8; on 64-bit Linux and macOS both are 8. Code that assumes `sizeof(long) == 4` or stores pointers in `int` needs fixing.
- **Not modeled:** time slicing among equal-priority busy tasks (busy tasks are charged per call instead) and mutex priority inheritance, unless [CPU time is charged](#charging); and the slight delay before the IMU's calibrating flag appears (vexsim waits 5 ms, as PROS's `reset` does).
- **Libraries that ship precompiled for the V5's ARM CPU won't link,** because they are machine code for another processor. LemLib is built from source instead; others, such as OkapiLib, aren't supported.
- **newlib extras.** The V5's C library (newlib) has a few functions PC C libraries lack. vexsim provides the ones robot code and LemLib use (`infinity()`, `infinityf()`, and on Windows `isnanf()`, `isinff()`, `finitef()`). The V5's `<cmath>` also has `std::sqrtf`, `std::sinf` and the other float and long double functions, which libstdc++ before g++ 14 lacks; vexsim adds them.
- **Wall-clock time isn't the robot's time.** `std::chrono` clocks (and `time()`) read your PC's clock, which has nothing to do with simulated time. Time things with `pros::millis()` or `pros::micros()`, which work the same on the robot.

## Troubleshooting
| Message | What to do |
|---|---|
| `no C++ compiler (g++) found` | Install it (see Setup) and run `vexsim doctor`. |
| `couldn't get LemLib 0.5.6's source` | vexsim needs the internet once per LemLib version. Offline, set `VEXSIM_LEMLIB_SOURCE` to a LemLib checkout of that version (in the app, *LemLib source* under *Toolchain* on the *Build* page). |
| `ASSET(name) needs a file static/...` | Put the path file in the project's `static/` folder, named so its `.` becomes `_` (`static/skills.txt` is `ASSET(skills_txt)`). |
| `... defines autonomous() with C++ linkage, so it is never called` | Include `main.h` in that file. It declares the competition functions `extern "C"`. The V5 would silently skip yours too. |
| `robot code hung: task '...' ran for 5.0 s of real time without calling pros::delay()` | A loop has no `pros::delay`. On the robot it would starve every other task. |
| `port N: the code uses ... but the robot config has ...` | Make the robot YAML's ports match your code. |
| `pros::Optical is not simulated yet` | Expected for now. The call returned `PROS_ERR`. |
| `'lv_...' was not declared in this scope` | The LVGL stand-in lacks that function. Add a do-nothing version to `vexsim/bridge/cpp/include/liblvgl/lvgl.h` and `runtime/lvgl.cpp`, or keep that screen code out of simulator builds with `#ifndef VEXSIM`. |

## How it works
1. **Staging.** `vexsim build` copies `src/` and `include/` without the SDK headers and template files into a build folder. A quoted `#include "api.h"` searches the including file's own folder first, so a staged copy is the only way to make the project's headers find the shim instead of the SDK.
2. **Compiling.** g++ compiles each source with `-std=gnu++20` (C files: `gnu11`), `-DVEXSIM=1`, and the shim's include folder (`vexsim/bridge/cpp/include`), keeping `-MMD` dependency files for incremental builds. Two generated sources join them: the `static/` files' bytes for `ASSET()`, and for LemLib projects a hook that reads LemLib's pose.
3. **Linking.** The objects are linked with LemLib (if used) and vexsim's runtime (`vexsim/bridge/cpp/runtime`) into a small program, `robot_host`. On Windows it is linked statically, so it needs no MinGW DLLs.
4. **The runtime** implements the PROS C API against a device table, plus a lockstep scheduler where every task is a thread but only the one holding the baton runs. Empty default competition functions are linked only when the code doesn't define its own, like PROS's weak defaults.
5. **The simulator** starts `robot_host` as a child process and talks to it over pipes. Before each run it sends the sensor readings that changed and `RUN <time>`. The host runs every task that's due until all are blocked, then replies with motor commands, console output and the next time it needs to run. Between those times the simulator doesn't call it at all. `robot_host` moves `printf` output off the protocol pipe before any of your code runs, even global constructors.
