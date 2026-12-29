# Calibrating the simulator to your robot

*To calibrate your robot step by step, start with [the calibration guide](calibration_guide.md), written for students. This page is the reference: the quick fit from one drive below, then a session's plan, program, fits and autonomous check, how each works, and the log format.*

Most of the physics parameters are estimates: how well your wheels grip the tiles, how freely the omni rollers turn, how much rolling resistance slows a coasting robot. They differ from robot to robot and from field to field. Calibration measures them on your robot, with no extra equipment:

1. **Generate** a short drive routine for your robot.
2. **Run** it on the real robot, which logs everything its sensors measure.
3. **Fit**: vexsim replays the log in the simulator and adjusts the parameters until the simulated sensors read what the real ones did.

![A logged calibration run vs. the simulation, before and after the fit](img/calibration.png)

The black line is the robot's log. Orange dashed is the simulation with the default parameters; blue is the fitted simulation, on top of the log.

## 1. Add the routine to a PROS project
```
vexsim calibration-routine ROBOT.yaml MY_PROS_PROJECT
```
This writes four files into the project:
- `include/vexsim_calibration.hpp`
- `src/vexsim_calibration.cpp`, which holds your robot's ports and the routine's voltages
- `include/vexsim_log.hpp` and `src/vexsim_log.cpp`: vexsim's logger, which the routine logs with (the same two files `vexsim logger add` copies into any project)

Call `vexsim_calibration::run()` from `autonomous()`, or from `opcontrol()` on a button press:
```cpp
#include "vexsim_calibration.hpp"

void autonomous() { vexsim_calibration::run(); }
```
The files use only the PROS 4 C API, so they build with the normal PROS toolchain. They also run unchanged in vexsim, so you can try the whole process before touching the robot (see [Trying it in the simulator](#trying-it-in-the-simulator)). Regenerate them whenever the robot config changes.

## 2. Run it on the robot
The routine first calibrates the IMU, so keep the robot still. Then it drives, with fixed motor voltages and no feedback, for about 7 s (9 s for drivetrains that strafe):

| Step | Measures |
|---|---|
| launch from rest | traction limit and motor torque |
| coast | rolling resistance |
| reverse, then brake | back-EMF braking |
| strafe out and back (X-drive, mecanum, H-drive) | roller resistance |
| spin in place | roller friction and scrub |
| fast arc, then coast | sideways sliding (drift) |

**Before you run it:**
- The straight maneuvers run at about 47 in/s whatever the gearing, and the robot stays within about 4 ft of where it starts. Start in the middle of a field (or 3 x 3 m of open floor), facing the longer free direction.
- The fit assumes the robot touches nothing but the floor. If it hits something, run it again.
- Use the tiles you compete on, and a charged battery.

**Getting the log:** the routine logs with vexsim's logger (`vexsim_log.hpp`, which `calibration-routine` adds to the project with it).
- **With a microSD card** in the brain, the log is saved to `vexsim_0001_calibration.csv`, then `vexsim_0002_calibration.csv` and so on: each run gets the next number (`vexsim_count.txt` on the card keeps it).
- **Without one**, it is printed to the terminal between `#vexsim-log begin` and `#vexsim-log end` lines. Capture it with `pros terminal > run.txt` over USB; a wireless connection is too slow for this.

`vexsim calibrate` accepts either file as it is.

## 3. Fit
```
vexsim calibrate ROBOT.yaml vexsim_0001_calibration.csv --out calibration
```
```
Robot log: 700 rows (7.0 s): 6 motors, 2 rotation sensors, 1 IMU
  timing: the log's readings are 10 ms old
  ...
parameter                           before      after  uncertainty
wheel.omni.longitudinal_mu             0.9     0.7527  +/-0.066%
wheel.omni.lateral_mu                  0.2      0.278  +/-0.027%
wheel.omni.rolling_resistance          0.1     0.1397  +/-0.03%
battery.internal_resistance_ohm                  0.15  from battery voltage vs. current

RMS difference, simulated vs. logged (28 replays):
  motor velocity (rpm): 40.9 -> 3.01
  motor current (A): 0.108 -> 0.00234
  tracking wheels (deg/s): 292 -> 10.5
  heading rate (deg/s): 28.7 -> 0.787

Add to the robot config:
overrides:
  wheel.omni.longitudinal_mu: 0.7527
  ...
```
(That log came from the simulator itself with known parameters: 0.75, 0.28, 0.14 and 0.15 Ω.) A log whose motors the brain counted by another cartridge than the config's is refused, as a routine from before December 26, 2026 logs a robot with blue or red motors: write the routine again, and drive it again. Paste the `overrides:` block into your robot YAML; `--out` also saves it as `overrides.yaml`, with the plot (`calibration.png`) and the fitted replay (`simulated.csv`). A fit takes about half a minute; `--workers` sets how many replays run in parallel.

**What it fits.** By default, the wheel parameters for every wheel type on the robot:

| Wheel type | Parameters |
|---|---|
| omni | `longitudinal_mu`, `lateral_mu`, `rolling_resistance` |
| traction | `mu`, `rolling_resistance` |
| mecanum | `grip_mu`, `roller_mu`, `rolling_resistance` |

`--fit` takes any comma-separated list of physics parameters instead (the override keys of [the models' page](models.md)), e.g. `--fit motor.free_current_a,wheel.omni.rolling_resistance`. A name it can't fit is refused as the fit starts: a misspelled one (the error lists its group's keys, or the groups), a sensor's, a setting that is a word (`motor.zero_voltage`), and one at 0 or with no limit, since a fit scales a value (give it one in the robot's `overrides` first). A fit keeps each value where it makes a robot: a fraction up to 1, a current limit up to the stall current. In the app, *Quick fit*'s *Fit another parameter too* adds one: it lists those a replay of the robot's log uses, its wheels', its motors' (`motor` and `thermal`, or `motor_5_5w` and `thermal_5_5w`), the chassis's and the battery's, but not the field's, as a replay has no walls. The battery's internal resistance is read straight off the log: it is the slope of the battery's voltage against its current.

**Reading the result.**
- The uncertainty is statistical: how sharply the log pins each value down. A parameter marked "poorly determined by this log" hardly changed what the sensors read. For example, `lateral_mu` needs a horizontal tracking wheel or an IMU to show the drift. One the log didn't move at all (a traction wheel's on an omni drive) is marked so on its own, and the others' uncertainties stay as the log tells them.
- Compare the RMS differences after the fit with the sensors' own noise: a few rpm for motors, around 10 deg/s for tracking wheels, about 1 deg/s for the IMU. A much larger leftover means something the model doesn't capture: the robot touched something, a wheel slipped on a tile seam, or the robot config is off (mass, wheel diameters, ports). Check the plot.

## Checking the model on another run
A fit can match the run it was fitted to and still be wrong. Check it on a different run:
```
vexsim calibrate ROBOT.yaml another_run.csv --fit none
```
This replays the log with the robot config's current parameters and prints the RMS differences, with no fitting. The tests do exactly this with simulated "real" robots (`tests/test_calibration.py`). The fitted model must reproduce a run it never saw within 3° of total turn and about 0.2 in of tracking-wheel travel.

Any program can make such a log with vexsim's logger: `vexsim logger add MY_PROS_PROJECT` copies it in, then `vexsim_log::start("name")` begins a log and `vexsim_log::stop()` saves it (the README's [vexsim's logger](../README.md#vexsims-logger) has the rest). It samples every 10 ms in its own task. It doesn't know what your code commanded (unless the code tells it, with `vexsim_log::command`, or `command_velocity`: 0 for a `brake()`), so the replay drives each motor with the voltage the motor reported (see [How the replay works](#how-the-replay-works)).

To compare a program's simulated run with its real one, log the simulated run too: run it with a folder standing in for the SD card, and its own logger writes the same file there,
```
vexsim run ROBOT.yaml --program MY_PROS_PROJECT --headless --sd sim_card
```
or have the simulator record what the robot's sensors read, whatever the program does: `--robot-log sim_run.csv`.

In the app (`vexsim ui`), every run has an SD card of its own, so its logger writes there as on the robot, and *Log the robot's sensors*, under the run bar's *More*, is `--robot-log`. The run's *Files* list both: each to download, a log with a pose of its code's to play on the field or follow, a robot log to fit with *Quick fit*, and a routine's log to check with *Autonomous check*. *SD card folder*, under *More* too, is `--sd`: a folder of the workspace's that the runs share as their card ([README, section 7](../README.md#7-the-browser-app-vexsim-ui)).

## Trying it in the simulator
`examples/pros_projects/calibration` is the routine for `examples/robots/full_omni_6m.yaml`:
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/pros_projects/calibration --headless > run.txt
vexsim calibrate examples/robots/full_omni_6m.yaml run.txt
```
Here the "robot" is the simulator with its default parameters, so the fit leaves them about where they are. To see it find different values, add overrides to a copy of the robot config before `vexsim run`, then calibrate with the original.

In the app, run the same program on the same robot from the run bar. The run has an SD card of its own, so the routine saves its log there instead of printing it: the run's *Files* list `vexsim_0001_calibration.csv`, and its *Quick fit* opens it on the *Calibrate* page with the run's robot picked, for *Fit*. Or, on *Calibrate*'s *Quick fit*, pick `full_omni_6m`, then the run and its log under *From a recorded run*: *Fit it* picks the log, for *Fit*.

## The log format
CSV, one row every 10 ms, written the same way by the robot (vexsim's logger, `vexsim_log.cpp`) and by the simulator (`--robot-log`). Readings are raw, as PROS reports them for a positive port: a motor on a negative config port reads backwards, and a rotation sensor reads as if it weren't reversed.

This is format 2. Before the header, `# key: value` lines say what the log is:
```
# vexsim-log: 2
# name: Left 40
# started_ms: 2350
# mode: autonomous
# battery_pct: 98
# devices: 1 motor, 2 motor, 10 imu, 13 distance
# robot: LemLib example robot
time_ms,battery_mv,battery_ma,m1_cmd_mv,...
0,12620,410,...
#mark,500,intake on
```
`name` is the one `vexsim_log::start` was given, `started_ms` the brain's clock then, `mode` the competition mode it started in, `devices` what the logger found on each port; `vexsim_log::info` adds the rest. Among the rows, `#mark,<time_ms>,<text>` lines are the code's marks (`vexsim_log::mark`) and the competition mode's changes (`mode: disabled`). Format 1, the calibration routine's before the logger, is only the header and rows, with `d<p>_mm` alone for a distance sensor; it still reads.

Motors come first, every one of them (the drive's and the mechanisms'), then the other devices, each by port:

| Column | Meaning |
|---|---|
| `time_ms` | since the log started |
| `battery_mv`, `battery_ma` | `pros::battery` |
| `m<p>_cmd_mv` | the voltage command the code gave, raw direction; 0 when it's stopped; empty if unknown, or it was a velocity |
| `m<p>_cmd_rpm` | velocity command (`move_velocity`); empty if unknown, or it was a voltage. For a stopped motor, 0 says by `brake()`, and empty by 0 V (or, in a log from before December 2026, by either) |
| `m<p>_brake` | brake mode: 0 coast, 1 brake, 2 hold |
| `m<p>_deg`, `m<p>_rpm`, `m<p>_ma`, `m<p>_mv`, `m<p>_temp` | position (degrees, whatever encoder units the code set), actual velocity, current, voltage, temperature |
| `r<p>_cdeg` | rotation sensor position (centidegrees) |
| `imu<p>_deg` | IMU rotation (degrees, clockwise) |
| `d<p>_mm`, `d<p>_conf`, `d<p>_size` | distance sensor (empty when nothing is in range), its confidence (0 to 63) and the object's size (0 to 400) |
| `gps<p>_x_m`, `gps<p>_y_m`, `gps<p>_heading_deg`, `gps<p>_error_m` | GPS |
| `pose_<name>_x_in`, `pose_<name>_y_in`, `pose_<name>_theta_deg` | a pose the code logged (`vexsim_log::pose`), as LemLib has them: inches, and degrees clockwise from +y |
| `val_<name>` | a number the code logged (`vexsim_log::value`) |

## How the replay works
`vexsim/calibration/replay.py` gives the simulated robot the log's motor commands at the log's times and reads its sensors every millisecond. It differs from a normal simulation in four ways:
- **No sensor errors.** Sensors read without noise or per-device errors, which the model can't know for your particular robot.
- **Reading age.** A reading is a few ms old by the time robot code sees it: the sensor's latency, plus however long ago its last 10 ms update was. That depends on the phase between the logger's loop and the sensor, and it stays the same through a run. The replay estimates age separately for each device, using current edges for motors and changes in the measured signal for the other devices. The summary reports the median age.
- **Battery.** The motors see the battery voltage the log recorded, so battery modeling errors stay out of the fit.
- **Motors without logged commands** are driven with their logged voltage. That voltage is itself a reading, so it is applied a little early; the replay tries leads from 0 to 25 ms and keeps the one that fits. (A motor that was never driven, such as a mechanism the calibration program leaves alone, needs no commands.)
- **Measured device errors.** An IMU with a `scale_error` in the robot config reads with it, as the real one does; other sensors read as if ideal.
- **Lifted.** A free spin is replayed with the robot on its side (`lifted`): no ground force, so the wheels spin free and only the motors and gears load them.

The robot starts at rest on an endless floor, its IMU calibrated, so start every log with the robot at rest and away from walls. The fit's replays leave the distance sensors out (it doesn't compare them), which makes them faster.

The fit itself (`vexsim/calibration/fit.py`) is Levenberg-Marquardt over the logarithms of the parameters, so values stay positive and steps are relative. Each step costs one replay per parameter, for a finite-difference Jacobian. How old each device's readings were when the code read them isn't known either, and it matters: a robot that's harder to turn looks much like one whose IMU is read later. So each step allows for the ages it would change, and judges them again. It stops at a step that takes less than a thousandth off what's left, or moves nothing by a tenth of its uncertainty: usually the fourth.

What it compares:
- motor velocity and current for every drive motor;
- tracking-wheel speed and IMU heading rate, each over 30 ms windows.

Rates rather than positions keep the drift every open-loop replay accumulates from swamping the comparison. Each group (motor velocity, current, tracking wheels, heading rate) gets equal weight, however many sensors it has.

## A calibration session: the plan and the program
The routine above needs open floor and fits everything from one run. A session (phase 14) tests each part of the robot on its own, on a field with the season's elements in place, from a program of its own in a spare slot, so calibrating never touches the competition code:
```
vexsim calibration plan ROBOT.yaml FIELD.yaml --out plan
vexsim calibration program ROBOT.yaml FIELD.yaml vexsim_calibration   # in a project made with pros c n
```
`program` plans too (into `vexsim_calibration/plan/`), then writes the program. Put it on the robot with `pros upload --slot 8` and run it from the brain's screen; no competition switch is needed. Then collect its logs and fit them ([Collecting and fitting a session](#collecting-and-fitting-a-session)).

### Hardware checks

The menu's last items (CPU, Latency, Stop comparison, Tape survey and Heat log) are optional: `vexsim calibrate` doesn't use them. `vexsim calibration hardware` fits them, with some of the session's own logs, and `--apply` writes what it finds into the robot's file ([T1–T10](hardware.md#measurements-for-t1t10)). The app does it in the *Calibrate* page's step 6. The [students' guide](calibration_guide.md#59-the-optional-tests) says how to run each safely.

### Brain CPU calibration

The generated program includes the optional **CPU** menu item after Drive mode. It keeps the motors stopped. On a V5 Brain, allow about five seconds for seven workloads built with the project's PROS flags. They cover float trigonometry, casts against 40 segments, branchy integer arithmetic, 64 KiB and 1 MiB streaming reads, and 2 × 2 and 3 × 3 matrix multiplication. Each log records microseconds per invocation after warmup, in the quickest batch of the time each has: PROS's own tasks can only make one slower.

Collect the log with `vexsim calibration collect SESSION --from FOLDER` and pass `--cpu measure --cpu-session SESSION` to `vexsim run`, `bench` or `sweep`. Use the CPU test from the same kernel version as the host. A simulator session exercises the menu and logger but is explicitly excluded from hardware calibration. [CPU reports and replay](cpp.md#measuring-and-replaying-pros-cpu-time) explain the factor and its range.

### The plan
`vexsim/calibration/plan.py` finds where each test that moves the robot fits:

- **Driving tests** (`routine.drive_tests`): the routine's maneuvers, each from rest on a spot of its own and ending braked. *Straight*: launch, coast, reverse, brake. *Spin*: turn in place, coast, brake. *Arc*: a fast arc, coast, brake. *Strafe* (drives that can): out and back. Each runs three times.
- **The spread.** The robot isn't calibrated yet, so each test is simulated in five variants of it: as configured; rolling further (rolling resistance x0.6, roller friction x0.7, grip x1.2, motors 10% faster, 15% lighter); stopping sooner (rolling resistance x1.5, grip x0.7, motors 10% slower, 20% heavier); sliding more (roller friction x0.5, grip x0.6); gripping more (roller friction x1.6, grip x1.4).
- **The room.** The robot's shape, swept along every variant's path, must stay `--margin` (6 in) clear of the walls and of every element, those a robot can drive over (`solid: false`) included: a log needs flat tiles. Game pieces are left out; clear them off the field first.
- **The search.** Starts on a 0.5 in grid over the field, headings every 15 degrees: for each heading, an FFT correlates the swept area with the cells too near a wall or element. Square headings win if any fits; then the spot with the most room, in the middle of it. A test with no room is tried at 85%, 70% and 55% of its speed and drive time; below that, the plan names what's in the way at its closest try, and the test is left out. So are a slow spin or distance sweeps with no room to turn, and the plan says what the session lacks without them.
- **The push lane:** the longest of 96, 84 and 72 in that fits (3 in clear: it's pushed by hand), with tape lines where the robot's front edge starts and ends. The end line is measured from the start line, not from a wall: the wheels' sizes go by how far apart the two are, whatever size the field is.
- **Spins in place** (they turn by the IMU, so only with one): the slow spin, 5 turns (robots with tracking wheels), and up to 3 spots for the distance sweep, one turn each way (robots with distance sensors), picked one at a time to see the walls and elements at distances, in 100 mm steps, the others don't. A robot turning in place doesn't turn about its middle. With wheels there it does nearly; with none, it turns about a point nearer whichever axle carries more weight, so its middle wanders: a slow turn is simulated with the balance point as configured and an inch ahead and behind, and the spot has room for the furthest of them, and for 3 in at the least (team 1239E's six-bar goes 1.5 in at most, and without its middle wheels 8.5). Where 6 in more doesn't fit, 3 do.
- **The stop comparison** (optional): its launch and longest roll, coasting, simulated in the same five variants and placed as a driving test is, at 30 in/s or slowed as they are. With no room for it, it isn't in the menu.
- **The envelope:** each driving test's and the stop comparison's most motor travel and IMU turn over the variants, times 1.15, plus 20 and 15 degrees. The program stops a run that would leave it.

Each spot is given as distances from two walls, to the half inch (the plan's pose is the one those numbers give): square to the walls, two of the robot's sides, each from the nearer wall unless only the farther one's tape line misses the elements; otherwise two of its corners. `--out` writes `plan.txt`, `plan.yaml` (each spot, its steps, scale and envelope) and a map of each (with matplotlib): the field, the robot on its spot, every variant's path, what they cover and the margin, the measurements and the push lane's tape lines. Maps are numbered as the program's menu numbers its tests. In the app, *Plan only*, in step 2 of *Calibrate*'s *Session* tab, is `plan --out FOLDER/plan` for the program's folder, and the plan's table there has each test's room to spare and map, with `plan.txt` and `plan.yaml` to download.

### The program
`vexsim calibration program` writes into the project:

| File | |
|---|---|
| `src/main.cpp` | the program, the same for every robot (`vexsim/bridge/cpp/calibration/main.cpp`) |
| `include/vexsim_calibration_tests.hpp` | the robot's devices and the plan's tests: drive motors and their groups, every device's port and type, which way tracking wheels count, where each distance sensor is, each driving test's steps (raw millivolts per motor), spot and envelope |
| `include/vexsim_log.hpp`, `src/vexsim_log.cpp` | vexsim's logger |
| `include/main.h` | PROS's, if the project has none |

It writes only into an empty folder, a new PROS project (whose `main.cpp` is PROS's template) or its own; a project with code of its own is refused, and `--force` writes over a `main.cpp` that isn't the program's (in the app, *Write over its src/main.cpp*, offered when that file is all that's in the way, and asked once more). It uses only the PROS 4 C API and the logger, so it builds with PROS and runs unchanged in vexsim.

As it starts, and again before each test, it tells the brain each drive motor's cartridge, from the robot config. Until it's told, a brain takes a motor for a green one: a blue one's speed and travel read a third of what they are, and a speed asked of it comes out three times as fast. The program didn't do that until December 26, 2026, and the logs of one from before can't be fitted: the fit stops, and names them ([Fitting](#fitting)).

The brain's screen shows the robot, the battery, the hottest drive motor, whether there's a card and how many logs are saved, then the tests in order with how many runs each has done; the controller shows the same in short. UP and DOWN choose, A starts. Each test says what to do on both screens.

| # | Test | The student | Logs |
|---|---|---|---|
| 1 | Device check | lays the robot on its side, says which way each group of wheels spun (A forward, B backward, X didn't); stands it up, turns it a quarter turn left, pushes it forward and left (tracking wheels), covers each distance sensor with a hand | `device_check` |
| 2 | Free spin | lays it on its side: the wheels run at 3, 6, 9 and 12 V for 1.5 s each, brake, then at 50% and 100% in velocity mode | `free_spin` |
| 3 | IMU, still for 60 s | puts it down flat and leaves it; the IMU calibrates first | `imu_still` |
| 4 | IMU, 10 turns by hand each way | lines it up on a tape line, turns it 10 times, lines it up again | `imu_turns_left`, `imu_turns_right` |
| 5 | Push, each way | puts its front edge on the lane's start line and pushes it to the end line, motors coasting; then back | `push_forward`, `push_back` |
| 6.. | Driving tests, 3 runs each | puts it on the test's spot | `straight`, `spin`, `arc`, `strafe` |
| | Slow spin, distance sweeps | puts it on the spot: it turns by the IMU, 5 turns at 120 deg/s, or for a sweep one at 60 and one back | `slow_spin`, `sweep_1`... |
| | Drive mode | drives it between spots: tank, half speed, sideways with the sticks' x if the drive can; B goes back | (none) |
| | *Optional:* CPU | nothing: seven timings, the motors off | `cpu` |
| | *Optional:* Latency | lays it on its side: five short voltage steps, a row every 2 ms | `latency` |
| | *Optional:* Stop comparison, 6 runs | puts it on the spot: it launches, and 0 V or `brake()` stops it in each brake mode; then pushes it gently for 3 s when both screens say so | `stops` |
| | *Optional:* Tape survey | parks it at measured places: 3 s at each | `tape` |
| | *Optional:* Heat log | locks a side's wheels, then holds the left stick forward: up to 6 V on one stalled motor until it reads 55 °C | `heat` |

**The device check:**
- On its side, each group's motors run forward at 3 V, as the config says. If they all turn together, the student says which way the wheels spun ("forward: the top of each wheel moves toward the robot's front", or the way that group's wheels roll); all backward means every motor in the group is reversed in the config. If they don't turn together (one fights the others), each motor runs alone, and a motor that turns the wheels backward is named, with its port as the config should have it ("motor 9 runs backward: make it -9").
- Flat again: the IMU calibrates, then the robot is turned a quarter turn left by hand (an IMU that reads it backward, or not at all, is named); tracking wheels must count the way their `heading_deg` and `reversed` say when it's pushed forward and left.
- Distance sensors: with nothing within a foot, each is covered by hand in turn, by where the config says it is ("the front left, facing forward"); whichever reads under 100 mm is the one at that spot. A sensor on the wrong port, or two swapped ("ports 1 and 8 are swapped"), is named.
- The results are the log's `check` (passed or failed) and `check_<group>`, `check_imu`, `check_tracking` and `check_distance` lines, and the screen lists what to fix: each problem whole, wrapped onto as many of the page's four lines as it takes ("the sensor at the front left, facing forward is on port 8, not 1" is 63 characters, a line 48), then what to do; problems that don't fit are counted ("...and 2 more (see the log)"), and the log has them all.

**Safety:**
- Before each test: every device in the config answers on its port as its type (`get_plugged_type`); the battery is at 80% or more (below, it asks first); no drive motor is over 45 °C.
- A test that turns the wheels waits for the robot to be still (no wheel turning, the IMU steady, for half a second), then counts down from 3 with a rumble each second. A button, a stick or the controller disconnecting then calls it off, and the screen says which.
- While it runs, any button or a stick past 20% stops every motor at once (braking, within 10 ms). So does the controller disconnecting, as it then reads as one nobody touches. In the Heat log the left stick is the throttle, and letting go of it stops the motor.
- Leaving the envelope stops a run too: when a drive motor's distance from where it started, plus how far it would turn braking from its speed (at 4000 deg/s², on the safe side) if it's moving away, passes the plan's travel; or when the IMU has turned further than the plan's. A spin in place stops at its turns, or if its wheels turn far more than the robot does, it takes twice as long as it should, or the IMU stops answering.
- A test ends where another mode of a match begins (a competition switch, or field control): its motors are stopped and its log closed as the robot is disabled, as a switch is plugged in, as autonomous begins, and again as driver control starts. So nothing goes on, and the next test has a log of its own.
- A stopped run's log is kept, its `ended` line saying why ("stopped: a button or stick", "stopped: the controller disconnected", "stopped: went further than planned", "stopped: the robot was disabled"); it doesn't count toward the test's runs. A test whose runs are all done starts over when it's chosen again, once it has asked; the logs it has stay.

**After each run** the screen says how long it took, the wheels' top speed and the total turn, and warns: wheels that lost 20 in/s within 100 ms while coasting or driving the way they turn (did it hit something?), a drive motor over 50 °C, the battery under 10.8 V, the robot moving while the IMU calibrated (the wheels turned). The IMU turns show how much more or less the IMU read than the 3600 degrees it turned (more than 5% off: not 10 turns, so it doesn't count); the push, how far the wheels say it went.

**Its logs** start with `# key: value` lines: `robot`, `field`, `program` (`vexsim calibration`), `test`, `run`, `ended`, and as they apply `spot` (x, y and heading of where it started, field inches and degrees counter-clockwise from +x), `field_in` and `spot_from` (the size of the field it was planned for, and the walls the spot is measured from: 1 the + wall, −1 the − one; put right later, the size moves the spot with those), `scale`, `direction`, `turns`, `length_in`, `warning`. Each step is a mark (`launch`, `coast`, `12 V`, `velocity 50%`, `spin left`, `answer: forward`, `stopped: ...`). The program samples them itself, right after each step's command (`Sampling::manual`), as the routine does; while it waits on the student mid-test, every 10 to 50 ms.

**On the terminal**, each step is also a `#vexsim-cal` line: `menu KEY` (the menu, at KEY), `ask WHAT` (waiting for the student: `side`, `flat`, `place KEY`, `forward`, `turn left|right DEG`, `push forward|left IN`, `lane forward|back IN`, `cover PORT`, `uncover`, `open`, `still`, `line`, `ready`, `again`, `next`, `done passed|failed`, `battery PCT`, `hot PORT`, `device PORT`), `countdown`, `cancelled`, `push` (the stop comparison: push it gently now), `spin group NAME` or `spin motor PORT`, `log NAME TEST RUN`, `stopped WHY`, `saved HOW`, `problem TEXT`, `imu calibrating`, `imu ready`, `drive`.

### Trying it in vexsim
The program runs unchanged in vexsim, from its menu: `vexsim run ROBOT.yaml --program vexsim_calibration --mode driver --field FIELD.yaml --sd sd`, driven from the app's controller. `vexsim/calibration/student.py` plays the student instead, by those terminal lines: it presses the buttons, lays the robot on its side (`Robot.lifted`: the wheels spin free, nothing moves the robot) and stands it up, puts it on each spot (`Robot.place`), pushes and turns it by hand (a spring and damper on its pose), gives it a gentle push when the stop comparison asks for one, says which way the wheels it watched spun, and covers a distance sensor (`DistanceDevice.blocked_mm`: it reads 30 mm). It knows the config the program was made for, so it covers the sensor that config says is at a spot, on whichever robot is simulated: a "real" robot with its wiring changed shows what the device check catches.
```python
from vexsim.bridge.build import build_project
from vexsim.bridge.program import CppProgram
from vexsim.calibration.plan import make_plan
from vexsim.calibration.program import write_program
from vexsim.calibration.student import Student
from vexsim.config import load_field, load_robot
from vexsim.runtime.simulation import Simulation


def main():
    config, field = load_robot("robot.yaml"), load_field("field.yaml")
    plan = make_plan(config, field)  # in worker processes: hence main(), below
    write_program(config, plan, "calibration_program")
    built = build_project("calibration_program")
    student = Student(plan, config, ["device_check", "free_spin", "straight"])
    sim = Simulation(
        config,
        program=CppProgram(built.executable, env={"VEXSIM_SD_DIR": "/abs/sd"}),
        field=field,
        input_source=student,
        start=student.start,
    )
    student.attach(sim)
    sim.start("driver")
    sim.run_until_finished(900)  # the logs are in /abs/sd; student.runs has each run's true path


if __name__ == "__main__":  # worker processes import this file: only the first runs main()
    main()
```
The student holds the robot firmly at the end of each move, as a person lines it up on the tape (otherwise friction would leave it a couple of degrees short of 10 turns).
On team 1239E's six-bar (`examples/robots/1239e_six_bar_cad.yaml`) on an empty field, the whole session (every test, 19 logs) takes 5.3 minutes of simulated time, about 10 s to run once its program is built.

The app's *Calibrate* page does this as *Practice in vexsim first* (`vexsim/app/calsession.py`, `practice_job`). It runs the tests you pick, on the robot made unlike its config by `student.unlike(config)`. By default the drive wheels and tracking wheels are 1.5% smaller, as worn wheels pressed into the tiles roll, and the IMU is 0.25% further off. The wheels also grip and roll as typical tiles make them, voltage commands are held to rated speed, and the distance sensors behave as the real ones do. The logs are collected into a practice session (`practice: true` in its `session.yaml`), which the real robot's logs can't be collected into, to fit and apply as a real one.

## Collecting and fitting a session
After the session, the logs come off the card and into a session folder, and vexsim fits them, test by test:
```
vexsim calibration collect SESSION --from-card
vexsim calibrate ROBOT.yaml SESSION --field FIELD.yaml
vexsim calibrate ROBOT.yaml SESSION --field FIELD.yaml --apply
```

### Collecting
`collect` copies the program's logs that the session doesn't have yet into `SESSION/runs/` (the same log twice is copied once; two different logs with one name are both kept, the second as `vexsim_0007_spin.2.csv`), and lists each run in `SESSION/session.yaml`: its file, test, run, when it started, how it ended, its quality, whether the fit uses it (`use`), its warnings, and when it was collected. They're in the order they were made in, which the numbers in their names tell: the brain's clock begins again each time the program does. (A card emptied since, whose numbers may begin again, is collected later.) Where the fit takes the last of a test's runs, it's the last by that order. Where the logs come from:
- `--from-card` finds the brain's card in this computer: the drive (`D:` to `Z:`) on Windows, under `/Volumes` on macOS, `/media` or `/run/media` on Linux, with `vexsim_NNNN_*.csv` logs at its root; with several, the one written last.
- `--from FOLDER` takes them from a folder (a copy of the card).
- Both leave out the logs that another session in the same folder has already (`calibration/2026-12-26`, beside `calibration/2026-12-28`): a card holds an earlier session's until they're moved off it. `--again` takes those too.
- `--usb` runs `pros terminal` (`$VEXSIM_PROS terminal` where `VEXSIM_PROS` names the PROS CLI; `--command` for another command) and saves each log the program prints with no card in the brain, between `#vexsim-log begin` and `#vexsim-log end`, as it arrives, until Ctrl+C. If it can't run the PROS CLI, it says how to name it (`VEXSIM_PROS`, or `--command`). The app's *Over USB…* takes the PROS CLI from *PROS CLI*, under *Toolchain* on the *Build* page.

Each run is checked: it must be the calibration program's (`program: vexsim calibration`) and the session's robot's (the first log names it). A run that was stopped or didn't finish, a device check that failed, IMU turns more than 5% from 10 turns, and a run that "slowed suddenly" (did it hit something?) get `use: false`, their quality saying why. `use: false` is the students' to set too, to leave a run out.

### Fitting
`vexsim calibrate ROBOT.yaml SESSION` fits each test into what it measures, in an order where each fit uses the values the ones before found (`vexsim/calibration/session_fit.py`). `--workers` sets how many replays run at once (the CPUs, up to 8); a session takes under 3 minutes on 4.

| Step | From | Sets |
|---|---|---|
| Device check | the last device check | nothing: if it failed, the fit stops and lists what to fix |
| Cartridges | the logs the fit goes by: each 11 W motor's speed against what its voltage and current give | nothing: where a motor read a third, or twice, of its speed, the brain counted by another cartridge than the config's, and the fit stops. With an old program's logs and a new one's in one session, it names the old ones, to leave out |
| Gear ratio | the push: each motor's turns against the lane's length | nothing: where they're far off though the brain counted right, the fit stops and says what to check in the config: the gear ratio and wheel size, or the cartridges. With the ratio put right, the same logs can be fitted |
| Free spin | the free spin, replayed with the robot lifted | `motor.voltage_cap` (whether voltage commands are held to rated speed), `motor.natural_free_rpm`, `free_current_a`, `coulomb_fraction`, `velocity_kp`; `sensor.motor.velocity_noise` |
| IMU | the 10 turns each way; the still log | the IMU's `scale_error` and resolved directional gains, `sensor.imu.heading_noise_deg`, `rate_noise_deg_s`, `bias_walk_deg_s` |
| Push | the push each way, replayed | each drive group's wheels' `diameter_in` (not an H-drive's strafing wheel, which it doesn't turn); a tracking wheel's that rolls along |
| Slow spin | the slow spin, against its replay and the drive's own wheels; the sweeps, for a wheel that rolls sideways | each tracking wheel's `pos_in`, across its wheel |
| Drive | every driving run but the last, at once | the wheels' friction and rolling resistance (`wheel.omni.longitudinal_mu`, `lateral_mu`, `rolling_resistance`, or the traction or mecanum ones); how slowly their rollers slide before they grip less (`wheel.omni.lateral_velocity_m_s`, `wheel.mecanum.roller_velocity_m_s`); where the robot balances (`body.cg_in`) and how hard it is to turn (`body.inertia_kgm2`); `battery.internal_resistance_ohm` |
| Again | | the push, the slow spin and the drive, with what the drive pinned down (a friction the runs can't tell apart, from straight runs alone, would skew the wheels' size) |
| Distance sweeps | the sweeps, against what each sensor should have read | per-port `scale` and `latency_ms`, `sensor.distance.long_noise_fraction` (and `short_noise_mm`, with readings under 200 mm), `max_range_mm`, `glancing_miss`, `glancing_deg`, `glancing_mm`, `confidence_per_m`, `confidence_per_deg` |
| Drive model | the driving runs, as logged | kS, kV, kA, kT for the robot's routes (the printed `drive:` line, and the same in C++ for a project on FBLib): each side's wheel speed, from each motor by its gearing, against the voltage its 11 W motors were driven with (a 5.5 W motor's drive stops at 8 V) |

How each works:
- **Free spin.** Whether voltage mode is capped comes first, from the steady speeds: a free V5 motor runs about 34% faster at 12 V than at 9 V, past its rated speed; a capped one stops at rated speed (under 1.25 times its 9 V speed). Then the four motor values are fitted to the log, replayed with the robot on its side (`lifted`: nothing but the motors and gears load them). `velocity_ki` isn't: a free spin can't tell it. The speed readings' spread while each voltage holds is their noise.
  - *With 5.5 W motors.* The free spin reads the drive's 11 W motors alone, each against its own rated speed, and fits their values (`motor.*`); the 5.5 W motors keep vexsim's (`motor_5_5w.*`), and the step says it left them out. Their drive is held to 8 V, so they run as fast at 9 V as at 12: among capped 11 W motors they'd read as uncapped ones, and alone as capped ones. A drive of 5.5 W motors alone fits theirs (`motor_5_5w.*`), and can't tell a cap.
- **IMU.** Divide the absolute angle by the commanded angle and subtract one. Average the two directions for the common gain. When they differ by more than twice the combined uncertainty from alignment and repeatability (about 3 degrees in ten turns, with one run each way), the fit also gives `scale_error_cw` and `scale_error_ccw`. `vexsim calibration hardware` goes by the same rule. The noise comes from the still log's Allan variance: a reading's own noise falls as 1/τ², the rate's white noise as 1/τ, a wandering bias grows as τ; 60 s pins down the first, hardly the others (the report says so, and `--apply` leaves them).
- **Push.** The push is replayed: the simulated robot, motors coasting, pushed along the lane by a hand as fast at each moment as the log's wheels say the real one went, until its wheels turn as far as the real ones did. A plain ratio of the lane's length to the wheels' travel would be off by how much coasting wheels creep (about 2% on team 1239E's 2026-27 robot), which depends on the friction: hence the second round, with the friction the drive found. The lane's length is known to about 0.2 in, which is most of what a wheel's size is uncertain by.
- **Slow spin.** A tracking wheel rolls, per radian the robot turns, as far as it is from the center of the turn, across its wheel; the IMU says how far the robot turned (its scale error taken out). Where that center is comes from three places:
  - *The spin replayed*, with the wheel where the config says. A robot on four omni wheels turns about a point near its heavier axle: without its middle wheels, the six-bar with 0.4 in more weight forward turns about the other one, 6 in away. How near depends on how slowly its rollers slide before they grip less. So the spin is replayed five times: as it is, with the balance point as far off either way as it may be (1 in, until the drive's fit has found it), and with the rollers' speed as far off (twice or half, until then). How much the wheel's place changes counts in its uncertainty.
  - *The drive's own wheels.* How far each side's rolled per turn says how far to the side the center was, so each replay is put right by it. That places a wheel that rolls forward within about 0.05 in, whatever the balance point.
  - *The distance sweeps*, whose readings say what point the robot turned about. That's what places a sideways wheel on such a drive: to 0.1 in with six distance sensors, less well with one, as it's measured from where the config has the sensors.

  A wheel that none of them places keeps the config's place, and the report says to go by a ruler. The drive's fit leaves out the readings of a wheel whose place isn't known to 0.03 in: they'd bend what it finds until the replay turned about another point. A sideways wheel's diameter can't be measured by the push, so its position takes the config's diameter.
- **Drive.** All the driving runs but the last are fitted at once (`fit.fit_logs`: each run its own replay and timing, each weighing the same). The last run, which the fit never saw, is replayed with what it found: it **matches** if each group of readings is within 1.5 times what the sensors' noise alone leaves. That floor is measured for the run itself: its commands simulated with each sensor's noise (as the config has it, without per-device errors) against the replay without any. So it counts everything the sensor models do, a tracking wheel's scrub as it rolls included; motor current, which vexsim doesn't make noisy, gets 0.1 A.
  - *The robot's body.* Tipping a robot tells where it balances to half an inch or so, and nothing measures its yaw inertia (`auto` takes it for a uniform plate). Either one off leaves the held-out run wrong, with every friction in order: with the balance point 0.1 in to a side of where it is, 0.2 in ahead or behind, or the inertia 5% off, the six-bar's already doesn't match. So the fit works them out with the friction, from how the robot swings into a turn, through it and out: to about 0.02 in ahead and to the side, and 1% of the inertia. On four omni wheels the balance point shows best in the arc and the spins together, as either alone takes some of one direction for the other. Without an arc among the runs it fits (two, as the last is held out), the fit leaves the body and the rollers' speed as the config has them: driving straight, they make up for each other and for the grip, and any of many would suit.
  - *On the other side.* On omni wheels a robot turns near the axle with more weight on it. A fit that begins with the weight on the wrong one can end there, inches out. So where the replays of an arc and a spin are more than 1.5 times their noise off, it begins again 1.5 in further ahead and 1.5 in further back, and keeps what fits best. If that's still more than 1.5 times off, something else is at work, and what it says of the body counts as that much less certain.
  - *How high it balances* hardly shows, and depends on the robot's weight: the logs tell it to about 0.4 in, no better than tipping does, and anything else the model lacks bends it first. So they only check it. The config's stands, and a warning says to tip the robot again if they're further apart than that.
  - *What's taken for granted* counts in every value's uncertainty: the robot's weight, to 2% (a bathroom scale's), its height as above, and the rollers' speed where the logs can't tell it. The fit is made to answer for each as far off as it may be, and how far every value moves is added in. On robots 5% heavier than their config, with half as much roller speed again, the values are within twice what the report says. So does how finely the fit can tell: it stops where a step would take off less than a thousandth of what's left, and a replay is no smoother than that. That's little for most values, and a lot for two that make up for each other, such as the rolling resistance of omni wheels and of grippy ones on the same robot.
  - *One side that drags* looks a little like weight on that side: 30% more rolling resistance on the left moves the six-bar's balance point 0.05 in to the left (0.1 without its middle wheels), and its held-out run doesn't match. One found more than an inch to the side of the config's gets a warning.
- **Distance sweeps.** The robot's place at each reading comes from the readings themselves (`vexsim/calibration/sweep_fit.py`), not from a simulation of the drive. A robot turning in place wanders by several inches, as far as its friction and balance point make it, and a replay with friction 2% off already went wrong. Least squares over every new reading of every sensor finds, together:
  - for each sweep, where the robot was put (near its spot), the point it turned about as the turn went on, and how fast its IMU drifted;
  - for each sensor, its `scale` and `latency_ms`, and how far its mount is from the config's;
  - what is left of the IMU's scale error.

  Each starts from what's believed, with how far off that may be: half an inch and a degree for the spot, a quarter inch and a degree for a mount, 1% for the IMU. What the readings can't tell stays there, and it all counts in how well a scale or a delay is known. A sensor mounted a degree off reads as one 17 ms late while the robot turns one way, and as one 17 ms early on the way back, which is why a sweep turns both ways. The scales and delays of a session whose sweeps turned one way only still fit, but its delays often aren't pinned down. The report says how far the robot's middle moved and how well that's known. It names a sensor further than ¾ in or 3 degrees from its config, whose values then aren't written, and a sweep that began further than 1½ in or 3 degrees from its spot.
  - *The field's size.* Turning on the spot, sensors that all read 1% short see just what they'd see on a field 1% smaller. So the sweeps' scales go by the size in the field's config, and something else has to say whether that's right: the push. Its lane was taped, so how much more a sensor's reading changed than what it looked at came nearer, as the robot was pushed, is that sensor's scale, whatever the field. (What it looked at, and how squarely, comes from casting its beam from the lane into the field's config, the robot turned as its IMU says.) The two can be this far apart:
    - *No more than they can be known to* (the field ¼ in, the lane 0.2 in, and 0.3% of it where only the drive's own wheels say how far the robot went, as coasting wheels creep unevenly). Each scale is taken midway between the two, and is known to half of what they differ by, or of what they can be known to.
    - *Further.* One of them is wrong, and nothing here says which. The report says how large the field looks to be, and neither the sensors' scales nor the wheels' sizes are written. With the size put right in the field's config, fit again: the logs say which walls each spot was measured from, so the spots move with them. If the size was right, the lane wasn't: tape it and push again. The last push there and back stands for the ones before it.
    - *Nothing to compare.* A lane that isn't square to the walls says little: at 30 degrees, a sensor that faces a degree aside reads as one with 1% more scale. The same goes for a session without a push, a robot with no sensor facing along it, and a push logged by a program made before December 2026: its lane was taped from both walls, so it's as long as the field is wide. (That leaves the wheels' sizes open too: make the program again, and push again.) Then what the sensors read long or short between them counts as doubt, so does how far a sweep began from its spot, and the report asks whether the field was measured.

    On the six-bar, on fields of 140.4 to 144 in, the report finds the size within 0.2 in, and once it's in the config each sensor's scale comes back within 0.002.
  - Readings are compared as logarithms. Those of beams that meet something more than 55 degrees off square, or nearer than 10 in, aren't used. A sensor needs 30 new readings. One that comes out more than 8% off isn't miscalibrated but misplaced: it's named too.
  - A delay is told by the IMU's readings, whose own age is known only to one of its 10 ms periods, which adds 3 ms to how well a delay is known. The config's `offset_in` is held fixed. See [sensor presets and calibration](sensor-presets.md#distance).
  - With each sensor's place and delay known, every reading is set against what it should have been, on the field clear of game pieces, for the rest:
  - *noise*: from each new reading against its neighbours (the second difference, which a slowly turning beam hardly curves), over beams within 40 degrees of square;
  - *range*: beams within 30 degrees of square come back out to here, and no further: known to where the last came back and the first didn't. Where all of them came back, as far as the sweeps reached, it's that at least; where they come back less and less often over several hundred mm, there's no one range. Neither is written;
  - *misses*: the angle and distance past which beams miss, by likelihood over a grid, and how often, from the beams well inside that (where a small error in the robot's pose can't move a beam across the edge), each beam counted once though several rows have it;
  - *confidence*: least squares of 63 less it, on how far past 0.2 m and how far off square.


### Pinned down, and what --apply writes
Every value has an uncertainty (one standard deviation: from the fit's Jacobian, the runs' spread, or how many readings told; readings close in time err together, so half a second of a run, or 30 degrees of a sweep, counts as one) and a tolerance; the logs **pin it down** when the uncertainty is within the tolerance:

| Value | Tolerance |
|---|---|
| wheel diameters (drive and tracking) | 0.5% |
| IMU common and directional scale errors | 0.0005 (1.8 degrees in 10 turns) |
| distance `scale` and `latency_ms` per port | 0.003 and 5 ms |
| tracking wheel `pos_in` | 0.15 in (odometry from it is off by twice that at the most, half a turn on) |
| `motor.natural_free_rpm` | 1% |
| `motor.free_current_a`, `coulomb_fraction`, `velocity_kp`, `battery.internal_resistance_ohm` | 10% |
| wheel friction and rolling resistance | 5% |
| `motor.voltage_cap` | 0.02 |
| IMU noise: heading, rate, bias walk | 20%, 25%, 50% |
| distance: `long_noise_fraction`, `short_noise_mm`; `confidence_per_m`, `confidence_per_deg` | 20%, 25%; 15% |
| distance: `max_range_mm`, `glancing_miss`, `glancing_deg`, `glancing_mm` | 100 mm, 0.1, 5 degrees, 250 mm |

`--apply` writes what the logs pin down and differs from the config's by more than half its tolerance, into the robot YAML in place (`vexsim/app/yamledit.py`): wheel diameters into each wheel, IMU gains, distance scale and latency, and tracking wheel fields into their respective sensors, the rest under `overrides` (a new `overrides:` section at the end if there's none). Every comment stays, and a comment at the top names the session (`# Calibrated from session SESSION on DATE`, replacing an earlier one). If the result isn't a valid config, the file is left as it was.

### The report
`SESSION/report/`:
- `report.md`: whether the held-out run matches, the warnings, what `--apply` writes, the drive model's `drive:` line and its C++ for a project on FBLib, then each step: its runs, a table of each value (before, after, how well it's known, pinned or not, and why one isn't written), the RMS difference of simulated against logged before and after, its notes and warnings.
- `changes.yaml`: what `--apply` writes, by where it goes (`overrides["motor.voltage_cap"]`, `drivetrain.wheels[0].diameter_in`, `sensors[6].scale_error`), and the drive line.
- with matplotlib: `free_spin.png` (the free spin against its replay, before and after), `held_out.png` (the held-out run against its replay) and `distance.png` (each sensor's readings against what it should have read, the misses marked).
- `report.json`: the same as data for the app's *Calibrate* page, with a digest of the robot's config as it was fitted (*Apply* refuses a config changed since). The command writes it as the page's fit does, so a session fitted at a terminal shows on the page, and *Apply* works on it; *report.md* and *changes.yaml* download from there.

### How well it works
The tests (`tests/test_calibration_sessions.py`, `pytest -m session`; CI runs them in a job of their own) run the program in vexsim on "real" robots that differ from their configs in ways the fit isn't told: wheels smaller than their configs say (2.70 in on team 1239E's six-bar, sold as 2.75; 3.21 in on `full_omni_6m`, whose config says 3.25), an IMU further off than the config says, omni friction 0.75 (vexsim's default is 0.9), roller friction 0.25, rolling resistance 0.13, rollers that slide at 0.03 m/s before they grip less (0.02), a balance point 0.4 in from where the config has it, 15% more yaw inertia than a uniform plate (10% less on `full_omni_6m`), voltage commands held to rated speed, and the real distance sensors (0.3% noise, 2300 mm range, 90% of beams lost past 45 degrees and 1500 mm, confidence falling 8 per meter and 0.25 per degree). The six-bar's config here is its file as it was before its own calibration, on December 26, 2026. The student runs the whole session, the six-bar's on an empty field and `full_omni_6m`'s on a practice field, `collect` takes the card, `calibrate` fits it:

| | 1239E's six-bar (`1239e_six_bar_cad.yaml`: a tracking wheel, 6 distance sensors) | `full_omni_6m` (two tracking wheels) | truth |
|---|---|---|---|
| wheel diameter | 2.6984 in left, 2.6981 in right | 3.2086 in | 2.70, 3.21 in |
| IMU scale error | −0.01821 | 0.00398 | −0.0182, 0.0040 |
| voltage cap | 1 | 1 | 1 |
| longitudinal, lateral, rolling | 0.751, 0.250, 0.130 | 0.749, 0.250, 0.130 | 0.75, 0.25, 0.13 |
| the rollers' speed | 0.030 ± 0.001 m/s | 0.032 ± 0.005 m/s | 0.03 m/s |
| balance point (ahead, to the left) | 0.21, 0.08 in | 0.41, −0.20 in | 0.21, 0.08; 0.40, −0.20 in |
| yaw inertia | 0.1428 kg·m² | 0.1416 kg·m² | 0.1428, 0.1415 kg·m² |
| tracking wheels | 2.7404 in; y −0.112 in | 2.0444 in; y −1.758 in; x −3.276 ± 0.06 in | as built: 2.7404; −0.112; and 2.0444; −1.759; −3.321 |
| distance noise, range | 0.32%, 2300 mm | 0.39% ± 0.04% (one sensor has few readings to tell it by), 2300 mm | 0.3%, 2300 mm |
| glancing misses | 85% ± 4% past 45° and 1500 mm | 92% ± 8% past 45° and 1500 mm | 90%, 45°, 1500 mm |
| confidence per m, per degree | 8.023, 0.249 | 7.989, 0.247 | 8, 0.25 |
| each distance sensor's scale, delay | within 0.0004; 10 to 11 ms | 0.0002 (by the push lane); 3 ± 4 ms | 0; 10 ms |
| held-out run (motor speed; tracking wheels; IMU rate) | 2.41 rpm (noise 2.58); 1.70 deg/s (1.55); 0.44 deg/s (0.51) | 3.00 rpm (3.05); 2.11 deg/s (2.01); 0.53 deg/s (0.45) | |

The motors (121 rpm, 0.15 A, 0.3, kp 2) and the battery (0.1 Ω) come back as vexsim's own, as they should, so `--apply` leaves them; the six-bar's free spin fits its 11 W drive motors, and its two 5.5 W ones keep vexsim's values. The six-bar's center travels up to 0.4 in from its starting spot in each sweep. The sweeps' fit finds that to about 0.2 in, and the median absolute relative error near square is 0.2% on each of the six ports. The tests also run it without its middle wheels: then its center travels 5.5 in or so, and every value still comes back within its tolerance. With other friction as well, the balance point elsewhere, or the robot put down half an inch and a degree off, a sensor's scale comes back within 0.004 and its delay within 6 ms. The [example report](img/guide/report_example.md) lists each sensor's scale and latency. A six-bar whose motor 7 runs backward and whose left and right distance sensors (ports 3 and 5) are swapped stops at the device check, and the error names both.

## The autonomous check
The last test of a session is the team's own autonomous: does the calibrated simulator drive it as the real robot does? The competition program, with vexsim's logger in it (`vexsim logger add`, or *Add vexsim's logger* on the app's *Autonomous check* tab; and `vexsim_log::start` in `autonomous()`), runs a routine on the real robot with a card in. Then:

1. **Before touching the robot**, put tape on the floor at two of its corners: front-left and back-right (the two furthest apart). Measure each mark from two walls: from the wall across the field's x (the `-x` or `+x` wall, as the plan's maps name them) and from one across its y.
2. **Check it** against the simulator:
```
vexsim calibration check-auton ROBOT.yaml vexsim_0007_left_40.csv --program MY_PROJECT --field FIELD.yaml --end "front-left: 23.5 from -x, 40 from +y; back-right: 35.25 from -x, 52 from +y"
```
The measurements read however they're written: `FL -x 23.5 +y 40, BR -x 35.25 +y 52` works too, and fractions (`23 1/2`). Several runs of one routine: give each log, and an `--end` for each, in order.

`vexsim/calibration/auton.py` works out where the robot ended from the two marks and the robot's shape (the corners are its outline's furthest front-left, front-right, back-left and back-right; marks further apart, or nearer, than those corners are by more than an inch get a warning). It finds the routine the log is of (the log's name without spaces and case: `Left 40` is `left40()`, and `L_5P` the routine FBLib's selector lists as L_5P; or `--routine`), and runs it in vexsim from the routine's `setPose` (the log's first pose, as `--follow` takes it), with `--seeds` seeds (3), in parallel. The game pieces stay on the field (the routine moves them). Each simulated run goes on after the period ends until the robot is still, as the real one was when it was measured: team 1239E's 2026-27 robot still moved 8 in after the buzzer at the end of its Left 40.

It **passes** when:
- the real end is within the pass marks of where the simulated runs ended (their mean), as a distance and as a heading; and
- through the run, the code's own pose (its first logged pose: LemLib's, say, or FBLib's on team 1239E's six-bar), real against simulated, is on average (RMS, time from the routine's `setPose`, the mean over the seeds) within the distance mark.

The run is in the verdict because the end alone can't always tell a calibrated simulator from an uncalibrated one: a routine's motions and localization can correct the robot's errors by its end. With several real runs, their ends' mean and their RMS's mean are what's judged; each run is in the report, with the spread of the real ends against the simulated ones'.

**The pass marks** are 2 in and 2 degrees, unless the team sets its own in `.vexsim/calibration.yaml` (in the folder vexsim runs in, or the nearest one above it that has one):
```yaml
max_distance_in: 2
max_heading_deg: 4
```
or with `--max-distance` and `--max-heading`. Marks finer than a tape measure tells (0.5 in, 1 degree) get a warning. So do marks tighter than the simulated runs' own spread: a run vexsim can't tell from its own could fail them.

**The report** (`--out`, or `LOG_check/` beside the first log) has `report.md`: the verdict, each run's measured end and each seed's, how far apart they are, the run's RMS, when the code's poses first came more than the mark apart (and stayed apart for half a second: a turn a few milliseconds early is apart for a moment only), where they were furthest, how much of the run was over the mark. And with matplotlib:
- `paths.png`: the field, the real code's path and the simulated ones', and each end's outline;
- `apart.png`: how far apart they are over time, against the mark;
- `readings.png`: the IMU's turn, each drive side's wheel travel and each distance sensor's readings over time, real against simulated, to show where they part.

The command also keeps the check with the app's checks, in the current folder's `.vexsim/checks/` (`checks/` in `VEXSIM_RESULTS_DIR`, if that's set), where the newest 20 stay: its report, its plots and a `result.json`, for the app's *Autonomous check* tab to list. It exits 0 when the check passes, 1 when it fails.

**How well it works.** Team 1239E's L_5P, from its six-bar program on FBLib with vexsim's logger added as a team adds it, on the simulated "real" six-bar of [How well it works](#how-well-it-works) (wheels 2.70 in, its IMU further off, omni friction 0.75, voltage capped, the real distance sensors) and the game's field, run twice, its ends measured to the quarter inch, against 12 seeds (`tests/test_calibration_sessions.py`):

| | the end, from the simulated | through the run (RMS) | at 2 in and 4 degrees |
|---|---|---|---|
| calibrated (the session's `--apply`) | 0.02 in, −0.6 degrees; 0.02 in, −0.6 degrees | 1.23 in; 1.71 in | passes |
| vexsim's default config | 0.65 in, 1.4 degrees; 0.65 in, 1.4 degrees | 3.37 in; 2.83 in | fails |

The calibrated simulation ends where the real robot did, and follows it through the run within the 2 in mark on average. The uncalibrated one ends near it too: the routine backs into a goal at its end, and FBLib's MCL corrects the position. But it gets there differently, 3.1 in from the real one through the run, parting from it in the open-loop pivot that opens the routine (its wheels, their grip, its balance and the motors' cap aren't the real ones), so it fails. The team's marks, 2 in and 4 degrees, are in its `.vexsim/calibration.yaml`: L_5P backs into its last goal and comes to rest against it at 90 to 93.5 degrees, by how squarely it came in (48 seeds), so one run, taped to the quarter inch, can be more than 2 degrees from the others' average. And about one run in eight takes a shorter way to its second pin, up to 8 in from the others' for two seconds (3 of 24, for the calibrated robot and the real one alike), so it's checked against 12 seeds, not the default 3. The real robot is the one that ran the session: with its sensors' own errors drawn again for each run, as another robot's would be, it took the shorter way in 14 of 24.
