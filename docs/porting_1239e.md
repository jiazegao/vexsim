# Porting a team's code: 1239E's RCL, MCL and autonomous routines

This guide ports team 1239E's 2026-27 robot code ([jiazegao/1239e_2026-27](https://github.com/jiazegao/1239e_2026-27), commit `fb5a42a`) into vexsim, step by step. The same steps work for any PROS 4 project. The result:
- the team's code, in `examples/pros_projects/1239e_2026-27`, with four marked edits (and three more for replaying the real robot's logs, [step 11](#11-compare-with-the-real-robot));
- the robot, in `examples/robots/1239e_2026-27.yaml`;
- the field as the team's localization models it, in `examples/fields/1239e_2026-27.yaml`;
- `examples/scripts/evaluate_1239e.py`, which runs every routine and measures the localization against the simulated truth.

All nine routines run to the end. With RCL and MCL, LemLib's pose ends within 2 in of the truth on every left-side routine and on skills, against 4–6 in with odometry alone. The simulation also turned up a likely bug in the right-side routines' MCL setup: see [step 9](#9-what-the-simulation-found).

![LemLib's pose vs. the true pose through each routine, with and without RCL and MCL](img/1239e_localization.png)

## What the code does
| Part | Files | What it does |
|---|---|---|
| LemLib chassis | `include/custom/configs.hpp` | Tank drive, 2 blue motors a side at 450 rpm on 3.25 in omni wheels; odometry from the drive motors and an IMU (no tracking wheels). The team edited LemLib's `pid.hpp` so PID gains are public and writable. |
| **RCL** (wall resets) | `RclTracking.hpp/.cpp` | Five distance sensors. A reading that looks square at a wall, and whose beam misses the listed obstacles, sets LemLib's x or y. The routines call it once at the start, with the front-left sensor (`startMcl(..., resetFront)`). |
| **MCL** (particle filter) | `MclTracking.hpp/.cpp` | 2048 particles every 30 ms. Motion from the drive motors and the IMU heading; weights from the five distance sensors against a map of walls, match loaders and bases. High sensors (9.12 in) see over the low bases, low ones (4.19 in) don't. Each update pulls LemLib's x and y 5% of the way to the estimate. Per routine, "masks" (lines) disable sensors whose beam would cross into the other half of the field. |
| Mechanisms | `lift_control.cpp` | A two-motor lift (120 motor degrees per inch) and an end effector (a 4:1 wrist and an intake), each with a PID task. `hardResetEffector()` homes the wrist against its stop. |
| Routines | `src/auton.cpp`, `auton_selector.cpp` | Nine routines, picked on an LVGL brain-screen selector: LemLib motions plus lift and effector macros. |
| Screen, logging | `util_funcs.cpp`, `FB_Logo.c`, `main.cpp` | Controller and brain displays, a logo image. Each autonomous routine is logged to the SD card with vexsim's logger ([step 11](#11-compare-with-the-real-robot)); until phase 14.2 the code logged MCL there instead. |

## 1. Take stock of what the code needs
List every device, library and system call, and check each against [what vexsim simulates](cpp.md#whats-simulated):

| The code uses | In vexsim | Action |
|---|---|---|
| Motors, IMU, distance sensors, controller, tasks, mutexes | Simulated | None |
| LemLib 0.5.6 | Built from source | None |
| LemLib with an edited `pid.hpp` | Wasn't supported | vexsim now compiles a project against its own complete copy of LemLib's headers when it differs, as the robot does |
| Lift, intake, wrist motors | Motors outside the drivetrain failed with `ENODEV`: the lift read `PROS_ERR_F` (infinity), so `scoreCup()`'s task would wait forever for it to come down | vexsim gained **mechanisms** |
| Low bases that only the 4.19 in sensors see | Elements blocked every beam, and the robot | Elements gained `height_in` and `solid: false`; distance sensors gained `height_in` |
| The IMU reads 360.91° per turn (`ScaledIMU`) | A random scale error per IMU | IMUs gained a measured `scale_error` |
| LVGL 9 selector, buttons and logo image | Didn't compile | vexsim gained an LVGL stand-in |
| `std::sqrtf`, `std::sinf` (newlib's `<cmath>`) | Missing in g++ 13's library | Added for g++ before 14 |
| `std::chrono` timers (`Timer`) | Wall-clock time, not simulated time | Edit the code (step 3) |
| Auton choice on the brain screen | Nobody can tap it | Edit the code (step 3) |
| `std::random_device` in MCL | Different every run | Edit the code (step 3) |
| SD card logs | No card unless `--sd FOLDER` names a folder to stand in for one; in the app, every run has one | None: without a card the routine isn't logged |
| Optical sensor (port 3) | Not simulated | None: only a debug display reads it. Note that the right distance sensor is also on port 3 in the code; one of them is on the wrong port. |

## 2. Copy the code and build it
Copy what the team wrote, and leave out what PROS installs:
```
mkdir -p examples/pros_projects/1239e_2026-27/include
cp -r TEAM/src TEAM/project.pros examples/pros_projects/1239e_2026-27/
cp -r TEAM/include/main.h TEAM/include/custom TEAM/include/lemlib examples/pros_projects/1239e_2026-27/include/
vexsim build examples/pros_projects/1239e_2026-27
```
- Left out: `firmware/`, `include/api.h`, `include/pros/`, `include/liblvgl/` (vexsim's shim replaces them) and `include/fmt/` (LemLib's, unchanged).
- `include/lemlib/` is copied because the team edited `pid.hpp`. The build says so:
  ```
  note: the project's LemLib headers differ from LemLib 0.5.6's (include/lemlib/pid.hpp); its code compiles against its own copies, as on the robot
  ```
  The edit only drops `protected:` and `const`, so the classes keep their layout and LemLib's own build links with them, as the robot's precompiled LemLib does.

The first builds stopped at `liblvgl/lvgl.h`, at `std::sqrtf`, and at `PID::kP` being protected (before vexsim used the team's `pid.hpp`). All three are handled in vexsim now, so the build succeeds.

## 3. Make four small edits, marked `// vexsim:`
Each edit is harmless on the robot: three are under `#ifdef VEXSIM`, and the fourth uses a clock the robot has too.

**Time from the brain's clock.** `Tracking_Util.hpp`'s `Timer` read `std::chrono::high_resolution_clock`, your computer's clock. In the simulator, the robot's time runs at whatever speed the simulation does, so RCL's and MCL's loop timing and sensor timeouts would be wrong. It now reads `pros::micros()`, which on the robot is the same clock:
```cpp
Timer(float timeoutMs_ = 0) : timeoutMs(timeoutMs_), startTime(pros::micros()) {};
float elapsedMs() const { return (pros::micros() - startTime) * 0.001f; };
```

**Pick the routine by name.** `runAuton()` reads the routine from `VEXSIM_AUTON`:
```cpp
#ifdef VEXSIM
    if (const char* name = std::getenv("VEXSIM_AUTON")) { /* set autonCount to the routine named */ }
#endif
```
`vexsim run --env "VEXSIM_AUTON=Right 40"` sets it. A name that doesn't match prints `VEXSIM_AUTON: no routine named "..."`.

vexsim can now pick routines without this edit: `vexsim run --routine right40`, or the **Routine** list in `vexsim ui`, runs `right40()` inside the team's own `autonomous()`, in place of the routine its selector picks ([README, section 9](../README.md#picking-an-autonomous-routine)), with the same result to the last digit. This repository's saved runs pick their routines that way; the edit stays for the evaluation script and for `startMcl`, which follows a real robot's logged path. (A routine's log is named for the routine the selector picked, so name it this way, not with `--routine`, when the log's name matters.)

**Repeatable randomness.** MCL seeded its particles from `std::random_device`, so no two runs matched. Under `#ifdef VEXSIM` it seeds from `VEXSIM_SEED`, which vexsim always sets to the simulation's `--seed`.

**Choose the localization, and say where to start.** Under `#ifdef VEXSIM`, `startMcl()` reads `VEXSIM_TRACKING` (see [Switching RCL and MCL](#switching-rcl-and-mcl)) and prints the `--start` that matches the pose it sets:
```
startMcl: pose (60, 0, 90); start the simulated robot with --start=60,0,0
```

## 4. Describe the robot
`examples/robots/1239e_2026-27.yaml` comes from the code wherever the code says, and is marked "assumed" where it doesn't.

| From the code | Robot config |
|---|---|
| `leftMotors({10, 9})`, `rightMotors({-19, -17})`, blue, 450 rpm, 3.25 in | `gearing`: blue, `ratio: "36:48"`; omni wheels at y = ±5.2 (10.4 in track width) |
| "6 wheels, 3 on each side" (`getDTWheelDegrees`), horizontal drift 2 | 6 omni wheels; the 5 in spacing is assumed |
| `ScaledIMU imu(16, 360.0, 360.91)` | IMU on port 16 with `scale_error: 0.002528`, so the team's correction has the error it was measured for |
| `RclSensor(&frontL_dist, -5.69, 4.66, 0, ...)` | `{type: distance, port: 1, pos_in: [4.66, 5.69], heading_deg: 0, height_in: 9.12}` |
| `liftMotors({-7, 21})`, `LIFT_GEAR_RATIO 120` deg/in, heights 0–50 in | mechanism `lift`: blue, stops at 0 and 6300°, a 0.3 N·m load (assumed: about 2.5 kg on a 1 in spool) |
| `effectorRotateMotor(-4)`, green, 4 motor degrees per wrist degree, 0–165° | mechanism `effector_wrist`: a 5.5 W motor (`cartridge: 5.5w`), `ratio: "12:48"`, stops at 0 and 190° (upper stop assumed) |
| `frontIntakeMotor(20)`, blue; `effectorIntakeMotor(-5)`, green | mechanisms `front_intake` (blue) and `effector_intake` (a 5.5 W motor) |

**The 5.5 W motors.** Every motor the team's code declares green or red is a 5.5 W motor (the team says so), so the effector's two are. With them the robot's nine motors come to 88 W, the V5RC motor rule's limit, and count as eight in the brain's sharing of current, so no motor is held below its 2.5 A. Until phase 17 added the 5.5 W motor they were green 11 W motors here, and the brain shared its 20 A among nine, 2.2 A each, the drive's included: the results below are the 5.5 W motors'.

**Converting sensor mounts.** RCL gives `(h, v, a)`: inches right and forward of the center, and an angle clockwise from forward. vexsim uses inches forward and left, and degrees counter-clockwise: `pos_in: [v, -h]`, `heading_deg: -a`. MCL's `sensor_mounts` table (forward, left, counter-clockwise radians) gives the same numbers, which checks the conversion. Its comments give each sensor's height.

**Assumed, so measure them:** mass (7 kg), footprint (14 × 12.5 in), CG height, wheel spacing, and the mechanisms' loads, stops and friction. Then calibrate the drivetrain against the real robot ([calibration.md](calibration.md)). Until then, read the results as "how this code behaves on a robot like this", not as predictions for the real one.

## 5. Describe the field
`examples/fields/1239e_2026-27.yaml` is the field MCL's map describes, so the simulated sensors see what MCL expects:

| MCL / RCL | Field element |
|---|---|
| Walls at ±70.2 in (`FIELD_HALF_LENGTH`, their measured field) | `size_in: [140.4, 140.4]` |
| `universal_match_loaders`: 4 × 4 in boxes at the side walls | 4 solid rects, cut off at the wall |
| `high_center_base`: a 3.19 in circle every sensor sees | a solid circle with no height |
| `low_center_base` and `low_neutral_bases`: 5.6 in and 5 in squares only low sensors see | rects with `height_in: 6` (between the two sensor heights) and `solid: false`, since the routines drive onto the bases |
| RCL's `alliance_base` circles (MCL leaves them out) | 5 × 5 in rects like the neutral bases (assumed) |

Game pieces (cups and pins) are left out. vexsim's mechanisms don't pick anything up, and nothing in the localization depends on pieces.

Check both files: `vexsim validate-config examples/robots/1239e_2026-27.yaml --field examples/fields/1239e_2026-27.yaml`.

## 6. Run a routine
The routines start with `chassis.setPose(60, 0, 90)` (left side) or `(-60, 0, -90)` (right side, and `alliance1pin`). LemLib's θ is clockwise from +y, so vexsim's heading is 90 − θ:
```
vexsim run examples/robots/1239e_2026-27.yaml --program examples/pros_projects/1239e_2026-27 \
    --field examples/fields/1239e_2026-27.yaml --start=60,0,0 --env "VEXSIM_AUTON=Left 40"
```
For a right-side routine, use `--start=-60,0,180`; the console's `startMcl:` line says which. `--headless` prints how far LemLib's pose was from the truth:
```
[   2.01] startMcl: pose (60, 0, 90); start the simulated robot with --start=60,0,0
autonomous finished at t = 17.39 s
  true pose      x   39.51  y   19.52  heading  204.3
  estimated pose x   39.45  y   19.21  heading  204.3
  the robot code's pose vs. the true one during autonomous: mean 1.58 in, max 7.58 in (at 12.7 s), final 0.35 in; heading mean 0.51, max 4.7 deg
```
`--record run.csv` logs the true pose, LemLib's (`est_*`), every motor, and each mechanism's angle (`lift_deg`, `effector_wrist_deg`, ...). For example, in Left 40 the wrist steps through the code's 90°, 165° and 60° angles, and `setLift(8)` raises the lift to about 960 motor degrees.

**If LemLib's pose looks stuck at (0, 0, 0).** `chassis.setPose()` works, and LemLib's pose shows up as the estimate (blue in the viewer). Two things make it look stuck:
- **The simulated robot didn't start where the code thinks it is.** Without `--start`, the robot starts at the field center. The routine's `setPose(60, 0, 90)` takes effect, but in the same instant RCL's front sensor measures the wall 65 in away instead of 5, and moves x back to where the robot really is, near 0. The estimate is then right about the robot, but the robot is in the wrong place. Pass the `--start` the `startMcl:` line gives.
- **Driver mode.** `--mode driver` runs `initialize()` and `opcontrol()`, not a routine. `initialize()` sets LemLib's pose to (0, 0, 0), which faces +y. Nothing else sets it, and neither RCL nor MCL runs, so the pose only changes as you drive. Start the robot facing +y, as that pose does, but off the center, where a pole stands: `--start=0,-48,90`. LemLib's axes then match the field's, with their origin where the robot started; facing any other way, they're turned from the field's. (In `--mode match` the routine runs first, and its MCL task keeps running through driver control, as on the robot.)

### Switching RCL and MCL
The team's code layers three kinds of localization, with no switch between them:

| Layer | When it runs | How the team's code turns it off |
|---|---|---|
| LemLib odometry (drive motors and IMU) | always, from `chassis.calibrate()` in `initialize()` | it can't be; the others correct it |
| RCL | only as one-shot resets: `startMcl(x, y, θ, resetFront, resetLeft, resetBack, resetRight)` resets from each sensor whose flag is true (every routine passes `resetFront` only). Its background loop (`RclMain.startTracking()`) is never started. | pass `false` for every flag |
| MCL | from `startMcl()`, which calls `MclMain.startTracking()`: a task that updates every 30 ms and, because the constructor's last argument (`autoSync`) is `true`, pulls LemLib's x and y 5% of the way to its estimate each update | don't call `startTracking()`, or `MclMain.stopTracking()`; or construct it with `autoSync = false` (it runs but doesn't touch LemLib); or `MclMain.setDistSyncProp(0)`. `disableSens(i)` and `disableSensFor(i, ms)` mute single sensors, and `setObstacles()` sets the masks. |

In the simulator, the port's `VEXSIM_TRACKING` switch does this without editing the code:

| `--env VEXSIM_TRACKING=` | RCL reset | MCL |
|---|---|---|
| `rcl+mcl` (default) | yes | yes |
| `mcl` | no | yes |
| `rcl` | yes | no |
| `odom` | no | no: LemLib's odometry alone |

```
vexsim run examples/robots/1239e_2026-27.yaml --program examples/pros_projects/1239e_2026-27 \
    --field examples/fields/1239e_2026-27.yaml --start=60,0,0 --env "VEXSIM_AUTON=Left 40" --env VEXSIM_TRACKING=odom
```
Without a code edit, you can also unplug the distance sensors by deleting them from a copy of the robot config: RCL and MCL then get no readings. That is close to `odom` but not identical, since MCL still runs on dead reckoning and still pulls LemLib toward it (within half an inch on these routines).

## 7. Evaluate the localization
```
python examples/scripts/evaluate_1239e.py --seeds 6 --plot errors.png
```
The script runs every routine once per seed and localization mode (`VEXSIM_TRACKING`; `--tracking` picks the modes, by default `rcl+mcl,odom`). Every mode starts from the same slightly-off start (hand placement: σ 0.5 in in x and y, 1° in heading) with the same sensor noise.

Results with 6 seeds and all four modes (`--seeds 6 --tracking rcl+mcl,mcl,rcl,odom`; position error between LemLib's pose and the truth, inches; mean over the seeds):

| Routine | Time (s) | RCL + MCL: mean / max / final | MCL only | RCL reset only | Odometry only |
|---|---:|---:|---:|---:|---:|
| Left 40 | 15.3 | 1.5 / 6.0 / 1.7 | 1.4 / 5.5 / 2.2 | 4.5 / 7.0 / 5.4 | 4.5 / 6.8 / 5.2 |
| Left 30 | 13.7 | 2.6 / 7.9 / 0.8 | 1.4 / 6.0 / 0.9 | 3.8 / 5.5 / 3.9 | 4.1 / 5.7 / 4.1 |
| Left 30_10 | 16.9 | 1.0 / 4.2 / 0.3 | 1.2 / 5.0 / 0.3 | 3.8 / 6.6 / 5.8 | 4.0 / 6.9 / 6.1 |
| skills | 17.3 | 1.6 / 7.5 / 0.6 | 1.6 / 7.3 / 0.7 | 3.6 / 4.9 / 4.6 | 3.8 / 5.1 / 4.8 |
| Right 40 | 15.8 | 3.0 / 8.5 / 3.3 | 2.7 / 7.6 / 2.1 | 4.4 / 6.8 / 4.5 | 4.4 / 6.9 / 4.5 |
| Right 30 | 13.3 | 4.3 / 10.8 / 3.3 | 8.8 / 21.6 / 16.0 | 4.6 / 6.8 / 6.5 | 4.7 / 6.8 / 6.6 |
| Right 30_10 | 15.5 | 3.2 / 9.6 / 0.7 | 5.5 / 12.3 / 7.4 | 2.0 / 4.3 / 3.6 | 2.0 / 4.4 / 3.6 |
| Right 20_10 | 13.6 | 5.5 / 13.4 / 1.3 | 5.5 / 12.3 / 4.3 | 3.5 / 5.4 / 5.1 | 3.6 / 5.6 / 5.1 |
| alliance1pin | 8.1 | 2.2 / 5.4 / 0.5 | 2.0 / 5.1 / 0.6 | 1.4 / 2.2 / 1.9 | 1.4 / 2.1 / 1.7 |

The plot at the top shows seed 0 in every mode. The 216 runs take about 3 minutes on 4 cores.

The browser app (`vexsim ui`) has this evaluation saved as sweeps, on its *Sweeps* page: *1239E: localization* is the 216 runs above, and *1239E: RCL + MCL vs odometry* the script's default. A sweep gives the script's numbers exactly, and shows each routine's error over time beside the table; any of its runs can be watched again on the field ([README, section 7](../README.md#7-the-browser-app-vexsim-ui)).

## 8. Read the results with their limits in mind
- **Assumed robot and field.** The mass, wheel spacing and element heights are guesses (steps 4 and 5). How far an omni-wheel robot slides in a hard turn depends on them, so the odometry errors are this simulated robot's, not the real one's.
- **The distance sensor is a ray.** The real sensor has a cone of view, so it catches edges the ray misses. Its confidence reads 63 whenever it sees something; RCL rejects readings below 60, and MCL widens its error model as confidence drops, so on the robot both see fewer, noisier readings at long range and steep angles.
- **Sensor timing.** Distance readings come about every 33 ms, 10 ms old; the IMU every 10 ms, 5 ms old (estimates, [models.md](models.md#sensors-vexsimdevices)). MCL compares old readings with the current heading, which matters in fast turns.
- **No other robots, no game pieces,** and no compute time: on the brain, 2048 particles take part of each 30 ms cycle.

## 9. What the simulation found
**On the left side, RCL and MCL do their job.** LemLib's drive-motor odometry ends 4–6 in off, mostly from fast turns, when the omni wheels skid sideways and the motor encoders can't tell. MCL pulls it back to within 2 in by the end. Mid-routine peaks of 4–8 in come right after the hardest turns, and mostly last about a second.

**The RCL start reset is accurate but small.** On its own it removes the placement error along x, and its mean error is the same as odometry alone's or a little below. Its effect on MCL is mixed: MCL without it does better on some routines (Left 30 averages 1.4 in instead of 2.6, and Right 40 ends 2.1 in off instead of 3.3) and much worse on others (Right 30 ends 16 in off instead of 3.3, Right 30_10 7.4 instead of 0.7). The reset moves MCL's starting estimate by under an inch, so this is MCL's sensitivity to where it starts (below), not a problem with RCL.

**On the right side, MCL often makes it worse than odometry alone, until the end.** Its peaks are higher on every right-side routine (5.4 to 13.4 in on average, against 2.1 to 6.9 with odometry alone), and `Right 20_10` averages 5.5 in with RCL and MCL against 3.6 with odometry alone. It still ends closer on each: 0.5 to 3.3 in, against 1.7 to 6.6. The likely cause is `rightAutonObstacles`, the masks for the right-side routines. They are `leftAutonObstacles` rotated **90°**: every point (x, y) becomes (−y, x). But the right-side start, (−60, 0) facing −x, is the left-side start rotated **180°**. So the masks fit a robot starting at the top of the field. At the right-side start they leave MCL two of its five sensors, where the left side gets four, and as the robot moves they hide some useful beams while letting through some that cross the far half.

Rotating the left masks 180° instead, `(x, y) -> (-x, -y)`, gives:
```cpp
inline std::vector<Line_> rightAutonObstacles = {
    {{72.0, -72.0}, {-32.0, 32.0}},
    {{-32.0, -32.0}, {72.0, 72.0}},
    {{-32.0, 32.0}, {-32.0, 72.0}},
    {{-32.0, -32.0}, {-32.0, -72.0}}
};
```
With those masks, same seeds:

| Routine | Team's masks: mean / max / final | 180° masks: mean / max / final |
|---|---:|---:|
| Right 30 | 4.3 / 10.8 / 3.3 | **1.3** / 7.7 / 5.1 |
| Right 30_10 | 3.2 / 9.6 / 0.7 | **1.1** / **4.6** / 0.6 |
| alliance1pin | 2.2 / 5.4 / 0.5 | **0.5** / **1.1** / 0.6 |
| Right 20_10 | 5.5 / 13.4 / 1.3 | **2.6** / 10.1 / 3.1 |
| Right 40 | 3.0 / 8.5 / 3.3 | 2.3 / 11.2 / 7.0 |

The mean error drops on all five routines, and the peaks on four. Right 30, Right 20_10 and Right 40 end further off on average, though. On three of Right 30's six seeds, LemLib stays within about 2 in of the truth until the routine's last fast drive, and then MCL pulls it 9–10 in behind the robot; with odometry alone, LemLib follows that drive. One Right 40 run loses track (below).

The port keeps the team's masks, since this is their call. The fix is worth trying on the real robot: compare MCL's SD-card logs for a right-side routine with each set of masks.

**MCL can lose track after a fast turn, and then stay lost for seconds, or to the end.** The worst runs (2 of the 30 with the 180° masks averaged over 5 in; it happens on the left side too, as in Left 30 with seed 2) follow one pattern:
1. During a fast turn, the drive-motor odometry slides several inches, and the distance readings, up to about 40 ms old, are compared with the current heading.
2. The particle cloud ends up a few inches from the truth with none of its 2048 particles near the robot. With most beams masked, the few valid readings can't pull it back. Every particle disagrees with them about equally, so resampling changes nothing.
3. Each update pulls LemLib toward the wrong estimate. In the Left 30 trace, the robot sits against the center post at x = 8.5 while LemLib's x walks from 26 to 30, though the back sensor, the only one unmasked, reads the wall 61 in away, where it really is.

Ideas to try, in the simulator first: skip MCL updates (or LemLib syncing) while turning fast; inject a few random particles, or call `uniform_reset()`, when every particle's weight collapses. Also, nothing in RCL or MCL corrects the heading (`THETA_SYNC_PROP` and `IMU_VARIANCE` are 0), so a robot placed 1° off stays 1° off all routine; the front pair, both facing the wall at the start, could measure it.

## 10. Keep the port up to date
The port is a copy of commit `fb5a42a`. To bring in newer code, copy the team's `src/` and `include/custom/` again, then reapply the `// vexsim:` edits (the four above, the three in [step 11](#11-compare-with-the-real-robot), and the comment above `moveForward` in `util_funcs.hpp` that tells the autonomous maker how it moves the robot, [README, section 9](../README.md#autonomous-routes)), and the switch to vexsim's logger ([step 11](#switching-the-teams-code-to-vexsims-logger)). Or apply them in the team's own repository: each `// vexsim:` edit is inert on the robot (`#ifdef VEXSIM`, or `pros::micros()`), and the logger is for the robot, so the team's code would then run in vexsim unchanged.

## 11. Compare with the real robot
Each autonomous routine logs itself to the robot's SD card with vexsim's logger ([README](../README.md#vexsims-logger)): every device, LemLib's pose, MCL's and MCL's spread, in `vexsim_0001_left_40.csv` and so on. The simulated robot writes the same log with `--sd FOLDER`, which stands in for the card:
```
vexsim run examples/robots/1239e_2026-27.yaml --program examples/pros_projects/1239e_2026-27 \
    --field examples/fields/1239e_2026-27.yaml --env "VEXSIM_AUTON=Left 40" --start=60,0,0 \
    --headless --sd card
```
`vexsim run --follow card/vexsim_0001_left_40.csv` drives the simulated robot along the path a log's code believed it took (its first pose, LemLib's here), from where its routine's `setPose` put it; `vexsim ui` follows these logs the same way, MCL logs too, beside the robot replaying them, and its run bar's *Follow a robot's log* lists them ([README, section 7](../README.md#7-the-browser-app-vexsim-ui)). Two `#ifdef VEXSIM` hooks make following possible (`VEXSIM_AUTON=startMcl` starts MCL alone, and `VEXSIM_BRAKE` sets driver control's brake mode), and a third draws MCL's rays, particles and spread on the field (the port's [README](../examples/pros_projects/1239e_2026-27/README.md)).

In the app, each run of the port has an SD card of its own. The run's *Files*, on the timeline beside *CSV* and in each row of *Runs*, list what the code wrote there: the routine's log, and for [the six-bar port](#12-the-teams-six-bar-robot) the team's MCL log too (`mcl_log1.1239e`), each to play on the field, follow or download, and a robot log to fit (*Quick fit*). *SD card folder*, under the run bar's *More*, is `--sd`: a folder of the workspace's that stands in for the card from run to run, so what the code keeps there carries over as on the robot: the logger's count (`vexsim_count.txt`), the six-bar port's MCL log count (`DATA.1239e`) and the PID tuner's `PIDValues.1239e`. A saved run keeps it (`sd:` in `.vexsim/launch.yaml`).

[1239e_real_vs_sim.md](1239e_real_vs_sim.md) compared five of the real robot's MCL logs with the simulated robot driving the same paths. That needed the code's own MCL log, which phase 14.2 removed with the script that did it; the page stays as the record of what it found, and the script is in the history (`examples/scripts/replay_1239e_mcl_log.py`, last in commit `f8225cb`).

### Switching the team's code to vexsim's logger
The team's own repository is newer than this port's copy, so here are the changes by what they do, to make there as they were made here:
1. **Copy in the logger:** `vexsim logger add PATH/TO/THE/PROJECT` adds `include/vexsim_log.hpp` and `src/vexsim_log.cpp` (in the app, *Add vexsim's logger* on the *Calibrate* page's *Autonomous check* tab, for the project picked there).
2. **Take out the MCL log**, everything that only served it:
   - `util_funcs.cpp` and `.hpp`: `initLog()`; and its call in `main.cpp`'s `initialize()`.
   - `configs.hpp`: `MCL_Log_Format` and `mclLogType`, `mclLog` and `mclLogTimer`.
   - `MclTracking.cpp`: `LogType`, `LogData`, `log_queue`, `log_mutex` and `asyncLogTask`; the `SENSOR` record in `update_weights()` and the `PARTICLE` one in `get_estimate()`; `startAsyncLogger()` and `stopAsyncLogger()` (and its call in the destructor); the `SCREEN` print in `startTracking()`'s task; `#include <queue>`.
   - `MclTracking.hpp`: `LOG_AMOUNT`, `LOG_RATIO`, `logMcl()` and the two logger functions.
3. **Keep MCL's spread**, for the log: `logMcl()` becomes `updateSpread(Pose around)`, which stores the particles' standard deviation in a new member, `Coord spread`, with `Coord getSpread()` to read it; `updateMcl()` calls `updateSpread(estimate.first)` where it called `logMcl()`.
4. **Log each routine:** in `main.cpp`, an `initRoutineLog()` called from `initialize()` adds the poses and the spread to every log (`vexsim_log::pose("lemlib", ...)` from `chassis.getPose()`; `vexsim_log::pose("mcl", ...)` from `MclMain.getRawMcl()`, its theta through `stdToVex`; `vexsim_log::value("mcl_spread_x", ...)` and `"mcl_spread_y"`) and rumbles the controller without a card, as `initLog()` did; `autonomous()` ends with `vexsim_log::stop();`. In `auton_selector.cpp`, `runAuton()` starts the log, named for the routine, just before running it, when a card is in: `if (pros::c::usd_is_installed()) vexsim_log::start(name);`.

The port's `main.cpp`, `auton_selector.cpp` and `MclTracking.cpp` show each change in place.

## 12. The team's six-bar robot
The `six-bar` branch of the team's repository (commit `e625439`, 2026-11-25) is the code for its next robot: a six-motor drive on 2.75 in omni wheels with a vertical tracking wheel, six distance sensors, and a six-bar lift with a claw, claw rollers and a front intake; two match routines (LEFT 5-PIN, RIGHT 5-PIN) and a skills routine. It's ported the same way, as a project of its own beside this one: [examples/pros_projects/1239e_six_bar](../examples/pros_projects/1239e_six_bar/README.md), with [`examples/robots/1239e_six_bar.yaml`](../examples/robots/1239e_six_bar.yaml) and [`examples/fields/1239e_six_bar.yaml`](../examples/fields/1239e_six_bar.yaml).

1. **Take stock** (step 1). Nothing new to simulate: motors, an IMU, a rotation sensor as a tracking wheel, distance sensors, LemLib 0.5.6 with the team's `pid.hpp`, the LVGL selector. One thing the simulator can't do as the robot is built: pick up pins and cups. (Its four 5.5 W motors, the drive's two and the claw's, were simulated as 11 W ones until phase 17 added the 5.5 W motor. The drive's are the first motor a side, 15 and 8, which `initialize()` sets green; the team's README says the third, which the team says is wrong.)
2. **Copy and merge** (steps 2, 3 and 11). The branch left `main` after `fb5a42a`, the commit this port copied, so this port's edits carry over: a three-way merge of `fb5a42a`, this port and the branch, file by file (`git merge-file`), brought every `// vexsim:` edit and the switch to vexsim's logger in, with conflicts in five files where both had changed the same lines (the MCL log, which the port removed and the branch kept; the skills routine; `startMcl()`'s new check for distance sensors). `VEXSIM_AUTON` also takes `Skills`, for the selector's Skills button.
3. **Describe the robot** (step 4), from `configs.hpp` and `MclTracking.hpp`: the drive's ports and 450 rpm, the 11.41 in track width, `TrackingWheel(&vertRotation, 2.75, 0)` on reversed port 9, and the six distance sensors, with the heights `configs.hpp`'s notes give (2.08 to 5.53 in). The lift is the match robot's, motor 19 alone: the team's README says motor 20 is plugged in for skills only.
4. **Describe the field** (step 5). Heights matter more here. This port's field made every base 6 in, which only had to fall between its robot's 4.19 and 9.12 in sensors; the six-bar's are 2.1 to 5.5 in high, around and below the bases' tops, and its map's notes give the center base (5 in), the neutral bases (5.8 in) and the alliance bases (3.25 in). MCL's map now has the 12 pins and cups too, which the field has as fixed elements the robot drives through: as movable pieces, the ones a routine grabs got flung across the field.
5. **Run and evaluate** (steps 6 and 7): the saved runs *1239E six-bar: LEFT 5-PIN*, *RIGHT 5-PIN*, *Skills* and *driver* (since the port below, *L_5P*, *R_5P*, *L_4P_E*, *Skills* and *driver*), and the sweep *1239E six-bar: RCL + MCL vs odometry* (now over the four routines). All three routines run to the end, and with RCL and MCL each ends closer to the truth than with odometry alone, on average.

What it found, with the numbers in the port's README: since 11/23, MCL's map has the four low sensors seeing over the center and alliance bases, which, at the heights the notes give, they mostly can't, and on RIGHT 5-PIN that cost one seed in six its track; and `setPinAndCupVisibility()` does the opposite of its name, so a grabbed pin stays in MCL's map. The right side's masks are now the left ones mirrored the way the right routine mirrors the left one, so the mask problem in [step 9](#9-what-the-simulation-found) doesn't arise.

**Ported again** (2026-12-04) from `0fdd635`: `1862a9e`, the code the team's MCL review left (its findings are [docs/research/1239e_mcl_sensor_packet.md](research/1239e_mcl_sensor_packet.md)), and the mirrored right-side routines. This time it started from the team's files and put the same marked edits back in, by hand where the team had changed the lines around them, and kept the team's own MCL log (`mcl_log<N>.1239e`, every update) beside vexsim's logger, so a simulated run's log scores with the same tools as a real one's. Two edits are new: `autonomous()` now calls one routine itself, so it goes through `runAuton()` when `VEXSIM_AUTON` is set; and the robot's IMU has the scale error the code now corrects (−1.5714%). The routines are the selector's ten (`L_5P` to `R_4P_E`), `soloAWP` and `skills`; the five-pin ones set their pose in a helper (`leftGeneralStart()`), which vexsim's routine list now follows. The saved runs start the robot where the team's logs put it, at x ≈ 62 against the routines' nominal 57. What it found: every routine opens with an open-loop pivot that the simulated robot, uncalibrated, turns about 200° in where the real one turns 120°, sliding 25 in sideways that its one forward-tracking wheel can't see; until the robot is calibrated (phase 25.8), its numbers say more about that than about MCL.

**And again** (2026-12-05) from `b9ba5a3`, the next day's: new routes (the left opening at −21 of 127 where it was −16, and waits, timeouts and claw calls changed in every routine), a lift macro height (`TOGGLE_STACK`), the claw at 200 rpm and held, and `autonomous()` back on the selector's `runAuton()`, which reads `VEXSIM_AUTON` as before, so the edit that sent it there went. The MCL code and `configs.hpp` didn't change. The routes, auton, lift and claw files came over as the team has them; `main.cpp` took the team's changes around vexsim's lines.

## 13. The six-bar program on FBLib
[FBLib](fblib.md)'s `six-bar` branch (`678bcd4`, 2026-12-08) is the team's six-bar program at `6e8f735` (12/7) moved onto FBLib: FBLib's chassis, motions, MCL, RCL and selector in place of LemLib's and the team's own, with the team's files, names, numbers and routes. It is in this repository as a project of its own: [examples/pros_projects/1239e_six_bar_fblib](../examples/pros_projects/1239e_six_bar_fblib/README.md).

**Ported** (2026-12-09) from `678bcd4`, on FBLib's `main`, which hasn't FBLib's support for the simulator (its branch `claude/vexsim-integration`):
1. **Take stock** (step 1). The devices are the six-bar's (`configs.hpp`'s ports, drive, tracking wheel and sensor mounts are the team's), so its robot and field files fit as they are. FBLib comes as source in the project, so there's nothing new to build. Without FBLib's support, nothing tells vexsim FBLib's pose, nobody can pick a routine (FBLib's selector runs nothing until an alliance color is tapped), MCL seeds itself from `std::random_device`, and the selector's preview of a routine, a dry run in a task of its own, would still be running when a simulated autonomous starts, the moment `initialize()` returns.
2. **Copy and build** (step 2): `project.pros`, `include/main.h`, `include/custom/`, `include/FBLib/` and `src/`. It built unchanged, in 4 s, and its autonomous ran nothing.
3. **Edit** (step 3). The LemLib port's edits where the program has the same code (the clock, the routine by name, `startMcl()`'s `--start` and `VEXSIM_TRACKING`, the field told what the routine took and scored, and `VEXSIM_BRAKE`), and three in FBLib, each where FBLib's own support makes it (the pose reported, MCL seeded from `VEXSIM_SEED`, the first preview waited for).
4. **vexsim** reads the program as it reads the team's: its routine list takes FBLib's `setPose({x, y, FBLIB::vexToStdRad(theta)})` as a routine's start, and the team's MCL log, which the branch writes after each FBLib update with `nan` for what FBLib doesn't report (its particles, the odometry step, the `set_pose()` count, the compute time), reads, scores and replays.

**And again, with FBLib's support** (2026-12-09), from FBLib's branch `claude/six-bar-vexsim` (`9964d19`): the `six-bar` branch with `claude/vexsim-integration` merged in (FBLib's pull requests #3 and #4, open). The branch makes each of the edits above itself, through FBLib's simulator API, which is the robot's value or nothing on the robot: the clock; `tracking`, `localize` and `brake` as settings of the program's (`FBLIB_TRACKING`, ...) where the port read `VEXSIM_` variables; the field told by `simulator::setElement`; the routine picked by FBLib's selector (`FBLIB_AUTON`, where `runAuton()` read `VEXSIM_AUTON`). It adds what the rest of vexsim's tools need: a benchmark's task first in `autonomous()`, each selector routine registered beside its function (`FBLIB_AUTON("L_5P", left5pin);`, so vexsim can tell which function each name runs), `// vexsim:` comments on the helpers the maker draws (`moveToPoint()`, `moveForward()`, `wait()`), and its own `moveToPoint()` motion's target. So the copy is the branch as it is, with no edits of its own, and its runs list their motions, take settings, open in the maker and run benchmarks. vexsim needed two changes for it: an FBLib project's routines are FBLib's wherever its FBLib can run them by name, even beside 1239E's `auton.hpp`; and a sweep builds each routine it runs by its name on its own.

5. **Run and evaluate** (steps 6 and 7): the saved runs *1239E six-bar on FBLib: L_5P*, *R_5P*, *L_4P_E* (each picked on the selector), *Skills* (by its name), *driver*, *sensors as logged: L_5P* and *replay an MCL log* (driver control, `FBLIB_LOCALIZE=on`); the sweeps *1239E six-bar on FBLib: RCL + MCL vs odometry* (`FBLIB_TRACKING`) and *1239E six-bar: on FBLib vs on LemLib*; the benchmark `examples/scenarios/1239e_six_bar_fblib_turn_90.yaml`.

What it found (its README has the tables; simulation, not the robot): every routine runs to its end on FBLib's motions and the team's timeline, R_5P at 15.19 s, past the 15 s, as its LemLib version does. On the uncalibrated robot the opening pivot decides each run, as on the LemLib port: with RCL and MCL, FBLib ends within 2 in on 3 or 4 seeds of 6 of each match routine and within 2.6 in on every seed of skills, where odometry alone ends 7 to 23 in off. On the robot as the team's logs show it, L_5P stays within about an inch on every seed, as the LemLib port's does (1.0 in on average against 0.8). FBLib's support changed none of it: the second port's runs gave the first's numbers to the decimal, but for one routine whose seeds now start autonomous at another moment. The team's routes changed between the two ports' commits (12/5 and 12/7), so these compare the team's two latest programs, not the libraries alone.

## Porting your own team's code
The same steps apply:
1. Take stock of devices, libraries and system calls ([cpp.md](cpp.md#whats-simulated)).
2. Copy `src/` and your own headers, and run `vexsim build`.
3. Replace wall-clock time with `pros::millis()`/`micros()`, and read the routine's name from an environment variable under `#ifdef VEXSIM`.
4. Write the robot config from your code's ports and offsets; measure the rest, then [calibrate](calibration.md).
5. Write the field config, with element heights if your sensors care about them.
6. Run each routine, and compare the pose your code believes with the truth.
