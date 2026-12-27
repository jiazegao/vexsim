# 1239E six-bar on FBLib, in vexsim

Team 1239E's program for its six-bar robot on [FBLib](https://github.com/jiazegao/FBLib), from FBLib's `six-bar` branch: FBLib's pull request [#8](https://github.com/jiazegao/FBLib/pull/8) was merged into `six-bar` as [`b5e57bc`](https://github.com/jiazegao/FBLib/tree/b5e57bc) on 12/25, and the copy is `six-bar`'s files at that commit, but for where the side distance sensors sit: measured on the robot on 12/26, 4.5 in behind its middle, in FBLib as [`12ef8b9`](https://github.com/jiazegao/FBLib/commit/12ef8b9). #8 brings the motions FBLib gained ([#7](https://github.com/jiazegao/FBLib/pull/7), merged into `main` the same day) and changes only FBLib's own files. The program sets no bend limit, so its routines drive as they did, to the last digit. [#6](https://github.com/jiazegao/FBLib/pull/6) before it (merged as `1eec945` on 12/10) has FBLib's MCL show the simulator what it does with the distance sensors. That is the team's own program (FBLib's `six-bar` at `678bcd4`: their `six-bar` branch at `6e8f735` of 12/7, with LemLib's chassis and motions, the team's own MCL and RCL and their selector replaced by FBLib's) with FBLib's support for the simulator merged in ([docs/fblib.md](../../../docs/fblib.md)) and the few lines the program needs to use it. Two of FBLib's pull requests brought them there, both merged on 12/9: [#3](https://github.com/jiazegao/FBLib/pull/3) (the support, into FBLib's `main`) and [#4](https://github.com/jiazegao/FBLib/pull/4) (this, into `six-bar`). The team's files, names, numbers and routes are kept; the section "Six-bar branch" of [FBLib's README there](https://github.com/jiazegao/FBLib/blob/b5e57bc/README.md#six-bar-branch) lists every change made for FBLib and for the simulator. The program hasn't run on the robot yet.

The robot is the six-bar as its CAD has it, [`examples/robots/1239e_six_bar_cad.yaml`](../../robots/1239e_six_bar_cad.yaml): its wheels' places, gearing, outline (with the back V a goal sits in) and the lift's cartridge from the CAD, the middle pair of its six omni wheels, which the CAD leaves out, from the team (midway between the others, as assumed), and its ports, tracking wheel and distance sensors from the program's `include/custom/configs.hpp`. Its weight is the team's, and its drive wheels' size and sideways grip and its IMU's scale are what a calibration session on the robot found on 12/26 (`tests/test_port_1239e_six_bar_fblib.py` checks the robot file against the code). That file has both lift motors, as the CAD has them and the team plays skills; [`1239e_six_bar_cad_match.yaml`](../../robots/1239e_six_bar_cad_match.yaml) is the same robot as it plays a match, lift motor 20 unplugged (the test keeps the two the same but for that). The field is the game's, [`examples/fields/v5rc_override.yaml`](../../fields/v5rc_override.yaml) (and [its Skills setup](../../fields/v5rc_override_skills.yaml)): every goal, loader, cup and pin in its real shape and height, from the game manual's drawings and the field's CAD, with the goals solid. Its pins and cups leave the field when the program says it took them, and a pin stands on an alliance goal once it says it scored there, under the names the program gives them (`setPinAndCupDisability()`, `setAllianceBaseScored()`). FBLib's MCL still has the team's map of squares and circles (`include/custom/configs.hpp`): the field only decides what the sensors read.

Copied from the branch, as it is: `project.pros`, `include/main.h`, `include/custom/`, `src/`, and FBLib itself, which the project holds as source (`include/FBLib/`, `src/FBLib/`). Left out: `firmware/`, `include/api.h`, `include/pros/` and `include/liblvgl/`, which vexsim supplies; FBLib's own tests (`tests/`, on a stand-in for PROS), its `Makefile` and `common.mk`, CI and README; and its `.vexsim/` and `sim/`, the same runs for FBLib's own folder (this repository's saved runs, sweep and robot file are below).

## What the program does for the simulator

Nothing here is an edit of this copy's: the branch does it all, through FBLib's support for the simulator (`FBLib/Simulator.hpp`), which gives the robot's value, or does nothing, on the robot. Its `Simulator.cpp` holds the project's one `#ifdef VEXSIM`.

FBLib's own support:
- **It reports** the pose after each odometry update, and each motion with its target and how it ended (the Motions tab, a sweep's steps).
- **A run picks the routine** as a tap on the screen would: `FBLIB_AUTON` names one of the selector's (`L_5P`, `R_4P_E`, ...), and the selector runs it as if an alliance color had been picked; `FBLIB_SKILLS=on` presses its Match/Skills button. A routine the maker or `--routine` runs by its name runs in the selected one's place (`simulator::runRoute()`).
- **MCL seeds** from the run's seed, so a run repeats exactly, and the selector's first preview is over before a simulated autonomous starts, as it is on a field.
- **Its settings** are FBLib's gains, exit conditions and MCL constants (`FBLIB_<NAME>`), each told to vexsim with the value the code has: the app's Settings form and a sweep's *Vary*.
- **MCL says which sensors it used**: after each update, for each distance sensor, `used` or in a word why it left the reading out (`obstacle`, `out_of_range`, `wall_angle`, ...: `vexsim::sensor_use`). The field draws the beams of the ones it left out faint, and the *Readings* say why under each reading.
- **MCL's disabling obstacles are drawn**: what a routine sets with `setMclObstacles()` (`leftAutonObstacles`, `rightAutonObstacles`, `soloAWPObstacles`; FBLib's `MclTracking::setObstacles()`) is drawn in red on the field, in the drawing layer `mcl_obstacles`. A beam that crosses one is left out as `obstacle`.

The program's lines for it:
- `include/custom/Tracking_Util.hpp`: `Timer` reads `pros::micros()` instead of `std::chrono`'s clock: the brain's clock, and so the simulated one.
- `src/custom/util_funcs.cpp`, `src/main.cpp`: three settings of its own, read in `initialize()` so the Settings form has them before a run. `tracking` (`FBLIB_TRACKING`): what `startMcl()` starts, `rcl+mcl` (the robot's), `rcl`, `mcl` or `odom`. `localize` (`FBLIB_LOCALIZE`): `off` (the robot's), or MCL started in driver control where a followed log starts, `on`, or `left`/`right` with that side's exclusion lines. `brake` (`FBLIB_BRAKE`): driver control's brake mode, `coast` (the robot's), `hold` or `brake`, so a replayed autonomous path stops as autonomous does.
- `setPinAndCupDisability()` and `setAllianceBaseScored()` tell the simulated field what the routine took and scored (`simulator::setElement`, by the names the game's field gives them: `pin or cup <i>` and `scored alliance base <i>`, in MCL's order), as they tell MCL's map.
- `autonomous()` runs a benchmark's task first (`simulator::runBenchmark`), so `vexsim bench` runs FBLib's motions on this robot.
- `src/auton.cpp`: each routine `AutonCollection` lists is registered beside its function too, with the same name (`FBLIB_AUTON("L_5P", left5pin);`), so vexsim can tell which function each selector name runs: it reads registrations, not the table's loop. FBLib's selector lists a name once, so this adds nothing on the robot. Keep the two in step.
- `include/custom/util_funcs.hpp`: a `// vexsim:` comment on `moveToPoint()` (a move to its point), `moveForward()` (a drive along the heading) and `wait()` (a pause), for the autonomous maker to draw and drag their calls. And `src/custom/util_funcs.cpp`: `moveToPoint()`'s own motion says what it aims for (`Motion::goal()`), as FBLib's motions do.

vexsim reads the program as it is: its FBLib runs a routine by its name, so the routines vexsim lists are FBLib's, by the selector's names, over `include/custom/auton.hpp`'s; its routine list takes FBLib's poses (`setPose({57, 6.75, FBLIB::vexToStdRad(90)})`, in `leftGeneralStart()` for most), and the maker starts each routine there; and it reads this program's MCL log, below.

## Running it

```
vexsim routines examples/pros_projects/1239e_six_bar_fblib       # the selector's ten, and the auton file's other functions
vexsim run examples/robots/1239e_six_bar_cad_match.yaml --program examples/pros_projects/1239e_six_bar_fblib \
    --field examples/fields/v5rc_override.yaml --start=62,6.5,0 --env FBLIB_AUTON=L_5P [--sd card]
vexsim run ... --start=6.5,62,90 --env FBLIB_AUTON=R_5P          # another routine, picked on the selector
vexsim run ... --routine L_5P                                     # run by its name: each statement a step
vexsim run examples/robots/1239e_six_bar_cad.yaml ... --routine skills --mode skills \
    --field examples/fields/v5rc_override_skills.yaml             # as the saved run Skills does: both lift motors
vexsim run ... --env FBLIB_AUTON=L_5P --env FBLIB_TRACKING=odom   # FBLib's odometry alone
vexsim route run examples/pros_projects/1239e_six_bar_fblib L_5P  # each step, beside FBLib's own plan
vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 30
```

The robot starts where the team puts it, a few inches nearer the wall than the routines' 57 (RCL's front reset finds it at x ≈ 62 in the team's logs). With `--sd card` the run leaves the team's MCL log, `mcl_log1.1239e`, in `card/`, and `DATA.1239e`, its count.

**Picked or run by its name.** Picked on the selector (`FBLIB_AUTON`), a routine runs as on a field: FBLib reports each of its motions, and `autonomous()` returns as the routine does (L_5P at 14.87 s). Run by its name (`--routine`, the run bar's *Routine*, the maker), each top-level statement of its function is a step, reported as it ends, with FBLib's own dry run of the routine as its plan; the run waits for the routine's last motion to end before `autonomous()` returns, to say how it ended, so L_5P's takes about a second longer (15.88 s: its last move stalls against a goal). The saved runs pick the match routines on the selector.

**Skills.** It isn't a name on the selector: its Match/Skills button picks it. The saved run runs `skills()` by its name, with the button off, on the Skills setup of the field (no pins in the goals). `FBLIB_SKILLS=on` presses the button instead, and the selector runs it as the robot does.

**The lift.** The CAD has both lift motors, 19 and 20, where the team plugs 20 in for skills only, and the code halves every lift height when both are in (`bothLiftMotorsInstalled()` in `lift_control.cpp`), as it does for skills. So the match runs are on the match robot file, with 20 unplugged: the code finds port 20 empty (vexsim says so in the console), and the stacks' heights are whole. Skills runs with both. The code declares the lift's motors blue, where the CAD has red (36:1) ones, so its motor degrees are six times the real ones and its speeds are scaled the same way: the code sees about a blue lift's speed (1000 motor degrees in 0.28 s, up to 3910 motor degrees a second, with both motors), and the lift really turns at up to 93 degrees a second, to 44° of its 119° at most (with both, L_5P's opening raise stops at 1826 motor degrees, FOURTH_STACK halved, after 0.5 s). Which cartridge the robot has isn't settled with the team.

**In `vexsim ui`:**
- **The saved runs** *1239E six-bar on FBLib: L_5P*, *R_5P*, *L_4P_E*, *Skills* and *driver* fill in the run bar; *replay an MCL log* follows a log picked under *Follow a robot's log* (a real robot's, say) through the program's driver control, with FBLib's MCL started where the log starts (`FBLIB_LOCALIZE=on`, `FBLIB_BRAKE=hold`). All are on the game's field and the CAD robot: *Skills* with both lift motors, the others on the match robot file, with lift motor 20 unplugged.
- **The workspace** lists the ten routines by the selector's names. Each opens in the autonomous maker: its start where `leftGeneralStart()` or `rightGeneralStart()` puts it (read-only there, since the other routines call it too), each `moveToPoint()` call a target to drag, each `wait()` a pause; FBLib's dry run is its plan. A `turnToPoint()` or `turnToHeading()` call isn't drawn: no `// vexsim:` comment can say what it does.
- **The Settings form** has FBLib's 52 and the program's three.
- **The sweep** *1239E six-bar on FBLib: RCL + MCL vs odometry* is below; any setting can be varied.

## The MCL log

The team's log, as on the robot: `initLog()` opens `mcl_log<N>.1239e` on the card and a task writes each FBLib MCL update to it in the team's format (each sensor's reading, ray, confidence, object size, velocity and status, then the estimate and a line of 24 numbers on the filter). It writes what FBLib reports, with `nan` for what it doesn't: the particle line, the odometry step it applied (`d_vert`, `d_horiz`, `d_theta`), the `set_pose()` count and the update's compute time. Its sensor lines start from the estimate after the update, where the team's own MCL cast them from the one before. FBLib's own MCL log (`MclTracking::startLog()`), which has the step and the particles, is in the branch too, unused by the program.

vexsim reads such a log as it reads the team's (`vexsim mcl-stats`, the app's log view, `--follow`, a sweep's replays): a particle line of NaNs is no particle; an update keeps its own time, which vexsim tells by the chassis's pose logged with it (by its rays, the log would look like the team's logs from before 11/28, which logged the estimate from the update before); and a last line the run cut off, as a robot switched off would, is left out. What needs the odometry step, `mcl-stats` can't say of these logs: the estimate's jitter and lag behind odometry, and the sensors' delay behind the tracking wheel. The rest scores as the team's logs do.

The program doesn't draw MCL on the field as it runs (only FBLib's disabling obstacles, above), and it has no vexsim logger (the team's code has none). A run's MCL log plays on the field after it, beside the run, in the app.

## What the simulation found

Simulation, not the robot: the robot file isn't calibrated (below), and the program hasn't run on a robot. Position error between FBLib's pose and the truth, in inches, mean / worst / final, on the game's field: the match routines on the match robot file (lift motor 20 unplugged), Skills on the CAD robot with both lift motors, as the saved runs have them.

**One run of each, seed 0** (the saved runs, `vexsim run --headless`): every routine runs to its end, on FBLib's motions and the team's timeline.

| Routine | Autonomous (s) | RCL + MCL |
|---|---:|---:|
| L_5P | 14.87 | 0.77 / 4.50 / 0.30 |
| R_5P | 15.19 | 0.95 / 4.68 / 0.71 |
| L_4P_E | 14.95 | 0.68 / 4.46 / 0.15 |
| Skills | 52.54 | 0.89 / 4.98 / 1.68 |

**Over 6 seeds**, from a hand's placement error (0.5 in, 1°), averaged: the sweep *1239E six-bar on FBLib: RCL + MCL vs odometry* (48 trials, on 6 workers):

| Routine | Autonomous (s) | RCL + MCL | Odometry only |
|---|---:|---:|---:|
| L_5P | 14.87 | 0.8 / 4.4 / 0.4 | 5.7 / 12.0 / 5.2 |
| R_5P | 15.19 | 1.0 / 4.1 / 0.5 | 6.5 / 11.6 / 6.2 |
| L_4P_E | 14.95 | 0.9 / 5.0 / 0.6 | 6.7 / 10.7 / 10.4 |
| Skills | 52.54 | 1.2 / 5.8 / 3.4 | 9.4 / 12.8 / 9.2 |

- **With RCL and MCL** FBLib ends within an inch of the truth on every seed of the match routines (0.8 in at most). Skills ends 3.4 in off on average and 5.5 at most: in 3 of its 6 trials its last move, onto the center goal, leaves FBLib about 5 in off. It is over 6 in off for a moment in 3 trials of Skills' and in one of L_4P_E's (9.5 in at worst, over 6 for 0.7 s), and comes back each time; the other match trials stay within 6 in throughout. **With odometry alone** it is lost in every trial: the drive isn't calibrated, and the routines' open-loop opening pivot (`drive(-25, -127)` in L_5P, `-16` in L_4P_E, `-15` in skills, mirrored on the right) slides the robot some 11 in sideways, which the one tracking wheel can't see.
- **R_5P takes 15.19 s**, past the 15 s of autonomous, on every seed; the others end within it.
- **The goals are solid**, so a move the routines aim at a goal's center (`moveToPoint(47, 23.5)`, ...) ends where the goal meets the robot, about 8 in from the center (7.9 to 8.3 in) on the CAD's outline, whose back V the goal sits in, and times out or stalls there, as it would on the real field. Skills' last move, to the center goal, times out 8.2 in from its center.
- **A 90° turn** (`vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 30`): the program's turning gains (kP 171.9, kD 11.17) settle every time, 1.75° off on average and within FBLib's 2° in 57% of the trials, in 1.21 s. kP 240 ends nearer, 1.19° off (87% within 2°), and faster (0.77 s). kD 8 is faster too (0.73 s), and as far off as the program's (1.74°, 57%). vexsim's own turn: 1.13°, 90%, 0.58 s.

## Limits

- **The robot is the six-bar's CAD**, with the code's ports, IMU and sensors: assumed where neither says (where its middle wheels sit, which the CAD doesn't have; what the CAD doesn't weigh: the battery, the IMU, the sensors, the pneumatics and the wiring; the mechanisms' loads), and its drive not calibrated. The code declares the lift's motors blue and the CAD has red; the CAD has motor 20, which the team plugs in for skills only, so the match robot file leaves it unplugged (above).
- **The mechanisms pick nothing up**, so the field's pins and cups are fixed and driven through, and leave the field when the code says it took them.
- **The screen draws nothing.** FBLib's selector and its preview build and run against vexsim's stand-in; the preview's dry run is over before autonomous starts, as on a field.
- **The maker draws what it's told of.** The team's helpers say how they move with `// vexsim:` comments; there's none for a turn to a point or to a heading, nor for `drive()`'s open-loop command, so those calls are listed and not drawn until a run brings FBLib's plan.

## Keeping it up to date

Copy FBLib's `six-bar` branch's `project.pros`, `include/main.h`, `include/custom/`, `include/FBLib/` and `src/` again: there are no edits to put back. `tests/test_port_1239e_six_bar_fblib.py` checks that there are none, and that the program still says what the simulator reads.
