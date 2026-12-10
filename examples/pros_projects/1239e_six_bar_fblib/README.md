# 1239E six-bar on FBLib, in vexsim

Team 1239E's program for its six-bar robot on [FBLib](https://github.com/jiazegao/FBLib), from FBLib's `six-bar` branch at [`9964d19`](https://github.com/jiazegao/FBLib/tree/9964d19) (2026-12-09; merged into `six-bar` as `0d3afba`, which has its files), with FBLib's MCL showing the simulator what it does with the distance sensors: FBLib's [`54edd23`](https://github.com/jiazegao/FBLib/tree/54edd23) (2026-12-10), its pull request [#6](https://github.com/jiazegao/FBLib/pull/6) into `six-bar` (with [#5](https://github.com/jiazegao/FBLib/pull/5), the same change into `main`), which changes five of FBLib's own files and none of the team's. That is the team's own program (FBLib's `six-bar` at `678bcd4`: their `six-bar` branch at `6e8f735` of 12/7, with LemLib's chassis and motions, the team's own MCL and RCL and their selector replaced by FBLib's) with FBLib's support for the simulator merged in ([docs/fblib.md](../../../docs/fblib.md)) and the few lines the program needs to use it. Two of FBLib's pull requests brought them there, both merged on 12/9: [#3](https://github.com/jiazegao/FBLib/pull/3) (the support, into FBLib's `main`) and [#4](https://github.com/jiazegao/FBLib/pull/4) (this, into `six-bar`). The team's files, names, numbers and routes are kept; the section "Six-bar branch" of [FBLib's README there](https://github.com/jiazegao/FBLib/blob/9964d19/README.md#six-bar-branch) lists every change made for FBLib and for the simulator. The program hasn't run on the robot yet.

The robot is the six-bar's, [`examples/robots/1239e_six_bar.yaml`](../../robots/1239e_six_bar.yaml), or [as the team's logs show it](../../robots/1239e_six_bar_as_logged.yaml); the field is the game's, [`examples/fields/v5rc_override.yaml`](../../fields/v5rc_override.yaml) (and [its Skills setup](../../fields/v5rc_override_skills.yaml)): every goal, loader, cup and pin in its real shape and height, from the game manual's drawings and the field's CAD, with the goals solid. Its pins and cups leave the field when the program says it took them, and a pin stands on an alliance goal once it says it scored there, under the names the program gives them (`setPinAndCupDisability()`, `setAllianceBaseScored()`). FBLib's MCL still has the team's map of squares and circles (`include/custom/configs.hpp`): the field only decides what the sensors read. The fields made from that map, [`1239e_six_bar.yaml`](../../fields/1239e_six_bar.yaml) and [its as-logged one](../../fields/1239e_six_bar_as_logged.yaml), are there to compare with; the as-logged one, fitted to the team's logs, stays the field of *sensors as logged* and of the replays. The program's ports, drive, tracking wheel and sensor mounts are the team's, so the files that fit the LemLib port ([examples/pros_projects/1239e_six_bar](../1239e_six_bar/README.md)) fit this one (`tests/test_port_1239e_six_bar_fblib.py` checks them against both).

Copied from the branch, as it is: `project.pros`, `include/main.h`, `include/custom/`, `src/`, and FBLib itself, which the project holds as source (`include/FBLib/`, `src/FBLib/`). Left out: `firmware/`, `include/api.h`, `include/pros/` and `include/liblvgl/`, which vexsim supplies; FBLib's own tests (`tests/`, on a stand-in for PROS), its `Makefile` and `common.mk`, CI and README; and its `.vexsim/` and `sim/`, the same runs for FBLib's own folder (this repository's saved runs, sweeps and robot files are below).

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
- `setPinAndCupDisability()` and `setAllianceBaseScored()` tell the simulated field what the routine took and scored (`simulator::setElement`, by the as-logged field's names), as they tell MCL's map.
- `autonomous()` runs a benchmark's task first (`simulator::runBenchmark`), so `vexsim bench` runs FBLib's motions on this robot.
- `src/auton.cpp`: each routine `AutonCollection` lists is registered beside its function too, with the same name (`FBLIB_AUTON("L_5P", left5pin);`), so vexsim can tell which function each selector name runs: it reads registrations, not the table's loop. FBLib's selector lists a name once, so this adds nothing on the robot. Keep the two in step.
- `include/custom/util_funcs.hpp`: a `// vexsim:` comment on `moveToPoint()` (a move to its point), `moveForward()` (a drive along the heading) and `wait()` (a pause), for the autonomous maker to draw and drag their calls. And `src/custom/util_funcs.cpp`: `moveToPoint()`'s own motion says what it aims for (`Motion::goal()`), as FBLib's motions do.

vexsim reads the program as it is: its FBLib runs a routine by its name, so the routines vexsim lists are FBLib's, by the selector's names, over `include/custom/auton.hpp`'s; its routine list takes FBLib's poses (`setPose({57, 6.75, FBLIB::vexToStdRad(90)})`, in `leftGeneralStart()` for most), and the maker starts each routine there; and it reads this program's MCL log, below.

## Running it

```
vexsim routines examples/pros_projects/1239e_six_bar_fblib       # the selector's ten, and the auton file's other functions
vexsim run examples/robots/1239e_six_bar.yaml --program examples/pros_projects/1239e_six_bar_fblib \
    --field examples/fields/v5rc_override.yaml --start=62,6.5,0 --env FBLIB_AUTON=L_5P [--sd card]
vexsim run ... --start=6.5,62,90 --env FBLIB_AUTON=R_5P          # another routine, picked on the selector
vexsim run ... --routine L_5P                                     # run by its name: each statement a step
vexsim run ... --routine skills --mode skills                     # as the saved run Skills does
vexsim run ... --env FBLIB_AUTON=L_5P --env FBLIB_TRACKING=odom   # FBLib's odometry alone
vexsim route run examples/pros_projects/1239e_six_bar_fblib L_5P  # each step, beside FBLib's own plan
vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 30
```

The robot starts where the team puts it, a few inches nearer the wall than the routines' 57 (RCL's front reset finds it at x ≈ 62 in the team's logs). With `--sd card` the run leaves the team's MCL log, `mcl_log1.1239e`, in `card/`, and `DATA.1239e`, its count.

**Picked or run by its name.** Picked on the selector (`FBLIB_AUTON`), a routine runs as on a field: FBLib reports each of its motions, and `autonomous()` returns as the routine does (L_5P at 14.92 s on the robot as logged). Run by its name (`--routine`, the run bar's *Routine*, the maker), each top-level statement of its function is a step, reported as it ends, with FBLib's own dry run of the routine as its plan; the run waits for the routine's last motion to end before `autonomous()` returns, to say how it ended, so L_5P's takes some 0.7 s longer. The saved runs pick the match routines on the selector.

**Skills.** It isn't a name on the selector: its Match/Skills button picks it. The saved run runs `skills()` by its name, with the button off, as the LemLib port's saved run does: the lift's heights are the match's, as the robot file is the match robot (motor 19 alone). `FBLIB_SKILLS=on` presses the button instead, and the selector runs it as the robot does.

**In `vexsim ui`:**
- **The saved runs** *1239E six-bar on FBLib: L_5P*, *R_5P*, *L_4P_E*, *Skills*, *driver* and *sensors as logged: L_5P* fill in the run bar; *replay an MCL log* follows a log picked under *Follow a robot's log* (a real robot's, say) through the program's driver control, with FBLib's MCL started where the log starts (`FBLIB_LOCALIZE=on`, `FBLIB_BRAKE=hold`).
- **The workspace** lists the ten routines by the selector's names. Each opens in the autonomous maker: its start where `leftGeneralStart()` or `rightGeneralStart()` puts it (read-only there, since the other routines call it too), each `moveToPoint()` call a target to drag, each `wait()` a pause; FBLib's dry run is its plan. A `turnToPoint()` or `turnToHeading()` call isn't drawn: no `// vexsim:` comment can say what it does.
- **The Settings form** has FBLib's 43 and the program's three.
- **The sweeps** *1239E six-bar on FBLib: RCL + MCL vs odometry* and *1239E six-bar: on FBLib vs on LemLib* are below; any setting can be varied.

## The MCL log

The team's log, as on the robot: `initLog()` opens `mcl_log<N>.1239e` on the card and a task writes each FBLib MCL update to it in the team's format (each sensor's reading, ray, confidence, object size, velocity and status, then the estimate and a line of 24 numbers on the filter). It writes what FBLib reports, with `nan` for what it doesn't: the particle line, the odometry step it applied (`d_vert`, `d_horiz`, `d_theta`), the `set_pose()` count and the update's compute time. Its sensor lines start from the estimate after the update, where the team's code cast them from the one before. FBLib's own MCL log (`MclTracking::startLog()`), which has the step and the particles, is in the branch too, unused by the program.

vexsim reads such a log as it reads the team's (`vexsim mcl-stats`, the app's log view, `--follow`, a sweep's replays): a particle line of NaNs is no particle; an update keeps its own time, which vexsim tells by the chassis's pose logged with it (by its rays, the log would look like the team's logs from before 11/28, which logged the estimate from the update before); and a last line the run cut off, as a robot switched off would, is left out. What needs the odometry step, `mcl-stats` can't say of these logs: the estimate's jitter and lag behind odometry, and the sensors' delay behind the tracking wheel. The rest scores as the team's logs do.

Unlike the LemLib port, this program doesn't draw MCL on the field as it runs (the LemLib port's MCL draws its rays, particles and spread), and it has no vexsim logger (the LemLib port added it; the team's code has none). A run's MCL log plays on the field after it, beside the run, in the app.

## What the simulation found

**On the game's field** (from 12/10; PLAN.md, phase 31): the goals are solid, so a move the routines aim at a goal's centre (`moveToPoint(47, 23.5)`, ...) ends where the goal meets the robot, about 10 in short on this robot file's assumed 14 x 14.5 in box (8 in with [the CAD's outline](../../robots/1239e_six_bar_cad.yaml), whose back V the goal sits in), and times out or stalls there, as it would on the real field. The opening pivot backs the robot into its alliance goal, which stops the over-turn below. On seed 0, FBLib's pose stays within 4–5 in of the truth through every match routine (mean / worst / final: L_5P 0.90 / 4.13 / 0.45, R_5P 0.95 / 5.08 / 0.22, L_4P_E 0.81 / 3.85 / 0.15, Skills 0.58 / 3.31 / 0.96), where the map's own field, its pins and bases now following the code too, gives 6.31 / 17.16 / 0.35, 17.25 / 29.38 / 1.02, 2.58 / 13.26 / 2.63 and 0.85 / 10.71 / 0.25: mostly the goal stopping the over-turn, since the robot as logged, which doesn't over-turn, does as well on both. The tables below are from the map's field, before 12/10.

Simulation, not the robot: the robot file isn't calibrated (below), and the program hasn't run on a robot. Position error between FBLib's pose and the truth, in inches, mean / worst / final, averaged over 6 seeds, from a hand's placement error (0.5 in, 1°); the sweep *1239E six-bar on FBLib: RCL + MCL vs odometry* on this program (FBLib `9964d19`), beside the same sweep of the LemLib port (its code at `b9ba5a3`, the team's 12/5 routes; this one's are their 12/7):

| Routine | Time (s), FBLib | RCL + MCL, FBLib | Odometry only, FBLib | Time (s), LemLib | RCL + MCL, LemLib | Odometry only, LemLib |
|---|---:|---:|---:|---:|---:|---:|
| L_5P | 14.9 | 11.7 / 24.2 / 5.3 | 15.1 / 20.0 / 11.5 | 14.7 | 11.4 / 23.7 / 8.4 | 18.0 / 23.6 / 15.7 |
| R_5P | 15.2 | 20.0 / 31.7 / 4.9 | 18.6 / 24.1 / 17.8 | 15.1 | 18.2 / 28.7 / 7.8 | 17.0 / 22.0 / 15.7 |
| L_4P_E | 15.0 | 10.6 / 26.3 / 7.6 | 17.8 / 22.8 / 22.5 | 15.6 | 20.5 / 34.6 / 27.9 | 18.9 / 24.2 / 23.9 |
| Skills | 52.5 | 2.0 / 14.2 / 1.7 | 8.7 / 14.9 / 9.2 | 53.7 | 1.0 / 12.7 / 0.8 | 9.4 / 14.9 / 9.8 |

- **FBLib's support changes none of these motions.** The program before it (FBLib's `six-bar` branch, with this copy's own edits) gave the same numbers to the decimal, but for L_4P_E with RCL and MCL, which was 14.5 / 28.4 / 14.2. Its saved run now picks it on the selector, which previews L_4P_E before autonomous where the old one's previewed L_5P, so its autonomous starts at another moment; and on this robot which seeds MCL brings back is chance (below).
- **Every routine runs to its end**, on FBLib's motions and the team's timeline. R_5P takes 15.19 s, past the 15 s of autonomous, as its LemLib version does (15.09); L_4P_E, which took 15.6 s on the 12/5 routes, takes 14.95 on the 12/7 ones.
- **The opening decides it, as on the LemLib port.** Every routine opens with an open-loop pivot backwards, one side at full speed and the other slow (`drive(-25, -127)` in L_5P, `-16` in L_4P_E, `-15` in skills, mirrored on the right), which this uncalibrated robot turns much further than the real one, sliding sideways where the one tracking wheel can't see. With odometry alone FBLib ends 7 to 23 in off. With RCL and MCL it ends within 2 in on 4 seeds of 6 for L_5P and R_5P and 3 for L_4P_E, where MCL settles on a wrong fit on the rest, and within 2.6 in on every seed of Skills (2 in on 4). The LemLib port ends within 2 in on 4, 3, 1 and 6 seeds of 6. Which seeds come back is chance: [the LemLib port's README](../1239e_six_bar/README.md#what-the-simulation-found) has why.
- **On the robot as the team's logs show it** (its turning fitted to theirs in phase 25.8; the sweep *1239E six-bar: on FBLib vs on LemLib*), L_5P stays within about an inch on every seed: 1.0 / 4.0 / 0.9 in 14.92 s on FBLib, 0.8 / 3.2 / 0.7 in 14.69 s on LemLib, neither lost (over 6 in off) on any of the six.
- **A 90° turn** (`vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 30`, on the robot as logged): the program's turning gains (kP 171.9, kD 11.17) end `Stopped` every time, 4.6° off on average and never within FBLib's 2°; kD 8 settles every time, 0.7° off (93% within 2°) and faster (0.54 s for 0.68); kP 240, 1.2° off (87%). vexsim's own turn: 0.9°, 93%, 1.02 s.

The two programs differ in more than the library: the team's routes changed between 12/5 and 12/7 (the openings, waits and timeouts, and the lift's heights halved in skills), so the table compares the team's two latest programs, not FBLib with LemLib on the same routes. Porting the team's 12/7 code onto LemLib again would separate them.

## Limits

- **The robot is the six-bar's model**, assumed where the code doesn't say (mass, footprint, three wheels a side, the mechanisms' loads), and its drive not calibrated: the same caveats as [the LemLib port's](../1239e_six_bar/README.md#the-robot-and-the-field), motor 20, the pins and cups and the 5.5 W motors included. Its lift's cartridge is the code's (blue); the six-bar's CAD has red ([`1239e_six_bar_cad.yaml`](../../robots/1239e_six_bar_cad.yaml)), which isn't settled.
- **The screen draws nothing.** FBLib's selector and its preview build and run against vexsim's stand-in; the preview's dry run is over before autonomous starts, as on a field.
- **The maker draws what it's told of.** The team's helpers say how they move with `// vexsim:` comments; there's none for a turn to a point or to a heading, nor for `drive()`'s open-loop command, so those calls are listed and not drawn until a run brings FBLib's plan.

## Keeping it up to date

Copy FBLib's `six-bar` branch's `project.pros`, `include/main.h`, `include/custom/`, `include/FBLib/` and `src/` again: there are no edits to put back. `tests/test_port_1239e_six_bar_fblib.py` checks that there are none, and that the program still says what the simulator reads.
