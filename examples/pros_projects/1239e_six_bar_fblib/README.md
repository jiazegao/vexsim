# 1239E six-bar on FBLib, in vexsim

Team 1239E's program for its six-bar robot on [FBLib](https://github.com/jiazegao/FBLib), from FBLib's `six-bar` branch at [`678bcd4`](https://github.com/jiazegao/FBLib/tree/678bcd4109a9304da68dbf479bc147caf059979f) (2026-12-08). That branch is the team's own program, their `six-bar` branch at `6e8f735` (12/7), with LemLib's chassis and motions, the team's own MCL and RCL and their selector replaced by FBLib's, on FBLib's `main` (`bc3d244`). The team's files, names, numbers and routes are kept; the section "Six-bar branch" of [FBLib's README there](https://github.com/jiazegao/FBLib/blob/678bcd4109a9304da68dbf479bc147caf059979f/README.md#six-bar-branch) lists every change made for FBLib. The branch hasn't run on the robot yet: this is its first run anywhere but FBLib's own tests.

The robot is the six-bar's, [`examples/robots/1239e_six_bar.yaml`](../../robots/1239e_six_bar.yaml), or [as the team's logs show it](../../robots/1239e_six_bar_as_logged.yaml); the field is [`examples/fields/1239e_six_bar.yaml`](../../fields/1239e_six_bar.yaml) or [its as-logged one](../../fields/1239e_six_bar_as_logged.yaml). The program's ports, drive, tracking wheel and sensor mounts are the team's, so the files that fit the LemLib port ([examples/pros_projects/1239e_six_bar](../1239e_six_bar/README.md)) fit this one (`tests/test_port_1239e_six_bar_fblib.py` checks them against both).

Copied from the branch: `project.pros`, `include/main.h`, `include/custom/`, `src/`, and FBLib itself, which the project holds as source (`include/FBLib/`, `src/FBLib/`). Left out: `firmware/`, `include/api.h`, `include/pros/` and `include/liblvgl/`, which vexsim supplies; FBLib's own tests (`tests/`, on a stand-in for PROS), its `Makefile` and `common.mk`, CI and README.

## The edits

Each is marked `// vexsim:` and does nothing on the robot: all but the clock are under `#ifdef VEXSIM`.

In the program, as in the LemLib port:
- `include/custom/Tracking_Util.hpp`: `Timer` reads `pros::micros()` instead of `std::chrono`, the brain's clock and so the simulated one (the MCL log's times, the MCL benchmark).
- `src/custom/auton_selector.cpp`: nobody taps the simulated screen, so nobody picks a routine or an alliance color there. `runAuton()` runs the routine `VEXSIM_AUTON` names, as the selector names them (`L_5P`, `R_4P_E`, ...), or `Skills` for its Match/Skills button (which runs `skills()` with `runningSkills` set, so the lift's heights are halved as the code does in skills); without it, the routine selected, the first (`L_5P`), which vexsim's `--routine` switches. Either way it runs as if a color had been picked: in Match mode FBLib's selector runs nothing until one is. `VEXSIM_AUTON=startMcl` only starts MCL, where the run put the robot (`VEXSIM_START`), for following a log (`vexsim run --follow`). A name it doesn't know is said on the console, and the routine selected runs.
- `src/custom/util_funcs.cpp`: `startMcl()` prints the `--start` that matches the pose it sets, and `VEXSIM_TRACKING` (`odom`, `rcl`, `mcl` or the default `rcl+mcl`) chooses whether RCL's start reset and MCL run. `setPinAndCupDisability()` and `setAllianceBaseScored()` tell vexsim a pin or cup left or a base was scored (`vexsim::set_element`), which the as-logged field follows.
- `src/main.cpp`: `VEXSIM_BRAKE=hold` (or `brake`) sets the drive's brake mode in `opcontrol()`, which is otherwise coast, so a replayed autonomous path stops as autonomous does.

In FBLib. The branch's FBLib is its `main`, which doesn't have FBLib's support for the simulator: that is on FBLib's branch `claude/vexsim-integration` ([docs/fblib.md](../../../docs/fblib.md)), which the six-bar branch didn't start from. These three are the least of it this program needs, each made where that branch makes it:
- `src/FBLib/Chassis.cpp`: the odometry task reports FBLib's pose after each update (`vexsim::report_pose`). vexsim reads LemLib's pose by itself, but has to be told FBLib's: without it a run can't say how far the code's position was from the truth.
- `src/FBLib/Tracking/MCL_Tracking.cpp`: MCL seeds its random numbers from `VEXSIM_SEED`, the run's seed, instead of `std::random_device`, so a run repeats exactly. It mixes the seed as FBLib's own support does, so a seed draws the same numbers there.
- `include/FBLib/Auton_Selector/GUI.hpp`, `src/FBLib/Auton_Selector/GUI.cpp`: in a simulated run, `enableDryRun()` waits for the selector's first preview (up to a second). The preview runs the selected routine's code in a dry run, in a task of its own; on a field it is long over when autonomous starts, but a simulated autonomous starts the moment `initialize()` returns, and the routine's first motions would queue among the preview's simulated ones, as they never do in a match. FBLib made the same fix on its branch. Here the preview of L_5P takes 0.09 s, so autonomous starts that much later; without the wait the runs differ only as another seed's would, even `testPid`'s, which starts with a motion (it moves 30 ms into autonomous either way).

vexsim changed for this program too: its routine list reads FBLib's poses (`setPose({57, 6.75, FBLIB::vexToStdRad(90)})`, the heading in VEX degrees), so the app's *Routine* list and `--routine` start each routine where it sets its pose; and it reads this program's MCL log, below.

## Running it

```
vexsim run examples/robots/1239e_six_bar.yaml --program examples/pros_projects/1239e_six_bar_fblib \
    --field examples/fields/1239e_six_bar.yaml --routine left5pin --start=62,6.5,0 [--sd card]
vexsim run ... --start=6.5,62,90 --env VEXSIM_AUTON=R_5P         # the selector's name for it
vexsim run ... --routine skills --mode skills                     # as the saved run Skills does
vexsim run ... --routine soloAWP                                  # any routine in auton.hpp
vexsim run ... --routine left5pin --env VEXSIM_TRACKING=odom      # FBLib's odometry alone
```

The robot starts where the team puts it, a few inches nearer the wall than the routines' 57 (RCL's front reset finds it at x ≈ 62 in the team's logs). With `--sd card` the run leaves the team's MCL log, `mcl_log1.1239e`, in `card/`, and `DATA.1239e`, its count. In `vexsim ui`, the saved runs *1239E six-bar on FBLib: L_5P*, *R_5P*, *L_4P_E*, *Skills*, *driver* and *sensors as logged: L_5P* fill in the run bar; *replay an MCL log* follows a log picked under *Follow a robot's log* (a real robot's, say) through the program's driver control, with FBLib's MCL started where the log starts. The sweeps *1239E six-bar on FBLib: RCL + MCL vs odometry* and *1239E six-bar: on FBLib vs on LemLib* are below.

**Skills.** The saved run picks `skills()` as `--routine` does, inside the routine the selector has selected, with its Match/Skills button off, as the LemLib port's saved run does: the lift's heights are the match's. `VEXSIM_AUTON=Skills` runs it as the button does, with `runningSkills` set, so they are halved, as the code does where motor 20 is plugged in. The robot file is the match robot (motor 19 alone), as in the LemLib port.

## The MCL log

The team's log, as on the robot: `initLog()` opens `mcl_log<N>.1239e` on the card and a task writes each FBLib MCL update to it in the team's format (each sensor's reading, ray, confidence, object size, velocity and status, then the estimate and a line of 24 numbers on the filter). FBLib's MCL keeps no log of its own, so the branch writes what FBLib reports, with `nan` for what it doesn't: the particle line, the odometry step it applied (`d_vert`, `d_horiz`, `d_theta`), the `set_pose()` count and the update's compute time. Its sensor lines start from the estimate after the update, where the team's code cast them from the one before.

vexsim reads such a log as it reads the team's (`vexsim mcl-stats`, the app's log view, `--follow`, a sweep's replays): a particle line of NaNs is no particle; an update keeps its own time, which vexsim tells by the chassis's pose logged with it (by its rays, the log would look like the team's logs from before 11/28, which logged the estimate from the update before); and a last line the run cut off, as a robot switched off would, is left out. What needs the odometry step, `mcl-stats` can't say of these logs: the estimate's jitter and lag behind odometry, and the sensors' delay behind the tracking wheel. The rest scores as the team's logs do. FBLib's own MCL log, on its integration branch (`MclTracking::startLog()`), has the step and the particles.

Unlike the LemLib port, this program doesn't draw MCL on the field as it runs (the LemLib port's MCL draws its rays, particles and spread), and it has no vexsim logger (the LemLib port added it; the team's code has none). A run's MCL log plays on the field after it, beside the run, in the app.

## What the simulation found

Simulation, not the robot: the robot file isn't calibrated (below), and the branch hasn't run on a robot. Position error between FBLib's pose and the truth, in inches, mean / worst / final, averaged over 6 seeds, from a hand's placement error (0.5 in, 1°); the sweep *1239E six-bar on FBLib: RCL + MCL vs odometry*, beside the same sweep of the LemLib port on the same computer (its code at `b9ba5a3`, the team's 12/5 routes; this one's are their 12/7):

| Routine | Time (s), FBLib | RCL + MCL, FBLib | Odometry only, FBLib | Time (s), LemLib | RCL + MCL, LemLib | Odometry only, LemLib |
|---|---:|---:|---:|---:|---:|---:|
| L_5P | 14.9 | 11.7 / 24.2 / 5.3 | 15.1 / 20.0 / 11.5 | 14.7 | 11.4 / 23.7 / 8.4 | 18.0 / 23.6 / 15.7 |
| R_5P | 15.2 | 20.0 / 31.7 / 4.9 | 18.6 / 24.1 / 17.8 | 15.1 | 18.2 / 28.7 / 7.8 | 17.0 / 22.0 / 15.7 |
| L_4P_E | 15.0 | 14.5 / 28.4 / 14.2 | 17.8 / 22.8 / 22.5 | 15.6 | 20.5 / 34.6 / 27.9 | 18.9 / 24.2 / 23.9 |
| Skills | 52.5 | 2.0 / 14.2 / 1.7 | 8.7 / 14.9 / 9.2 | 53.7 | 1.0 / 12.7 / 0.8 | 9.4 / 14.9 / 9.8 |

- **Every routine runs to its end**, on FBLib's motions and the team's timeline. R_5P takes 15.19 s, past the 15 s of autonomous, as its LemLib version does (15.09); L_4P_E, which took 15.6 s on the 12/5 routes, takes 14.95 on the 12/7 ones.
- **The opening decides it, as on the LemLib port.** Every routine opens with an open-loop pivot backwards, one side at full speed and the other slow (`drive(-25, -127)` in L_5P, `-16` in L_4P_E, `-15` in skills, mirrored on the right), which this uncalibrated robot turns much further than the real one, sliding sideways where the one tracking wheel can't see. With odometry alone FBLib ends 7 to 23 in off. With RCL and MCL it ends within 2 in on 4 seeds of 6 for L_5P and R_5P and 3 for L_4P_E, where MCL settles on a wrong fit on the rest, and within 2.5 in on every seed of Skills (2 in on 4). The LemLib port ends within 2 in on 4, 3, 1 and 6 seeds of 6. Which seeds come back is chance: [the LemLib port's README](../1239e_six_bar/README.md#what-the-simulation-found) has why.
- **On the robot as the team's logs show it** (its turning fitted to theirs in phase 25.8; the sweep *1239E six-bar: on FBLib vs on LemLib*), L_5P stays within about an inch on every seed: 1.0 / 4.0 / 0.9 in 14.92 s on FBLib, 0.8 / 3.2 / 0.7 in 14.69 s on LemLib, neither lost (over 6 in off) on any of the six.

The two programs differ in more than the library: the team's routes changed between 12/5 and 12/7 (the openings, waits and timeouts, and the lift's heights halved in skills), so the table compares the team's two latest programs, not FBLib with LemLib on the same routes. Porting the team's 12/7 code onto LemLib again would separate them.

## Limits

- **Only what FBLib's `main` has.** A run lists no motions (FBLib's motion reports), offers no settings, runs no routes from the autonomous maker and no benchmark: those are FBLib's simulator support, on its branch `claude/vexsim-integration`. A route made for this project says its FBLib is from before it could run one. Once the six-bar branch takes that support (FBLib's `main`, when the integration branch is merged into it), the three FBLib edits above become FBLib's own and the rest comes with it.
- **The robot is the six-bar's model**, assumed where the code doesn't say (mass, footprint, three wheels a side, the mechanisms' loads), and its drive not calibrated: the same caveats as [the LemLib port's](../1239e_six_bar/README.md#the-robot-and-the-field), motor 20, the pins and cups and the 5.5 W motors included.
- **The screen draws nothing.** FBLib's selector and its preview build and run against vexsim's stand-in; the preview's dry run of `L_5P` is over before autonomous starts, as on a field.

## Keeping it up to date

Copy the branch's `src/`, `include/custom/` and `include/FBLib/` again, then put back each `// vexsim:` edit (`grep -rn vexsim` lists them; `tests/test_port_1239e_six_bar_fblib.py` checks that they are where this page says). The edits are small enough to make in FBLib's own branch, where they would do nothing on the robot.
