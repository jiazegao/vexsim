# FBLib in vexsim

[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library with its own odometry, Monte Carlo localization (MCL), motions and a touchscreen selector. Its template project is team 1239E's six-bar robot. vexsim builds that project as it is and runs it on [the six-bar robot as the team's logs show it](../examples/robots/1239e_six_bar_as_logged.yaml).

This page says what the pair is for, what each side adds, what the first runs found, and how another library can do the same. To get FBLib and run it: [examples/fblib](../examples/fblib/README.md).

## What it is for

| Goal | How | Time (4 cores) |
|---|---|---|
| **Check a route** | `vexsim run ... --headless` lists every motion: how it ended, how far the robot really was from its target, how far the code thought it was, how fast it still moved. The run ends with the autonomous time and the distance to the nearest wall | 5 s |
| **Check it over many runs** | `vexsim sweep Routes` puts the robot down a little off its start each time and sums each motion up over the runs: mean, 95th percentile and worst | 35 s for 16 runs |
| **Tune a route** | a sweep varies FBLib's gains, exit conditions or MCL constants per run, with no rebuild | 2 min for 54 runs |
| **Tune one motion** | `vexsim bench` runs a turn, a drive, a curve to a pose or a path with each set of values on the same seeds, beside vexsim's own controllers | 20 s for 240 trials |
| **Develop localization** | a sweep varies any MCL constant and ranks its values by how far FBLib's position was from the truth, on the routes or on replays of a real robot's logs; `vexsim mcl-stats` scores FBLib's own MCL log as it scores the real ones ([below](#localization)) | 2 min for 60 runs; 4 min for 90 replays |

FBLib has a simulator of its own, in its tests: an ideal drivetrain with virtual time, which runs a 15 s route in milliseconds and checks the library's logic. It can't slide sideways, so it agrees with vexsim on straight drives and turns on the spot and not on curves at speed. The two answer different questions, and FBLib keeps both.

## What each side has

| | vexsim | FBLib (its branch `claude/vexsim-integration`: [examples/fblib](../examples/fblib/README.md)) |
|---|---|---|
| **Build** | the brain screen's stand-in takes a path preview: canvases, drawing calls, PROS's fonts ([cpp.md](cpp.md)) | nothing: the project builds as it is |
| **Choose a routine** | `--env` reaches the code | the run's `FBLIB_AUTON` picks what a tap on the screen would (`AutonSelector::select()`) |
| **The estimate** | `vexsim::report_pose` | the odometry task reports the chassis's pose |
| **Each motion** | `vexsim::motion_started` and `motion_ended`; the run records the true pose and speed at both ([below](#motion-reports)) | every motion names its target (`Motion::goal()`); the motion task reports its start and its `MotionExit` |
| **Settings per run** | a sweep's `vary`, a benchmark controller's `options` | `ChassisConfig`'s gains, exits and MCL constants read them (`simulator::configured`) |
| **Repeatable runs** | `VEXSIM_SEED` | MCL seeds from it (`MclTracking::Config::seed`) |
| **The field** | elements whose config says `changes`; `vexsim::set_element` | `setPinTaken()` and `setAllianceBaseScored()` tell the field what they tell MCL's map |
| **Benchmarks** | `vexsim::benchmark_task()`; how each trial ended ([benchmarking.md](benchmarking.md#how-a-trial-ended)) | `simulator::runBenchmark()` runs the task with FBLib's motion for it |
| **Many runs** | `vexsim sweep`, with each step summed up over the trials | saved runs and sweeps in its `.vexsim/` |
| **Localization** | `vexsim mcl-stats`; `--follow LOG` on a run or a sweep; a sweep's ranking | its MCL logs every update in 1239E's format (`MclTracking::startLog`); the template starts MCL in driver control for a replay (`FBLIB_LOCALIZE`) |
| **The app** | `vexsim ui` opened on a project itself lists the robots, fields and scenarios it keeps beside its code; a run's average error is measured while the program runs the robot | its files for vexsim in `sim/`, its saved runs with `program: .` |

On the robot none of FBLib's side does anything. One file, `Simulator.cpp`, has the only `#ifdef VEXSIM`; in a robot build its functions return at once.

## Motion reports

Robot code that knows what its motions aim for can say so:

```cpp
#ifdef VEXSIM
vexsim::motion_started(id, "moveToPoint", {.x = 24, .y = 24, .tolerance_in = 1});
// ... the motion ...
vexsim::motion_ended(id, "settled", vexsim::MotionEnd::settled);
#endif
```

vexsim then knows where the robot really was when the motion ended, and reports for each one:
- **really off:** the true distance to the target (for a turn, the true heading error);
- **it thought:** the same from the code's own estimate, which is what the code's exit conditions saw;
- **the difference:** the localization error at that moment;
- **still moving:** the true speed and turning over the last 30 ms, and a flag when the code called that settled (over 2 in/s or 10°/s);
- **missed:** called settled or passed, but outside the tolerance it gave.

A report costs no simulated time. A [route](../README.md#autonomous-routes)'s steps make the same rows without any report, since vexsim knows what each step aims for, so a sweep of LemLib routes and a sweep of FBLib routes read alike.

Each competition period is measured too: how long the code's `autonomous()` took, whether field control cut it off, and how far the robot's outline was from the nearest wall when it ended (the autonomous win point's perimeter rule).

## Localization

FBLib's own tests can't rank its filter's constants: their distance sensor is too simple, as its README says. vexsim's sensors are fitted to 1239E's SD-card logs (PLAN.md, section 21), and three things make them useful to FBLib:

- **Its filter writes the team's log.** `MclTracking::startLog()` logs every update in the format of 1239E's MCL logs: each sensor's reading, confidence, object size and status, the estimate, and 24 numbers on the filter. The template logs to the SD card when one is in, and a simulated run has one with `--sd FOLDER`. So `vexsim mcl-stats`, the app's log view and `--follow` take FBLib's logs as they take the robot's, with no change to vexsim.
- **A real log replays through it.** `vexsim run --follow LOG --env FBLIB_LOCALIZE=left` drives the simulated robot along the logged path through FBLib's driver control, with its MCL started where the log starts (`left` or `right`: with that route's exclusion lines). The run says how far FBLib's estimate was from the truth, which a real field never tells.
- **A sweep ranks a setting.** `vexsim sweep "MCL: sensor lag"` on the routes, or `vexsim sweep --runs "Replay a left route's MCL log" --follow LOGS --vary FBLIB_MCL_SENSOR_LAG_MS=0,10,20,30,40` on replays: each value over every run, log and seed, best first.

**Scored alike.** The nine logs of 1239E's robot from 12/3 (their filter, on the robot), FBLib's logs of replays of the same nine paths (its filter, in the simulator), and FBLib's log of its own left route:

| `vexsim mcl-stats` | 1239E's filter, the robot | FBLib, replaying those logs | FBLib, its left route |
|---|---|---|---|
| readings used each update | 2.48 | 2.42 | 2.43 |
| of those, more than 3 in off the map | 32.0% | 26.2% | 26.8% |
| a wall read short / long | 13.7% / 5.5% | 18.7% / 1.3% | 23.0% / 1.5% |
| effective particles (median, of 2048) | 765 | 694 | 745 |
| resamples a second | 6.2 | 7.5 | 8.0 |
| the estimate's jitter (rms) | 0.24 in | 0.25 in | 0.25 in |
| collapses | 0 | 0 | 0 |
| the sensors' sample period | 35.7 ms | 36.1 ms | 35.6 ms |
| readings behind the tracking wheel | 21.6 ms | 20.3 ms | 20.0 ms |

The filter's own timing isn't comparable: computing is free in the simulator (the robot's updates took 4.5 ms at the median and 20 at worst).

**Ranked** (the routes: both, 6 seeds each; the replays: the nine logs, twice each, with the left route's exclusion lines):

| Setting | On the routes | On the replays |
|---|---|---|
| Sensor lag | 20 ms best: 1.05 in off on average, never lost. 0 ms worst: 1.28 in, lost in 2 of 12 | 20 ms best: 0.96 in. 10 and 0 ms worst: 1.07 in |
| Particles | 2048: never lost. 1024: lost in 1 of 12; 512: 3; 256: 5; 128: 6 | 2048: 0.96 in, lost in 3 of 18. 512: 1.21 in, 7 of 18. 128: 1.40 in, 6 of 18 |
| `faultTolerance` | 0.1 to 0.8: 1.04-1.13 in. 0.05: lost in 6 of 12 | not run |
| `syncPropDriving` | 0.1 to 0.8: 1.03-1.13 in, within noise | not run |
| MCL on or off | on: 0.95-1.12 in. Off: 6.4-7.9 in, lost in 16 of 16 | on: 0.96 in, lost in 3 of 18. Off: 3.59 in, 6 of 18 |

The team found 20-25 ms of sensor lag on the robot; the simulator, whose sensors trail the tracking wheel by 20-25 ms because the logs' do, agrees. Fewer particles cost accuracy here, and what the Brain can afford is a separate question: the simulator doesn't charge for computing (PLAN.md, phase 20).

On the replays the robot is "lost" (over 6 in off at some point) in 2 or 3 of 18 at every lag: nearly all in two logs, one of them 87 s long, which runs far past the route, where the left route's exclusion lines leave MCL few beams.

A replay follows the estimate the log recorded, which is the only record of where the real robot went: where the robot's localization was wrong, the replay drives the wrong path too. It tests a filter on a real robot's motion and simulated sensors, not on the real readings.

## What the first runs found

On the six-bar robot as logged, 6 December 2026. These are simulation results, not measurements on the robot.

**The routes** (8 runs each, placed 0.5 in and 1° off):

| | Left 5 pin AWP | Right 5 pin AWP |
|---|---|---|
| `autonomous()` returns at | 14.94 s | 15.19 s, past the 15 s in every run |
| Its last drive, under field control (`--mode match`), is cut at 15 s | 4.6 in from its target on average (1.8-9.6), at 20 in/s | 3.8 in (0.1-9.0), at 20 in/s |
| The same drive, left to finish, ends | 1.0 in from its target (1.6 at worst), at 15.5 s | 1.0 in (1.5 at worst), at 15.4 s |
| FBLib's position, with MCL | 0.95 in off on average, never lost | 1.12 in, never lost |
| Without MCL | 6.4 in off, lost (over 6 in) in 8 of 8 | 7.9 in, lost in 8 of 8 |
| Its last drive without MCL | "settled" 3.6 in off, believing 0.6 in | "settled" 8.3 in off, believing 0.8 in |
| Nearest wall when `autonomous()` returned | 12.6 in or more | 15.0 in or more |

Both routes run out of time on their last drive, which starts at about 14.1 s and needs 1.3 s. FBLib's own simulator says the same (5-9 in short at 15 s, in its README). Most of the routes' other motions end on their timeout while still moving, by design: the template keeps 1239E's LemLib timeline, and each row is where the robot was at a hand-over.

**One motion at a time** (30 trials each):

| Motion | With the template's values | Changed |
|---|---|---|
| Turn 90° | ends `Stopped` 3.6° off every time; 3% within 2° | kD 8 for 11.17: settles every time 1.3° off, 87%, and faster (0.55 s for 0.68) |
| Drive 48 in | 0.73 in off, 87% within 1 in | kD 0.6 for 0.2: 0.38 in off, 100%, and faster (1.14 s for 1.51) |
| Boomerang to a pose | flat out: 3.7 in off, the estimate 3.9 in off | `maxSpeed` 100: 1.5 in off, 73% |
| RAMSETE S-curve, shoved | flat out: 9.7 in off the path at worst, ends `Stalled` at 17 in/s | `maxSpeed` 90, `bBar` 4: 3.1 in off the path, settles, 77% |

**On the whole left route,** kP 240 for the turns ends the last drive 0.7-0.9 in off where the template's 171.9 ends 1.2 in off; kP 120 ends it 3-8 in off.

**Worth a look in FBLib** (the benchmarks show them; none is confirmed on a robot):
- The stall exit ended motions that were moving: RAMSETE flat out at 17 in/s, the boomerang at `maxSpeed` 40 at 5 in/s and 24 in short.
- The boomerang at `maxSpeed` 60 and below, and RAMSETE at 50, time out short of the target.
- `Drivetrain::horizontalDrift` is stored and never read.
- A drive called settled at 2.4 in/s in 30 of 30 trials: inside FBLib's own stop speed (8 in/s), and the robot rolls on from there.

## For another library

FBLib's side is small, and nothing in it is FBLib's alone:

1. **One file knows about the simulator.** It includes `vexsim/sim.hpp` under `#ifdef VEXSIM` and gives the rest of the library plain functions that do nothing on the robot. No other file has an `#ifdef`.
2. **Report the pose** from the odometry loop (`vexsim::report_pose`).
3. **Report each motion** where motions start and end (`vexsim::motion_started`, `motion_ended`), with the target as the motion itself knows it. A motion defined from where the robot stands (a relative drive) knows its target once it has started.
4. **Read settings from the run:** an environment variable, or in a benchmark `vexsim::benchmark_task().options`. Apply them where the configuration is taken, so no caller changes.
5. **Let the run choose** what a person would choose on the screen.
6. **Seed random numbers** from `VEXSIM_SEED`.
7. **Run a benchmark's task** with the library's own motion (`vexsim::benchmark_task()`), called first in `autonomous()`.
8. **Describe the robot** in a robot file, keep saved runs and sweeps in `.vexsim/`, and scenarios beside them.
9. **Log the localizer** in a format vexsim reads (1239E's MCL log: `vexsim/mcllog.py` has it line by line), and give the code a way to start localizing in driver control where the run put the robot (`VEXSIM_START`), so real logs replay through it.

A stand-in `vexsim/sim.hpp` that records the calls lets the library test all of this in its own tests, with no vexsim installed: FBLib's `tests/fakepros/vexsim/sim.hpp` is 115 lines.

## Limits

- **The robot file is a model.** It is fitted to the team's logs where they exist and assumed elsewhere; a gain that wins here is where to start on the robot.
- **Mechanisms don't handle game pieces.** The routine tells the field what it took or scored.
- **The screen draws nothing.** The selector and the path preview build and run against a stand-in.
- **The app doesn't show the motions table yet.** `vexsim run --headless` and `vexsim sweep` print it; the app's Sweeps page shows a sweep's result without the per-step summary, which is in its `result.json` and `steps.csv`.
- **FBLib's side is on a branch of its own.** `claude/vexsim-integration` in FBLib's repository, which builds on its pull request's branch; neither is merged into its `main` yet. vexsim fetches and tests the commit `examples/scripts/fetch_fblib.py` names.
