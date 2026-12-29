# FBLib in vexsim

[FBLib](https://github.com/jiazegao/FBLib) is a PROS 4 library with its own odometry, Monte Carlo localization (MCL), motions and a touchscreen selector. Its template project is team 1239E's six-bar robot. vexsim builds that project as it is and runs it on the six-bar robot as the team's logs show it (the template's own robot file, `sim/robot.yaml`).

This page says what the pair is for, what each side adds, what the first runs found, and how another library can do the same. To get FBLib and run it: [examples/fblib](../examples/fblib/README.md). FBLib's `six-bar` branch, the team's own program on FBLib, is in this repository as a project, with FBLib's support merged in ([below](#the-teams-own-program-on-fblib)).

## What it is for

| Goal | How | Time (4 cores) |
|---|---|---|
| **Check a route** | `vexsim run ... --headless` lists every motion: how it ended, how far the robot really was from its target, how far the code thought it was, how fast it still moved. The run ends with the autonomous time and the distance to the nearest wall | 5 s |
| **Check it over many runs** | `vexsim sweep Routes` puts the robot down a little off its start each time and sums each motion up over the runs: mean, 95th percentile and worst | 35 s for 16 runs |
| **Tune a route** | a sweep varies FBLib's gains, exit conditions or MCL constants per run, with no rebuild | 2 min for 54 runs |
| **Tune one motion** | `vexsim bench` (the app's *Bench* page) runs a turn, a drive, a curve to a pose or a path with each set of values on the same seeds, beside vexsim's own controllers | 20 s for 240 trials |
| **Develop localization** | a sweep varies any MCL constant and ranks its values by how far FBLib's position was from the truth, on the routes or on replays of a real robot's logs; `vexsim mcl-stats` scores FBLib's own MCL log as it scores the real ones ([below](#localization)) | 2 min for 60 runs; 4 min for 90 replays |
| **Edit a routine on the field** | the autonomous maker (`vexsim ui`) opens a routine of the project's auton file, draws its motions on the field, runs it as it changes with FBLib's own dry run as its plan, and writes each change into the C++ in place ([below](#routines-drawn-on-the-field)) | 4 s a run |
| **See it in the app** | `vexsim ui` lists a run's motions as it makes them, offers FBLib's settings as a form, and shows a sweep's ranking and each step over its runs ([below](#in-the-app)) | as the run goes |

FBLib has a simulator of its own, in its tests: an ideal drivetrain with virtual time, which runs a 15 s route in milliseconds and checks the library's logic. It can't slide sideways, so it agrees with vexsim on straight drives and turns on the spot and not on curves at speed. The two answer different questions, and FBLib keeps both.

## What each side has

| | vexsim | FBLib (its `main`: [examples/fblib](../examples/fblib/README.md)) |
|---|---|---|
| **Build** | the brain screen's stand-in takes a path preview: canvases, drawing calls, PROS's fonts ([cpp.md](cpp.md)) | nothing: the project builds as it is |
| **Choose a routine** | `--env` reaches the code | the run's `FBLIB_AUTON` picks what a tap on the screen would (`AutonSelector::select()`) |
| **The estimate** | `vexsim::report_pose` | the odometry task reports the chassis's pose |
| **Each motion** | `vexsim::motion_started` and `motion_ended`; the run records the true pose and speed at both ([below](#motion-reports)) | every motion names its target (`Motion::goal()`); the motion task reports its start and its `MotionExit` |
| **Settings per run** | a sweep's `vary`, a benchmark controller's `options`; robot code says which it reads (`vexsim::setting`), and the app makes a form of them | `ChassisConfig`'s gains, exits and MCL constants read them (`simulator::configured`); each is told to vexsim with the value the code has, the routine with the selector's names |
| **Repeatable runs** | `VEXSIM_SEED` | MCL seeds from it (`MclTracking::Config::seed`) |
| **The Brain's time** | `--cpu measure` and `charge` ([cpp.md](cpp.md#charging)); a log of the robot's says how long an update took ([hardware.md](hardware.md#localization-timing)) | its tasks have PROS names (`FBLib MCL`, `FBLib motion`, ...), and where the project has vexsim's logger, MCL tells it how long each update took |
| **The field** | elements whose config says `changes`; `vexsim::set_element` | `FieldObstacles` tells the field what it tells MCL and RCL: the template's `setPinTaken()` and `setAllianceBaseScored()` change its groups, named as the field's elements |
| **Benchmarks** | `vexsim::benchmark_task()`; how each trial ended ([benchmarking.md](benchmarking.md#how-a-trial-ended)) | `simulator::runBenchmark()` runs the task with FBLib's motion for it |
| **Many runs** | `vexsim sweep`, with each step summed up over the trials | saved runs and sweeps in its `.vexsim/` |
| **Localization** | `vexsim mcl-stats` (in the app, Analyze's *MCL logs*); `--follow LOG` on a run or a sweep (a run: the run bar's *Follow a robot's log*, or a log's *Replay*; a sweep: the Sweeps page's *Replay these logs*); a sweep's ranking | its MCL logs every update in 1239E's format (`MclTracking::startLog`); the template starts MCL in driver control for a replay (`FBLIB_LOCALIZE`) |
| **Routines** | the maker opens a routine of the auton file in its C++, reads the library's API from its headers, runs the routine by its name with the library's own dry run as its plan, and writes each change into the C++ in place | `simulator::runRoute()`, which the selector calls where it would run its routine; `FBLIB_AUTON`, which registers a routine beside it; `wait()`, a pause a preview skips; `Chassis::lastMotionId()`; `Chassis::moveThrough()`, a path through points made where the robot is; the motions vexsim's routes have ([below](#its-motions-beside-vexsims)); the template has a sample routine, which ends on a path |
| **Checks on a push** | CI runs its tests of FBLib on the pinned commit, and on FBLib's head to say when it has moved on; its browser tests run the app on FBLib's folder | CI runs its routines, the sample routine and its settings in vexsim (`sim/check.py`) |
| **The app** | `vexsim ui` opened on a project itself lists the robots, fields and scenarios it keeps beside its code (*Open folder…*, in the app's menu, offers such a project inside the folder open); a run's average error is measured while the program runs the robot; the Motions tab, the Settings form and the Sweeps page's ranking and steps ([below](#in-the-app)) | its files for vexsim in `sim/`, its saved runs with `program: .` |

On the robot none of FBLib's side does anything. One file, `Simulator.cpp`, has the only `#ifdef VEXSIM`; in a robot build its functions return at once.

## Its motions beside vexsim's

What a LemLib route of vexsim's or a Python controller does, FBLib has a call for:

| In vexsim | In FBLib |
|---|---|
| `move_to_point` | `moveToPoint(x, y)` |
| `move_to_pose` | `moveBoomerang(x, y, heading)` |
| `turn_to_heading`, `turn_to_point` | `turnToHeading(heading)`, `turnToPoint(x, y)` (`forwards: false` is `offset` 180) |
| `swing_to_heading`, `swing_to_point` | `swingToHeading(heading, side)`, `swingToPoint(x, y, side)` |
| `move_arc: [radius, degrees]`, vexsim's own | `movePlannedArc(radius, degrees)`. `moveArc(x, y, radius)` steers round one with the PIDs |
| `ramsete: [[x, y], ...]`, vexsim's own | `movePlanned({{x, y}, ...})`. `moveThrough()` drives the same path with no model of the drive |
| `Motions::settle()` | `settleAt(x, y)` |
| `bot.chassis.drive()`, on a trapezoid or an S-curve | `movePlannedDistance(inches)`, with `maxJerk` for the S-curve |
| `bot.chassis.follow(..., method="pure_pursuit")` | `movePurePursuit({{x, y}, ...})` |
| `wait_until` | `waitUntilDist(inches)`, and for a turn `waitUntilTurned(degrees)` |
| `max_lateral_accel`, LemLib's `horizontalDrift` | `maxLateralAccel`, the robot's (`ChassisConfig`) or one motion's |
| `slew_volts_per_s`, LemLib's `slew` | `slew`, likewise |

**The planned ones are vexsim's.** FBLib has vexsim's planner and its regulator, and a test there holds them to vexsim's numbers, so a planned motion drives what the maker draws: within 0.07 in of FBLib's own dry run, in a row of eight.

**The robot's numbers.** The planned motions need `ChassisConfig`'s `driveModel`, how the drive answers voltage, and every motion that curves goes by its `maxLateralAccel`. `vexsim calibrate ROBOT.yaml` prints both in C++ from the robot's config: the limit from its wheels' sideways grip (or its own `max_lateral_accel`), the model by driving it. With a log after it they're the real robot's, and what the log can't tell it says is the config's:

```
For a project on FBLib, in its ChassisConfig after any stallTimeoutMs, in place of its own:
  .maxLateralAccel = 12.9f, .driveModel = {.kS = 0.56f, .kV = 0.1539f, .kA = 0.0173f, .kT = 0.634f, .maxVelocity = 51.8f, .maxAccel = 220.8f},
```

In the app they're at the head of a routine in the maker, and under a fit on the Calibrate page. With them in the template's config, six planned motions in a row end within 0.17 in of their targets by FBLib's own position, where without they end up to 1.7 in off. `maxLateralAccel` slows every motion that curves, so routines tuned without one take longer with it ([FBLib's README](https://github.com/jiazegao/FBLib/blob/main/README.md#bends) has what it buys).

**In a benchmark** a controller's `motion` runs any of them by its name for the scenario's task, `movePlanned` for a path, say, and a planned one is scored against its own plan as vexsim's exported motions are.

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

A report costs no simulated time. A [route](../README.md#autonomous-routes)'s steps make the same rows without any report, since vexsim knows what each step aims for, so a sweep of LemLib routes and a sweep of FBLib routines read alike.

Each competition period is measured too: how long the code's `autonomous()` took, whether field control cut it off, and how far the robot's outline was from the nearest wall when it ended (the autonomous win point's perimeter rule).

## Localization

FBLib's own tests can't rank its filter's constants: their distance sensor is too simple, as its README says. vexsim's sensors are fitted to 1239E's SD-card logs (PLAN.md, section 21), and four things make them useful to FBLib:

- **The field shows what MCL does with each sensor.** After each update FBLib's MCL says, for each distance sensor, whether it used the reading or, in a word, why not (`obstacle`: the beam crosses one of the disabling obstacles a routine sets with `MclTracking::setObstacles()`; `out_of_range`, `wall_angle`, ...), through `vexsim::sensor_use`: the field draws the beams it left out faint, and the *Readings* say why under each one. The disabling obstacles themselves are drawn in red, in the drawing layer `mcl_obstacles`, and its particles with its estimate in the layer `mcl_particles`: 128 of them, 20 times a second, in a run that's watched or recorded. FBLib's pull requests [#5](https://github.com/jiazegao/FBLib/pull/5) (into `main`) and [#6](https://github.com/jiazegao/FBLib/pull/6) (into `six-bar`), merged on 12/10, added both; with a vexsim from before `sensor_use`, FBLib draws the obstacles and reports nothing.
- **Its filter writes the team's log.** `MclTracking::startLog()` logs every update in the format of 1239E's MCL logs: each sensor's reading, confidence, object size and status, the estimate, and 24 numbers on the filter. The template logs to the SD card when one is in, and a simulated run has one with `--sd FOLDER`. In the app every run has one, and the run's *Files* list its log, to play on the field as a real robot's plays, follow or download. So `vexsim mcl-stats`, the app's log view and `--follow` take FBLib's logs as they take the robot's, with no change to vexsim. In the app, Analyze's *MCL logs* tool scores a simulated run's log, from its card, beside the real robot's, as `vexsim mcl-stats` does, and the log bar's *Statistics* scores the one playing on the field.
- **A real log replays through it.** `vexsim run --follow LOG --env FBLIB_LOCALIZE=left` drives the simulated robot along the logged path through FBLib's driver control, with its MCL started where the log starts (`left` or `right`: with that route's exclusion lines). The run says how far FBLib's estimate was from the truth, which a real field never tells. In the app: click the log under *MCL logs* and *Replay* it with the saved run *Replay a left route's MCL log* (it sets `FBLIB_LOCALIZE=left`), or pick the log in the run bar's *Follow a robot's log* with `FBLIB_LOCALIZE=left` under *Environment for the program*.
- **A sweep ranks a setting.** `vexsim sweep "MCL: sensor lag"` on the routes, or `vexsim sweep --runs "Replay a left route's MCL log" --follow LOGS --vary FBLIB_MCL_SENSOR_LAG_MS=0,10,20,30,40` on replays: each value over every run, log and seed, best first. The replays run from the app's Sweeps page too (*Replay these logs*), and a saved sweep keeps its logs (`follow:`), so `vexsim sweep NAME` replays them again.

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

The filter's own timing isn't comparable: computing took no time in these runs (the robot's updates took 4.5 ms at the median and 20 at worst). [`--cpu charge`](cpp.md#charging) gives it an estimate of what it takes on a Brain.

**Ranked** (the routes: both, 6 seeds each; the replays: the nine logs, twice each, with the left route's exclusion lines):

| Setting | On the routes | On the replays |
|---|---|---|
| Sensor lag | 20 ms best: 1.05 in off on average, never lost. 0 ms worst: 1.28 in, lost in 2 of 12 | 20 ms best: 0.96 in. 10 and 0 ms worst: 1.07 in |
| Particles | 2048: never lost. 1024: lost in 1 of 12; 512: 3; 256: 5; 128: 6 | 2048: 0.96 in, lost in 3 of 18. 512: 1.21 in, 7 of 18. 128: 1.40 in, 6 of 18 |
| `faultTolerance` | 0.1 to 0.8: 1.04-1.13 in. 0.05: lost in 6 of 12 | not run |
| `syncPropDriving` | 0.1 to 0.8: 1.03-1.13 in, within noise | not run |
| MCL on or off | on: 0.95-1.12 in. Off: 6.4-7.9 in, lost in 16 of 16 | on: 0.96 in, lost in 3 of 18. Off: 3.59 in, 6 of 18 |

The team found 20-25 ms of sensor lag on the robot; the simulator, whose sensors trail the tracking wheel by 20-25 ms because the logs' do, agrees. Fewer particles cost accuracy here, and what the Brain can afford is a separate question: these runs weren't charged for computing. A sweep with `--cpu measure` [compares the two](benchmarking.md#cpu-budgets-for-pros-programs).

"Lost" counts the runs that were ever 6 in off. For the template's own settings that sits on a line: its worst moment on a route is 5.4 to 6.6 in. These tables are from FBLib `3efaf79`; since then FBLib finishes its selector's first preview before a simulated autonomous starts ([below](#routines-drawn-on-the-field)), which moves the start by a few hundredths of a second and changes a run as another seed does. On 8 placements each, the routes' average error is 1.02 and 1.14 in where it was 0.95 and 1.12, and 1 run of 8 on each crosses 6 in where none did. So read "never lost" as "about 6 in off at its worst", and trust the averages and the large counts (half the runs lost at 128 particles, or with `faultTolerance` 0.05).

On the replays the robot is "lost" (over 6 in off at some point) in 2 or 3 of 18 at every lag: nearly all in two logs, one of them 87 s long, which runs far past the route, where the left route's exclusion lines leave MCL few beams.

A replay follows the estimate the log recorded, which is the only record of where the real robot went: where the robot's localization was wrong, the replay drives the wrong path too. It tests a filter on a real robot's motion and simulated sensors, not on the real readings.

## Routines drawn on the field

The [autonomous maker](../README.md#7-the-browser-app-vexsim-ui) was LemLib's, for routes in YAML. In a project that holds FBLib it opens the project's routines instead: their C++ in its auton file, the only copy, read into the maker's steps and changed in place. FBLib's template has a sample, `robot::left2Pin`, registered with its selector under *Left 2 pin*:

```cpp
void left2Pin() {
    chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});      // where it starts
    robot::startLocalizationHere(RouteLines::LEFT, 0);
    chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false});
    chassis.turnToPoint(23.5f, 23.5f, 1000, {.offset = 180.0f});   // its back to the point
    robot::openClaw(150.0f, 127);
    ...
    wait(300);                                                  // FBLib's pause: a preview skips it
    ...
    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500);    // a path through two points
}
FBLIB_AUTON("Left 2 pin", left2Pin);
```

| | LemLib's routes | FBLib's routines |
|---|---|---|
| **Where it is** | a YAML file in the project's `routes/` | C++ in the project's auton file, registered by `FBLIB_AUTON` beside it (or `registerAuton` anywhere in `src/`) |
| **Its steps** | LemLib's motions, vexsim's own `move_arc` and `ramsete`, pauses and the team's functions | each top-level statement: one of the motions FBLib's headers declare, by their own names (`moveToPoint`, `moveThrough`...), a pause, a call, or code kept as it's written (an `if`, a loop) |
| **A motion call** | goes on at once unless `async: false` | waits for its motion unless its `async` argument is `true` |
| **Options** | LemLib's params | every field of the motion's params structs, as FBLib's headers declare it: its type, its default and its comment |
| **Where it runs** | in place of the routine `autonomous()` calls | by its own name, where FBLib's selector would run its routine, after what `autonomous()` does first |
| **Each motion's end** | read from LemLib's motion tasks | FBLib's own report of it: `Settled`, `Stopped`, `Timeout`... |
| **The plan** | the targets' geometry | FBLib's dry run of the routine, once the run brings it; the geometry until then |
| **For the robot** | `vexsim route export` writes them as routines | nothing to write: it's the robot's code |

**FBLib's API is read from its headers.** vexsim reads `FBLIB::Chassis`'s motions (each one that returns a `MotionResult` and takes a timeout), their parameters and every field of their params structs from the project's own copy of FBLib, so a field FBLib adds shows in the maker's forms with no change to vexsim. A field FBLib calls deprecated or of no effect in its comment is left out of the forms, and kept in the code. It also reads whether the project's FBLib has `waitUntilTurned()` and a `driveModel`: what its headers don't have isn't offered.

**Changes are made in place.** A drag on the field rewrites only the number it moves; a form's field is written as a designated initializer, in the order its struct declares them, in the style the file writes its numbers in. Every other byte of the file stays, its comments and its line endings too, and each change is read back before it's kept: one that wouldn't read back as asked is refused, saying why. *New route* appends a routine and its `FBLIB_AUTON` line to the auton file, which is the only file it changes.

**The plan is FBLib's own.** FBLib previews a routine on its selector's screen by running it against an ideal drive in no time (`Chassis::setDryRun`). A routine's run does the same first (the runner's plan mode, in a short run of its own) and returns each step's end, how long its motions took and how each ended, and the path. FBLib's `wait()` takes a preview no time. The maker draws that as the plan: the path dotted, each step's end a numbered outline. A step whose dry run already ends `Stopped`, `Stalled` or on its timeout is marked, since it won't reach its target on any robot. Until the first run comes back, and while a target is dragged, the plan is the targets' geometry, as LemLib's is.

**The run is the routine's.** vexsim compiles a copy of the auton file with a call before and after each step, on the step's own lines, so a compiler error is reported on its line of the real file. FBLib's selector asks vexsim which routine to run and runs it by its name in the selected routine's place. FBLib numbers its motions and reports each one to vexsim; the calls around each step say which numbers it issued, and when the chassis settled.

```text
$ vexsim route run . "Left 2 pin"
Left 2 pin: 12 step(s), done 7.92 s into the 15 s autonomous period
  step  ends at  took (s)  robot (x, y, θ)       FBLib (x, y, θ)       FBLib's plan          what
     1    0.000     0.000  57.0, 6.8, 90.0       57.4, 6.8, 90.0       57.0, 6.8, 90.0       robot::startLocalizationHere(lines=LEFT, wallSensor=0)
     2    1.580     1.580  34.6, 10.5, 157.8     34.4, 13.2, 157.8     35.4, 13.3, 112.8     moveToPoint (35, 14) timeout 2000 forwards false (stopped)
     3    2.580     1.000  34.6, 10.5, 141.0     32.5, 10.5, 140.9     35.4, 13.3, 129.1     turnToPoint (23.5, 23.5) timeout 1000 offset 180 (used up its timeout)
    ...
    10    6.450     1.740  46.4, 22.9, 290.0     46.6, 23.2, 290.0     46.3, 23.7, 273.8     moveToPoint (47, 23.5) timeout 2500 forwards false maxSpeed 60
    12    7.920     1.470  37.5, 36.3, 349.2     37.5, 37.5, 349.3     38.0, 37.3, 347.3     moveThrough (40, 29) (38, 38) timeout 2500
  FBLib's plan is its own dry run of the steps, on an ideal drive: 5.03 s of motion
```

**A path is FBLib's own.** A `moveThrough` step names the points its path goes through, and FBLib makes the path as the motion starts: a smooth curve from where the robot is then, setting off the way it faces, through each point, ending the way its last stretch goes or facing its `endHeading`. Its RAMSETE follows it. So a path starts where the step before really ended, a few inches from the plan or not, and nothing about it is written out but its points: `chassis.moveThrough({{40, 29}, {38, 38}}, 2500, {.bBar = 4})`. The curve is the one the maker draws (`pathThrough()` in FBLib is vexsim's path, held to its numbers by a test on each side). On the field the path's points drag like any target, and the *Move through* tool adds one where the field is clicked. `movePlanned` and `movePurePursuit` take the same points and `PathParams`. Driven backwards, a path sets off the way the robot's back faces, and `endHeading` is still the robot's. `smooth` makes its bends change gradually at the points. A point within half an inch of the one before is left out, and so is one within an inch and a half of where the robot starts: the maker says which. `movePlannedArc` is drawn as an arc from where the step before ends, and `settleAt` and `swingToPoint` have a point to drag. A step whose params are written as code (a constant for its `forwards` or its heading) is drawn dashed, to where its target says, with a *?* until a run says how it went; an arc or a distance that may go either way isn't drawn till then. `moveRAMSETE`'s list of poses is drawn as it's written, before any run: straight from where the robot is to each pose in turn, each pose with a handle for its place and one for the way it drives there.

**Routes from before.** Until PLAN.md's phase 29, FBLib's routines were drawn as YAML routes (`library: fblib`), which vexsim's runner ran and an export wrote into `src/vexsim_autons.cpp` and `include/vexsim_autons.hpp`. That's gone. A route that still says `library: fblib` says so when it's read, and `vexsim route convert ROUTE` writes it into the auton file as a routine registered under the route's name, each step FBLib's own call, leaving the route's file for you to delete. FBLib's sample was converted that way: run by its name, each step ends within 0.25 in of where the route's run ended it.

The findings below are from those routes: the motions, the robot and FBLib's code are the same.

**What the first routes showed** (FBLib at `a360695`, the robot as logged; simulation, not the robot):
- *The sample route* runs to its last target on three seeds: 6.7 to 7.4 s, ending 0.6 to 0.8 in from it.
- *A backwards `moveToPoint`* turns much further than its dry run: 23 in backwards from the start ends facing 172 to 198° where the dry run ends it at 113°, and 1.9 to 3.5 in from its target.
- *A boomerang the dry run can't make:* from (47, 22) facing 68° to (38, 38) facing 0° with lead 0.4, FBLib's own dry run ends `Stalled` 6.6 in to the side of the target. The maker marks the step before anything is simulated.
- *An exported routine drove as its route did:* with ideal sensors each of eight motions ended within 0.11 in of where the route's run ended it, the same way. With noisy sensors the two differ by about half an inch, as two seeds do: the selector previews the routine it has selected, so the two programs start autonomous at different moments.
- *FBLib's selector was still previewing when a simulated autonomous started.* A field leaves the robot disabled after `initialize()`; a simulated run doesn't, and a routine whose first step is a motion had it queue 13 ms behind the preview's simulated ones. FBLib now finishes its first preview before `initialize()` returns, in a simulated run only.

**What a path showed, and what FBLib does about it now** (FBLib at `70a0577` and at `a11e770`, the robot as logged; simulation, not the robot; FBLib's [sim/README.md](https://github.com/jiazegao/FBLib/blob/main/sim/README.md#what-the-makers-first-routes-showed) has the runs as a table of before and now):
- *It didn't stop.* `moveRAMSETE`'s speed profile fell as a plan the drive followed a tenth of a second late: a 57 in path at `max_speed` 90 reached its end at about 38 in/s, ran 5 in past it, and the stall exit ended the motion while it turned back. Now its forward command is never more than the lateral PID's for the distance left, as in FBLib's other motions: 13 to 18 in/s two inches out, an inch past the end at most, and it ends `Settled`.
- *It didn't start.* A path at `max_speed` 80 began at a tenth of that (about 0.75 V), which doesn't move the simulated robot, and the profile rose only with the distance covered. Now it rises with the time since the start too: moving after 0.1 s at any top speed.
- *It didn't settle inside 1 in and 2°.* It arrived an inch or more beside its end, where RAMSETE's corrections had faded with the speed to less than it takes to turn this drive at all. Now the last 12 in are steered with the angular PID at the path ahead and then at the end point (`approach`), a bend is taken at half of `max_accel` sideways, and at rest outside its tolerance the output grows until the robot moves (`settle_push`).
- *The sample route's path,* at FBLib's defaults, settles in 39 runs of 40: 1.5 s after it starts at the median, 0.6 in from its end by FBLib's own position (0.9 at worst) and 1.7 in in truth (2.1 at worst), which is how far FBLib's position is from the robot's by then. At `70a0577` it settled in 5 runs of 6, with its tolerances loosened to 2 in and 5°. With `approach: 0` (RAMSETE's steering to the end) it settles in 1 run of 40.
- *On the S-curve benchmark* (30 trials a row) every row but `max_speed` 50 ended `Settled` (it does too now, below), where four of six ended `Stalled` or `Stopped`: the defaults in 3.5 s, where they ended stalled after 4.0 s still doing 17 in/s; `max_speed` 70 in 5.8 s, where it ended stopped after 8.5 s. In each of those rows the robot truly ends within 2 in in 20 to 23 runs of 30, which is as often as its position allows; two of them had 5 and 6.
- *Slow motions:* `max_speed` caps what a side is told, the turn with the drive, and this robot takes 3.2 V a side to turn at all. So the S-curve at 50 timed out, and a boomerang at 40 drove past its target, 24 in to the side. Since 28 December a turn that's held back so gets more than `max_speed`, by what the drive motors measure ([FBLib's README](https://github.com/jiazegao/FBLib/blob/main/README.md#slow-motions)): the S-curve at 50 settles in 6.6 s, the boomerang at 60 in 3.2 and at 40 in 5.6.
- *A point behind the robot:* the path sets off the way the robot faces, so it begins with a loop, and RAMSETE's law can stand still on one: 450 of 882 such paths stalled at their start in FBLib's own dry run. Once it gets no further on the loop, `moveThrough` steers at the path ahead of it with the angular PID, and all 882 settle. The path itself is the same, so the maker draws it as it did.
- *Still the robot's:* its position slides in a fast bend, which no sideways wheel sees; and RAMSETE's own steering runs wide in bends with no limit for them, where `b_bar` 4 or a larger `approach` does better (`approach: 100` on the sample's route: 0.7 in from the end in truth at the median).
- *An exported path drove as its route did:* both made the same `moveThrough` call, and FBLib makes the path where the robot is.

## In the app

What `vexsim run --headless` and `vexsim sweep` print is on the page too, replays of a real robot's logs included (`vexsim ui`, opened on FBLib's folder; *Open folder…*, in the app's menu, offers a checkout of it inside the folder open). None of it is FBLib's alone: any program that [reports its motions](#motion-reports) or [says its settings](cpp.md#whats-simulated) gets the same.

- **Motions**, a tab under the field, is the motions table as the run makes it: each motion's target, how it ended in FBLib's word, how far the robot really was from the target, how far FBLib thought it was, and how fast it still moved. A motion that missed, or was called settled while moving, is marked. Each period has a line: how long `autonomous()` took, whether field control cut it off, the nearest wall. A recorded run keeps the table (`motions.json` in its folder), and there a motion's number takes the playhead to the moment it ended. Its *JSON* saves a recorded run's motions as `vexsim run --motions` writes them.
- **Settings**, in the run bar, is a form of what the program reads from the run: FBLib's routine and alliance as lists, and each gain, exit and MCL constant under its heading with the value the code has for it. A box that is filled in becomes that run's `NAME=value`, and an empty one keeps the code's value. The form is what the program last said when it ran, so it follows the code. Before a first run vexsim asks the program itself: it builds the project and runs it until `initialize()` is over (nothing is recorded, and a run started meanwhile shares the build), which FBLib's template takes about a second for once it is built. `vexsim run --headless --settings FILE` writes the same list as JSON, and so does the form's *JSON*.
- **A routine**, picked in the run bar's *Routine* list or *Watch*ed from the maker, runs live by its name, built as `vexsim run --routine` builds it: *Motions* lists each of its steps as it ends.
- **Sweeps** shows a result's ranking (the variations, best first, by FBLib's average error, with the runs that were lost), how far FBLib's position was from the truth at the end (mean / p95 / max, as `vexsim sweep` prints it), each variation's autonomous time and perimeter check, and every motion over the trials with the variations side by side: mean and worst distance from the target, and how it ended. *Vary* offers the settings by name, each with the code's value, and *Replay these logs* replays a real robot's logs through FBLib's driver control, each run once per log.

FBLib's left route lists its 18 motions there, and "MCL: sensor lag" its five values ranked.

## Checked on every push

Both repositories are public, so each tests against the other.

| Where | Runs | Against | A failure means |
|---|---|---|---|
| vexsim's CI, *FBLib (pinned)*, Linux and Windows | `tests/test_fblib.py` (35 tests) and the commands of FBLib's README | the FBLib commit `examples/scripts/fetch_fblib.py` names | a change to vexsim broke FBLib's use of it: the build fails |
| vexsim's CI, *Browser app* | `frontend/e2e/fblib.spec.ts` (6 tests), the app on FBLib's folder: a routine of the template opened against FBLib's plan; a routine made, drawn, dragged and saved, changing only the auton file; the settings as a form before anything has run, a run's motions, a sweep of a setting ranked; the sample routine run live from the run bar, to its end; the planned motions, paths and swings drawn, dragged, edited and run; a list of poses drawn and dragged, and a path's points put in another order | the same commit | a change to vexsim broke the app on an FBLib project: the build fails |
| vexsim's CI, *FBLib (head)* | the same | FBLib's `main` as it is | FBLib has moved on from the pinned commit: the job is red and the build still passes, until the pin moves |
| FBLib's CI, *In the vexsim simulator* | its `sim/check.py`: both routes, the sample routine run by its name with its path and its dry run, every routine registered and picked by its name, a run that writes the settings the library tells, a benchmark | vexsim's `ui` branch as it is | a change to FBLib broke a routine, or a change to vexsim broke FBLib's check |

FBLib's check has wide limits (a route finishes, FBLib's position is within 2.5 in of the truth on average, the robot ends off the perimeter): it catches a change that breaks a route, not one that makes it a little worse. To move the pin, see [examples/fblib](../examples/fblib/README.md).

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

Both routes ran out of time on their last drive, which started at about 14.1 s and needs 1.3 s. (Since 28 December they don't: from the fourth pin on the template's drive has 0.7 and 0.8 s less, and the last one is over by 14.6 s on average and 14.9 at the latest, as near its target.) FBLib's own simulator said the same (6-8 in short at 15 s). Most of the routes' other motions end on their timeout while still moving, by design: the template keeps 1239E's LemLib timeline, and each row is where the robot was at a hand-over.

**One motion at a time** (30 trials each):

| Motion | With the template's values | Changed |
|---|---|---|
| Turn 90° | ends `Stopped` 3.6° off every time; 3% within 2° | kD 8 for 11.17: settles every time 1.3° off, 87%, and faster (0.55 s for 0.68) |
| Drive 48 in | 0.73 in off, 87% within 1 in | kD 0.6 for 0.2: 0.38 in off, 100%, and faster (1.14 s for 1.51) |
| Boomerang to a pose | flat out: 3.7 in off, the estimate 3.9 in off | `maxSpeed` 100: 1.5 in off, 73% |
| RAMSETE S-curve, shoved | flat out: 9.7 in off the path at worst, ends `Stalled` at 17 in/s | `maxSpeed` 90, `bBar` 4: 3.1 in off the path, settles, 77% |

**On the whole left route,** kP 240 for the turns ends the last drive 0.7-0.9 in off where the template's 171.9 ends 1.2 in off; kP 120 ends it 3-8 in off.

**Worth a look in FBLib,** the benchmarks said, and what became of it (none is confirmed on a robot):
- The stall exit ended motions that were moving: RAMSETE flat out at 17 in/s, the boomerang at `maxSpeed` 40 at 5 in/s and 24 in short. RAMSETE slows for its end now, and the boomerang gets there.
- The boomerang at `maxSpeed` 60 and below, and RAMSETE at 50, timed out short of the target. They settle since a turn that's held back gets more than `maxSpeed` ([above](#routines-drawn-on-the-field)).
- `Drivetrain::horizontalDrift` is stored and never read. `maxLateralAccel` does what it's for, for every motion that curves ([above](#its-motions-beside-vexsims)).
- A drive called settled at 2.4 in/s in 30 of 30 trials: inside FBLib's own stop speed (8 in/s), and the robot rolls on from there. It still does.

## The team's own program on FBLib

FBLib's `six-bar` branch is no template: it is team 1239E's own six-bar program moved onto FBLib, its routes run by FBLib's motions on LemLib's timeline, its MCL, RCL and selector FBLib's. FBLib's support for the simulator is in it, and the few lines the program needs to use that, none of which does anything on the robot: a `Timer` on the brain's clock, three settings of its own (`tracking`, `localize`, `brake`), the field told what the routine took and scored (`simulator::setElement`), a benchmark's task first in `autonomous()`, each selector routine registered beside its function too (`FBLIB_AUTON`), and `// vexsim:` comments on its helpers. The program is in this repository as a PROS project, copied as it is from [`7d75020`](https://github.com/jiazegao/FBLib/tree/7d75020) (28 December), with the team's routes of 8 December and its distance sensors where the team corrected them to on 26 December: [examples/pros_projects/1239e_six_bar_fblib](../examples/pros_projects/1239e_six_bar_fblib/README.md). It runs on the six-bar robot as its CAD has it, and the middle pair of omni wheels it leaves out ([`1239e_six_bar_cad.yaml`](../examples/robots/1239e_six_bar_cad.yaml), both lift motors, as for skills; [`1239e_six_bar_cad_match.yaml`](../examples/robots/1239e_six_bar_cad_match.yaml), lift motor 20 unplugged, as for a match). Its saved runs are on the V5RC Override field as the game's drawings and CAD have it ([`v5rc_override.yaml`](../examples/fields/v5rc_override.yaml), and for Skills `v5rc_override_skills.yaml`): real goals, loaders, cups and pins, which its sensors read and the robot meets, while its MCL keeps its own map (`makeFieldMap()` in `configs.hpp`, given to FBLib by `setFieldMap()`); nothing of vexsim's field reaches the program but those readings.

| | The template (FBLib's `main`) | The six-bar program (FBLib's `six-bar`) |
|---|---|---|
| **Where** | FBLib's repository, fetched (`fetch_fblib.py`) | this one, copied: `examples/pros_projects/1239e_six_bar_fblib` |
| **Its routines** | registered with `registerAuton` and `FBLIB_AUTON` | the team's table (`AutonCollection`) registers them; `FBLIB_AUTON` beside each tells vexsim which function each name runs |
| **Choosing a routine** | `FBLIB_AUTON` (`AutonSelector::select()`), or by its name | the same |
| **Motions, settings, the maker, benchmarks** | yes | yes; its moves and turns drawn from their `// vexsim:` comments |
| **Its MCL log** | FBLib's (`MclTracking::startLog()`) | the team's, written after each FBLib update, `nan` where FBLib doesn't report |

On the CAD robot and the game's field, its four routines keep FBLib's position within an inch of the truth on average with MCL and RCL, and the match routines end 0.8 in off it on average, 2.2 at most; with odometry alone it is lost in 20 trials of 24 (the sweep *1239E six-bar on FBLib: RCL + MCL vs odometry*, 6 seeds a routine: its README has the table). Its turning gains stop a 90° turn 2.56° off on average, within 2° in 33% of 30 trials, in 0.69 s, where kD 8 for 11.17 leaves it 0.89° off (90%), in 0.61 s (`examples/scenarios/1239e_six_bar_fblib_turn_90.yaml`).

## For another library

FBLib's side is small, and nothing in it is FBLib's alone:

1. **One file knows about the simulator.** It includes `vexsim/sim.hpp` under `#ifdef VEXSIM` and gives the rest of the library plain functions that do nothing on the robot. No other file has an `#ifdef`.
2. **Report the pose** from the odometry loop (`vexsim::report_pose`).
3. **Report each motion** where motions start and end (`vexsim::motion_started`, `motion_ended`), with the target as the motion itself knows it. A motion defined from where the robot stands (a relative drive) knows its target once it has started.
4. **Read settings from the run:** an environment variable, or in a benchmark `vexsim::benchmark_task().options`. Apply them where the configuration is taken, so no caller changes. Say each one where it is read, with the value the code has for it (`vexsim::setting`), and the app offers them as a form and a sweep offers them to vary.
5. **Let the run choose** what a person would choose on the screen.
6. **Seed random numbers** from `VEXSIM_SEED`.
7. **Run a benchmark's task** with the library's own motion (`vexsim::benchmark_task()`), called first in `autonomous()`.
8. **Describe the robot** in a robot file, keep saved runs and sweeps in `.vexsim/`, and scenarios beside them.
9. **Run a routine by its name where the selected one runs:** call `vexsim::run_route()` there (FBLib's `simulator::runRoute()`, which its selector calls); it runs the routine the maker is trying, its steps marked as they go, and says whether there was one. The maker reads FBLib's motions from its headers (`vexsim/bridge/fblib_api.py`) and runs a routine with `vexsim/bridge/cpp/route/routine.cpp`, which asks FBLib's chassis which motions each step started (`lastMotionId()`), when they're over (`isSettled()`), and for its dry run (`setDryRun()`). Another library would need those three, its headers read as FBLib's are, and its own code for each in place of FBLib's.
10. **Log the localizer** in a format vexsim reads (1239E's MCL log: `vexsim/mcllog.py` has it line by line), and give the code a way to start localizing in driver control where the run put the robot (`VEXSIM_START`), so real logs replay through it.

A stand-in `vexsim/sim.hpp` that records the calls lets the library test all of this in its own tests, with no vexsim installed: FBLib's `tests/fakepros/vexsim/sim.hpp` is 250 lines.

## Limits

- **The robot file is a model.** It is fitted to the team's logs where they exist and assumed elsewhere; a gain that wins here is where to start on the robot.
- **Mechanisms don't handle game pieces.** The routine tells the field what it took or scored.
- **The screen draws nothing.** The selector and the path preview build and run against a stand-in.
- **A path is drawn from the plan.** The maker draws a `moveThrough` path from where the step before is planned to end; FBLib makes the real one from where the robot is when the step starts, so the two differ by as much as that step's end did.
- **What the maker draws of a call.** Any statement can be a step: one that isn't a motion, a pause or a call is kept as code, word for word. A call's arguments that are numbers, `true` or `false`, or an enum's values are fields of its form; others are code, edited as text and not dragged. A call of the team's own function is drawn on the field only where a `// vexsim:` comment above its declaration says how it moves: `drive(inches)`, `turn_by(degrees)`, `turn_to_heading(theta)`, `turn_to_point(x, y)`, `arc(radius, degrees)`, `point(x, y)`, `pose(x, y, theta)`, `none`, or `pause(ms)` for a pause ([what each is](../README.md#autonomous-routes)). Where the call passes on one of FBLib's params structs, its `.forwards = false` and its `.offset` are read too: `turnToPoint(47.5, 23.5, 400, {.offset = 180})` is drawn with its back to the point.
- **A start set by a function the routine calls.** Where a routine calls a function first that sets the pose (the team's routines call `leftGeneralStart()`), the maker draws it from there, as a run starts it, and says which function sets it; that start is changed in the function, not in the maker.
- **A program is asked for its settings once.** Before its first run vexsim runs it until `initialize()` is over and keeps what it said; after that the form follows the program's runs. A setting the code only says later in a run appears after such a run.
- **An FBLib from before its simulator support.** FBLib's `main` has the support since 12/9 (pull request #3), and its `six-bar` branch too (#4). vexsim fetches and tests the commit `examples/scripts/fetch_fblib.py` names. A project with an FBLib from before then builds and runs as any project does, without the reports and settings. The maker lists its routines, each saying its FBLib is from before it could run one by its name, and doesn't run them. Where the project also has 1239E's `include/custom/auton.hpp`, as the team's six-bar program did before 12/9, a run picks its routines from that header and runs them through the switch, as a LemLib project's are. With an FBLib that can run them, the routines it registers are the project's, header or not.
