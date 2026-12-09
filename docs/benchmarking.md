# Benchmarking algorithms

`vexsim bench` runs a scenario many times (seeds) for every combination of the localizers and controllers it lists. Controllers can be Python, your PROS C++ project, or vexsim's own motions as an export runs them. Trials run in parallel processes, and the results come out as CSVs plus a self-contained HTML report. `vexsim bench compare` then compares two runs (or two combinations of one) seed by seed, and says whether one regresses on the other.

```
vexsim bench examples/scenarios/s_curve.yaml --seeds 100
```
| Output | Contents |
|---|---|
| `report.html` | settings, summary table, distribution charts, worst cases; opens in any browser, no internet needed |
| `trials.csv` | one row per trial: every metric, plus what was randomized (true start, battery charge, physics parameters) |
| `summary.csv` | per combination: success rate, timeouts, and mean / median / p95 / max of every metric |
| `bench.json` | how the trials were run: the scenario, the task, the seeds, the combinations, and what they assumed of what nobody has measured (`motor.zero_voltage`, `motor.hold_target`: [models.md](models.md#firmware-behavior-modeled)) |
| `charts/*.png` | the report's charts as images |
| `worst_<localizer>__<controller>.csv` | full telemetry of each combination's worst seed; watch it with `vexsim replay ROBOT.yaml worst_....csv` |

**Determinism.** Trials are deterministic: the same seed gives the same result in one process or many, on any run. Any row of `trials.csv` can be reproduced exactly from its seed.

**Options:** `--seeds N` and `--first-seed S` pick the seeds. `--workers` defaults to CPU cores - 1. `--localizers` and `--controllers` take comma-separated subsets of the scenario's lists. `--no-worst` skips the worst-case re-runs.

**The scenario's robot and field** are loaded before any trial runs: one that doesn't load is named, with why, and `vexsim bench` exits with 1.

**Speed:** about 0.15 s of CPU per trial for the example, with the compiled physics step ([models.md](models.md)). Its 600 trials take about 30 s on 4 cores.

**Assumptions.** Every run prints what it assumed of what nobody has measured on a robot, and its report and `bench.json` say so too: what `move_voltage(0)` does in each brake mode, and where `HOLD` holds ([models.md](models.md#firmware-behavior-modeled)). Set them in the robot's config to see how much a result depends on them.

## Example result: S-curve under a mid-path shove (100 seeds, 600 trials)
[`examples/scenarios/s_curve.yaml`](../examples/scenarios/s_curve.yaml): follow an S through four waypoints and get shoved sideways (25 N for 0.3 s) at 1.2 s. Each seed varies the robot's true start (σ 0.5 in, 1°; odometry believes it's exactly at the start), the battery charge (60–100%), and the omni roller friction (0.15–0.25). The followers: pure pursuit in Python; vexsim's own RAMSETE as an export runs it (`kind: vexsim_motions`), on the robot's tracking wheels and on its drive's encoders; and the textbook RAMSETE in Python.

| localizer / controller | success (≤ 2 in) | final error mean / p95 | localization error mean / p95 |
|---|---|---|---|
| tracking wheels + IMU / pure pursuit | 48% | 2.12 / 3.76 in | 1.39 / 2.88 in |
| drive encoders + IMU / pure pursuit | 18% | 3.58 / 6.52 in | 4.56 / 7.76 in |
| robot code / RAMSETE | **73%** | **1.59 / 3.47 in** | **1.38 / 2.86 in** |
| robot code / RAMSETE on drive encoders | 5% | 4.49 / 7.45 in | 4.34 / 7.47 in |
| tracking wheels + IMU / textbook RAMSETE (Python) | 17% | 3.39 / 5.86 in | 1.40 / 2.88 in |
| drive encoders + IMU / textbook RAMSETE (Python) | 18% | 3.07 / 5.12 in | 2.08 / 4.54 in |

![Final position error, all 600 trials](benchmarks/s_curve_100/charts/final_position_error.png)

![Final error against localization error](benchmarks/s_curve_100/charts/where_the_final_error_comes_from.png)

**How to read this**
- **Drive encoders never see the shove.** Their points lie along the diagonal of the scatter: the robot believed it was on the path, so its final error *is* its localization error. The horizontal tracking wheel measures the sideways slide, which cuts localization error by more than half, for vexsim's RAMSETE (LemLib's odometry) as for pure pursuit (vexsim's).
- **vexsim's own RAMSETE ends closest.** On tracking wheels it succeeds 73% of the time, against pure pursuit's 48%, with the same localization error (1.38 in against 1.39): the difference is control. Paired by seed (`vexsim bench compare`, below), it ends 0.53 in closer (95% interval 0.26 to 0.81 in), and of the seeds where one succeeds and the other doesn't, it wins 43 and loses 18 (McNemar's p = 0.002). It pays for that in time and energy: it follows its plan's clock, so every trial ends at 4.40 s wherever the robot is, 0.19 s after pure pursuit's on average, on 42% more energy. Ending on arrival, with a settle, is [phase 18](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824).
- **The textbook RAMSETE in Python is another controller.** It's `vexsim.algorithms.control.paths.Ramsete`, what a Python program's `chassis.follow(method="ramsete")` runs, not what an export runs: its own path and limits, a gain of b = 5 (b̄ = b·W² = 0.46 on this 12 in track, against vexsim's motions' 0.19), and wheel speeds through the motors' velocity loops in place of a feedforward model of the drive. It also ends on its plan's clock, at 3.40 s, and succeeds 17% of the time. This page used to publish its result as "RAMSETE"; vexsim's motions are what a route exports.
- **Nothing reaches 100%** within a strict 2 in tolerance after a shove and a start-placement error. The ~1.4 in floor of tracking-wheel localization comes largely from start placement: 1° of heading error grows to about 1.7 in across this roughly 100 in path.

Full report: [`benchmarks/s_curve_100/report.html`](benchmarks/s_curve_100/report.html). Download it and open it in a browser.

## Writing a scenario
```yaml
version: 1
name: Boomerang to a pose, 9 V vs 12 V         # shown in the report
description: ...
robot: ../robots/full_omni_6m.yaml             # relative to this file
field: ../fields/v5rc_empty.yaml               # optional
start: {x: 0, y: 0, heading: 0}                # inches, degrees CCW (field frame)
noise: default                                 # ideal | default | harsh for every sensor (optional)
battery_soc: 1.0
time_limit_s: 6                                # per trial; the controller is stopped after this
settle_window_s: 0.5                           # keep recording after the controller finishes
task: {type: move_to_pose, x: 30, y: 30, heading: 90}
disturbances:
  - {type: imu_bias_step, at_s: 1.0, deg_per_s: 0.5}
randomize:
  start_xy_in: 0.5                             # std. dev. of the true start vs. the believed one
  start_heading_deg: 1.0
  battery_soc: [0.6, 1.0]                      # uniform range per seed
  params:                                      # any robot override key, uniform range per seed
    wheel.omni.lateral_mu: [0.15, 0.25]
localizers: [tracking wheels + IMU]            # baseline names, "all", or file.py:factory
controllers:
  - {name: boomerang 9V, kind: boomerang}
  - {name: boomerang 12V, kind: boomerang, options: {max_volts: 12}}
```

**Fields and sensors.** A scenario's `field:` can be any field config, game elements included: the robot drives around obstacles and pushes pieces, and distance sensors see them. A robot with a GPS gets the `tracking wheels + IMU + GPS` baseline ([models.md](models.md#localization-baselines-vexsimalgorithmslocalization)), so GPS correction can be benchmarked against plain odometry.

**Tasks and their built-in controllers.** The first kind listed is the default. `options` are passed to the controller's constructor; see [programming.md](programming.md). A built-in takes the numbers among its constructor's arguments, less those the task gives it (a `ramsete`'s `b`, `zeta` and `lead_s`, and the rest to the trajectory it follows): the check names any other, and a value that isn't a number, before a trial runs.

| `task.type` | Fields | Built-in `kind`s |
|---|---|---|
| `move_to_point` | `x, y, forwards, tolerance_in` (1.5) | `move_to_point` |
| `move_to_pose` | `x, y, heading, tolerance_in` (2), `heading_tolerance_deg` (3) | `boomerang` |
| `turn_to_heading` | `heading, heading_tolerance_deg` (2) | `turn_pid` |
| `drive` | `distance_in, tolerance_in` (1) | `profiled_trapezoid`, `profiled_scurve` |
| `follow` | `waypoints, tolerance_in` (2, at the end) | `pure_pursuit`, `ramsete` (the textbook RAMSETE, in Python), `vexsim_motions` (vexsim's own, as exported: [below](#vexsims-own-motions-as-an-export-runs-them)) |

**Disturbances.** Times are from the start of the task.

| `type` | Fields | Effect |
|---|---|---|
| `push` | `at_s, duration_s, force_n: [fx, fy]` | external force at the CG, in the field frame (another robot shoving) |
| `imu_bias_step` | `at_s, deg_per_s, port` (optional) | the gyro bias jumps, as after a hard hit; calibration can't see it |
| `tracking_wheel_liftoff` | `at_s, duration_s, port` | a tracking wheel stops counting, e.g. over a field element |

## Your own algorithms
Point the scenario at a Python file and a factory function, relative to the scenario file:

```yaml
localizers: [tracking wheels + IMU, my_algos.py:make_ekf]
controllers:
  - {name: pure pursuit, kind: pure_pursuit}
  - {name: my follower, kind: my_algos.py:make_follower, options: {lookahead_in: 10}}
```

```python
# my_algos.py
from vexsim.algorithms.localization import Pose
from vexsim.algorithms.control.base import DriveCommand


def make_ekf(config):  # -> Localizer
    return MyEkf(config)  # needs .name, .reset(pose, frame), .update(frame) -> Pose


def make_follower(task, geometry, lookahead_in=12.0):  # -> Controller
    return MyFollower(task.waypoints, geometry, lookahead_in)  # .step(pose, frame, dt), .done()
```

**What your algorithms see.**
- A localizer receives the same `SensorFrame` PROS code would read (PROS units; see [conventions.md](conventions.md#sensor-readings)).
- A controller receives the localizer's pose estimate and returns a `DriveCommand` (volts, or wheel speed in in/s).
- Neither ever sees the true pose. That's what makes the comparison honest.

## C++ controllers: your PROS project
A controller can be a PROS project: its `autonomous()` gets the task, does its own localization, and is compared on the same seeds as the Python controllers.

```yaml
controllers:
  - {name: Python boomerang, kind: boomerang}
  - {name: LemLib moveToPose, kind: pros, project: ../pros_projects/lemlib_bench}
```
- **It runs like a match autonomous.** `vexsim bench` builds the project once, then runs `initialize()` and `autonomous()` in every trial.
- **The task comes from vexsim.** `vexsim::benchmark_task()` from `vexsim/sim.hpp` returns the type, the start pose its odometry should assume, the target, and for `follow` the reference path as a LemLib path file. Poses use the LemLib convention. Controller `options` arrive through `task.option(name, fallback)`.
- **Timing.** Completion is when `autonomous()` returns. Disturbances count from the start of `autonomous()`.
- **Localization is the code's own.** It shows as the localizer `robot code`, and its estimate is the pose the code reports (LemLib's is read automatically).

`examples/pros_projects/lemlib_bench` maps every task type to a LemLib motion, so it's a starting point for benchmarking your own LemLib settings:
```cpp
void autonomous() {
    vexsim::Task& task = vexsim::benchmark_task();
    chassis.setPose(task.start_x, task.start_y, task.start_theta);
    if (task.type == "move_to_pose")
        chassis.moveToPose(task.x, task.y, task.theta, task.timeout_ms);
    ...
    chassis.waitUntilDone();
}
```

## vexsim's own motions, as an export runs them
`kind: vexsim_motions` benchmarks vexsim's motions library (`vexsim/motions.hpp`, `vexsim::Motions`) as the autonomous maker exports it into a team's project. It's robot code: a PROS project that comes with vexsim, built with the library exactly as an export copies it. Each trial tells it what the robot is, from the robot's config: its drive's ports, gearing, wheels and track, its tracking wheels and IMU, and the model of its drive an export writes ([the README](../README.md#autonomous-routes)). It makes a LemLib chassis of them, calibrates in `initialize()`, and follows the task's waypoints with `Motions::ramsete`, as an exported route's step does. The trial is over when that motion is.

```yaml
controllers:
  - {name: RAMSETE, kind: vexsim_motions}
  - {name: RAMSETE on drive encoders, kind: vexsim_motions, options: {odometry: drive}}
  - {name: RAMSETE, b̄ 2, kind: vexsim_motions, options: {b_bar: 2, zeta: 0.7, brake: hold}}
```
| Option | Meaning |
|---|---|
| `b`, or `b_bar` | RAMSETE's gain: `b` in 1/m² (the library's default, 2), or `b_bar`, the same without units (b = b̄ / W², W the track width in metres) |
| `zeta` | RAMSETE's damping (0.7) |
| `brake` | the drive's brake mode: `coast` (PROS's default), `brake` or `hold` |
| `odometry` | `tracking_wheels` (the robot's, where it has them; the default) or `drive`, LemLib's odometry from the drive's motor encoders. The IMU is used either way, where the robot has one |
| `kS`, `kV`, `kA`, `kT`, `kP`, `maxVelocity`, `maxAccel`, `maxLateralAccel` | the drive model's numbers, in place of the ones vexsim works out from the robot's config |

It takes `follow` tasks, on differential drives with both sides geared alike and tracking wheels that measure along or across the robot.

**Example: LemLib's moveToPose against the Python boomerang** ([`examples/scenarios/lemlib_vs_python.yaml`](../examples/scenarios/lemlib_vs_python.yaml), 20 seeds). The task is the approach to (30, 30) facing 90°, on the example robot, with start placement error and varied roller friction:

| localizer / controller | success (≤ 2 in, 3°) | final error mean / p95 | completion time mean / p95 | localization error mean |
|---|---|---|---|---|
| tracking wheels + IMU / Python boomerang | 65% (4 timeouts) | 1.37 / 2.41 in | 2.87 / 6.01 s | 0.91 in |
| robot code / LemLib moveToPose | **95%** | **1.28 / 2.01 in** | 4.25 / 4.76 s | 0.92 in |

- **LemLib is slower but more reliable.** With its example gains it takes about 1.4 s longer, but it never timed out.
- **Its odometry is as good as vexsim's.** LemLib's tracking-wheel odometry matches the Python baseline's error almost exactly. The difference between the two rows is control, not localization.

## Metrics
| Column | Meaning |
|---|---|
| `success` | finished within tolerance (and heading tolerance) before the time limit |
| `timed_out` | the controller never reported done |
| `final_error_in`, `final_heading_error_deg` | true end pose against the target |
| `completion_time_s` | when the controller reported done |
| `settle_time_s` | from when the true pose stayed within tolerance to the end; empty if it never did |
| `overshoot_in` | point-like tasks: the furthest the robot went past the target along the approach |
| `path_rms_in`, `path_max_in` | follow tasks: true path's distance to the reference spline |
| `loc_error_final_in`, `loc_error_max_in` | the localizer's estimate against the truth |
| `loc_error_per_100in` | final localization error per 100 in driven |
| `energy_j`, `peak_motor_temp_c` | battery energy used; the hottest motor |
| `wall_contacts` | how many times the robot ran into a field wall during the trial; the HTML report shows its mean when any trial touched a wall |

### How a trial ended
A controller that says "done" while the robot still rolls, or 3 in from where it believes it is, can score well on `final_error_in` by luck. These say how it ended:

| Column | Meaning |
|---|---|
| `exit_speed_in_s`, `exit_yaw_deg_s` | the robot's true speed and turning, over the last 30 ms, when the controller reported done |
| `settled_while_moving` | it reported done above 2 in/s or 10°/s |
| `dwell_s` | how long the robot had been stopped inside the tolerance by then (0: it wasn't; empty: it timed out) |
| `control_error_in` | the estimate's distance to the target at the end: what the controller left of the position it was given. With `loc_error_final_in` it bounds `final_error_in`, and `vexsim bench compare` reports it, since it resolves a controller change that the true error hides behind localization noise |
| `lost` | the estimate was more than 6 in off at some point |
| `perimeter_gap_in`, `perimeter_clear` | on a field with walls: from the robot's outline to the nearest wall at the end, and whether it was clear of it |
| `reported` | robot code that [reports its motions](cpp.md): its own word for how the trial's motion ended (`settled`, `timeout`, ...) |

`vexsim bench` prints a note for each that happened ("reported done while the robot still moved … in 30 of 30 trials"), and `summary.csv` and the report count them per combination. The app's *Bench* page lists the same notes under its table.

## Comparing two runs: `vexsim bench compare`
```
vexsim bench compare before/ after/                   # each combination the two runs share
vexsim bench compare docs/benchmarks/s_curve_100 --a "tracking wheels + IMU / pure pursuit" --b "robot code / RAMSETE"
```
`A` and `B` are bench output folders (or their `trials.csv`). With one folder, `--a` and `--b` pick two of its combinations, by `localizer / controller` or by a name only one has.

**Pairs, not summaries.** Trials pair by seed: the same seed starts the robot in the same place, with the same battery and the same drawn parameters, so a pair's difference is the change's alone, and pairs resolve far smaller changes than two summaries do. For each metric it prints the pairs' mean difference, B − A, with its 95% interval (Student's t), and the 95th percentile's change. For success: each side's rate with its Wilson 95% interval, and the seeds B gained and lost, with McNemar's exact p.

**The verdict.** B regresses on A unless all of these hold:
1. no new timeouts;
2. final error: the mean difference's interval tops out at +0.15 in or less;
3. final error's p95 is A's + 0.30 in or less;
4. success is down 5 points at most, with no significant loss (McNemar p < 0.05);
5. completion time: the interval tops out at +0.10 s or less, unless `--trades-time` says B trades time for accuracy;
6. localization error at the end: the interval tops out at +0.10 in or less, and no more trials are lost (an estimate more than 6 in off at some point);
7. energy is 10% worse at most, and the motors' heat (their peak above the surroundings) 10% and 1 °C worse at most.

It claims an improvement when, besides, final error's interval is wholly below 0, and McNemar's p is under 0.05 (more gained than lost) or success is up 5 points. `--json FILE` writes the comparisons out; `--fail-on-regression` exits with 1 when B regresses, for scripts and CI. Runs that assumed differently (`bench.json`) are compared all the same, and the output says so.

**In the app.** The *Bench* page's *Compare* (`vexsim ui`, [README section 7](../README.md#7-the-browser-app-vexsim-ui)) does the same for a benchmark run there or one in the folder (a `vexsim bench --out` folder, or `docs/benchmarks/s_curve_100`): A and B, each with its combination (B left as *A's benchmark*: two of A's; two benchmarks with no combination picked: each one they share), and *B trades time for accuracy* for `--trades-time`. It shows the same comparisons, rules and verdict, and *Download JSON* saves what `--json` writes.

**How many seeds.** 100 seeds for development and 300 for a release; tune on seeds from 1000 up (`--first-seed 1000`) and check on 0–99. To judge a controller change, compare its control error, apart from localization error: with realistic localization, 100 seeds couldn't resolve a 0.22 in control improvement in the true final error (its interval ±0.25 in). [PLAN.md section 20](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824) has where these rules come from.

## Drivetrains
The built-in Python controllers drive the `left` and `right` sides, so they work on differential drives and H-drives. To benchmark an X-drive or mecanum robot, use a PROS project controller (`kind: pros`), which drives whatever motors its code drives, or your own Python controller (`file.py:factory`).
