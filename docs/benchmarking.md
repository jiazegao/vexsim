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

**Determinism.** Trials are deterministic: the same seed gives the same result in one process or many, on any run. A single `seed` reproduces an ordinary trial. To repeat a grid trial, use both of its seed columns.

### CPU budgets for PROS programs

Select **Measure Brain CPU for PROS runs** on Bench or Sweeps, or pass `--cpu measure` on the command line. Each task's measurements go in `cpu_trials.csv`, keyed by run, setting and seed. `cpu.json` contains the profiles and the accuracy versus CPU comparison. Keeping these diagnostics separate leaves `trials.csv` byte-identical with measurement on or off. Python controllers have no PROS tasks to profile.

```sh
vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 10 --cpu measure
vexsim sweep "Particle budgets" --runs "1239E six-bar on FBLib: Skills" --vary FBLIB_TRACKING=rcl+mcl --vary FBLIB_MCL_PARTICLES=256,512,1024,2048 --seeds 5 --max-seconds 75 --cpu measure
```

For the second command, the team program's `autonomous()` must reach `runAuton()` for the chosen routine to run. Check the reported steps before interpreting a sweep. Use `--cpu-session` to supply [Brain timings](calibration.md#brain-cpu-calibration). Until then the default estimates use the plan's 25× assumption.

The Pareto front minimizes mean total CPU utilization and the p95 final localization error across seeds of the same run. No other setting improves either value without worsening the other. The table shows mean MCL cost in Brain ms, or the highest periodic task mean when there is no MCL. The cheapest setting within `--cpu-epsilon` (default 0.1 in) of the best accuracy and the most accurate within budget are highlighted independently. Defaults are `--cpu-budget 60` percent and `--cpu-control-ms 2`. Give control tasks a name containing `control`, `motion` or `autonomous`. Unknown control response times cannot qualify.

For periodic tasks, the estimate iterates R = C + Σ ceil(R / Tⱼ) Cⱼ over other tasks of equal or higher priority. C is p95 CPU service time and T is median release spacing. The estimate flags overruns and reports reading age as T + R. This is a workload estimate, not a hard deadline guarantee. Spare budget can fund more particles or beams up to the sensors' 33 ms cadence, precomputation or logging. Sampling controls faster than 10 ms cannot make fresh readings arrive sooner.

### Repeated runs on one robot
[`robot_consistency.yaml`](../examples/scenarios/robot_consistency.yaml) crosses `robot_seeds` with `run_seeds`. Set both lists in YAML or pass both on the command line.

```sh
vexsim bench examples/scenarios/robot_consistency.yaml --robot-seeds 0,1 --run-seeds 10,11,12
```

For an Override run, `vexsim bench examples/scenarios/override_field_drive.yaml --seeds 40 --rules override` checks the motor ratings before starting. See [competition profiles and placement](override.md) for `randomize.element_offset_in`, `piece_offset_in`, `field_size_in` and the `field_placement` JSON column. The 55 W scenario twins use the same tasks and seeds as their originals.

The grid command above runs each of two robots three times. The robot seed fixes static sensor errors such as IMU scale and tracking-wheel diameter. The run seed selects placement, charge, varying physics parameters and sensor noise. To vary element positions, set `randomize.field_xy_in` to the standard deviation in inches per axis. Parts with the same name move together. Set `randomize.fix_field_offsets: true` to keep that layout for all runs of a robot.

`trials.csv` records both seeds. Its negative `seed` is a unique key for pairing the same robot and run in comparisons. `robot_spread.csv` reports sample standard deviations by robot and across all trials (blank robot seed). The pooled result includes differences between robots. A single observation has no sample standard deviation. For example, the default 10 × 10 grid gave a pooled final error SD of 0.471 in and individual SDs of 0.461–0.525 in.

**Options:** `--seeds N` and `--first-seed S` pick the seeds. `--workers` defaults to CPU cores - 1. `--localizers` and `--controllers` take comma-separated subsets of the scenario's lists. `--no-worst` skips the worst-case re-runs.

**The scenario's robot and field** are loaded before any trial runs: one that doesn't load is named, with why, and `vexsim bench` exits with 1.

**Speed:** about 0.15 s of CPU per trial for the example, with the compiled physics step ([models.md](models.md)). Its 600 trials take about 30 s on 4 cores.

**Assumptions.** Every run prints what it assumed of what nobody has measured on a robot, and its report and `bench.json` say so too: what `move_voltage(0)` does in each brake mode, and where `HOLD` holds ([models.md](models.md#firmware-behavior-modeled)). Set them in the robot's config to see how much a result depends on them.

## Example result: S-curve under a mid-path shove (100 seeds, 600 trials)

Made again on 23 December 2026, with [Phase 24](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824)'s planner and turning limit in the exported motions. Before them the exported RAMSETE took 4.47 s, and succeeded on 8% of the seeds on drive encoders. The four Python combinations haven't changed.

[`examples/scenarios/s_curve.yaml`](../examples/scenarios/s_curve.yaml): follow an S through four waypoints and get shoved sideways (25 N for 0.3 s) at 1.2 s. Each seed varies the robot's true start (σ 0.5 in, 1°; odometry believes it's exactly at the start), the battery charge (60–100%), and the omni roller friction (0.15–0.25). The followers: pure pursuit in Python; vexsim's own RAMSETE as an export runs it (`kind: vexsim_motions`), on the robot's tracking wheels and on its drive's encoders; and the textbook RAMSETE in Python.

| localizer / controller | success (≤ 2 in) | final error mean / p95 | localization error mean / p95 |
|---|---|---|---|
| tracking wheels + IMU / pure pursuit | 76% | 1.39 / 2.86 in | 1.38 / 2.85 in |
| drive encoders + IMU / pure pursuit | 7% | 4.50 / 7.79 in | 4.65 / 7.96 in |
| robot code / RAMSETE | 77% | 1.39 / 2.81 in | 1.39 / 2.84 in |
| robot code / RAMSETE on drive encoders | 47% | 2.31 / 4.56 in | 2.28 / 4.50 in |
| tracking wheels + IMU / textbook RAMSETE (Python) | 76% | 1.40 / 2.82 in | 1.38 / 2.85 in |
| drive encoders + IMU / textbook RAMSETE (Python) | 74% | 1.55 / 3.54 in | 1.58 / 3.53 in |

![Final position error, all 600 trials](benchmarks/s_curve_100/charts/final_position_error.png)

![Final error against localization error](benchmarks/s_curve_100/charts/where_the_final_error_comes_from.png)

**How to read this**
- **Drive encoders miss sideways slip.** For pure pursuit on drive encoders, the mean control error was only 0.19 in and the mean localization error was 4.65 in. Adding a horizontal tracking wheel brought the localization error down to 1.38 in. The exported follower showed the same, less strongly: 2.28 in on drive encoders and 1.39 in on tracking wheels.
- **All three tracking-wheel combinations succeeded on 76 or 77 seeds.** Compared with pure pursuit, the export gained two successes and lost one (McNemar p = 1), and its mean final error was the same (95% CI of the paired difference −0.05 to +0.05 in). It finished 1.11 s sooner (3.44 vs 4.55 s). Only energy failed the regression rules (90.62 vs 71.58 J).
- **The export works at its own limits.** Its tracker keeps each side's voltage within 5 V of the motors' back EMF, and under 11.5 V. One of the two held it back in 20% of its steps, mostly at launch and after the shove (`sat_share` 0.20, against 0.05 for the Python RAMSETE and 0.00 for pure pursuit).
- **Settling uses the robot's own estimate.** The exported motion slows its plan when behind and corrects its remaining error before braking. All 100 tracking-wheel runs reported `SETTLED` with mean control error 0.17 in. On 23 seeds the true position still missed the 2 in target. See [Phase 18](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824) for the comparisons against the previous controller and the block tests.
- **Python RAMSETE** uses the same default gains (b̄ = 2, ζ = 0.7), its own trajectory and wheel velocity control. It corrects its final position after the trajectory ends. With tracking wheels, its mean RMS error against its own timed plan was 2.99 in, compared with 1.67 in for the export. A Python program runs it with `chassis.follow(method="ramsete")`.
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
| `ltv` | `false` has RAMSETE keep the robot on its plan, in place of a regulator worked out for each plan (LTV) |
| `b_bar` or `b`, `zeta` | RAMSETE's gains, and giving one has RAMSETE track it. The steering gain is b = b̄ / W², with the track width W in metres (b̄ is 2 unless given; `b`, in 1/m², is deprecated). `zeta` is its damping (0.7) |
| `brake` | the drive's brake mode: `coast` (PROS's default), `brake` or `hold` |
| `odometry` | `tracking_wheels` (the robot's, where it has them; the default) or `drive`, LemLib's odometry from the drive's motor encoders. The IMU is used either way, where the robot has one |
| `kS`, `kV`, `kA`, `kT`, `kP`, `maxVelocity`, `maxAccel`, `maxLateralAccel` | the drive model's numbers, in place of the ones vexsim works out from the robot's config |
| `maxVolts` | Planning budget per wheel, default 10.5 V. Must exceed kS + kT and be at most 12 V. |
| `c2` | Set `true` for continuous curvature at regular interior knots. |
| `split`, `endVelocity` | Split at this zero-based interior waypoint index. Use 0 in/s for a stop there or a positive handoff speed in in/s. The last segment always stops. |

It takes `follow` tasks, on differential drives with both sides geared alike and tracking wheels that measure along or across the robot.

The autonomous maker and YAML routes use `max_volts`, `max_lateral_accel`, `start_velocity`, `end_velocity`, `ltv` and (on paths) `c2`. The corresponding C++ fields are `maxVolts`, `maxLateralAccel`, `startVelocity`, `endVelocity`, `ltv` and `c2`. A rolling handoff leaves the drive running. Follow it at once with another motion in the same direction: if nothing takes the drive over within 50 ms, it's stopped. The maker supplies the next entry automatically. Without an entry request the robot reads wheel speed and a preview from rest uses zero.

```yaml
steps:
  - {ramsete: [[-10, -20], [0, -5]], timeout: 4000, end_velocity: 20, async: false}
  - {ramsete: [[10, 10], [40, 10]], timeout: 4000, max_lateral_accel: 30, async: false}
```

**Example: LemLib's moveToPose against the Python boomerang** ([`examples/scenarios/lemlib_vs_python.yaml`](../examples/scenarios/lemlib_vs_python.yaml), 100 seeds). The task is the approach to (30, 30) facing 90°, on the example robot, with start placement error and varied roller friction:

| localizer / controller | success (≤ 2 in, 3°) | final error mean / p95 | completion time mean / p95 | localization error mean |
|---|---|---|---|---|
| tracking wheels + IMU / Python boomerang | 60% (26 timed out, 1 gave up) | 1.51 / 2.80 in | 3.37 / 6.00 s | 0.93 in |
| robot code / LemLib moveToPose | **88%** | **1.32 / 2.56 in** | 4.11 / 4.77 s | 0.91 in |

- LemLib took 0.74 s longer on average and never timed out. The boomerang was still correcting at the 6 s limit in 26 trials. In one it gave up settling, though inside the tolerance, which counts as a success.
- Mean localization error differed by only 0.02 in.

## Metrics
| Column | Meaning |
|---|---|
| `success` | finished within tolerance (and heading tolerance) before the time limit. It's judged by where the robot really ended, for every kind of controller alike, whatever the controller said of it |
| `timed_out` | the trial's time limit cut it off |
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
| `reported` | Python built-ins report `SETTLED`, `TIMEOUT` or `CANCELLED`. Robot code that [reports its motions](cpp.md) supplies its own result. |
| `gave_up` | by that account the controller ended its motion without arriving, before the time limit: its settling time ran out, it stalled. The trial still succeeds if the robot stopped inside the tolerance |
| `plan_rms_in` | RMS position error against the time-interpolated reference over its reported span up to completion. Python profiles and RAMSETE supply one. C++ can call `vexsim::report_plan(t, x, y)` with elapsed seconds and field inches. Unavailable without a timed plan. |
| `sat_share` | fraction of the run's 10 ms steps in which the controller could get no more out of the drive. A side counts when one of its motors is held to its current limit, gets less voltage than it was told, or was told all a command can ask (12 V). In a side with both kinds only its 11 W motors count, since a 5.5 W one is at its 8 V whenever they get more. A controller's own limits count too: a built-in's `max_volts`, and those robot code reports with [`vexsim::report_saturated()`](cpp.md), as vexsim's exported motions do |
| `awp_perimeter_gap_in`, `awp_perimeter_clear` | wall gap and clearance at exactly 15 s of autonomous. Empty without a sample or walls. |
| `contacts`, `toggle_contact`, `loader_contact` | what the robot hit, with named Toggle and Loader contacts flagged separately from the walls |
| `line_crossed` | whether any of the robot's outline entered the opposite half during observation. Empty without an autonomous line. |

The 15 s check is enabled by default for a `time_limit_s` of at least 15. Set `check_awp: true` on a short scenario to continue observing the robot after the trial. This leaves completion, final error and end-of-trial clearance at their original times. To define an autonomous boundary, add `- {type: autonomous_line, pos_in: [0, 0], heading_deg: 90}` to the field's `elements`. This example marks x = 0 and has no collision geometry. The simulator checks the outline every millisecond. A contact or crossing flag alone cannot establish the alliance's score.

`vexsim bench` prints a note for each that happened ("reported done while the robot still moved … in 30 of 30 trials"), and `summary.csv` and the report count them per combination. The app's *Bench* page lists the same notes under its table.

## Comparing two runs: `vexsim bench compare`
```
vexsim bench compare before/ after/                   # each combination the two runs share
vexsim bench compare docs/benchmarks/s_curve_100 --a "tracking wheels + IMU / pure pursuit" --b "robot code / RAMSETE"
```
`A` and `B` are bench output folders (or their `trials.csv`). With one folder, `--a` and `--b` pick two of its combinations, by `localizer / controller` or by a name only one has.

**Pairs, not summaries.** Trials pair by seed: the same seed starts the robot in the same place, with the same battery and the same drawn parameters, so a pair's difference is the change's alone, and pairs resolve far smaller changes than two summaries do. For each metric it prints the pairs' mean difference, B − A, with its 95% interval (Student's t), and the 95th percentile's change. For success: each side's rate with its Wilson 95% interval, and the seeds B gained and lost, with McNemar's exact p.

**The verdict.** B regresses on A unless all of these hold:
1. no new timeouts: trials the time limit cut off, or whose controller gave up;
2. final error: the mean difference's interval tops out at +0.15 in or less;
3. final error's p95 is A's + 0.30 in or less;
4. success is down 5 points at most, with no significant loss (McNemar p < 0.05);
5. completion time: the interval tops out at +0.10 s or less, unless `--trades-time` says B trades time for accuracy;
6. localization error at the end: the interval tops out at +0.10 in or less, and no more trials are lost (an estimate more than 6 in off at some point);
7. energy is 10% worse at most, and the motors' heat (their peak above the surroundings) 10% and 1 °C worse at most.

It claims an improvement when, besides, final error's interval is wholly below 0, and McNemar's p is under 0.05 (more gained than lost) or success is up 5 points. `--json FILE` writes the comparisons out; `--fail-on-regression` exits with 1 when B regresses, for scripts and CI. Runs that assumed differently (`bench.json`) are compared all the same, and the output says so. Results saved before 23 December 2026 counted a controller's own timeout as `timed_out` and never as a success, and missed most saturation: run them again before comparing those.

**In the app.** The *Bench* page's *Compare* (`vexsim ui`, [README section 7](../README.md#7-the-browser-app-vexsim-ui)) does the same for a benchmark run there or one in the folder (a `vexsim bench --out` folder, or `docs/benchmarks/s_curve_100`): A and B, each with its combination (B left as *A's benchmark*: two of A's; two benchmarks with no combination picked: each one they share), and *B trades time for accuracy* for `--trades-time`. It shows the same comparisons, rules and verdict, and *Download JSON* saves what `--json` writes.

**How many seeds.** 100 seeds for development and 300 for a release; tune on seeds from 1000 up (`--first-seed 1000`) and check on 0–99. To judge a controller change, compare its control error, apart from localization error: with realistic localization, 100 seeds couldn't resolve a 0.22 in control improvement in the true final error (its interval ±0.25 in). [PLAN.md section 20](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824) has where these rules come from.

## Drivetrains
The built-in Python controllers drive the `left` and `right` sides, so they work on differential drives and H-drives. To benchmark an X-drive or mecanum robot, use a PROS project controller (`kind: pros`), which drives whatever motors its code drives, or your own Python controller (`file.py:factory`).
