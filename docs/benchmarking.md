# Benchmarking algorithms

`vexsim bench` runs a scenario many times (seeds) for every combination of the localizers and controllers it lists. Controllers can be Python, your PROS C++ project, or vexsim's own motions as an export runs them. Trials run in parallel processes, and the results come out as CSVs plus a self-contained HTML report. `vexsim bench compare` then compares two runs (or two combinations of one) seed by seed, and says whether one regresses on the other.

```
vexsim bench examples/scenarios/s_curve.yaml --seeds 100
```
| Output | Contents |
|---|---|
| `report.html` | settings, summary table, distribution charts, worst cases; opens in any browser, no internet needed |
| `trials.csv` | one row per trial: every metric, plus what was randomized (true start, battery charge, physics parameters), and for a trial that crashed, why |
| `summary.csv` | per combination: success rate, timeouts, crashes, and mean / median / p95 / max of every metric (p95 is the 95th percentile, between the two nearest trials) |
| `bench.json` | how the trials were run: the scenario, the task, the robot and field, the disturbances and time limit, the seeds, the combinations, and what they assumed of what nobody has measured (`motor.zero_voltage`, `motor.hold_target`: [models.md](models.md#firmware-behavior-modeled)) |
| `charts/*.png` | the report's charts as images |
| `worst_<localizer>__<controller>.csv` | full telemetry of each combination's worst seed; watch it with `vexsim replay ROBOT.yaml worst_....csv` |

**Determinism.** Trials are deterministic: the same seed gives the same result in one process or many, on any run. A single `seed` reproduces an ordinary trial. To repeat a grid trial, use both of its seed columns. What a seed draws for one thing (the start, the battery, each parameter) doesn't depend on what else the scenario varies, so a scenario with one more thing to vary still puts the robot down in the same places.

**A trial that crashes** doesn't stop the others. Its row has why it stopped (`error`) and no numbers, and it counts as no success. The command says each error as it first happens and counts them at the end, with the line of your own Python file it came from, or your robot code's last words. It then exits with 1. A benchmark whose every trial crashed, or whose PROS project doesn't build, writes nothing and says why. The worst cases are run again the same way: one that crashes then, as code that doesn't depend on its seed alone can, has no telemetry, and the report says so. Ctrl+C ends one once the trials under way are over, and nothing is written.

### CPU budgets for PROS programs

Pick *Measured on this computer* under **Brain CPU** on the app's *Bench* or *Sweeps* page, or pass `--cpu measure` on the command line. Each task's measurements go in `cpu_trials.csv`, keyed by run, setting and seed. `cpu.json` contains the profiles and the accuracy versus CPU comparison. Keeping these diagnostics separate leaves `trials.csv` byte-identical with measurement on or off. Python controllers have no PROS tasks to profile. The trials run on half the processors unless `--workers` says otherwise, since code [reads slower on a busy PC](cpp.md#measuring).

```sh
vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 10 --cpu measure
vexsim sweep "1239E six-bar on FBLib: MCL particles" --seeds 5 --cpu measure
```

The second is a saved sweep ([below](#particles-against-cpu-an-example)). Check that the routine ran, by the reported steps, before interpreting one. Use `--cpu-session` to supply [Brain timings](calibration.md#brain-cpu-calibration). Until then the default estimates use the plan's 25× assumption, and its range of 15 to 35.

A sweep's own choice goes before what its saved runs ask, `--cpu off` too, which counts none of it. Without `--cpu` (*As each saved run asks*, on the page) a run saved to be measured or charged is, and runs that ask for different things (one measured, one charged at 50×) get a table each. Each trial keeps what it was charged, so one watched on the field from the Sweeps page takes the same time.

The Pareto front minimizes mean total CPU utilization and the p95 final localization error across seeds of the same run. No other setting improves either value without worsening the other. The table shows mean MCL cost in Brain ms, or the highest periodic task mean when there is no MCL. The cheapest setting within `--cpu-epsilon` (default 0.1 in) of the best accuracy and the most accurate within budget are highlighted independently. (With a few seeds, a p95 is about the worst of them: [settings may well rank otherwise with more](#particles-against-cpu-an-example).) Defaults are `--cpu-budget 60` percent and `--cpu-control-ms 2`. Give control tasks a name containing `control`, `motion` or `autonomous`. (On the page: *As good as the best*, *CPU budget* and *Control within*.) Unknown control response times cannot qualify. A setting is compared only if every seed it was asked to run gave a result: one that crashed on the hard seeds looks its best on the rest. The table says how many did.

**The range.** The table has its CPU numbers at both ends of the range too, in brackets, and the budget is judged at each: *best in budget at 15× and 25×* is a setting that a slower Brain would have no time for. A dash at the upper end is a response that never comes: more work than the processor has time for. The front and the cheapest setting are the same at any speed.

**Response times.** For periodic tasks, the estimate iterates R = C + Σ ⌈R / Tⱼ⌉ Cⱼ over the other tasks that were there with it. Where they came and went, as LemLib's motions do with a task each, it's the longest it finds at any moment. C is the p95 of the work a task does each time round its loop, and T is the loop's median period. If the loop waits several times, as with two short delays before a long one, that's all of its slices together. A task of a higher priority goes first, whenever it's due. One of the same priority takes turns of a 1 ms tick with the task, so it only counts for as many ticks as the task has turns. (It may need more of those than it has milliseconds of work: one that begins as another's work is done is a short one.) So an MCL task of the control loop's own priority holds it up by a tick or two, however many particles it has. A higher priority for the loop is what helps there.

The estimate flags overruns and reports reading age as T + R. It's the worst case for work of that size, with everything due at once, but not a hard deadline guarantee: a task's longest slices are longer than its p95, and waits for a mutex aren't in it. In a replay ([`--cpu charge`](cpp.md#charging)) the response is what the simulated processor gave each task, at p95, with those waits. It's usually much shorter: things seldom come due at once.

Spare budget can fund more particles or beams up to the sensors' 33 ms cadence, precomputation or logging. Sampling controls faster than 10 ms cannot make fresh readings arrive sooner.

**Charging trials.** `--cpu charge --cpu-costs cpu.json` charges one run's recording to every trial. All the PROS programs have to be the one it was recorded from. Trials that vary a setting are charged what the recorded one cost, and the command says so: for what each value costs, record a run with each. A task that the recorded run never started costs nothing, so its setting is in no budget, and the table names it: record a run that does what the trials do. In the app, pick *Charged, from a measured run*, then the costs: a recorded run's of the same program, or a file's.

#### Particles against CPU: an example

How many particles should team 1239E's MCL have? The saved sweep *1239E six-bar on FBLib: MCL particles* does the Skills run with 256 to 2,048. How accurate each is takes many seeds, on a PC as busy as you like. What each costs takes a few, on a quiet one. So they run apart, and a script puts them together:

```sh
vexsim sweep "1239E six-bar on FBLib: MCL particles" --out particles
vexsim sweep "1239E six-bar on FBLib: MCL particles" --out particles --seeds 5 --workers 2 --cpu measure
python examples/scripts/mcl_particles.py particles
```

It compares the settings seed by seed, as a seed puts all of them through the same noise. On 25 December 2026, with 160 seeds a setting for the accuracy and 10 measured trials for the costs:

| Particles | Off through the run, mean (in) | Off at the end, mean (in) | At the end, 95% within (in) | Over 6 in off at some moment | An update at 15× / 25× / 35× (ms) | All tasks at 15× / 25× / 35× |
|---:|---:|---:|---:|---:|---:|---:|
| 256 | 0.96 ± 0.02 | 1.77 ± 0.18 | 4.2 (3.8 to 4.5) | 8 of 160 | 0.8 / 1.3 / 1.8 | 5 / 9 / 12% |
| 512 | 0.97 ± 0.02 | 1.84 ± 0.17 | 4.0 (3.9 to 4.2) | 9 of 160 | 1.3 / 2.2 / 3.1 | 8 / 13 / 18% |
| 1,024 | 0.95 ± 0.02 | 1.82 ± 0.19 | 4.1 (4.0 to 4.3) | 6 of 160 | 2.2 / 3.6 / 5.1 | 10 / 17 / 24% |
| 2,048 | 0.88 ± 0.02 | 1.62 ± 0.19 | 3.8 (3.5 to 4.0) | 1 of 160 | 4.1 / 6.8 / 9.5 | 17 / 28 / 39% |

- **Through the run, 2,048 particles are the best, by little:** 0.08 ± 0.05 in ahead of 256, 0.09 ± 0.05 of 512 and 0.07 ± 0.05 of 1,024, which are all within a tenth of an inch of each other. (These intervals all hold at once, 19 times in 20.) With the robot put down as a hand does it (`--placement 0.5,0.5,1`), 48 seeds don't tell 2,048 from 256: 0.05 ± 0.07 in ahead. The moments over 6 in off are nearly all at one place in the route, 43 s in, for 0.3 s at most.
- **At the end, no two can be told apart.** From seed to seed the difference between two settings varies by 1.4 to 1.7 in there, so to see one of 0.1 in takes 2,400 seeds or more. Through the run it varies by 0.2, and 60 seeds do. By the 95th percentile of five seeds, which comes first there is chance: of the 32 fives in these 160, each setting did in 7 to 9.
- **The budget doesn't choose between them.** All are far under 60%. Where one fails, all do: the limit of 2 ms for the control loop's response holds up to a Brain 20 to 22 times slower than the PC, and for none at 25. That estimate goes by ticks. A little more work, and it's about 3 ms where it was under 2, so costs that read 5% higher can turn the verdict. It's also the worst that can come together: in a replay at 25× the loop's work was done within 0.4 ms 95% of the time. A higher priority for the control task leaves it 0.2 ms at 35×, by the same estimate, whatever MCL costs.

- **All of that is with compute free. A slow Brain takes most of the lead.** With each setting charged its own costs at 35× (80 seeds), 2,048 particles were off by 0.05 ± 0.05 in more through the run than uncharged, and no better than 256 that these seeds show: 0.01 ± 0.05 in ahead, where uncharged they were by 0.07 ± 0.04. An update takes up to 15 ms there (95% of them), and what it finds is that much older.

**Once a Brain is measured, nothing has to run again.** What the script needs of these runs is kept in [`docs/benchmarks/mcl_particles`](benchmarks/mcl_particles) (`--keep` writes it), and it judges the budget at any factor:

```sh
python examples/scripts/mcl_particles.py --cpu-session SESSION
python examples/scripts/mcl_particles.py --cpu-factor 29
```

### Under both voltage caps
At 12 V a free 11 W motor turns at 113% of its rated speed, unless its firmware holds it to 100%, which nobody has measured ([models.md](models.md#firmware-behavior-modeled)). Until your robot [says which](hardware.md#measurements-for-t1t10), `assume: {voltage_cap: [none, rated]}` in a scenario runs each controller under both, on the same seeds.

[`straight_caps.yaml`](../examples/scenarios/straight_caps.yaml) is where it tells: 110 in straight across the field, by the Python point move and LemLib's `moveToPoint`, each at full power and at 10 V. Uncapped → capped, over 100 seeds:

| | Time (s) | Control error (in) | Success |
|---|---|---|---|
| Python at 12 V | 1.91 → 1.98 | 0.14 → 0.10 | 69 → 70% |
| Python at 10 V | 2.18, the same | 0.03, the same | 70%, the same |
| LemLib at 12 V | 2.04 → 2.09 | 0.61 → 0.68 | 62 → 62% |
| LemLib at 10 V | 2.29, the same | 0.78, the same | 59%, the same |

The cap is worth 0.05–0.07 s here, and doesn't change which is best. On the 55 W tank (`override_straight_caps.yaml`) it's worth 0.09 s at 12 V, and 0.005 s at 10 V, where its 5.5 W motors reach their own cap. The order stays the same there too.

On the S-curve (`s_curve_caps.yaml`) all of a seed's trials are the same under both caps, to the last digit: no controller there drives near the rated speed. So a scenario that ranks alike under both says nothing of the cap unless its trials differ.

**The verdict.** The command, the report and `bench.json` give the order under each cap: by success, then mean final error, then mean time. The ranking *flips* if two controllers change places and their pairs say so beyond chance under each cap, by the first of the three that can tell. If they change places otherwise, it's *unchanged but for chance*: with 20 seeds, two like controllers often do.

### Repeated runs on one robot
[`robot_consistency.yaml`](../examples/scenarios/robot_consistency.yaml) crosses `robot_seeds` with `run_seeds`. Set both lists in YAML (or in the scenario's Design view, as `0-9`), or pass both on the command line.

```sh
vexsim bench examples/scenarios/robot_consistency.yaml --robot-seeds 0,1 --run-seeds 10,11,12
```

For an Override run, `vexsim bench examples/scenarios/override_field_drive.yaml --seeds 40 --rules override` checks the motor ratings before starting. See [competition profiles and placement](override.md) for `randomize.element_offset_in`, `piece_offset_in`, `field_size_in` and the `field_placement` JSON column. The 55 W scenario twins use the same tasks and seeds as their originals.

A scenario with a grid runs it whatever `--seeds` says, and the command says that it's ignored. The app's *Bench* page takes a grid under *Trials*, in place of a scenario's own too, and the rules under *Motor rules*.

The grid command above runs each of two robots three times. The robot seed fixes static sensor errors such as IMU scale and tracking-wheel diameter. The run seed selects placement, charge, varying physics parameters and sensor noise. To vary element positions, set `randomize.field_xy_in` to the standard deviation in inches per axis. Parts with the same name move together. Set `randomize.fix_field_offsets: true` to keep that layout for all runs of a robot.

`trials.csv` records both seeds. Its negative `seed` is a unique key for pairing the same robot and run in comparisons. `robot_spread.csv` reports sample standard deviations by robot and across all trials (blank robot seed). The pooled result includes differences between robots. A single observation has no sample standard deviation. For example, the default 10 × 10 grid gave a pooled final error SD of 0.473 in and individual SDs of 0.458–0.526 in. A grid's trials aren't independent, which [comparing two](#a-grid-of-robots-by-runs) allows for.

**Options:** `--seeds N` and `--first-seed S` pick the seeds (but a grid's are its own). `--workers` defaults to CPU cores - 1, or half of them with `--cpu measure`. `--localizers` and `--controllers` take comma-separated subsets of the scenario's lists. `--no-worst` skips the worst-case re-runs.

**The scenario's robot and field** are loaded before any trial runs: one that doesn't load is named, with why, and `vexsim bench` exits with 1. So is what the scenario asks for that they haven't, each at its key, as the app's editor shows it at its line: a `randomize.params` key that isn't one of the [physics parameters](models.md), a localizer the robot's sensors don't allow (if it's to run), a wheel liftoff on a port with no rotation sensor. What would only change nothing (an IMU bias step on a port with no IMU) is a note, and the trials run.

**Speed:** about 0.15 s of CPU per trial for the example, with the compiled physics step ([models.md](models.md)). Its 700 trials take about 35 s on 4 cores.

**Assumptions.** Every run prints what it assumed of what nobody has measured on a robot, and its report and `bench.json` say so too: what `move_voltage(0)` does in each brake mode, and where `HOLD` holds ([models.md](models.md#firmware-behavior-modeled)). Set them in the robot's config to see how much a result depends on them.

## Example result: S-curve under a mid-path shove (100 seeds, 700 trials)

Made again on 25 December 2026, with the motions as [section 35 of the plan](../PLAN.md#35-the-marks-that-werent-met-and-what-was-found-on-the-way) leaves them. Since 23 December a seed draws its start, battery and friction differently, so these trials don't pair with older ones.

[`examples/scenarios/s_curve.yaml`](../examples/scenarios/s_curve.yaml): follow an S through four waypoints and get shoved sideways (25 N for 0.3 s) at 1.2 s. Each seed varies the robot's true start (σ 0.5 in, 1°; odometry believes it's exactly at the start), the battery charge (60–100%), and the omni roller friction (0.15–0.25). The followers: pure pursuit in Python; vexsim's own motions as an export runs them (`kind: vexsim_motions`), with LTV, their default, on the robot's tracking wheels and on its drive's encoders, and with RAMSETE; and the textbook RAMSETE in Python.

| localizer / controller | success (≤ 2 in) | final error mean / p95 | localization error mean / p95 | mean time |
|---|---|---|---|---|
| tracking wheels + IMU / pure pursuit | 77% | 1.48 / 3.22 in | 1.43 / 3.22 in | 4.60 s |
| drive encoders + IMU / pure pursuit | 7% | 4.13 / 6.60 in | 4.22 / 6.70 in | 4.84 s |
| robot code / LTV | 76% | 1.45 / 3.22 in | 1.44 / 3.23 in | 3.38 s |
| robot code / LTV on drive encoders | 70% | 1.61 / 3.52 in | 1.63 / 3.54 in | 3.31 s |
| robot code / RAMSETE | 76% | 1.46 / 3.09 in | 1.44 / 3.22 in | 4.29 s |
| tracking wheels + IMU / textbook RAMSETE (Python) | 76% | 1.49 / 3.07 in | 1.43 / 3.23 in | 3.50 s |
| drive encoders + IMU / textbook RAMSETE (Python) | 77% | 1.43 / 3.42 in | 1.52 / 3.49 in | 3.50 s |

![Final position error, all 700 trials](benchmarks/s_curve_100/charts/final_position_error.png)

![Final error against localization error](benchmarks/s_curve_100/charts/where_the_final_error_comes_from.png)

**How to read this**
- **Drive encoders miss sideways slip.** For pure pursuit on drive encoders, the mean control error was only 0.11 in and the mean localization error was 4.22 in. Adding a horizontal tracking wheel brought the localization error down to 1.43 in. The exported LTV showed the same, less strongly: 1.63 in on drive encoders and 1.44 in on tracking wheels.
- **All four tracking-wheel combinations succeeded on 76 or 77 seeds.** Compared with pure pursuit, LTV gained one success and lost two (McNemar p = 1), and its mean final error was the same (95% CI of the paired difference −0.07 to +0.01 in). By its own account it ended nearer its target, 0.12 in off for 0.31. It finished 1.21 s sooner (3.38 vs 4.60 s), for 7% more energy (78 vs 72 J). `bench compare` finds no regression.
- **LTV is quicker than RAMSETE, and stops nearer.** It took 0.90 s less (3.38 vs 4.29 s) and a quarter less energy (78 vs 103 J). RAMSETE comes in further beside the path's end, so it turns to put that right, then turns back. By its own account it ended 0.22 in from its target, against LTV's 0.12. The true errors are as good as the same, since most of either is localization. For its time and its energy, `bench compare` calls RAMSETE a regression from LTV.
- **The plan keeps to what the motors can do.** It holds each side's voltage within 5 V of the motors' back EMF, as well as under 10.5 V. The tracker allows its corrections 6.5 V, and 11.5 V in all. Those limits held LTV back in 0.7% of its steps (`sat_share`), and RAMSETE in 5.4%. The Python RAMSETE's share was 5.2%, and pure pursuit's 0.2%.
- **Settling uses the robot's own estimate.** The exported motion slows its plan when behind, corrects what's left before braking, and ends facing the way its path does. All 100 LTV runs on tracking wheels reported `SETTLED`. On 24 seeds the true position still missed the 2 in target.
- **Python RAMSETE** uses the same default gains (b̄ = 2, ζ = 0.7), its own trajectory and wheel velocity control. It corrects its final position and heading after the trajectory ends. With tracking wheels, its mean RMS error against its own timed plan was 2.93 in, compared with 1.89 in for the exported RAMSETE and 1.65 in for LTV. A Python program runs it with `chassis.follow(method="ramsete")`.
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
    motor.command_latency_ms: [5, 15]          # a whole-number setting: any whole number in it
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
  - {name: LTV, kind: vexsim_motions}
  - {name: LTV on drive encoders, kind: vexsim_motions, options: {odometry: drive}}
  - {name: "RAMSETE, b̄ 2", kind: vexsim_motions, options: {b_bar: 2, zeta: 0.7, brake: hold}}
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

One S-curve doesn't show everything, so [`examples/scripts/exported_motions.py`](../examples/scripts/exported_motions.py) runs the motions along eight paths on four robots, each left alone, shoved half way, shoved as it ends, and blocked. All 384 trials settle, facing within 1.5° of the way their path ends. Left alone, they take 0.13 s longer than planned on average, and stop 0.11 in from the target by their own account. `--ramsete` runs the other tracker, and `--off-centre` seven robots with their weight or their grippy wheels at one end, which turn about a point off their middle. All 672 of theirs settle too.

The autonomous maker and YAML routes use `max_volts`, `max_lateral_accel`, `start_velocity`, `end_velocity`, `ltv` and (on paths) `c2`. The corresponding C++ fields are `maxVolts`, `maxLateralAccel`, `startVelocity`, `endVelocity`, `ltv` and `c2`. A rolling handoff leaves the drive running. Follow it at once with another motion in the same direction: if nothing takes the drive over within 50 ms, it's stopped. The maker supplies the next entry automatically. Without an entry request the robot reads wheel speed and a preview from rest uses zero.

```yaml
steps:
  - {ramsete: [[-10, -20], [0, -5]], timeout: 4000, end_velocity: 20, async: false}
  - {ramsete: [[10, 10], [40, 10]], timeout: 4000, max_lateral_accel: 30, async: false}
```

**Example: LemLib's moveToPose against the Python boomerang** ([`examples/scenarios/lemlib_vs_python.yaml`](../examples/scenarios/lemlib_vs_python.yaml), 100 seeds). The task is the approach to (30, 30) facing 90°, on the example robot, with start placement error and varied roller friction:

| localizer / controller | success (≤ 2 in, 3°) | final error mean / p95 | completion time mean / p95 | localization error mean |
|---|---|---|---|---|
| tracking wheels + IMU / Python boomerang | **96%** | **0.94 / 1.92 in** | 2.34 / 3.06 s | 0.90 in |
| robot code / LemLib moveToPose | 86% | 1.28 / 2.28 in | 4.16 / 4.72 s | 0.90 in |

- Neither ever timed out, and LemLib took 1.82 s longer on average. LemLib's boomerang ends where it came in. The Python one turns aside, drives and turns back if that's over 0.75 in to the side. It had to in 22 of these trials. It steers the point of the robot that goes the way it faces in a bend ([how](programming.md#how-a-motion-ends)): steered by its middle, it had to in 70, and took 2.88 s.
- They localized equally well.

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
| `wall_contacts` | how many times the robot ran into a field wall during the trial; the HTML report shows its mean when any trial touched a wall. Only the walls count: `contacts` names a goal, a Toggle or another obstacle it hit. (Results saved before 23 December 2026 counted those too) |
| `error` | why the trial stopped, if it crashed; it has no numbers then |

### How a trial ended
A controller that says "done" while the robot still rolls, or 3 in from where it believes it is, can score well on `final_error_in` by luck. These say how it ended:

| Column | Meaning |
|---|---|
| `exit_speed_in_s`, `exit_yaw_deg_s` | the robot's true speed and turning, over the last 30 ms, when the controller reported done |
| `settled_while_moving` | it reported done above 2 in/s or 10°/s |
| `dwell_s` | how long the robot had been stopped inside the tolerance by then (0: it wasn't; empty: it timed out) |
| `control_error_in` | the estimate's distance to the target at the end: what the controller left of the position it was given. With `loc_error_final_in` it bounds `final_error_in`. `vexsim bench compare` judges it, since it resolves a controller change that the true error hides behind localization noise. A `drive`'s or a turn's target is measured from where the robot believed it started, since its controller can't see how far off it was put down (so there it's no bound) |
| `lost` | the estimate was more than 6 in off at some point |
| `perimeter_gap_in`, `perimeter_clear` | on a field with walls: from the robot's outline to the nearest wall at the end, and whether it was clear of it |
| `reported` | Python built-ins report `SETTLED`, `TIMEOUT` or `CANCELLED`. Robot code that [reports its motions](cpp.md) supplies its own result. |
| `gave_up` | by that account the controller ended its motion without arriving, before the time limit: its settling time ran out, it stalled. The trial still succeeds if the robot stopped inside the tolerance |
| `plan_rms_in` | RMS position error against the time-interpolated reference over its reported span up to completion. Python profiles and RAMSETE supply one. C++ can call `vexsim::report_plan(t, x, y)` with elapsed seconds and field inches. Unavailable without a timed plan. |
| `sat_share` | fraction of the run's 10 ms steps in which the controller could get no more out of the drive. A side counts when one of its motors is held to its current limit, gets less voltage than it was told, or was told all a command can ask (12 V). In a side with both kinds only its 11 W motors count, since a 5.5 W one is at its 8 V whenever they get more. A controller's own limits count too: a built-in's `max_volts`, and those robot code reports with [`vexsim::report_saturated()`](cpp.md), as vexsim's exported motions do |
| `awp_perimeter_gap_in`, `awp_perimeter_clear` | wall gap and clearance at exactly 15 s of autonomous. Empty without a sample or walls. |
| `contacts`, `toggle_contact`, `loader_contact` | what the robot hit, with named Toggle and Loader contacts flagged separately from the walls |
| `line_crossed` | whether any of the robot's outline entered the opposite half during observation. Empty without an autonomous line. |

The 15 s check is enabled by default for a `time_limit_s` of at least 15. Set `check_awp: true` on a short scenario to continue observing the robot after the trial. This leaves completion, final error and end-of-trial clearance at their original times. To define an autonomous boundary, add `- {type: autonomous_line, pos_in: [0, 0], heading_deg: 90}` to the field's `elements` (*Add*, *Line* in its Design view). This example marks x = 0 and has no collision geometry. The simulator checks the outline every millisecond. A contact or crossing flag alone cannot establish the alliance's score, which vexsim doesn't keep. If your own script counts it, `vexsim.runtime.motions.awp_thresholds_met(event, pin_halves, goals_with_two, perimeter_clear)` says whether it meets the autonomous win point's thresholds.

`vexsim bench` prints a note for each that happened ("reported done while the robot still moved … in 30 of 30 trials"), and `summary.csv` and the report count them per combination. The app's *Bench* page lists the same notes under its table.

## Comparing two runs: `vexsim bench compare`
```
vexsim bench compare before/ after/                   # each combination the two runs share
vexsim bench compare docs/benchmarks/s_curve_100 --a "tracking wheels + IMU / pure pursuit" --b "robot code / LTV"
```
`A` and `B` are bench output folders (or their `trials.csv`). With one folder, `--a` and `--b` pick two of its combinations, by `localizer / controller` or by a name only one has.

**Pairs, not summaries.** Trials pair by seed: the same seed starts the robot in the same place, with the same battery and the same drawn parameters, so a pair's difference is the change's alone, and pairs resolve far smaller changes than two summaries do. For each metric it prints the pairs' mean difference, B − A, with its 95% interval (Student's t), and the 95th percentile's change. For success: each side's rate with its Wilson 95% interval, and the seeds B gained and lost, with McNemar's exact p.

**What must be the same.** Another task isn't compared, and neither is a seed that isn't the same trial on both sides: another start or field layout, or another value of something both draw (a parameter, the battery's charge). The command says what differs and exits with 1. Anything else the two ran under that differs is compared, and said in a note: the robot (or the same file, changed in between), its motor rules, the field, the sensor noise, the disturbances, the time limit, the CPU time its trials were [charged](cpp.md#charging), a battery fixed at another charge, a parameter that only one of them varies, and what they assumed. What an older `bench.json` doesn't record is listed as not checked.

**The verdict.** B regresses on A unless all of these hold:
1. no new timeouts or crashes: trials the time limit cut off, whose controller gave up, or that stopped with an error;
2. final error: the mean difference's interval tops out at +0.15 in or less;
3. final error's p95 is A's + 0.30 in or less;
4. final heading error, for a turn or a pose: the interval tops out at +0.5° or less, and the p95 is A's + 1° or less;
5. control error: the interval tops out at +0.15 in or less, where the two localize alike;
6. success is down 5 points at most, with no significant loss (McNemar p < 0.05);
7. completion time: the interval tops out at +0.10 s or less, unless `--trades-time` says B trades time for accuracy;
8. localization error at the end: the interval tops out at +0.10 in or less, and no more trials are lost (an estimate more than 6 in off at some point);
9. energy is 10% worse at most, and the motors' heat (their peak above the surroundings) 10% and 1 °C worse at most.

It claims an improvement when, besides, one of these holds, and says which:
- *final error* or *final heading error:* its interval is wholly below 0, and McNemar's p is under 0.05 (more gained than lost) or success is up 5 points;
- *control error:* its interval is wholly below 0 and its mean at least 0.15 in better, where the two localize alike, and the robot neither surely ends further off nor succeeds less often.

"Regression" means that B can't be cleared, not always that it's worse. A rule that fails only because its interval is wide says so (*too few trials to tell*): run more seeds.

**Control error** is what shows a change to a controller. With realistic localization, 100 seeds couldn't resolve a 0.22 in control improvement in the true final error (its interval ±0.25 in), and did in control error (±0.06). It's judged beside the true error, not instead of it. It's measured from the robot's own estimate, so it says nothing between two that localize differently. It isn't judged between two localizers (encoders and tracking wheels, say), where localization errors at the end differ by over 0.10 in and not by chance, or in a result from before it was measured. Robot code doesn't say how it localizes, so there only the errors can tell.

`--json FILE` writes the comparisons out; `--fail-on-regression` exits with 1 when B regresses, for scripts and CI. Results saved before 23 December 2026 counted a controller's own timeout as `timed_out` and never as a success, and missed most saturation. Those with no `robot` in their `bench.json` drew each seed's trial differently, and don't pair with newer ones: run them again.

### A grid of robots by runs
A grid's trials share a robot along one side and a run along the other, so they aren't independent. On the S-curve most of a pair's difference comes from its run (where the robot was put down, its battery, its friction). Where all of it does, 10 × 10 trials say no more than 10 would, and an interval that took them for 100 would be a third as wide as it should be. So a grid's interval is worked out from the spread between its robots, from the spread between its runs, and from both at once, and the widest is given. Success goes the same way: its interval is for as many independent trials as the grid is worth, never fewer than its shorter side has, and p is no smaller than that spread allows.

In simulations of grids from 2 × 3 to 20 × 5, 95% intervals made so held the truth 94–99% of the time (under 90% only for very lopsided numbers or grids), and those of success rates about 90–99%. Taken for independent trials, they held it as little as 27%.

A small grid's intervals are wide, since a few robots say little of the next one. It can seldom clear a change: a B that's just as good will mostly get "regression", with *too few trials to tell*. To compare two controllers, use a plain list of seeds. It tells more for the same number of trials, since each has a robot and a run of its own.

**Shares are in percent.** The drive's saturation is a share of the run (`sat_share`), mostly a few percent, so the comparison says it so. `--json` has it as `trials.csv` does, from 0 to 1.

**In the app.** The *Bench* page's *Compare* (`vexsim ui`, [README section 7](../README.md#7-the-browser-app-vexsim-ui)) does the same for a benchmark run there or one in the folder (a `vexsim bench --out` folder, or `docs/benchmarks/s_curve_100`): A and B, each with its combination (B left as *A's benchmark*: two of A's; two benchmarks with no combination picked: each one they share), and *B trades time for accuracy* for `--trades-time`. It shows the same comparisons, notes, rules and verdict, or why the two don't pair, and *Download JSON* saves what `--json` writes.

**How many seeds.** 100 seeds for development and 300 for a release; tune on seeds from 1000 up (`--first-seed 1000`) and check on 0–99. [PLAN.md section 20](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824) has where these rules come from, but for the heading's, which is ours: half a degree is 0.2 in after the next 24 in.

## The plan's marks
[PLAN.md](../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824) set a mark for each change of its phases 18 to 25: blocked for a second, a motion still arrives, chaining saves 0.3 s, and so on. [`examples/scripts/plan_marks.py`](../examples/scripts/plan_marks.py) runs them again and says what each comes to now, met or not:

```sh
python examples/scripts/plan_marks.py                  # all of them on 40 seeds: 4 minutes on 4 cores
python examples/scripts/plan_marks.py 18.2 24          # one, or a phase's
python examples/scripts/plan_marks.py --list           # what checks each mark, the tests' among them
python examples/scripts/plan_marks.py --out before     # keep the trials, and after a change:
python examples/scripts/plan_marks.py --against before
```

Most run on variants of [`s_curve.yaml`](../examples/scenarios/s_curve.yaml): left alone, on ideal sensors, blocked early or late, at five turning limits, in two halves. The script makes them from that one file, so a change to it reaches them all. `--scenarios FOLDER` writes them out as scenarios of their own, to open in the app or change.

A block has to find a controller on its way. Phase 18's late one starts at 3 s, two thirds of the way through pure pursuit's run. The exported motions are quicker since, and it outlasts them: they have settled, and are then pushed off their target. The late one that tells for them starts at 2.2 s, two thirds of the way through theirs, where pure pursuit would be caught side on in the last bend. And which of two controllers a block throws further hangs on where in a bend it finds them, so LTV and RAMSETE are compared blocked from six moments, not one.

## Drivetrains
The built-in Python controllers drive the `left` and `right` sides, so they work on differential drives and H-drives. To benchmark an X-drive or mecanum robot, use a PROS project controller (`kind: pros`), which drives whatever motors its code drives, or your own Python controller (`file.py:factory`).
