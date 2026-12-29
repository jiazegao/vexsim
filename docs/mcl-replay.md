# Replaying the six-bar field logs

These checks use the [1239E review](research/1239e_mcl_sensor_packet.md) and the [Phase 25 results](../PLAN.md#phase-25-replay-results). The logs contain estimates, sensor readings and some odometry. They omit ground truth, motor voltages and claw position.

They ask three questions, each with a script of its own: whether the simulated sensors read as the real ones did ([below](#the-sensors-by-the-logs-own-rules)), whether a filter does as well on them ([below](#paired-replays)), and whether the simulated robot slides as the real one ([below](#how-far-the-robot-slides)).

## A robot crossing a beam

Open [Scripted match practice](../examples/fields/scripted_match.yaml) or add a non-solid obstacle to a field. In the app, *Its path during a run*, in the obstacle's form, has a row for each point.

```yaml
- type: obstacle
  name: Crossing robot
  shape: rect
  pos_in: [36, -36]
  size_in: [15, 15]
  solid: false
  trajectory: [[3, 36, -36], [5, 36, 36]]
```

Each row gives **simulation seconds, x inches, y inches**. The clock includes initialization. The target starts at `pos_in` at zero, travels linearly between points with fixed heading, then stays at the last point. Repeat a position to wait there. Times must be positive and strictly increasing. The path keeps running while the target is hidden. The viewer uses the frame clock for both live runs and saved playback.

A crossing changes what the sensors see. Use `pushes` to model independent shoves. The script supplies no collision forces or second drivetrain.

## A claw crossing the back sensor

On a copy of the CAD robot, add the following under the back distance sensor on port 21. The angles here are **example inputs** for exercising the program's rejection of close returns. Measure them on the mechanism before using the model to predict a match.

```yaml
occluders:
  - when: {claw: [45, 95]}
    mm: [15, 130]
    size: [0, 2]
    confidence: 10
```

In the robot editor, enter `15, 130` in **Reads**. The distance varies linearly from 15 mm at 45° to 130 mm at 95°. Reversing the distances reverses the sweep. One moving joint controls a sweep. To require a low lift as well, use fixed distances over successive angles. The first matching range wins.

```yaml
occluders:
  - {when: {claw: [45, 60], lift: [0, 10]}, mm: 15, size: [0, 2], confidence: 10}
  - {when: {claw: [60, 80], lift: [0, 10]}, mm: 75, size: [0, 2], confidence: 10}
  - {when: {claw: [80, 95], lift: [0, 10]}, mm: 130, size: [0, 2], confidence: 10}
```

Explicit close returns from a mechanism may fall below the normal field minimum of 20 mm. The sensor's configured scale, offset and noise still apply. Neither example changes the shipped six-bar robot.

## Compare a simulated log with truth

```text
vexsim mcl-stats card/mcl_log1.1239e --truth telemetry.csv --json comparison.json
```

The command finds the telemetry time at which this run's MCL clock was zero and prints it. It aligns the pose traces: the chassis pose in the log (or, in an older format, the estimate) and the pose the code reported in the telemetry. On the six-bar's own program this is within a millisecond of when its code started the clock. `--mcl-start-s` supplies the time instead, for a robot that hardly moved, say. The off-map fraction is sensitive to it: 10 ms either way moved this program's from 23% to 18% and 29%. In the app, the *MCL logs* tool on *Analyze* does the same for a recorded run's log. A log that starts writing late can have a nonzero first timestamp. The comparison requires one FBLib-style simulated log with sensor rays expressed at its reported pose and strictly increasing telemetry that covers the updates. A real log has no truth channel.

For each used reading, keep the logged sensor ray after the parked-reading filter. Transform the same ray from its reported pose to the interpolated true pose at the update time, including rotation of the sensor mount. Both casts keep the log's pin and base masks. This measures the effect of pose error and retains sensor latency. The ordinary sensor count includes every update with status information. The off-map fraction uses only counted rays with absolute error greater than 3 inches.

## Repeat the experiments

Run from the project root with vexsim installed and the local C++ toolchain available. Keep the 38 original `mcl_log<N>.1239e` files in a private folder. Check dates and content because card numbers repeat. The robot and field files come from the last revision before the old examples were retired, and `mcl_inputs.py` corrects them as the scripts load them ([below](#what-the-replays-are-given)). Use a scratch folder for these two inputs. The following PowerShell example uses the project's Python environment.

```powershell
$logs = 'D:\path\to\field-logs'
$work = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ("sixbar-" + [guid]::NewGuid()))
$robot = Join-Path $work 'robots.yaml'
$field = Join-Path $work 'fields.yaml'
git show 4b56ce3201e29ed48e5b09eb859badb8fa2b382b:examples/robots/1239e_six_bar_as_logged.yaml | Set-Content -Encoding utf8 $robot
git show 4b56ce3201e29ed48e5b09eb859badb8fa2b382b:examples/fields/1239e_six_bar_as_logged.yaml | Set-Content -Encoding utf8 $field
$exe = python examples/scripts/mcl_inputs.py "$work/program"
python examples/scripts/mcl_field_logs.py $logs "$work/real.csv"
python examples/scripts/mcl_sensors.py $logs $robot $field $work
python examples/scripts/paired_mcl.py $logs $robot $field $exe "$work/paired.csv" --pairs 256 --workers 4
python examples/scripts/mcl_motion.py $logs $robot $field $work --grid --fit
python examples/scripts/brain_factor.py $logs/mcl_log1001.1239e $logs/mcl_log1018.1239e
```

`real.csv` scores each whole log with its own stack face. `height_off_pct` recasts the same used rays with the center base visible to the front, back and side beams, and unscored alliance bases to the back and sides. The team code and its normal map stay unchanged.

### What the replays are given

The historical files and today's program differ from the robot, field and code the logs come from. `examples/scripts/mcl_inputs.py` has each correction, with its reason beside it. The numbers were measured on the 19 logs of 11/29 that are in neither group of the paired replays, then checked on those groups. They describe this robot and its practice field. No default of vexsim's follows from them.

| What | Historical | As logged | Evidence |
|---|---|---|---|
| Pins and cups, scored bases, the center | read at any range | within 30 in | on-axis readings of them fall by half there, and past 42 in none has a confidence the code uses |
| Neutral bases | read at any range | within 18 in | from 18 in on, at most one beam in 25 that meets one gives a reading the code uses |
| Alliance bases with nothing on them | read by the low sensors | unread | 0–9% of the beams that meet them give a reading the code uses |
| Side sensors' beams (2.08 in up) and pins | read them | pass under | they read a pin within 30 in 4–22% of the time, the other sensors 43–54% |
| Match loaders, on 11/29 only | read | unread | of the readings straight at one that fit it or the wall behind, three in four are the wall's (three in five on the logs it was checked on); on 11/30 most are the loader's |
| Readings of nothing on any map (`occlusion`), front, back, left, right, back left, back right | 0.12, 0.06, 0.40, 0.05, 0.12, 0.15 | 0, 0.10, 0.27, 0.13, 0, 0 | each sensor's short readings, once the field is right |
| Sensors' scale and offset | a fit each | 1.0235 and none | opposite sensors read 143.7 in across a 140.4 in map. A field that much wider would do as well |
| Body and wheels | six wheels, 9 kg, a rectangle | the CAD robot's: 6.2 kg, a V at the back, and six 2.75 in wheels, the middle ones level with the others (assumed) | [below](#how-far-the-robot-slides) |
| Rollers' sideways friction | 0.5 | 0.45 | [below](#how-far-the-robot-slides) |

The 6.2 kg were worked out from the CAD's parts. By the team's later figure the robot's mass is 7.82 kg, but fitting the rollers' friction again at that needs the logs, so the replays keep 6.2 kg, and the wheels as sold (2.72 in by a later calibration).

The program is a copy of the six-bar's with four changes, which `mcl_inputs.py` makes and builds. The original has none of them.

- Its distance sensors are where the code that wrote the logs had them, as the historical robot's are. The team has corrected four of the six in its program since.
- It has no near cuts. They came after the last log.
- Pins, cups and bases leave its map and the field, or join them, when the log's masks say.
- A sensor that the log's code had disabled is disabled.

Each replay also has the filter of the log's own generation (particles, lag compensation, long-reading floor and sync, as FBLib's `FBLIB_MCL_*` settings). Where the log's front or back sensor read 200 mm or less with nothing on the map within 12 in, the lift or the claw was in front of it, and the simulated sensor reads the same.

### The sensors by the logs' own rules

`mcl_sensors.py` leaves the filter out. It casts the model's sensors along each log's own path and puts both the log's readings and the model's to the rules of the code that wrote the log, on that code's map: range, confidence, exclusion lines and the wall's angle.

- `sensors.csv` has a row per window: the sensors used an update and the share more than 3 in off the map, for the log, for the historical inputs and for the corrected ones. `agree_pct` is how often the rules, worked out again from the log's numbers, give the log's own flag. It is 100% on 11/29's logs and 98–100% on the later ones, where the exclusion lines were still changing.
- `seen.csv` has how often a beam that meets an element reads it, by distance, over the logs of 11/29 in neither group. The ranges above come from it.

A model that differs here differs in its sensors or field. One that agrees here and differs in a replay differs in its filter or pose.

### Paired replays

`paired.csv` contains one row per pair. Each group distributes its seeds across routes. Each seed drives the same path twice with stochastic distance occlusion disabled and enabled. The driver follows the logged estimate using simulator truth. The localization error does not steer the robot. The program has no recorded sequence of lift or claw commands to replay. `follow_in` measures tracking of the source path. `pose_in` measures the program's pose error during driver control.

The real estimates are worse than the simulated ones at times no log flags. In the opening the robot slides 4 to 5 in that its wheel can't see, and for a second or two a third of the readings it uses are longer than its map says. The simulated robot follows that estimate and knows where it is, so expect it to be under the logs there.

### How far the robot slides

Nothing on the robot measures a sideways slide, so `mcl_motion.py` infers it. It takes the logged wheel and IMU as the robot's motion, lets a correction build up sideways, faster the faster the robot drives and turns, and finds the corrections that fit the readings of the walls, those after a swing as well as those before it. The log's estimate only says where to start.

The simulated robot then makes the same swings. Its drive closes the loop on the logged wheel travel and heading, both of which are measured. So its slide depends on its wheels and their friction, and not on a guess about where the robot went. (The first version of this script followed the logged estimate, slide and all.)

- `opening.csv` has the routines' opening: left and right drive commands of −15 and −127 for a second. `deg`, `back_in`, `x_in` and `y_in` are the turn, the wheel's travel, and the slide in the field's frame at 250, 500, 750 and 1,000 ms, on a clock that has every robot turned 20° at 300 ms. The logs' rows are the medians of each generation, read three ways: with the field as mapped, 143.7 in wide, or with the sensors reading 3% long and the wheel rolling 3% short. The simulated rows compare robots and bases. `solid_bases()` gives the bases the game's shape.
- `swings.csv` has every other hard swing in the 38 logs. `fast` ones back up at over 45 in/s and turn 35° or more. `tight` ones have 2.2 m/s² or more toward the inside of the turn. `left_in` is the slide to the left of the heading halfway. The columns give it by the walls under the same three readings and with the IMU 1° off, and for the simulated robot at several frictions, with less weight on its middle wheels, and without them. `outward` is the way a robot with hardly any grip slides: 1 for left, −1 for right. `wheel_error_in` and `heading_error_deg` say how closely the simulated drive followed.
- `grid.csv` (`--grid`) repeats the opening over the middle wheels' height (which sets how much of the weight they carry), the robot's mass, the rollers' friction and the drive's voltage.
- `fit.csv` (`--fit`) scores the opening and the swings together over the first three. `opening_misfit` is the mean square of the opening's twelve numbers' errors, each over what a good fit may be off by (`OFF_BY`), counted as four, as they hang together. `swings_misfit` is the squared errors of the two kinds' mean slides, over how well the logs' are known. `misfit` is their sum, by whichever of the three readings of the logs suits the robot best (`logs_read`).

### How much slower the Brain is

`brain_factor.py` prints how much longer the robot's updates took than the like of them take on this PC. The logs' loop waits for what's left of 25 or 35 ms, so the time between updates says little of what they take. `compute_ms` says it: 3.8 ms on average in log 1001 (2.0 sensors used an update) and 5.4 in 1018 (2.5), other tasks' turns included. [What that says of a Brain's speed](cpp.md#from-the-pc-to-a-brain).

### What they showed

**2026-12-24.** The sensors first, by the logs' own rules, with no filter or pose error (means of the windows; "others" is the first minute of each log in neither group but 99):

| Windows | Sensors used per update: logs, historical, as logged | Off the map |
|---|---|---|
| Mixed (32) | 3.39, 4.37, 3.30 | 27.6%, 35.3%, 21.6% |
| Left (7) | 2.59, 2.67, 2.47 | 29.5%, 26.8%, 22.3% |
| Others (22, the ranges' source among them) | 3.21, 4.08, 3.12 | 36.0%, 38.1%, 30.4% |

Then 256 pairs a group, with the occlusion episodes on (run again on 2026-12-25 with six wheels, which hardly change them):

| Group | Sensors used per update: logs, before, now | Off the map from the estimate | From the truth: before, now |
|---|---|---|---|
| Mixed | 3.39, 4.20, 3.22 | 27.6%, 37.6%, 21.0% | 45.0%, 29.0% |
| Left | 2.60, 2.60, 2.53 | 29.5%, 26.7%, 21.4% | 34.9%, 29.4% |

- The model used more sensors on the mixed routes because its field showed them more. A sensor that looks past the middle of the field met a pin or a goal at 40 to 90 in, where the real one reads nothing. The exclusion lines hide most of that on the left routes, so those had agreed by luck.
- Logs 110 and 119 have most of the off-map share still missing on the mixed routes: 47% and 33% against the model's 21% and 18%. Both are mostly parked, with few readings counted and something unmapped in view, a carried pin in log 110. The other six have 23.5% against 21.5%.
- With the review's occlusion shares and all else as now, but for the sensors' gain and the CAD's drive, the totals come closer: 3.33 and 27.2% on the mixed routes, 2.57 and 30.6% on the left (32 and 28 runs). That is by chance. The front, left and both back corner sensors then read short 4 to 8 points too often, which makes up for the long readings the model lacks. With the shares fitted sensor by sensor, each is within 5 points of the mixed logs, and 2 on average.
- What else is missing are readings longer than the map's. They come with the real estimate's own errors, above all after the opening's slide, and the simulated estimate doesn't make those.

**2026-12-25.** The slides again, with six wheels. The robot's file had four until then, from a CAD that lacks the middle pair, and one set of values fitted the opening and the swings: four wheels, 6.2 kg, rollers at 0.45, and a solid alliance base that the V at the back takes in. The robot has a middle pair. With it, level with the others, nothing fits as well at that weight.

| The opening, at 0.25, 0.5, 0.75 and 1 s | Turned (degrees) | Backed by the wheel (in) | Slid along x (in) |
|---|---|---|---|
| Logs of 11/29 (25) | 14, 50, 91, 123 | 3.6, 10.8, 16.6, 17.0 | 0, −0.8, −3.1, −4.7 |
| Logs of 11/30 (8) | 14, 51, 93, 118 | 3.6, 10.6, 16.7, 16.8 | 0, −0.6, −3.1, −4.2 |
| Logs of 12/3 (2) | 14, 51, 97, 121 | 3.5, 10.4, 17.1, 17.2 | 0, −0.9, −3.8, −4.7 |
| As logged: six wheels, rollers at 0.45, the game's base | 12, 59, 94, 94 | 2.3, 10.5, 15.6, 15.6 | 0, −0.6, −3.8, −3.8 |
| ...driving over the base | 12, 59, 114, 175 | 2.3, 10.5, 18.9, 26.5 | 0, −0.6, −4.6, −7.3 |
| ...rollers at 0.15 | 11, 71, 113, 126 | 1.4, 8.8, 13.2, 12.8 | 0, −2.0, −9.6, −11.3 |
| ...rollers at 0.6 | 13, 53, 93, 94 | 3.1, 11.6, 16.5, 16.5 | 0, −0.3, −1.9, −1.9 |
| ...9 kg, rollers at 0.4 | 14, 51, 95, 101 | 3.1, 10.6, 16.5, 16.3 | 0, −0.4, −3.0, −3.3 |
| ...the middle wheels 0.01 in higher | 13, 57, 100, 101 | 2.7, 11.0, 16.3, 16.3 | 0, −0.8, −3.8, −3.8 |
| ...four wheels | 13, 52, 107, 118 | 3.4, 12.0, 17.3, 17.2 | 0.1, −0.7, −4.7, −5.5 |
| Historical, over the base | 14, 48, 87, 128 | 3.9, 11.6, 20.2, 28.5 | 0, −0.1, −1.2, −3.6 |
| Historical, solid 5 in base | 14, 48, 91, 92 | 3.9, 11.6, 15.4, 15.4 | 0, −0.1, −1.0, −1.0 |

| Mean slide outward (in) | 10 fast swings | 18 tight ones |
|---|---|---|
| Logs, field as mapped, wide, sensors long | 3.7, 3.0, 3.0 (± 0.9) | 1.6, 1.7, 1.6 (± 0.8) |
| Historical | 0.9 | 0.6 |
| As logged | 1.6 | 0.6 |
| Rollers at 0.6, 0.3, 0.2, 0.1 | 1.1, 2.3, 2.9, 5.1 | 0.2, 1.6, 3.1, 6.7 |
| The middle wheels 0.01 in higher | 2.4 | 1.3 |
| Four wheels | 3.4 | 2.3 |

How well both fit together, the friction fitted for each robot (`misfit` in `fit.csv`: 0 would be the logs themselves):

| The middle wheels carry | Weight | Rollers | Misfit |
|---|---|---|---|
| a third (level with the others) | 6.2 kg | 0.45 | 11.1 |
| | 7, 8, 9 kg | 0.45, 0.40, 0.40 | 9.7, 7.4, 5.6 |
| 22% (0.01 in higher) | 6.2 kg | 0.45 | 5.2 |
| | 7, 8, 9 kg | 0.45, 0.40, 0.35 | 4.5, 3.6, 3.4 |
| 11% (0.02 in higher) | 6.2 kg | 0.45 | 4.8 |
| nothing (four wheels) | 6.2 kg | 0.40 | 6.0 |

- **The solid base still holds.** The robot backs about 16 in and stops, as in the logs. Over the base it goes on to 26. But the simulated one meets the goal at 94° and stays there, where the real one turns on to 118–123°.
- **No one friction fits both now.** At 6.2 kg the opening alone gives 0.45 to 0.6, and the swings alone 0.25 to 0.35. 0.45 is still the best for both, so the replays keep it, but the simulated swings are then half as wide as the logs' or less.
- **The weight is open again.** With four wheels 6.2 kg fitted best. With six, the heavier the better, up to the 9 kg tried.
- **What would fit as well as four wheels did, or better,** is a robot whose middle wheels carry less than their third, or one of about 9 kg. The logs can't tell which. The rollers come to 0.35 to 0.55 over all of those (every friction within 2 of a robot's best misfit), less the heavier it is. By the model's stiffness, an estimate, a hundredth of an inch takes a third of the load off the middle wheels, so a frame that bows, or middle wheels worn a little smaller, could be all of it. A scale under each wheel would tell.
- **A low grip is ruled out,** whatever the wheels carry: at 0.2, vexsim's default, the opening slides 9.5 in by 1 s, twice as far as the logs'.
- Nothing else tried closes the gap as well, the friction fitted again each time: the balance point from 1.5 in further back to 0.75 ahead, the yaw inertia 25% less to 50% more, the middle wheels 1.5 in ahead or behind, the wheels' forward grip and rolling resistance, how fast the rollers slide before they grip less, the height it balances at, the goal's place by an inch, or 85% of the voltage. The best of them, half as much inertia again, comes to 7.4.
- Why the middle pair matters: a turning robot's front and back wheels slide opposite ways, so their friction cancels until the whole robot slides as fast as they do. Four wheels slide some 5 in through log 128's swing at any friction from 0.2 to 0.6. The middle wheels resist from the start, by the weight they carry: with them level it's 4.5 in at 0.2 and 2 in at 0.6.
- Log 128's slide is 8.2 in along x with a wider field or longer-reading sensors, not 10. The model's is 3.2 (4.0 with the middle wheels 0.01 in higher, 5.2 with four wheels). In the logs one swing differs from the next by 2 to 3 in, and log 128 was chosen for the size of its slide, but 5 in short is more than that explains.
- At half a second the simulated opening has turned 59° where the logs' has 50–51°. At 85% of the voltage it's 53°. But the logs' fastest stretches, 66–71 in/s, need the full voltage. Motor voltages in a log would tell.

An IMU 1° out moves a swing's slide by about an inch. So does the field's width. The opening's comes to 7 in, not 4 to 5, if the left sensor is left out: it looks at the wall 35° off square there, where the side sensors often read short. A robot test for this is a scale that pulls the robot sideways over the tiles: 0.45 is 27 N (6 lbf) at 6.2 kg. Weigh the robot as well.
