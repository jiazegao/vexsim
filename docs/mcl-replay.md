# Replaying the six-bar field logs

These checks use the [1239E review](research/1239e_mcl_sensor_packet.md) and the [Phase 25 results](../PLAN.md#phase-25-replay-results). The logs contain estimates, sensor readings and some odometry. They omit ground truth, motor voltages and claw position.

## A robot crossing a beam

Open [Scripted match practice](../examples/fields/scripted_match.yaml) or add a non-solid obstacle to a field.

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
vexsim mcl-stats card/mcl_log1.1239e --truth telemetry.csv --mcl-start-s 2.1 --json comparison.json
```

Supply the telemetry time at which this run's MCL clock was zero. The example value applies to the driver replays checked here. For other runs, obtain that offset from the run or align the pose traces. A log that starts writing late can have a nonzero first timestamp. The comparison requires one FBLib-style simulated log with sensor rays expressed at its reported pose and strictly increasing telemetry that covers the updates. A real log has no truth channel.

For each used reading, keep the logged sensor ray after the parked-reading filter. Transform the same ray from its reported pose to the interpolated true pose at the update time, including rotation of the sensor mount. Both casts keep the log's pin and base masks. This measures the effect of pose error and retains sensor latency. The ordinary sensor count includes every update with status information. The off-map fraction uses only counted rays with absolute error greater than 3 inches.

## Repeat the experiments

Run from the project root with vexsim installed and the local C++ toolchain available. Keep the 38 original `mcl_log<N>.1239e` files in a private folder. Check dates and content because card numbers repeat. The historical settings come from the last revision before the old examples were retired. Use a scratch folder for these two inputs. The following PowerShell example uses the project's Python environment.

```powershell
$logs = 'D:\path\to\field-logs'
$work = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ("sixbar-" + [guid]::NewGuid()))
$robot = Join-Path $work 'robots.yaml'
$field = Join-Path $work 'fields.yaml'
git show 4b56ce3201e29ed48e5b09eb859badb8fa2b382b:examples/robots/1239e_six_bar_as_logged.yaml | Set-Content -Encoding utf8 $robot
git show 4b56ce3201e29ed48e5b09eb859badb8fa2b382b:examples/fields/1239e_six_bar_as_logged.yaml | Set-Content -Encoding utf8 $field
$exe = python -c "from pathlib import Path; from vexsim.bridge.build import build_project; print(build_project(Path('examples/pros_projects/1239e_six_bar_fblib')).executable)"
python examples/scripts/mcl_field_logs.py $logs "$work/real.csv"
python examples/scripts/paired_mcl.py $logs $robot $field $exe "$work/paired.csv" --pairs 256 --workers 4
python examples/scripts/mcl_motion.py $logs $robot $field $exe $work --grip-grid
```

- `real.csv` scores each whole log with its own stack face. `height_off_pct` recasts the same used rays with the center base visible to the front, back and side beams, and unscored alliance bases to the back and sides. The team code and its normal map stay unchanged.
- `paired.csv` contains one row per pair. Each group distributes its seeds across routes. Each seed drives the same path twice with stochastic distance occlusion disabled and enabled. The driver follows the logged estimate using simulator truth. The localization error does not steer the robot. The program has no recorded sequence of lift, claw, pin pickup or scoring commands to replay. `follow_in` measures tracking of the source path. `pose_in` measures the program's pose error during driver control.
- `backing.csv` uses the most negative five-update mean speed, starting roughly 0.9 s before it. The median wall gap uses the first five back-left readings between 1,600 and 2,400 mm within 3° of facing the left wall. The comparison assumes a clear ray and x = −70.2 in for that wall. It integrates the tracking wheel along the midpoint IMU heading. The replay measures the x component of lateral motion through the last selected return. Both quantities depend on the time window and the wall inference also depends on field width.
- `opening.csv` compares a drive-over base with solid alliance base 2 at (47, 23.5) in the historical field. The robot starts at (62.2, 6.3, 0°) with left and right drive commands of −15 and −127 for one second. `grid.csv` repeats the turns and opening over nine roller friction coefficients. These are deterministic sensitivity checks with the same path driver. A coefficient that matches one turn can make the opening worse.
