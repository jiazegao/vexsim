# Sensor presets and calibration

Use `noise: uncalibrated` or `noise: calibrated` in a scenario, select a preset in the app, or give `vexsim run` the option `--noise uncalibrated`. A run-wide selection overrides each sensor's `noise`. Without it, individual sensors can use different presets. Run assumptions and benchmark reports record the selection. A preset describes a population of simulated devices. To fit a particular robot, use a [calibration session](calibration.md).

| Preset | Intended use |
|---|---|
| `default` or `legacy` | Keep the pre-Phase 22 timing and noise estimates. Reports expand `default` to `default (legacy)`. |
| `uncalibrated` | Estimate errors before measuring each device. Includes occasional tracking wheel contact loss. |
| `calibrated` | Estimate residual errors after calibration. Keeps sample noise, timing and GPS limitations. |
| `measured` or `spec` | Compare the two distance models below. Other devices keep legacy settings. |
| `ideal` or `harsh` | Debug with noise and delay removed or stress a controller with larger errors. |
| `replay` | Internal calibration reference at 1 ms. |

Explicit per-device values take priority over the matching draws, including explicit zeros. A robot seed fixes device variation across runs. Sample noise uses separate streams. The preset values below are simulation estimates. Check them against your own logs before drawing conclusions about a real robot.

## Tracking wheels and IMU

| Parameter | Uncalibrated | Calibrated |
|---|---:|---:|
| Rolling diameter, mean error ± standard deviation | −1% ± 1% | 0 ± 0.1% |
| Mount position standard deviation, per axis | 0.08 in | 0.01 in |
| Mount yaw standard deviation | 1° | 0.1° |
| Fraction of sideways travel counted along the wheel, mean ± standard deviation per step | −0.8% ± 1% | 0 ± 0.3% |
| Random lift-off rate and duration | 0.1 per second, 150 ms | off |
| IMU scale error, mean ± standard deviation | −0.85% ± 0.5% | 0 ± 0.1% |

These optional settings belong in the robot YAML, or in the app, its Design view: *Overrides*, and each sensor's own form. For the YAML, merge the examples into the corresponding sections and use the actual sensor ports.

```yaml
overrides:
  sensor.rotation.diameter_bias: -0.01
  sensor.rotation.yaw_error_deg: 1
  sensor.rotation.scrub_bias: -0.008
  sensor.rotation.liftoff_over_elements: on
  sensor.rotation.liftoff_duration_s: 0.05
  sensor.imu.scale_error_mean: -0.008
  sensor.imu.scale_temp_per_c: -0.0001
sensors:
  - {type: imu, port: 10, scale_error_cw: -0.009, scale_error_ccw: -0.007}
  - {type: distance, port: 13, pos_in: [7, 0], heading_deg: 0, noise: measured, scale: 0.02, offset_in: 0}
```

Element lift-off ignores travel while the wheel passes over a present, non-solid, raised obstacle that rests on the floor and for `liftoff_duration_s` after leaving it. This option is independent of random lift-off. Set `sensor.rotation.liftoff_rate_hz: 0` to isolate it.

Clockwise and counterclockwise IMU gains override the common `scale_error` in their respective directions. The optional temperature coefficient adds a fractional gain per °C relative to 25 °C. It uses mean motor housing temperature as a proxy and defaults to zero. The stationary start-up calibration removes gyro bias only.

## Distance

The reported length before noise is `(1 + scale) × distance + offset_in` in inches. A 2% overread uses `scale: 0.02`. The uncalibrated preset draws independent, zero-centered scale and offset errors with standard deviations of 2.5% and 0.45 in per port. The calibrated preset retains the measured timing and noise without these draws.

- `measured` uses an independent sample phase, 36 ± 1 ms period, 4 ms publication delay, confidence tables and modeled object size. Noise has a 1.5 mm floor and grows to 0.3% of range.
- `spec` uses synchronized samples every 33 ms and a 10 ms delay. Noise is 7.5 mm below 200 mm and 2.5% of range from 200 mm.
- To reproduce the **six-bar** wheel-relative delay studied in Phase 25.3, override `sensor.rotation.period_ms: 20` and `sensor.distance.latency_ms: 19`. The 4 ms setting in the Phase 22 reference assumes an instantaneous wheel. With the six-bar's 5 ms wheel latency, average distance age minus wheel age is (18 + 19) − (10 + 5) = 22 ms. See the [timing measurements](models.md#sensors-vexsimdevices).

The session fit compares the two turn directions against their combined alignment and repeat uncertainty. It keeps a shared gain unless they're more than two of those apart. It finds each distance port's scale and delay (up to 100 ms) together with where the robot was as it turned, from every sensor's readings at once, keeping the surveyed offset fixed ([how](calibration.md#fitting)). A port needs at least 30 new returns, and the sweep has to turn both ways for its delay to be told from a mount a degree off. `--apply` writes values pinned down to 0.0005 for IMU scale, 0.003 for distance scale and 5 ms for latency. A per-port `latency_ms` supersedes the shared setting. Check the proposed changes and field survey before applying them.

## GPS

By default only Skills runs have a strip: a benchmark's trials don't, on the Skills field either. In **field YAML**, set `gps_strip: true` to enable it in other modes, or `gps_strip: false` to disable it even in Skills. Without the strip the camera never fixes, including under `ideal`. A cached position or gyro heading can still be available. The run's console says so as it starts, and so does a benchmark that would read the GPS. `vexsim odometry` runs on a bare floor: give it `--gps-strip`, or tick *GPS code strip* on the *Analyze* page, for a strip on the walls.

Under `uncalibrated` and `calibrated`, the camera needs a clear view of the strip from 13.5 in to 4 m along its line of sight. Position and heading standard deviations are multiplied by three at 13.5 in, falling linearly to one at 20 in. Motion multiplies them by `1 + 0.6 × speed + 0.15 × |turn rate|` using camera speed in m/s and angular speed in rad/s. These coefficients are estimates.

## Reproduce the checks

From the repository root in the project environment, use new output filenames.

```text
python -m examples.scripts.sensor_checks first.csv
python -m examples.scripts.sensor_checks holdout.csv --first-seed 1000 --seeds 200
python -m pytest -m "session or not session" tests/test_sensor_presets.py
```

The two batches replay the same imposed motion through the sensor suite and tracking-wheel odometry for three presets, and for the two halves of `uncalibrated`, with 40 and 200 robot seeds each. The 30 in square and a 328 in path with legs of 100, 76, 100 and 52 in use 40 in/s and a 90° CCW turn over 0.5 s after each leg. The longer path substitutes for the unavailable research waypoints. Each replay has a 2.1 s stationary start, a 1 ms world step, a 10 ms odometry update and a 0.1 s final rest.

`in_per_100` is final planar error divided by distance driven and multiplied by 100. `imu_pct` is absolute final heading error as a percentage of the 360° turned.

**Which way it drifts.** The script says how much of the drift is along one line: of all the runs' squared error, the share along the direction that has the most (50%: every direction alike, 100%: every run ends off along the same line). Seeds 1000–1199:

| | Median drift (in per 100 in), square and 328 in | Along one line |
|---|---|---|
| `uncalibrated` | 1.39, 1.59 | 60%, 62% |
| ...without its lift-offs | 1.01, 1.05 | 99.9%, 99% |
| ...with its random errors alone | 0.42, 1.51 | 60%, 59% |
| `calibrated` | 0.08, 0.08 | 99.8%, 99% |

- **What a robot gets wrong every time puts it off along one line.** Round a closed path the wheels' own errors cancel (their size, their place, a degree of yaw). The IMU's scale error doesn't: the headings of the square's legs are off by 0, 1, 2 and 3 times the same angle, so it ends off along a diagonal, 45° to the field's walls, whatever the error's size.
- **A lift-off loses up to 6 in of whichever leg it comes on.** On the square one run in four has such a loss, and those make up most of the squared error. So `uncalibrated` as a whole has no line of its own to drift along. How often a real robot's tracking wheel leaves the floor hasn't been measured: 0.1 per second is an estimate that brings the median into the 1.2–1.8 in per 100 in that real robots are said to have. The IMU's 0.9% alone gives 1.0.
- **Shorter, more frequent lift-offs don't give both that size and one line.** Hops of 10 to 40 ms add up like noise, with the square root of the distance: per 100 in, what they add on the long route is 0.6 of what they add on the square. Enough of them there spreads the square's ends all ways. With an IMU 1.2 to 1.4% off, a few short hops would give both, but those reported on the VEX Forum are 0.8 to 1.1% off.
- To see what the IMU does by itself, set `sensor.rotation.liftoff_rate_hz: 0`.

For a closed-loop check, make two copies of `examples/scenarios/s_curve.yaml` alongside the original. Change only `noise` to `uncalibrated` and `calibrated` respectively. Run `vexsim bench` on each file with `--seeds 40 --workers 4 --no-worst` and distinct output directories. Compare the same controller and localizer across matching seeds.
