# Calibration of 1239E six-bar (CAD)

Session `2026-11-07`, fitted by `vexsim calibrate` on 2026-11-07.

The held-out run (vexsim_0016_arc.csv), which the fit didn't use, matches within the sensors' noise: motor velocity 2.407 rpm (noise 2.575), motor current 0.0004416 A (noise 0.1), tracking wheels 1.703 deg/s (noise 1.444), heading rate 0.4373 deg/s (noise 0.5085).

## Warnings

- the distance sensor on port 4 reads 9% off what it should: check its pos_in and heading_deg in the config, and the spot it swept from

## What --apply writes

| Where | Value |
|---|---:|
| `overrides["motor.voltage_cap"]` | 1 |
| `sensors[0].scale_error` | -0.01821 |
| `drivetrain.wheels[0].diameter_in` | 2.699 |
| `drivetrain.wheels[1].diameter_in` | 2.699 |
| `drivetrain.wheels[2].diameter_in` | 2.6987 |
| `drivetrain.wheels[3].diameter_in` | 2.6987 |
| `sensors[1].tracking_wheel.diameter_in` | 2.7404 |
| `overrides["wheel.omni.longitudinal_mu"]` | 0.7504 |
| `overrides["wheel.omni.lateral_mu"]` | 0.25 |
| `overrides["wheel.omni.rolling_resistance"]` | 0.1299 |
| `sensors[1].tracking_wheel.pos_in` | [0.14, -0.108] |
| `overrides["sensor.distance.long_noise_fraction"]` | 0.0034 |
| `overrides["sensor.distance.max_range_mm"]` | 2300 |
| `overrides["sensor.distance.glancing_miss"]` | 0.68 |
| `overrides["sensor.distance.glancing_mm"]` | 1300 |
| `overrides["sensor.distance.confidence_per_m"]` | 8.123 |
| `overrides["sensor.distance.confidence_per_deg"]` | 0.242 |

Write them into the robot config with `vexsim calibrate ROBOT.yaml SESSION --apply` (its comments stay).

## The drive model, for the robot's routes

kS 1.629 V, kV 0.1324 V per in/s, kA 0.0155 V per in/s^2, kT 0.951 V (fits 1548 samples, R² 0.998); top speed 63.6 in/s. Add to the robot's routes:

    drive: {kS: 1.629, kV: 0.1324, kA: 0.0155, kT: 0.951}

## 1. Free spin: the motors

From `vexsim_0002_free_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `motor.voltage_cap` | 0 | 1 | ±0 | yes |  |
| `motor.natural_free_rpm` | 121 | 121 | ±0.01894 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.free_current_a` | 0.15 | 0.15 | ±0.001152 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.coulomb_fraction` | 0.3 | 0.3024 | ±0.005091 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.velocity_kp` | 2 | 1.979 | ±0.009982 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.motor.velocity_noise` | 0.005 | 0.00506 | ±0.0001261 | yes | not written: the same as the config's, as near as the logs tell |

Simulated against logged (RMS), before → after: motor velocity 31.42 → 3.046 rpm, motor current 0.08495 → 0.004696 A, tracking wheels 0.9394 → 0.9394 deg/s, heading rate 0.4544 → 0.4544 deg/s.

- at 12 V the motors ran at 100% of their rated speed, only 1.08 times their 9 V speed: voltage commands are held to rated speed (motor.voltage_cap 1)
- the drive's 5.5W motors are left out: the free spin fits its 11W motors, and the 5.5W motors keep vexsim's numbers (motor_5_5w)
- velocity_ki isn't fitted: a free spin can't tell it (it acts only under a changing load)

![1. vexsim_0002_free_spin.csv: logged against simulated](report_free_spin.png)

## 2. IMU: scale error, noise and drift

From `vexsim_0003_imu_still.csv`, `vexsim_0004_imu_turns_left.csv`, `vexsim_0005_imu_turns_right.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.6.scale_error` | -0.01571 | -0.01821 | ±0.0001964 | yes | left: -1.818%, right: -1.824% |
| `sensor.imu.heading_noise_deg` | 0.01 | 0.00995 | ±0.0001127 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.imu.rate_noise_deg_s` | 0.05 | 0.044 | ±0.02266 | no | not written: the logs don't pin it down (+/-0.0227) |
| `sensor.imu.bias_walk_deg_s` | 0.0005 | 0 | ? | no | not written: the logs can't tell it |

- IMU 6 drifted -0.11 deg in 60 s standing still

## 3. Push: wheel diameters

From `vexsim_0006_push_forward.csv`, `vexsim_0007_push_back.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `wheels.left.diameter_in` | 2.75 | 2.699 | ±8.367e-07 | yes |  |
| `wheels.right.diameter_in` | 2.75 | 2.699 | ±8.548e-07 | yes |  |
| `sensors.9.tracking_wheel.diameter_in` | 2.75 | 2.74 | ±2.731e-05 | yes |  |

## 4. Drive: friction and rolling resistance

From `vexsim_0008_straight.csv`, `vexsim_0009_straight.csv`, `vexsim_0010_straight.csv`, `vexsim_0011_spin.csv`, `vexsim_0012_spin.csv`, `vexsim_0013_spin.csv`, `vexsim_0014_arc.csv`, `vexsim_0015_arc.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `wheel.omni.longitudinal_mu` | 0.9 | 0.7504 | ±0.0002817 | yes |  |
| `wheel.omni.lateral_mu` | 0.2 | 0.25 | ±3.424e-05 | yes |  |
| `wheel.omni.rolling_resistance` | 0.1 | 0.1299 | ±1.621e-05 | yes |  |
| `battery.internal_resistance_ohm` | 0.1 | 0.0998 | ±0.00499 | yes | not written: the same as the config's, as near as the logs tell; voltage vs current |

Simulated against logged (RMS), before → after: motor velocity 23.53 → 2.505 rpm, motor current 0.06278 → 0.0004868 A, tracking wheels 107 → 1.462 deg/s, heading rate 18.69 → 0.4818 deg/s.

- held out vexsim_0016_arc.csv: motor velocity 2.41 (noise 2.6), motor current 0.000442 (noise 0.1), tracking wheels 1.7 (noise 1.4), heading rate 0.437 (noise 0.51)

![4. vexsim_0016_arc.csv (held out): logged against simulated](report_held_out.png)

## 5. Slow spin: where the tracking wheels are

From `vexsim_0017_slow_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.9.tracking_wheel.pos_in` | 0 | -0.108 | ±0.01796 | yes | y: how far it is from the turn's center, across its wheel |

## 6. Distance sweeps: the distance sensors

From `vexsim_0018_sweep_1.csv`, `vexsim_0019_sweep_2.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensor.distance.long_noise_fraction` | 0.025 | 0.0034 | ±0.0001184 | yes | 1162 readings |
| `sensor.distance.max_range_mm` | 2000 | 2300 | ±25 | yes |  |
| `sensor.distance.glancing_miss` | 0 | 0.68 | ±0.02867 | yes | of 264 readings |
| `sensor.distance.glancing_deg` | 45 | 42.5 | ±1.25 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.distance.glancing_mm` | 1500 | 1300 | ±50 | yes |  |
| `sensor.distance.confidence_per_m` | 0 | 8.123 | ±0.04931 | yes |  |
| `sensor.distance.confidence_per_deg` | 0 | 0.242 | ±0.00163 | yes |  |

- port 2: 173 readings near square, 5.3% off what it should
- port 21: 199 readings near square, 1.2% off what it should
- port 3: 213 readings near square, 4.2% off what it should
- port 5: 182 readings near square, 3.2% off what it should
- port 4: 141 readings near square, 9.1% off what it should
- port 11: 141 readings near square, 7.1% off what it should
- too few readings under 200 mm to tell short_noise_mm: it stays as it is
- beams near square came back to 2303 mm and none past 2304 mm
- **Warning:** the distance sensor on port 4 reads 9% off what it should: check its pos_in and heading_deg in the config, and the spot it swept from

![6. distance readings against what each should have read](report_distance.png)
