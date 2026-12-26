# Calibration of 1239E six-bar (CAD)

Session `2026-11-07`, fitted by `vexsim calibrate` on 2026-11-07.

The held-out run (vexsim_0016_arc.csv), which the fit didn't use, matches within the sensors' noise: motor velocity 2.407 rpm (noise 2.575), motor current 0.0006953 A (noise 0.1), tracking wheels 1.697 deg/s (noise 1.548), heading rate 0.4381 deg/s (noise 0.5085).

## What --apply writes

| Where | Value |
|---|---:|
| `overrides["motor.voltage_cap"]` | 1 |
| `sensors[0].scale_error` | -0.018207 |
| `drivetrain.wheels[0].diameter_in` | 2.6984 |
| `drivetrain.wheels[1].diameter_in` | 2.6984 |
| `drivetrain.wheels[2].diameter_in` | 2.6984 |
| `drivetrain.wheels[3].diameter_in` | 2.6981 |
| `drivetrain.wheels[4].diameter_in` | 2.6981 |
| `drivetrain.wheels[5].diameter_in` | 2.6981 |
| `sensors[1].tracking_wheel.diameter_in` | 2.7404 |
| `overrides["wheel.omni.longitudinal_mu"]` | 0.7509 |
| `overrides["wheel.omni.lateral_mu"]` | 0.2499 |
| `overrides["wheel.omni.rolling_resistance"]` | 0.1299 |
| `overrides["wheel.omni.lateral_velocity_m_s"]` | 0.03018 |
| `body.cg_in[0]` | 0.21 |
| `body.cg_in[1]` | 0.08 |
| `body.inertia_kgm2` | 0.1428 |
| `sensors[1].tracking_wheel.pos_in` | [0.14, -0.112] |
| `sensors[2].latency_ms` | 11 |
| `sensors[3].latency_ms` | 10 |
| `sensors[4].latency_ms` | 11 |
| `sensors[5].latency_ms` | 11 |
| `sensors[6].latency_ms` | 10 |
| `sensors[7].latency_ms` | 11 |
| `overrides["sensor.distance.long_noise_fraction"]` | 0.0032 |
| `overrides["sensor.distance.max_range_mm"]` | 2300 |
| `overrides["sensor.distance.glancing_miss"]` | 0.84 |
| `overrides["sensor.distance.confidence_per_m"]` | 8.012 |
| `overrides["sensor.distance.confidence_per_deg"]` | 0.249 |

Write them into the robot config with `vexsim calibrate ROBOT.yaml SESSION --apply` (its comments stay).

## The drive model, for the robot's routes

kS 1.261 V, kV 0.1407 V per in/s, kA 0.0182 V per in/s^2, kT 0.747 V (fits 1561 samples, R² 0.998); top speed 63.6 in/s. Held-out one-step velocity RMSE 0.263 in/s. Standard errors kS 0.121, kV 0.0029, kA 0.000284, kT 0.0488. The arc test turned it at 123 in/s², sliding: no limit for a route to plan with. Add to the robot's routes:

    drive: {kS: 1.261, kV: 0.1407, kA: 0.0182, kT: 0.747}

Or, for a project on FBLib, in its `ChassisConfig` after any `stallTimeoutMs`, in place of its own:

    .maxLateralAccel = 16.1f, .driveModel = {.kS = 1.261f, .kV = 0.1407f, .kA = 0.0182f, .kT = 0.747f, .maxVelocity = 50.9f, .maxAccel = 196.9f},

## 1. Free spin: the motors

From `vexsim_0002_free_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `motor.voltage_cap` | 0 | 1 | ±0 | yes |  |
| `motor.natural_free_rpm` | 121 | 121 | ±0.07241 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.free_current_a` | 0.15 | 0.1495 | ±0.003228 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.coulomb_fraction` | 0.3 | 0.3026 | ±0.01629 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.velocity_kp` | 2 | 1.977 | ±0.05151 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.motor.velocity_noise` | 0.005 | 0.00506 | ±0.000126 | yes | not written: the same as the config's, as near as the logs tell |

Simulated against logged (RMS), before → after: motor velocity 31.73 → 3.046 rpm, motor current 0.0645 → 0.005067 A, tracking wheels 0.9395 → 0.9395 deg/s, heading rate 0.4544 → 0.4544 deg/s.

- at 12 V the motors ran at 100% of their rated speed, only 1.08 times their 9 V speed: voltage commands are held to rated speed (motor.voltage_cap 1)
- the drive's 5.5W motors are left out: the free spin fits its 11W motors, and the 5.5W motors keep vexsim's numbers (motor_5_5w)
- velocity_ki isn't fitted: a free spin can't tell it (it acts only under a changing load)

![1. vexsim_0002_free_spin.csv: logged against simulated](report_free_spin.png)

## 2. IMU: scale error, noise and drift

From `vexsim_0003_imu_still.csv`, `vexsim_0004_imu_turns_left.csv`, `vexsim_0005_imu_turns_right.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.6.scale_error` | -0.01571 | -0.01821 | ±0.0001964 | yes | cw -1.824%, ccw -1.818% |
| `sensor.imu.heading_noise_deg` | 0.01 | 0.00995 | ±0.0001127 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.imu.rate_noise_deg_s` | 0.05 | 0.044 | ±0.02266 | no | not written: the logs don't pin it down (+/-0.0227) |
| `sensor.imu.bias_walk_deg_s` | 0.0005 | 0 | ? | no | not written: the logs can't tell it |

- IMU 6 drifted -0.11 deg in 60 s standing still

## 3. Push: wheel diameters

From `vexsim_0006_push_forward.csv`, `vexsim_0007_push_back.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `wheels.left.diameter_in` | 2.75 | 2.698 | ±0.005622 | yes |  |
| `wheels.right.diameter_in` | 2.75 | 2.698 | ±0.005621 | yes |  |
| `sensors.9.tracking_wheel.diameter_in` | 2.75 | 2.74 | ±0.005709 | yes |  |

## 4. Drive: friction, balance and inertia

From `vexsim_0008_straight.csv`, `vexsim_0009_straight.csv`, `vexsim_0010_straight.csv`, `vexsim_0011_spin.csv`, `vexsim_0012_spin.csv`, `vexsim_0013_spin.csv`, `vexsim_0014_arc.csv`, `vexsim_0015_arc.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `wheel.omni.longitudinal_mu` | 0.9 | 0.7509 | ±0.00765 | yes |  |
| `wheel.omni.lateral_mu` | 0.2 | 0.2499 | ±0.002544 | yes |  |
| `wheel.omni.rolling_resistance` | 0.1 | 0.1299 | ±0.001435 | yes |  |
| `wheel.omni.lateral_velocity_m_s` | 0.02 | 0.03018 | ±0.001283 | yes |  |
| `body.cg_in[0]` | -0.19 | 0.2091 | ±0.01237 | yes |  |
| `body.cg_in[1]` | -0.07 | 0.08184 | ±0.02222 | yes |  |
| `body.inertia_kgm2` | 0.1242 | 0.1428 | ±0.001549 | yes |  |
| `battery.internal_resistance_ohm` | 0.1 | 0.0997 | ±0.004985 | yes | not written: the same as the config's, as near as the logs tell; voltage vs current |
| `body.cg_in[2]` | 5.55 | 5.705 | ±1.108 | no | not written: the logs don't pin it down (+/-1.11); the logs only check it: tip the robot to measure it |

Simulated against logged (RMS), before → after: motor velocity 24.35 → 2.506 rpm, motor current 0.07358 → 0.000784 A, tracking wheels 117 → 1.519 deg/s, heading rate 16.52 → 0.4835 deg/s.

- held out vexsim_0016_arc.csv: motor velocity 2.41 (noise 2.6), motor current 0.000695 (noise 0.1), tracking wheels 1.7 (noise 1.5), heading rate 0.438 (noise 0.51)

![4. vexsim_0016_arc.csv (held out): logged against simulated](report_held_out.png)

## 5. Slow spin: where the tracking wheels are

From `vexsim_0017_slow_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.9.tracking_wheel.pos_in` | 0 | -0.112 | ±0.0005175 | yes | y, across its wheel, by the slow spin |

## 6. Distance sweeps: the distance sensors

From `vexsim_0018_sweep_1.csv`, `vexsim_0019_sweep_2.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.2.scale` | 0 | -0.000389 | ±0.001677 | yes | not written: the same as the config's, as near as the logs tell; 486 new readings |
| `sensors.2.latency_ms` | ? | 11 | ±2.978 | yes | 486 new readings |
| `sensors.21.scale` | 0 | -0.000242 | ±0.001524 | yes | not written: the same as the config's, as near as the logs tell; 567 new readings |
| `sensors.21.latency_ms` | ? | 10 | ±2.953 | yes | 567 new readings |
| `sensors.3.scale` | 0 | -0.000302 | ±0.001584 | yes | not written: the same as the config's, as near as the logs tell; 567 new readings |
| `sensors.3.latency_ms` | ? | 11 | ±2.963 | yes | 567 new readings |
| `sensors.5.scale` | 0 | 0.000316 | ±0.001624 | yes | not written: the same as the config's, as near as the logs tell; 506 new readings |
| `sensors.5.latency_ms` | ? | 11 | ±2.958 | yes | 506 new readings |
| `sensors.4.scale` | 0 | 0.000374 | ±0.001584 | yes | not written: the same as the config's, as near as the logs tell; 577 new readings |
| `sensors.4.latency_ms` | ? | 10 | ±2.967 | yes | 577 new readings |
| `sensors.11.scale` | 0 | 0.000377 | ±0.001604 | yes | not written: the same as the config's, as near as the logs tell; 511 new readings |
| `sensors.11.latency_ms` | ? | 11 | ±2.944 | yes | 511 new readings |
| `sensor.distance.long_noise_fraction` | 0.025 | 0.0032 | ±7.695e-05 | yes | 2467 readings |
| `sensor.distance.max_range_mm` | 2000 | 2300 | ±25 | yes |  |
| `sensor.distance.glancing_miss` | 0 | 0.84 | ±0.04123 | yes | of about 77 beams |
| `sensor.distance.glancing_deg` | 45 | 45 | ±1.25 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.distance.glancing_mm` | 1500 | 1500 | ±50 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.distance.confidence_per_m` | 0 | 8.012 | ±0.01236 | yes |  |
| `sensor.distance.confidence_per_deg` | 0 | 0.249 | ±0.0004595 | yes |  |

- sweep 1: the robot's center moved up to 0.4 in as it turned (known to about 0.1 in)
- sweep 2: the robot's center moved up to 0.4 in as it turned (known to about 0.2 in)
- port 2: 355 readings near square, 0.2% off what it should
- port 21: 432 readings near square, 0.2% off what it should
- port 3: 434 readings near square, 0.2% off what it should
- port 5: 374 readings near square, 0.2% off what it should
- port 4: 308 readings near square, 0.2% off what it should
- port 11: 304 readings near square, 0.2% off what it should
- too few readings under 200 mm to tell short_noise_mm: it stays as it is
- beams near square came back out to 2300 mm, and past it they didn't

![6. distance readings against what each should have read](report_distance.png)
