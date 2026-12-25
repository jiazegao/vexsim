# Calibration of 1239E six-bar (CAD)

Session `2026-11-07`, fitted by `vexsim calibrate` on 2026-11-07.

The held-out run (vexsim_0016_arc.csv), which the fit didn't use, matches within the sensors' noise: motor velocity 2.409 rpm (noise 2.575), motor current 0.000734 A (noise 0.1), tracking wheels 1.793 deg/s (noise 1.469), heading rate 0.4537 deg/s (noise 0.5085).

## What --apply writes

| Where | Value |
|---|---:|
| `overrides["motor.voltage_cap"]` | 1 |
| `sensors[0].scale_error` | -0.018207 |
| `drivetrain.wheels[0].diameter_in` | 2.6987 |
| `drivetrain.wheels[1].diameter_in` | 2.6987 |
| `drivetrain.wheels[2].diameter_in` | 2.6991 |
| `drivetrain.wheels[3].diameter_in` | 2.6991 |
| `sensors[1].tracking_wheel.diameter_in` | 2.7404 |
| `overrides["wheel.omni.longitudinal_mu"]` | 0.7508 |
| `overrides["wheel.omni.lateral_mu"]` | 0.2502 |
| `overrides["wheel.omni.rolling_resistance"]` | 0.1299 |
| `overrides["wheel.omni.lateral_velocity_m_s"]` | 0.03166 |
| `body.cg_in[0]` | 0.21 |
| `body.cg_in[1]` | 0.08 |
| `body.inertia_kgm2` | 0.1428 |
| `sensors[1].tracking_wheel.pos_in` | [0.14, -0.112] |
| `sensors[2].latency_ms` | 10 |
| `sensors[3].latency_ms` | 10 |
| `sensors[4].latency_ms` | 9 |
| `sensors[5].latency_ms` | 11 |
| `sensors[6].latency_ms` | 11 |
| `sensors[7].latency_ms` | 8 |
| `overrides["sensor.distance.long_noise_fraction"]` | 0.003 |
| `overrides["sensor.distance.max_range_mm"]` | 2300 |
| `overrides["sensor.distance.glancing_miss"]` | 0.88 |
| `overrides["sensor.distance.confidence_per_m"]` | 8.006 |
| `overrides["sensor.distance.confidence_per_deg"]` | 0.249 |

Write them into the robot config with `vexsim calibrate ROBOT.yaml SESSION --apply` (its comments stay).

## The drive model, for the robot's routes

kS 1.511 V, kV 0.1356 V per in/s, kA 0.0172 V per in/s^2, kT 1.035 V (fits 1556 samples, R² 0.997); top speed 63.6 in/s. Held-out one-step velocity RMSE 0.265 in/s. Standard errors kS 0.136, kV 0.00325, kA 0.000328, kT 0.06. The arc test turned it at 122 in/s², sliding: no limit for a route to plan with. Add to the robot's routes:

    drive: {kS: 1.511, kV: 0.1356, kA: 0.0172, kT: 1.035}

## 1. Free spin: the motors

From `vexsim_0002_free_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `motor.voltage_cap` | 0 | 1 | ±0 | yes |  |
| `motor.natural_free_rpm` | 121 | 121 | ±0.0716 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.free_current_a` | 0.15 | 0.1496 | ±0.003256 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.coulomb_fraction` | 0.3 | 0.3022 | ±0.0155 | yes | not written: the same as the config's, as near as the logs tell |
| `motor.velocity_kp` | 2 | 1.974 | ±0.05492 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.motor.velocity_noise` | 0.005 | 0.00506 | ±0.000126 | yes | not written: the same as the config's, as near as the logs tell |

Simulated against logged (RMS), before → after: motor velocity 31.74 → 3.046 rpm, motor current 0.06449 → 0.004714 A, tracking wheels 0.9524 → 0.9524 deg/s, heading rate 0.4544 → 0.4544 deg/s.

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
| `wheels.left.diameter_in` | 2.75 | 2.699 | ±0.005622 | yes |  |
| `wheels.right.diameter_in` | 2.75 | 2.699 | ±0.005623 | yes |  |
| `sensors.9.tracking_wheel.diameter_in` | 2.75 | 2.74 | ±0.005709 | yes |  |

## 4. Drive: friction, balance and inertia

From `vexsim_0008_straight.csv`, `vexsim_0009_straight.csv`, `vexsim_0010_straight.csv`, `vexsim_0011_spin.csv`, `vexsim_0012_spin.csv`, `vexsim_0013_spin.csv`, `vexsim_0014_arc.csv`, `vexsim_0015_arc.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `wheel.omni.longitudinal_mu` | 0.9 | 0.7508 | ±0.008499 | yes |  |
| `wheel.omni.lateral_mu` | 0.2 | 0.2502 | ±0.003463 | yes |  |
| `wheel.omni.rolling_resistance` | 0.1 | 0.1299 | ±0.001375 | yes |  |
| `wheel.omni.lateral_velocity_m_s` | 0.02 | 0.03166 | ±0.003487 | yes |  |
| `body.cg_in[0]` | -0.19 | 0.2148 | ±0.01228 | yes |  |
| `body.cg_in[1]` | -0.07 | 0.08329 | ±0.01153 | yes |  |
| `body.inertia_kgm2` | 0.1242 | 0.1428 | ±0.00141 | yes |  |
| `battery.internal_resistance_ohm` | 0.1 | 0.0998 | ±0.00499 | yes | not written: the same as the config's, as near as the logs tell; voltage vs current |
| `body.cg_in[2]` | 5.55 | 5.754 | ±0.3544 | no | not written: the logs don't pin it down (+/-0.354); the logs only check it: tip the robot to measure it |

Simulated against logged (RMS), before → after: motor velocity 24.06 → 2.505 rpm, motor current 0.07709 → 0.000622 A, tracking wheels 110 → 1.456 deg/s, heading rate 17.5 → 0.4858 deg/s.

- held out vexsim_0016_arc.csv: motor velocity 2.41 (noise 2.6), motor current 0.000734 (noise 0.1), tracking wheels 1.79 (noise 1.5), heading rate 0.454 (noise 0.51)

![4. vexsim_0016_arc.csv (held out): logged against simulated](report_held_out.png)

## 5. Slow spin: where the tracking wheels are

From `vexsim_0017_slow_spin.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.9.tracking_wheel.pos_in` | 0 | -0.112 | ±0.02127 | yes | y, across its wheel, by the slow spin |

## 6. Distance sweeps: the distance sensors

From `vexsim_0018_sweep_1.csv`, `vexsim_0019_sweep_2.csv`.

| Value | Before | After | Known to | Pinned down | |
|---|---:|---:|---:|:---:|---|
| `sensors.2.scale` | 0 | 0.001306 | ±0.002109 | yes | not written: the same as the config's, as near as the logs tell; 408 new readings |
| `sensors.2.latency_ms` | ? | 10 | ±2.994 | yes | 408 new readings |
| `sensors.21.scale` | 0 | -0.000679 | ±0.001824 | yes | not written: the same as the config's, as near as the logs tell; 618 new readings |
| `sensors.21.latency_ms` | ? | 10 | ±2.99 | yes | 618 new readings |
| `sensors.3.scale` | 0 | 0.001104 | ±0.001825 | yes | not written: the same as the config's, as near as the logs tell; 611 new readings |
| `sensors.3.latency_ms` | ? | 9 | ±2.994 | yes | 611 new readings |
| `sensors.5.scale` | 0 | -0.001244 | ±0.001877 | yes | not written: the same as the config's, as near as the logs tell; 617 new readings |
| `sensors.5.latency_ms` | ? | 11 | ±3 | yes | 617 new readings |
| `sensors.4.scale` | 0 | 0.000154 | ±0.001806 | yes | not written: the same as the config's, as near as the logs tell; 627 new readings |
| `sensors.4.latency_ms` | ? | 11 | ±3.012 | yes | 627 new readings |
| `sensors.11.scale` | 0 | -0.00136 | ±0.002004 | yes | not written: the same as the config's, as near as the logs tell; 620 new readings |
| `sensors.11.latency_ms` | ? | 8 | ±2.975 | yes | 620 new readings |
| `sensor.distance.long_noise_fraction` | 0.025 | 0.003 | ±6.988e-05 | yes | 2718 readings |
| `sensor.distance.max_range_mm` | 2000 | 2300 | ±25 | yes |  |
| `sensor.distance.glancing_miss` | 0 | 0.88 | ±0.03051 | yes | of about 112 beams |
| `sensor.distance.glancing_deg` | 45 | 45 | ±1.25 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.distance.glancing_mm` | 1500 | 1500 | ±50 | yes | not written: the same as the config's, as near as the logs tell |
| `sensor.distance.confidence_per_m` | 0 | 8.006 | ±0.008446 | yes |  |
| `sensor.distance.confidence_per_deg` | 0 | 0.249 | ±0.0003599 | yes |  |

- sweep 1: the robot's center moved up to 5.7 in as it turned (known to about 0.2 in)
- sweep 2: the robot's center moved up to 5.5 in as it turned (known to about 0.2 in)
- port 2: 288 readings near square, 0.2% off what it should
- port 21: 480 readings near square, 0.2% off what it should
- port 3: 478 readings near square, 0.3% off what it should
- port 5: 485 readings near square, 0.3% off what it should
- port 4: 333 readings near square, 0.3% off what it should
- port 11: 334 readings near square, 0.2% off what it should
- too few readings under 200 mm to tell short_noise_mm: it stays as it is
- beams near square came back out to 2300 mm, and past it they didn't

![6. distance readings against what each should have read](report_distance.png)
