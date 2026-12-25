# Motor timing, heat and hardware calibration

## Run and benchmark settings

The base motor model still assumes zero command latency, an uncapped voltage command, and a motor that starts at ambient temperature. An example of overriding these values in a robot YAML file follows.

```yaml
overrides:
  motor.command_latency_ms: 12
  thermal.initial_c: 45
  thermal_5_5w.initial_c: 48
  motor.voltage_cap: 1.0
  sensor.rotation.phase: random
```

- The motor queue preserves voltage, velocity, position and stop requests, brake modes and current limits in order. A request at 20 ms with 12 ms of latency first drives the 32–33 ms plant step. Field disable immediately stops the motor and discards pending requests to move. The 5.5 W drive inherits the delay unless `motor_5_5w.command_latency_ms` overrides it. The delay is an integer number of milliseconds.
- Each device gets a timing stream per seed and port, independent of its noise. All presets keep the synchronized start (`together`) by default. Set `sensor.<kind>.phase: random` to stagger the initial samples of motors, IMUs, GPS, rotation or distance sensors. A reading may initially be unavailable.
- Calling `set_data_rate` on an IMU or a rotation sensor rounds the requested interval down to a multiple of 5 ms with a 5 ms minimum. Each sensor keeps its own clock, sampling at whole intervals from its first reading, and the code gets the latest sample every 10 ms, when it did before. So asking for the 10 ms a sensor already has changes nothing, going back to it gives the old timing back, and a rate below 10 ms makes no reading newer: each is `latency_ms` old when it arrives. A C++ program's IMU refuses it while it calibrates (`EAGAIN`). A GPS's rate is only its gyro's, which is read here with its position, so it changes nothing. These are [PROS 4.2.3's rules](https://github.com/purduesigbots/pros/tree/4.2.3) (`src/devices/vdml_imu.c`, `vdml_rotation.c` and `vdml_gps.c`; `include/pros/imu.h` says values are copied into shared memory only every 10 ms, and `gps.h` that its rate "only applies to IMU on GPS"). Whether a real sensor's clock starts again with a new rate isn't documented.
- Both thermal nodes start at the configured temperature. Set `--motor-temp 45` on a run to start **both** motor sizes at 45 °C. The temperature sensor reports the lower 5 °C band. Internal heat, telemetry and current limiting use the continuous model. The headless summary and benchmark `derated_s` count elapsed time with at least one derated motor, sampled at 10 ms intervals: the summary's over the whole run, a benchmark's within the trial (as its energy and peak temperature are), not while the IMU calibrates before it. Concurrent derating counts once.
- A scenario can draw starting temperatures with `randomize: {params: {thermal.initial_c: [40, 50]}}`. Specify `thermal_5_5w.initial_c` separately for a mixed drive. The same seed makes the same draw across controllers and assumptions.
- The run record and bench header include the voltage cap. In robot YAML, `motor.voltage_cap` is a fraction of rated speed, with 0 disabling the cap and 1 limiting speed to rated. The 5.5 W motors inherit it, as they do the delay, unless `motor_5_5w.voltage_cap` overrides it. In a scenario, `assume: {voltage_cap: [none, rated]}` pairs both models on the same seeds for **both** motor sizes. The report and `bench.json` rank the combinations by success rate, then lower mean final error and lower mean completion time.

```sh
vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/hot_skills.py --mode skills --headless --motor-temp 45
vexsim bench examples/scenarios/s_curve_caps.yaml --seeds 100 --workers 6 --no-worst
python examples/scripts/hardware_checks.py
```

The [thermal template](../examples/programs/hot_skills.py) alternates full forward and reverse for 600 ms each during the 60 s Skills period. Initialization counts toward the motor's thermal history. The [reference script](../examples/scripts/hardware_checks.py) starts the shuttle immediately at the indicated temperature, including ten seeded hot starts. Its 90° PD turn samples true heading at 10 ms intervals. The replacement gains (0.295 V/degree and 0.011 V per degree/s) and shuttle period were chosen against the plan's published targets. They do not independently validate the source experiment.

## Reproduce the hidden-parameter checks

Use a new session folder and a new output folder. Run the following from the root of the installed project.

```sh
python examples/scripts/hardware_session.py practice-hardware
vexsim calibration hardware practice-hardware/nominal.yaml practice-hardware --field examples/fields/v5rc_empty.yaml --out fitted-hardware
python -m pytest -m session tests/test_hardware.py
```

The script constructs a mixed drive with deliberately altered parameters. Only the nominal YAML, field and captured observations go into the fit. The candidate `robot.yaml` and `hardware.json` are separate from the input. The fitter lists missing tests and skips disabled and interrupted logs. A simulated session cannot supply a physical CPU reference.

## Measurements for T1–T10

For a collected [calibration session](calibration.md), use `vexsim calibration hardware ROBOT.yaml SESSION --field FIELD.yaml --out NEW_FOLDER`. The standard drive and geometry fit remains available through `vexsim calibrate`. T5 is reported first. The generated menu keeps existing test numbers and adds optional Latency, Stop comparison, Tape survey and Heat log items after CPU. Heat log appears on drives with at least one 11 W motor.

| Check | Evidence used by the hardware fit |
|---|---|
| T1 | Six `stops` traces, each tagged with `stop_mode` (coast, brake, hold), `action` (zero, brake) and `stop` and `push` marks. The reference stops distinguish runout, return to the command point and resistance to displacement. Ambiguous traces leave the setting unchanged. |
| T2 | `free_spin` and `straight` or `launch` logs in each of two charge bands (≥95% and ≤60%). Fit the voltage drop per amp separately for each band, using `soc` as a fraction. This estimates battery resistance in the existing drive supply model. |
| T3 | The simulation fixture holds a drive motor at zero shaft speed, from cold and warm, until first derating. The fitter accepts `heat` logs with `port`, `initial_c` and motor current and temperature columns. It fits one common multiplier on the four thermal constants using 5 °C crossings. Housing data alone cannot identify four independent values. The optional manual Heat log uses the first 11 W drive motor on a fixed load. After the countdown, the left stick controls power up to 6 V. Releasing it, pressing a button or moving the shaft more than 5° cancels the run. Capture stops at the first hot indication, 55 °C or a five-minute timeout. Only completed traces enter the fit. The simulation performs the automatic stall test. |
| T4 | Five lifted voltage pulses, sampled every 2 ms. The estimator subtracts the expected motor reading age from the median command-to-current interval. A known `read_age_ms` in the log overrides the midpoint estimate. |
| T5 | The 9 V and 12 V plateaus in the free spin determine the speed cap, which goes for both motor sizes. The candidate changes only if these plateaus distinguish it. |
| T6 | In a mixed drive the 5.5 W ports' measured current, speed and voltage during spin-up identify winding resistance and back EMF. The candidate uses the corresponding natural stall current and free speed with free current fixed. |
| T7 | Ten-turn IMU logs retained by direction and condition. Repeat the menu item to get both conditions. The hottest drive motor reaching 35 °C is a proxy for warmth. The report keeps cold and warm results and writes the direction averages to `scale_error_cw` and `scale_error_ccw` on each IMU. |
| T8 | The field, known sweep spot, heading history and fresh distance returns determine each sensor's `scale` and `latency_ms`. The search uses the configured offset and allows 0–80 ms. Supply `imu_age_ms` if measured. Otherwise it uses the nominal IMU reading age. The [sweep fit](calibration.md#how-well-it-works) uses drive replay for center motion when the IMU and near-square ranges support it. Without drive commands it assumes a fixed center. |
| T9 | A real CPU session, a measured host profile and a team localization log from the same workload. The report compares the kernel prediction with the measured update duration. |
| T10 | Tape the inside span of each axis at both ends and at the middle. The fit uses the median span and reports how much the three measurements vary. It estimates each beam's scale and offset from unobstructed wall returns at surveyed positions. |

### Taped field survey

Select **Tape survey** at each parked position. Each 3 s log includes every distance sensor. Collect the logs as usual, then link the filenames under `SESSION/runs` to their measured poses. Positions are inches from field center and headings are counterclockwise degrees from +x. A minimal example of the survey file format follows.

```yaml
x_in: [143.68, 143.70, 143.72]
y_in: [143.18, 143.20, 143.22]
spots:
  - {log: vexsim_0001_tape.csv, pose: [62, 6.5, 0]}
  - {log: vexsim_0002_tape.csv, pose: [-18, 0, 0]}
  - {log: vexsim_0003_tape.csv, pose: [-34, 0, 0]}
  - {log: vexsim_0004_tape.csv, pose: [-26, 12, 0], hold_out: true}
```

Use additional spots so each sensor sees at least three distinct ranges spanning 250 mm or more. The field is treated as a rectangle with clear sight lines to the walls. The fit uses the median return at each location. Positions marked `hold_out` are used only for checking residuals. If the survey and sweep both measure a sensor, the survey supplies scale and offset while the sweep supplies latency. The output includes a separate `field.yaml`. The supplied practice survey covers all six sensors at 13 positions, including the Skills start.

```sh
python examples/scripts/hardware_session.py parked --tape
vexsim calibration hardware examples/robots/1239e_six_bar_cad.yaml parked --field examples/fields/v5rc_empty.yaml --tape parked/tape.yaml --out survey-results
```

### Localization timing

With the current [logger](cpp.md) in the team's program, time one update in the running log, outside any loop delay. Use the same particle count and sensor configuration on the host and Brain.

```cpp
const auto begin = pros::c::micros();
update_localization();  // the team's update function
vexsim_log::localization_update_us(pros::c::micros() - begin);
```

The logger stores a count, mean duration and source. Pass `--profile host.json --localization-log team.csv` to `calibration hardware`, with a single run's `--cpu measure --cpu-out host.json` as the profile. The host task name must contain `MCL`. The separate localization ratio is a cross-check on the seven-kernel factor. A simulator log is excluded. See [CPU calibration](calibration.md#brain-cpu-calibration).
