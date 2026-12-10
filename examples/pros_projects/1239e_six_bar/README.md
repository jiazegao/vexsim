# 1239E six-bar, in vexsim

Team 1239E's 2026-27 code for its six-bar robot, from the `six-bar` branch of [jiazegao/1239e_2026-27](https://github.com/jiazegao/1239e_2026-27) at `b9ba5a3` (2026-12-05): `1862a9e`, the code the team's MCL review left ([docs/research/1239e_mcl_sensor_packet.md](../../../docs/research/1239e_mcl_sensor_packet.md)), the mirrored right-side routines, and the next day's routes, lift macro and claw (the MCL code and `configs.hpp` as on 12/4). It has RCL and MCL on six distance sensors and a tracking wheel, on top of LemLib; a six-bar lift with a claw, claw rollers and a front intake, and a pneumatic wedge; ten match routines (`L_5P`, `L_5P_E`, `L_5P_A`, `L_4P`, `L_4P_E` and their right-side `R_` twins), `soloAWP` and `skills`. The robot is [`examples/robots/1239e_six_bar.yaml`](../../robots/1239e_six_bar.yaml), the field [`examples/fields/1239e_six_bar.yaml`](../../fields/1239e_six_bar.yaml).

It was first ported at `e625439` (2026-11-25), then again from `0fdd635` (2026-12-04) and `b9ba5a3` with the same edits, each marked `// vexsim:` and harmless on the robot:
- `include/custom/Tracking_Util.hpp`: `Timer` reads `pros::micros()` instead of `std::chrono`.
- `src/custom/auton_selector.cpp`: under `#ifdef VEXSIM`, `runAuton()` takes the routine's name from `VEXSIM_AUTON`, as the selector names them (`L_5P`, `R_4P_E`, ...), or `Skills` for the selector's Skills button (which runs `skills()`). `startMcl` only starts MCL, where vexsim put the robot (`VEXSIM_START`), for following a log (`vexsim run --follow`).
- `src/main.cpp`: the team's `autonomous()` runs the selector's routine (`runAuton()`, which reads `VEXSIM_AUTON`, above; until 12/5 it called `left4pinElims()` itself). `VEXSIM_BRAKE=hold` (or `brake`) sets the drive's brake mode in `opcontrol()`, which is otherwise coast.
- `src/custom/MclTracking.cpp`: under `#ifdef VEXSIM`, MCL seeds its random numbers from `VEXSIM_SEED`, and each update draws what MCL sees on the simulator's field (`vexsim::draw_*`): every sensor's ray to its reading, every 16th particle, and the particles' 2-sigma spread. `setPinAndCupDisability()` and `setAllianceBaseScored()` tell vexsim a pin or cup left or a base was scored (`vexsim::set_element`), which the field as the sensors see it follows.
- `src/custom/util_funcs.cpp`: under `#ifdef VEXSIM`, `startMcl()` prints the `--start` matching the pose it sets, and `VEXSIM_TRACKING` (`odom`, `rcl`, `mcl` or the default `rcl+mcl`) chooses whether RCL's start reset and MCL run.
- `include/custom/util_funcs.hpp`: `// vexsim: drive(inches)` above `moveForward`, so the autonomous maker can draw where a route's `moveForward` steps end.

**Two logs.** The team's MCL log is the code's own, as on the robot: `initLog()` opens `mcl_log<N>.1239e` on the card (`DATA.1239e` counts them), and `MclTracking::logMcl()` writes every MCL update to it, each sensor's reading, confidence, object size, velocity and status, then the pose and a line of 24 numbers on the filter (the format is the packet's Appendix A). So a simulated run's log reads in the same tools as a real one's. Beside it, vexsim's logger (these run on the robot too):
- `include/vexsim_log.hpp`, `src/vexsim_log.cpp`: the logger, as `vexsim logger add` copies it.
- `src/main.cpp`: `initRoutineLog()` (in `initialize()`, after `initLog()`) adds LemLib's pose (`lemlib`), MCL's (`mcl`) and MCL's spread (`mcl_spread_x`, `mcl_spread_y`) to every log; `autonomous()` saves it when the routine returns.
- `src/custom/auton_selector.cpp`: `runAuton()` starts the log, named for the routine it runs (`vexsim_0001_l_5p.csv`, `..._skills.csv`), when a card is in.
- `src/custom/MclTracking.cpp`: `updateSpread()` keeps the particles' spread each update, for that log.

In vexsim, `--sd FOLDER` stands in for the card.

Left out: `firmware/`, the PROS and LVGL headers (`include/api.h`, `include/pros/`, `include/liblvgl/`) and LemLib's `include/fmt/`, which vexsim supplies. `include/lemlib/` is the team's copy, with their edit to `pid.hpp` (the first port's, unchanged).

## Running it

```
vexsim run examples/robots/1239e_six_bar.yaml --program examples/pros_projects/1239e_six_bar \
    --field examples/fields/1239e_six_bar.yaml --start=62,6.5,0 --env VEXSIM_AUTON=L_5P [--sd card]
vexsim run ... --start=6.5,62,90 --env VEXSIM_AUTON=R_5P
vexsim run ... --start=62,6.5,0 --env VEXSIM_AUTON=Skills --mode skills
vexsim run ... --routine soloAWP                                       # any routine in auton.hpp
```

`--routine` runs any routine `include/custom/auton.hpp` declares inside the team's own `autonomous()`, in place of the one the selector picks, from its `setPose` (the five-pin routines set theirs in `leftGeneralStart()` and `rightGeneralStart()`, which vexsim follows). With `--sd card`, the run leaves the team's `mcl_log1.1239e` in `card/` (and vexsim's log, when `VEXSIM_AUTON` picked the routine). The robot starts where the team puts it, a few inches from the wall: RCL's front reset puts it at x ≈ 62 in the team's logs 1001 and 1018, not at the routines' nominal 57. In `vexsim ui`, the saved runs *1239E six-bar: L_5P*, *R_5P*, *L_4P_E* (the routine `autonomous()` ran until 12/5), *Skills* and *driver* fill in the run bar, and the sweep *1239E six-bar: RCL + MCL vs odometry* runs the four routines with and without RCL and MCL, six seeds each, from a hand's placement error (0.5 in, 1°).

## The robot and the field

From the code: every port, the drive's 450 rpm and 2.75 in omni wheels (LemLib's horizontal drift 2 is its value for all omni wheels), the 11.41 in track width, the 2.75 in vertical tracking wheel on the center line (rotation sensor 9, reversed), each distance sensor's place, direction and height (`configs.hpp`'s notes, RCL's `RclSensor`s and MCL's `sensor_mounts` agree), the lift's 12:84 and its top (5000 motor degrees), and the claw's angles from its closed stop (`autonomous()` assumes it starts 13° open).

Assumed, so measure them: the mass (7 kg), the footprint (14 × 14.5 in), the CG height, three wheels a side 4.5 in apart, the mechanisms' loads, inertias and friction, and where the claw stops opening. Then calibrate the drive against the real robot ([docs/calibration_guide.md](../../../docs/calibration_guide.md)). Until then, read the results as "how this code behaves on a robot like this".

**The drive's 5.5 W motors.** The first motor a side (15 and 8) is a 5.5 W motor: `initialize()` sets it green (`set_gearing(green, 0)`, "Override gearset for 5.5 motors"), and every motor the team's code makes green or red is a 5.5 W one. (The team's README says the third, 13 and 10; the team says the README is wrong.) The robot has them so (`motors_5_5w`, [docs/models.md](../../../docs/models.md#v5-smart-motor-55w-the-same-model-its-own-numbers)): geared 2.25:1 up from their 200 rpm to the blue motors' 450 at the wheels, which is assumed, as nothing says how they're geared. The groups declare all three motors blue, which changes nothing on a 5.5 W motor, green only: vexsim says so once for 15 and 8. The drive has a fifth less torque at a standstill than six 11 W motors would give. (Until vexsim simulated the 5.5 W motor, they were 11 W ones here.) The claw's two motors (18 and 16) are 5.5 W ones too: the code declares them green, and every motor the team's code declares green or red is a 5.5 W motor. With them the match robot's motors come to 88 W, the motor rule's limit (the drive's 55 W, the lift's 19 and the intake's 17 at 11 W each, and the claw's 11), and count as eight in the brain's sharing of current, so none is held below its 2.5 A. (With motor 20 on for skills, the robot comes to 99 W, and the brain shares its current among nine motors' worth, 2.2 A each.)

Two things the simulator can't do as the robot is built:
- **Motor 20** is plugged in for skills only, so the robot config is the match robot, with the lift on motor 19. The code's calls to motor 20 fail with `ENODEV`, as on the robot without it. For skills with both, add 20 to `lift`'s motors.
- **Picking up pins and cups.** vexsim's mechanisms don't pick anything up. As movable pieces, the pins a routine grabs were pushed and flung across the field, and one flung into a sensor's beam pulled MCL 18 in off. So the field has the 12 pins and cups as fixed elements every sensor sees and the robot drives through, where MCL's map has them. The code tells MCL which ones it took (`setPinAndCupDisability()`), and which alliance bases it scored (`setAllianceBaseScored()`), and the field follows (`vexsim::set_element`, phase 25.6 in [PLAN.md](../../../PLAN.md#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25)): a pin or cup leaves it when taken (`changes: true`), and a scored base gains the post of pins stacked on it. The V5RC Override field ([`v5rc_override.yaml`](../../fields/v5rc_override.yaml)), the game's own as its drawings have it, names its pins and cups so too, each the real object nearest MCL's (a cup, its pin, a cluster's lying pins: every part of it leaves together).

**The IMU** reads 354.343° for a turn: the code multiplies its rotation by 360/354.343 (`ScaledIMU`), so the simulated IMU has that scale error (−1.5714%), as measured. **The wedge** (a pneumatic on three-wire port A) remembers what the code sets it to; vexsim doesn't simulate three-wire devices yet.

The field is the six-bar code's MCL map and RCL obstacles. Its notes say how tall the bases are, by which sensors see over them: the center base 5 in ("> 5 inch is high"), the neutral bases 5.8 in, the alliance bases 3.25 in. The six-bar's sensors are 2.1 to 5.5 in high, so these heights decide what each one sees. The first port's field (`1239e_2026-27.yaml`) made every base 6 in, which only had to fall between that robot's 4.19 and 9.12 in sensors.

### The robot and field as the team's logs show them

[`examples/robots/1239e_six_bar_as_logged.yaml`](../../robots/1239e_six_bar_as_logged.yaml) and [`examples/fields/1239e_six_bar_as_logged.yaml`](../../fields/1239e_six_bar_as_logged.yaml) are this robot and field with everything phase 25 measured on the team's SD-card logs ([PLAN.md section 21](../../../PLAN.md#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25)); tests keep the rest of them this robot's and field's. The saved runs *1239E six-bar, sensors as logged: L_5P* and *1239E six-bar, match-like: L_5P* run them, and the sweep *1239E six-bar: sensors as logged vs not* runs L_5P both ways, seed by seed. What they add:

- **25.1, readings off the field:** episodes of something in front of each sensor (5% of the right sensor's samples to 40% of the left's), and the lift in front of the front sensor above 180° (140 mm, size 10–12, confidence 11), which the team's MCL skips as on the robot.
- **25.2, glancing walls:** 0.90 of the distance past 50° off square, 0.72 past 60°, short now and then at 35–50° (the side sensors most), nothing far away past 45° four times in five.
- **25.3, timing:** a sample every 36 ± 1 ms, each sensor at its own phase, 19 ms after the scene; and the tracking wheel's value changes every 20 ms, as on this robot. So the readings trail the wheel by about 22 ms, as the logs' do.
- **25.4, confidence:** drawn from the logs' table by how far the reading is off what the sensor would see of the field; 10 at 200 mm or less.
- **25.5, the beam:** a cone, so a pin near the axis wins the reading over the wall behind it.
- **25.6, the field:** the eight wall stacks (cups seen within 18 in, a pin in each middle cup from anywhere, as on the team's bench); pins and cups leave when the code picks them up, and pins appear on an alliance base when it scores it (`setPinAndCupDisability` and `setAllianceBaseScored` tell vexsim, under `#ifdef VEXSIM`).
- **25.7, object size:** by the reading's confidence, distance and angle, each element's reflectivity and the sensor's gain.
- **25.8, the drive:** 9 kg rather than the assumed 7, and the omni rollers sliding sideways with a friction of 0.5 rather than 0.2, fitted to the opening in the team's logs 1001 and 1018: it turns 17, 52, 91 and 128° in the first 0.25, 0.5, 0.75 and 1 s, where the real robot turns 17, 54, 99 and 124 and this robot 43, 109, 175 and 232 (the simulated ones with the slow side at −16, the real one at −15). 36 of the team's logs open the same way, at −15: those two turn faster through the middle than most, and back 18.0 in where the median is 17.1. The code commands −21 since 12/5, so the simulated opening now turns less (116° in 1.2 s).
- **25.9, bias and noise:** each sensor's own scale and offset from the logs' wall fits, and white noise of only 1.5 mm or 0.3%.
- **25.10, other robots** (the match-like field): the MCL review's three parked robots and four 4 in shoves a run.

L_5P on six seeds with the code at `b9ba5a3`, against the team's left5pin runs of 11/30 (MCL's numbers by `vexsim mcl-stats`, which counts a parked robot's readings once):

| | This robot and field | As logged | The team's logs |
|---|---|---|---|
| MCL's error, average (in) | 1.7–20.6 (one seed ends 12 in off) | 0.7–1.1 | |
| Used readings more than 3 in off the map | 41.6% | 27.6% | 32.0% |
| Sensors used per update | 2.90 | 2.59 | 2.48 |
| Estimate's jitter against odometry (in) | 0.55 | 0.28 | 0.24 |
| Updates jumping more than 1 in | 6.6% | 0.4% | 1.1% |
| Effective sample size (of 1,024) | 717 | 731 | 765 |
| Readings' delay behind the tracking wheel (ms) | 17.5 ± 3.7 | 24.2 ± 3.0 | 21.6 ± 4.5 (22.3 ± 0.5 on logs 99–169) |

By confidence, the as-logged robot's readings are more than 3 in off the map 39%, 60%, 65% and 71% of the time at 63, 40–62, 20–39 and under 20 (the 11/30 logs 33%, 46%, 64% and 80%; 12/3's 30%, 69%, 84% and 86%).

The sensors read as the logs show them too, as far as the logs tell: object sizes by target (walls 86, stacks 55, loaders 43, pins and cups 37, alliance bases 21; the logs 89, 58, 49, 37, 20), no size as often as the logs for each confidence, glancing walls (a median of 3.8 in short at 50–60°, 13.0 past 60°; the logs 3.3 and 13.7), pins by their angle off the axis, the stacks as on the bench. On the match-like field, MCL is back within an inch 0.14 to 0.74 s after a shove (0.41 typically), and LemLib's pose in 0.20 to 0.86 s; the review's reference world took 0.5 to 0.9 and 0.55 to 1.0. Still open: how far the side sensors read and how wide the field is (below), the team's map leaving out bases that the sensors' heights put in their beams (below), log 128's sideways slide, the robot stopping against the alliance base in the opening, the claw in front of the back sensor, and the other routines.

## What the simulation found

The sweep above, averaged over its six seeds (position error between LemLib's pose and the truth, inches), with the code at `b9ba5a3`:

| Routine | Time (s) | RCL + MCL: mean / max / final | Odometry only |
|---|---:|---:|---:|
| L_5P | 14.7 | 11.1 / 24.5 / 7.1 | 18.0 / 23.6 / 15.8 |
| R_5P | 15.1 | 17.2 / 30.3 / 15.7 | 17.0 / 22.0 / 15.8 |
| L_4P_E | 15.6 | 20.5 / 39.1 / 32.2 | 18.9 / 24.2 / 23.9 |
| Skills | 53.7 | 4.2 / 15.4 / 1.2 | 9.3 / 14.9 / 9.8 |

All four routines run to the end on every seed (L_4P_E's now takes 15.6 s, past the 15 s of autonomous). But this robot isn't calibrated, and it shows at once: every routine opens with an open-loop pivot backwards, one side at full speed and the other slow, for a second (`leftGeneralStart()` at −21 of 127 since 12/5, `left4pin()` and `left4pinElims()` at −23, `rightGeneralStart()` at −16, `skills()` at −15). In the team's logs, made with −15, the real robot turns about 120° in it and backs 17–18 in. The simulated one turns about 230° and slides 27 in sideways, which its one tracking wheel, which only measures forward motion, can't see: odometry alone is 15–24 in off from then on. RCL and MCL bring Skills back on every seed (1.2 in off at the end), L_5P on four seeds in six, R_5P on two and L_4P_E on one; on the rest MCL, pulled toward wrong fits, does no better than odometry, or worse. Which seeds come back is chance: the same seed can end 0.4 in off on one computer and 44 in on another, the opening magnifying the last bits in which their arithmetic differs. The team's MCL review found the same of its own port ([the packet](../../../docs/research/1239e_mcl_sensor_packet.md), §6: in left5pin's open-loop opening "it turns 2–3 times faster than the real robot"). With the code at `0fdd635` (−16 in `leftGeneralStart()`), L_5P came back on all six seeds and L_4P_E on three. The robot as the team's logs show it, whose turning is fitted to theirs (25.8), ends L_5P within an inch on every seed (above).

**If 0 V doesn't hold.** Every routine sets the drive to `HOLD`, and every LemLib motion ends with `move(0)`. So the table assumes that a motor in `HOLD` holds after 0 V, vexsim's default (`motor.zero_voltage: brake_mode`, [docs/models.md](../../../docs/models.md#firmware-behavior-modeled)). Nobody has measured it, and what's written about it leans the other way. The same sweep with every motor coasting at 0 V (`overrides: {motor.zero_voltage: coast}` in the robot file):

| Routine | RCL + MCL: mean / max / final | Odometry only | Seeds ending over 6 in off with RCL + MCL: `brake_mode` → `coast` |
|---|---:|---:|---:|
| L_5P | 7.8 / 21.1 / 1.5 | 18.1 / 23.8 / 15.8 | 2 → 0 |
| R_5P | 15.8 / 29.5 / 1.0 | 17.1 / 22.2 / 16.1 | 4 → 0 |
| L_4P_E | 11.8 / 27.4 / 13.8 | 18.6 / 24.5 / 24.2 | 5 → 2 |
| Skills | 2.5 / 14.7 / 1.1 | 9.7 / 14.9 / 10.0 | 0 → 0 |

With odometry alone, each run ends within 1.8 in of where it ends under `brake_mode`. With RCL and MCL, up to 35 in away: what changes is which seeds MCL brings back after the opening, and the uncalibrated opening leaves that to chance (with the code at `0fdd635`, `coast` lost L_5P a seed rather than saving two). The robot as the team's logs show it (above) barely notices: its L_5P reads 0.9 / 3.2 / 0.6 under `brake_mode` and 0.9 / 3.5 / 0.9 under `coast` (the sweep *sensors as logged vs not*).

Worth checking on the robot:
- **What 0 V does.** Stop the robot from about 30 in/s with `move(0)` and with `brake()` in each brake mode, and push it by hand (T1 in [PLAN.md section 20](../../../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824)). The team's logs can't tell: they don't record the drive's commands, and simulated L_5P has no stop where 0 V meets a moving robot: none is pulled back, even where `HOLD` holds.
- **How far the side sensors read.** Parked at the start, the left and right sensors read 1,480 and 1,827 mm in every log that starts there, which with the 13.52 in between them makes the field 143.7 in across where MCL's map (and the game manual) has 140.4. The front and back, parked between opposite walls, make it 143–145 in too, but the side sensors by the loaders make it 140.0. So either the sensors read 2–3% long or the field is wider, and the logs can't say which: tape the field between its walls, then park the robot square at a few taped places and log all six sensors (T10 in [PLAN.md section 20](../../../PLAN.md#20-motion-control-the-way-the-research-measures-it-phases-1824)). The robot as logged keeps the MCL review's wall fits until then, though the left and right ones read 103 and 64 mm short there.
- **The bases MCL ignores.** `low_center_base_visible` is false for every sensor, and the alliance bases count only once scored. The sensors are as high as `configs.hpp`'s notes say (the team confirmed it on 12/4), which puts the center base (5 in) in the front, back, left and right sensors' beams and the alliance bases (3.25 in) in the back, left and right ones'. The map agreed until 11/23: on 11/22 (`1170b9e`) it had those sensors see those bases, and `12ff431` made every sensor pass over both. Which is right is the team's call ([PLAN.md section 21](../../../PLAN.md#21-distance-sensors-the-field-and-timing-as-1239es-logs-show-them-phase-25)). The first port found that seeing the bases cost RIGHT 5-PIN one seed in six its track.
