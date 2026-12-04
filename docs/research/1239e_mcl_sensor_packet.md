# Research packet for vexsim: V5 distance sensors, the field as they see it, and 1239E's MCL

- **From:** the MCL review session in the team's robot repo (`jiazegao/1239E_2026-27`, branch `six-bar`).
- **For:** the vexsim session.
- **Date:** 2026-12-04.
- **Snapshots:**
  - vexsim at `ui` @ `542182e` (2026-11-25). Check every "vexsim today" statement against your current tree. Re-checked on 12/4 at `358e45e`: the three commits since then (d873ea1, 56ebff6, 358e45e) change motors, bench and UI, and touch nothing in the distance sensor, the field or the six-bar port.
  - Robot code at `six-bar` @ `1862a9e` (2026-12-04). The next commit, `0fdd635` (same day), only adds mirrored right-side routines to `src/auton.cpp`, so all the MCL, sensor and config facts here still hold.

## How to use this packet

**Why it exists.** vexsim's own comparison (`docs/1239e_real_vs_sim.md`) found three things:
- vexsim's MCL looks far better than the real one.
- Realistic noise doesn't close the gap.
- What is missing is glancing-angle failures, confidence, things off the map, and late updates.

The team's MCL review (11/28–12/4) measured those effects on 38 newer logs, a bench test and a calibrated replay simulator. This packet hands that over for two purposes:
- so vexsim's sensor, field and timing models can reproduce the real robot;
- so vexsim can test localization changes in closed loop. The review's simulator can't do that: its robot drives a logged path whatever its estimate says.

**Evidence base.**

1. **38 "exact" SD-card logs from the real robot.**
   - Logs 99–169 are 36 logs from 11/29–11/30: about 70 minutes on a practice field with no other robots.
   - Logs 1001 and 1018 are from 12/3.
   - Every MCL tick (about 30 ms) records, for each of the six sensors, its distance, confidence, object size, velocity and filter status. It also records odometry, the IMU and the filter state (Appendix A).
   - Feeding a log's inputs back into a C++ copy of the filter reproduces the robot's estimate to 0.03–0.10″ median. So the logs hold everything the filter saw.
2. **A bench test of the wall stacks** (11/29).
3. **`mcl_tune`, the review's C++ simulator of the team's MCL.**
   - Its synthetic mode drives a logged path and generates readings from a world. That world was tuned until its statistics matched the logs.
   - That world, the **reference world**, is quoted verbatim in Appendix B.
4. **vexsim's own `docs/1239e_real_vs_sim.md`**, marked **[vexsim doc]**.
   - It used logs 1023–1040 from October.
   - Those logs are in an older format with no confidence.
   - They are not the same logs as today's 1001 and 1018 (section 8).

**Labels used throughout.**
- **Measured:** computed from logs or the bench.
- **Calibrated:** a term in the reference world tuned to reproduce log statistics. It reproduces them, but the physics behind it may differ.
- **Hypothesis:** plausible, untested.

**There is no ground truth on the real field.** Log residuals are measured against the robot's own MCL estimate, which is typically 0.6–1″ off. Section 8 says how to compare like with like.

**What you can't reach.** The logs, the review's reports and `mcl_tune` are on the team's PC and in no repo. Everything you need to implement is in this packet. Section 9 lists what to ask the user for if you want the raw logs.

---

## 1. What to change, ranked by effect on MCL

| # | Change | Evidence of impact | vexsim today (`542182e`) |
|---|---|---|---|
| 1 | **Readings that don't come from the map:** persistent short readings (occlusions, clutter), the robot's own lift and claw, other robots | On the left5pin runs, 24% of the readings the real MCL used were more than 3″ off the map. In the reference world, a perfect oracle that removes only these improves the score by 0.10–0.40; removing the mapped objects' readings instead makes it worse by 1.1–4.0. [vexsim doc]: real updates misfit the map by more than 3″ on 18–62% of updates, vexsim's on 4–10% | Only map elements. `blocked_mm` (a hand) is the only occluder |
| 2 | **Glancing walls read short.** This is sharp past 50° from square-on; the side sensors already do it at 35–50°. Far and glancing, they read nothing | Past 50° the median residual is −3.3″ (50–60°) and −13.7″ (60–90°) | `glancing_miss` (a miss only, default 0) |
| 3 | **Timing.** Each sensor delivers a new sample every 36 ms at its own phase, with about 4 ms from scene to publish. MCL's compute time on the brain also counts | A reading is 20–25 ms old when MCL uses it, and the real estimate trails odometry by 16 ms | 33 ms period, 10 ms latency; compute is free |
| 4 | **Confidence that tracks whether a reading is wrong** | The robot rejects confidence < 20 above 200 mm and widens σ by 32/confidence. On the robot, wrong readings get lower confidence | 63, or linear in distance and angle |
| 5 | **Beam: a centre-weighted cone that reports one dominant surface** | Pins and cups up to about 8° off the axis win the reading. Readings snap to one surface, never between | Single ray |
| 6 | **The field as the sensors see it:** wall stacks, scored alliance bases, loaders, pins; the sensors' real heights | In the reference world, the wall-stack depth alone moves the lost-track rate from 4% to 13–23% | The six-bar field has no wall stacks. Heights come from code comments, not the bench |
| 7 | **Object size, and PROS's exact outputs for "nothing" and "close"** | Since `1862a9e`, the robot rejects front readings under 200 mm with size < 25 (the lift) | Always 400; 0 when nothing is seen (real: −1) |
| 8 | **Odometry: sideways slides in fast curves that the single tracking wheel can't see** | 10″ in one move (log 128), corrected only by MCL | Check against log 128 (section 6) |
| 9 | **Per-sensor static scale and offset; white noise of only about 0.3%** | Worth 0.1–0.4 of score in the reference world, mostly while stopped | 2.5% white noise |
| 10 | **Pushes and other robots** | The conditions of a match; never logged | None |

**Score**, used throughout: `Jc = min(½·median(MCL error) + ½·median(drive-pose error) + ¼·p90(MCL) + ¼·p90(drive pose), 12)`, in inches, per run, averaged over paired seeds.
- Negative differences are better.
- A run counts as **lost** when its MCL error at the 90th percentile exceeds 8″.
- The drive pose is LemLib's pose, which the robot actually drives on.

---

## 2. What a faithful vexsim should reproduce

### 2.1 Sensor level

| Quantity | Real | Source |
|---|---|---|
| Nothing detected | distance 9999, confidence 0 and object size **−1** in all 106,089 such readings; velocity 0 in 99.7% | Measured, logs 99–1018 |
| Confidence at 20–200 mm | **10** in 94.6% of readings, 63 in 1.2%, 9–17 in the rest (n = 51,052). PROS documents confidence only above 200 mm | Measured |
| Object size −1 on in-range readings | 19–23% | Measured |
| Highest in-range reading | 2,611 mm. 3.5% of all readings fall between 2,000 and 2,611 mm. The robot code ignores anything over 2,000 | Measured |
| Range drop-off facing a wall | 1.9% no reading at 2.0–2.25 m, 31% at 2.25–2.5 m, 48% at 2.5–3 m | [vexsim doc] |
| Noise, robot still | about 2 mm (median standard deviation) | [vexsim doc]. Bench: readings stay within ±3 mm of one surface |
| Sample period | about 36 ms, steady. While the scene changes, 17–22% of 30 ms ticks repeat the previous value exactly, with 4–7 ticks between repeats | Measured |
| Age when used: sensor against tracking wheel | front 19.8 ± 0.5 ms, back 24.7 ± 0.7, back-left 20.8 ± 1.9, back-right 12.3 ± 1.5 (left and right can't be measured this way) | Measured |
| Bare walls by incidence | table in 4.5 | Measured |
| Pins and cups by angle off the axis | table in 4.6 | Measured |
| Wall stacks on the bench | table in 5.2 | Measured |
| Confidence against distance and error | table in Appendix B (`CONF_TABLE`) | Measured |
| Object size by target, angle, sensor and distance | 4.8 | Measured |
| The lift in front of the front sensor | 120–149 mm at object size 10–12, on 22–34% of ticks in 11/30 and 12/3 runs | Measured (5.5) |
| The claw in front of the back sensor | 15–120 mm at object size 0–2 or −1 | Measured (5.5) |

### 2.2 Filter level, on the logged paths

These depend on the code version each log ran; section 8 gives the version for each log. Compute them the same way on simulated logs (section 8).

| Quantity | Real |
|---|---|
| Sensors passing every gate, per tick | 3.3 (11/29, mixed routes); 2.5 (11/30, left5pin); 2.0 (log 1001) |
| Used readings more than 3″ off the map | 24% on the five left5pin runs. By phase: the backup to pin 2 46%, the first pin score 35%, parking 35% |
| Used wall readings more than 3″ off | 13.9% short and 3.5% long, of 106,119 |
| Ambiguity: share of ticks where two replays differing only in seed end up more than 2″ apart, by usable sensors | 1: 8.9%; 2–3: 2.5–3.2%; 4: 4.9%; 5: 8.4% |
| Estimate lag against odometry (300 ms windows) | 16.2 ± 1.0 ms without lag compensation (16.2 on 11/29, 17.5 on 11/30). Replays with 20 ms of compensation leave 3.6–3.8 ms |
| Jitter against dead reckoning (RMS per tick) | 0.275″ (replays of the 36 logs of 11/29–11/30 with the code of 12/1) |
| Estimate jumps over 1″ | 2.3% of ticks with the code of 12/1; 3.3% with lag compensation and the long-reading floor added (same replays) |
| Two seeds more than 1″ apart | 6.3% of ticks, falling to 4.8% with both of those changes (same replays) |
| ESS, median | 310–430 of 1,024 (11/29); 707–848 of 2,048 (11/30) |
| Resamples | 2–14 per second at 1,024 particles; 3.4–7.4 at 2,048 |
| Compute per tick, and the loop period | section 7 |

### 2.3 Episodes to reproduce

Each is a real failure with a known mechanism. When the simulated robot is in the same situation, it should fail the same way.

| Log | What happened | What vexsim needs for it |
|---|---|---|
| **1018** (12/3, a left pin route) | 1. At 46.0 s the robot stopped about 20″ short of its target; the cause is unknown, probably contact. 2. Standing still at about (48.5, −2), four sensors were in use: right, back and back-right on the right wall and its stacks, back-left on a neutral base 8″ away. 3. At 47.4 s back-left's confidence dropped and it was excluded. 4. The remaining three fit a spot 7″ north slightly better, where the right sensor's 16.9″ matches the face of the upper right-wall stack instead of reading 4″ short of the wall. 5. MCL jumped 7″ in 0.15 s and drifted to y ≈ 10. 6. The lift blocked the front sensor for 34% of the run (about 143 mm, size about 10), and MCL used 27 of those readings, 8 of them in a row, matched to an alliance base. All six replay seeds jump the same way | Confidence that drops at range; wall stacks; the lift occluder; contact with field elements |
| **1001** (12/3) | 1. From 12.9 s the robot sat still facing north at x ≈ 43.5. 2. Only right and back-right were usable, and both see the right wall, so nothing measured y. 3. The back sensor was disabled by the routine. The front faced a wall 65–80″ away and was out of range or at low confidence. The left got no return (a wall over 100″ away). Back-left read 74″ at confidence 6–9. 4. The estimate slid from y = 14.7 to 1.9 in 0.15 s, and the drive pose followed by 11″ in half a second. Eight seeds all jump, at 14.5–16 s | No return beyond about 2.6 m; low confidence at 1.9 m; correct sensor availability |
| **167** (11/30) | 1. At about 13.1 s, a few tenths of an inch of estimate difference flipped the wall-angle gate (decided once per tick from the estimate) on the back-left sensor. 2. The robot resampled with that reading in, bunching its particles at y ≈ 31.3 ± 1.4″. 3. Replays moved to y ≈ 26–27.5 within 0.2 s, but the robot had no particles there until a critical resample at 13.66 s. 4. It ran 4–10″ off for about 1.5 s | Incidence effects near the 40° gate; claw and pin in front of the back sensors (2–4″) |
| **128** (11/29) | The robot backed toward the centre at up to 74 in/s while turning about 70°. At the end, back-left, square to the left wall, put it at x = 16.6″; dead reckoning said 6.0″ and MCL 11.1″. MCL closed the gap within 0.5 s. Logs 136 and 152 show 8–9″ in the same move | Sideways slip of the right size (section 6) |
| **121** (11/29) | The robot was carried while MCL kept its old position. A third of all long wall readings come from this stretch | (Hand moves; nothing to model) |
| **110** (11/29) | The back sensor read a steady 183 mm for 69 s while the robot turned 69°: something carried, probably a pin. MCL used it | A carried-pin occluder |
| **1040** [vexsim doc] | A still robot's estimate jumped 10.6″ when the front-right sensor started reading 1.86 m (map: 1.27 m). Front-left read 0.64 m against the map's 1.47 m: something unmapped | Unmapped objects; far readings that come and go |

---

## 3. The robot and its MCL now (`1862a9e`)

**Hardware.**
- Six V5 distance sensors: front, back, left, right, back-left, back-right. The mounts are in `MclTracking.hpp` and already in vexsim's robot file.
- One vertical 2.75″ tracking wheel on the centre line, and **no sideways wheel**. The wheel size was checked: readings change 0.992 ± 0.002″ per inch of wheel travel.
- An IMU read through `ScaledIMU(6, 360, 354.343)`. The raw IMU's scale error is −1.5714%, which is `scale_error: -0.015714`. After that correction the heading is good to 0.06° per full turn (0.016% of net rotation, from 4,278 headings measured from wall pairs).

**Sensor heights.** The bench (11/29) measured the back, left and right sensors at **5.0″** and the front at **5.25″**.
- vexsim's `1239e_six_bar.yaml` has front 3.33″, back 3.03″, left and right 2.08″ and back-left/back-right 5.525″, taken from code comments.
- Heights decide which elements the beams pass over: alliance bases 3.25″, neutral bases 5.8″, the centre base 5″. So this matters.
- Back-left and back-right were not measured; ask the user.

**What MCL does with a reading.** These are the code paths a sensor model exercises:

| Step | Rule |
|---|---|
| Out of range | under 10 mm or over 2,000 mm |
| **New in `1862a9e`** | back sensor under 200 mm → skipped (the claw). Front sensor under 200 mm with object size < 25 → skipped (the lift). The routines no longer call `disableSens(BACK)` |
| Confidence | above 200 mm, confidence < 20 → skipped. Otherwise σ × 32/confidence |
| Exclusion lines | route-specific lines; a sensor whose centre ray crosses one within 100″ is skipped (keeps the partner and opponents out) |
| Wall-angle gate | a wall hit more than 40° from square-on (cos² < 0.5868) → skipped. Decided once per tick from the estimate's ray |
| Likelihood | Gaussian on reading minus the particle's ray distance. σ = 0.787″ below 200 mm, 5% of the distance above. Plus a floor of 0.20, so a miss costs 6× rather than everything. A reading more than 1″ longer than the particle's distance to a wall gets a floor of 0.05 instead: a sensor can't see through a wall |
| Lag compensation | each reading is compared from where the robot was 20 ms earlier |
| Loop | 25 ms ticks while the wheel moves more than 0.03″ per tick, 35 ms otherwise. It sleeps at least `MIN_PAUSE` = 15 ms |
| Particles | 2,048, sharing the IMU heading. Valid within ±(70.2 − 5)″ and within 14″ of odometry (`MAX_DIFF_SQR` 196) |
| Sync | LemLib's pose moves 35% (driving) or 17.3% (stopped) of the way to MCL's estimate each tick |
| Map | walls at ±70.2″, 8 wall stacks with their faces at ±67.4″, loaders, the centre pole, neutral bases, alliance bases (only once scored), and 12 pins and cups as 4″ crosses. Pins and cups drop out when the code marks them picked up |

**vexsim's port is from before the review.**
- `examples/pros_projects/1239e_six_bar` was copied at `e625439` (11/25). Its MCL still has `FAULT_TOLERANCE` 0.005, `DIST_RESAMPLE_VARIANCE` 1.5, `SENSOR_COUNT_SCALING` 0.1667 and `MAX_VELO_RESAMPLE` 100. It has no lag compensation, long-reading floor, dynamic loop or the new cuts.
- It also replaced the team's MCL log with vexsim's logger.

**Recommendations for the port.**
1. Re-port from `1862a9e` with the two minimal edits: `Timer` on `pros::micros()`, and MCL seeded from `VEXSIM_SEED`.
2. Keep the team's `mcl_log<N>.1239e` writer (Appendix A) next to vexsim's logger. Then simulated and real logs can be scored by the same code, as the review's 12/1 port did.

---

## 4. The distance sensor

### 4.1 Output conventions (measured)

| Situation | `get()` | `get_confidence()` | `get_object_size()` | `get_object_velocity()` |
|---|---|---|---|---|
| Nothing detected | 9999 | 0 | **−1** | 0 |
| 20–200 mm | the distance | **10** (94.6%); 11–17 (about 3%); 63 (1.2%) | varies (4.8) | m/s |
| Over 200 mm | the distance, up to about 2,611 | 0–63 | 0–400, or −1 on 19–23% of readings | m/s |

vexsim's bridge (`devices.cpp`) returns size 400 for any reading and 0 for none, and velocity always 0. The protocol line `d {port} {mm} {confidence}` (`bridge/program.py`) needs the size, and ideally the velocity, added.

### 4.2 Timing

**Measured.**
- A new sample arrives about every 36 ms, steadily (2.1). MCL reads whichever sample is latest.
- With a 30 ms loop the average sample is half a period old (18 ms) plus the sensor's own delay. That gives the 20–25 ms lag against the wheel and the 16 ms estimate lag.
- Object size updates on the same tick as distance: at least 80% of the change is there on that tick in 84% of clean target changes.

**Calibrated** (reference world, `w_refresh=36 w_refresh_jit=1 w_lat_mode=1 w_lat=4`):
- Each sensor has its own random initial phase.
- Each period is 36 ms ± a uniform 1 ms.
- A sample shows the scene as it was 4 ms before the sample is taken.
- This reproduces the robot's 16 ms estimate lag with the robot's own code.

**Change in vexsim.**
- Set the period to 36 ms (it must be a whole number of ms today) and add per-period jitter.
- Give each sensor a random phase; check whether the six currently sample in step.
- Lower `latency_ms` from 10 to about 4. As it stands, vexsim's readings are on average about 26 ms old against about 22 ms real.

**Why it matters.**
- The lag shifts the estimate back along the direction of travel: by 0.36″ at 21 in/s, 0.56″ at 37 in/s and 0.82″ at 57 in/s.
- The period against the loop decides how often MCL re-uses a sample it has already counted: 44% of ticks at a 20 ms loop, 31% at 25 ms, 17% at 30 ms, almost never at 35 ms. Re-counting makes the filter more aggressive. That is why the robot's loop runs 25 ms driving and 35 ms stopped.

### 4.3 Noise, bias and scale

**Measured.**
- **White noise is small:** about 2 mm standing still [vexsim doc], and ±3 mm on the bench.
- **Errors are mostly per-sensor bias.** Fits of `reading = a + b × distance` on bare walls are indicative only, because the poses come from MCL:

  | Sensor | Fit | At 48″ |
  |---|---|---|
  | Front | −0.65″ + 1.026 × d | +0.6″ |
  | Back | −0.37″ + 1.019 × d | +0.5″ |
  | Left (11/29) | +0.66″ + 0.954 × d | −1.6″ |
  | Left (11/30) | +1.42″ + 0.931 × d | −1.9″ |
  | Right | +0.45″ + 0.982 × d | −0.4″ |
  | Back-left | +0.16″ + 1.005 × d | +0.4″ |
  | Back-right | +0.10″ + 0.989 × d | −0.4″ |

- **Pairs of sensors on one wall disagree with the IMU by fixed angles:** +3.1° (left + back-left), −1.0° (back + back-left), −1.6° (back + back-right), +0.9° (right + back-right). The IMU would shift all four alike, so some sensors are off by about a degree in mounting or a few percent in scale.
- **Bench, 11/29:**
  - Moving the robot 12″ by tape grew the wall reading 12.70″ (back) and 12.79″ (front), about 6%. That could be tape error.
  - The front read 0.55″ shorter than the back at both distances.
- **Wall hits beyond 60″** (logs of 11/28): right +3.1″, front +5.3″, back-right −5.7″.

**Model.** Per sensor `i`: `reading = (1 + s_i) · true + o_i + N(0, σ)`, with σ ≈ max(1.5 mm, 0.3% of the distance).
- Take `s_i` and `o_i` from the fits above, or draw them per device: |s| of 2–5% and |o| up to about 0.6″.
- Optionally add a mounting-angle error of about 1° per sensor.
- vexsim's calibration session could fit all three per sensor.
- The reference world used 3% white noise (`w_noise_pct=0.03`) as a pessimistic stand-in for these biases. Don't copy that.

### 4.4 Range

**Measured.**
- Readings reach 2,611 mm (4.1).
- [vexsim doc]: walls read reliably to 2.25 m and increasingly not beyond.
- In log 1001 the left sensor returned nothing for 63% of the run while it faced a wall more than 100″ (2.54 m) away.
- Long readings come with low confidence: back-left read 74″ (1.88 m) at confidence 6–9 in log 1001.

**Calibrated.** The reference world also drops 3% of all readings at random (9999).

**Change.** Raise the maximum to about 2.6 m with a soft fall-off from 2.25 m. Make confidence fall with distance (4.7).

### 4.5 Incidence: glancing walls read short

**Measured.** Wall readings by the true angle between the beam and the wall's normal. These are logs 39 and 78–97, residual against MCL's estimate, recorded before the 40° gate existed:

| Incidence | Readings | Median residual | Robust sd | More than 3″ short |
|---|---|---|---|---|
| 0–20° | 22,204 | +0.16″ | 0.83″ | 14% |
| 20–40° | 18,436 | +0.00″ | 1.14″ | 15% |
| 40–50° | 2,304 | −0.43″ | 1.31″ | 20% |
| 50–60° | 2,900 | **−3.31″** | 5.54″ | **50%** |
| 60–90° | 2,426 | **−13.7″** | 0.80″ | **84%** |

The 14–15% at small angles is the baseline from unmapped things and pose error.

Logs 99–158 agree:
- 45–50°: median −0.43″, 58% within 1″.
- 50–55°: median −2.3″, 14% within 1″.
- Readings the 40° gate rejected: median −3.8″.

**The side sensors fail earlier.** The share of used wall readings more than 3″ off, by angle (11/29 / 11/30):

| Sensor | 0–35° | 35–45° | 45–50° |
|---|---|---|---|
| Left | 31% / 14% | 57% / 59% | 79% / 96% |
| Right | 17% / 5% | 67% / 27% | 81% / 29% |
| Back-left | 12% / 5% | 22% / 22% | 11% / 42% |
| Back-right | 12% / 3% | 9% / 23% | 7% / 40% |

**Far and glancing, the sensor reads nothing** [vexsim doc].
- At 1.5–2.0 m and more than 45° off square: 93% no reading at 45–60°, 58% at 60–75°.
- The back sensor missed 61 of its 67 such readings; the front sensors missed 3 of 11.

**Calibrated** (`w_obl=1`, plus the persistent grazing rule; Appendix B):
- At 35–50°, extra short readings at these probabilities, at 0.5–0.95 of the true distance:

  | Sensor | 35–45° | 45–50° |
  |---|---|---|
  | Front | 0 | 0.23 |
  | Back | 0 | 0.25 |
  | Left | 0.26 | 0.48 |
  | Right | 0.50 | 0.64 |
  | Back-left | 0.10 | 0 |
  | Back-right | 0 | 0 |

- Past 50°, the distance is scaled by 0.90 (50–60°) or 0.72 (over 60°).

**Hypothesis about the mechanism.** The near edge of a cone meets a glancing wall closer and more squarely than the centre does. A sensor that reports its strongest return would then read short.
- The edge's distance is `d·cos θ / cos(θ − α)`: 0.75 d at θ = 60° and α = 12°.
- With the beam fitted in 4.6 (Gaussian σ = 7°, return strength ∝ cos(incidence)/d³), the edge only wins past about 65°, later than the observed 50°.
- So either the beam's outer part is stronger than a Gaussian, or something else is at work, such as multipath or the detector's first-photon logic.
- Until a calibration sweep settles it, model this empirically. The table above is the target.

### 4.6 Beam shape

**Measured.**
- **The cone fit.** For 10,982 readings from logs 78–97 (with parked repeats removed), 41 sub-rays from −20° to +20° were cast from the smoothed logged pose. Four models were compared:

  | Readings | Centre ray: median error / within 2″ | Best cone model |
  |---|---|---|
  | Bare wall, nothing else within ±10° (4,656) | 0.61″ / 84% | about the same (blend 0.59″ / 82%) |
  | Pin or cup within ±12°, centre ray misses it (1,378) | 66.6″ / 18% | strongest return, about 16° beam: 3.8″ / 41% |
  | Centre ray on a pin or cup (414) | 15.7″ / 33% | strongest return: 2.0″ / 50% |
  | Centre ray on a wall stack (1,419) | 2.6″ / 42% | blend: 2.3″ / 46% |
  | Bases (362) | 5.3″ / 35% | strongest return: 3.7″ / 37% |

- **The fitted beam profile** is Gaussian, with return weight ∝ cos(incidence)/d³:
  - σ = 7° over all readings (FWHM 16°);
  - σ = 4° on clean walls alone;
  - σ = 8° on pins and cups alone.
- **How often a pin or cup is reported, by its angle off the axis.** f = 1 means the reading is at the pin, f = 0 means the background:

  | Angle off the axis | 0–0.5° | 0.5–2.5° | 2.5–4.5° | 4.5–6.5° | 6.5–8.5° | 8.5–12.5° | over 12.5° |
  |---|---|---|---|---|---|---|---|
  | f | 0.95 | 0.89 | 0.04 | 0.98 | 0.54 | 0.04 | 0.00 |

  The dip at 2.5–4.5° is unexplained. It is probably pin state or position errors in a few views.
- **Readings snap to one surface.** On the bench they stay within ±3 mm of the cup face, the pin or the wall, never between. So this is a dominant return, not an average. Taking the nearest point within ±12° is wrong for walls (+0.67″ bias).
- **The beam is narrow at 12″.** With a stack's middle cup removed, the reading was the wall, although both side cups were present.
- **Height matters.** At 24″ the cups are invisible but a pin seated in the middle cup is visible (5.2). Objects whose tops are near beam height drop out with distance.
- **Not official.** VEX publishes no beam angle. A VEX Forum user reports about ±12°.

**Calibrated.**
- A pin or cup whose near edge is within 8° of the axis replaces the centre-ray reading with probability 0.6 (`w_cone_deg=8 w_cone_p=0.6`).
- A robot within 10° does so with probability 0.8.

**Suggested implementation.** This is the "strongest return" model of the fit:
1. Cast K sub-rays across ±12° horizontally, plus a few elevations if heights are modelled.
2. Weight each by `profile(φ) × reflectivity × cos(incidence) / d^p`.
3. Put the sub-ray distances into 1.5″ bins.
4. Report the weighted mean distance of the heaviest bin.

Calibrate σ and p to three targets: the pin table above; a clean-wall bias of 0.2″ or less; and the bench stack table (5.2).

### 4.7 Confidence

**Measured** (logs 99–158; residual against MCL's estimate):

| Readings | Median error | Within 1″ | Within 2″ |
|---|---|---|---|
| Confidence 63, bare wall | +0.02″ | 71% | 84% |
| Confidence 40–62, all targets | −0.27″ | 24% | 40% |
| Confidence 20–39, all targets | −0.76″ | 16% | 28% |
| Confidence < 20 (the robot rejects these) | −23.2″ | 10% | 16% |

- **P(confidence bucket | map distance, error class).** This is `CONF_TABLE` in Appendix B: distance bins of 10″ from 0 to over 60″, error ≤ 1″ / 1–3″ / over 3″, buckets 63 / 40–62 / 20–39 / 10–19 / 0–9.
  - Clean readings (error ≤ 1″) get 63 with probability 0.96 at 10–20″, 0.61 at 40–50″, 0.49 at 50–60″ and 0.21 beyond.
  - Readings more than 3″ off get 63 with probability 0.78, 0.25, 0.17 and 0.12 at the same distances.
- **Confidence can't catch everything.** 22% of confidence-63 readings were also more than 3″ off. By what the beam hits:
  - bare wall 55% (78% of these read short);
  - stacks 22%;
  - loaders and alliance bases 17% (long, by a median of 4″ and 17″);
  - pins, cups and neutral bases the rest.
- **The left sensor** has the most low-confidence rejects: 22%.

**Calibrated** (`w_conf_model=1 w_conf_corrupt=1`):
1. Draw confidence from `CONF_TABLE` given the map distance and the reading's error.
2. Then add gross errors per bucket: 10% at 63, 28% at 40–62, 33% at 20–39, 36% at 10–19, 54% at 0–9. Three in four of these are short (0.15–0.85 of the distance); the rest are 3–30″ long.
3. Each bucket is then as often more than 3″ off as in the logs.

**Change.** vexsim's linear model (63 − `confidence_per_m` × (d − 0.2 m) − `confidence_per_deg` × angle) captures the trend with distance, but not the key property: **wrong readings get lower confidence**, and some confidence-63 readings are still wrong.
1. Decide first whether a reading is clean or a gross error (4.5, 5.4, 5.5).
2. Then draw its confidence from the table, or from a parametric fit of it.
3. Keep confidence at 10 for readings of 200 mm or less.

The table has no angle term. vexsim's calibration fit of `confidence_per_deg` can supply one.

### 4.8 Object size

**Measured** (logs 99–158). A reading counts toward a target only when the beam's centre is on it and the reading matches its distance.

| Target | Readings | Median size | 10th–90th percentile |
|---|---|---|---|
| Wall | 27,429 | 89 | 71–108 |
| Something unmapped in front of a wall (reads 3″+ short) | 2,848 | 70 | 6–87 |
| Wall stack | 3,152 | 58 | 33–82 |
| Match loader | 407 | 49 | 18–95 |
| Pin or cup | 558 | 37 | none–57 |
| Alliance base | 969 | 20 | none–54 |

**It behaves like returned light, not like the share of the view.**
- **By angle:** a wall reads 97 square-on, 87 at 15–30°, 76 at 30–45° and 71 at 45–55°.
- **By sensor:** on the same walls (16–36″, under 30°) the medians run from 86 (back) to 112 (front).
- **By distance:** a wall reads 85 below 200 mm and 107 at 36–48″.

**No size (−1).**
- 74% of readings below confidence 20 have no size, against 2.4% at confidence 63.
- Only 17% of no-size readings match the map within 2″.

**At 200 mm or less**, the median size per sensor is:

| Sensor | Front | Back | Left | Right | Back-left | Back-right |
|---|---|---|---|---|---|---|
| Median size | 97 (10th percentile 11: the lift) | 49 | −1 (mostly no size) | 88 | 73 | 67 |

**Model.** `size = gain_sensor × reflectivity_target × g(incidence) × h(distance)`, set to −1 when the return is weak (tie that to low confidence). Calibrate it to the tables. The self-occluders have their own signatures (5.5).

### 4.9 Motion

**Measured.**
- **Fast turns make readings worse.** 22% of bare-wall readings are more than 3″ off above 200°/s, against 6.5% at 10–40°/s.
  - On slanted walls the right sensor is 18% bad under 20°/s and 57% over 60°/s.
  - The left sensor is 52% bad whether it turns or not.
- **The estimate wanders while turning.** It moves 1.4–1.8″ per 0.3 s against odometry, against 0.06″ standing still. This is either real sliding (section 6) or bad readings as the beams sweep.
- [vexsim doc]: in log 1023, a 350°/s turn with readings up to 40 ms old collapsed the filter.

**Hypothesis.** The sensor integrates over part of its 36 ms cycle while the beam sweeps. Model this as an effective cone widened by ω × (integration window) during rotation, or as the dominant return over a few sub-sample times.

### 4.10 A pipeline for `DistanceDevice.measure()`

1. **Sample time.** Use the 36 ± 1 ms cadence at the sensor's own phase. The scene is taken 4 ms before the sample (4.2).
2. **Beam.** Cast sub-rays across the cone, honouring heights, and pick the dominant return (4.6). Keep its distance, incidence and target type.
3. **Incidence.** Add the per-sensor short readings at 35–50°, the shortening past 50°, and the far-and-glancing miss (4.5).
4. **Things not on the map.** Apply occlusion episodes, clutter, mechanism occluders and other robots (5.4, 5.5). These replace the distance with a shorter one, or the occluder's own.
5. **Bias and noise** (4.3).
6. **Range.** Over about 2,611 mm, or a weak return, gives 9999 / confidence 0 / size −1. Add a random drop-out of about 3% (calibrated).
7. **Confidence**, given the distance and whether steps 3–4 corrupted the reading (4.7). At 200 mm or less it is 10.
8. **Object size** (4.8).
9. **Publish** after the latency. Pass size and velocity through the bridge.

Keep each stage switchable, with today's behaviour as the default, so old runs stay reproducible. Then compare the defaults against the targets in section 2.

---

## 5. The field as the sensors see it

### 5.1 Map and reality, element by element

| Element | Team's map (`MclTracking.hpp`) | What the readings show (measured) | Reference world | vexsim six-bar field |
|---|---|---|---|---|
| Walls | ±70.2″ (measured on their field) | Confidence-63 median +0.02″. [vexsim doc]: within about 20 mm to 2 m | as mapped | as mapped |
| Wall stacks (8) | Face 2.8″ off the wall (±67.4), 11″ wide, at (±23.5, ±70.2) and (±70.2, ±23.5) | 5.2 | face at 67.4 | **missing** |
| Scored alliance bases | 5″ box, present once scored | +2.45″ to +3.0″ long. The mapped box explains 35% of readings aimed at it, the wall behind 7% | 4″ box, seen 40% of the time (the beam passes over 60%) | 5″ box, 3.25″ tall, always present |
| Match loaders | 4 × 4″ at the side walls | +2.2″ long (11/29); 75% of readings aimed at them wrong (11/30). Something sits about 7″ in front of the bottom-right loader, near (65, −50). The right sensor reads 2.6″ short toward the top-right loader. Back-right reads −12.6″ while backing into a loader in skills | as mapped | 3.7 × 4″ |
| Pins and cups (12) | 4″ crosses | Reliable pins read 0.4–1.3″ long when centred. The back sensor read 7″ past the pin at (0, 23.5) from about 43″. Visible off the axis as in 4.6. Their state changes: picked up, carried, moved by the partner | circles of 1″ radius, removed when the code marks them picked up | 4″ circles, always present (grabbed ones stay) |
| Neutral bases | 5″ boxes, every sensor | Rays expecting one 56–74″ away read about 21″ (about 1% of readings): a nearer object caught at long range | as mapped | 5″ boxes, 5.8″ tall |
| Centre | Pole of 1.59″ radius; the low base is invisible to every sensor | | pole | pole and a 5.6″ base, 5″ tall |

### 5.2 Wall stacks

**Bench, 11/29.** The beam was square to the wall, each value a single reading (±3 mm), in mm. The columns:
- **Full:** the full stack.
- **No pin:** the pin removed from the middle cup.
- **No middle cup:** the middle cup and its pin removed.
- **No cups:** all three cups removed.

| Placement | Full | No pin | No middle cup | No cups |
|---|---|---|---|---|
| Back sensor, 24″ | 558 | 627 | 623 | 624 |
| Back sensor, 12″ | 223 | 223 | 303 | 301 |
| Front sensor, 12″ | 210 | 205 | 287 | 287 |
| Front sensor, 24″ | 547 | 612 | 612 | 612 |

- **At 12″** the cup face reads 3.0–3.2″ in front of the wall, which is the map's face. The pin doesn't matter.
- **At 24″** the cups are invisible: the sensor reads the wall unless the middle cup holds a pin, which reads 2.6″ in front of the wall.

**Logs.**
- Readings form one broad hump 1–1.5″ behind the face: 21% at the face (within 1″), 10% at the wall, the rest between.
- At 18–36″ they read +0.7″ against the 67.4 face.
- At close range the left sensor reads the wall (+3.7″), and so does back-left (+5.2″). The left sensor almost never reads a face (3%). Its mount, by tilt or height, is suspect.

**Candidate model** (from the bench, not yet simulated):
- A stack is visible up to a cutoff somewhere between 12″ and 24″.
- Beyond it, it reads at the pin's depth if the middle cup holds a pin, and at the wall if not.
- This needs the stacks' pin state, and ideally the cup and pin heights against each sensor's height.

**Why it matters.** In the reference world, the lost-track rate depends on how deep the stacks effectively read (tune / holdout paths):

| Effective depth behind the mapped face | 1.0″ | 1.5″ | 2.0″ | 2.5″ | 3.0″ (invisible) |
|---|---|---|---|---|---|
| Lost track | 6.4 / 5.5% | 3.9 / 8.2% | 4.2 / 16.4% | 6.2 / 8.2% | 13.3 / 23.0% |

**Add them to the field.** The review's 12/1 port added them as non-solid rectangles 11 × 2.8″ at (±23.5, ±68.8) and (±68.8, ±23.5). Give them heights and a per-stack pin state.

### 5.3 Element state

Grabbed pins leave with the robot, and scored bases appear. The reference world takes both from the robot code's own calls: the logged pin and base masks (Appendix A).

vexsim can't grab pins. Until it can, hook the code's `setPinAndCupDisability` and scored-base calls, or read the masks, to remove and add field elements. Keeping a grabbed pin where it stood shows the sensors something that isn't there.

### 5.4 Things not on the map

**Measured.**
- **Used wall readings** (106,119): 13.9% are more than 3″ short and 3.5% more than 3″ long. Long readings beyond a wall are 4–6 times rarer than short ones once log 121 (carried) is left out. The side sensors have the most long ones: right 5.4%, left 4.3%, back-left 3.6%, front and back-right under 0.5%.
- **By sensor:** 17–18% of square-on wall readings from the left and right sensors are more than 3″ off, against 3% for the front (11/29).
- **11/28 logs:** 51% of the left sensor's readings were more than 3″ short (median −4.2″).
- **Fixed spots:**
  - along the right wall, from y ≈ 36 to the top corner;
  - about 7″ in front of the bottom-right loader.
- **The middle of the field reads badly even with no robots there.** On the practice runs, readings that the left-route exclusion lines switched off were more than 3″ off in 69% of cases (return from beyond the lines) and 89% (return before them).
- **[vexsim doc]:**
  - 4.3% of readings at 0.3–2 m were more than 150 mm short in well-localized updates.
  - At the start of logs 1026 and 1040, the right sensor read 0.42 m: something stood 16.6″ from it along the +x wall.
- **No log has other robots on the field.** Match conditions are unmeasured.

**Calibrated** (Appendix B):
- **Persistent occlusion episodes** per sensor. The stationary probability of being in one is front 0.12, back 0.06, left 0.40, right 0.05, back-left 0.12, back-right 0.15. An episode lasts a mean of 30 samples (about 1 s), and its reading is 0.15–0.95 of the true distance.
- **Match-like world**, added on top:
  - readings whose true centre ray crosses the left route's exclusion lines read 0.2–0.95 short with probability 0.75;
  - three parked 15″ robots (7.5″ radius) at (18, 44), (14, −36) and (−8, 0), able to capture a beam within 10° with probability 0.8;
  - scored alliance bases seen 40% of the time;
  - the front sensor's blocked readings copied from the logs.
- **What that world produces on the left5pin paths:**
  - Of all in-range readings: wall 27%, mapped object 16%, not on the map 56%, glancing short wall 1%.
  - The robot code uses 70%, 54%, 20% and 83% of those, respectively.
  - It averages 2.22 sensors per tick and has no usable sensor on 1.3% of ticks.

**Suggested.**
- Persistent per-sensor occlusion episodes.
- Clutter objects placed in the field config.
- Other robots as obstacles, parked or on scripted paths, and able to push.
- People at the field edge, as low-probability short readings near the walls.

### 5.5 The robot's own mechanisms

**Measured.** Shares are of all ticks in a run. Object sizes come from the logs.

| Occluder | Sensor | Distance | Object size | How often |
|---|---|---|---|---|
| Lift, raised | front | 120–149 mm | **10–12** (real targets that close: 93–100) | 27% of all ticks on 11/30 (30–50% of each complete run); 22% on 12/3 (34% of log 1018, 2% of 1001); almost never on 11/29 |
| Claw | back | 15–120 mm; the team sees it at about 5″ (127 mm) | **0–2 or −1** | 3% of ticks on 11/29, 7% on 11/30 |
| Carried pin | back | 183 mm, steady for 69 s while turning (log 110); 239 mm at confidence 63 at the end of 1001, unconfirmed | | rare |

**The robot now rejects both.**
- Back under 200 mm is skipped.
- Front under 200 mm with size < 25 is skipped. That catches about 90% of lift readings and under 1% of real ones.

So vexsim needs these occluders, with the right size and confidence (10 below 200 mm), to exercise those rules.

**Suggested.** Attach occluder shapes to mechanisms:
- the lift over its raised range blocks the front sensor at 130–145 mm, size about 11;
- the claw, by its state and the lift's height, blocks the back sensor at 15–130 mm, size 0–2.

The logs don't record lift or claw position, so set the ranges with the team (`LIFT_HEIGHTS` in their code) or from the routine's `setLift` calls.

---

## 6. Odometry and the IMU

- **No sideways wheel.** `predict()` assumes the robot never slides.
  - **Fast curves do slide:** 10″ in log 128 and 8–9″ in logs 136 and 152 (2.3).
  - **Turns in place are unsettled.** Over 812 turns, MCL ends a median 2.4″ from dead reckoning. A fixed offset of the turning centre doesn't explain it: the fit differs by turn direction. A spin test is planned.
  - vexsim's wheel model should produce sideways slip of this size in the log-128 manoeuvre once the robot is calibrated.
- **vexsim's six-bar robot is uncalibrated** (12/1 study). Mass, footprint, wheel layout and motor gearing are "assumed".
  - In left5pin's open-loop opening it turns 2–3 times faster than the real robot.
  - Through the rest of the route its path is a median 3.4″ from the real runs, which are 1.9″ from each other.
  - It can't touch pins or bases. In log 1018 the robot apparently stopped against something.
- **IMU:** raw scale error −1.5714%, as in section 3. The reference world used a pessimistic 0.5° offset, 0.2% scale and 1°/min drift.
- **Odometry in the reference world:** wheel scale ±1.5% (sign by seed) and 0.01″ of noise per tick.
- **Placement:** the routes assume y = 6.75 at the start. Every real run settles at y = 6.2–6.4 within 0.5 s, so the hand placement is about 0.4″ off.
- **Pushes:** to test recovery, the reference world shoves the robot 4″ sideways four times per run, unnoticed by the odometry. With the code of 12/2, MCL gets back to within about 1″ in 0.5–0.9 s, and the drive pose in 0.55–1.0 s, depending on the path set.

---

## 7. Robot-code timing on the brain

**Measured.**

| Logs | Particles | MCL compute per tick (median / max) | Loop period (median / p90 / max) |
|---|---|---|---|
| 99–158 (11/29), 30 ms loop | 1,024 | 1.8–5.2 / 5.0–14.9 ms | 29.0–30.0 / 30.2–32.0 / 32.7–38.0 ms |
| 160–169 (11/30), 30 ms loop | 2,048 | 3.6–6.5 / 8.7–20.3 ms | 29.0–30.0 / 31.2–33.1 / 34.8–44.5 ms |
| 1001 (mostly still), 25/35 ms loop | 2,048 | 3.3 / 12.0 ms | 34.0 / 35.2 / 39.2 ms |
| 1018, 25/35 ms loop | 2,048 | 5.0 / 14.3 ms | 27.0 / 35.4 / 42.2 ms |

- **Overruns.** The loop sleeps max(15 ms, tick − elapsed). It overruns once compute exceeds the tick minus 15 ms: 10 ms at the 25 ms tick.
- **Older code** (before ray culling, before 11/29) overran 30 ms on 53% of ticks. [vexsim doc]: log 1023 ran at 40–60 ms.
- **The review's MSVC `/O2` build** of the filter needed about 1/64 of the brain's time per tick (a fit of 50–73× per log, 11/29).

**Suggested.** Charge the MCL task its compute time: either draw from the measured distribution for the particle count, or use host time × a calibrated factor. Then the loop period, the age of readings and the drive pose's update rate behave as on the brain. [vexsim doc] already names this as missing.

---

## 8. Validation method, and traps the review fell into

**Compare like with like.**
- On simulated logs, compute residual metrics against the **simulated MCL's estimate**, not the truth, with the same filters and the same de-duplication of parked repeats as on the real logs.
- Separately, use the truth to see what those metrics miss.

**Metrics that need no ground truth**, and work on both real and simulated logs:
- estimate lag against odometry. It depends on the window: 300 ms windows give 16 ms, 150 ms give 8 ms, 450 ms give 20 ms;
- jitter against dead reckoning;
- two-seed disagreement;
- sensors used per tick;
- the share of used readings more than 3″ off.

**One yardstick is biased.** The residual of confidence-63 wall readings rewards strict filters by construction: they lean on exactly those readings.
- It made confidence thresholds of 30–40 look better on real logs. In simulation against the truth they were worse.
- It also made walls-only rules look 0.05″ better on real logs, while they were worse in simulation.
- Don't tune on it.

**Seeds.**
- Pair seeds across the settings you compare.
- Use 256 or more seeds per comparison. Single batches of 128 scatter by about ±0.1 in Jc, because a few lost runs dominate.

**Log traps.**
- **The clock.** The MCL log's time starts when MCL starts, about 2 s after vexsim's telemetry. The 12/1 port aligned them by matching LemLib's pose, which both record. Without that, MCL looked 18″ off from its first tick.
- **Log numbers repeat** after the SD card is cleared. [vexsim doc]'s 1023–1040 (October, old format) are not the same files as today's 1001 and 1018. Identify a log by its date and contents.
- **No code version in the log.** Logs 163–167 ran a version of left5pin that was never committed.
- **Pose timing.** Logs from code before `22d5630` (11/28) log the pose one tick late, which [vexsim doc] describes. Logs 39 and 78 on log this tick's posterior. The review's parser tells the two apart by comparing each block's sensor origins with its pose.

**Code settings each exact log needs for a replay:**

| Logs | Settings |
|---|---|
| 99–110 | 1,024 particles, sync 0.15, 30 ms loop, stack faces at **68.0** |
| 113–158 | as above, stack faces at **67.4** |
| 160–169 | 2,048 particles, particles valid to ±(70.2 − 6), the 11/30 left-route exclusion lines |
| 1001, 1018 | the code of section 3 without the two new cuts: the back sensor disabled by the routine, lag compensation 20 ms, long-reading floor 0.05 beyond 1″, 25/35 ms loop, sync 0.35/0.173, particles valid to ±(70.2 − 5) |

**What the reference world can't do.**
- Its truth is the smoothed MCL track. A slide that MCL caught late appears there as a slower slide.
- Its robot never reacts to its own estimate, so the effect of localization on the path is missing. That is exactly what vexsim adds.

---

## 9. Data

**Where it is.** On the team's PC: `D:/Python Projects/RCL Visualizer/mcl_log<N>.1239e`.
- Exact logs: 99–169 (36) and 1001, 1018. They are 0.1–0.45 MB each, about 12 MB in all.
- Logs 1–97 use older formats and are less useful.

**Ask the user for:**
- all 38 exact logs, for statistics;
- or at least the episode logs: 128, 121, 110, 167, 1001 and 1018, plus the left5pin runs 161, 163, 164, 165 and 167.

They are in neither repo. Whether to commit them to vexsim (say under `data/1239e_logs/`) is the user's decision.

**Parser.** The format is in Appendix A. vexsim's `frontend/src/mcllog.ts` reads the older 4-field sensor lines; it needs the 8-field sensor lines and the 24-field stats line. The review's Python parser (`mcl_review/tools/inventory.py`, `parse()`) is about 30 lines, and the user can share it.

---

## 10. Open questions (nobody has measured these)

- The beam's vertical profile; the heights of cups, pins and bases; the left sensor's tilt; the back-left and back-right heights.
- The spin test: slip in turns, and each sensor's offset against the others.
- Matches: other robots, and people at the field edge.
- Lift and claw positions aren't in the log. Adding them to the stats line was proposed.
- Whether a carried pin reads above 200 mm on the back sensor at some lift height.
- On the real logs, readings of map objects look somewhat less reliable than in the reference world. So the reference world may still be kind to objects.
- What stopped the robot in log 1018 at 46.0 s.
- The physics of the glancing-angle short readings (4.5).

---

## Appendix A: the exact log format (11/29 afternoon on)

One block per MCL tick, comma-separated, written by `MclTracking::logMcl()` through an async queue:

| Lines | Content |
|---|---|
| 6 sensor lines | Order: front, back, left, right, back-left, back-right. Fields: mm, sensor x, sensor y (in, field frame), ray angle (standard radians, counter-clockwise from +x), confidence, object size (−1 to 400), object velocity (m/s), status. Status codes: 0 used, 1 disabled, 2 out of range (in `1862a9e` also the claw and lift cuts), 3 low confidence, 4 exclusion line, 5 wall-angle gate |
| `LOG_AMOUNT` particle lines (now 1) | x, y |
| Time line | seconds since MCL started |
| Pose line | MCL x, y (in), θ (standard radians) |
| Stats line (24 values) | 1–2: std x, std y of the cloud. 3–5: chassis (LemLib) x, y, θ in VEX degrees (clockwise from +y), after this tick's sync. 6–8: chassis speed x, y (in/s), θ (deg/s). 9–11: d_vert, d_horiz (in) and d_theta (rad) as `predict()` applied them. 12–14: vertical and horizontal wheel (cumulative degrees), IMU heading (standard radians). 15–18: ESS (NaN after a collapse), resampled (0/1), collapsed (0/1), particles that passed the gates. 19–21: the sync proportion in effect, disabled pins and cups (12-bit mask), scored alliance bases (4-bit mask). 22–24: `set_pose()` count, marker (`setLogMarker`), compute time so far this tick (ms) |

**Field frame.** Inches from the field centre. MCL's θ is standard (counter-clockwise from +x); LemLib's is VEX degrees (90° in LemLib is 0 in vexsim).

**Older formats.**
- Before 11/29: 4-field sensor lines.
- 11/29 morning: 5 fields (confidence added).
- Before 11/29 afternoon: a 2-value stats line.
- Before `22d5630`: the pose was one tick stale.

**Robot frame of the sensor mounts:** x forward, y left. They are the same in vexsim's robot file.

| Sensor | x (in) | y (in) | Pointing (rad) |
|---|---|---|---|
| Front | 2.754921 | 6.500079 | 0 |
| Back | −5.374094 | −4.756890 | π |
| Left | 0.289449 | 6.759719 | π/2 |
| Right | 0.289449 | −6.759720 | 3π/2 |
| Back-left | −5.833577 | 6.104867 | 3π/4 |
| Back-right | −5.833577 | −6.104868 | 5π/4 |

## Appendix B: the reference world, verbatim from `mcl_tune.cpp`

**Which settings make which world.**
- **"Real" world** (the old tune and holdout paths): `w_conf_model=1 w_cone_deg=8 w_cone_p=0.6 w_stack_face=67.4 w_conf_corrupt=1 w_obl=1`.
- **"Match-like" world** (left5pin): the real world plus `w_block_from_log=1 w_alli_see=0.4 w_robots=1 w_iso_mess=0.75`.
- **Both** add the sensor timing `w_lat_mode=1 w_lat=4 w_refresh=36 w_refresh_jit=1`, and every other `WorldP` field at its default.

**Geometry.** It is the team's map from `MclTracking.hpp`:
- `true_stacks` uses the true face (`w_stack_face`);
- pins are circles of radius `pin_r`;
- scored alliance bases are boxes of half-size `alli_half`;
- `LEFT_OBS2` is the 11/30 left route's exclusion lines.

**World parameters (defaults; the world settings above override them), the per-sensor wall fits (`w_sb`), the parked robots.**

```cpp
struct WorldP {
    int   persist = 1;           // persistent occlusion episodes + deterministic grazing shortening
    float imu_off = 0.5f, imu_scale = 0.002f, imu_drift = 1.0f;   // deg, fraction, deg/min
    float odo_scale = 0.015f, odo_noise = 0.01f;                   // fraction (sign alternates by seed), in/tick
    float refresh = 35.0f, refresh_jit = 5.0f;                     // sensor sample period (ms)
    float conf = 50.0f;          // confidence reported for readings > 200 mm (not logged on the robot)
    float noise_pct = 0.03f;     // reading noise beyond 8"
    float stack_face = 68.5f, pin_r = 1.0f, alli_half = 2.0f;
    float p_short[6] = {0.12f, 0.06f, 0.40f, 0.05f, 0.12f, 0.15f};
    float cone_deg = 0.0f;       // > 0: pins/cups whose near edge is within this angle of the axis can be reported
    float cone_p = 1.0f;         //      ...with this probability (instead of what the centre ray hits)
    int   stack_spread = 0;      // 1: stack readings land at the face 25%, the wall 10%, uniformly between 65%
    int   conf_model = 0;        // 0: every reading > 200 mm gets confidence `conf`; 1: empirical model from logs 99-158
    int   conf_corrupt = 0;      // 1 (with conf_model 1): extra gross errors so each confidence bucket is as bad as in the logs
    int   block_from_log = 0;    // 1: copy the log's blocked readings (<= 160 mm while the true map distance is > 12")
    float alli_see = 1.0f;       // chance a beam aimed at a scored alliance base returns the box; otherwise what's behind it
    int   obl = 0;               // 1: extra short readings on walls hit 35-50 deg from square-on, per sensor, as logs 99-169 show
    int   robots = 0;            // 1: three parked 15" robots inside the left-auton excluded area, near its edge
    float robot_cone = 10.0f;    //    a robot whose near edge is within this angle of a sensor's axis can be what it reports
    float robot_p = 0.8f;        //    ...with this probability
    float iso_mess = 0.0f;       // > 0: a reading whose true centre ray crosses the left-auton exclusion lines reads short with
                                 //      this probability (11/30 practice logs: 69-89% of those readings were > 3" off)
    float kick = 0.0f;           // > 0: pushes: kick_n times per run the robot is shoved this many inches sideways and
    int   kick_n = 4;            //      nothing on board notices (particles and chassis stay where they were)
    float lat = 0.0f;            // sensor lag (ms): a new sample shows the scene this long before the tick that first uses it
    int   lat_mode = 0;          // 1: ...before the moment the sample was taken instead (so the 0-30 ms wait for the next
                                 //    MCL tick comes on top, as on the robot)
    int   sb = 0;                // 1: each sensor reads a + b * distance (fits on bare walls, logs 99-158); 2: left sensor only
};
static WorldP W;
// per-sensor wall fits from LOGS_1129_PM.md: reading = a + b * distance (front, back, left, right, backL, backR)
static const float SB_A[6] = {-0.65f, -0.37f, 0.66f, 0.45f, 0.16f, 0.10f};
static const float SB_B[6] = {1.026f, 1.019f, 0.954f, 0.982f, 1.005f, 0.989f};
static const float ROBOT_C[3][2] = {{18.0f, 44.0f}, {14.0f, -36.0f}, {-8.0f, 0.0f}};   // w_robots centres, radius 7.5"
```

**Fixed geometry: the team's map, the element centres, how stacks are built from a face position.**

```cpp
// ------------------------------------------------------------------ fixed geometry (MclTracking.hpp)
constexpr float FIELD_HALF = 70.2f;
constexpr float MM2IN = 0.039370078740157f;
constexpr int SENSORS = 6;
static const Line_ walls[4] = {
    {{-70.2f,-70.2f},{70.2f,-70.2f}}, {{70.2f,-70.2f},{70.2f,70.2f}},
    {{70.2f,70.2f},{-70.2f,70.2f}}, {{-70.2f,70.2f},{-70.2f,-70.2f}}};
static const Line_ match_loaders[12] = {
    {{70.5f,56.75f},{66.5f,56.75f}}, {{66.5f,56.75f},{66.5f,60.75f}}, {{66.5f,60.75f},{70.5f,60.75f}},
    {{-70.5f,56.75f},{-66.5f,56.75f}}, {{-66.5f,56.75f},{-66.5f,60.75f}}, {{-66.5f,60.75f},{-70.5f,60.75f}},
    {{-70.5f,-56.75f},{-66.5f,-56.75f}}, {{-66.5f,-56.75f},{-66.5f,-60.75f}}, {{-66.5f,-60.75f},{-70.5f,-60.75f}},
    {{70.5f,-56.75f},{66.5f,-56.75f}}, {{66.5f,-56.75f},{66.5f,-60.75f}}, {{66.5f,-60.75f},{70.5f,-60.75f}}};
static Line_ wall_stacks[24], true_stacks[24];
static const Circle high_center_base = {0.0f, 0.0f, 1.5937075f};
static Line_ neutral_bases[16], alliance_bases[16], pins_and_cups[24];
static const Pose sensor_mounts[SENSORS] = {
    {2.754921f, 6.500079f, 0.0f}, {-5.374094f, -4.756890f, PI_F},
    {0.289449f, 6.759719f, PI_F / 2}, {0.289449f, -6.759720f, PI_F * 3 / 2},
    {-5.833577f, 6.104867f, PI_F * 3 / 4}, {-5.833577f, -6.104868f, PI_F * 5 / 4}};
static const float PIN_C[12][2] = {{-47.5f,47.5f},{-23.5f,23.5f},{47.5f,47.5f},{23.5f,23.5f},{-47.5f,-47.5f},
    {-23.5f,-23.5f},{47.5f,-47.5f},{23.5f,-23.5f},{0,23.5f},{0,-23.5f},{23.5f,0},{-23.5f,0}};
static const float ALLI_C[4][2] = {{-47,-23.5f},{-23.5f,-47},{47,23.5f},{23.5f,47}};
static const float NEUT_C[4][2] = {{-47,23.5f},{-23.5f,47},{47,-23.5f},{23.5f,-47}};

static void box(Line_* o, float cx, float cy, float h) {
    o[0] = {{cx+h,cy+h},{cx+h,cy-h}}; o[1] = {{cx+h,cy-h},{cx-h,cy-h}};
    o[2] = {{cx-h,cy-h},{cx-h,cy+h}}; o[3] = {{cx-h,cy+h},{cx+h,cy+h}};
}
static void stacks(Line_* o, float F) {
    const float Wl = 72.0f; int i = 0;
    auto three = [&](bool horiz, float sgn, float a, float b) {
        if (horiz) { o[i++] = {{a, sgn*Wl},{a, sgn*F}}; o[i++] = {{a, sgn*F},{b, sgn*F}}; o[i++] = {{b, sgn*F},{b, sgn*Wl}}; }
        else       { o[i++] = {{sgn*Wl, a},{sgn*F, a}}; o[i++] = {{sgn*F, a},{sgn*F, b}}; o[i++] = {{sgn*F, b},{sgn*Wl, b}}; }
    };
    three(true, 1, -29, -18); three(true, 1, 29, 18); three(true, -1, -29, -18); three(true, -1, 29, 18);
    three(false, -1, 29, 18); three(false, -1, -29, -18); three(false, 1, 29, 18); three(false, 1, -29, -18);
}
static void init_map() {
    stacks(wall_stacks, P.map_stack_face); stacks(true_stacks, W.stack_face);
    for (int b = 0; b < 4; b++) box(&neutral_bases[b*4], NEUT_C[b][0], NEUT_C[b][1], 2.5f);
    for (int b = 0; b < 4; b++) box(&alliance_bases[b*4], ALLI_C[b][0], ALLI_C[b][1], 2.5f);
    for (int p = 0; p < 12; p++) {
        float cx = PIN_C[p][0], cy = PIN_C[p][1];
        pins_and_cups[p*2] = {{cx-2,cy},{cx+2,cy}}; pins_and_cups[p*2+1] = {{cx,cy-2},{cx,cy+2}};
    }
```

**The 11/30 left route's exclusion lines (`w_iso_mess` uses them at the true pose).**

```cpp
static const std::vector<Line_> LEFT_OBS2 = {{{-72,72},{30,-30}}, {{30,30},{-72,-72}}, {{30,-30},{30,-72}}, {{30,30},{30,72}},
                                             {{-72,72},{30,72}}, {{-72,72},{-72,-72}}, {{-72,-72},{30,-72}}};
```

**What the centre ray hits, the empirical confidence model, and one synthetic reading.**

```cpp
static float true_trace(Coord s, float c, float sn, const MapState& ms, int& wall_idx) {
    const float R = 150.0f; float d = R; wall_idx = -1; float ds = R, da = R;
    d = std::min(d, intersect_circle(s, high_center_base, R, c, sn));
    for (auto& l : neutral_bases) d = std::min(d, intersect_line(s, l, R, c, sn));
    Line_ bx[4];
    for (int b = 0; b < 4; b++) if (ms.scored[b]) { box(bx, ALLI_C[b][0], ALLI_C[b][1], W.alli_half); for (auto& l : bx) da = std::min(da, intersect_line(s, l, R, c, sn)); }
    for (auto& l : true_stacks) ds = std::min(ds, intersect_line(s, l, R, c, sn));
    d = std::min(d, ds);
    for (int p = 0; p < 12; p++) if (!ms.pin_off[p]) d = std::min(d, intersect_circle(s, {PIN_C[p][0], PIN_C[p][1], W.pin_r}, R, c, sn));
    for (auto& l : match_loaders) d = std::min(d, intersect_line(s, l, R, c, sn));
    float dr = R;
    if (W.robots) for (auto& r : ROBOT_C) dr = std::min(dr, intersect_circle(s, {r[0], r[1], 7.5f}, R, c, sn));
    d = std::min(d, dr);
    float d0 = d; d = std::min(d, da);   // d0: everything except the alliance bases
    float dw = 400.0f; int wi = -1;
    for (int q = 0; q < 4; q++) { float t = intersect_line(s, walls[q], 400.0f, c, sn); if (t < dw) { dw = t; wi = q; } }
    g_true_alli = (da < R && da == d && d < dw);
    g_true_behind = std::min(d0, dw); g_true_behind_wi = dw < d0 ? wi : -1;
    g_true_stack = (ds < R && ds == d && d < dw); g_true_wall_d = dw;
    g_true_robot = (dr < R && dr == d && d < dw); g_true_behind_robot = (dr < R && dr == d0 && d0 < dw);
    if (dw < d) { wall_idx = wi; return dw; }
    return d;
}
struct SensorState { bool occ = false; float occ_f = 1; double next_sample = -1; int held = 9999; int held_conf = 50; bool blocked = false; int src = 0; };

// Empirical confidence model (tools/tune/conf_table.py on logs 99-158): P(confidence bucket | map distance, |error|),
// error = reading minus the map's centre-ray prediction.  Distance bins 0-10-20-30-40-50-60-inf inches, error classes
// <=1, 1-3, >3 inches, buckets 63 / 40-62 / 20-39 / 10-19 / 0-9.
static const float CONF_TABLE[7][3][5] = {
    {{0.7316f, 0.0050f, 0.0072f, 0.2560f, 0.0002f}, {0.6570f, 0.0171f, 0.0251f, 0.2979f, 0.0030f}, {0.5540f, 0.0597f, 0.1591f, 0.1375f, 0.0897f}},
    {{0.9590f, 0.0184f, 0.0160f, 0.0057f, 0.0009f}, {0.8576f, 0.0515f, 0.0547f, 0.0250f, 0.0112f}, {0.7761f, 0.0457f, 0.0663f, 0.0650f, 0.0469f}},
    {{0.9365f, 0.0282f, 0.0207f, 0.0080f, 0.0066f}, {0.7688f, 0.0802f, 0.0778f, 0.0444f, 0.0287f}, {0.5871f, 0.1203f, 0.1346f, 0.0992f, 0.0588f}},
    {{0.7476f, 0.1000f, 0.1009f, 0.0312f, 0.0202f}, {0.4312f, 0.1701f, 0.2146f, 0.1160f, 0.0681f}, {0.3656f, 0.1539f, 0.2089f, 0.1707f, 0.1008f}},
    {{0.6056f, 0.1148f, 0.1306f, 0.0893f, 0.0598f}, {0.4549f, 0.1293f, 0.1516f, 0.1727f, 0.0915f}, {0.2546f, 0.1349f, 0.2097f, 0.2434f, 0.1573f}},
    {{0.4941f, 0.1288f, 0.1118f, 0.1062f, 0.1590f}, {0.1916f, 0.1234f, 0.2027f, 0.1792f, 0.3032f}, {0.1695f, 0.1044f, 0.2350f, 0.2800f, 0.2111f}},
    {{0.2053f, 0.2588f, 0.2272f, 0.1373f, 0.1713f}, {0.0934f, 0.2976f, 0.2469f, 0.2252f, 0.1369f}, {0.1239f, 0.0646f, 0.1418f, 0.2915f, 0.3782f}},
};
static long g_conf_stat[7][5] = {};   // MCL_CONFSTAT: synthetic confidence buckets by map distance
static long g_conf_err[5][3] = {};    // MCL_CONFSTAT: error class (<=1, 1-3, >3 in) within each confidence bucket
static int conf_bucket(int c) { return c >= 63 ? 0 : (c >= 40 ? 1 : (c >= 20 ? 2 : (c >= 10 ? 3 : 4))); }
static int err_class(float e) { return e <= 1.0f ? 0 : (e <= 3.0f ? 1 : 2); }
static int sample_conf(float pred_in, float err_in, std::mt19937& g) {
    std::uniform_real_distribution<float> U(0, 1);
    int di = std::min(6, (int)(pred_in / 10.0f)), ei = err_class(err_in);
    float u = U(g), acc = 0; int b = 4;
    for (int q = 0; q < 5; q++) { acc += CONF_TABLE[di][ei][q]; if (u < acc) { b = q; break; } }
    static const int LO[5] = {63, 40, 20, 10, 0}, HI[5] = {63, 62, 39, 19, 9};
    return LO[b] + (int)(U(g) * (HI[b] - LO[b] + 1 - 1e-4f));
}
// what the last synth_reading() return came from (wall_only oracle): 0 a perimeter wall, 1 a mapped object, 2 something
// unmapped (another robot, an occlusion, a gross error), 4 a wall read short at 35-50 deg (w_obl)
static int g_src = 0;
// conf_corrupt world: extra gross errors per confidence bucket so the error mix matches logs 99-158
static const float CONF_CORRUPT[5] = {0.10f, 0.28f, 0.33f, 0.36f, 0.54f};
static int synth_reading(float x, float y, float th, int j, const MapState& ms, SensorState& ss, std::mt19937& g) {
    std::uniform_real_distribution<float> U(0, 1); std::normal_distribution<float> Nn(0, 1);
    float c = std::cos(th), s = std::sin(th);
    float sx = x + sensor_mounts[j].x * c - sensor_mounts[j].y * s, sy = y + sensor_mounts[j].x * s + sensor_mounts[j].y * c;
    float a = th + sensor_mounts[j].theta, rc = std::cos(a), rs = std::sin(a);
    int wi; float d = true_trace({sx, sy}, rc, rs, ms, wi);
    int src = wi >= 0 ? 0 : (g_true_robot ? 2 : 1);
    if (W.alli_see < 1.0f && g_true_alli && U(g) > W.alli_see) { d = g_true_behind; wi = g_true_behind_wi; src = wi >= 0 ? 0 : (g_true_behind_robot ? 2 : 1); }   // beam passes over the base
    if (W.stack_spread && g_true_stack) {   // logs: ~21% at the face, ~10% at the wall, the rest in between
        float u = U(g);
        if (u < 0.10f) { d = g_true_wall_d; src = 0; }
        else if (u >= 0.35f) d = d + U(g) * (g_true_wall_d - d);
    }
    if (W.cone_deg > 0) {   // beam width: a pin/cup near the axis can win over the background (seen in logs 78-97)
        float best = d;
        for (int p = 0; p < 12; p++) {
            if (ms.pin_off[p]) continue;
            float dx = PIN_C[p][0] - sx, dy = PIN_C[p][1] - sy;
            float u = dx * rc + dy * rs, v = -dx * rs + dy * rc;
            if (u <= W.pin_r) continue;
            float edge = std::atan2(std::max(0.0f, std::abs(v) - W.pin_r), u) * 180 / PI_F;   // axis to the pin's near edge
            float dist = std::hypot(dx, dy) - W.pin_r;
            if (edge <= W.cone_deg && dist < best) best = dist;
        }
        if (best < d - 0.5f && U(g) < W.cone_p) { d = best; wi = -1; src = 1; }
    }
    if (W.robots && W.robot_cone > 0) {   // a robot near the beam's edge can win over what the centre ray hits
        float best = d;
        for (auto& r : ROBOT_C) {
            float dx = r[0] - sx, dy = r[1] - sy;
            float u = dx * rc + dy * rs, v = -dx * rs + dy * rc;
            if (u <= 7.5f) continue;
            float edge = std::atan2(std::max(0.0f, std::abs(v) - 7.5f), u) * 180 / PI_F;
            float dist = std::hypot(dx, dy) - 7.5f;
            if (edge <= W.robot_cone && dist < best) best = dist;
        }
        if (best < d - 0.5f && U(g) < W.robot_p) { d = best; wi = -1; src = 2; }
    }
    if (W.iso_mess > 0) {   // rays the left-auton exclusion lines would catch (at the true pose) read short this often
        bool cr = false;
        for (auto& l : LEFT_OBS2) if (intersect_line({sx, sy}, l, 100.0f, rc, rs) < 100.0f) { cr = true; break; }
        if (cr && U(g) < W.iso_mess) { d *= 0.2f + 0.75f * U(g); wi = -1; src = 2; }
    }
    if (wi >= 0) {
        float ci = (wi == 0 || wi == 2) ? std::abs(rs) : std::abs(rc);
        float inc = std::acos(std::min(1.0f, ci)) * 180 / PI_F;
        if (W.obl && inc >= 35 && inc < 50) {   // extra short readings over the 0-35 deg rate (cone dumps of logs 99-169)
            static const float OBL[6][2] = {{0.00f, 0.23f}, {0.00f, 0.25f}, {0.26f, 0.48f}, {0.50f, 0.64f}, {0.10f, 0.00f}, {0.00f, 0.00f}};
            if (U(g) < OBL[j][inc >= 45 ? 1 : 0]) { d *= 0.5f + 0.45f * U(g); if (src == 0) src = 4; }
        }
        if (W.persist) { if (inc > 60) d *= 0.72f; else if (inc > 50) d *= 0.90f; }
        else if ((inc > 60 && U(g) < 0.85f) || (inc > 50 && inc <= 60 && U(g) < 0.5f)) d *= 0.5f + 0.45f * U(g);
    }
    if (W.persist) {
        float p_end = 1.0f / 30.0f, p_start = p_end * W.p_short[j] / std::max(1e-3f, 1 - W.p_short[j]);
        if (ss.occ) { if (U(g) < p_end) ss.occ = false; } else if (U(g) < p_start) { ss.occ = true; ss.occ_f = 0.15f + 0.8f * U(g); }
        if (ss.occ) { d *= ss.occ_f; src = 2; }
    } else if (U(g) < W.p_short[j]) { d *= 0.15f + 0.8f * U(g); src = 2; }
    g_src = src;
    float sig = d <= 8 ? 0.4f : W.noise_pct * d;
    d += sig * Nn(g);
    if (W.sb == 1 || (W.sb == 2 && j == 2)) d = SB_A[j] + SB_B[j] * d;   // this sensor's own offset and scale
    int mm = (int)std::lround(d / MM2IN);
    if (mm > 2000 || U(g) < 0.03f) return 9999;
    return std::max(mm, 0);
}
```

**IMU model (offset, scale, drift).**

```cpp
    auto imu_of = [&](double t, double th_true) {
        return wrapf((float)(th_true + W.imu_off * PI_F / 180 + W.imu_scale * (th_true - th0) + W.imu_drift / 60.0 * (t - t0) * PI_F / 180)); };
```

**Tracking wheel: forward motion only, with a scale error and noise.**

```cpp
        double dfwd = (x - px) * std::cos(mid) + (y - py) * std::sin(mid);   // tracking wheel sees forward motion only
        float d_meas = (float)(dfwd * (1 + odo_sign * W.odo_scale) + W.odo_noise * Nn(g));
```

**Per-sensor sampling inside the tick loop: sample period and jitter, the scene's age, the robot's own blocked readings, confidence and gross errors.**

```cpp
        for (int j = 0; j < 6; j++) {
            if (t >= ss[j].next_sample) {
                double xs = x, ys = y, ths = th;                       // where the robot was when the sample was taken
                if (W.lat_mode == 1) truth(std::min(t, ss[j].next_sample) - W.lat / 1000.0, xs, ys, ths);
                else if (W.lat > 0) truth(t - W.lat / 1000.0, xs, ys, ths);
                ss[j].held = synth_reading((float)xs, (float)ys, wrapf((float)ths), j, truth_ms, ss[j], g);
                ss[j].src = g_src;
                ss[j].blocked = false;
                if (W.block_from_log) {   // the robot blocking its own sensor (11/30: front sensor at ~130 mm), copied from the log
                    int lm = tr.mm[qc][j];
                    if (lm >= 20 && lm <= 160) {
                        float ct = std::cos((float)th), st = std::sin((float)th), ra = (float)th + sensor_mounts[j].theta;
                        Coord so{(float)x + sensor_mounts[j].x * ct - sensor_mounts[j].y * st, (float)y + sensor_mounts[j].x * st + sensor_mounts[j].y * ct};
                        int wi2; float dtrue = true_trace(so, std::cos(ra), std::sin(ra), truth_ms, wi2);
                        if (dtrue > 12.0f) { ss[j].held = lm; ss[j].blocked = true; ss[j].src = 2; }
                    }
                }
                if (W.conf_model == 1 && ss[j].held > 200 && ss[j].held <= 2000) {
                    // confidence from the map's centre-ray prediction at the true pose (when sampled), as in the table
                    float ct = std::cos((float)ths), st = std::sin((float)ths), ra = (float)ths + sensor_mounts[j].theta;
                    Coord so{(float)xs + sensor_mounts[j].x * ct - sensor_mounts[j].y * st, (float)ys + sensor_mounts[j].x * st + sensor_mounts[j].y * ct};
                    float pr = get_intersection(so, {std::cos(ra), std::sin(ra)}, m.ms).first;
                    ss[j].held_conf = sample_conf(pr, std::abs(ss[j].held * MM2IN - pr), g);
                    int b = conf_bucket(ss[j].held_conf);
                    if (W.conf_corrupt && U(g) < CONF_CORRUPT[b]) {   // mostly short (something in the way), some long
                        float r = ss[j].held * MM2IN;
                        r = (U(g) < 0.75f) ? r * (0.15f + 0.7f * U(g)) : r + 3.0f + 27.0f * U(g);
                        ss[j].held = (int)std::lround(r / MM2IN); ss[j].src = 2;
                        if (ss[j].held > 2000) ss[j].held = 9999;
                    }
                    if (ss[j].held > 200 && ss[j].held <= 2000) {
                        g_conf_stat[std::min(6, (int)(pr / 10.0f))][b]++;
                        g_conf_err[b][err_class(std::abs(ss[j].held * MM2IN - pr))]++;
                    }
                }
                ss[j].next_sample += (W.refresh + W.refresh_jit * (2 * U(g) - 1)) / 1000.0;
                if (ss[j].next_sample <= t) ss[j].next_sample = t + W.refresh / 1000.0;
            }
            mm[j] = ss[j].held;
            if (W.conf_model == 1) conf[j] = ss[j].held_conf;
        }
```

**Each sensor's random initial phase.**

```cpp
    for (int j = 0; j < 6; j++) ss[j].next_sample = t0 + U(g) * W.refresh / 1000.0;
```
