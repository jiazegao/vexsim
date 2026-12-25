# Writing robot programs

This page covers Python programs. To run your PROS 4 C++ project unchanged, see [cpp.md](cpp.md).

A program is a Python file with any of three **generator functions**. Each one receives the `bot` object, as PROS hands you the robot:

```python
from vexsim.api import delay


def initialize(bot):  # optional; this is what the default does
    imu = bot.Imu(10)
    while imu.is_calibrating():  # keep still until the IMU has calibrated
        yield delay(10)


def autonomous(bot):
    chassis = bot.chassis
    yield from chassis.move_to_point(24, 0)  # LemLib-style motions
    yield from chassis.turn_to_heading(90)
    bot.print("done at", chassis.pose)


def opcontrol(bot):  # optional; the default is arcade drive (plus strafing, if it can)
    while True:
        bot.chassis.arcade(
            bot.controller.get_analog("LEFT_Y"), bot.controller.get_analog("RIGHT_X")
        )
        yield delay(10)  # like pros::delay(10)
```

**Timing**
- `yield delay(ms)` waits like `pros::delay(ms)`. A bare `yield` waits 10 ms.
- Code between yields runs instantly in simulated time, which keeps runs deterministic.
- A plain (non-generator) function runs once and returns.
- The IMU calibrates for about 2 s when the simulation starts. The default `initialize` waits for it; if you write your own, wait too, or the robot drives with no heading.

**Competition modes** (`vexsim run --mode ...`)
| Mode | Sequence |
|---|---|
| `autonomous` | `initialize` → `autonomous` |
| `driver` | `initialize` → `opcontrol` |
| `match` | `initialize` → 15 s `autonomous` → 105 s `opcontrol` |
| `skills` | `initialize` → 60 s `autonomous` |

When a period's time runs out, every motor stops, as under field control.

**Run it**
```
vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py
vexsim run examples/robots/full_omni_6m.yaml                 # no program: drive it yourself
vexsim run ROBOT.yaml --field examples/fields/v5rc_override.yaml --start=-48,0,0   # on the game's field
vexsim run ROBOT.yaml --program auton.py --headless --record run.csv --screenshot end.png
```

## Devices (PROS 4 style)
Constructors live on `bot`, and a negative port reverses the device, as in PROS 4:

```python
left = bot.MotorGroup([1, 2, 3])
right = bot.MotorGroup([-4, -5, -6])
left.move_voltage(6000)  # mV
right.move_velocity(300)  # rpm
lift = bot.Motor(7)
lift.move_absolute(720, 100)
lift.set_brake_mode("hold")
imu = bot.Imu(10)
imu.get_rotation()  # degrees, CLOCKWISE positive (VEX convention)
tracker = bot.Rotation(11)
tracker.get_position()  # centidegrees
bot.Distance(13).get()  # mm, 9999 if nothing in range
gps = bot.Gps(15, 0.0, 0.15)  # like pros::Gps(port, x_offset, y_offset), meters
gps.get_position()  # (x, y) meters from the field center; heading: gps.get_heading()
bot.controller.get_analog("LEFT_Y")
bot.controller.get_digital_new_press("R1")
bot.millis()
bot.print("text")  # console panel + terminal
```

**Behavior to expect**
- Readings come from the simulated sensors, so they lag, quantize and carry noise.
- Before a device's first sample, a reading returns `PROS_ERR_F` (infinity), as PROS does.
- `Imu.reset()` starts a ~2 s calibration; poll `is_calibrating()` until it finishes.
- `set_zero_position(p)` makes the motor's current position read `p` and `tare_position()` reads 0, as in PROS 4. The zero belongs to the motor on that port, so every object using the port sees it.
- `get_type()` gives `"exp"` for a 5.5 W motor and `"v5"` for an 11 W one, as PROS 4's `MotorType`. A 5.5 W motor's drive is held to 8 V: `move_voltage(12000)` turns it as fast as `move_voltage(8000)`.
- `Gps` follows PROS: meters, and heading clockwise from +y. `set_offset(x, y)` is where the sensor sits relative to the robot's center, with +y along its camera's direction; positions then refer to the robot's center ([conventions.md](conventions.md#sensor-readings)).
- Every class and method is in `vexsim/api/devices.py`.

## Driving any drivetrain (`bot.drive`)
`bot.drive.move(forward, strafe, turn)` drives any drivetrain from stick-style inputs, -127..127, as from `LEFT_Y`, `LEFT_X` and `RIGHT_X`:
- positive `strafe` is to the right, and positive `turn` is clockwise, like `chassis.arcade`;
- each input at 127 is the top speed in that direction alone; when a combination asks a gear group for more than its rated speed, every group slows together, so the robot keeps the commanded direction;
- it uses voltage control, and a drivetrain that can't strafe ignores `strafe`.

```python
def opcontrol(bot):  # robot-centric strafing, the default when the robot can strafe
    c = bot.controller
    while True:
        bot.drive.move(c.get_analog("LEFT_Y"), c.get_analog("LEFT_X"), c.get_analog("RIGHT_X"))
        yield delay(10)
```

That is also the default `opcontrol` on X-drive, mecanum and H-drive robots. `bot.drive.holonomic` tells whether the robot can strafe. The group speeds come from the drivetrain's kinematics (`vexsim/physics/kinematics.py`), built from the wheel positions, headings, roller angles and gearing in the config.

## Chassis motions (`bot.chassis`)
The chassis is built from the robot's `left` and `right` gear groups, so it exists on differential drives and H-drives (where the strafe groups stay idle). It localizes with the best baseline the robot's sensors allow (tracking wheels + IMU on the example robot). X-drive and mecanum robots have no `bot.chassis`; drive them with `bot.drive`, your own controller, or your C++ code.

- **Poses and pose control:** poses are inches and degrees **counter-clockwise** in the field frame. `chassis.set_pose(x, y, heading)` re-zeros odometry.
- **Running motions:** each motion is used as `yield from chassis.<motion>(...)`. It stops the drive and returns once the motion has settled or given up ([below](#how-a-motion-ends)), by `timeout_ms` at the latest.
- **Driver-style control:** `chassis.tank(l, r)` and `chassis.arcade(throttle, turn)` take -127..127, with positive turn = clockwise, like LemLib. `chassis.apply(DriveCommand(...))` gives raw control.

| Motion | What it does | Key options |
|---|---|---|
| `turn_to_heading(h)` | PID turn in place, with a small static-friction term | `max_volts`, `static_volts`, `pid`, `exit` |
| `turn_to_point(x, y)` | turn to face a point | as above |
| `move_to_point(x, y)` | LemLib `moveToPoint`: turning has priority over forward output; near the target it turns only as far as it must, and may back up to settle | `forwards`, `max_volts`, `slew_volts_per_s`, `lateral`, `angular` |
| `move_to_pose(x, y, h)` | boomerang (LemLib `moveToPose`): chase a carrot point `lead` x distance behind the target, then square up, and put a miss to the side right | `lead` (0.6), `max_volts` (9 V), `settle_radius_in` |
| `drive(d)` | straight line on a trapezoid or S-curve (jerk-limited) motion profile, with heading hold (velocity mode): it ends facing the way it started | `profile`, `max_speed_fraction`, `max_accel_in_s2`, `max_jerk_in_s3` |
| `follow(waypoints, method="pure_pursuit")` | pure pursuit along a Catmull-Rom spline through the waypoints, to end facing the way it does | `lookahead_in`, `max_speed_fraction` |
| `follow(waypoints, method="ramsete")` | the textbook RAMSETE tracking a speed-, acceleration- and curvature-limited trajectory, commanding wheel speeds through the motors' velocity loops (not vexsim's own motions for robot code, which drive a feedforward model of the drive: [benchmarking.md](benchmarking.md#example-result-s-curve-under-a-mid-path-shove-100-seeds-700-trials) compares them), to end facing the way its path does | `b_bar` (2), `zeta` (0.7), deprecated `b` (1/m²), `max_speed_fraction`, `max_accel_in_s2`, `max_lateral_accel_in_s2`, `lead_s` |

Every motion is also a plain controller (`vexsim/algorithms/control/`) with `step(pose, frame, dt) -> DriveCommand` and `done()`. You can write your own and run it with `yield from chassis.run(my_controller, timeout_ms)`.

### How a motion ends
A built-in motion ends in one of three ways, by where the chassis thinks it is (its odometry):
- **`SETTLED`:** the robot has stopped at its target. Stopped means under 2 in/s and 10°/s over 30 ms. At its target means within 0.5 in for 60 ms or, if it comes to rest a little further out, within 1.5 in for 200 ms. A turn must be within 1° for 60 ms, and `move_to_pose`, `drive` and `follow` must also be within 3° of the heading they end at.
- **`TIMEOUT`:** it gave up. One of three things happened:
  - `timeout_ms` was over.
  - With only the target left to reach, the robot came no nearer to it for 0.75 s (nor turned nearer the heading it has to end at) and hadn't settled. (While another robot carries it off, that time doesn't run.)
  - It was stuck, at a wall or against another robot, anywhere on its way. "Nearer" says little there, since a path may lead away from its end first. So a robot is stuck when it has been as good as stopped for 1.5 s: no more than 3 in and 15° from one place, though its motion drives it. (For a motion told to go slowly, it's less.) Most robots that only get in its way are gone by then, and it goes on. With odometry from the drive's own encoders, wheels that spin at a wall look like a robot that moves.
- **`CANCELLED`:** the period ended, or the program went on, before either.

**Near the target.** `move_to_point` doesn't turn any more inside 0.5 in: it stops. Further out, it turns until driving straight would take it well inside, then drives there, forwards or backwards. So it can end facing another way than it came.

`drive`, `follow` and `move_to_pose` end facing the way they should: the way the drive started, the way the path ends, the pose's heading. A miss of up to 0.75 in to the side is left. For a larger one the robot turns to the target, drives there and turns back, four times at most. (One that another robot leans on all the while can't always do both: then it goes for the point alone, and ends in `TIMEOUT`.) That takes 0.1–0.4 s on average, and 0.4–0.8 s after a hard shove.

A robot with its weight or its grippy wheels at one end doesn't turn about its middle, where its pose is: turning to a target close by swings the pose round, or even away from it. The motions measure how far off that point is as the robot turns on the spot, and bring that into line instead, to where the last turn leaves the pose on the target. On four omni wheels, with none in the middle, nothing stops a robot that slides while it turns, so there it comes to rest before each of those turns.

**On the way there,** `move_to_pose` and pure pursuit don't steer the robot's middle but the point of it that goes the way it faces. In a bend the rest of the robot swings about that point, and what's behind it goes the wrong way first. Steered by its middle, a robot that turns about its front wheels never gets to its target: it spins round it. The chassis works the point out from the robot's wheels and balance (`ChassisGeometry.steer_point`). It's by the front wheels where the grip or the weight is in front, and on most robots with four omni wheels; in the hard bends of `move_to_pose`, on most with six too. It's the middle on one with grippy wheels in the middle or at the back.

`stop_speed_in_s` (2), `stop_yaw_deg_s` (10) and `settle_timeout_s` (0.75), which every motion takes, change what counts as stopped and how long it may go without coming nearer (twice as long on its way).

**Each motion is reported to the run.** `vexsim run --headless` prints a row for each, and the app's *Motions* tab lists them as the run goes: the motion with its target as you wrote it, how it ended (your own controller's words are `done`, `timeout` and `cancelled`), how far the robot really was from the target, how far the chassis thought it was, and how fast the robot still moved.
```
$ vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py --headless
  the motions the robot code reported (8), each against its own target:
      #    ended    took  motion                            how it ended  really off        it thought        still moving
      1     0.95    0.95  move_to_point (30, 0)             SETTLED       0.29 in           0.07 in           0.0 in/s, 0°/s
      2     1.48    0.53  turn_to_heading 90°               SETTLED       0.3°              0.5°              0.0 in/s, 0°/s
      3     2.86    1.38  drive 24 in                       SETTLED       0.35 in, 0.2°     0.12 in, 0.0°     0.5 in/s, 0°/s
      4     4.79    1.93  move_to_pose (0, 40) at 180°      SETTLED       0.35 in, 0.4°     0.14 in, 0.0°     0.0 in/s, 0°/s
     ...
      7    12.61    2.86  follow (ramsete) (0, 0)           SETTLED       0.53 in, 2.9°     0.50 in, 2.0°     0.0 in/s, 8°/s
      8    13.20    0.59  turn_to_heading 0°                SETTLED       1.1°              0.4°              0.0 in/s, 0°/s  (outside its tolerance)
  autonomous took 13.40 s; when it ended the robot was 63.91 in from the nearest wall (clear of the perimeter)
```
- A `drive(d)` aims for the point that far along the heading it started on, and that heading. `follow` aims for its last waypoint, facing the way the path ends.
- `chassis.run(my_controller, timeout_ms, name="my motion", target=...)` lists your own controller under that name (its class's, if none), against a `vexsim.runtime.motions.Target` if you give one.
- A program that drives the motors itself says so: `number = bot.motion_started("my turn", heading=90, tolerance_deg=2)` (or `x=`, `y=` for a point, with `facing=True` to end facing it), then `bot.motion_ended(number, "done")`, or `bot.motion_ended(number, "timeout", "gave up")`.

### Why the defaults are what they are (full-omni lessons)
These were measured on the example 6-motor full-omni robot, with the tests in `tests/test_control.py`.

- **Turning gets priority over forward speed.** A controller that drives at full speed while still turning makes a full-omni robot slide out of the curve, because it has little sideways grip. Turning first fixed `move_to_point` on targets 90° away; before, the robot spiraled away.
- **Boomerang runs at 9 V by default.** At 12 V it slides wide on the way in, and comes in up to 4.4 in to the side of the test poses. With a 9 V limit, a 0.6 lead and a 4 in settle radius it comes in within 0.25 in and 1.5° of all of them, which leaves nothing to put right.
- **RAMSETE is capped by sideways grip.** RAMSETE assumes wheels never slide sideways. When it falls behind, it speeds up to catch up, and through a turn that exceeds the rollers' grip: the robot slides, falls further behind, and spirals off. Planning trajectories at 40 in/s² of sideways acceleration (about half the roller limit), capping RAMSETE's speed × yaw rate, and splining the waypoints brings the robot from 8–44 in off to 1–4 in off as the trajectory ends, and the motion then drives out the rest. Expect a few inches of cross-track error at sharp waypoints at 70% speed. Slow down, or add waypoints, for tighter tracking.
- **Turns get a static-friction term.** Turning in place must first overcome roller and rolling friction. That takes about 1.7 V, so a P-only turn stalls about 7° short. With `static_volts` = 1.5, a 90° turn settles in about 0.5 s. `move_to_point` steers with the same 1.5 V: without it the last few degrees stayed, and it arrived about 0.6 in to the side.

## The viewer
`vexsim run` opens a window showing:
- the field with 24 in tiles;
- the robot (true pose), and a blue outline for where its odometry *thinks* it is;
- path trails;
- the active motion's target or path (orange);
- wheels shaded from dark (gripping) to red (sliding), and sideways roller forces (orange ticks); mecanum wheels show their ground rollers' axis as a light stroke;
- wall and obstacle contacts (orange dots);
- game elements from the field config: obstacles (gray, or their color) and pieces (orange discs, or their color);
- a side panel with poses, odometry error, speed, battery, per-motor current and temperature, controller sticks, the brain screen (C++ programs' `pros::lcd` lines) and the program console.

| Key | Action |
|---|---|
| Space | pause / resume |
| . | step one millisecond (while paused) |
| + / - | speed 0.1x ... 8x, max |
| R | restart |
| G / T / F | toggle ghost / trails / forces |
| H | help |
| Esc | quit |
| W / S | left stick Y (arcade throttle) |
| A / D | right stick X (arcade turn) |
| Up / Down | right stick Y (tank) |
| Left / Right | left stick X (strafe) |
| Shift | half stick |
| Q / Z, E / C | L1 / L2, R1 / R2 |
| I / L / K / J | X / A / B / Y |
| Ctrl + T/G/F/H | d-pad |

**Gamepad:** a connected gamepad works too, through SDL's game-controller mapping. Sticks match. The Xbox face buttons are mapped to the V5 buttons by position (Xbox Y→X, B→A, A→B, X→Y), with bumpers as L1/R1 and triggers as L2/R2. Gamepad support has not been tested on real hardware yet.

**Scripted input:** `--input inputs.csv` replays controller input from a file with columns `time_s, LEFT_X, LEFT_Y, RIGHT_X, RIGHT_Y, buttons` (buttons space-separated). Each row holds until the next, for reproducible driver tests.

## Telemetry
- `--record run.csv` logs every 10 ms: true and estimated pose, speed, yaw rate, battery voltage and charge, and each motor's current, temperature and voltage.
- `vexsim plot run.csv --out run.png` plots the path, speed, currents, temperatures and battery. Motors geared together are drawn as one line.
- `vexsim replay ROBOT.yaml run.csv` plays a log back in the viewer.

![A recorded tour: telemetry](img/telemetry_tour.png)
