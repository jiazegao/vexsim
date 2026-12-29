# Competition motor limits and the Override field

## Start with a checked robot

```sh
vexsim validate-config examples/robots/override_tank_55w.yaml --rules override --field examples/fields/override_2026-27.yaml --strict
vexsim bench examples/scenarios/override_field_drive.yaml --seeds 40 --workers 4 --out field_trials
vexsim bench examples/scenarios/override_s_curve.yaml --seeds 40 --workers 4 --out tank_trials
```

The [reference tank](../examples/robots/override_tank_55w.yaml) retains the geometry, mass, sensors, gear ratio and wheel speed of [full_omni_6m](../examples/robots/full_omni_6m.yaml). Each side uses two 11 W motors and one 5.5 W motor. Ports 3 and 6 are geared up 3:1 to match the blue cartridges. The simulator models each motor at its own speed, voltage limit and rated power. The native RAMSETE benchmark reads each port's gearing when combining encoder readings.

### Select the motor budget

Set `rules: override` or `rules: pinnacle` in a robot, run or scenario YAML. The browser offers the same choice in robot and scenario design, under **More** for a run, beside the scenario on *Bench*, and on *Analyze* for *Drift in an arc* and *Odometry*. An explicit `--rules` on `validate-config`, `run`, `bench`, `drift` or `odometry` wins over a run or scenario, which wins over the robot. With no selection, more than 88 W is a warning, whether the drive has it or the whole robot does.

| Profile | All mounted motors | Mobile base | Other checks |
|---|---:|---:|---|
| `override` | 88 W | 55 W | Rejects a mechanism marked `powered_by_drive: true` |
| `pinnacle` | 99 W | No separate cap | Applies the project's Pinnacle motor budget |

The checks implement the motor limits in the plan. They cannot certify a whole robot or infer a physical linkage from port numbers. Confirm the hardware and applicable event rules separately. Override follows [manual v2.2, R10 and R11](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d#page=71).

Count each installed motor once. List plugged motors in their drive groups and mechanisms as usual, with `motors_5_5w` for the small motors in a mixed group. A motor mounted without a cable belongs in the top-level `unplugged_motors` list. It contributes rated watts without creating a simulated device, occupying a port or adding torque. The body mass in YAML should already include it. Use `drive: true` for a disconnected base motor.

```yaml
rules: override
unplugged_motors:
  - {power_w: 11}                  # disconnected lift
  - {power_w: 5.5, drive: true}     # disconnected drive
```

The two current 1239E six-bar files have 55 W drives and 99 W mounted. In the match file motor 20 is unplugged. Both exceed the Override total by 11 W. The [88 W comparison build](../examples/robots/override_1239e_six_bar.yaml) assumes motor 20 has been physically removed. It keeps the original body parameters to isolate the motor change. Use new mass and center-of-gravity measurements for a real conversion.

In the app, the robot's Design view has both: *Motor rules* with the power they count, and *Add an unplugged motor*.

## Field geometry and placement

[override_2026-27.yaml](../examples/fields/override_2026-27.yaml) starts from the [CAD-based match geometry](research/v5rc_override_field.md). It uses 140.4 in between the walls, nine tiered goals, four lowered loaders, the placed pins, twelve interior groups of pins and cups, and eight wall stacks. The older match and Skills files retain their original geometry for replay. They take the same placement options as the new one. [override_2026-27_no_pieces.yaml](../examples/fields/override_2026-27_no_pieces.yaml) is the new one without its pins, cups and wall stacks, to calibrate a robot on ([the calibration guide](calibration_guide.md#37-check-the-fields-config-against-your-field)). Regenerate all four with `python examples/scripts/make_override_field.py` or check them with `--check`.

- Each Toggle is a solid 26 in by 0.10 in strip along the inside of the wall, spanning heights 10.67–14.35 in. This approximates the bracket projection along the bar. The plan-view contact model tests the robot outline, while low distance beams pass underneath. The robot stops at it, 0.10 in from the wall, however fast it comes. Toggle, loader and wall contacts are reported separately.
- Floor markings use finite `autonomous_line` segments. Only `role: divider` participates in the outline crossing metric, and it alone is drawn with dashes down its middle. The two diagonal sections stop at the central diamond. A 2.5 in band represents the line pair. The four Midfield edges join the tile intersections at ±23.55 in. The four Load Zones each have two legs along the corner tiles. Their centerlines at |x| = 47.09 and |y| = 35.32 in and the 1 in display width approximate tape placement. See the [Appendix A11 tape drawing](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d#page=139). Crossing is a geometric observation, independent of referee judgments about interactions.
- As in the existing match field, pin and cup assemblies use height bands to model the surfaces the sensors see. The robot can drive through the non-solid objects. The program can change the presence of named groups. Pickup and scoring physics are outside this model.
- With `gps_strip` omitted, Skills has a strip and other modes do not. Explicit `true` or `false` takes precedence. The field controls visibility even with ideal sensors. The Toggles don't hide the strip: the manual draws it below them, 9.16–11.40 in up ([research](research/v5rc_override_field.md), section 4).

### Benchmark variation

```yaml
field: ../fields/override_2026-27.yaml
randomize:
  element_offset_in: 1
  piece_offset_in: 1
  field_size_in: [140.4, 140.5]
  fix_field_offsets: false
```

Each offset is a maximum radial displacement in inches. Both default to the field's `placement_tolerance_in`, which is 1 on the new field and 0 on earlier fields. An explicit zero disables that type of variation. The 1 in bound comes from the plan's T5 tolerance. A uniform distribution over a disk is a simulation choice. Wall-attached groups slide along their wall. A single draw moves every band of a named assembly. Pins supported by goals follow their support via `placement_group`. Free objects marked `placement: piece` use the piece tolerance, as do movable discs. A scripted obstacle's whole `trajectory` moves with its start.

In a field of your own, say what's on what, or it comes apart. An obstacle's form in the app has these under *When a benchmark moves things*; in the YAML:

```yaml
elements:
  - {type: obstacle, name: loader, wall: right, shape: rect, pos_in: [69.55, 40], size_in: [1.3, 4.66]}
  - {type: obstacle, name: goal, shape: circle, pos_in: [20, 20], diameter_in: 6, height_in: 5}
  - {type: obstacle, name: pin, placement_group: goal, shape: circle, pos_in: [20, 20], diameter_in: 2, bottom_in: 5, height_in: 9, solid: false}
```

What shares a `placement_group`, or else a name, moves as one: by the piece tolerance if its first part is a piece, and with the wall any of its parts names.

A scenario that could put something outside the walls, on any seed, is refused before its first trial, with what and why. One that would only pull something off its wall, or off what it stands on, is warned of and runs. The app's scenario editor says the same.

`field_size_in` is either a fixed inside side length or a uniform range for the square perimeter. Omit it to preserve the field dimensions. Resizing moves the wall-mounted objects with the walls and keeps the nominal floor layout in field coordinates. Tape is fixed. `fix_field_offsets: true` ties placement and size to the robot seed in a two-seed grid. The older `field_xy_in` uses a Gaussian per axis and cannot be combined with explicit bounded offsets.

A randomized trial's `field_placement` cell in `trials.csv` contains JSON. `size_in` holds the resulting dimensions. `offsets_in` maps group names to [dx, dy] after any wall resizing. The same seed pair gives every controller the same layout, and the app draws a benchmark's worst case on its own. The bounds, selected rules and motor ratings are in `bench.json`. See [benchmarking](benchmarking.md) for replay and comparisons.

The eight `override_` twins keep each original task, disturbances, localizers and controllers. They also keep the original empty floor so the routes remain comparable. Use [override_field_drive](../examples/scenarios/override_field_drive.yaml) to drive a clear corridor on the competition layout. To reproduce the 12 V comparison, motor inventories and 40 placement draws, run `python -m examples.scripts.override_checks OUT_DIR` from the project root with a new output directory. Times are first crossings from rest at 1 ms resolution, with no stopping requirement.
