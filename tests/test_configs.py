"""Config documents for the browser's editors: issues at their lines, numbers changed in
place (comments and layout untouched), files written back as they were."""

from pathlib import Path

import pytest
import yaml

from vexsim.app.configs import (
    Edit,
    PatchError,
    check_text,
    format_number,
    format_override,
    kind_of,
    patch_text,
    read_config,
    set_overrides,
    write_config,
)

ROOT = Path(__file__).resolve().parents[1]
ROBOT_1239E = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"

ROBOT = """\
# a test robot
version: 1
name: test bot

body:
  mass_kg: 6.0
  footprint_in: [18, 18]   # square
  cg_in: [0, 0, 4]

drivetrain:
  type: differential
  wheels:
    - {name: lf, pos_in: [5, 7], type: omni, diameter_in: 3.25}
    - {name: lb, pos_in: [-5, 7], type: omni, diameter_in: 3.25}
    - name: rf
      pos_in: [5, -7]   # right side
      type: omni
      diameter_in: 3.25
    - {name: rb, pos_in: [-5, -7], type: omni, diameter_in: 3.25}
  gearing:
    left: {motors: [1], cartridge: blue, wheels: [lf, lb]}
    right: {motors: [-2], cartridge: blue, wheels: [rf, rb]}

sensors:
  - {type: distance, port: 3, pos_in: [8.5, 0], heading_deg: 0}  # front
  - type: imu
    port: 4   # the IMU
"""


def changed_lines(before: str, after: str) -> list[tuple[str, str]]:
    old, new = before.splitlines(), after.splitlines()
    assert len(old) == len(new)
    return [(a, b) for a, b in zip(old, new, strict=True) if a != b]


def test_a_valid_config_has_no_issues_and_says_where_its_parts_are():
    checked = check_text(ROBOT, "robot")
    assert checked.issues == [] and checked.config is not None
    assert any("4 wheels" in line for line in checked.summary)
    assert checked.places["drivetrain.wheels[0]"].line == 13
    assert checked.places["drivetrain.wheels[2]"].line == 15  # a block mapping: its first line
    assert checked.places["sensors[1]"].line == 26
    assert checked.places["body.cg_in"].line == 8


def test_issues_are_placed_at_their_lines():
    outside = ROBOT.replace("pos_in: [8.5, 0]", "pos_in: [12, 0]")
    (issue,) = check_text(outside, "robot").issues
    assert issue.location == "sensors[0].pos_in" and issue.span.line == 25
    assert issue.span.column == outside.splitlines()[24].index("[12, 0]") + 1  # the list itself

    typo = ROBOT.replace("heading_deg: 0}", "heading: 0}")
    (issue,) = check_text(typo, "robot").issues
    assert "unknown key 'heading'" in issue.message and issue.span.line == 25
    assert check_text(typo, "robot").config is None  # no diagram until it parses

    missing = ROBOT.replace("    port: 4   # the IMU\n", "")
    (issue,) = check_text(missing, "robot").issues
    assert issue.message == "required key is missing"
    assert issue.span.line == 26  # the IMU's mapping, where the port belongs


def test_broken_yaml_is_placed_too():
    broken = ROBOT.replace("cg_in: [0, 0, 4]", "cg_in: [0, 0, 4")
    (issue,) = check_text(broken, "robot").issues
    assert issue.severity == "error" and issue.span is not None and issue.span.line >= 8
    twice = ROBOT.replace("  mass_kg: 6.0\n", "  mass_kg: 6.0\n  mass_kg: 7.0\n")
    (issue,) = check_text(twice, "robot").issues
    assert "duplicate key 'mass_kg'" in issue.message and issue.span.line == 7
    assert check_text("", "robot").issues[0].message == "the file is empty"


def test_an_override_with_dots_in_its_key_is_found():
    text = ROBOT + "overrides:\n  wheel.omni.no_such_thing: 1\n"
    issues = check_text(text, "robot").issues
    assert issues and issues[0].location == "overrides.wheel.omni.no_such_thing"
    assert issues[0].span.line == 29


def test_a_drag_rewrites_just_its_numbers():
    moved = patch_text(
        ROBOT, [Edit("sensors[0].pos_in", [8.625, 0]), Edit("sensors[0].heading_deg", 15)]
    )
    assert changed_lines(ROBOT, moved) == [
        (
            "  - {type: distance, port: 3, pos_in: [8.5, 0], heading_deg: 0}  # front",
            "  - {type: distance, port: 3, pos_in: [8.625, 0], heading_deg: 15}  # front",
        )
    ]
    # a number that didn't change keeps its spelling, however precise
    text = ROBOT.replace("pos_in: [5, -7]", "pos_in: [5.1234567, -7]")
    moved = patch_text(text, [Edit("drivetrain.wheels[2].pos_in", [5.1234567, -6.5])])
    assert changed_lines(text, moved) == [
        (
            "      pos_in: [5.1234567, -7]   # right side",
            "      pos_in: [5.1234567, -6.5]   # right side",
        )
    ]
    assert patch_text(ROBOT, [Edit("body.mass_kg", 6)]) == ROBOT  # 6 is 6.0


def test_a_missing_key_is_added_in_its_mapping_s_own_style():
    flow = patch_text(ROBOT, [Edit("drivetrain.wheels[0].drop_in", 0.125)])
    assert (
        "    - {name: lf, pos_in: [5, 7], type: omni, diameter_in: 3.25, drop_in: 0.125}\n" in flow
    )
    block = patch_text(ROBOT, [Edit("sensors[1].mount_yaw_deg", -90)])
    assert block.endswith("    port: 4   # the IMU\n    mount_yaw_deg: -90\n")
    after_a_list = patch_text(ROBOT, [Edit("sensors[1].pos_in", [1, 2])])
    assert after_a_list.endswith("    port: 4   # the IMU\n    pos_in: [1, 2]\n")
    for text in (flow, block, after_a_list):
        assert check_text(text, "robot").issues == []
    crlf = ROBOT.replace("\n", "\r\n")
    added = patch_text(crlf, [Edit("sensors[1].mount_yaw_deg", 5)])
    assert added.endswith("# the IMU\r\n    mount_yaw_deg: 5\r\n")
    assert "\n" not in added.replace("\r\n", "")  # every line still ends in \r\n


def test_what_can_t_be_changed_in_place_says_why():
    anchored = ROBOT.replace("cg_in: [0, 0, 4]", "cg_in: &cg [0, 0, 4]") + "extra: *cg\n"
    with pytest.raises(PatchError, match="anchor"):
        patch_text(anchored, [Edit("body.cg_in", [1, 0, 4])])
    merged = ROBOT.replace(
        "  - {type: distance, port: 3, pos_in: [8.5, 0], heading_deg: 0}  # front",
        "  - &front {type: distance, port: 3, pos_in: [8.5, 0], heading_deg: 0}\n"
        "  - {<<: *front, port: 5}",
    )
    with pytest.raises(PatchError, match="anchor"):
        patch_text(merged, [Edit("sensors[1].pos_in", [1, 1])])
    with pytest.raises(PatchError, match="a list of 2 numbers"):
        patch_text(ROBOT, [Edit("body.mass_kg", [1, 2])])
    with pytest.raises(PatchError, match="isn't in the file"):
        patch_text(ROBOT, [Edit("sensors[7].pos_in", [1, 2])])
    with pytest.raises(PatchError, match="doesn't read"):
        patch_text("body: [", [Edit("body.mass_kg", 1)])
    with pytest.raises(PatchError, match="number"):
        format_number(float("nan"))


def test_the_1239e_robot_keeps_its_comments_when_a_sensor_moves():
    text = ROBOT_1239E.read_text(encoding="utf-8")
    moved = patch_text(text, [Edit("sensors[2].pos_in", [3.25, 6.500079])])  # its front sensor
    [(before, after)] = changed_lines(text, moved)
    assert before.endswith("# front") and after.endswith("# front")
    assert "pos_in: [ 3.25,  6.500079]" in after
    checked = check_text(moved, "robot")
    assert [i.location for i in checked.issues] == ["mechanisms"]  # (its 99 W of motors, as before)
    assert checked.config.sensors[2].pos_in == (3.25, 6.500079)


def test_robots_fields_and_scenarios_are_told_apart_even_when_broken():
    assert kind_of(ROBOT) == "robot"
    assert kind_of("size_in: [144, 144]\nelements: []\n") == "field"
    assert kind_of("drivetrain:\n  wheels: [\n") == "robot"  # unreadable, still a robot
    assert kind_of("task: {type: follow}\nrobot: r.yaml\n") == "scenario"  # a benchmark's
    assert kind_of("robot: r.yaml\ntask: {type: [\n") == "scenario"  # unreadable, still one
    assert kind_of("task: {type: follow}\n") is None  # (a scenario has its robot)


SCENARIO = """\
version: 1
name: Turn under a bias step
robot: ../robots/full_omni_6m.yaml
task:
  type: turn_to_heading
  heading: ninety            # not a number
disturbances:
  - {type: push, at_s: -1, duration_s: 0.3, force_n: [0, 25]}
controllers:
  - {name: boomerang, kind: boomerang}
"""


def test_a_scenario_is_checked_as_bench_loads_it_each_issue_at_its_line():
    checked = check_text(SCENARIO, "scenario")
    assert checked.config is None  # it doesn't load
    issues = {i.location: i for i in checked.issues}
    # the checker's path has the task's and the disturbance's type in it: the file doesn't
    assert set(issues) == {"task.heading", "disturbances[0].at_s"}
    assert issues["task.heading"].span.line == 6 and issues["task.heading"].span.column == 12
    assert issues["disturbances[0].at_s"].span.line == 8
    fixed = SCENARIO.replace("ninety ", "90").replace("at_s: -1", "at_s: 1")
    checked = check_text(fixed, "scenario")
    (issue,) = checked.issues  # it loads now, but a boomerang can't turn in place
    assert issue.location == "controllers[0].kind" and issue.span.line == 10
    assert "can't do a turn_to_heading task" in issue.message
    turn = check_text(fixed.replace("boomerang}", "turn_pid}"), "scenario")
    assert turn.issues == [] and turn.config.task.heading == 90
    assert turn.summary == [
        "Turn under a bias step",
        "task: turn to 90°, tolerance 2°",
        "robot: ../robots/full_omni_6m.yaml",
        "start: (0, 0) facing 0°; 15 s a trial",
        "disturbance: push (0, 25) N for 0.3 s at 1 s",
        "checks the perimeter 15 s in",
        "localizers: all",
        "controllers: boomerang (turn_pid)",
    ]
    assert check_text("robot: r.yaml\ntask: [", "scenario").issues[0].span.line == 2


def test_a_scenario_s_robot_and_field_are_found_as_bench_finds_them(tmp_path):
    """Checked in its folder (as the editor checks it), a scenario's robot and field are found
    from there, as `vexsim bench` finds them: one that isn't there, or doesn't load as what it's
    named for, is an error at its line. One outside the workspace isn't looked at."""
    (tmp_path / "robots").mkdir()
    (tmp_path / "robots" / "bot.yaml").write_text(ROBOT, encoding="utf-8")
    field = "size_in: [144, 144]\nelements: []\n"
    (tmp_path / "robots" / "empty.yaml").write_text(field, encoding="utf-8")
    folder = tmp_path / "scenarios"
    folder.mkdir()
    text = (
        "name: Drive\nrobot: ../robots/bot.yaml\nfield: ../robots/empty.yaml\n"
        "task: {type: drive, distance_in: 24}\n"
    )
    assert check_text(text, "scenario", folder, tmp_path).issues == []

    def issues(old: str, new: str) -> list[tuple[str, str, int, str]]:
        checked = check_text(text.replace(old, new), "scenario", folder, tmp_path)
        assert checked.config is not None  # (it still loads: the issues are its files')
        return [(i.severity, i.location, i.span.line, i.message) for i in checked.issues]

    gone = "../robots/gone.yaml isn't there (paths are from the scenario's folder)"
    assert issues("bot.yaml", "gone.yaml") == [("error", "robot", 2, gone)]
    assert issues("empty.yaml", "gone.yaml") == [("error", "field", 3, gone)]
    ((severity, where, line, message),) = issues("robots/bot.yaml", "robots/empty.yaml")
    assert (severity, where, line) == ("error", "robot", 2)
    assert message.startswith("../robots/empty.yaml isn't a robot config that loads: ")
    ((_, where, line, message),) = issues("robots/empty.yaml", "robots/bot.yaml")
    assert (where, line) == ("field", 3)
    assert message.startswith("../robots/bot.yaml isn't a field config that loads: ")
    assert issues("robots/bot.yaml", "scenarios") == [  # a folder
        ("error", "robot", 2, "../scenarios isn't there (paths are from the scenario's folder)")
    ]
    # beside the scenario's own mistakes, which leave it unread
    typo = text.replace("bot.yaml", "gone.yaml").replace("distance_in: 24", "distance_in: far")
    checked = check_text(typo, "scenario", folder, tmp_path)
    assert checked.config is None
    placed = [(i.location, i.span.line) for i in checked.issues]
    assert placed == [("task.distance_in", 4), ("robot", 2)]
    # outside the workspace (the scenarios folder, here): not looked at, and it says so
    outside = check_text(text, "scenario", folder, folder).issues
    assert [(i.severity, i.location, i.message) for i in outside] == [
        ("warning", "robot", "../robots/bot.yaml is outside the workspace: not checked here"),
        ("warning", "field", "../robots/empty.yaml is outside the workspace: not checked here"),
    ]
    # with no folder, nothing to look for them from (as before)
    assert check_text(text.replace("bot.yaml", "gone.yaml"), "scenario").issues == []


def test_a_scenario_s_misspelled_rules_are_its_own_mistake_alone(tmp_path):
    """`rules: overide` was blamed on the robot's file too, which has nothing wrong with it. The
    robot is still judged by rules that are some."""
    (tmp_path / "bot.yaml").write_text(ROBOT, encoding="utf-8")
    text = "name: Drive\nrobot: bot.yaml\nrules: {}\ntask: {{type: drive, distance_in: 24}}\n"

    def places(rules: str) -> list[str]:
        checked = check_text(text.format(rules), "scenario", tmp_path, tmp_path)
        return [i.location for i in checked.issues if i.severity == "error"]

    assert places("override") == []
    assert places("overide") == ["rules"]
    assert places("[override]") == ["rules"]
    over = ROBOT.replace("motors: [1", "motors: [11, 12, 13, 14, 15, 16, 17, 18, 1")
    assert over != ROBOT
    (tmp_path / "bot.yaml").write_text(over, encoding="utf-8")
    assert places("override") == ["robot"]


def _scenario_workspace(tmp_path: Path) -> Path:
    """A workspace with the example robot, its empty field and the S-curve scenario."""
    import shutil

    for folder, name in (
        ("robots", "full_omni_6m.yaml"),
        ("fields", "v5rc_empty.yaml"),
        ("scenarios", "s_curve.yaml"),
    ):
        (tmp_path / folder).mkdir(exist_ok=True)
        shutil.copy(ROOT / "examples" / folder / name, tmp_path / folder / name)
    return tmp_path / "scenarios" / "s_curve.yaml"


def test_a_scenario_s_check_has_what_its_forms_show_and_offer(tmp_path):
    """The Design view's forms show a scenario as it's written (whether or not it loads) and
    offer what it can be: each task's controllers, the numbers a seed can vary, and its robot's
    localizers and sensors, its robot and field as the workspace has them."""
    from vexsim.bench.scenario import CONTROLLER_KINDS
    from vexsim.physics.params import PARAM_GROUPS, scalar_fields

    path = _scenario_workspace(tmp_path)
    text = path.read_text(encoding="utf-8")
    checked = check_text(text, "scenario", path.parent, tmp_path)
    assert checked.issues == [] and checked.config.task.type == "follow"
    assert checked.written == yaml.safe_load(text)  # as written: no defaults filled in
    assert "settle_window_s" not in checked.written and checked.config.settle_window_s == 0.5
    choices = checked.choices
    assert choices["controller_kinds"] == {t: list(k) for t, k in CONTROLLER_KINDS.items()}
    keys = [f"{group}.{name}" for group in PARAM_GROUPS for name in scalar_fields(group)]
    assert list(choices["params"]) == keys  # every number a robot's overrides set
    assert choices["params"]["wheel.omni.lateral_mu"] > 0  # the model's own
    assert choices["params"]["thermal.initial_c"] == 25  # the room's: a range to vary starts there
    assert choices["robot_path"] == "robots/full_omni_6m.yaml" and choices["field_path"] is None
    assert choices["robot"] == {
        "localizers": ["drive encoders", "drive encoders + IMU", "tracking wheels + IMU"],
        "imu_ports": [10],
        "rotation_ports": [11, 12],
    }
    fielded = text.replace("noise: default", "field: ../fields/v5rc_empty.yaml\nnoise: default")
    assert check_text(fielded, "scenario", path.parent, tmp_path).choices["field_path"] == (
        "fields/v5rc_empty.yaml"
    )

    # one that doesn't load is still shown as it's written; its robot's facts need the robot
    broken = text.replace("time_limit_s: 10", "time_limit_s: -1").replace("full_omni", "gone")
    checked = check_text(broken, "scenario", path.parent, tmp_path)
    assert checked.config is None and checked.written["time_limit_s"] == -1
    assert checked.choices["robot"] is None and checked.choices["robot_path"] is None
    assert check_text(text, "scenario").choices["robot"] is None  # (no folder: not looked for)
    # what JSON can't have, as its text: a date, a number that isn't finite, a key that's a number
    odd = check_text(text + "when: 2026-12-08\nhow_far: .inf\n7: seven\n", "scenario").written
    assert (odd["when"], odd["how_far"], odd["7"]) == ("2026-12-08", "inf", "seven")
    # YAML that doesn't read, or isn't a mapping: nothing to show
    assert check_text("robot: [", "scenario").written is None
    assert check_text("- robot\n", "scenario").written is None


def test_a_scenario_is_checked_for_what_a_trial_would_fail_on(tmp_path):
    """A parameter to vary that no robot has, a localizer the robot's sensors don't allow and a
    tracking wheel liftoff on a port with no rotation sensor are errors (a trial would fail on
    each), where they're written; an IMU bias step where there's no IMU is a warning."""
    path = _scenario_workspace(tmp_path)
    text = path.read_text(encoding="utf-8")

    def issues(*changes: tuple[str, str]) -> list[tuple[str, str, int, str]]:
        changed = text
        for old, new in changes:
            assert old in changed
            changed = changed.replace(old, new)
        checked = check_text(changed, "scenario", path.parent, tmp_path)
        return [(i.severity, i.location, i.span.line, i.message) for i in checked.issues]

    from vexsim.physics.params import scalar_fields

    params = ("wheel.omni.lateral_mu: [0.15, 0.25]", "wheel.omni.lateral_mu: [0.15, 0.25]\n    ")
    has = ", ".join(scalar_fields("wheel.omni"))
    ((_, where, line, message),) = issues((params[0], params[1] + "wheel.omni.grip: [1, 2]"))
    assert (where, line, message) == (
        "randomize.params.wheel.omni.grip",
        26,
        f"wheel.omni has no 'grip' (it has {has})",
    )
    ((_, where, line, message),) = issues((params[0], params[1] + "gear.ratio: [1, 2]"))
    assert (where, line) == ("randomize.params.gear.ratio", 26)
    assert message.startswith("there's no 'gear' to vary (groups: motor, thermal, ")
    ((_, where, line, message),) = issues((params[0], params[1] + "motor.zero_voltage: [0, 1]"))
    assert (where, line) == ("randomize.params.motor.zero_voltage", 26)
    words = "brake_mode, no_hold, short, coast"
    assert message == f"motor.zero_voltage is a word ({words}), not a number to vary"
    found = issues(("drive encoders + IMU]", "drive encoders + IMU, tracking wheels + IMU + GPS]"))
    assert found == [
        ("error", "localizers[2]", 26, "the robot has no 'tracking wheels + IMU + GPS' localizer "
         "(its baselines: drive encoders, drive encoders + IMU, tracking wheels + IMU)"),
    ]  # fmt: skip
    push = "  - {type: push, at_s: 1.2, duration_s: 0.3, force_n: [0, 25]}\n"
    lifted = "  - {type: tracking_wheel_liftoff, at_s: 1, duration_s: 0.2, port: 13}\n"
    biased = "  - {type: imu_bias_step, at_s: 1, deg_per_s: 0.5, port: 3}\n"
    assert issues((push, push + lifted + biased)) == [
        ("error", "disturbances[1].port", 20,
         "port 13 isn't one of the robot's rotation sensors (11, 12)"),
        ("warning", "disturbances[2].port", 21,
         "the robot has no IMU on port 3, so nothing changes (its IMUs: 10)"),
    ]  # fmt: skip
    fine = lifted.replace("port: 13", "port: 11") + biased.replace(", port: 3", "")
    assert issues((push, push + fine)) == []
    # a robot that doesn't load can't be asked: only what's wrong with it is said
    assert [where for _, where, _, _ in issues(("full_omni", "gone"), (push, push + lifted))] == [
        "robot"
    ]
    # a disturbance's type that isn't a word: the scenario's own check says so; no crash here
    odd = "  - {type: [push], at_s: 1.2, port: 3}\n"
    assert all(where != "disturbances[1].port" for _, where, _, _ in issues((push, push + odd)))
    # an alias inside what it names: the check answers (the forms get null where it repeats)
    looped = check_text(text + "loop: &l [*l]\n", "scenario", path.parent, tmp_path)
    assert looped.written is not None and looped.written["loop"] == [None]


def test_a_benchmark_of_robot_code_alone_asks_for_no_localizer(tmp_path):
    """Robot code (pros, vexsim_motions) localizes itself: a benchmark of it alone builds no
    localizer, so one its robot hasn't isn't an error."""
    path = _scenario_workspace(tmp_path)
    text = path.read_text(encoding="utf-8").replace(
        "drive encoders + IMU]", "drive encoders + IMU, tracking wheels + IMU + GPS]"
    )
    assert "localizers[2]" in [
        i.location for i in check_text(text, "scenario", path.parent, tmp_path).issues
    ]
    native = (
        text.split("controllers:")[0] + "controllers:\n  - {name: code, kind: pros, project: p}\n"
    )
    found = check_text(native, "scenario", path.parent, tmp_path).issues
    assert "localizers[2]" not in [i.location for i in found]


def test_a_scenario_s_summary_says_what_each_seed_varies():
    from vexsim.app.benchmarks import describe_randomized, describe_scenario
    from vexsim.bench.scenario import validate_scenario

    s_curve = ROOT / "examples" / "scenarios" / "s_curve.yaml"
    checked = check_text(s_curve.read_text(encoding="utf-8"), "scenario")
    varies = [
        "where the robot really starts: off by 0.5 in and 1° (standard deviations)",
        "battery charge 60% to 100%",
        "wheel.omni.lateral_mu 0.15 to 0.25",
    ]
    assert [line for line in checked.summary if line.startswith("each seed varies ")] == [
        f"each seed varies {what}" for what in varies
    ]
    assert describe_randomized(validate_scenario(s_curve).config.randomize) == varies
    assert describe_scenario(s_curve, ROOT)["randomized"] == varies  # as the Bench page says it


def test_a_scenario_s_summary_says_how_its_trials_are_run():
    text = (ROOT / "examples" / "scenarios" / "s_curve.yaml").read_text(encoding="utf-8")
    plain = check_text(text, "scenario").summary
    text += "robot_seeds: [0, 1]\nrun_seeds: [4, 5, 6]\nrules: override\ncheck_awp: true\n"
    text += "assume: {voltage_cap: [none, rated]}\n"
    said = check_text(text, "scenario").summary
    assert [line for line in said if line not in plain] == [
        "seeds: 2 robots, 3 runs of each",
        "motor rules: override",
        "under each voltage cap: none, rated",
        "checks the perimeter 15 s in",
    ]


def test_a_robot_s_summary_has_each_sensors_own_errors_and_the_cornering_limit(robot_data):
    from vexsim.config.loader import validate_robot
    from vexsim.config.summary import robot_summary

    plain = robot_summary(validate_robot(robot_data).config)
    robot_data["drivetrain"]["max_lateral_accel"] = 25
    imu = next(s for s in robot_data["sensors"] if s["type"] == "imu")
    imu |= {"scale_error_cw": -0.009, "scale_error_ccw": -0.007}
    robot_data["sensors"].append(
        {"type": "distance", "port": 14, "pos_in": [6, 0], "latency_ms": 19, "scale": 0.02}
    )
    said = robot_summary(validate_robot(robot_data).raise_for_errors())
    added = "\n".join(line for line in said if line not in plain)
    assert "routes turn it no harder than 25 in/s^2 sideways, at speed" in added
    assert "cw -0.9%, ccw -0.7%" in added
    assert "19 ms late, reads +2% and +0 in" in added


def test_a_new_scenario_starts_from_a_task_for_a_robot(tmp_path):
    from vexsim.app.configs import TASK_STARTS, new_scenario
    from vexsim.bench.scenario import CONTROLLER_KINDS, load_scenario

    robot = tmp_path / "robots" / "bot.yaml"
    robot.parent.mkdir()
    robot.write_text(ROBOT, encoding="utf-8")
    field = tmp_path / "fields" / "empty.yaml"
    field.parent.mkdir()
    field.write_text("size_in: [144, 144]\nelements: []\n", encoding="utf-8")
    for task in TASK_STARTS:  # each loads as `vexsim bench` loads it, with the task's controllers
        path = tmp_path / "scenarios" / f"{task}.yaml"
        text = new_scenario(path, f"Try a {task}", robot, field, task, f"scenarios/{task}.yaml")
        assert path.read_text(encoding="utf-8") == text
        assert f"vexsim bench scenarios/{task}.yaml" in text
        checked = check_text(text, "scenario")
        assert checked.issues == [], task
        loaded = load_scenario(path)
        assert loaded.path(loaded.scenario.robot) == robot.resolve()
        assert loaded.path(loaded.scenario.field) == field.resolve()
        assert loaded.scenario.task.type == task and loaded.scenario.name == f"Try a {task}"
        assert {c.kind for c in loaded.controllers} <= set(CONTROLLER_KINDS[task])
    beside = new_scenario(tmp_path / "s.yaml", 'A "quoted": name', robot, None, "drive")
    assert "robot: robots/bot.yaml\nstart:" in beside and "field:" not in beside
    assert check_text(beside, "scenario").config.name == 'A "quoted": name'

    with pytest.raises(PatchError, match="already there"):
        new_scenario(tmp_path / "s.yaml", "Again", robot, None, "drive")  # never over a file
    with pytest.raises(PatchError, match="isn't a YAML file name"):
        new_scenario(tmp_path / "s.txt", "S", robot, None, "drive")
    with pytest.raises(PatchError, match="empty.yaml isn't a robot config"):
        new_scenario(tmp_path / "t.yaml", "S", field, None, "drive")
    with pytest.raises(PatchError, match="no task 'spin'"):
        new_scenario(tmp_path / "t.yaml", "S", robot, None, "spin")
    assert not (tmp_path / "t.yaml").exists()


def test_files_are_written_back_in_their_own_line_endings(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_bytes(b"\xef\xbb\xbf" + ROBOT.replace("\n", "\r\n").encode())
    read = read_config(path)
    assert read.text == ROBOT and read.crlf and read.bom
    version = write_config(path, patch_text(read.text, [Edit("body.mass_kg", 7)]), read)
    raw = path.read_bytes()
    assert raw.startswith(b"\xef\xbb\xbf") and b"\r\n  mass_kg: 7\r\n" in raw
    assert raw.count(b"\n") == raw.count(b"\r\n") and version != read.version
    assert read_config(path).version == version


def test_fitted_values_go_under_overrides():
    values = {"wheel.omni.lateral_mu": 0.283456789, "battery.internal_resistance_ohm": 1.5e-5}
    added = set_overrides("body:\n  mass_kg: 6  # kg\ndrivetrain: {}", values)
    assert added == (
        "body:\n  mass_kg: 6  # kg\ndrivetrain: {}\noverrides:\n"
        "  wheel.omni.lateral_mu: 0.283457\n  battery.internal_resistance_ohm: 1.5e-05\n"
    )
    assert yaml.safe_load(added)["overrides"]["battery.internal_resistance_ohm"] == 1.5e-5
    assert format_override(1e-5) == "1.0e-05"  # YAML reads 1e-05 as text
    block = "overrides:\n  wheel.omni.lateral_mu: 0.2  # guess\n  motor.kt: 1.1\nbody: {}\n"
    assert set_overrides(block, values) == (
        "overrides:\n  wheel.omni.lateral_mu: 0.283457  # guess\n  motor.kt: 1.1\n"
        "  battery.internal_resistance_ohm: 1.5e-05\nbody: {}\n"
    )  # changed in place, comments kept; the new key after the others
    empty = "overrides:   # fitted below\nbody: {}\n"
    assert set_overrides(empty, {"a.b": 2}) == "overrides:\n  a.b: 2\nbody: {}\n"
    assert set_overrides("overrides: {}\n", {"a.b": 2, "c.d": 3}) == "overrides: {a.b: 2, c.d: 3}\n"
    flow = "overrides: {a.b: 1}\r\nbody: {}\r\n"
    assert set_overrides(flow, {"c.d": 3}) == "overrides: {a.b: 1, c.d: 3}\r\nbody: {}\r\n"
    with pytest.raises(PatchError, match="anchor or an alias"):
        set_overrides("overrides: &o\n  a.b: 1\n", {"a.b": 2})
    with pytest.raises(PatchError, match="isn't a mapping"):
        set_overrides("overrides: [1]\n", {"a.b": 2})


def test_the_server_opens_scenarios_in_their_editor_and_makes_new_ones(tmp_path):
    """A benchmark scenario opens in the config editor, checked as it's typed and changed in
    place as a robot is; "New scenario…" writes one to start from (never over a file) that the
    workspace lists and the Bench page describes."""
    pytest.importorskip("fastapi")
    import shutil

    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN, authorized
    from vexsim.ui.server import create_app

    examples = ROOT / "examples"
    for folder, name in (("robots", "full_omni_6m.yaml"), ("fields", "v5rc_empty.yaml")):
        (tmp_path / folder).mkdir()
        shutil.copy(examples / folder / name, tmp_path / folder / name)
    (tmp_path / "scenarios").mkdir()
    shutil.copy(examples / "scenarios" / "s_curve.yaml", tmp_path / "scenarios")
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        opened = client.get("/api/config", params={"path": "scenarios/s_curve.yaml"}).json()
        assert opened["kind"] == "scenario" and opened["check"]["issues"] == []
        assert opened["check"]["summary"][0] == "S-curve under a mid-path shove"
        assert opened["check"].get("robot") is None  # nothing for the diagram to draw
        text = opened["text"]
        typed = text.replace("time_limit_s: 10", "time_limit_s: -1")
        checked = client.post("/api/config/check", json={"kind": "scenario", "text": typed})
        (issue,) = checked.json()["issues"]
        assert issue["location"] == "time_limit_s" and issue["span"]["line"] == 13
        # a controller's options, set in place (the rest of the file as it was) and checked
        edit = {"location": "controllers[2].options.odometry", "op": "set", "value": "tracking"}
        request = {"kind": "scenario", "text": text, "edits": [edit]}
        patched = client.post("/api/config/patch", json=request).json()
        (issue,) = patched["check"]["issues"]
        assert issue["location"] == "controllers[2].options" and issue["span"]["line"] == 33
        assert "odometry must be one of tracking_wheels, drive" in issue["message"]
        edit["value"] = "tracking_wheels"
        patched = client.post("/api/config/patch", json=request).json()
        assert patched["check"]["issues"] == []
        assert "options: {odometry: tracking_wheels}" in patched["text"]
        assert patched["text"].count("\n") == text.count("\n")

        new = {"path": "scenarios/turn.yaml", "name": "Turn", "robot": "robots/full_omni_6m.yaml"}
        new.update(field="fields/v5rc_empty.yaml", task="turn_to_heading")
        made = client.post("/api/scenarios/new", json=new)
        assert made.status_code == 200 and made.json() == {"path": "scenarios/turn.yaml"}
        written = (tmp_path / "scenarios" / "turn.yaml").read_text(encoding="utf-8")
        assert "robot: ../robots/full_omni_6m.yaml\nfield: ../fields/v5rc_empty.yaml\n" in written
        opened = client.get("/api/config", params={"path": "scenarios/turn.yaml"}).json()
        assert opened["kind"] == "scenario" and opened["check"]["issues"] == []
        items = client.get("/api/workspace").json()["items"]
        assert {"kind": "scenario", "path": "scenarios/turn.yaml"}.items() <= next(
            item for item in items if item["path"] == "scenarios/turn.yaml"
        ).items()
        info = client.get("/api/bench/scenario", params={"path": "scenarios/turn.yaml"}).json()
        assert info["name"] == "Turn" and [c["kind"] for c in info["controllers"]] == ["turn_pid"]

        def refused(**change) -> str:
            answer = client.post("/api/scenarios/new", json={**new, **change})
            assert answer.status_code == 422
            return answer.json()["detail"]

        assert "already there" in refused()  # never over a file
        assert "outside the workspace" in refused(path="../turn.yaml")
        assert "doesn't exist" in refused(path="scenarios/b.yaml", robot="robots/gone.yaml")
        assert "isn't a robot config" in refused(path="scenarios/b.yaml", robot=new["field"])
        bad_task = client.post("/api/scenarios/new", json={**new, "task": "spin"})
        assert bad_task.status_code == 422
        assert not (tmp_path / "scenarios" / "b.yaml").exists()


def test_the_server_finds_a_scenario_s_robot_and_field_from_its_folder(tmp_path):
    """The editor's check of a scenario (sent with its path) looks for its robot and field as
    `vexsim bench` does, from the scenario's folder, so a missing one is an error at its line,
    not "no problems"; so does the check of a scenario as it's opened, and the Bench page."""
    pytest.importorskip("fastapi")
    import shutil

    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN, authorized
    from vexsim.ui.server import create_app

    (tmp_path / "robots").mkdir()
    shutil.copy(ROOT / "examples" / "robots" / "full_omni_6m.yaml", tmp_path / "robots")
    (tmp_path / "scenarios").mkdir()
    text = (
        "name: Drive\nrobot: ../robots/full_omni_6m.yaml\nfield: ../fields/gone.yaml\n"
        "task: {type: drive, distance_in: 24}\n"
    )
    (tmp_path / "scenarios" / "drive.yaml").write_text(text, encoding="utf-8")
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        why = "../fields/gone.yaml isn't there (paths are from the scenario's folder)"
        gone = [("field", 3, why)]

        def placed(check: dict) -> list[tuple[str, int, str]]:
            return [(i["location"], i["span"]["line"], i["message"]) for i in check["issues"]]

        opened = client.get("/api/config", params={"path": "scenarios/drive.yaml"}).json()
        assert placed(opened["check"]) == gone
        request = {"kind": "scenario", "text": text, "path": "scenarios/drive.yaml"}
        assert placed(client.post("/api/config/check", json=request).json()) == gone
        fixed = {**request, "text": text.replace("field: ../fields/gone.yaml\n", "")}
        assert client.post("/api/config/check", json=fixed).json()["issues"] == []
        unplaced = client.post("/api/config/check", json={"kind": "scenario", "text": text})
        assert unplaced.json()["issues"] == []  # no path: nothing to look for them from
        outside = client.post("/api/config/check", json={**request, "path": "../drive.yaml"})
        assert outside.status_code == 400 and "outside the workspace" in outside.json()["detail"]
        # the Bench page says so too, before anything runs
        info = client.get("/api/bench/scenario", params={"path": "scenarios/drive.yaml"})
        assert info.status_code == 422
        assert info.json()["error"] == "fields/gone.yaml: invalid field config"
        bench = {"kind": "bench", "scenario": "scenarios/drive.yaml", "seeds": 1, "workers": 1}
        started = client.post("/api/jobs", json=bench)
        assert started.status_code == 422 and "invalid field config" in started.json()["error"]


def test_the_server_gives_a_scenario_s_forms_what_they_show_and_offer(tmp_path):
    """Opened, checked or changed by its forms (with its path), a scenario comes with itself as
    it's written and as it loads, and what its forms offer: its robot's localizers and ports,
    found from its folder, so a change of robot is checked at once."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN, authorized
    from vexsim.ui.server import create_app

    _scenario_workspace(tmp_path)
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        path = "scenarios/s_curve.yaml"
        opened = client.get("/api/config", params={"path": path}).json()
        check, text = opened["check"], opened["text"]
        assert check["scenario"]["task"]["type"] == "follow"
        assert check["scenario"]["settle_window_s"] == 0.5  # as it loads: defaults filled in
        assert check["written"] == yaml.safe_load(text)  # as it's written
        assert "settle_window_s" not in check["written"]
        choices = check["choices"]
        assert choices["robot_path"] == "robots/full_omni_6m.yaml"
        assert choices["robot"]["rotation_ports"] == [11, 12]
        assert choices["controller_kinds"]["drive"] == ["profiled_trapezoid", "profiled_scurve"]
        typed = {"kind": "scenario", "text": text, "path": path}
        assert client.post("/api/config/check", json=typed).json()["choices"] == choices

        # a form's change, checked from the scenario's folder: the robot it names now isn't there
        edit = {"location": "robot", "op": "set", "value": "../robots/gone.yaml"}
        request = {"kind": "scenario", "text": text, "edits": [edit], "path": path}
        patched = client.post("/api/config/patch", json=request).json()
        assert "robot: ../robots/gone.yaml\n" in patched["text"]
        (issue,) = patched["check"]["issues"]
        assert (issue["location"], issue["span"]["line"]) == ("robot", 10)
        assert patched["check"]["choices"]["robot"] is None
        assert patched["check"]["written"]["robot"] == "../robots/gone.yaml"
        unplaced = client.post("/api/config/patch", json={**request, "path": None}).json()
        assert unplaced["check"]["issues"] == []  # no path: nothing to look for it from
        outside = client.post("/api/config/patch", json={**request, "path": "../s.yaml"})
        assert outside.status_code == 400 and "outside the workspace" in outside.json()["detail"]
        # a robot or field config has none of a scenario's
        robot = client.get("/api/config", params={"path": "robots/full_omni_6m.yaml"}).json()
        assert robot["check"]["written"] is None and robot["check"]["choices"] is None
        assert robot["check"]["scenario"] is None and robot["check"]["robot"] is not None
