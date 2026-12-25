"""Phase 23. Motor inventories, the competition field and reproducible trials."""

import csv
import json
import math
import shutil
from types import SimpleNamespace

import pytest
import yaml

from examples.scripts.override_checks import crossings
from tests.conftest import ROOT
from vexsim.bench.motions import robot_options
from vexsim.bench.placement import place_field, placement_problems
from vexsim.bench.report import write_report
from vexsim.bench.runner import run_bench
from vexsim.bench.scenario import Randomize, load_scenario, validate_scenario
from vexsim.cli import main
from vexsim.config import load_field, load_robot, validate_field, validate_robot
from vexsim.config.issues import ConfigError
from vexsim.config.yaml_io import load_yaml_file
from vexsim.runtime.simulation import Simulation

ROBOTS = ROOT / "examples/robots"
SCENARIOS = ROOT / "examples/scenarios"
FIELD = ROOT / "examples/fields/override_2026-27.yaml"
TANK = ROBOTS / "override_tank_55w.yaml"
OMNI = ROBOTS / "full_omni_6m.yaml"


def test_motor_profiles_and_independent_violations():
    data = load_yaml_file(OMNI)
    data["rules"] = "override"
    assert len(validate_robot(data).errors) == 1
    data["mechanisms"] = {"arm": {"motors": [7, -8, 9], "cartridge": "red"}}
    report = validate_robot(data)
    assert {issue.location for issue in report.errors} == {"rules", "drivetrain.gearing"}
    assert (report.config.total_w, report.config.drive_w) == (99, 66)
    assert validate_robot(data, rules="pinnacle").ok
    assert data["rules"] == "override"
    data["unplugged_motors"] = [{"power_w": 5.5}]
    assert len(validate_robot(data, rules="pinnacle").errors) == 1
    assert not validate_robot(data, rules="unknown").ok


def test_gear_ratios_do_not_change_nameplate_power_and_unplugged_motors_do_not_drive():
    data = load_yaml_file(TANK)
    data["unplugged_motors"] = [{"power_w": 5.5, "drive": True}]
    assert "60.5 W" in validate_robot(data).errors[0].message
    data["unplugged_motors"] = [{"power_w": 11}]
    data["mechanisms"] = {"lift": {"motors": [7, -8], "cartridge": "red", "motors_5_5w": [8]}}
    cfg = load_robot(data)
    assert (cfg.drive_w, cfg.total_w) == (55, 82.5)
    data["mechanisms"]["lift"]["powered_by_drive"] = True
    assert "R11b" in validate_robot(data).errors[0].message
    assert validate_robot(data, rules="pinnacle").ok
    data["mechanisms"]["lift"]["motors"] = [-1, 8]
    assert not validate_robot(data, rules="pinnacle").ok


def test_mounted_six_bar_lift_motor_counts_even_when_unplugged():
    for name in ("1239e_six_bar_cad", "1239e_six_bar_cad_match"):
        path = ROBOTS / f"{name}.yaml"
        config = load_robot(path)
        assert (config.drive_w, config.total_w) == (55, 99)
        assert len(validate_robot(path, rules="override").errors) == 1
        assert validate_robot(path, rules="pinnacle").ok
    modified = load_robot(ROBOTS / "override_1239e_six_bar.yaml")
    assert (modified.drive_w, modified.total_w) == (55, 88)
    for name in ("hdrive_5m", "mecanum_4m", "xdrive_4m"):
        assert validate_robot(ROBOTS / f"{name}.yaml", rules="override").ok


def test_too_much_motor_power_is_said_without_rules_too():
    """Only the drive's motors were added up: 1239E's six-bar, 99 W, checked clean."""

    def said(rules=None, drive=(), **data):
        text = {**load_yaml_file(OMNI), **data}  # six 11 W motors on its drive
        text["drivetrain"]["gearing"]["left"]["motors"] += drive
        report = validate_robot(text, rules=rules)
        return [(i.severity, i.location, i.message) for i in report.issues]

    def lift(*motors):
        return {"lift": {"motors": list(motors), "cartridge": "red"}}

    assert said(mechanisms=lift(7, 8)) == []  # 88 W: all of the usual budget
    ((severity, where, message),) = said(mechanisms=lift(7, 8, 9))
    assert (severity, where) == ("warning", "mechanisms")
    assert "all its motors together (99 W) exceed the usual 88 W" in message
    unplugged = {"mechanisms": lift(7, 8), "unplugged_motors": [{"power_w": 5.5}]}
    ((severity, where, message),) = said(**unplugged)
    assert (severity, where) == ("warning", "mechanisms")
    assert "(93.5 W, unplugged ones included)" in message
    # the drive over it on its own is said once, of the drive; a season's rules have their own say
    ((_, where, message),) = said(drive=[7, 8, 9], mechanisms=lift(14))
    assert where == "drivetrain.gearing" and "9 drive motors (99 W)" in message
    assert said("pinnacle", mechanisms=lift(7, 8, 9)) == []
    assert [where for _, where, _ in said("override", mechanisms=lift(7, 8, 9))] == [
        "rules",
        "drivetrain.gearing",
    ]


def test_reference_drive_and_export_use_the_actual_mixed_gearing():
    tank = load_robot(TANK)
    assert tank.rules == "override" and tank.drive_w == tank.total_w == 55
    assert robot_options(tank)["motors_5_5w"] == "3,6"
    reference, mixed = crossings(load_robot(OMNI)), crossings(tank)
    assert [round(100 * (b / a - 1), 1) for a, b in zip(reference, mixed, strict=True)] == [
        7.0,
        4.3,
    ]


def test_every_original_scenario_has_a_comparable_override_twin():
    for path in SCENARIOS.glob("*.yaml"):
        if path.name.startswith("override_"):
            continue
        twin = load_scenario(path.with_name("override_" + path.name))
        scenario = twin.scenario
        assert scenario.rules == "override"
        robot = load_robot(twin.path(scenario.robot), rules=scenario.rules)
        assert robot.drive_w == 55
        omit = {"name", "description", "rules", "robot"}
        assert scenario.model_dump(exclude=omit) == load_scenario(path).scenario.model_dump(
            exclude=omit
        )


def test_cli_profiles_and_benchmark_preflight(capsys, tmp_path):
    assert main(["validate-config", str(OMNI), "--rules", "override"]) == 1
    assert "exceeds 55 W" in capsys.readouterr().out
    assert main(["validate-config", str(TANK), "--field", str(FIELD), "--strict"]) == 0
    assert main(["run", str(OMNI), "--rules", "override", "--headless"]) == 1
    assert "exceeds 55 W" in capsys.readouterr().out
    path = SCENARIOS / "pose_approach.yaml"
    with pytest.raises(ConfigError):
        run_bench(path, [0], rules="override", workers=1)
    assert main(["bench", str(path), "--rules", "override", "--out", str(tmp_path)]) == 1
    assert not (tmp_path / "trials.csv").exists()
    result = run_bench(path, [0], rules="pinnacle", workers=1)
    assert result.settings()["rules"] == "pinnacle"
    assert result.total_w == 66


def test_field_inventory_heights_markings_and_automatic_strip():
    report = validate_field(FIELD)
    assert not report.issues
    field = report.config
    assert field.size_in == (140.4, 140.4) and field.gps_strip is None
    goals = {o.name for o in field.obstacles if "goal" in o.name and o.solid}
    assert len(goals) == 9
    toggles = [o for o in field.obstacles if "toggle" in o.name]
    assert {o.wall for o in toggles} == {"top", "bottom", "left", "right"}
    assert all(o.bottom_in > 10.6 and o.solid for o in toggles)
    assert len({o.name for o in field.obstacles if "loader" in o.name}) == 4
    assert len({o.name for o in field.obstacles if o.placement == "piece"}) == 20
    for role, count in (("load_zone", 8), ("midfield", 4), ("divider", 2)):
        lines = [e for e in field.elements if e.type == "autonomous_line" and e.role == role]
        assert len(lines) == count and all(e.length_in > 0 for e in lines)


def test_bounded_layouts_replay_per_assembly_and_follow_walls():
    field = load_field(FIELD)
    r = Randomize(fix_field_offsets=True, field_size_in=(140.4, 144), piece_offset_in=0.2)
    moved, layout = place_field(field, r, 10, 5)
    assert layout == place_field(field, r, 20, 5)[1]
    assert layout != place_field(field, r, 10, 6)[1]
    assert 140.4 <= moved.size_in[0] <= 144
    assert len(layout["offsets_in"]) == 37
    for a, b in zip(field.obstacles, moved.obstacles, strict=True):
        dx, dy = layout["offsets_in"][a.placement_group or a.name]
        assert math.hypot(dx, dy) <= (0.2 if a.placement == "piece" else 1)
        if a.wall in ("left", "right"):
            assert dx == 0
            assert 70.2 - abs(a.pos_in[0]) == pytest.approx(moved.size_in[0] / 2 - abs(b.pos_in[0]))
        elif a.wall:
            assert dy == 0
        else:
            assert b.pos_in == pytest.approx((a.pos_in[0] + dx, a.pos_in[1] + dy))
    assert place_field(field, Randomize(element_offset_in=0, piece_offset_in=0), 0, None) == (
        field,
        {},
    )


def test_real_piece_and_obstacle_offsets_are_independent():
    field = load_field(
        {
            "elements": [
                dict(type="piece", pos_in=[0, 0], mass_kg=0.1, diameter_in=1),
                dict(type="obstacle", shape="circle", pos_in=[10, 0], diameter_in=2),
            ]
        }
    )
    moved, _ = place_field(field, Randomize(piece_offset_in=1), 12, None)
    assert moved.obstacles == field.obstacles
    assert 0 < math.hypot(*moved.pieces[0].pos_in) <= 1
    for bad in (
        {"piece_offset_in": -1},
        {"field_size_in": [144, 140]},
        {"field_xy_in": 1, "element_offset_in": 1},
    ):
        data = load_yaml_file(SCENARIOS / "override_field_drive.yaml")
        data["randomize"] = bad
        assert not validate_scenario(data).ok


def test_a_scripted_robots_whole_path_moves_with_its_start():
    """It started where it was moved to, then drifted to where the file has it as it waited, and
    followed the path as written."""
    field = load_field(ROOT / "examples/fields/scripted_match.yaml")
    moved, layout = place_field(field, Randomize(element_offset_in=1), 3, None)
    was, now = field.obstacles[0], moved.obstacles[0]
    dx, dy = layout["offsets_in"][was.name]
    assert math.hypot(dx, dy) > 0.5
    assert len(now.trajectory) == len(was.trajectory) == 4
    for (t, x, y), at in zip(was.trajectory, now.trajectory, strict=True):
        assert at == pytest.approx((t, x + dx, y + dy))
    assert now.trajectory[0][1:] == pytest.approx(now.pos_in)  # it waits where it starts


@pytest.mark.parametrize("name", ["v5rc_override", "v5rc_override_skills"])
def test_the_older_override_fields_take_offsets_and_other_sizes(name):
    """They didn't say what's on a wall or on a goal: a seed in three put a loader outside, pins
    came up to 1.8 in off their goals, and other walls left the loaders behind."""
    field = load_field(ROOT / f"examples/fields/{name}.yaml")
    goals = {o.pos_in: o.name for o in field.obstacles if "goal" in o.name and "pin" not in o.name}
    changes = Randomize(element_offset_in=1, piece_offset_in=1, field_size_in=(138, 144))
    assert placement_problems(field, changes) == []
    for seed in range(12):
        moved, layout = place_field(field, changes, seed, None)
        half, on_goals = moved.size_in[0] / 2, 0
        for a, b in zip(field.obstacles, moved.obstacles, strict=True):
            dx, dy = (v - u for u, v in zip(a.pos_in, b.pos_in, strict=True))
            if "loader" in a.name or "wall stack" in a.name:  # as far from its wall as before
                out = 0 if abs(a.pos_in[0]) > abs(a.pos_in[1]) else 1
                if "loader" in a.name:
                    out = 0
                assert half - abs(b.pos_in[out]) == pytest.approx(70.2 - abs(a.pos_in[out]))
                assert abs((dy, dx)[out]) <= 1
            elif a.name.startswith(("pin on", "scored")):  # with the goal it stands on
                on_goals += 1
                assert (dx, dy) == pytest.approx(layout["offsets_in"][goals[a.pos_in]])
        assert on_goals >= 12
    still, _ = place_field(field, Randomize(piece_offset_in=1), 0, None)
    kept = {a.name for a, b in zip(field.obstacles, still.obstacles, strict=True) if a == b}
    assert "neutral goal 1" in kept and "red loader 1" in kept
    assert not any("wall stack" in n or n.startswith("pin or cup") for n in kept)


def two_inch_posts(*parts: dict):
    """A 140.4 in field of 2 in posts, each as its part says."""
    post = dict(type="obstacle", shape="circle", diameter_in=2, solid=False)
    return load_field({"size_in": [140.4, 140.4], "elements": [{**post, **p} for p in parts]})


@pytest.mark.parametrize("order", [1, -1])
def test_a_group_moves_as_one_on_the_wall_any_of_it_names(order):
    """A loader says which wall it's on, and the pin on it only that it's the loader's: the pin
    was checked as if it could go anywhere (the scenario refused), and stayed behind when the
    wall moved."""
    parts = [
        dict(name="loader", wall="right", pos_in=[69.2, 40]),
        dict(name="pin", placement_group="loader", pos_in=[69, 40.1], bottom_in=5),
    ]
    field = two_inch_posts(*parts[::order])
    changes = Randomize(element_offset_in=2, field_size_in=(138, 144))
    assert placement_problems(field, changes) == []
    for seed in range(40):
        moved, layout = place_field(field, changes, seed, None)
        across, along = layout["offsets_in"]["loader"]
        assert across == 0 and abs(along) <= 2
        for was, now in zip(field.obstacles, moved.obstacles, strict=True):
            x = was.pos_in[0] + (moved.size_in[0] - 140.4) / 2
            assert now.pos_in == pytest.approx((x, was.pos_in[1] + along))


def test_a_group_is_checked_as_it_is_moved():
    """As far as its first part can be off: a pin's 3 in took the goal it's listed before
    outside on one seed in twelve, with nothing said."""
    pin = dict(name="pin", placement_group="goal", placement="piece", pos_in=[66, 0], bottom_in=5)
    goal = dict(name="goal", pos_in=[68, 0])
    changes = Randomize(element_offset_in=0, piece_offset_in=3)
    (error,) = placement_problems(two_inch_posts(pin, goal), changes)
    assert error.severity == "error" and error.location == "randomize.piece_offset_in"
    assert "an offset of up to 3 in can put 'goal' outside the walls" in error.message
    with pytest.raises(ValueError, match="outside the walls"):
        for seed in range(100):
            place_field(two_inch_posts(pin, goal), changes, seed, None)
    assert placement_problems(two_inch_posts(goal, pin), changes) == []  # a goal's, which is 0


def test_a_layout_is_refused_with_what_would_help():
    said = "say in the field which wall"
    past_the_end = Randomize(element_offset_in=40)  # the loaders already say which wall it is
    (error,) = placement_problems(load_field(FIELD), past_the_end)
    assert error.message.endswith(
        "make it smaller, or say in the field which wall a fixed object "
        "is on (wall: left, right, top or bottom), and it only slides "
        "along that"
    )  # (the goals)
    loader = dict(name="loader", wall="right", pos_in=[69.2, 60])
    (error,) = placement_problems(two_inch_posts(loader), Randomize(element_offset_in=12))
    assert said not in error.message and error.message.endswith("make it smaller")
    (error,) = placement_problems(two_inch_posts(loader), Randomize(field_size_in=110))
    assert said not in error.message and "110 in apart, 'loader' would be" in error.message
    # one name on two walls: moved as one, along the first's
    other = dict(name="loader", wall="top", pos_in=[0, 69.2])
    (error,) = placement_problems(two_inch_posts(loader, other), Randomize(element_offset_in=2))
    assert said not in error.message and "give what's on each wall its own name" in error.message
    other["name"] = "top loader"
    assert placement_problems(two_inch_posts(loader, other), Randomize(element_offset_in=2)) == []


# a field whose author said nothing of what's on what: a loader at the wall, a pin on a goal
UNSAID = """\
version: 1
size_in: [140.4, 140.4]
elements:
  - {type: obstacle, name: loader, shape: rect, pos_in: [69.55, 40], size_in: [1.3, 4.66]}
  - {type: obstacle, name: goal, shape: circle, pos_in: [20, 20], diameter_in: 6, height_in: 5}
  - {type: obstacle, name: pin, shape: circle, pos_in: [20, 20], diameter_in: 2, bottom_in: 5,
     height_in: 9, solid: false}
"""


def unsaid(tmp_path, randomize: str):
    """A scenario on UNSAID, in ``tmp_path``."""
    shutil.copy(TANK, tmp_path / "robot.yaml")
    (tmp_path / "field.yaml").write_text(UNSAID, encoding="utf-8")
    path = tmp_path / "scenario.yaml"
    path.write_text(
        "name: unsaid\nrobot: robot.yaml\nfield: field.yaml\ntime_limit_s: 1\n"
        f"randomize: {randomize}\ntask: {{type: drive, distance_in: 6}}\n"
        "localizers: [tracking wheels + IMU]\n",
        encoding="utf-8",
    )
    return path


@pytest.mark.parametrize(
    ("randomize", "where", "said"),
    [
        ("{element_offset_in: 1}", "randomize.element_offset_in", "an offset of up to 1 in can"),
        ("{field_size_in: [138, 140]}", "randomize.field_size_in", "with the walls 138 in apart"),
    ],
)
def test_a_layout_no_seed_should_have_is_refused_before_the_first_trial(
    tmp_path, capsys, monkeypatch, randomize, where, said
):
    from vexsim.app.benchmarks import ScenarioProblem, describe_scenario
    from vexsim.app.configs import check_text
    from vexsim.bench import runner

    monkeypatch.setattr(runner, "run_trial", None)  # none is asked for
    path = unsaid(tmp_path, randomize)
    with pytest.raises(ConfigError) as refused:
        run_bench(path, range(3), workers=1)
    (error,) = [i for i in refused.value.issues if i.severity == "error"]
    assert error.location == where and said in error.message
    assert "'loader'" in error.message and "wall: left, right, top or bottom" in error.message
    assert main(["bench", str(path), "--seeds", "3", "--out", str(tmp_path / "out")]) == 1
    out = capsys.readouterr().out
    assert said in out and "doesn't load" not in out and not (tmp_path / "out").exists()
    # the app: on its Bench page, and at the option's line in its editor
    with pytest.raises(ScenarioProblem) as refused:
        describe_scenario(path, tmp_path)
    assert error in refused.value.issues
    checked = check_text(path.read_text(encoding="utf-8"), "scenario", tmp_path, tmp_path)
    (issue,) = [i for i in checked.issues if i.severity == "error"]
    assert (issue.location, issue.span.line) == (where, 5)


def test_what_would_come_apart_is_said_and_runs(tmp_path):
    said = []
    result = run_bench(
        unsaid(tmp_path, "{element_offset_in: 0.5}"), [0], workers=1, log=said.append
    )
    assert not result.rows[0]["error"]
    assert said == [f"note: {note}" for note in result.notes] and len(said) == 2
    assert "'loader' will come away from the wall" in said[0]
    assert "'pin' will move apart" in said[1] and "('goal', for 'pin')" in said[1]
    text = UNSAID.replace("name: loader,", "name: loader, wall: right,")
    text = text.replace("name: pin,", "name: pin, placement_group: goal,")
    (tmp_path / "field.yaml").write_text(text, encoding="utf-8")
    for changes in ({"element_offset_in": 5}, {"field_size_in": [138, 144]}):
        field = load_field(tmp_path / "field.yaml")
        assert placement_problems(field, Randomize(**changes)) == []


def test_a_fields_own_tolerance_is_checked_too():
    field = load_field(
        {
            "placement_tolerance_in": 3,
            "elements": [dict(type="piece", pos_in=[70, 0], mass_kg=0.1, diameter_in=3)],
        }
    )
    (problem,) = placement_problems(field, Randomize())
    assert problem.severity == "error" and problem.location == "field"
    assert "placement_tolerance_in, an offset of up to 3 in, can put '#0'" in problem.message
    assert placement_problems(field, Randomize(piece_offset_in=0)) == []


def test_layouts_survive_csv_and_report_and_are_paired(tmp_path):
    result = run_bench(SCENARIOS / "override_field_drive.yaml", [1, 2], workers=1)
    write_report(result, tmp_path, worst_cases=False)
    with (tmp_path / "trials.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    a, b, c, d = [json.loads(row["field_placement"]) for row in rows]
    assert a == b and c == d and a != c
    assert max(math.hypot(*off) for off in a["offsets_in"].values()) <= 1
    assert json.loads((tmp_path / "bench.json").read_text("utf8"))["drive_w"] == 55
    assert "element offsets up to 1 in" in (tmp_path / "report.html").read_text("utf8")


@pytest.mark.parametrize(
    ("role", "y", "crossed"),
    [("divider", 0, True), ("divider", 20, False), ("load_zone", 0, None), ("midfield", 0, None)],
)
def test_only_the_finite_autonomous_divider_counts(role, y, crossed):
    def autonomous(bot):
        bot.chassis.tank(100, 100)
        for _ in range(60):
            yield
        bot.chassis.stop()

    field = load_field(
        {"elements": [dict(type="autonomous_line", pos_in=[10, y], length_in=5, role=role)]}
    )
    sim = Simulation(
        load_robot(TANK), field=field, program=SimpleNamespace(autonomous=autonomous), echo=None
    )
    sim.start("autonomous")
    assert sim.run_until_finished(5)
    assert sim.motions.autonomous.line_crossed is crossed


def test_a_benchmark_that_starts_its_robot_on_top_of_something_says_so(tmp_path):
    """Each trial set it down beside the goal, 8 in or more away, without a word."""
    from vexsim.app.configs import check_text

    scenario = {
        "version": 1,
        "name": "from a goal",
        "robot": (ROOT / "examples/robots/full_omni_6m.yaml").as_posix(),
        "field": (ROOT / "examples/fields/v5rc_override.yaml").as_posix(),
        "time_limit_s": 1,
        "task": {"type": "drive", "distance_in": 6},
        "localizers": ["tracking wheels + IMU"],
    }
    path, said = tmp_path / "goal.yaml", []
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    result = run_bench(path, [0], workers=1, log=said.append)
    (note,) = [note for note in result.notes if "on top of" in note]
    assert note.startswith("the robot starts on top of center goal, and each trial moves it clear")
    assert f"note: {note}" in said
    # and the editor, at the start (written or not)
    text = path.read_text(encoding="utf-8") + "start: {x: 0, y: 0, heading: 0}\n"
    (issue,) = [i for i in check_text(text, "scenario", tmp_path).issues if i.location == "start"]
    assert issue.message == note and issue.severity == "warning"
    clear = text.replace("start: {x: 0", "start: {x: -48")
    assert check_text(clear, "scenario", tmp_path).issues == []
