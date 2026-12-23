"""Phase 23. Motor inventories, the competition field and reproducible trials."""

import csv
import json
import math
from types import SimpleNamespace

import pytest

from examples.scripts.override_checks import crossings
from tests.conftest import ROOT
from vexsim.bench.motions import robot_options
from vexsim.bench.placement import place_field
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
