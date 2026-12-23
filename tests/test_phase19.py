"""Phase 19 acceptance checks on the simulated robot and the benchmark outputs."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from vexsim.algorithms.control.arrival import Arrival
from vexsim.algorithms.control.base import ChassisGeometry
from vexsim.algorithms.control.motions import ProfiledDrive
from vexsim.algorithms.control.paths import make_ramsete
from vexsim.algorithms.localization.base import Pose
from vexsim.bench.metrics import score
from vexsim.bench.report import write_report
from vexsim.bench.runner import robot_spread, run_bench
from vexsim.bench.scenario import DriveTask, load_scenario, validate_scenario
from vexsim.bench.trial import _saturated, _setup, run_trial
from vexsim.config.field import FieldConfig
from vexsim.config.loader import load_robot
from vexsim.devices.devices import ImuDevice, RotationDevice
from vexsim.runtime.motions import awp_thresholds_met
from vexsim.runtime.simulation import Simulation

ROOT = Path(__file__).parents[1]
ROBOT = ROOT / "examples/robots/full_omni_6m.yaml"
GRID = ROOT / "examples/scenarios/robot_consistency.yaml"


def test_travel_and_turn_reversals_do_not_fake_a_stop():
    for step in (Pose(0.06, 0, 0), Pose(0, 0, 0.25)):
        arrival = Arrival()
        for i in range(35):
            assert not arrival.check(step if i % 2 else Pose(0, 0, 0), 0.01, 0.01)
        for _ in range(10):
            arrival.check(Pose(0, 0, 0), 0.01, 0.01)
        assert arrival.result == "SETTLED"


def test_profile_gives_up_and_both_gains_and_limits_reach_the_follower():
    geo = ChassisGeometry(12, 3.25, 65)
    drive = ProfiledDrive(24, geo)
    for _ in range(300):
        drive.step(Pose(0, 0, 0), None, 0.01)
        if drive.done():
            break
    assert drive.result == "TIMEOUT"
    follower = make_ramsete(
        [(0, 0), (36, 0)],
        geo,
        lead_s=0.02,
        b_bar=4,
        zeta=1,
        max_speed_fraction=0.3,
        max_lateral_accel_in_s2=20,
    )
    assert follower.lead_s == 0.02 and follower.b_bar == 4 and follower.zeta == 1
    assert follower.trajectory.states[:, 3].max() <= 0.3 * geo.max_speed_in_s
    assert follower.max_lateral_accel_in_s2 == 20


def test_plan_uses_its_own_clock_and_saturation_excludes_coasting():
    time = np.arange(0, 0.51, 0.1)
    pose = np.zeros((6, 3))
    pose[:, 0] = [0, 1, 2, 3, 20, 25]
    metrics = score(
        DriveTask(type="drive", distance_in=10),
        time,
        pose,
        pose,
        completion_time_s=0.3,
        timed_out=False,
        energy_j=0,
        peak_motor_temp_c=25,
        plan=[(0, 0, 0), (0.2, 4, 0)],
        saturated=[False, True, False, False, True, True],
    )
    assert metrics.plan_rms_in == pytest.approx(math.sqrt(5 / 3))
    assert metrics.sat_share == pytest.approx(1 / 3)


def test_success_is_where_the_robot_ended_whatever_its_controller_said():
    """A controller that gave up inside the tolerance succeeded; one the time limit cut off
    didn't, wherever it was. The two are told apart, and neither claims to have settled."""
    time = np.arange(0, 1.01, 0.1)
    pose = np.zeros((11, 3))
    pose[:, 0] = np.minimum(np.arange(11), 9.5)  # half an inch short of 10 in, within 1

    def ended(**how):
        kinds = {"timed_out": False, **how}
        task = DriveTask(type="drive", distance_in=10)
        common = dict(completion_time_s=1.0, energy_j=0, peak_motor_temp_c=25)
        return score(task, time, pose, pose, **common, **kinds)

    settled, gave_up = ended(reported="SETTLED"), ended(reported="TIMEOUT", gave_up=True)
    assert settled.success and gave_up.success and gave_up.gave_up and not gave_up.timed_out
    assert settled.settled_while_moving and not gave_up.settled_while_moving  # it claims nothing
    cut = ended(timed_out=True)
    assert not cut.success and not cut.gave_up and math.isnan(cut.dwell_s)


def test_a_python_controller_that_gives_up_is_told_from_one_that_is_cut_off():
    loaded = load_scenario(ROOT / "examples/scenarios/s_curve.yaml")
    follower = next(c for c in loaded.controllers if c.kind == "pure_pursuit")

    def trial(limit=10.0, **options):
        loaded.scenario = loaded.scenario.model_copy(
            update={"time_limit_s": limit, "disturbances": []}
        )
        given = follower.model_copy(update={"options": options})
        return run_trial(loaded, 0, "tracking wheels + IMU", given).metrics

    # The gyro's noise alone turns faster than this lets it: it never calls the robot stopped,
    # and gives up on it when its 0.75 s to settle are over, at rest and within 2 in
    fussy = trial(stop_yaw_deg_s=1e-6)
    assert fussy.reported == "TIMEOUT" and fussy.gave_up and not fussy.timed_out
    assert fussy.final_error_in < 2 and fussy.success and fussy.completion_time_s < 6
    assert fussy.exit_speed_in_s < 0.1 and fussy.dwell_s > 0.3 and not fussy.settled_while_moving
    cut = trial(limit=1.0)
    assert cut.timed_out and not cut.gave_up and not cut.success
    assert cut.completion_time_s == 1.0
    assert trial().reported == "SETTLED"


def test_saturation_counts_what_the_controller_was_told_and_its_own_limits():
    """The drive's 12 V is a command's most, under a fresh battery's; a mixed side's 5.5 W motor
    at its 8 V isn't the side at its limit; a controller's own cap, or its word, is."""
    tank = load_robot(ROOT / "examples/robots/override_tank_55w.yaml")
    sim = Simulation(tank, noise="ideal", walls=False)

    def drive(volts):
        for group in sim.robot.groups:
            group.set_voltage(volts)
        sim.world.run_for(0.8)  # up to speed: no motor held to its current limit
        return sim.robot.power.bus_voltage

    assert drive(9.0) > 12 and not _saturated(sim)
    small = [m for g in sim.robot.groups for _, _, m in g.motors if m.cartridge == "5.5w"]
    assert len(small) == 2 and all(m.at_limit for m in small)
    assert _saturated(sim, max_volts=9.0) and not _saturated(sim, max_volts=12.0)
    assert drive(12.0) > 12.0 and _saturated(sim)
    drive(9.0)
    sim.motions.read("saturated")  # vexsim::report_saturated
    assert _saturated(sim) and not _saturated(sim)  # once: until the code says so again


def test_fixed_robot_and_different_runs_keep_only_static_errors():
    def readings(robot, run):
        sim = Simulation(load_robot(ROBOT), robot_seed=robot, run_seed=run, noise="default")
        devices = sim.sensors.devices.values()
        imu = next(d for d in devices if isinstance(d, ImuDevice))
        wheels = [d.radius for d in devices if isinstance(d, RotationDevice) and d.tracking]
        assert wheels
        return imu.scale, wheels, imu.rng.normal()

    a, b, c = readings(2, 1), readings(2, 3), readings(4, 1)
    assert a[:2] == b[:2] and a[2] != b[2]
    assert a[0] != c[0] and a[1] != c[1] and a[2] == c[2]
    scenario = load_scenario(GRID)
    assert _setup(scenario, 1, 2).true_start == _setup(scenario, 1, 4).true_start
    assert _setup(scenario, 1, 2).true_start != _setup(scenario, 3, 2).true_start


def test_offsets_travel_with_the_named_object_and_can_be_fixed_per_robot(tmp_path):
    field = tmp_path / "field.yaml"
    field.write_text(
        "elements:\n"
        "  - {type: obstacle, name: loader, shape: rect, pos_in: [12, 0], size_in: [2, 2]}\n"
        "  - {type: obstacle, name: loader, shape: rect, pos_in: [15, 0], size_in: [2, 2]}\n",
        encoding="utf8",
    )
    loaded = load_scenario(GRID)

    def placed(robot, run, fixed):
        randomize = loaded.scenario.randomize.model_copy(
            update={"field_xy_in": 0.2, "fix_field_offsets": fixed}
        )
        loaded.scenario = loaded.scenario.model_copy(
            update={"field": str(field), "randomize": randomize}
        )
        a, b = _setup(loaded, run, robot).field.obstacles
        assert np.subtract(b.pos_in, a.pos_in) == pytest.approx((3, 0))
        return a.pos_in

    assert placed(1, 2, True) == placed(1, 3, True) != placed(4, 3, True)
    assert placed(1, 2, False) != placed(1, 3, False) == placed(4, 3, False)


def test_early_return_keeps_trial_end_and_the_fifteen_second_sample_separate(monkeypatch):
    def autonomous(bot):
        yield

    sim = Simulation(load_robot(ROBOT), program=SimpleNamespace(autonomous=autonomous), echo=None)
    sim.start("autonomous")
    assert sim.run_until_finished(5)
    period = sim.motions.autonomous
    end = period.ended
    target = period.started_s + 15
    sim.motions.observe_awp(target - 0.01)
    assert period.awp_gap_in is None
    # Use the simulation clock as a probe for the exact instant the outline is sampled.
    monkeypatch.setattr("vexsim.runtime.motions.perimeter_gap_in", lambda s: s.world.time)
    sim.motions.observe_awp(target + 1)
    assert period.awp_gap_in == pytest.approx(target)
    sim.run_for(0.25)
    sim.motions.observe_awp(target + 1)
    assert period.awp_gap_in == pytest.approx(target) and period.ended is end


def test_grid_order_spread_and_replaying_a_worst_case(tmp_path):
    grid = dict(robot_seeds=[8, 3], run_seeds=[4, 5, 6])
    inline = run_bench(GRID, workers=1, **grid)
    workers = run_bench(GRID, workers=2, **grid)
    for key in ("seed", "true_start_x", "control_error_in", "final_error_in"):
        assert [r[key] for r in inline.rows] == [r[key] for r in workers.rows]
    assert len({r["seed"] for r in inline.rows}) == 6
    spread = robot_spread(inline.rows, inline.combos())
    assert [r["trials"] for r in spread] == [6, 3, 3]
    assert spread[1]["final_error_in_sd"] == pytest.approx(
        np.std([r["final_error_in"] for r in inline.rows[:3]], ddof=1)
    )
    assert all(r["reported"] == "SETTLED" and not r["settled_while_moving"] for r in inline.rows)
    pytest.importorskip("matplotlib")
    report = write_report(inline, tmp_path)
    assert "Run-to-run spread" in report.read_text(encoding="utf-8")
    with (tmp_path / "robot_spread.csv").open() as f:
        assert len(list(csv.DictReader(f))) == 3
    bad = load_scenario(GRID).scenario.model_dump()
    bad["robot_seeds"] = [1, 1]
    assert not validate_scenario(bad).ok


@pytest.mark.parametrize("name", ["red loader 1", "toggle"])
def test_crossing_uses_the_outline_and_named_contacts_are_separate_from_walls(name):
    field = FieldConfig(
        elements=[
            dict(type="autonomous_line", pos_in=(10, 0)),
            dict(type="obstacle", name=name, shape="rect", pos_in=(18, 0), size_in=(2, 30)),
        ]
    )

    def autonomous(bot):
        bot.chassis.tank(100, 100)
        for _ in range(100):
            yield
        bot.chassis.stop()

    sim = Simulation(
        load_robot(ROBOT),
        program=SimpleNamespace(autonomous=autonomous),
        field=field,
        noise="ideal",
        echo=None,
    )
    sim.start("autonomous")
    assert sim.run_until_finished(6)
    period = sim.motions.autonomous
    assert period.awp_gap_in is None
    assert period.line_crossed
    assert sim.robot.wall_hits == 0
    sim.motions.observe_awp(30)
    row = period.row()
    assert row["awp_perimeter_clear"] and row["awp_perimeter_gap_in"] > 10
    assert name in row["contacts"]
    assert row["toggle_contact"] == (name == "toggle")
    assert row["loader_contact"] == ("loader" in name)


def test_alliance_thresholds_require_the_event_and_both_perimeter_checks():
    assert awp_thresholds_met("standard", 6, 2, (True, True))
    assert not awp_thresholds_met("worlds_qualifier", 6, 2, (True, True))
    assert awp_thresholds_met("worlds_qualifier", 7, 3, (True, True))
    assert not awp_thresholds_met("standard", 7, 3, (False, True))
    with pytest.raises(ValueError):
        awp_thresholds_met("unspecified", 7, 3, (True, True))
