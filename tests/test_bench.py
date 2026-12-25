"""Phase 6: scenarios, trials, metrics, the Monte-Carlo runner, and reports."""

import copy
import csv
import json
import math
import re

import numpy as np
import pytest
import yaml

from tests.conftest import ROOT
from vexsim.bench.metrics import score
from vexsim.bench.runner import BenchResult, run_bench
from vexsim.bench.scenario import (
    ControllerSpec,
    FollowTask,
    LoadedScenario,
    MoveToPointTask,
    MoveToPoseTask,
    Scenario,
    load_scenario,
    validate_scenario,
)
from vexsim.bench.trial import _setup, run_trial
from vexsim.cli import main
from vexsim.config.yaml_io import load_yaml_file

S_CURVE = ROOT / "examples" / "scenarios" / "s_curve.yaml"
POSE = ROOT / "examples" / "scenarios" / "pose_approach.yaml"
SCENARIO_DIR = S_CURVE.parent


def scenario(**changes) -> LoadedScenario:
    data = copy.deepcopy(load_yaml_file(S_CURVE))
    data.update(changes)
    return LoadedScenario(validate_scenario(data).raise_for_errors(), SCENARIO_DIR)


def same(a, b) -> bool:
    if isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b):
        return True
    return a == b


# --- scenario files -------------------------------------------------------------------------------


def test_example_scenarios_are_valid():
    for path in (S_CURVE, POSE, S_CURVE.with_name("s_curve_gain_sweep.yaml")):
        report = validate_scenario(path)
        assert report.ok, report.issues


def test_scenario_errors_are_reported():
    data = copy.deepcopy(load_yaml_file(S_CURVE))
    data["controllers"] = [{"name": "a", "kind": "boomerang"}, {"name": "a", "kind": "ramsete"}]
    data["randomize"]["battery_soc"] = [0.9, 0.5]
    data["task"]["tolerance_in"] = -1
    report = validate_scenario(data)
    assert not report.ok
    data["task"]["tolerance_in"] = 2
    locations = {i.location for i in validate_scenario(data).errors}
    assert locations == {"controllers[0].kind", "controllers[1].name", "randomize.battery_soc"}


def test_a_whole_number_setting_is_drawn_as_one():
    """``motor.command_latency_ms: [5, 8]`` passed the check, then every trial failed on a
    fraction. Each whole number in the range comes up, the ends too."""
    from vexsim.bench.trial import _setup

    data = copy.deepcopy(load_yaml_file(POSE))
    data["randomize"] = {
        "params": {
            "motor.command_latency_ms": [5, 8],
            "sensor.imu.period_ms": [4.5, 6.5],
            "sensor.imu.latency_ms": [4, 5],
        }
    }
    loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), SCENARIO_DIR)
    drawn = [_setup(loaded, seed).params for seed in range(40)]
    assert {d["motor.command_latency_ms"] for d in drawn} == {5, 6, 7, 8}
    assert {d["sensor.imu.period_ms"] for d in drawn} == {5, 6}
    assert len({d["sensor.imu.latency_ms"] for d in drawn}) == 40  # any number, as before
    trial = run_trial(loaded, 0, "tracking wheels + IMU", loaded.controllers[0])
    assert trial.params == drawn[0]


def test_a_range_without_a_whole_number_a_trial_can_use_is_refused():
    def errors(key, low, high):
        data = copy.deepcopy(load_yaml_file(POSE))
        data["randomize"] = {"params": {key: [low, high]}}
        issues = validate_scenario(data).errors
        assert all(i.location == f"randomize.params.{key}" for i in issues)
        return [i.message for i in issues]

    latency = "motor.command_latency_ms"
    assert errors(latency, 5.2, 5.8) == ["it's a whole number, and there's none from 5.2 to 5.8"]
    assert errors(latency, -5, 5) == [f"{latency} must be a nonnegative whole number"]
    assert "whole number of ms, got 0" in errors("sensor.imu.period_ms", 0, 20)[0]
    assert errors(latency, 0, 12.5) == [] == errors("sensor.distance.beam_rays", 2, 25)


def test_the_whole_number_settings_are_the_ones_the_models_take_no_fraction_for():
    from vexsim.physics.params import PARAM_GROUPS, check_overrides, is_whole, scalar_fields

    for group in PARAM_GROUPS:
        for name in scalar_fields(group):
            key = f"{group}.{name}"
            said = [message for _, _, message in check_overrides({key: 10.5})]
            assert any("whole number" in message for message in said) == is_whole(key), key


def test_default_controller_per_task():
    loaded = LoadedScenario(
        Scenario(
            name="x", robot="r.yaml", task=MoveToPoseTask(type="move_to_pose", x=1, y=2, heading=3)
        ),
        SCENARIO_DIR,
    )
    assert loaded.controllers == (ControllerSpec(name="boomerang", kind="boomerang"),)


def test_a_controller_with_no_kind_is_its_tasks_first_built_in():
    """As the scenario's check, its summary and README say: not one called by its name."""
    from vexsim.algorithms.control.base import ChassisGeometry
    from vexsim.bench.trial import make_controller

    task = MoveToPoseTask(type="move_to_pose", x=24, y=0, heading=0)
    geometry = ChassisGeometry(track_width_in=12, wheel_diameter_in=3.25, max_speed_in_s=60)
    made = make_controller(ControllerSpec(name="boomerang 9V"), task, geometry, SCENARIO_DIR)
    assert type(made).__name__ == "Boomerang"


def test_a_scenario_checks_a_built_in_controllers_options():
    """A name a built-in controller doesn't take, or a value that isn't a number, checked clean
    and then failed every trial (its constructor's TypeError): the check says so at the option."""

    def errors(kind, **options):
        data = copy.deepcopy(load_yaml_file(S_CURVE))
        data["controllers"] = [{"name": "it", "kind": kind, "options": options}]
        return {i.location: i.message for i in validate_scenario(data).errors}

    assert errors("pure_pursuit", lookahead_in=10, max_speed_fraction=0.5) == {}
    assert errors("ramsete", b=2, zeta=0.7, max_lateral_accel_in_s2=30) == {}
    assert errors("pure_pursuit", lookahed_in=10) == {
        "controllers[0].options.lookahed_in": "pure_pursuit has no option 'lookahed_in' (its "
        "options: lookahead_in, max_speed_fraction, max_accel_in_s2, turn_slowdown, "
        "end_tolerance_in, stop_speed_in_s, stop_yaw_deg_s, settle_timeout_s)"
    }
    assert errors("ramsete", zeta="soft", b=True) == {
        "controllers[0].options.zeta": "zeta must be a number, got 'soft'",
        "controllers[0].options.b": "b must be a number, got True",
    }


def test_a_built_in_controller_takes_every_option_the_check_names():
    from vexsim.algorithms.control.base import ChassisGeometry
    from vexsim.bench.scenario import CONTROLLER_KINDS, DriveTask, TurnTask
    from vexsim.bench.trial import builtin_options, make_controller

    geometry = ChassisGeometry(track_width_in=12, wheel_diameter_in=3.25, max_speed_in_s=60)
    tasks = {
        "move_to_point": MoveToPointTask(type="move_to_point", x=24, y=0),
        "move_to_pose": MoveToPoseTask(type="move_to_pose", x=24, y=0, heading=0),
        "turn_to_heading": TurnTask(type="turn_to_heading", heading=90),
        "drive": DriveTask(type="drive", distance_in=24),
        "follow": FollowTask(type="follow", waypoints=[(0, 0), (24, 0), (48, 24)]),
    }
    for task_type, kinds in CONTROLLER_KINDS.items():
        for kind in kinds:
            if kind == "vexsim_motions":
                continue
            options = {name: 1.0 for name in builtin_options(kind)}
            spec = ControllerSpec(name=kind, kind=kind, options=options)
            assert make_controller(spec, tasks[task_type], geometry, SCENARIO_DIR) is not None


# --- metrics ----


def test_metrics_for_a_point_task():
    task = MoveToPointTask(type="move_to_point", x=10, y=0, tolerance_in=1.0)
    t = np.arange(0, 2.0, 0.01)
    x = np.minimum(t * 12, 11.0) - np.where(
        t > 1.2, (t - 1.2) * 2.0, 0
    )  # overshoots to 11, backs to ~9.4
    truth = np.column_stack([x, np.zeros_like(t), np.zeros_like(t)])
    est = truth + [0.5, 0.0, 0.0]
    m = score(
        task,
        t,
        truth,
        est,
        completion_time_s=1.5,
        timed_out=False,
        energy_j=10,
        peak_motor_temp_c=30,
    )
    assert m.overshoot_in == pytest.approx(1.0)
    assert m.final_error_in == pytest.approx(abs(x[-1] - 10))
    assert m.success == (abs(x[-1] - 10) <= 1.0)
    assert math.isnan(m.final_heading_error_deg) and math.isnan(m.path_rms_in)
    assert m.loc_error_final_in == pytest.approx(0.5)
    assert m.distance_in == pytest.approx(11.0 + abs(x[-1] - 11.0), rel=1e-6)


def test_metrics_say_how_a_trial_ended():
    """Phase 19.2: the robot's true speed when the controller reported done, "done" while
    still moving, the time stopped in tolerance before that, and the control error, which
    with the localization error bounds the final error."""
    task = MoveToPointTask(type="move_to_point", x=10, y=0, tolerance_in=1.0)
    t = np.arange(0, 2.0, 0.01)
    x = np.minimum(t * 10, 9.8)  # 10 in/s to 9.8 in, there from 0.98 s on
    truth = np.column_stack([x, np.zeros_like(t), np.zeros_like(t)])
    estimate = truth + [0.25, 0.25, 0.0]
    common = dict(timed_out=False, energy_j=0, peak_motor_temp_c=0)
    early = score(task, t, truth, estimate, completion_time_s=0.5, **common)
    assert early.exit_speed_in_s == pytest.approx(10.0) and early.settled_while_moving
    assert early.dwell_s == 0.0  # it reported done at 10 in/s, 5 in short
    late = score(task, t, truth, estimate, completion_time_s=1.5, perimeter_gap_in=0.0, **common)
    assert late.exit_speed_in_s == pytest.approx(0.0) and not late.settled_while_moving
    # stopped (under 2 in/s over 30 ms) inside the tolerance from about 1.0 s on
    assert late.dwell_s == pytest.approx(0.5, abs=0.04)
    assert late.control_error_in == pytest.approx(math.hypot(0.05, 0.25))  # from (10.05, 0.25)
    assert late.final_error_in <= late.control_error_in + late.loc_error_final_in + 1e-9
    assert not late.lost and not late.perimeter_clear and early.perimeter_clear  # no walls: clear
    far = truth + [0.0, 7.0, 0.0]
    lost = score(task, t, truth, far, completion_time_s=1.5, timed_out=True, energy_j=0,
                 peak_motor_temp_c=0, reported="stalled")  # fmt: skip
    assert lost.lost and math.isnan(lost.dwell_s) and not lost.settled_while_moving
    assert lost.reported == "stalled" and lost.as_dict()["reported"] == "stalled"
    turning = truth.copy()
    turning[:, 0], turning[:, 2] = 9.8, np.minimum(t * 90, 180.0)  # on the spot, 90 deg/s
    spun = score(task, t, turning, turning, completion_time_s=1.0, **common)
    assert spun.exit_yaw_deg_s == pytest.approx(90.0) and spun.settled_while_moving


def test_metrics_settle_time_and_paths():
    task = FollowTask(type="follow", waypoints=((0, 0), (20, 0)), tolerance_in=1.0)
    t = np.arange(0, 2.0, 0.01)
    x = np.minimum(t * 20, 20.0)
    truth = np.column_stack([x, np.full_like(t, 0.5), np.zeros_like(t)])  # 0.5 in off the path
    m = score(
        task,
        t,
        truth,
        truth,
        completion_time_s=1.0,
        timed_out=False,
        energy_j=0,
        peak_motor_temp_c=0,
    )
    assert m.path_rms_in == pytest.approx(0.5, abs=0.01) and m.path_max_in == pytest.approx(
        0.5, abs=0.01
    )
    # Within 1 in of (20, 0) (0.5 in off the line) needs x >= 19.13, reached at t = 0.96 s.
    assert m.settle_time_s == pytest.approx(0.96, abs=0.006)
    assert m.success


# --- trials ----


def test_trials_are_deterministic_and_seeds_differ():
    loaded = load_scenario(S_CURVE)
    ctrl = loaded.controllers[0]
    a = run_trial(loaded, 4, "tracking wheels + IMU", ctrl).row()
    b = run_trial(loaded, 4, "tracking wheels + IMU", ctrl).row()
    c = run_trial(loaded, 5, "tracking wheels + IMU", ctrl).row()
    assert all(same(a[k], b[k]) for k in a)
    assert a["true_start_x"] != c["true_start_x"]
    assert a["param:wheel.omni.lateral_mu"] != c["param:wheel.omni.lateral_mu"]
    assert 0.15 <= a["param:wheel.omni.lateral_mu"] <= 0.25 and 0.6 <= a["battery_soc"] <= 1.0


def test_what_a_seed_draws_doesnt_depend_on_what_else_is_varied():
    """One more thing to vary changed every seed's start, since everything came from one stream
    in turn: two scenarios that share a seed weren't on the same trial."""
    few = {"start_xy_in": 0.5, "start_heading_deg": 1.0, "battery_soc": [0.6, 1.0]}
    mu, drag = {"wheel.omni.lateral_mu": [0.15, 0.25]}, {"motor.coulomb_fraction": [0.02, 0.06]}
    plain = scenario(randomize={**few, "params": mu})
    for more in ({**drag, **mu}, {**mu, **drag}, {}):
        varied = scenario(randomize={**few, "params": more})
        for seed in range(3):
            a, b = _setup(plain, seed), _setup(varied, seed)
            assert a.true_start == b.true_start and a.soc == b.soc
            assert all(b.params[k] == v for k, v in a.params.items() if k in more)
    no_battery = scenario(randomize={"start_heading_deg": 1.0})
    assert _setup(no_battery, 0).true_start.heading == _setup(plain, 0).true_start.heading
    # and each is a draw of its own: not one number scaled to every range
    a, b = _setup(plain, 0), _setup(plain, 1)
    assert a.true_start != b.true_start and a.soc != b.soc and a.params != b.params
    both = scenario(randomize={"battery_soc": [0, 1], "params": {k: [0, 1] for k in (*mu, *drag)}})
    drawn = _setup(both, 0)
    assert len({drawn.soc, *drawn.params.values()}) == 3


def test_start_error_shows_up_as_localization_error():
    still = scenario(randomize={}, disturbances=[])
    off = scenario(randomize={"start_xy_in": 3.0}, disturbances=[])
    ctrl = still.controllers[0]
    exact = run_trial(still, 1, "tracking wheels + IMU", ctrl).metrics.loc_error_final_in
    shifted = run_trial(off, 1, "tracking wheels + IMU", ctrl).metrics.loc_error_final_in
    assert shifted > exact + 1.0


def test_a_drives_control_error_is_the_controllers_not_the_starts():
    """A drive's target is a distance from where the robot starts. By its own estimate that's
    where it was put to start, and the controller can't see how far off the hand was: a control
    error from the true start was mostly that, and hid what the controller did."""
    data = copy.deepcopy(load_yaml_file(POSE))
    data.update(
        robot=str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"),
        task={"type": "drive", "distance_in": 24},
        randomize={"start_xy_in": 3.0},
        controllers=[{"name": "drive", "kind": "profiled_trapezoid"}],
        disturbances=[],
    )
    loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), SCENARIO_DIR)
    for seed in range(3):
        m = run_trial(loaded, seed, "tracking wheels + IMU", loaded.controllers[0]).metrics
        assert m.loc_error_final_in > 0.9  # the hand's error: it's in the estimate throughout
        assert m.control_error_in < 0.5 and m.final_error_in < 0.6


def test_push_disturbance_moves_the_robot_and_fools_drive_encoders():
    calm = scenario(disturbances=[], randomize={})
    shoved = scenario(
        disturbances=[{"type": "push", "at_s": 1.0, "duration_s": 0.4, "force_n": [0, 40]}],
        randomize={},
    )
    ctrl = calm.controllers[0]
    calm_loc = run_trial(calm, 0, "drive encoders + IMU", ctrl).metrics.loc_error_final_in
    shoved_loc = run_trial(shoved, 0, "drive encoders + IMU", ctrl).metrics.loc_error_final_in
    tracked = run_trial(shoved, 0, "tracking wheels + IMU", ctrl).metrics.loc_error_final_in
    assert shoved_loc > calm_loc + 2.0  # the encoders never saw the shove...
    assert tracked < shoved_loc / 2  # ...the horizontal tracking wheel did


def test_derating_counts_within_the_trial_only():
    """Motors too hot from the start are derated throughout: from the controller's start to the
    end of what's watched, not while the IMU calibrated before it, nor on to 15 s for the
    perimeter check after it."""
    hot = {"params": {"thermal.initial_c": [70, 70]}}
    loaded = scenario(randomize=hot, disturbances=[], check_awp=True, time_limit_s=1.0)
    trial = run_trial(loaded, 0, "tracking wheels + IMU", loaded.controllers[0])
    assert trial.metrics.awp_perimeter_gap_in is not None  # (it was watched for 15 s)
    assert trial.derated_s == pytest.approx(1.0 + loaded.scenario.settle_window_s, abs=0.03)


def test_imu_bias_step_and_liftoff_disturbances():
    base = load_yaml_file(POSE)
    clean = copy.deepcopy(base)
    clean["disturbances"] = []
    clean["randomize"] = {}
    biased = copy.deepcopy(clean)
    biased["disturbances"] = [{"type": "imu_bias_step", "at_s": 0.5, "deg_per_s": 5.0}]
    lifted = copy.deepcopy(clean)
    lifted["disturbances"] = [
        {"type": "tracking_wheel_liftoff", "port": 11, "at_s": 0.3, "duration_s": 0.8}
    ]

    def loc_error(data):
        loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), SCENARIO_DIR)
        return run_trial(
            loaded, 0, "tracking wheels + IMU", loaded.controllers[0]
        ).metrics.loc_error_final_in

    reference = loc_error(clean)
    assert loc_error(biased) > reference + 1.0
    assert loc_error(lifted) > reference + 1.0


def test_custom_localizer_and_controller_from_files(tmp_path):
    (tmp_path / "algos.py").write_text(
        "from vexsim.algorithms.localization.baselines import baseline_localizers\n"
        "from vexsim.algorithms.control.motions import MoveToPoint\n"
        "def my_odom(config):\n"
        "    loc = baseline_localizers(config)[-1]\n"
        "    loc.name = 'mine'\n"
        "    return loc\n"
        "def slow_point(task, geometry, volts=6.0):\n"
        "    return MoveToPoint(task.x, task.y, max_volts=volts)\n"
    )
    data = copy.deepcopy(load_yaml_file(POSE))
    data.update(
        robot=str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"),
        task={"type": "move_to_point", "x": 20, "y": 0},
        localizers=["algos.py:my_odom"],
        controllers=[{"name": "slow", "kind": "algos.py:slow_point", "options": {"volts": 5}}],
        disturbances=[],
    )
    loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), tmp_path)
    result = run_trial(loaded, 0, "algos.py:my_odom", loaded.controllers[0])
    assert result.localizer == "algos.py:my_odom" and result.controller == "slow"
    assert result.metrics.final_error_in < 2.0


HASTY = """\
from vexsim.algorithms.control.base import DriveCommand


class Hasty:
    # drives at a steady speed and reports done the moment its pose passes the target,
    # or (patient) stops there and reports done half a second later

    def __init__(self, x, speed, patient):
        self.x, self.speed, self.patient, self.since = x, speed, patient, None

    def step(self, pose, frame, dt):
        if self.since is None and pose.x >= self.x:
            self.since = 0.0
        elif self.since is not None:
            self.since += dt
        if self.since is not None and self.patient:
            return DriveCommand.stop()
        return DriveCommand(self.speed, self.speed, mode="velocity")

    def done(self):
        return self.since is not None and (not self.patient or self.since >= 0.5)


def hasty(task, geometry, speed=10.0, patient=False):
    return Hasty(task.x, speed, patient)
"""


def test_a_controller_that_reports_done_while_moving_is_flagged(tmp_path, capsys):
    """Phase 19.2's mark: done at 10 in/s is not settled, and the bench says so."""
    (tmp_path / "algos.py").write_text(HASTY)
    data = copy.deepcopy(load_yaml_file(POSE))
    data.update(
        name="Hasty",
        robot=str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"),
        field=str(SCENARIO_DIR / ".." / "fields" / "v5rc_empty.yaml"),
        task={"type": "move_to_point", "x": 20, "y": 0, "tolerance_in": 3},
        localizers=["tracking wheels + IMU"],
        controllers=[
            {"name": "hasty", "kind": "algos.py:hasty"},
            {"name": "patient", "kind": "algos.py:hasty", "options": {"patient": True}},
        ],
        disturbances=[],
    )
    scenario = tmp_path / "hasty.yaml"
    scenario.write_text(json.dumps(data))  # (JSON is YAML)
    loaded = LoadedScenario(validate_scenario(data).raise_for_errors(), tmp_path)
    hasty = run_trial(loaded, 0, "tracking wheels + IMU", loaded.controllers[0]).metrics
    assert hasty.exit_speed_in_s == pytest.approx(10.0, abs=1.5) and hasty.settled_while_moving
    assert hasty.dwell_s == 0.0 and not hasty.timed_out
    patient = run_trial(loaded, 0, "tracking wheels + IMU", loaded.controllers[1]).metrics
    assert not patient.settled_while_moving and patient.exit_speed_in_s < 2.0
    assert 0.2 < patient.dwell_s < 0.5  # stopped inside the tolerance before it said so
    for m in (hasty, patient):  # the bound holds on every trial
        assert m.final_error_in <= m.control_error_in + m.loc_error_final_in + 1e-6
        assert m.perimeter_clear and m.perimeter_gap_in > 20 and not m.lost
    out = tmp_path / "out"
    args = ["bench", str(scenario), "--seeds", "2", "--workers", "1", "--out", str(out)]
    assert main([*args, "--no-worst"]) == 0
    printed = capsys.readouterr().out
    assert (
        "note: reported done while the robot still moved (over 2 in/s or 10 deg/s): "
        "tracking wheels + IMU / hasty in 2 of 2 trials\n"
    ) in printed
    assert "patient in" not in printed
    with (out / "trials.csv").open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    flagged = {(row["controller"], row["settled_while_moving"]) for row in rows}
    assert flagged == {("hasty", "True"), ("patient", "False")} and len(rows) == 4
    new = {"exit_speed_in_s", "dwell_s", "control_error_in", "lost", "perimeter_gap_in", "reported"}
    assert new <= set(rows[0])


def test_a_turns_table_has_its_heading_error_and_time(tmp_path, capsys):
    """A turn has nowhere to drive to: the command prints its heading error and how long it
    took, where other tasks have the position error and the estimate's."""
    data = copy.deepcopy(load_yaml_file(POSE))
    data.update(
        name="Turn",
        robot=str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"),
        task={"type": "turn_to_heading", "heading": 90},
        localizers=["tracking wheels + IMU"],
        controllers=[{"name": "turn", "kind": "turn_pid"}],
        disturbances=[],
    )
    scenario = tmp_path / "turn.yaml"
    scenario.write_text(json.dumps(data))
    args = ["bench", str(scenario), "--seeds", "1", "--workers", "1", "--no-worst"]
    assert main([*args, "--out", str(tmp_path / "out")]) == 0
    printed = capsys.readouterr().out
    assert "success  heading error mean/p95  time mean/p95" in printed
    row = next(line for line in printed.splitlines() if "tracking wheels + IMU / turn" in line)
    assert "deg" in row and row.rstrip().endswith("s")


# --- runner, report, CLI ----


def test_parallel_runner_matches_inline():
    kw = {"localizers": ["drive encoders + IMU"], "controllers": ["pure pursuit"]}
    inline = run_bench(S_CURVE, [0, 1], workers=1, **kw)
    parallel = run_bench(S_CURVE, [0, 1], workers=2, **kw)
    assert len(inline.rows) == 2
    for a, b in zip(inline.rows, parallel.rows, strict=True):
        assert all(same(a[k], b[k]) for k in a)
    summary = inline.summary()[0]
    assert summary["trials"] == 2 and 0 <= summary["success_rate"] <= 1
    assert inline.worst("drive encoders + IMU", "pure pursuit")["seed"] in (0, 1)
    with pytest.raises(ValueError, match="unknown localizers"):
        run_bench(S_CURVE, [0], localizers=["psychic"], workers=1)


def test_report_and_cli(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    out = tmp_path / "bench"
    code = main(["bench", str(S_CURVE), "--seeds", "2", "--workers", "2", "--out", str(out),
                 "--controllers", "pure pursuit,textbook RAMSETE (Python)"])  # fmt: skip
    assert code == 0
    printed = capsys.readouterr().out
    assert "8 trials" in printed and "tracking wheels + IMU / textbook RAMSETE (Python)" in printed
    # what it assumed of what nobody has measured (21.1)
    assumed = "motor.zero_voltage: brake_mode, motor.hold_target: command, motor.voltage_cap: none"
    assert f"assuming {assumed} (not measured on a robot)" in printed
    settings = json.loads((out / "bench.json").read_text(encoding="utf-8"))
    assert settings["assumes"] == dict(item.split(": ") for item in assumed.split(", "))
    assert settings["seeds"] == [0, 1] and settings["ambient_c"] == 25.0
    html = (out / "report.html").read_text(encoding="utf-8")
    assert "S-curve under a mid-path shove" in html and html.count("data:image/png;base64") == 6
    assert assumed in html
    assert "push (0, 25) N for 0.3 s at 1.2 s" in html
    assert len((out / "trials.csv").read_text().splitlines()) == 9
    assert len(list(out.glob("worst_*.csv"))) == 4
    assert main(["replay", str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"),
                 str(next(out.glob("worst_*.csv"))), "--headless"]) == 0  # fmt: skip


def test_bench_json_says_what_the_trials_ran_under(tmp_path):
    """Its robot and field too, by what they hold: two benchmarks are of the same robot wherever
    its file is, and not once it's been changed (vexsim bench compare tells them apart by it)."""
    robot = (SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml").resolve()
    field = (SCENARIO_DIR / ".." / "fields" / "v5rc_empty.yaml").resolve()

    def ran(robot_file, **changes) -> dict:
        data = copy.deepcopy(load_yaml_file(POSE))
        data.update(robot=str(robot_file), task={"type": "drive", "distance_in": 3}, **changes)
        data.update(controllers=[], randomize={}, time_limit_s=2)
        path = tmp_path / "s.yaml"
        path.write_text(json.dumps(data), encoding="utf-8")
        return run_bench(path, [0], workers=1).settings()

    first = ran(robot, field=str(field))
    assert first["robot"]["path"] == str(robot) and first["field"]["path"] == str(field)
    assert (first["time_limit_s"], first["settle_window_s"]) == (2.0, 0.5)
    assert first["disturbances"][0]["type"] == "imu_bias_step"
    text = robot.read_text(encoding="utf-8")
    copied, changed = tmp_path / "copy.yaml", tmp_path / "changed.yaml"
    copied.write_text("# a copy\n" + text, encoding="utf-8")
    assert "max_lateral_accel: 30" in text
    changed.write_text(text.replace("max_lateral_accel: 30", "max_lateral_accel: 31"), "utf-8")
    second, third = ran(copied, disturbances=[]), ran(changed)
    assert second["robot"]["digest"] == first["robot"]["digest"] != third["robot"]["digest"]
    # its name isn't what it holds, and the rules it's checked by are said apart
    renamed = tmp_path / "renamed.yaml"
    renamed.write_text(re.sub("(?m)^name:.*$", "name: Another", text), encoding="utf-8")
    fourth = ran(renamed, rules="pinnacle")
    assert (fourth["rules"], first["rules"]) == ("pinnacle", None)
    assert fourth["robot"]["digest"] == first["robot"]["digest"]
    assert second["field"] is None and second["disturbances"] == []


def test_the_reports_charts_draw_every_combination(monkeypatch):
    """The palette has eight colors, and the charts stopped there: the ninth combination on wasn't
    drawn, and nothing said so. They go on in another panel, on the same scale."""
    pytest.importorskip("matplotlib")
    from vexsim.bench import report

    names = [f"controller {i}" for i in range(11)]
    rows = [
        {"seed": seed, "localizer": "loc", "controller": name, "final_error_in": 0.1 * i + seed,
         "loc_error_final_in": 0.5 * i, "path_rms_in": math.nan}
        for i, name in enumerate(names) for seed in range(3)
    ]  # fmt: skip
    loaded = load_scenario(S_CURVE)
    result = BenchResult(S_CURVE, loaded, [0, 1, 2], ["loc"], names, rows=rows)
    figures = []
    monkeypatch.setattr(report, "_png", lambda fig: figures.append(fig) or b"png")
    assert report._ecdf_chart(result, "final_error_in", "final error (in)", 2.0) == b"png"
    assert report._scatter_chart(result) == b"png"
    assert report._ecdf_chart(result, "path_rms_in", "path error (in)") is None  # nobody has one
    for fig in figures:
        first, second = fig.axes
        labels = [ax.get_legend_handles_labels() for ax in fig.axes]
        assert [text for _, texts in labels for text in texts] == [f"loc / {n}" for n in names]
        assert first.get_xlim() == second.get_xlim() and first.get_ylim() == second.get_ylim()
        for handles, _ in labels:  # no two alike in a panel
            colors = [
                h.get_color() if hasattr(h, "get_color") else str(h.get_facecolor())
                for h in handles
            ]
            assert len(set(colors)) == len(colors) <= len(report.SERIES)
    six = BenchResult(S_CURVE, loaded, [0, 1, 2], ["loc"], names[:6], rows=rows[:18])
    report._scatter_chart(six)
    (only,) = figures[-1].axes
    assert only.get_title(loc="left") == ""


def test_the_command_says_a_grids_seeds_are_its_own(tmp_path, capsys):
    """--seeds 50 on a scenario with a grid ran the grid, and didn't say so."""
    data = copy.deepcopy(load_yaml_file(POSE))
    data.update(robot=str(SCENARIO_DIR / ".." / "robots" / "full_omni_6m.yaml"), controllers=[])
    data.update(task={"type": "drive", "distance_in": 3}, robot_seeds=[1, 2], run_seeds=[3])
    path = tmp_path / "grid.yaml"
    path.write_text(json.dumps(data), encoding="utf-8")
    args = ["bench", str(path), "--workers", "1", "--no-worst", "--out", str(tmp_path / "out")]

    def said(*more: str) -> str:
        assert main([*args, *more]) == 0
        printed = capsys.readouterr().out
        assert f"{len(more[1].split(',')) if '--robot-seeds' in more else 2} trials in" in printed
        return printed

    whose = "the scenario's robot_seeds and run_seeds are a grid of robots by runs, 2 x 1"
    assert f"note: --seeds ignored: {whose}\n" in said("--seeds", "50")
    assert f"note: --seeds and --first-seed ignored: {whose}\n" in said(
        "--seeds", "5", "--first-seed", "0"
    )
    assert "ignored" not in said()  # (20 is only the default)
    whose = "--robot-seeds and --run-seeds give a grid of robots by runs, 3 x 1"
    printed = said("--robot-seeds", "4,5,6", "--run-seeds", "7", "--seeds", "5")
    assert f"note: --seeds ignored: {whose}\n" in printed


def test_cli_rejects_bad_scenarios(tmp_path, capsys):
    bad = tmp_path / "bad.yaml"
    bad.write_text("name: x\nrobot: r.yaml\ntask: {type: fly}\n")
    assert main(["bench", str(bad), "--seeds", "1"]) == 1
    assert "task" in capsys.readouterr().out


def test_cli_says_why_a_scenario_s_robot_or_field_doesn_t_load(tmp_path, capsys):
    """What's wrong with them, and exit 1: not a traceback, or from the trials' processes a
    broken pool (the field is loaded before any trial runs)."""
    import yaml

    data = load_yaml_file(S_CURVE)
    gone = tmp_path / "gone_robot.yaml"
    gone.write_text(yaml.safe_dump({**data, "robot": "robots/gone.yaml"}), encoding="utf-8")
    assert main(["bench", str(gone), "--seeds", "1", "--workers", "1"]) == 1
    printed = capsys.readouterr().out
    assert "gone.yaml doesn't load" in printed and "(document): file not found" in printed
    robot = (ROOT / "examples" / "robots" / "full_omni_6m.yaml").as_posix()
    fielded = tmp_path / "gone_field.yaml"
    changed = {**data, "robot": robot, "field": "fields/gone.yaml"}
    fielded.write_text(yaml.safe_dump(changed), encoding="utf-8")
    args = ["--seeds", "2", "--workers", "2", "--controllers", "pure pursuit"]
    assert main(["bench", str(fielded), *args]) == 1
    printed = capsys.readouterr().out
    assert "gone.yaml doesn't load" in printed and "(document): file not found" in printed
    assert "trials" not in printed  # none ran


# --- vexsim's own motions, benchmarked as an export runs them (19.1) ----


def test_the_exported_motions_are_told_the_robot_as_its_config_has_it():
    from vexsim.bench.motions import DRIVE_FIELDS, robot_options
    from vexsim.calibration.feedforward import characterize
    from vexsim.config import load_robot

    config = load_robot(ROOT / "examples" / "robots" / "full_omni_6m.yaml")
    options = robot_options(config)
    # the chassis examples/pros_projects/lemlib_bench sets up by hand for this robot
    assert {k: v for k, v in options.items() if k not in DRIVE_FIELDS.values()} == {
        "left": "1,2,3", "right": "-4,-5,-6", "cartridge": "blue", "track_width": "12",
        "wheel_diameter": "3.25", "rpm": "450", "imu": "10", "vertical": "11,2,1.5",
        "horizontal": "12,2,-3",
    }  # fmt: skip
    # and the model of the drive an export writes for it, as the export writes it
    model = characterize(config)
    assert all(options[name] == f"{getattr(model, key):.10g}" for key, name in DRIVE_FIELDS.items())

    # tracking wheels that count backwards, or are reversed, are reversed for LemLib once
    data = config.model_dump(mode="json")
    vertical, horizontal = (s for s in data["sensors"] if s.get("tracking_wheel"))
    vertical["reversed"], vertical["tracking_wheel"]["heading_deg"] = True, 180
    horizontal["tracking_wheel"]["heading_deg"] = 270
    turned = robot_options(type(config).model_validate(data))
    assert (turned["vertical"], turned["horizontal"]) == ("11,2,1.5", "-12,2,-3")


def test_the_exported_motions_take_tank_drives_they_can_drive():
    from vexsim.bench.motions import why_not
    from vexsim.config import load_robot

    robots = ROOT / "examples" / "robots"
    assert why_not(load_robot(robots / "full_omni_6m.yaml")) is None
    assert "drivetrain is xdrive" in why_not(load_robot(robots / "xdrive_4m.yaml"))
    six_bar = load_robot(robots / "1239e_six_bar_cad.yaml")  # 5.5 W motors among blue ones
    assert why_not(six_bar) is None
    data = load_robot(robots / "full_omni_6m.yaml").model_dump(mode="json")
    data["sensors"][1]["tracking_wheel"]["heading_deg"] = 45
    assert "measures at 45 degrees" in why_not(type(six_bar).model_validate(data))


def test_a_scenario_checks_the_exported_motions_options():
    def problems(**controller):
        data = copy.deepcopy(load_yaml_file(S_CURVE))
        data["controllers"] = [{"name": "it", "kind": "vexsim_motions", **controller}]
        return [str(issue) for issue in validate_scenario(data).issues]

    assert problems(options={"b_bar": 2, "zeta": 0.7, "brake": "hold", "odometry": "drive"}) == []
    assert any("brake must be one of coast" in p for p in problems(options={"brake": "sometimes"}))
    assert any("no option 'gain'" in p for p in problems(options={"gain": 2}))
    assert any("b or b_bar, not both" in p for p in problems(options={"b": 2, "b_bar": 2}))
    assert any("only kind: pros takes a project" in p for p in problems(project="x"))
    data = copy.deepcopy(load_yaml_file(S_CURVE))
    data["task"] = {"type": "drive", "distance_in": 24}
    data["controllers"] = [{"name": "it", "kind": "vexsim_motions"}]
    assert any("can't do a drive task" in str(i) for i in validate_scenario(data).issues)


def test_the_exported_tracker_is_ready_for_its_slide(in_cache, tmp_path):
    """On omni wheels a robot slides in every bend, outwards, by as much for each radian. LTV
    steers for that before it comes, so the S-curve ends near (it was 0.33 in off by its own
    account, always to the same side) with next to no step at a limit (2.6% were). And a robot
    that's blocked, and thrown sideways, slows down until its wheels hold (4.6 s, it took)."""
    text = yaml.safe_load(S_CURVE.read_text(encoding="utf-8"))
    text["robot"] = (S_CURVE.parent / text["robot"]).resolve().as_posix()
    text["localizers"] = ["tracking wheels + IMU"]
    text["controllers"] = [c for c in text["controllers"] if c["name"] == "LTV"]
    blocked = {"type": "push", "at_s": 0.5, "duration_s": 1.0, "force_n": [-50, 0]}
    mean = {}
    with in_cache():
        for name, pushes in (("alone", []), ("shoved", text["disturbances"]), ("held", [blocked])):
            path = tmp_path / f"{name}.yaml"
            path.write_text(yaml.safe_dump({**text, "disturbances": pushes}), encoding="utf-8")
            rows = run_bench(path, [*range(7), 14], workers=2).rows
            assert all(row["reported"] == "SETTLED" for row in rows)
            # (seed 14's, shoved, still turned back at 12 deg/s as it said so)
            assert not any(row["settled_while_moving"] for row in rows)
            keys = ("control_error_in", "sat_share", "completion_time_s")
            mean[name] = {key: sum(row[key] for row in rows) / len(rows) for key in keys}
    for name in ("alone", "shoved"):
        assert mean[name]["control_error_in"] < 0.22 and mean[name]["sat_share"] < 0.01, mean
        assert mean[name]["completion_time_s"] < 3.5
    assert mean["held"]["completion_time_s"] < 4.0, mean


def test_one_trial_of_the_exported_motions(in_cache):
    """vexsim's motions library, built into vexsim's bench project, on the S-curve's seed 0:
    LTV tracks the path, unless it's told to use RAMSETE."""
    with in_cache():
        result = run_bench(S_CURVE, [0], controllers=["LTV", "RAMSETE"], workers=1)
    ltv, ramsete = result.rows
    named = [(row["localizer"], row["controller"]) for row in result.rows]
    assert named == [("robot code", "LTV"), ("robot code", "RAMSETE")]
    for row in result.rows:
        assert row["reported"] == "SETTLED"
        assert 0 < row["plan_rms_in"] < 5
        # The plan keeps to what the motors can do, so the tracker's own limits hold back only its
        # corrections (it says so itself: vexsim::report_saturated). It was 20% of the steps.
        assert 0 < row["sat_share"] < 0.1
        assert row["exit_speed_in_s"] < 2.0 and row["control_error_in"] <= 0.5
    assert ltv["final_error_in"] == pytest.approx(1.36, abs=0.25)
    assert ltv["completion_time_s"] == pytest.approx(3.37, abs=0.04)
    # RAMSETE comes in further beside the path's end: it turns to put that right, and turns back
    assert 3.8 < ramsete["completion_time_s"] < 4.8

    # A one-second block used to leave the late trial about nine inches short.
    ctrl = next(c for c in result.loaded.controllers if c.name == "LTV")
    executable = result.executables["LTV"]
    for start_s, seed in ((0.5, 0), (2.2, 0), (2.2, 71)):
        loaded = scenario(
            disturbances=[dict(type="push", at_s=start_s, duration_s=1.0, force_n=[-50, 0])]
        )
        trial = run_trial(loaded, seed, "robot code", ctrl, executable=executable).row()
        assert trial["reported"] == "SETTLED" and not trial["settled_while_moving"]
        # (a miss of up to 0.75 in to the side of its line is left)
        assert trial["control_error_in"] <= 0.75 and trial["exit_speed_in_s"] < 2
        assert trial["completion_time_s"] > ltv["completion_time_s"]

    # Too hot from the start, its motors are derated throughout: that's counted within the trial,
    # as a Python controller's is, and not from the calibration in initialize() on
    hot = scenario(
        randomize={"params": {"thermal.initial_c": [70, 70]}}, time_limit_s=1.0, check_awp=True
    )
    trial = run_trial(hot, 0, "robot code", ctrl, executable=result.executables["RAMSETE"])
    assert trial.derated_s == pytest.approx(1.5, abs=0.03)

    # Cut off by the time limit, it's timed out, as a Python controller is: it was counted as
    # finished 2 ms before the limit, and as a success where it happened to be close enough.
    for limit_s in (2.0, 3.3):
        cut = run_trial(
            scenario(time_limit_s=limit_s), 0, "robot code", ctrl, executable=executable
        ).metrics
        assert cut.timed_out and not cut.success and not cut.gave_up
        assert cut.reported == "still going" and cut.completion_time_s == limit_s
