"""Phase 24. Motor feasibility, drive identification and rolling handoffs."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from tests.conftest import ROOT
from tests.test_routes import HEAD, route_file, team_project
from vexsim.algorithms.control.trajectory import Limits, plan_arc, plan_path
from vexsim.app.autons import plan_export
from vexsim.app.routes import check_text, load_route, read_route, runner_input
from vexsim.calibration import feedforward as ff
from vexsim.calibration.log import RobotLog
from vexsim.calibration.session_fit import drive_model
from vexsim.config import load_robot

ROBOT = ROOT / "examples/robots/full_omni_6m.yaml"
POINTS = [(-10, -20), (10, 10), (40, 10)]


@pytest.mark.parametrize("c2", [False, True])
@pytest.mark.parametrize("forwards", [False, True])
def test_voltage_budget_both_wheels(c2, forwards):
    drive = ff.characterize(load_robot(ROBOT))
    assert drive.max_lateral_accel == 30
    limits = Limits(
        drive.max_velocity,
        drive.max_accel,
        30,
        12,
        9.0,
        drive.kS,
        drive.kV,
        drive.kA,
        drive.kT,
        6,
        8,
        c2,
    )
    path = plan_path(
        -40, -20, 0 if forwards else math.pi, POINTS, forwards, None, 70, limits, 0.002
    )
    arc = plan_arc(0, 0, 0, 25, 1.4, forwards, 70, limits, 0.002)
    for plan in (path, arc):
        assert plan[0].v == pytest.approx(6 if forwards else -6)
        assert plan[-1].v == pytest.approx(8 if forwards else -8)
        assert plan[-1].a == 0
        assert all(a.t < b.t for a, b in zip(plan[:-1], plan[1:], strict=True))
        for s in plan:
            for sign in (-1, 1):
                v, a = s.v + 6 * sign * s.omega, s.a + 6 * sign * s.alpha
                volts = (
                    drive.kS * np.sign(v)
                    + drive.kV * v
                    + drive.kA * a
                    + sign * drive.kT * ff.turning(s.omega)
                )
                assert abs(volts) <= limits.max_volts + 1e-9
                # ...and no more of them over the motors' back EMF than the tracker lets them have
                assert abs(volts - drive.kV * v) <= limits.max_drop + 1e-9
    # Check the angular derivative independently, away from the interval edges.
    assert any(abs(s.alpha - s.omega * s.a / s.v) > 0.1 for s in path if abs(s.v) > 1)
    assert plan_arc(0, 0, 0, 1, 0.01, True, 50, Limits())[-1].t > 0
    with pytest.raises(ValueError):
        plan_arc(0, 0, 0, 25, 1, True, 50, Limits(max_volts=1, kS=1))


def test_scrub_takes_its_share_only_where_a_path_bends():
    """A drive of traction wheels: kS + kT is over the 5 V a plan lets the motors have over their
    back EMF."""
    model = {"kS": 0.8, "kV": 0.14, "kA": 0.017, "max_volts": 12}
    grippy, omni = (Limits(60, 200, 70, 12, kT=kT, **model) for kT in (4.4, 0.0))
    hard, easy = (
        plan_path(0, 0, 0, [(12, 0)], True, None, 60, limits) for limits in (grippy, omni)
    )
    assert hard[0].a == pytest.approx(easy[0].a) and hard[-1].t < 1.1 * easy[-1].t
    bend = plan_arc(0, 0, 0, 18, math.pi / 2, True, 60, grippy)
    assert bend[-1].t < 3
    for s in bend:
        push = 0.017 * max(abs(s.a + 6 * s.alpha), abs(s.a - 6 * s.alpha))
        assert push <= 1 + 1e-9  # a volt over what friction takes


def synthetic(robot):
    # Smooth velocity with an analytic derivative, independent of the fitter.
    t = np.arange(1000) * 0.01
    v = 24 + 12 * np.sin(3 * t) + 5 * np.cos(7 * t)
    a = 36 * np.cos(3 * t) - 35 * np.sin(7 * t)
    columns = {"time_ms": t * 1000}
    rng = np.random.default_rng(24)
    for group in ff.sides(robot).values():
        for port, scale in group:
            key = f"m{abs(port)}"
            direction = np.sign(port)
            columns[key + "_rpm"] = (v + rng.normal(0, 0.02, len(t))) * direction / scale
            columns[key + "_mv"] = (
                (0.75 + 0.14 * v + 0.018 * a + rng.normal(0, 0.01, len(t))) * 1000 * direction
            )
            columns[key + "_cmd_mv"] = columns[key + "_mv"].copy()
    return RobotLog(columns)


def test_identification_and_validation():
    robot = load_robot(ROBOT)
    log = synthetic(robot)
    model = ff.fit(robot, log)
    assert model.kV == pytest.approx(0.14, rel=0.03)
    assert model.kA == pytest.approx(0.018, rel=0.10)
    assert 0 < model.velocity_rmse < 0.1
    assert set(model.standard_errors) == {"kS", "kV", "kA"}
    assert all(e > 0 for e in model.standard_errors.values())
    # Worsen only the holdout. Its prediction must actually use the test voltages.
    for key in log.columns:
        if key.endswith("_mv"):
            log[key][-100:] *= 1.5
    assert ff.fit(robot, log).velocity_rmse > 5 * model.velocity_rmse
    # An active bound must refit the other coefficient, even with correlated inputs.
    x = np.array([[1.0, 1.0], [1.0, 2.0], [1.0, 3.0]])
    assert ff._nnls(x, np.arange(3.0)) == pytest.approx([0, 8 / 14])
    assert np.isnan(ff._slope(np.array([0, 1, 1, 2, 3]), np.arange(5.0))).all()


@pytest.mark.parametrize("rho", [0.0, 0.95])
def test_the_drive_models_errors_count_noise_that_lasts(rho):
    """A real log's misses in a row are alike: its readings are filtered, and a tile seam lasts.
    Taken as each on its own, kV's error was said to be 5 times smaller than it was."""
    robot = load_robot(ROBOT)
    clean = synthetic(robot)
    found, said = [], []
    for seed in range(40):
        rng = np.random.default_rng(seed)
        log = RobotLog({k: v.copy() for k, v in clean.columns.items()})
        for group in ff.sides(robot).values():
            noise = rng.normal(0, 0.1, len(log))
            for i in range(1, len(noise)):
                noise[i] = rho * noise[i - 1] + math.sqrt(1 - rho**2) * noise[i]
            for port, _ in group:
                log.columns[f"m{abs(port)}_mv"] += 1000 * np.sign(port) * noise
        model = ff.fit(robot, log)
        found.append((model.kV, model.kA))
        said.append([model.standard_errors[k] for k in ("kV", "kA")])
    ratio = np.std(found, axis=0) / np.mean(said, axis=0)
    assert np.all((0.6 < ratio) & (ratio < 1.6)), ratio


def test_the_arc_test_sets_no_limit_for_routes():
    """Half of what the robot did sliding round the arc, 62.5 in/s^2 on the six-bar, went into the
    line students paste into their routes, where 30 is the most that has ever passed."""
    robot = load_robot(ROBOT)
    log = synthetic(robot)
    assert ff.arc_accel(robot, [log]) is None
    for side, group in zip((-1, 1), ff.sides(robot).values(), strict=True):
        for port, scale in group:
            log.columns[f"m{abs(port)}_rpm"] = np.full(
                len(log), (20 + side * 6) * np.sign(port) / scale
            )
    log.columns["imu10_deg"] = -np.degrees(log.time_s)
    assert ff.arc_accel(robot, [log]) == pytest.approx(20)
    runs = [
        (SimpleNamespace(test="straight"), synthetic(robot)),
        (SimpleNamespace(test="arc"), log),
    ]
    model = drive_model(robot, runs)
    assert model.arc_accel == pytest.approx(20) and "arc test turned it at 20" in model.describe()
    assert model.max_lateral_accel == robot.drivetrain.max_lateral_accel == 30
    assert "max_lateral_accel" not in ff.drive_section(model)


def test_maker_forwards_speed_and_rejects_broken_chains(tmp_path):
    project = team_project(tmp_path)
    path = route_file(
        project,
        HEAD + "  - {move_arc: [12, 45], timeout: 3000, end_velocity: 9, max_volts: 9}\n"
        "  - {ramsete: [[0, 0]], timeout: 3000, max_lateral_accel: 25, c2: true, ltv: true}\n",
    )
    checked = load_route(path)
    assert not checked.errors
    assert checked.route.steps[1].option("start_velocity") == 9
    preview, _ = check_text(path.read_text(encoding="utf8"), path)
    assert preview.route.steps[1].option("start_velocity") is None
    wire = runner_input(checked.route, checked.functions, checked.drive)
    assert "start_velocity=9" in wire and "ltv=true" in wire
    code = plan_export(project).files[0].after
    assert ".maxVolts = 9, .endVelocity = 9" in code
    assert ".maxLateralAccel = 25, .startVelocity = 9, .c2 = true, .ltv = true" in code
    step = {"ramsete": [[20, 10]], "timeout": 2000}
    for suffix in [
        [],
        [{"wait": 100}, step],
        [dict(step, forwards=False)],
        [dict(step, start_velocity=8)],
    ]:
        _, issues = read_route(
            {
                "name": "test",
                "start": [0, 0, 0],
                "robot": "r.yaml",
                "steps": [dict(step, end_velocity=9), *suffix],
            }
        )
        assert any("velocity" in i.location for i in issues)
