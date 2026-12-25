"""vexsim's own motions (PLAN.md 13.4): the C++ library's plans (bridge/cpp/motions) against
the Python they're ported from, the drive model they drive with (calibration/feedforward.py),
arcs and RAMSETE paths as route steps (read, checked, mirrored, run and exported), and a route
with both that runs in the simulator and, exported, drives the same. The C++ tests need g++,
and the runs LemLib's source."""

from __future__ import annotations

import dataclasses
import json
import math
import shutil
import subprocess
import sys

import numpy as np
import pytest

from tests.conftest import ROOT
from tests.test_autons import where_it_drove
from tests.test_routes import HEAD, route_file, team_project
from vexsim.algorithms.control.trajectory import Limits, path_poses, plan_arc, plan_path
from vexsim.app.autons import GENERATED, export, plan_export
from vexsim.app.routes import (
    label,
    load_route,
    mirror_text,
    read_route,
    route_drive,
    run_route,
    runner_input,
)
from vexsim.bridge.motionlib import FILES as LIBRARY
from vexsim.calibration.feedforward import characterize, drive_cpp, drive_section, fit, fit_log
from vexsim.calibration.routine import Step, run_routine, standard_routine
from vexsim.config.loader import load_robot
from vexsim.config.robot import RobotConfig

HARNESS = ROOT / "tests" / "cpp" / "trajectory" / "main.cpp"
TEMPLATE = ROOT / "examples" / "pros_projects" / "lemlib_template"
ROBOTS = ROOT / "examples" / "robots"
LIMITS = Limits(64.1, 221.3, 12.9, 10.0)
# A drive of six 3.25 in omni wheels, two blue motors a side geared 36:48 (450 rpm), 7 kg: team
# 1239E's 2026-27 robot's, which the examples had until 12/10 (PLAN.md, 31.7)
SIX_OMNI = """version: 1
name: Six omni wheels, four motors
body: {mass_kg: 7.0, footprint_in: [14, 12.5], cg_in: [0, 0, 4.5], battery: v5_default}
drivetrain:
  type: differential
  wheels:
    - {name: lf, pos_in: [ 5.0,  5.2], type: omni, diameter_in: 3.25}
    - {name: lm, pos_in: [ 0.0,  5.2], type: omni, diameter_in: 3.25}
    - {name: lb, pos_in: [-5.0,  5.2], type: omni, diameter_in: 3.25}
    - {name: rf, pos_in: [ 5.0, -5.2], type: omni, diameter_in: 3.25}
    - {name: rm, pos_in: [ 0.0, -5.2], type: omni, diameter_in: 3.25}
    - {name: rb, pos_in: [-5.0, -5.2], type: omni, diameter_in: 3.25}
  gearing:
    left:  {motors: [10, 9], cartridge: blue, ratio: "36:48", wheels: [lf, lm, lb]}
    right: {motors: [-19, -17], cartridge: blue, ratio: "36:48", wheels: [rf, rm, rb]}
sensors:
  - {type: imu, port: 16, pos_in: [0, 0], scale_error: 0.002528}
"""

# --- the C++ plans as the Python does -------------------------------------------------------------

ARCS = [  # x, y, heading, radius, turn, forwards, speed
    (0.0, 0.0, math.pi / 2, 18.0, -math.pi / 2, True, 64.1),
    (48.0, 0.0, 2.5, 12.0, math.pi / 2, False, 30.0),
    (-10.0, 5.0, -1.0, 30.0, 2 * math.pi, True, 50.0),  # a whole circle
    (0.0, 0.0, 0.0, 5.0, 0.0, True, 50.0),  # no turn: nowhere to go
]
PATHS = [  # x, y, heading, points, forwards, end heading, speed
    (0.0, 0.0, math.pi / 2, [(24.0, 24.0), (48.0, 0.0)], True, None, 64.1),
    (50.0, 0.0, 0.0, [(36.0, 12.0), (24.0, 36.0)], False, None, 64.1),
    (-48.0, -24.0, 0.3, [(0.0, -24.0), (24.0, 0.0), (24.0, 24.0)], True, math.pi, 40.0),
    (0.0, 0.0, 0.0, [(0.0, 0.0), (36.0, 0.0), (36.0, 0.0)], True, None, 64.1),  # repeats
    # points that all but coincide: with the robot, with each other, with the last one
    (0.0, 0.0, 0.0,
     [(0.05, 0.1), (24.0, 12.0), (24.1, 12.3), (47.8, 0.2), (48.0, 0.0)], True, None, 60.0),
    (0.0, 0.0, 0.5, [(0.1, -0.2), (0.3, 0.1)], True, None, 64.1),  # nowhere to go
    (0.0, 0.0, 0.5, [(0.3, 0.1)], False, 1.0, 64.1),  # ...but to face
    (0.0, 0.0, 0.0, [(24.0, 0.0), (26.0, 1.0), (60.0, 20.0)], True, None, 50.0),  # uneven
    (0.0, 0.0, 0.0, [(12.0, 0.0)], True, None, 0.05),  # four minutes long
    (0.0, 0.0, 0.0, [(12.0, 0.0)], True, None, 0.053),
]  # fmt: skip


def test_a_path_as_poses_is_the_one_fblib_makes():
    """``path_poses``: the path the maker draws through an FBLib route's ``move_through``
    points, as poses half an inch apart. FBLib's ``pathThrough`` is its port to C++, and
    FBLib's own tests hold it to these same numbers (tests/test_ramsete.cpp,
    ``PathThrough_IsTheCurveVexsimDraws``): the path a route drives is the one its plan
    shows only while both sides keep them."""
    poses = path_poses(0.0, 0.0, 0.0, [(24.0, 12.0), (48.0, 0.0)])
    assert len(poses) == 110
    for index, expected in {
        0: (0.0, 0.0, 0.0), 1: (0.4995, 0.0125, 0.04956), 20: (9.1502, 3.6106, 0.61016),
        50: (21.686, 11.6798, 0.26279), 80: (35.7166, 7.6761, -0.55417),
        109: (48.0, 0.0, -0.46365),
    }.items():  # fmt: skip
        assert poses[index] == pytest.approx(expected, abs=5e-4), index
    # ending at a heading (straight down the field), and from a pose facing -x
    bent = path_poses(0.0, 0.0, 0.0, [(24.0, 12.0), (48.0, 0.0)], end_heading=-math.pi / 2)
    assert len(bent) == 114 and bent[60][:2] == pytest.approx((26.6508, 11.9031), abs=5e-4)
    assert bent[-1][2] == pytest.approx(-math.pi / 2, abs=5e-4)
    left = path_poses(47.0, 23.5, math.pi, [(40.0, 29.0), (38.0, 38.0)])
    assert len(left) == 38 and left[10][:2] == pytest.approx((42.6145, 25.6588), abs=5e-4)
    assert math.remainder(left[10][2] + 3.9138, math.tau) == pytest.approx(0.0, abs=5e-4)


def test_points_that_all_but_coincide_are_one_point():
    """A path whose first point is where the robot already stands, give or take a tenth of an inch,
    took 442 s in place of 4: a curve between two such points is a tight little loop. With the
    smoother joins (``c2``) points a few inches apart did it too."""
    drive = {"max_lateral_accel": 20, "kS": 0.9, "kV": 0.156, "kA": 0.028, "kT": 0.5}
    start, points = (-40.0, -20.0), [(-10.0, -20.0), (10.0, 10.0), (40.0, 10.0)]

    def plan(through, c2=False):
        limits = Limits(61, 120, track_width=12, c2=c2, **drive)
        return plan_path(*start, 0.0, through, True, None, 61, limits)

    for c2 in (False, True):
        alone = plan(points, c2)
        for gap in (0.001, 0.1, 0.4):
            for way in range(4):
                dx, dy = gap * math.cos(way * math.pi / 2), gap * math.sin(way * math.pi / 2)
                where_it_stands = (start[0] + dx, start[1] + dy)
                same = plan([where_it_stands, *points], c2)
                assert (len(same), same[-1]) == (len(alone), alone[-1])
                before_the_last = plan([*points[:2], (40 + dx, 10 + dy), points[2]], c2)
                assert (len(before_the_last), before_the_last[-1]) == (len(alone), alone[-1])
                middle = plan([points[0], (10 + dx, 10 + dy), *points[1:]], c2)
                assert middle[-1].t == pytest.approx(alone[-1].t, abs=0.1)
                assert (middle[-1].x, middle[-1].y) == pytest.approx(points[-1], abs=1e-9)
        # further apart they're two points, and cost what a short stretch does
        for gap in (2.0, 4.0):
            split = plan([points[0], (10 - gap * 0.6, 10 - gap * 0.8), *points[1:]], c2)
            assert split[-1].t < (1.05 if c2 else 1.6) * alone[-1].t
    # the last fraction of an inch isn't worth a curve: it's settled, facing the way it was
    (still,) = plan_path(0, 0, 0.7, [(0.2, 0.1)], True, None, 61, Limits())
    assert (still.x, still.y, still.heading, still.v) == (0.2, 0.1, 0.7, 0.0)
    # and FBLib's paths are these: the same points are one there, but it settles where it starts
    assert path_poses(0, 0, 0, [(0.3, 0.0), (24.0, 0.0)]) == path_poses(0, 0, 0, [(24.0, 0.0)])
    assert path_poses(0, 0, 0.7, [(0.2, 0.1)]) == [(0, 0, 0.7)]


def test_a_plan_has_one_state_at_its_end():
    """A plan whose last step comes out a rounding error short of its end had two there, and one
    state more or less than the C++ made of the same path, where that rounded the other way."""
    limits = Limits(64.1, 221.3, 30, 10)
    for speed in (0.049, 0.05, 0.053, 0.06):  # minutes long: as many states as a plan has
        plan = plan_path(0, 0, 0, [(12, 0)], True, None, speed, limits)
        assert len(plan) == 6001 and plan[-1].t - plan[-2].t > 0.01
        assert (plan[-1].x, plan[-1].v, plan[-1].a) == (12, 0, 0)


def test_a_plan_doesnt_hang_on_the_last_bit_of_a_number():
    """Where a state fell right on a change of acceleration, how that bit rounded chose the one
    before it or the one after: the same path planned differently on Linux and on Windows."""

    def same(one, two):
        assert len(one) == len(two)
        for p, q in zip(one, two, strict=True):
            assert (p.t, p.s, p.v, p.a) == pytest.approx((q.t, q.s, q.v, q.a), abs=1e-6)

    def line(speed, accel):
        limits = Limits(64.1, accel, 30, 10)
        return plan_path(0, 0, 0, [(24, 0)], True, None, speed, limits)

    def arc(turn, speed):
        return plan_arc(0, 0, 0, 12, turn, True, speed, Limits(64.1, 100, 30, 10))

    for speed in (5, 10, 20, 25, 40, 50):
        for accel in (50, 100, 200):
            same(line(speed, accel), line(math.nextafter(speed, 99), accel))
            same(line(speed, accel), line(speed, math.nextafter(accel, 0)))
        for turn in (0.5, 1.0, 2.0):
            same(arc(turn, speed), arc(math.nextafter(turn, 0), speed))


def test_a_plan_doesnt_all_but_stop_where_two_pieces_join():
    """The bend jumps there, from one sample to the next, and wheels can't: the plan braked to 15
    in/s for it from 20, at 126 in/s^2, and sped up again."""
    model = characterize(load_robot(ROBOTS / "full_omni_6m.yaml"))
    limits = Limits(
        model.max_velocity, model.max_accel, 30, 12,
        kS=model.kS, kV=model.kV, kA=model.kA, kT=model.kT,
    )  # fmt: skip
    points = [(-10, -20), (10, 10), (40, 10)]
    plan = plan_path(-40, -20, 0, points, True, None, model.max_velocity, limits)
    for x, y in points[:2]:
        join = min(plan, key=lambda s: math.hypot(s.x - x, s.y - y)).s
        near = [s.v for s in plan if abs(s.s - join) < 1]
        around = [s.v for s in plan if 1 <= abs(s.s - join) < 3]
        assert min(near) > min(around) - 1
    # What it plans is the same path, and all of its turning
    assert plan[-1].x == pytest.approx(40) and plan[-1].heading == pytest.approx(0, abs=1e-9)
    turned = sum(
        (b.omega + a.omega) / 2 * (b.t - a.t) for a, b in zip(plan, plan[1:], strict=False)
    )
    assert turned == pytest.approx(0, abs=0.01)


def test_smoother_joins_bend_evenly_through_uneven_points():
    """``c2``: the bend is the same just before a point as just after it, however near the next."""
    points = [(20.0, 0.0), (23.0, 2.0), (50.0, 20.0), (56.0, 22.0)]
    limits = Limits(60, 120, 1e9, 12, c2=True)  # (its bends don't slow it: the speed says nothing)
    plan = plan_path(0, 0, 0, points, True, None, 40, limits, dt=0.0005)
    bends = [(s.s, s.omega / s.v) for s in plan if s.v > 1]
    assert max(abs(k) for _, k in bends) < 0.12
    steps = [
        abs(b - a) / (t - s) for (s, a), (t, b) in zip(bends, bends[1:], strict=False) if t > s
    ]
    assert max(steps) < 0.12  # (per inch: with the joins of the plain path it jumps by 0.2 at once)


def test_a_plan_is_never_too_long_to_hold():
    plan = plan_path(0, 0, 0, [(48, 0)], True, None, 0.02, Limits())  # 40 minutes
    assert plan[-1].t > 2000 and len(plan) <= 6002
    assert (plan[-1].x, plan[-1].v) == pytest.approx((48, 0))


def test_the_cpp_plans_as_the_python_does(cache_dir, tmp_path):
    """vexsim/trajectory.hpp and algorithms/control/trajectory.py, the same plans to within
    rounding (the maker's planner, src/trajectory.ts, is held to the Python by Vitest)."""
    from vexsim.bridge.build import MOTIONS_INCLUDE, _run, find_toolchain

    exe = tmp_path / ("plans.exe" if sys.platform == "win32" else "plans")
    command = [find_toolchain().cxx, "-std=gnu++17", "-O2", f"-I{MOTIONS_INCLUDE}", str(HARNESS)]
    if sys.platform == "win32":
        command.append("-static")  # so the harness needs none of MinGW's DLLs to run
    # as vexsim builds: with the compiler's own folder on PATH (its helpers' DLLs are there)
    built = _run([*command, "-o", str(exe)])
    assert built.returncode == 0, f"the harness didn't compile:\n{built.stdout}{built.stderr}"
    lines, expected = [], []
    limits = f"{LIMITS.max_velocity} {LIMITS.max_accel} {LIMITS.max_lateral_accel} 10"
    for x, y, h, r, turn, forwards, speed in ARCS:
        lines.append(f"arc {x!r} {y!r} {h!r} {r!r} {turn!r} {int(forwards)} {speed!r} {limits}")
        expected.append(plan_arc(x, y, h, r, turn, forwards, speed, LIMITS))
    for x, y, h, points, forwards, end, speed in PATHS:
        words = " ".join(f"{px!r} {py!r}" for px, py in points)
        ends = "nan" if end is None else repr(end)
        lines.append(f"path {x!r} {y!r} {h!r} {int(forwards)} {ends} {speed!r} {limits} {words}")
        expected.append(plan_path(x, y, h, points, forwards, end, speed, LIMITS))
        for c2 in (False, True):
            drive = Limits(64.1, 221.3, 30, 10, 9, 0.8, 0.14, 0.016, 0.75, 7, 9, c2)
            lines.append(
                f"profile {x} {y} {h} {int(forwards)} {ends} {speed} "
                f"64.1 221.3 30 10 9 .8 .14 .016 .75 7 9 {int(c2)} {words}"
            )
            expected.append(plan_path(x, y, h, points, forwards, end, speed, drive))
    # round numbers, whose states fall right where the robot stops speeding up or slows down
    for speed, accel in ((5, 50), (5, 100), (10, 100), (25, 50), (40, 200)):
        sharp, words = Limits(64.1, accel, 30, 10), f"64.1 {accel} 30 10"
        lines.append(f"path 0 0 0 1 nan {speed} {words} 24 0")
        expected.append(plan_path(0, 0, 0, [(24, 0)], True, None, speed, sharp))
        lines.append(f"arc 0 0 0 12 0.5 1 {speed} {words}")
        expected.append(plan_arc(0, 0, 0, 12, 0.5, True, speed, sharp))
    out = subprocess.run(
        [str(exe)], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True
    ).stdout.splitlines()
    plans, at = [], 0
    while at < len(out):
        count = int(out[at].split()[1])
        plans.append([[float(v) for v in row.split()] for row in out[at + 1 : at + 1 + count]])
        at += 1 + count
    assert len(plans) == len(expected)
    for made, python in zip(plans, expected, strict=True):
        assert len(made) == len(python)
        for row, state in zip(made, python, strict=True):
            want = [state.t, state.s, state.x, state.y, state.heading]
            want += [state.v, state.omega, state.a, state.alpha]
            assert row == pytest.approx(want, rel=1e-9, abs=1e-9)


def test_a_plan_keeps_to_its_limits_and_ends_where_it_goes():
    arc = plan_arc(0, 0, math.pi / 2, 18, -math.pi / 2, True, 64.1, LIMITS)
    end = arc[-1]
    assert (end.x, end.y, end.heading, end.v) == pytest.approx((18, 18, 0, 0), abs=1e-9)
    assert max(s.v for s in arc) == pytest.approx(math.sqrt(12.9 * 18))  # held to its grip
    assert all(abs(s.t - k * 0.01) < 1e-12 for k, s in enumerate(arc[:-1]))  # every 10 ms
    path = plan_path(0, 0, math.pi / 2, [(24, 24), (48, 0)], True, None, 40, LIMITS)
    assert (path[-1].x, path[-1].y) == pytest.approx((48, 0), abs=1e-9)
    assert path[-1].heading == pytest.approx(-math.pi / 4)  # the way its last stretch goes
    for s in path:  # the outside wheels, within the drive's top speed; the robot, within 40
        assert abs(s.v) <= 40 + 1e-9 and abs(s.v) + abs(s.omega) * 5 <= 64.1 + 1e-6
    back = plan_path(0, 0, 0, [(-24, 0)], False, None, 40, LIMITS)
    assert back[-1].x == pytest.approx(-24) and min(s.v for s in back) < -30
    assert back[-1].heading == pytest.approx(0, abs=1e-9)  # still facing +x


def test_the_library_includes_the_headers_it_needs_on_a_robot():
    """PROS's own headers don't bring ``PROS_ERR_F`` along, as vexsim's stand-ins for them do: an
    exported library compiled in the simulator, and not for the robot."""
    source = (ROOT / "vexsim/bridge/cpp/motions/src/vexsim/motions.cpp").read_text(encoding="utf-8")
    assert "PROS_ERR" in source and '#include "pros/error.h"' in source


# --- the drive model ------------------------------------------------------------------------------


def test_the_drive_model_is_worked_out_from_the_robot_and_fitted_to_its_log(tmp_path):
    (tmp_path / "robot.yaml").write_text(SIX_OMNI)
    robot = load_robot(tmp_path / "robot.yaml")
    model = characterize(robot)  # driven open-loop in the simulator, and fitted
    assert model.r2 > 0.99 and model.turned
    assert 0.5 < model.kS < 2 and model.kV == pytest.approx(12 / 87, rel=0.15)
    assert 0.01 < model.kA < 0.05 and model.kT > 0.5 and model.kP == pytest.approx(4 * model.kV)
    rated = 450 / 60 * math.pi * 3.25  # its wheels at the motors' rated speed
    assert model.top_speed == pytest.approx(min((12 - model.kS) / model.kV, rated), abs=0.1)
    assert model.max_velocity == pytest.approx(0.8 * model.top_speed, abs=0.1)
    # its middle wheels hold it in a turn: half their sideways grip (omni rollers, 0.2)
    assert model.max_lateral_accel == pytest.approx(0.5 * 0.2 * 2 / 6 * 386.09, abs=0.1)
    # a robot log fits the same model: the calibration routine's (spins and arcs in it)
    logged = fit(robot, run_routine(robot, standard_routine(robot), noise="default"))
    assert logged.turned and logged.kV == pytest.approx(model.kV, rel=0.05)
    assert logged.kS == pytest.approx(model.kS, abs=0.3)
    assert logged.kT == pytest.approx(model.kT, abs=0.3)
    # a log that doesn't turn the robot says nothing of kT
    straight = [Step("settle", 0.3), Step("a", 1.0, forward=0.3), Step("b", 1.0, forward=0.7)]
    flat = fit(robot, run_routine(robot, [*straight, Step("c", 1.0, forward=-0.5)]))
    assert not flat.turned and flat.kT == 0
    assert drive_section(flat) == f"drive: {{kS: {flat.kS:g}, kV: {flat.kV:g}, kA: {flat.kA:g}}}"
    assert drive_section(logged).endswith(f", kT: {logged.kT:g}}}")
    # an FBLib project's code can't work out the limits, nor a kT its log doesn't tell: those
    # are written too, as C++'s floats (the config's kT; kP is four times kV there as here)
    cpp = drive_cpp(robot, flat)
    assert cpp.startswith(f".maxLateralAccel = {flat.max_lateral_accel:g}f, .driveModel = {{.kS = ")
    assert f".kV = {flat.kV:g}f, .kA = {flat.kA:g}f, .kT = {model.kT:g}f, .maxVelocity = " in cpp
    assert f".kT = {logged.kT:g}f," in drive_cpp(robot, logged) and ".kP" not in cpp
    whole = dataclasses.replace(model, max_accel=120.0, max_lateral_accel=30.0, kA=0.00001)
    cpp = drive_cpp(robot, whole)
    assert ".maxLateralAccel = 30.0f" in cpp and ".kA = 1e-05f" in cpp
    assert cpp.endswith(".maxAccel = 120.0f},")
    # traction wheels in the middle hold a turn far better; an H-drive's strafe wheel doesn't
    # scrub; a mecanum drive has no left and right sides for the model
    assert characterize(load_robot(ROBOTS / "traction_6m.yaml")).max_lateral_accel > 60
    assert characterize(load_robot(ROBOTS / "hdrive_5m.yaml")).kT < 0.3


def test_a_robot_with_cone_beam_sensors_is_characterized_too():
    """The six-bar robot as its CAD has it sees along a cone (phase 25.5). Characterizing a
    drive runs it open-loop with no walls, so it leaves the field, and its sensors then have the
    walls behind them: that raised, and with it a route of that robot wouldn't open in the
    maker."""
    model = characterize(load_robot(ROBOTS / "1239e_six_bar_cad.yaml"))
    assert 0.1 < model.kV < 0.3 and model.max_velocity > 30
    # none of its four wheels is in its middle: in a turn a quarter of their sideways grip holds
    assert model.max_lateral_accel == pytest.approx(0.5 * 0.25 * 0.2 * 386.09, abs=0.1)
    assert fit_log(load_robot(ROBOTS / "mecanum_4m.yaml"), None) is None


# --- arcs and RAMSETE paths as route steps ------------------------------------------------------

STEPS = (
    "  - {move_arc: [18, 90], timeout: 1500}\n"
    "  - {ramsete: [[24, 24], [48, 0]], timeout: 3000, forwards: false, max_velocity: 40, "
    "end_heading: 90}\n"
)


def test_arcs_and_paths_read_with_each_problem_at_its_place():
    data = {"name": "r", "robot": "x.yaml", "start": [0, 0, 0], "steps": []}

    def read(*steps, **top):
        return read_route({**data, "steps": list(steps), **top})

    route, issues = read(
        {"move_arc": [18, -45], "timeout": 1000, "max_accel": 100},
        {"ramsete": [[1, 2], [3, 4.5]], "timeout": 2000, "end_heading": -90, "async": False},
        drive={"kS": 1, "kT": 0, "max_lateral_accel": 20},
    )
    assert issues == [] and route.own_motions
    arc, path = route.steps
    assert (arc.target, arc.options) == ((18, -45), (("max_accel", 100),))
    assert path.target == (1, 2, 3, 4.5) and path.points == [(1, 2), (3, 4.5)]
    assert route.drive == {"kS": 1, "kT": 0, "max_lateral_accel": 20}
    assert label(arc) == "move_arc -45°, radius 18 in max_accel 100"
    assert label(path) == "ramsete (1, 2) (3, 4.5) end_heading -90 not async"
    _, issues = read(
        {"move_arc": [0, 90], "timeout": 1000},
        {"move_arc": [10, 0], "timeout": 1000, "max_velocity": 0},
        {"ramsete": [], "timeout": 1000},
        {"ramsete": [[1, 2], [3]], "timeout": 1000, "lead": 0.5},
        {"ramsete": [1, 2], "timeout": 1000},
        drive={"kV": 0, "kS": -1, "kQ": 1},
    )
    assert [(i.location, i.message) for i in issues] == [
        ("drive.kV", "must be more than 0"),
        ("drive.kS", "must be 0 or more"),
        ("drive.kQ", "unknown key 'kQ'"),
        ("steps[0].move_arc[0]", "the radius must be more than 0 (inches)"),
        ("steps[1].move_arc[1]", "must turn some way: degrees, clockwise positive"),
        ("steps[1].max_velocity", "must be more than 0"),
        ("steps[2].ramsete", "must be the points it goes through: [[x, y], ...] (inches)"),
        ("steps[3].lead", "unknown key 'lead' for ramsete"),
        ("steps[3].ramsete[1]", "must be a point: [x, y] (inches)"),
        ("steps[4].ramsete[0]", "must be a point: [x, y] (inches)"),
        ("steps[4].ramsete[1]", "must be a point: [x, y] (inches)"),
    ]


def test_arcs_and_paths_are_checked_and_run_with_the_routes_drive_model(tmp_path):
    project = team_project(tmp_path)
    path = route_file(project, HEAD + STEPS + "  - {ramsete: [[100, 0]], timeout: 2000}\n")
    checked = load_route(path)
    assert [i.message for i in checked.issues if not i.location.endswith(".timeout")] == [
        "(100, 0) is off the field"
    ]
    robot = checked.robot
    model = characterize(robot)
    assert checked.drive == model  # vexsim's, from the robot
    assert runner_input(checked.route, checked.functions, checked.drive).splitlines() == [
        "vexsim-route 1",
        "start -48 -24 0",
        f"drive {model.kS:.10g} {model.kV:.10g} {model.kA:.10g} {model.kT:.10g} "
        f"{model.kP:.10g} {model.max_velocity:.10g} {model.max_accel:.10g} "
        f"{model.max_lateral_accel:.10g}",
        "1 move_arc 18 90 1500",
        "2 ramsete 24 24 48 0 3000 forwards=false max_velocity=40 end_heading=90",
        "3 ramsete 100 0 2000",
    ]
    with pytest.raises(ValueError, match="need the drive model"):
        runner_input(checked.route, checked.functions)
    # the route's drive: section in place of vexsim's: the limits follow its constants
    route, _ = read_route(
        {"name": "r", "robot": "r.yaml", "start": [0, 0, 0], "drive": {"kV": 0.2, "max_accel": 90}}
    )
    given = route_drive(route, robot)
    assert (given.kS, given.kV, given.kA, given.max_accel) == (model.kS, 0.2, model.kA, 90)
    assert given.top_speed == pytest.approx((12 - model.kS) / 0.2, abs=0.1)
    route, _ = read_route(
        {"name": "r", "robot": "r.yaml", "start": [0, 0, 0], "drive": {"kS": 1, "kV": 0.15}}
    )
    assert route_drive(route, robot).kA == model.kA
    # a robot whose drive has no left and right sides can't drive them
    mecanum = tmp_path / "mecanum.yaml"
    shutil.copy(ROBOTS / "mecanum_4m.yaml", mecanum)
    text = (HEAD + STEPS).replace("../../robot.yaml", "../../mecanum.yaml")
    errors = load_route(route_file(project, text, "mecanum.yaml")).errors
    assert [(i.location, i.message) for i in errors] == [
        (f"steps[{k}].{kind}", f"{kind} drives a differential drive's left and right sides, "
         "and this robot's drivetrain is mecanum")
        for k, kind in ((0, "move_arc"), (1, "ramsete"))
    ]  # fmt: skip


def test_arcs_and_paths_are_mirrored(tmp_path):
    project = team_project(tmp_path)
    path = route_file(project, HEAD + STEPS)
    text, notes = mirror_text(path.read_text(encoding="utf-8"), path, "x")
    assert notes == []
    assert text.splitlines()[-2:] == [
        "  - {move_arc: [18, -90], timeout: 1500}",
        "  - {ramsete: [[-24, 24], [-48, 0]], timeout: 3000, forwards: false, max_velocity: 40, "
        "end_heading: 270}",
    ]
    across, _ = mirror_text(path.read_text(encoding="utf-8"), path, "y")
    assert "{ramsete: [[24, -24], [48, 0]]," in across and "end_heading: 90}" in across


def test_the_server_checks_a_route_with_its_drive_model(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN
    from vexsim.ui.server import create_app

    project = team_project(tmp_path)
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    model = characterize(load_robot(tmp_path / "robot.yaml"))
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        for text in (HEAD + "  - {wait: 10}\n", HEAD + STEPS + "drive: {kT: 0.5}\n"):
            route_file(project, text)
            check = client.post(
                "/api/route/check", json={"path": "project/routes/test.yaml", "text": text}
            ).json()
            drive = check["drive"]  # what an arc would drive with, before there's one
            assert drive["max_velocity"] == model.max_velocity
            assert drive["kT"] == (0.5 if "kT" in text else model.kT)
        assert check["route"]["drive"] == {"kT": 0.5}
        assert [s["kind"] for s in check["route"]["steps"]] == ["move_arc", "ramsete"]
        assert check["route"]["steps"][1]["target"] == [24, 24, 48, 0]


def test_a_route_with_an_arc_and_a_path_exports_with_the_motion_library(tmp_path):
    project = team_project(tmp_path)
    options = "end_heading: 90, b_bar: 4, zeta: 1, settle: false, time_scaling: false"
    route_file(project, HEAD + STEPS.replace("end_heading: 90", options))
    model = characterize(load_robot(tmp_path / "robot.yaml"))
    plan = plan_export(project)
    assert [(f.path, f.state) for f in plan.files] == [
        (GENERATED, "new"),
        ("include/custom/auton.hpp", "new"),
        *((rel, "new") for rel in LIBRARY),
    ]
    source = plan.files[0].after
    assert '#include "vexsim/motions.hpp"' in source
    body = source[source.index("void test_route() {") :].splitlines()
    assert body[1:6] == [
        "    // vexsim's own motions, with the model of the drive the route was simulated with",
        f"    static vexsim::Motions motions(chassis, {{.kS = {model.kS:g}, .kV = {model.kV:g}, "
        f".kA = {model.kA:g}, .kT = {model.kT:g}, .kP = {model.kP:g}, .maxVelocity = "
        f"{model.max_velocity:g}, .maxAccel = {model.max_accel:g}, .maxLateralAccel = "
        f"{model.max_lateral_accel:g}}});",
        "    chassis.setPose(-48, -24, 0);",
        "    motions.moveArc(18, 90, 1500);",
        "    motions.ramsete({{24, 24}, {48, 0}}, 3000, {.forwards = false, .maxVelocity = 40, "
        ".endHeading = 90, .bBar = 4, .zeta = 1, .settle = false, .timeScaling = false});",
    ]
    ours = {rel: change.after for rel, change in ((f.path, f) for f in plan.files[2:])}
    export(project)
    for rel in LIBRARY:
        assert (project / rel).read_text(encoding="utf-8") == ours[rel]
    # the project's own copy, changed, stays: the export says so
    header = project / LIBRARY[0]
    header.write_text(header.read_text(encoding="utf-8") + "// ours\n", encoding="utf-8")
    again = plan_export(project)
    assert not again.changes and not again.left_out
    assert not [f.path for f in again.files if f.path in LIBRARY]
    assert again.library.describe().startswith(f"{LIBRARY[0]} is changed from vexsim's")


def test_a_calibration_fits_the_drive_model_to_its_log(tmp_path):
    from vexsim.app.calibrate import calibrate

    found = calibrate(
        {
            "robot": str(ROBOTS / "full_omni_6m.yaml"),
            "log": str(ROOT / "examples" / "logs" / "full_omni_routine.csv"),
            "results": str(tmp_path),
            "compare_only": True,
        },
        lambda text: None,
    )
    drive = json.loads((tmp_path / found["id"] / "result.json").read_text(encoding="utf-8"))[
        "drive"
    ]
    assert drive["turned"] and drive["r2"] > 0.99 and drive["section"].startswith("drive: {kS: ")
    assert (tmp_path / found["id"] / "drive.yaml").read_text(encoding="utf-8") == drive[
        "section"
    ] + "\n"
    assert drive["cpp"].startswith(".maxLateralAccel = 30.0f, .driveModel = {.kS = ")


# --- the done-when: a route with a RAMSETE path and an arc runs, and exported, drives the same --


def test_a_route_with_a_path_and_an_arc_runs_and_exported_drives_the_same(
    tmp_path, lemlib_build, in_cache
):
    from vexsim.app.runspec import RunSpec

    project = tmp_path / "template"
    shutil.copytree(TEMPLATE, project, ignore=shutil.ignore_patterns(".vexsim"))
    (project / "routes").mkdir()
    shutil.copy(ROBOTS / "lemlib_example.yaml", tmp_path / "robot.yaml")
    route = route_file(
        project,
        "version: 1\nname: Arcs\nrobot: ../../robot.yaml\nstart: [0, 0, 0]\nsteps:\n"
        "  - {ramsete: [[24, 24], [48, 0]], timeout: 4000, async: false}\n"
        "  - {move_arc: [18, 90], timeout: 3000}\n"
        "  - wait_until_done\n",
        "arcs.yaml",
    )
    lemlib_build(project)
    with in_cache():
        ran = run_route(route)
    assert ran["error"] is None and ran["finished"], ran
    path, arc, done = ran["steps"]
    assert not path["timed_out"] and not arc["timed_out"]
    for step in (path, arc):  # blocking and async calls both publish their own result
        assert step["result"] == step["motion_result"]["status"] == "SETTLED"
        assert step["motion_result"]["exit_speed_in_s"] < 2
        assert step["motion_result"]["duration_ms"] > 0
        assert step["motion_result"]["max_lag_in"] >= 0
    # each ends near where its plan does, from where it set off
    assert math.hypot(path["pose"][0] - 48, path["pose"][1]) < 2.5
    assert abs((path["pose"][2] - 135 + 180) % 360 - 180) < 6  # the way the last stretch goes
    x, y, theta = path["lemlib"]
    model = load_route(route).drive
    limits = Limits(model.max_velocity, model.max_accel, model.max_lateral_accel, 10)
    speed = model.max_velocity
    planned = plan_arc(x, y, math.radians(90 - theta), 18, -math.pi / 2, True, speed, limits)[-1]
    assert math.hypot(arc["pose"][0] - planned.x, arc["pose"][1] - planned.y) < 2.5
    assert done["ended_s"] == pytest.approx(arc["ended_s"], abs=0.02)

    # exported, and called from autonomous(): it drives the same
    made = export(project)
    assert [f.path for f in made.files if f.state == "new"][-3:] == list(LIBRARY)
    main = project / "src" / "main.cpp"
    text = main.read_text(encoding="utf-8")
    main.write_text(
        '#include "custom/auton.hpp"\n'
        + text.replace("void autonomous() {", "void autonomous() {\n    arcs();\n    return;", 1),
        encoding="utf-8",
    )
    lemlib_build(project)
    ends = [(s["ended_s"], s["pose"]) for s in ran["steps"]]
    with in_cache():
        spec = RunSpec(robot=str(tmp_path / "robot.yaml"), program=str(project), start=(0, 0, 90))
        drove = where_it_drove(spec, max(t for t, _ in ends) + 0.05)
    for t, pose in ends:
        at = min(drove, key=lambda p: abs(p[0] - t))
        assert abs(at[0] - t) < 0.001
        assert math.hypot(at[1] - pose[0], at[2] - pose[1]) < 0.25, (t, at, pose)


def in_autonomous(tmp_path, build, body, *, robot=None, seconds=12, push=None):
    """What the console says of ``body`` run as the template's autonomous(), with vexsim's motions
    on its chassis and ideal sensors: its lines, in words. The field is big enough to run several
    motions from (0, 0), as setPose() has it. ``robot``: its config (LemLib's example), whose own
    drive model the motions then have. ``push``: a force on the robot (field frame, N) from one
    time to another (s, from when it says "now")."""
    from tests.test_lemlib import console
    from vexsim.bridge.program import CppProgram
    from vexsim.config.field import FieldConfig
    from vexsim.runtime.simulation import Simulation

    project = tmp_path / "motions"
    shutil.copytree(TEMPLATE, project)
    main = project / "src/main.cpp"
    source = main.read_text(encoding="utf-8")
    drive = "{.kS=0.806, .kV=0.1398, .kA=0.0169, .kT=1.107, .kP=0.5591}"
    if robot:
        model = characterize(robot)
        fields = "kS=kS kV=kV kA=kA kT=kT kP=kP maxVelocity=max_velocity maxAccel=max_accel "
        fields += "maxLateralAccel=max_lateral_accel"
        pairs = [field.split("=") for field in fields.split()]
        drive = "{" + ", ".join(f".{cpp}={getattr(model, name)}" for cpp, name in pairs) + "}"
    main.write_text(
        '#include "vexsim/motions.hpp"\n'
        + source.replace(
            "void autonomous() {",
            f"void autonomous() {{\n    vexsim::Motions m(chassis, {drive});\n{body}\n    return;",
            1,
        ),
        encoding="utf-8",
    )
    sim = Simulation(
        robot or load_robot(ROBOTS / "lemlib_example.yaml"),
        program=CppProgram(build(project, motions=True).executable),
        field=FieldConfig(name="big", size_in=(1200, 1200)),
        noise="ideal",
        echo=None,
    )
    if push:
        (start, end, *force), body_of = push, sim.robot

        def shove(w):
            said = [line for line in console(sim) if line.startswith("now ")]
            since = w.time - float(said[-1].split()[1]) / 1000 if said else -1.0
            body_of.external_force = np.array(force if start <= since < end else (0.0, 0.0))

        sim.world.every(10, shove)
    sim.start("autonomous")
    try:
        assert sim.run_until_finished(seconds)
    finally:
        sim.close()
    return [line.split() for line in console(sim)]


SHOW = r"""
    auto show = [&](vexsim::MotionResult r) {
        lemlib::Pose p = chassis.getPose();
        printf("outcome %s %.3f %u %.3f %.3f %.3f\n", r.name(), r.errorIn,
               (unsigned)r.durationMs, p.x, p.y, p.theta);
    };
"""


def off(theta, wanted):
    return abs((float(theta) - wanted + 180) % 360 - 180)


def test_every_motion_settles_facing_the_way_it_ends(tmp_path, build):
    """SETTLED says where the robot is and which way it faces: the next arc or path sets off that
    way. A path that ended a little to the side of its line was put right by turning, driving over
    and stopping there, 40 to 100 degrees off, though nothing had pushed the robot."""
    motions = [  # the call, from (0, 0) facing up the field, and the way it ends (LemLib's degrees)
        ("m.ramsete({{0, 30}, {20, 50}, {50, 50}}, 6000, {}, false)", 90),
        ("m.ramsete({{-24, 24}, {-24, 48}}, 6000, {}, false)", 0),
        ("m.ramsete({{24, 24}, {48, 24}}, 6000, {.endHeading = 180}, false)", 180),
        ("m.ramsete({{-20, -24}, {-48, -24}}, 6000, {.forwards = false}, false)", 90),
        ("m.ramsete({{24, 24}, {48, 24}}, 6000, {.ltv = false}, false)", 90),
        ("m.ramsete({{0, 0.2}}, 4000, {.endHeading = 180}, false)", 180),  # all but there
        ("m.moveArc(18, 90, 3000, {}, false)", 90),
        ("m.moveArc(14, -150, 4000, {.forwards = false}, false)", -150),
        ("m.settle(1.5, 0, {.timeoutMs = 3000, .heading = 0})", 0),  # all of it to the side
        ("m.settle(-3, -4, {.timeoutMs = 4000, .heading = 45})", 45),
    ]
    body = SHOW + "".join(
        f"    chassis.setPose(0, 0, 0);\n    show({call});\n" for call, _ in motions
    )
    rows = [r for r in in_autonomous(tmp_path, build, body, seconds=60) if r[0] == "outcome"]
    assert len(rows) == len(motions)
    for (call, wanted), (_, status, error, _, _, _, theta) in zip(motions, rows, strict=True):
        assert status == "SETTLED", (call, status)
        assert off(theta, wanted) <= 3.5, (call, theta)
        assert float(error) <= 0.75, (call, error)


def with_wheels(grippy, **body):
    """LemLib's example robot with traction wheels where ``grippy`` says, by where a wheel is."""
    robot = load_robot(ROBOTS / "lemlib_example.yaml").model_dump(mode="json")
    robot["body"].update(body)
    for wheel in robot["drivetrain"]["wheels"]:
        if grippy(wheel["pos_in"][0]):
            wheel["type"] = "traction"
    return RobotConfig.model_validate(robot)


@pytest.mark.parametrize("robot", ["weight at the back", "grip at the back"])
def test_motions_settle_on_a_robot_that_turns_about_a_point_off_its_middle(tmp_path, build, robot):
    """Its odometry follows its middle, which swings aside each time it turns to put a miss right
    or to face the way it ends. It went round its target until its time was up."""
    if robot == "weight at the back":
        config = with_wheels(lambda x: False, cg_in=[-2.5, 0, 3.5])
    else:
        config = with_wheels(lambda x: x < -1)
    motions = [
        ("m.moveArc(18, 90, 7000, {}, false)", 90),
        ("m.moveArc(18, -90, 7000, {.forwards = false}, false)", -90),
        ("m.moveArc(18, 150, 7000, {.forwards = false}, false)", 150),
        ("m.ramsete({{24, 24}}, 7000, {.endHeading = 90}, false)", 90),
        ("m.ramsete({{-24, -24}}, 7000, {.forwards = false, .endHeading = 90}, false)", 90),
        ("m.settle(3, 3, {.timeoutMs = 5000, .heading = 0})", 0),
    ]
    body = SHOW + "".join(
        f"    chassis.setPose(0, 0, 0);\n    show({call});\n" for call, _ in motions
    )
    lines = in_autonomous(tmp_path, build, body, robot=config, seconds=60)
    rows = [r for r in lines if r[0] == "outcome"]
    for (call, wanted), (_, status, error, _, _, _, theta) in zip(motions, rows, strict=True):
        assert status == "SETTLED" and off(theta, wanted) <= 3.5, (call, status, theta)
        assert float(error) <= 1.5, (call, error)


def test_a_tight_bend_right_away_isnt_begun_backwards(tmp_path, build):
    """To be ready for the slide a bend will bring, the robot would have to be behind its path by
    then. Where the bend comes at once it backed up for that, by up to 5 in, and took up to five
    times as long. Whatever the robot: until it has measured its slide it was taken for one that
    slides, and afterwards an omni robot's is larger."""
    short = ("m.moveArc(6, 30, 4000)", "m.ramsete({{-1, 3}}, 4000)", "m.moveArc(10, -90, 4000)")
    body = (
        SHOW
        + """
    float back = 0;
    auto watch = [&] {
        back = 0;
        while (chassis.isInMotion()) {
            back = std::max(back, -chassis.getPose().y);
            pros::delay(10);
        }
    };
"""
    )
    calls = [*short, "m.ramsete({{0, 30}, {25, 45}, {40, 20}}, 6000)", *short]
    for call in calls:
        body += f"    chassis.setPose(0, 0, 0);\n    {call};\n    watch();\n    show(m.last());\n"
        body += '    printf("back %.3f\\n", back);\n'
    for name, grippy in (("omni", False), ("traction", True)):
        config = with_wheels(lambda x, grippy=grippy: grippy)
        lines = in_autonomous(tmp_path / name, build, body, robot=config, seconds=60)
        ended = [line for line in lines if line[0] == "outcome"]
        back = [float(line[1]) for line in lines if line[0] == "back"]
        assert len(ended) == len(back) == len(calls)
        for call, (_, status, _, took, *_), inches in zip(calls, ended, back, strict=True):
            assert status == "SETTLED" and inches < 0.2, (name, call, status, inches)
            assert call not in short or int(took) < 2000, (name, call, took)


def test_a_robot_with_grip_at_one_end_gets_round_corners_and_to_a_point(tmp_path, build):
    """Thrown wide at a corner, it stood still where its way back and the plan's own turning
    cancelled out, for the plan waited for it there. And sent to a point close to the one it
    turns about, it rocked to and fro: from there the target was one way and then the other."""
    config = with_wheels(lambda x: x < -1)
    calls = [
        "m.ramsete({{-36, -12}, {12, 0}, {48, 36}}, 12000, {.forwards = false}, false)",
        "m.settle(4, -4.5, {.timeoutMs = 6000})",
        "m.settle(-5.6, -10.6, {.timeoutMs = 6000})",
        "m.settle(0.2, 1, {.timeoutMs = 6000})",
        "m.settle(3, -1, {.timeoutMs = 6000, .heading = 90})",
    ]
    body = SHOW + "".join(f"    chassis.setPose(0, 0, 0);\n    show({call});\n" for call in calls)
    lines = in_autonomous(tmp_path, build, body, robot=config, seconds=60)
    ended = [line for line in lines if line[0] == "outcome"]
    assert len(ended) == len(calls)
    for call, (_, status, error, *_) in zip(calls, ended, strict=True):
        assert status == "SETTLED" and float(error) < 1.5, (call, status, error)


def test_a_robot_on_four_omni_wheels_settles_after_a_shove(tmp_path, build):
    """With none in the middle, nothing stops a robot that slides as it turns on the spot: the
    front wheels push one way and the back ones the other. It turned while it still slid, went on
    for inches each time, and gave up beside its target after 8 s."""
    from vexsim.bench.motions import PROJECT
    from vexsim.bench.scenario import LoadedScenario, validate_scenario
    from vexsim.bench.trial import run_trial

    robot = load_robot(ROBOTS / "full_omni_6m.yaml").model_dump(mode="json")
    drivetrain = robot["drivetrain"]
    drivetrain["wheels"] = [w for w in drivetrain["wheels"] if abs(w["pos_in"][0]) > 1]
    corners = {w["name"] for w in drivetrain["wheels"]}
    assert len(corners) == 4
    for group in drivetrain["gearing"].values():
        group["wheels"] = [name for name in group["wheels"] if name in corners]
    (tmp_path / "four.yaml").write_text(json.dumps(robot), encoding="utf-8")
    scenario = {
        "version": 1,
        "name": "shoved as it ends",
        "robot": "four.yaml",
        "start": {"x": -40, "y": -20, "heading": 0},
        "noise": "default",
        "time_limit_s": 12,
        "task": {"type": "follow", "waypoints": [[-40, -20], [8, -20]], "tolerance_in": 2},
        # to its left as it comes in: 12 in off its line, and still sliding at 30 in/s
        "disturbances": [{"type": "push", "at_s": 0.65, "duration_s": 0.35, "force_n": [0, 30]}],
        "controllers": [{"name": "motions", "kind": "vexsim_motions"}],
    }
    loaded = LoadedScenario(validate_scenario(scenario).raise_for_errors(), tmp_path)
    executable = build(PROJECT, motions=True).executable
    for seed in (0, 1):
        trial = run_trial(loaded, seed, "robot code", loaded.controllers[0], executable=executable)
        m = trial.metrics
        assert m.reported == "SETTLED" and m.control_error_in < 0.75, (seed, m.reported)
        assert m.completion_time_s < 6  # (the plan takes 1.1)


def test_a_drive_that_scrubs_hard_still_goes(tmp_path, build):
    """Six traction wheels under 8 kg take 5.2 V to turn: more than a plan lets the motors have
    over their back EMF. Every motion was IMPOSSIBLE, a straight one too, which doesn't scrub."""
    config = with_wheels(lambda x: True, mass_kg=8.0)
    assert 5 < characterize(config).kS + characterize(config).kT < 10.5
    body = (
        SHOW
        + r"""
    chassis.setPose(0, 0, 0);
    show(m.ramsete({{0, 48}}, 6000, {}, false));
    chassis.setPose(0, 0, 0);
    show(m.moveArc(18, 90, 6000, {}, false));
    """
    )
    lines = in_autonomous(tmp_path, build, body, robot=config, seconds=20)
    straight, arc = [r for r in lines if r[0] == "outcome"]
    assert straight[1] == arc[1] == "SETTLED" and off(arc[6], 90) <= 3.5
    assert int(straight[3]) < 2000


def test_a_shoved_robot_goes_back_to_its_point_and_its_heading(tmp_path, build):
    body = (
        SHOW
        + r"""
    chassis.setPose(0, 0, 0);
    printf("now %u\n", (unsigned)pros::millis());
    show(m.ramsete({{0, 36}}, 8000, {}, false));
    """
    )
    # to its left as it stops (it faces +x on the field): it has to turn, drive back and turn again
    lines = in_autonomous(tmp_path, build, body, seconds=20, push=(0.7, 1.0, 0.0, 40.0))
    [(_, status, error, duration, _, _, theta)] = [r for r in lines if r[0] == "outcome"]
    assert status == "SETTLED" and float(error) <= 0.75 and off(theta, 0) <= 3.5
    assert 1500 < int(duration) < 5000


def test_a_motion_left_moving_is_stopped_if_nothing_follows(tmp_path, build):
    """A chained motion ends at speed for the next one to take over. With none, the drive went on
    with its last voltage: 24 in in 1.2 s, and cancelAllMotions() didn't stop it."""
    body = r"""
    auto where = [&](const char* what) { printf("at %s %.2f\n", what, chassis.getPose().y); };
    auto passing = [&] {
        chassis.setPose(0, 0, 0);
        return m.ramsete({{0, 30}}, 3000, {.endVelocity = 20}, false);
    };
    printf("ended %s\n", passing().name());
    where("exit");
    pros::delay(1200);
    where("nothing");
    // something takes over: vexsim's next motion, LemLib's (after a short pause), the code itself
    passing();
    m.ramsete({{0, 60}}, 3000, {.endVelocity = 20}, false);
    where("vexsim");
    pros::delay(500);
    passing();
    pros::delay(20);
    chassis.moveToPoint(0, 60, 2500, {}, false);
    where("lemlib");
    passing();
    leftMotors.move_voltage(9000);
    rightMotors.move_voltage(9000);
    pros::delay(400);
    where("own");
    leftMotors.brake();
    rightMotors.brake();
    pros::delay(500);
    passing();
    pros::delay(48);  // just in time: the motors show it only a moment later
    leftMotors.move_voltage(9000);
    rightMotors.move_voltage(9000);
    pros::delay(400);
    where("late");
    leftMotors.brake();
    rightMotors.brake();
    pros::delay(500);
    // queued behind it, as an export's motions are
    chassis.setPose(0, 0, 0);
    m.ramsete({{0, 30}}, 3000, {.endVelocity = 20});
    m.ramsete({{0, 60}}, 3000);
    chassis.waitUntilDone();
    where("queued");
    """
    lines = in_autonomous(tmp_path, build, body, seconds=40)
    assert [r[1] for r in lines if r[0] == "ended"] == ["PASSED"]
    y = {r[1]: float(r[2]) for r in lines if r[0] == "at"}
    assert y["exit"] == pytest.approx(30, abs=1.5)
    assert y["nothing"] < y["exit"] + 4
    assert y["vexsim"] == pytest.approx(60, abs=2) and y["queued"] == pytest.approx(60, abs=0.75)
    assert y["lemlib"] == pytest.approx(60, abs=3)
    assert y["own"] > 40 and y["late"] > 40  # (at 9 V it's 50 in/s and more)


def test_a_motion_with_no_volts_to_drive_with_says_so(tmp_path, build):
    body = (
        SHOW
        + r"""
    chassis.setPose(0, 0, 0);
    show(m.ramsete({{0, 24}}, 2000, {.maxVolts = 1.5}, false));
    show(m.moveArc(18, 90, 2000, {.maxVolts = 1.5}));
    chassis.waitUntilDone();
    show(m.last());
    show(m.ramsete({{0, 24}}, 3000, {}, false));  // and the queue goes on
    """
    )
    rows = [r[1:] for r in in_autonomous(tmp_path, build, body, seconds=20) if r[0] == "outcome"]
    assert [r[0] for r in rows] == ["IMPOSSIBLE", "RUNNING", "IMPOSSIBLE", "SETTLED"]
    assert float(rows[2][4]) == pytest.approx(0, abs=0.01)  # it hadn't moved


def test_settling_and_cancellation_on_a_lemlib_chassis(tmp_path, build):
    """A pure sideways miss requires turning and driving. Cancellation must release the queue."""
    from tests.test_lemlib import console
    from vexsim.bridge.program import CppProgram
    from vexsim.runtime.simulation import Simulation

    project = tmp_path / "settling"
    shutil.copytree(TEMPLATE, project)
    main = project / "src/main.cpp"
    body = r"""
    vexsim::Motions m(chassis, {.kS=0.806, .kV=0.1398, .kA=0.0169, .kT=1.107, .kP=0.5591});
    auto show = [&](vexsim::MotionResult r) {
        printf("outcome %s %s %.5f %.5f %u %.5f\n", r.name(), m.last().name(), r.errorIn,
               r.exitSpeedInS, (unsigned)r.durationMs, r.maxLagIn);
    };
    chassis.setPose(0, 0, 0);
    show(m.settle(1.5, 0));
    m.ramsete({{24, 36}}, 4000);
    pros::delay(120);
    chassis.cancelMotion();
    chassis.waitUntilDone();
    show(m.last());
    show(m.moveArc(18, 90, 50, {}, false));
    show(m.moveArc(18, 5, 3000, {.settle=false}, false));
    chassis.setPose(0, 0, 0);
    show(m.ramsete({{0, 12}}, 2000, {.endVelocity=10, .ltv=true}, false));
    printf("handoff %d %d\n", int(leftMotors.get_voltage()), int(rightMotors.get_voltage()));
    show(m.ramsete({{0, 24}}, 2000, {}, false));
    // Aim beyond the field wall. A persistent obstruction must end as a stall.
    chassis.setPose(0, 0, 0);
    show(m.ramsete({{0, 150}}, 4500, {}, false));
    return;
    """
    source = main.read_text(encoding="utf-8")
    main.write_text(
        '#include "vexsim/motions.hpp"\n'
        + source.replace("void autonomous() {", "void autonomous() {" + body, 1),
        encoding="utf-8",
    )
    exe = build(project, motions=True).executable
    sim = Simulation(
        load_robot(ROBOTS / "lemlib_example.yaml"),
        program=CppProgram(exe),
        noise="ideal",
        echo=None,
    )
    sim.start("autonomous")
    try:
        assert sim.run_until_finished(12)
    finally:
        sim.close()
    rows = [line.split()[1:] for line in console(sim) if line.startswith("outcome ")]
    handoff = next(line for line in console(sim) if line.startswith("handoff "))
    assert all(abs(int(v)) > 100 for v in handoff.split()[1:])
    assert float(rows[4][3]) > 2
    statuses = ["SETTLED", "CANCELLED", "TIMEOUT", "PASSED", "PASSED", "SETTLED", "STALLED"]
    assert [row[0] for row in rows] == statuses, rows
    assert int(rows[-1][4]) == 4500 and float(rows[-1][5]) > 2
    assert all(row[0] == row[1] for row in rows)
    assert float(rows[0][2]) <= 0.5 and float(rows[0][3]) < 2
    assert 60 <= int(rows[0][4]) <= 750
    assert int(rows[2][4]) == 50
