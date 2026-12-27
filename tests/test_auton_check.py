"""Phase 14.5: the autonomous check's pieces, on runs made to a known answer, with a team's
project (tests/teamproject.py: its routines left40 and right30, on LemLib's example robot and
the game's field).

The whole check (a routine on a simulated "real" robot, calibrated and not) is in
test_calibration_sessions.py, marked ``session``.
"""

import math

import numpy as np
import pytest

from tests.conftest import ROOT
from tests.teamproject import team_workspace
from vexsim.calibration.auton import (
    AutonError,
    Marks,
    RealRun,
    SimRun,
    compare,
    end_pose,
    load_marks,
    named_corners,
    parse_end,
    report_text,
    routine_for,
    tape_marks,
    wheel_travel,
)
from vexsim.calibration.log import RobotLog
from vexsim.cli import main
from vexsim.config import load_field, load_robot

ROBOT = ROOT / "examples" / "robots" / "lemlib_example.yaml"  # the team project's: 15 x 14 in
FIELD = ROOT / "examples" / "fields" / "v5rc_override.yaml"  # 140.4 in between the walls
FBLIB_PROJECT = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
CONFIG, FIELD_CONFIG = load_robot(ROBOT), load_field(FIELD)


@pytest.fixture(scope="module")
def project(tmp_path_factory):
    """The team's project, whose routines left40 and right30 log as "Left 40" and "Right 30"."""
    return team_workspace(tmp_path_factory.mktemp("team"))


# --- the end, from tape marks -----------------------------------------------------------------


@pytest.mark.parametrize(
    "text",
    [
        "front-left: 23.5 from -x, 40 from +y; back-right: 35.25 from -x, 52 from +y",
        "FL -x 23.5 +y 40, BR -x 35 1/4 +y 52",
        "left front 23.5 in from -x and 40 in from +y, right back 35.25 from -x and 52 from +y",
    ],
)
def test_tape_marks_read_however_theyre_written(text):
    corners = parse_end(text)
    assert [(c.name, c.x_wall, c.x_in, c.y_wall, c.y_in) for c in corners] == [
        ("front-left", "-x", 23.5, "+y", 40.0),
        ("back-right", "-x", 35.25, "+y", 52.0),
    ]


@pytest.mark.parametrize(
    ("text", "says"),
    [
        ("front-left: 23.5 from -x; back-right: 3 from -x, 4 from +y", "one x wall and one y"),
        ("top-left: 1 from -x, 2 from +y; back-right: 3 from -x, 4 from +y", "name each corner"),
        ("front-left: 1 from -x, 2 from +y", "two different corners"),
        ("FL 1 -x 2 +y, FL 3 -x 4 +y", "two different corners"),
        ("FL 1 -x 2 -x, BR 3 -x 4 +y", "one x wall and one y"),
    ],
)
def test_tape_marks_that_dont_read_say_why(text, says):
    with pytest.raises(AutonError, match=says):
        parse_end(text)


@pytest.mark.parametrize("pose", [(47.95, 22.82, 205.3), (-30.0, 10.0, 90.0), (5.0, -40.0, 333.0)])
def test_the_end_pose_comes_back_from_its_tape_marks(pose):
    text = tape_marks(CONFIG, FIELD_CONFIG, pose, step=0.01)
    found = end_pose(CONFIG, FIELD_CONFIG, parse_end(text))
    assert math.dist(found.pose[:2], pose[:2]) < 0.02
    assert abs((found.heading - pose[2] + 180) % 360 - 180) < 0.1
    assert found.misfit_in < 0.03


def test_marks_that_dont_fit_the_robot_show_it():
    corners = parse_end("FL: 30 from -x, 40 from +y; BR: 50 from -x, 52 from +y")  # 23 in apart
    found = end_pose(CONFIG, FIELD_CONFIG, corners)
    assert found.misfit_in == pytest.approx(math.hypot(20, 12) - math.hypot(15, 14), abs=0.01)
    body = CONFIG.body.model_copy(update={"footprint_in": (5.0, 4.0)})
    small = CONFIG.model_copy(update={"body": body})  # its front corners 4 in apart
    with pytest.raises(AutonError, match="too close together"):
        end_pose(
            small, FIELD_CONFIG, parse_end("FL: 30 from -x, 40 from +y; FR: 30 from -x, 44 from +y")
        )


def test_the_robots_corners_are_its_outlines_furthest():
    assert named_corners(CONFIG) == {  # a footprint's corners
        "front-left": (7.5, 7.0),
        "front-right": (7.5, -7.0),
        "back-left": (-7.5, 7.0),
        "back-right": (-7.5, -7.0),
    }
    # an outline's: the point furthest along each diagonal, not the furthest forward or back
    # (the six-bar's CAD outline reaches x 8.15 at the front and -7.55 at the back)
    six_bar = load_robot(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml")
    assert named_corners(six_bar) == {
        "front-left": (6.35, 6.89),
        "front-right": (6.35, -6.89),
        "back-left": (-7.0, 6.8),
        "back-right": (-7.0, -6.8),
    }


# --- the pass marks ---------------------------------------------------------------------------


def test_the_pass_marks_are_the_teams_if_it_has_them(tmp_path):
    assert load_marks(tmp_path) == Marks()
    team = tmp_path / "workspace"
    (team / ".vexsim").mkdir(parents=True)
    (team / ".vexsim" / "calibration.yaml").write_text("max_distance_in: 1.5\nmax_heading_deg: 3\n")
    inside = team / "logs" / "today"
    inside.mkdir(parents=True)
    marks = load_marks(inside)  # the nearest folder above that has one
    assert (marks.max_distance_in, marks.max_heading_deg) == (1.5, 3.0)
    assert "calibration.yaml" in marks.source
    marks = load_marks(inside, max_heading_deg=5.0)  # the command line's over the team's
    assert (marks.max_distance_in, marks.max_heading_deg) == (1.5, 5.0)
    (team / ".vexsim" / "calibration.yaml").write_text("max_distance_in: -1\n")
    with pytest.raises(AutonError, match="above 0"):
        load_marks(inside)


def test_marks_finer_than_a_tape_measure_warn():
    assert Marks(2.0, 2.0).warnings() == []
    warnings = Marks(0.25, 0.5).warnings()
    assert len(warnings) == 2 and "tape measure" in warnings[0]


def test_a_log_names_its_routine(project):
    assert routine_for(project, "Left 40") == "left40"  # its name, without spaces and case
    with pytest.raises(AutonError, match="--routine"):
        routine_for(project, "Left 99")
    # an FBLib routine by the name its selector lists it under too
    assert routine_for(FBLIB_PROJECT, "L_5P") == routine_for(FBLIB_PROJECT, "left5pin")
    assert routine_for(FBLIB_PROJECT, "L_5P") == "left5pin"


# --- comparing, on made-up runs ---------------------------------------------------------------


def logged(path: np.ndarray) -> RobotLog:
    """A log of a code's pose (rows of time s, x, y in, heading degrees counter-clockwise),
    still at the origin for a moment before the routine's setPose puts it at its start."""
    rows = [[t * 1000.0, 0.0, 0.0, 90.0] for t in np.arange(0, 0.2, 0.01)]
    rows += [[1000 * (0.2 + t), x, y, 90.0 - h] for t, x, y, h in path]
    names = ["time_ms", "pose_lemlib_x_in", "pose_lemlib_y_in", "pose_lemlib_theta_deg"]
    return RobotLog.from_rows(names, rows, {"name": "Left 40"})


def drive(speed: float = 20.0, seconds: float = 5.0, offset: float = 0.0) -> np.ndarray:
    """Straight along +x from (10, 0) at ``speed`` in/s, ``offset`` in to the side."""
    t = np.arange(0, seconds, 0.01)
    return np.column_stack([t, 10 + speed * t, np.full(len(t), offset), np.zeros(len(t))])


MARKS = Marks(2.0, 2.0)


def made_check(real_path, real_end, sim_paths, sim_ends, marks=MARKS):
    from vexsim.calibration.auton import EndPose

    run = RealRun("real.csv", logged(real_path), EndPose(*real_end, 0.0, ()))
    sims = [
        SimRun(k, end, end, logged(p), np.zeros((0, 4)))
        for k, (p, end) in enumerate(zip(sim_paths, sim_ends, strict=True))
    ]
    return compare("left40", (10.0, 0.0, 0.0), marks, [run], sims)


def test_a_run_like_the_simulated_ones_passes():
    found = made_check(drive(), (110.3, 0.2, 0.5), [drive()] * 3, [(110.0, 0.0, 0.0)] * 3)
    assert found.passed and found.run_rms_in == pytest.approx(0.0, abs=1e-6)
    assert found.end_off[0] == pytest.approx(math.hypot(0.3, 0.2))
    assert found.runs[0].parted_s is None


def test_a_run_that_ends_elsewhere_fails_on_its_end():
    found = made_check(drive(), (113.0, 0.0, 3.0), [drive()] * 3, [(110.0, 0.0, 0.0)] * 3)
    assert not found.passed
    assert any("ends 3.0 in" in f for f in found.failures)
    assert any("turned 3.0 degrees" in f for f in found.failures)


def test_a_run_that_drives_differently_fails_on_the_run_though_it_ends_the_same():
    # the simulated robot is faster: the same path, sooner, ending in the same place
    found = made_check(drive(), (110.0, 0.0, 0.0), [drive(speed=24)] * 3, [(110.0, 0.0, 0.0)] * 3)
    assert not found.passed and found.end_off[0] == pytest.approx(0.0)
    assert found.run_rms_in > 2 and "through the run" in found.failures[0]
    assert found.runs[0].parted_s == pytest.approx(0.5, abs=0.02)  # 2 in apart at 4 in/s


def test_simulated_runs_with_no_log_are_compared_by_their_ends_and_the_check_says_so():
    from vexsim.calibration.auton import EndPose

    end = (110.0, 0.0, 0.0)
    real = RealRun("real.csv", logged(drive()), EndPose(110.3, 0.2, 0.5, 0.0, ()))
    sims = [SimRun(k, end, end, None, np.zeros((0, 4))) for k in range(3)]
    found = compare("left40", (10.0, 0.0, 0.0), MARKS, [real], sims)
    assert found.passed and found.run_rms_in is None  # on the ends alone
    assert found.warnings == [
        "no simulated run left a log of its code's (vexsim_log::start): only where the runs "
        "ended is compared"
    ]
    assert "- real.csv: no simulated run's pose to compare it with." in report_text(found)
    # their logs, without the code's pose in them
    unposed = RobotLog.from_rows(["time_ms", "battery_mv"], [[0.0, 12800.0], [10.0, 12800.0]])
    sims = [SimRun(k, end, end, unposed, np.zeros((0, 4))) for k in range(3)]
    found = compare("left40", (10.0, 0.0, 0.0), MARKS, [real], sims)
    assert found.warnings == [
        "the simulated runs' logs have no pose of their code's (vexsim_log::pose): only where "
        "the runs ended is compared"
    ]
    # with their poses, nothing to say
    assert made_check(drive(), (110.3, 0.2, 0.5), [drive()] * 3, [end] * 3).warnings == []


def test_spreads_tell_when_the_marks_are_tighter_than_the_simulation_can_tell():
    ends = [(107.0, 0.0, 0.0), (110.0, 0.0, 0.0), (113.0, 0.0, 0.0)]
    found = made_check(drive(), (110.0, 0.0, 0.0), [drive()] * 3, ends)
    assert found.sim_spread == pytest.approx((3.0, 0.0))
    assert any("the simulated runs alone end up to 3.0 in" in w for w in found.warnings)


def test_the_readings_count_each_motors_turns_by_its_own_gearing():
    """Each drive side's wheel travel since the setPose, on the check's readings, from its
    motors' degrees: 1239E's six-bar has a 5.5 W motor a side among two blue ones, geared to
    turn the wheels as fast at its 200 rpm, so a third as far."""
    six_bar = load_robot(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml")
    ports = (-15, -14, -13, 8, 7, 10)
    names = ["time_ms", "pose_lemlib_x_in", "pose_lemlib_y_in", "pose_lemlib_theta_deg"]
    names += [f"m{abs(p)}_deg" for p in ports]
    rows = []
    for k in range(100):  # at the origin for 0.2 s, set at (10, 0), then straight ahead
        blue = 50.0 + 10.0 * max(k - 20, 0)  # the blue motors' degrees
        turned = [(1 if p > 0 else -1) * blue / (3 if abs(p) in (15, 8) else 1) for p in ports]
        rows.append([k * 10.0, 0.0 if k < 20 else 10.0 + 0.1 * (k - 20), 0.0, 90.0, *turned])
    log = RobotLog.from_rows(names, rows, {"name": "L_5P"})
    wheel_in = six_bar.drivetrain.wheels[0].diameter_in
    per_deg = 0.75 * math.pi * wheel_in / 360  # in a blue motor's degree, at 36:48
    rolled = 10.0 * np.maximum(np.arange(100) - 20, 0) * per_deg
    for side in ("left", "right"):
        assert wheel_travel(six_bar, side, log) == pytest.approx(rolled)


def test_check_auton_needs_an_end_for_each_log(project, tmp_path, capsys):
    log = tmp_path / "left40.csv"
    logged(drive()).write(log)
    args = ["calibration", "check-auton", str(ROBOT), str(log), str(log), "--program", str(project)]
    assert main([*args, "--field", str(FIELD), "--end", "FL 1 -x 2 +y, BR 3 -x 4 +y"]) != 0
    assert "one --end for each log" in capsys.readouterr().out


def test_logs_of_different_routines_arent_checked_together(project, tmp_path, capsys):
    left, right = tmp_path / "left.csv", tmp_path / "right.csv"
    logged(drive()).write(left)
    other = logged(drive())
    other.info["name"] = "Right 30"
    other.write(right)
    end = "FL 1 -x 2 +y, BR 3 -x 4 +y"
    args = ["calibration", "check-auton", str(ROBOT), str(left), str(right)]
    args += ["--program", str(project), "--field", str(FIELD), "--end", end, "--end", end]
    assert main(args) != 0
    assert "different routines (Left 40, Right 30)" in capsys.readouterr().out
