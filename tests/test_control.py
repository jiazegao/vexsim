"""Phase 5: control algorithms, alone and driving the simulated robot."""

import math
import types

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.algorithms.control.arrival import TRIES, Arrival, aim, go
from vexsim.algorithms.control.base import (
    ChassisGeometry,
    DriveCommand,
    scale_to_limit,
    wrap_degrees,
)
from vexsim.algorithms.control.paths import (
    PurePursuit,
    Ramsete,
    generate_trajectory,
    make_ramsete,
    merged,
    spline,
)
from vexsim.algorithms.control.pid import PID, ExitCondition
from vexsim.algorithms.control.profiles import SCurveProfile, TrapezoidProfile
from vexsim.algorithms.localization.base import Pose
from vexsim.bench.scenario import load_scenario
from vexsim.bench.trial import run_trial
from vexsim.config import load_robot
from vexsim.config.robot import RobotConfig
from vexsim.runtime.simulation import ORIGIN, Simulation

CONFIG = load_robot(EXAMPLE_ROBOT)
GEOMETRY = ChassisGeometry.from_config(CONFIG)


# --- building blocks -------------------------------------------------------------------------


@pytest.mark.parametrize("width", [10.0, 12.0])
def test_ramsete_dimensionless_gain(width):
    geometry = ChassisGeometry(width, 3.25, 60)
    trajectory = generate_trajectory([(0, 0), (24, 0)], geometry)
    controller = Ramsete(trajectory, geometry)
    assert controller.b == pytest.approx(2 / (width * 0.0254) ** 2)
    assert controller.zeta == 0.7
    assert Ramsete(trajectory, geometry, b_bar=4).b == pytest.approx(2 * controller.b)
    assert Ramsete(trajectory, geometry, b=5).b == 5


def test_geometry_from_config():
    assert GEOMETRY.track_width_in == pytest.approx(12.0)
    assert GEOMETRY.wheel_diameter_in == pytest.approx(3.25)
    assert GEOMETRY.max_speed_in_s == pytest.approx(450 / 60 * math.pi * 3.25)
    assert GEOMETRY.wheel_speeds(10.0, 1.0) == pytest.approx((4.0, 16.0))


def test_helpers():
    assert wrap_degrees(190) == pytest.approx(-170)
    assert wrap_degrees(-180) == pytest.approx(180)
    assert scale_to_limit(24, 12, 12) == pytest.approx((12, 6))
    assert scale_to_limit(3, -4, 12) == (3, -4)
    assert DriveCommand.stop() == DriveCommand(0.0, 0.0)


def test_pid_terms_and_integral_zone():
    pid = PID(kp=2.0, ki=1.0, kd=0.5, integral_zone=5.0)
    assert pid.update(10.0, 0.1) == pytest.approx(20.0)  # outside the zone: no integral
    assert pid.update(4.0, 0.1) == pytest.approx(8.0 + 0.4 + 0.5 * (4.0 - 10.0) / 0.1)
    pid.update(-1.0, 0.1)  # sign change resets the integral
    assert pid._integral == 0.0


def test_exit_condition_needs_a_hold():
    exit_ = ExitCondition(tolerance=1.0, hold_s=0.05)
    assert not any(exit_.update(0.5, 0.01) for _ in range(4))
    assert exit_.update(0.5, 0.01)
    assert not exit_.update(2.0, 0.01)


@pytest.mark.parametrize("distance", [48.0, 4.0, -30.0])
def test_trapezoid_profile(distance):
    prof = TrapezoidProfile(distance, max_velocity=60.0, max_accel=120.0)
    t = np.linspace(0, prof.duration, 2001)
    states = [prof.sample(x) for x in t]
    v = np.array([s.velocity for s in states])
    assert prof.sample(prof.duration).position == pytest.approx(distance)
    assert np.abs(v).max() <= 60.0 + 1e-9
    assert np.abs(np.diff(v) / np.diff(t)).max() <= 120.0 * 1.001
    # Velocity integrates to position.
    assert np.trapezoid(v, t) == pytest.approx(distance, rel=1e-3)


@pytest.mark.parametrize("distance", [48.0, 6.0, -24.0])
def test_scurve_profile(distance):
    prof = SCurveProfile(distance, max_velocity=60.0, max_accel=120.0, max_jerk=1200.0)
    t = np.arange(0, prof.duration, 0.001)
    acc = np.array([prof.sample(x).acceleration for x in t])
    vel = np.array([prof.sample(x).velocity for x in t])
    assert prof.sample(prof.duration).position == pytest.approx(distance, rel=1e-3)
    assert np.abs(vel).max() <= 60.0 * 1.001
    assert np.abs(acc).max() <= 120.0 * 1.01
    assert np.abs(np.diff(acc) / 0.001).max() <= 1200.0 * 1.05  # jerk-limited
    trap = TrapezoidProfile(distance, 60.0, 120.0)
    assert prof.duration > trap.duration  # smoothness costs a little time


def test_spline_passes_through_waypoints_and_is_smooth():
    waypoints = [(0, 0), (30, 0), (40, 30), (10, 40)]
    path = spline(waypoints)
    for w in waypoints:
        assert np.hypot(*(path - w).T).min() < 1e-6
    turning = np.abs(np.diff(np.unwrap(np.arctan2(*np.diff(path, axis=0)[:, ::-1].T))))
    assert np.degrees(turning).max() < 15  # no corners


def test_points_that_all_but_coincide_dont_say_which_way_a_path_ends():
    """A last point given twice had `follow` turn right round, and call that settled."""
    for last in (
        [(24, 24), (24, 24)],
        [(24, 24), (24.2, 23.9)],
        [(23.9, 24.2), (24.1, 24), (24, 24)],
    ):
        path = [(0, 0), *last]
        ways = PurePursuit(path, GEOMETRY).heading, make_ramsete(path, GEOMETRY).heading
        assert ways == pytest.approx((45, 45), abs=1), last
    # one that goes nowhere has no way to face, and ends at once
    nowhere = make_ramsete([(3, 4), (3, 4)], GEOMETRY)
    assert nowhere.heading is None and nowhere.trajectory.duration == 0
    assert PurePursuit([(3, 4), (3, 4)], GEOMETRY).heading is None
    # points a team means are all gone through
    assert len(merged([(0, 0), (1, 0), (1.5, 0), (30, 0)])) == 4


def test_trajectory_respects_limits():
    traj = generate_trajectory([(0, 0), (40, 0), (40, 40)], GEOMETRY, max_lateral_accel_in_s2=40)
    x, y, h, v, w = traj.states.T
    assert (x[-1], y[-1]) == pytest.approx((40, 40), abs=0.1)
    assert v[0] == 0 and v[-1] == pytest.approx(0)
    assert v.max() <= 0.7 * GEOMETRY.max_speed_in_s + 1e-6
    assert np.abs(v * w).max() <= 40 * 1.05
    outer = np.abs(v) + np.abs(w) * GEOMETRY.track_width_in / 2
    assert outer.max() <= GEOMETRY.max_speed_in_s * 1.01


def test_aim_turns_no_further_than_it_must():
    rng = np.random.default_rng(3)
    for _ in range(300):
        pose = Pose(*rng.uniform(-3, 3, 2), rng.uniform(-180, 180))
        away = math.hypot(pose.x, pose.y)
        along, turn = aim(pose, 0, 0, 0.5)
        h = math.radians(pose.heading + turn)
        passes = abs(pose.x * math.sin(h) - pose.y * math.cos(h))  # driving straight from there
        assert passes <= 0.5 + 1e-9 and abs(turn) <= 90
        if turn:  # a real miss: it aims well inside the tolerance, not at the point itself
            assert away > 0.5 and passes == pytest.approx(0.25)
        # and which way to drive then: along the heading it has now
        assert along == pytest.approx(
            -pose.x * math.cos(math.radians(pose.heading))
            - pose.y * math.sin(math.radians(pose.heading))
        )
    assert aim(Pose(0.3, 0.3, 0), 0, 0, 0.5)[1] == 0  # inside: nothing to turn for


def test_aim_lines_up_the_point_the_robot_turns_about():
    """It may be inches behind the pose, or ahead of it, and then turning to a near target swings
    the pose away from it."""
    rng = np.random.default_rng(5)
    for _ in range(300):
        pose, ahead = Pose(*rng.uniform(-3, 3, 2), rng.uniform(-180, 180)), rng.uniform(-5, 5)
        _, turn = aim(pose, 0, 0, 0.5, ahead)
        h = math.radians(pose.heading)
        x, y = pose.x - ahead * math.cos(h), pose.y - ahead * math.sin(h)  # it stays there
        h += math.radians(turn)
        passes = abs(x * math.sin(h) - y * math.cos(h))
        assert passes <= 0.5 + 1e-9 and abs(turn) <= 90
        assert not turn or passes == pytest.approx(0.25)


@pytest.mark.parametrize("ahead", [2.0, -3.0])
def test_a_motion_measures_the_point_the_robot_turns_about(ahead):
    turning, driving = Arrival(), Arrival()
    for i in range(50):
        h = 0.03 * i  # 3 rad/s
        c, s = math.cos(h), math.sin(h)
        turning.check(Pose(5 + ahead * c, ahead * s, math.degrees(h)), 0.01, 9, ready=False)
        driving.check(Pose(8 * s, -8 * c, math.degrees(h)), 0.01, 9, ready=False)  # round a bend
    assert turning.ahead == pytest.approx(ahead, abs=0.01)
    assert driving.ahead == 0


def test_a_motion_gives_up_once_the_robot_comes_no_nearer():
    """One that went round its target used up its whole timeout. One that's carried off has the time
    to come back."""
    circling, shoved = Arrival(), Arrival()
    for i in range(400):
        circling.check(Pose(0, 0, 3.0 * i), 0.01, 6 + 0.2 * math.sin(0.1 * i))
        if circling.done():
            break
    assert circling.result == "TIMEOUT" and 0.75 <= i * 0.01 < 3.5

    way = [*np.arange(4, 0.4, -0.2), *np.arange(0.4, 12, 0.13), *[12.0] * 50]  # in, off, turning
    way += [*np.arange(12, 0.2, -0.2), *[0.2] * 12]
    ended = next(i for i, away in enumerate(way, 1) if shoved.check(Pose(away, 0, 0), 0.01, away))
    assert shoved.result == "SETTLED" and ended > len(way) - 12


def test_the_time_to_settle_waits_for_a_robot_on_its_way_in_not_for_one_that_stands():
    coming, stuck = Arrival(), Arrival()
    for i in range(150):
        away = 16 - 0.1 * i  # 10 in/s: 16 in out when its plan is over
        assert not coming.check(Pose(away, 0, 0), 0.01, away)
        stuck.check(Pose(16, 0, 0), 0.01, 16)
        assert stuck.done() == (i * 0.01 >= 0.75 - 1e-9)
    assert stuck.result == "TIMEOUT"
    for _ in range(12):
        coming.check(Pose(0.3, 0, 0), 0.01, 0.3)
    assert coming.result == "SETTLED"


def test_a_motion_at_rest_on_its_target_isnt_given_up_before_it_has_settled():
    """It came to rest 0.6 in off, which takes 0.2 s to count, with 0.1 s of its time left."""
    arriving = Arrival()
    for i in range(65):
        arriving.check(
            Pose(0, 0, 4.0 * i), 0.01, 0.6, heading_ok=i > 62
        )  # turning the way it has to
    ended = next(i for i in range(60) if arriving.check(Pose(0, 0, 256), 0.01, 0.6))
    assert arriving.result == "SETTLED" and 20 <= ended < 30


@pytest.mark.parametrize("ahead", [0.0, 3.0, -4.0])
def test_a_motion_ends_at_a_point_facing_a_heading(ahead):
    """From anywhere near it, on a robot that goes just as it's told and turns about a point
    ``ahead`` inches behind its pose: at the point, facing the way it has to, soon."""
    rng = np.random.default_rng(11)
    geometry = GEOMETRY
    for _ in range(60):
        x, y, h = *rng.uniform(-5, 5, 2), rng.uniform(-math.pi, math.pi)
        heading, motion = rng.uniform(-180, 180), Arrival()
        x, y = x - ahead * math.cos(h), y - ahead * math.sin(h)  # the point it turns about
        for _ in range(400):
            pose = Pose(x + ahead * math.cos(h), y + ahead * math.sin(h), math.degrees(h))
            along, turn = motion.approach(pose, 0, 0, heading)
            off = wrap_degrees(heading - pose.heading)
            if motion.check(pose, 0.01, math.hypot(pose.x, pose.y), heading_ok=abs(off) < 3):
                break
            command = go(along, turn, geometry, 0.5, motion.spin)
            v = (command.left + command.right) / 2
            h += (command.right - command.left) / geometry.track_width_in * 0.01
            x, y = x + v * math.cos(h) * 0.01, y + v * math.sin(h) * 0.01
        assert motion.result == "SETTLED"
        assert math.hypot(pose.x, pose.y) < 0.8 and abs(off) < 3


def test_what_a_motion_leaves_is_within_what_it_settles_for():
    """The tolerances a team sets, not the usual ones: left 0.3 in off with 0.2 in to meet, a
    motion waited its time out."""
    for tolerance, large in ((0.5, 1.5), (0.2, 0.2), (2.5, 1.5)):
        beside = Pose(0, 1.01 * max(tolerance, large), 0)
        assert abs(Arrival().approach(beside, 0, 0, 0, tolerance, large)[1]) > 80
    for degrees in (3.0, 1.0, 0.5):
        off = Pose(0, 0, 1.01 * degrees)
        assert Arrival().approach(off, 0, 0, 0, heading_tolerance=degrees)[1] < 0


def test_a_motion_whose_tries_are_used_up_goes_for_the_point_alone():
    """With another robot leaning on it, it can't be there and face the way it should as well."""
    beside, near = Pose(0, 3, 0), Pose(0, 1, 40)
    assert Arrival().approach(near, 0, 0, 0)[1] != -40  # (it turns aside for that, at first)
    spent, there = Arrival(), Arrival()
    spent._tries = there._tries = TRIES
    assert there.approach(near, 0, 0, 0)[1] == -40  # near enough: it faces the way it should
    assert spent.approach(beside, 0, 0, 0) == aim(beside, 0, 0, 0.5)
    assert spent.approach(near, 0, 0, 0) == aim(near, 0, 0, 0.5)  # and doesn't go back and forth


# --- motions on the simulated robot -------------------------------------------------------------


def run_motion(make, noise="ideal", start=ORIGIN, timeout_s=10.0):
    sim, ms = run_chassis(make, noise=noise, start=start, timeout_s=timeout_s)
    return Pose.from_si(sim.robot.pose), ms


def run_chassis(make, noise="ideal", start=ORIGIN, timeout_s=10.0, config=CONFIG):
    result = {}

    def autonomous(bot):
        t0 = bot.millis()
        yield from make(bot.chassis)
        result["ms"] = bot.millis() - t0

    sim = Simulation(
        config,
        program=types.SimpleNamespace(autonomous=autonomous),
        seed=0,
        noise=noise,
        start=start,
        echo=None,
    )
    sim.start("autonomous")
    assert sim.run_until_finished(timeout_s + 3)
    return sim, result["ms"]


@pytest.mark.parametrize("target", [90, -170, 30])
def test_turn_to_heading(target):
    pose, ms = run_motion(lambda c: c.turn_to_heading(target))
    assert abs(wrap_degrees(pose.heading - target)) < 1.5
    assert ms < 1000
    assert math.hypot(pose.x, pose.y) < 0.5  # turns in place


@pytest.mark.parametrize("target", [(30, 0), (0, 30), (-20, -20)])
def test_move_to_point(target):
    pose, ms = run_motion(lambda c: c.move_to_point(*target))
    assert math.hypot(pose.x - target[0], pose.y - target[1]) < 1.5
    assert ms < 2500


def test_move_to_point_backwards():
    pose, _ = run_motion(lambda c: c.move_to_point(-30, 0, forwards=False))
    assert pose.x == pytest.approx(-30, abs=1.0) and abs(wrap_degrees(pose.heading)) < 2


@pytest.mark.parametrize("target", [(30, 30, 90), (0, 40, 180), (36, -12, -45)])
def test_move_to_pose(target):
    pose, ms = run_motion(lambda c: c.move_to_pose(*target))
    assert math.hypot(pose.x - target[0], pose.y - target[1]) < 2.0
    assert abs(wrap_degrees(pose.heading - target[2])) < 3.0
    assert ms < 4000


@pytest.mark.parametrize("profile", ["trapezoid", "scurve"])
def test_profiled_drive(profile):
    pose, ms = run_motion(lambda c: c.drive(24, profile=profile))
    assert pose.x == pytest.approx(24, abs=0.4) and abs(pose.y) < 0.2
    assert ms < 2000


@pytest.mark.parametrize("method", ["pure_pursuit", "ramsete"])
def test_follow_path(method):
    waypoints = [(0, 0), (30, 0), (40, 30), (10, 40)]
    pose, ms = run_motion(lambda c: c.follow(waypoints, method=method))
    assert math.hypot(pose.x - 10, pose.y - 40) < 2.0
    assert ms < 6000


def test_motions_work_with_realistic_sensor_noise():
    pose, _ = run_motion(lambda c: c.move_to_pose(30, 30, 90), noise="default")
    assert math.hypot(pose.x - 30, pose.y - 30) < 3.0


def test_motion_timeout_stops_the_robot():
    pose, ms = run_motion(lambda c: c.move_to_point(200, 0, timeout_ms=500))
    assert ms == pytest.approx(500, abs=20)
    assert pose.x < 60


def moved_aside(motion, chassis, target, inches=1.5, away=5.0):
    """Run ``motion``; ``away`` in from ``target`` the chassis learns that it's really ``inches``
    further to the left, as when a landmark corrects its odometry."""
    told = False
    for _ in motion:
        p = chassis.pose
        if not told and math.hypot(p.x - target[0], p.y - target[1]) < away:
            told, h = True, math.radians(p.heading)
            chassis.set_pose(p.x - inches * math.sin(h), p.y + inches * math.cos(h), p.heading)
        yield
    assert told


ORDINARY = [
    ("move_to_point", (24, 6)),
    ("move_to_point", (0, 24)),
    ("move_to_point", (12, -40)),
    ("move_to_point", (-24, 12)),
    ("backwards", (24, 12)),
    ("pure_pursuit", [(0, 0), (60, 10)]),
    ("pure_pursuit", [(0, 0), (24, 0), (36, -24)]),
    ("pure_pursuit", [(0, 0), (24, 0), (48, 24), (48, 48)]),
    ("ramsete", [(0, 0), (0, 24)]),
    ("ramsete", [(0, 0), (4, 14)]),
    ("ramsete", [(0, 0), (12, -40)]),
    ("ramsete", [(0, 0), (-20, -20)]),
]


def ordinary(chassis, how, where):
    if how == "move_to_point":
        return chassis.move_to_point(*where)
    if how == "backwards":
        return chassis.move_to_point(*where, forwards=False)
    return chassis.follow(where, method=how)


@pytest.mark.parametrize(("how", "where"), ORDINARY, ids=str)
def test_ordinary_motions_settle(how, where):
    """Each of these turned on the spot by its target until its time to settle ran out."""
    sim, _ = run_chassis(lambda c: ordinary(c, how, where), noise="default")
    motion = sim.motions.motions[-1]
    assert motion.result == "SETTLED" and not motion.moving
    assert motion.believed_in < 0.6 and motion.error_in < 1.5


def off_centre(how):
    """The example robot with its weight 1.5 in back or ahead, or with grippy wheels at the back:
    it doesn't turn about its middle, which is what its odometry follows."""
    robot = CONFIG.model_dump(mode="json")
    if how == "grip at the back":
        for wheel in robot["drivetrain"]["wheels"]:
            if wheel["pos_in"][0] < -1:
                wheel["type"] = "traction"
    else:
        robot["body"]["cg_in"][0] = {"weight at the back": -1.5, "weight ahead": 1.5}[how]
    return RobotConfig.model_validate(robot)


@pytest.mark.parametrize("robot", ["weight at the back", "weight ahead", "grip at the back"])
@pytest.mark.parametrize(
    ("how", "where"),
    [
        ("backwards", (-24, 14)),
        ("ramsete", [(0, 0), (12, 4), (20, 20)]),
        ("ramsete", [(0, 0), (12, -24)]),
        ("pure_pursuit", [(0, 0), (12, 4), (20, 20)]),
    ],
    ids=str,
)
def test_motions_settle_on_a_robot_that_turns_about_a_point_off_its_middle(robot, how, where):
    """They went round their target until their 10 s were up."""
    sim, ms = run_chassis(
        lambda c: ordinary(c, how, where), noise="default", config=off_centre(robot)
    )
    motion = sim.motions.motions[-1]
    assert motion.result == "SETTLED" and motion.believed_in < 0.6 and ms < 4500


@pytest.mark.parametrize("method", ["pure_pursuit", "ramsete"])
@pytest.mark.parametrize("robot", ["as it is", "weight at the back", "weight ahead"])
def test_follow_ends_facing_the_way_its_path_does(method, robot):
    """It turned to put the last inch right and stopped there, 20 degrees off on average."""
    config = CONFIG if robot == "as it is" else off_centre(robot)
    for path in ([(0, 0), (24, 0), (36, -24)], [(0, 0), (12, 14)], [(0, 0), (-20, -20)]):
        sim, _ = run_chassis(
            lambda c, path=path: c.follow(path, method=method), noise="default", config=config
        )
        motion = sim.motions.motions[-1]
        assert motion.result == "SETTLED" and motion.believed_deg < 3, path
        assert motion.believed_in < 0.8


@pytest.mark.parametrize("robot", ["as it is", "weight at the back"])
@pytest.mark.parametrize("inches", [2.5, -2.5])
def test_move_to_pose_puts_a_sideways_miss_right(robot, inches):
    """Squared up beside its target, it had nothing left to do, and waited its 5 s out."""
    config = CONFIG if robot == "as it is" else off_centre(robot)
    sim, ms = run_chassis(
        lambda c: moved_aside(c.move_to_pose(36, 12, 0), c, (36, 12), inches, away=4),
        noise="default",
        config=config,
    )
    motion = sim.motions.motions[-1]
    assert motion.result == "SETTLED" and not motion.moving and ms < 4500
    assert motion.believed_in < 0.8 and motion.believed_deg < 3


@pytest.mark.parametrize("options", [{"heading_tolerance_deg": 0.5}, {"max_volts": 4}], ids=str)
def test_move_to_pose_settles_within_the_heading_and_the_volts_it_is_given(options):
    """It stopped 1.5 degrees off, as by default, or hadn't the volts to turn back in time."""
    robot = load_robot(ROOT / "examples" / "robots" / "override_tank_55w.yaml")

    def make(chassis):
        motion = chassis.move_to_pose(24, 0, 0, **options)
        return moved_aside(motion, chassis, (24, 0), inches=2.2, away=6)

    motion = run_chassis(make, noise="default", config=robot)[0].motions.motions[-1]
    assert motion.result == "SETTLED" and motion.believed_in < 1.5


def test_move_to_pose_doesnt_run_past_a_target_it_slides_up_to():
    """Its slide looked like a turning point 8 in off its middle, and it drove 15 in past."""
    loaded = load_scenario(ROOT / "examples" / "scenarios" / "lemlib_vs_python.yaml")
    boomerang = loaded.controllers[0]
    for seed in (27, 48, 70):
        row = run_trial(loaded, seed, "tracking wheels + IMU", boomerang).row()
        assert row["overshoot_in"] < 8, seed


def test_pure_pursuit_turns_round_for_a_point_behind_it():
    """Straight behind, it's neither to the left nor to the right: the robot drove off the other
    way."""
    sim, ms = run_chassis(lambda c: c.follow([(0, 0), (-30, 0)]), noise="default")
    motion = sim.motions.motions[-1]
    assert motion.result == "SETTLED" and motion.error_in < 1.5 and ms < 8000


@pytest.mark.parametrize("how", ["move_to_point", "drive", "pure_pursuit", "ramsete"])
def test_a_real_sideways_miss_is_put_right_and_settles(how):
    """1.5 in to the side of a point 36 in ahead: that isn't there yet, and it isn't given up."""

    def make(chassis):
        if how == "drive":
            motion = chassis.drive(36)
        else:
            motion = ordinary(
                chassis, how, (36, 0) if how == "move_to_point" else [(0, 0), (36, 0)]
            )
        return moved_aside(motion, chassis, (36, 0))

    sim, ms = run_chassis(make)
    motion = sim.motions.motions[-1]
    assert motion.result == "SETTLED" and not motion.moving and motion.believed_in < 0.8
    assert ms < 3500
    if how != "move_to_point":  # it turned aside for that, and has turned back
        assert motion.believed_deg < 3


@pytest.mark.parametrize("how", ["drive", "ramsete"])
def test_a_robot_held_off_its_target_gives_up_soon(how):
    """The wall is 5.5 in short of the target: it stands there, and doesn't push for 10 s."""

    def make(chassis):
        if how == "drive":
            return chassis.drive(40)
        return chassis.follow([(30, 0), (70, 0)], method=how)

    sim, ms = run_chassis(make, start=Pose(30, 0, 0))
    motion = sim.motions.motions[-1]
    assert motion.result == "TIMEOUT" and 5 < motion.error_in < 6 and ms < 3000
