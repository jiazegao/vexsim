"""Phase 14.3: where each calibration test runs on a field with its elements in place
(calibration/plan.py), and what the simulator gained for the session: lifted robots, robots
put down by hand, a hand over a distance sensor."""

import json
import math
import re

import numpy as np
import pytest
import yaml

from tests.conftest import EXAMPLE_ROBOT, ROOT, as_drawn, practice_field
from vexsim.calibration import plan as planning
from vexsim.calibration.plan import (
    MARGIN_IN,
    PUSH_MARGIN_IN,
    VARIANTS,
    FieldMap,
    make_plan,
    ray_lengths,
    shape_samples,
    variant_robot,
    write_plan,
)
from vexsim.calibration.routine import REFERENCE_SPEED_M_S, drive_tests, standard_routine
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.config.field import FieldConfig, ObstacleConfig, _distance_to
from vexsim.physics.arena import Arena
from vexsim.physics.kinematics import DriveKinematics
from vexsim.physics.params import resolve_params
from vexsim.physics.robot import Robot
from vexsim.runtime.simulation import Simulation
from vexsim.units import in_to_m

# Team 1239E's six-bar as its CAD has it: an outline with a V at the back, 5.5 W motors in its
# drive, a tracking wheel, six distance sensors. Planned on an empty field, as the app's
# sessions are: on the game's field as it starts, its pins and cups leave no room.
ROBOT_CAD = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
XDRIVE = ROOT / "examples" / "robots" / "xdrive_4m.yaml"
CONFIG = as_drawn(load_robot(ROBOT_CAD))
FIELD = load_field(ROOT / "examples" / "fields" / "v5rc_empty.yaml")
# The game's field, for the field's own tests (each object a few bands between two heights)
GAME = load_field(ROOT / "examples" / "fields" / "v5rc_override.yaml")


@pytest.fixture(scope="module")
def plan():
    return make_plan(CONFIG, FIELD, workers=4)


@pytest.fixture(scope="module")
def practice_plan(tmp_path_factory):
    """The plan on a field with elements in the way: the practice field (conftest's), a
    barrier at its center and two goals (its balls the plan leaves out). Every test fits on
    it square and at full speed, as on the empty field, which has only its walls to keep
    clear of."""
    field = load_field(practice_field(tmp_path_factory.mktemp("fields")))
    return make_plan(CONFIG, field, workers=4)


def moved(points, pose):
    return planning._moved(np.asarray(points, dtype=float), pose)


def covered(config, poses, spot):
    """The robot's edge at every pose of a path (start frame), with the path started at
    spot: what the plan has to keep clear."""
    _, edge = shape_samples(config)
    poses = planning._dense(np.asarray(poses, dtype=float), config.body.outline.reach())
    x, y, heading = spot
    h = math.radians(heading)
    c, s = math.cos(h), math.sin(h)
    field = [(x + c * px - s * py, y + s * px + c * py, heading + ph) for px, py, ph in poses]
    return np.concatenate([moved(edge, p) for p in field])


# --- the simulator ---------------------------------------------------------------------------


def test_a_robot_on_its_side_spins_its_wheels_where_it_is():
    def drive(lifted):
        robot = Robot(CONFIG, params=resolve_params(CONFIG.overrides), pose=(0.0, 0.0, 0.0))
        robot.lifted = lifted
        for gear in CONFIG.drivetrain.gearing.values():
            for port in gear.motors:
                robot.motors[abs(port)].set_voltage(12.0 if port > 0 else -12.0)
        for _ in range(1000):
            robot.advance(0.001)
        rpm = robot.group_speed("left") * 60 / math.tau
        return robot.pose, rpm

    (x, y, heading), free = drive(lifted=True)
    assert (x, y, heading) == (0.0, 0.0, 0.0)  # nothing moves it
    (x, _, _), loaded = drive(lifted=False)
    assert x > 1.0  # on the floor it drives off
    assert free > loaded > 0.8 * free  # and its wheels turn a little slower


def test_a_robot_put_down_by_hand_stands_still_where_it_was_put():
    robot = Robot(CONFIG, params=resolve_params(CONFIG.overrides), pose=(0.0, 0.0, 0.0))
    robot.qdot[:3] = (1.0, 0.0, 2.0)
    robot.place((1.0, -0.5, math.radians(350)))
    x, y, heading = robot.pose
    assert (x, y) == pytest.approx((1.0, -0.5))
    assert heading == pytest.approx(math.radians(-10))  # turned the short way, as carried
    assert robot.body_velocity == (0.0, 0.0, 0.0)


def test_a_hand_over_a_distance_sensor_reads_close():
    config = load_robot(EXAMPLE_ROBOT)
    sim = Simulation(config, record=False, echo=None)
    sensor = sim.sensors.devices[13]
    far = sensor.true_distance_mm()
    sensor.blocked_mm = 30.0
    assert sensor.true_distance_mm() == 30.0
    sensor.blocked_mm = None
    assert sensor.true_distance_mm() == far > 500


# --- the field ---------------------------------------------------------------------------------


def element(name: str, at: tuple[float, float], **fields) -> ObstacleConfig:
    return ObstacleConfig(type="obstacle", name=name, pos_in=at, **fields)


def disc(name: str, at: tuple[float, float], **fields) -> ObstacleConfig:
    """A circle 3 in across: a pin or a cup."""
    return element(name, at, shape="circle", diameter_in=3, **fields)


def same_rays(field: FieldConfig, origins, angles, heights) -> None:
    """The planner's rays go as far as the arena's: each ray from ``origins`` at ``angles``,
    at each of ``heights`` in above the floor (None: a ray of no height meets everything)."""
    arena = Arena.of(field)
    for height in heights:
        level = None if height is None else np.full(len(origins), height)
        ours = ray_lengths(field, origins, angles, level)
        meters = None if height is None else in_to_m(height)
        theirs = [
            arena.ray(in_to_m(1) * o, a, pieces=False, height=meters) / in_to_m(1)
            for o, a in zip(origins, angles, strict=True)
        ]
        assert ours == pytest.approx(theirs, abs=1e-6), height


def test_rays_go_as_far_as_the_arenas():
    # The game's field as it starts, as the arena has it: its pins scored later aren't there
    # (present: false), and its wall stacks' cups are seen only within 18 in (seen_within_in).
    # Rays from all over it, at no height and at the distance sensors' heights (2.08 to 5.53
    # in): over some bands, under others, into the rest.
    rng = np.random.default_rng(3)
    origins = rng.uniform(-68, 68, (2400, 2))
    origins = origins[FieldMap(GAME).distances(origins) > 0.5]
    angles = rng.uniform(-math.pi, math.pi, len(origins))
    sensors = sorted({s.height_in for s in CONFIG.sensors if s.type == "distance"})
    assert len(sensors) == 4
    same_rays(GAME, origins, angles, (None, *sensors))
    # The front sensor, 3.33 in up: past a pin not scored yet on red goal 2, 5 in off, to the
    # wall; and past a wall stack's cup 38 in off, which it doesn't see from there, to the wall
    front = next(s.height_in for s in CONFIG.sensors if s.port == 2)
    for (x, y, heading), inches in (((-28.12, -50.38, 49.5), 151.39), ((26.71, 30.0, 90.0), 40.2)):
        found = ray_lengths(GAME, np.array([[x, y]]), np.radians([heading]), np.array([front]))
        assert found[0] == pytest.approx(inches, abs=0.01)


def test_rays_meet_each_element_as_the_arena_has_it():
    """One element of each kind a ray can miss: not there at the start (present: false),
    seen only within 18 in (seen_within_in), starting 3 in up (bottom_in), 2 in tall
    (height_in)."""
    pin = disc("pin", (-20, 10), present=False, changes=True)
    cup = disc("cup", (20, 10), solid=False, seen_within_in=18)
    tube = element("tube", (0, -30), shape="rect", size_in=(10, 4), bottom_in=3)
    corners = ((-4, -4), (4, -4), (0, 5))
    base = element("base", (30, -30), shape="polygon", points_in=corners, height_in=2)
    field = FieldConfig(elements=(pin, cup, tube, base))
    rng = np.random.default_rng(5)
    origins = rng.uniform(-60, 60, (1500, 2))
    origins = origins[FieldMap(field).distances(origins) > 0.5]
    angles = rng.uniform(-math.pi, math.pi, len(origins))
    same_rays(field, origins, angles, (None, 1.0, 2.5, 4.0))
    up = np.radians([90.0])

    def ray(x, y, height):
        return ray_lengths(field, np.array([[x, y]]), up, np.array([height]))[0]

    assert ray(-20, -10, 1.0) == pytest.approx(82)  # through the pin's place, to the wall
    assert ray(20, -10, 1.0) == pytest.approx(82)  # 18.5 in to the cup: it isn't seen
    assert ray(20, -6, 1.0) == pytest.approx(14.5)  # 14.5 in: it is
    assert ray(0, -40, 2.5) == pytest.approx(112)  # under the tube
    assert ray(0, -40, 4.0) == pytest.approx(8)
    assert ray(30, -40, 2.5) == pytest.approx(112)  # over the base
    assert ray(30, -40, 1.0) == pytest.approx(6)


def test_a_tape_to_a_wall_meets_what_stands_in_its_way_from_any_distance():
    """The robot's sides are measured from the nearer wall, unless the tape to it would cross
    an element: one there at any distance (a sensor sees the cup only within 18 in, but the
    tape meets it 20 in off), not one that isn't there yet."""

    def measured(*elements):
        fmap = FieldMap(FieldConfig(elements=elements))
        _, lines, _, _ = planning.placement(CONFIG, fmap, (30.0, 0.0, 0.0))
        return lines[1]  # along x: its front from the +x wall, or its back from the -x

    assert measured().startswith("Its front 34 in from the +x wall")
    cup = disc("cup", (60, 0), solid=False, seen_within_in=18)
    assert measured(cup).startswith("Its back 94.5 in from the -x wall")
    pin = disc("pin", (60, 0), present=False, changes=True)
    assert measured(pin).startswith("Its front 34 in from the +x wall")


def test_the_field_map_knows_how_far_everything_is():
    fmap = FieldMap(GAME)
    rng = np.random.default_rng(4)
    points = rng.uniform(-75, 75, (500, 2))
    half = GAME.size_in[0] / 2
    for p, d in zip(points, fmap.distances(points), strict=True):
        walls = half - max(abs(p[0]), abs(p[1]))
        assert d == pytest.approx(min(walls, *(_distance_to(o, tuple(p)) for o in GAME.obstacles)))
    assert set(fmap.near(np.array([[0.0, 4.0]]), 2.0)) == {"center goal"}  # (its bands)
    assert "the +x wall (right on the map)" in fmap.near(np.array([[69.5, 0.0]]), 1.0)


# --- the tests and their spread ------------------------------------------------------------------


def test_the_driving_tests_are_the_routines_maneuvers_each_from_rest():
    tests = drive_tests(CONFIG)
    assert list(tests) == ["straight", "spin", "arc"]
    assert list(drive_tests(load_robot(XDRIVE))) == ["straight", "strafe", "spin", "arc"]
    routine = {s.name: s for s in standard_routine(CONFIG)}
    for steps in tests.values():
        assert steps[0].name == "settle" and steps[0].still
        assert steps[-1].brake == "brake" and steps[-1].still
        for step in steps:
            if not step.still:
                assert step == routine[step.name]  # the routine's own speeds and times
    slow = drive_tests(CONFIG, 0.55)["straight"]
    f = REFERENCE_SPEED_M_S / DriveKinematics.from_config(CONFIG).top_speeds()[0]
    assert slow[1].forward == pytest.approx(0.55 * f)
    assert slow[1].seconds == pytest.approx(0.55 * 0.5, abs=0.01)
    assert [s.seconds for s in slow if s.still] == [0.5, 0.8, 0.5]


def test_the_variants_spread_the_parameters_each_test_measures():
    names = [v.name for v in VARIANTS]
    assert names[0] == "as configured"
    config, overrides = variant_robot(CONFIG, VARIANTS[0])
    assert config is CONFIG and overrides == {}
    further = VARIANTS[names.index("rolls further")]
    config, overrides = variant_robot(CONFIG, further)
    assert overrides == pytest.approx(
        {
            "wheel.omni.longitudinal_mu": 0.9 * 1.2,
            "wheel.omni.lateral_mu": 0.2 * 0.7,
            "wheel.omni.rolling_resistance": 0.1 * 0.6,
            "motor.natural_free_rpm": 121.0 * 1.1,
        }
    )
    assert config.body.mass_kg == pytest.approx(6.2 * 0.85)


# --- the six-bar's plan --------------------------------------------------------------------------


def test_every_test_fits_on_a_field_clear_of_every_element(practice_plan):
    plan = practice_plan
    fmap = plan.fmap
    # (two sweeps: a third would show the sensors hardly any distance they haven't seen)
    keys = ["push", "straight", "spin", "arc", "slow_spin", "sweep_1", "sweep_2"]
    assert [t.key for t in plan.tests] == keys
    assert plan.missing == []
    for test in (*plan.drive, plan.stops):
        assert test.scale == 1.0 and test.spot.pose[2] % 90 == 0  # full speed, square
        # what every variant's path covers, from the spot, by the shape's edge
        edge = np.concatenate([covered(CONFIG, p.poses, test.spot.pose) for p in test.paths])
        room = fmap.distances(edge).min()
        assert room >= MARGIN_IN
        assert room == pytest.approx(test.spot.clearance_in, abs=0.4)
        far = max(p.motor_deg for p in test.paths)
        assert far < test.max_motor_deg < 1.3 * far
        assert max(p.turn_deg for p in test.paths) < test.max_turn_deg
    assert plan.push.length_in == 96
    assert fmap.distances(moved(plan.push.points, plan.push.spot.pose)).min() >= PUSH_MARGIN_IN
    for test in (plan.slow_spin, *plan.sweeps):  # (the spins in place, by the IMU)
        assert fmap.distances(moved(test.points, test.spot.pose)).min() >= MARGIN_IN


def test_the_session_numbers_its_tests_as_the_maps_do(plan):
    keys = [key for key, _, _ in plan.session()]
    assert keys == [
        "device_check",
        "free_spin",
        "imu_still",
        "imu_turns",
        "push",
        "straight",
        "spin",
        "arc",
        "slow_spin",  # (its tracking wheel's)
        "sweep_1",
        "sweep_2",
    ]
    assert [plan.number(t) for t in plan.tests] == [5, 6, 7, 8, 9, 10, 11]
    # then the menu's others: the stop comparison's lane is on its number too
    after = [key for key, _, _ in plan.menu()][len(keys) :]
    assert after == ["drive", "cpu", "latency", "stops", "tape", "heat"]
    assert plan.number(plan.stops) == 15


def test_a_tape_measure_is_enough_to_put_the_robot_on_its_spot(plan):
    x0, y0, x1, y1 = CONFIG.body.outline.bounds
    for test in plan.tests:
        spot = test.spot
        assert len(spot.short) == 3 and all(len(line) <= 46 for line in spot.short)
        for a, b, label in spot.measures:
            inches = float(label.removesuffix(" in"))
            assert math.dist(a, b) == pytest.approx(inches, abs=0.051)
            if test.key == "push" and (a, b, label) == spot.measures[-1]:
                assert label == f"{test.length_in:g} in"  # the end line, from the start line:
                continue  # the wheels' size goes by it, and mustn't by the field's
            assert any(abs(abs(v) - FIELD.size_in[0] / 2) < 1e-9 for v in a)  # from a wall
            if test.key != "push":  # to the robot's side (the push lane's are its tape lines)
                bx, by = moved([b], (0, 0, 0))[0] - spot.pose[:2]
                h = math.radians(-spot.pose[2])
                rx, ry = bx * math.cos(h) - by * math.sin(h), bx * math.sin(h) + by * math.cos(h)
                assert min(abs(rx - x0), abs(rx - x1), abs(ry - y0), abs(ry - y1)) < 1e-6
                assert inches * 2 == pytest.approx(round(inches * 2))  # to the half inch
        numbers = [float(n) for line in spot.short for n in re.findall(r"([\d.]+) in", line)]
        measured = [float(m[2].removesuffix(" in")) for m in spot.measures]
        if test.key == "push":  # its side, then where the start line goes, and how far
            assert numbers == measured[1:] and measured[-1] == test.length_in
        else:
            assert numbers == measured


def test_every_title_is_the_menus(plan):
    """A log has only its test's key: its title is the menu's, its plan there or not."""
    for key, title, _ in plan.menu():
        assert planning.title_of(key) == title
    assert planning.title_of("launch") == "Launch"  # (one the menu hasn't got)


def test_the_plan_is_written_with_a_map_of_each_spot(plan, tmp_path):
    pytest.importorskip("matplotlib")
    paths = write_plan(plan, tmp_path)
    names = sorted(p.name for p in paths)
    assert names == [
        "map_10_sweep_1.png",
        "map_11_sweep_2.png",
        "map_15_stops.png",
        "map_5_push.png",
        "map_6_straight.png",
        "map_7_spin.png",
        "map_8_arc.png",
        "map_9_slow_spin.png",
        "plan.json",
        "plan.txt",
        "plan.yaml",
    ]
    order = json.loads((tmp_path / "plan.json").read_text())  # the app's: the menu's order
    assert [(t["number"], t["key"], t["kind"]) for t in order["session"]][3:7] == [
        (4, "imu_turns", "on_hand"),
        (5, "push", "push"),
        (6, "straight", "drive"),
        (7, "spin", "drive"),
    ]
    assert order["session"][4]["map"] == "map_5_push.png" and order["missing"] == []
    (stops,) = order["optional"]  # what the session does without, and needs a spot
    assert (stops["number"], stops["key"], stops["kind"]) == (15, "stops", "drive")
    assert stops["map"] == "map_15_stops.png" and len(stops["spot"]["place"]) == 3
    text = (tmp_path / "plan.txt").read_text()
    assert "6. Straight (3 runs)" in text and "Its back 35 in from the -x wall" in text
    data = yaml.safe_load((tmp_path / "plan.yaml").read_text())
    straight = data["tests"][1]
    assert straight["key"] == "straight" and straight["spot"]["x_in"] == -29.45
    assert [s["name"] for s in straight["steps"]] == [
        "settle",
        "launch",
        "coast",
        "reverse",
        "brake",
    ]


def test_a_test_with_less_room_is_slowed_down(monkeypatch):
    monkeypatch.setattr(planning, "SCALES", (1.0, 0.85, 0.7))
    small = make_plan(CONFIG, FieldConfig(size_in=(72, 72)), workers=4)  # 3 x 3 tiles
    scales = {t.key: t.scale for t in small.drive}
    assert scales == {"straight": 0.85, "spin": 1.0, "arc": 0.7}
    for test in small.drive:
        assert test.spot.clearance_in >= MARGIN_IN
    assert small.push.spot is None and "the +x wall (right on the map)" in small.push.blocked_by
    assert "5. Straight (3 runs) (at 85% speed: there's less room)" in small.text()


def test_without_room_the_plan_says_whats_in_the_way(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(planning, "SCALES", (1.0,))
    field = tmp_path / "tiny.yaml"
    field.write_text("version: 1\nname: a box\nsize_in: [30, 30]\n")
    out = tmp_path / "plan"
    code = main(["calibration", "plan", str(ROBOT_CAD), str(field), "--out", str(out)])
    text = capsys.readouterr().out
    assert code == 1
    assert "No room for it, even at the slowest." in text
    assert "In the way: the +x wall (right on the map)" in text
    assert (out / "plan.txt").is_file() and not list(out.glob("map_*.png"))
    # the distance sweeps too, which used to be left out without a word, and what that means
    left = text.split("Left out: ")
    sweeps = next(part for part in left if part.startswith("Distance sweeps, a slow turn"))
    assert "No room to turn in place." in sweeps and "the +y wall (top of the map)" in sweeps
    assert "Without one the session can't calibrate the distance sensors." in sweeps
    missing = json.loads((out / "plan.json").read_text())["missing"]
    assert [m["key"] for m in missing] == [
        "push",
        "straight",
        "spin",
        "arc",
        "slow_spin",
        "sweep_1",
    ]
    assert missing[0]["without"].startswith("Without it the session can't be fitted")
    assert missing[-1]["why"] == "No room to turn in place." and missing[-1]["blocked_by"]


def test_a_sweep_fits_where_the_only_room_is_between_the_spots_first_looked_at():
    """Candidates 6 in apart miss a room smaller than that: here one of 5 in or so."""
    config = load_robot(ROBOT_CAD)
    points = planning.disc(config.body.outline.reach() + planning.SPIN_DRIFT_IN)
    size = 2 * (np.hypot(*points.T).max() + planning.SPIN_MARGIN_IN + planning.SLACK_IN) + 5
    for width in (size, size + 1, size + 2):
        fmap = planning.FieldMap(FieldConfig(version=1, name="tight", size_in=(width, width)))
        sweeps = planning._plan_sweeps(config, fmap, MARGIN_IN)
        assert [s.key for s in sweeps] == ["sweep_1"], width
        assert sweeps[0].spot is not None and sweeps[0].spot.clearance_in > 2


def test_a_sweep_that_would_see_nothing_says_so(monkeypatch):
    """Room for one, and nothing in the distance sensors' range from any spot."""
    monkeypatch.setattr(planning, "RANGE_MM", (20.0, 60.0))
    fmap = planning.FieldMap(FieldConfig(version=1, name="wide", size_in=(144, 144)))
    sweeps = planning._plan_sweeps(load_robot(ROBOT_CAD), fmap, MARGIN_IN)
    assert [s.spot for s in sweeps] == [None]
    assert sweeps[0].why == planning.NOTHING_SEEN and not sweeps[0].blocked_by
