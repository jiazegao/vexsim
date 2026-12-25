"""Phase 10: game elements on the field: fixed obstacles and movable pieces."""

import math

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.algorithms.localization.base import Pose
from vexsim.config import load_field, load_robot, validate_field
from vexsim.config.yaml_io import load_yaml_file
from vexsim.geometry import Outline, Polygon
from vexsim.physics.arena import Arena, Shape
from vexsim.physics.robot import Robot
from vexsim.runtime.simulation import Simulation
from vexsim.units import in_to_m, m_to_in

CONFIG = load_robot(EXAMPLE_ROBOT)  # 15 x 15 in
BALL = {"type": "piece", "diameter_in": 7, "mass_kg": 0.25}


def field(*elements):
    return load_field({"elements": list(elements)})


def sim_on(fld, pose, **kw) -> Simulation:
    return Simulation(CONFIG, field=fld, start=pose, echo=None, **kw)


def drive(sim, left=0.5, right=0.5):
    for name, f in (("left", left), ("right", right)):
        group = sim.robot.group(name)
        group.set_velocity(f * group.rated_speed)


def pose_in(sim):
    x, y, h = sim.robot.pose
    return m_to_in(x), m_to_in(y), math.degrees(h)


def piece_in(sim, i=0):
    x, y = sim.arena.pieces.position[i]
    return m_to_in(x), m_to_in(y)


# --- config ----------------------------------------------------------------------------------


def test_the_practice_field_is_clean(practice):
    report = validate_field(practice)  # (conftest's PRACTICE_FIELD)
    assert report.ok and report.issues == []
    cfg = report.config
    assert len(cfg.obstacles) == 3 and len(cfg.pieces) == 6


def test_an_elements_error_is_at_its_key_as_the_file_has_it():
    """pydantic puts a tagged union's tag in an error's path (elements.1.piece.mass_kg); the
    report gives the key as the file has it, as for a sensor, so the editor finds its line."""
    circle = {"type": "obstacle", "shape": "circle", "pos_in": [0, 0], "diameter_in": 4}
    report = validate_field(
        {"elements": [{**circle, "height_in": -1}, {"type": "piece", "pos_in": [30, 30]}]}
    )
    assert {i.location for i in report.issues if i.severity == "error"} == {
        "elements[0].height_in",
        "elements[1].diameter_in",
        "elements[1].mass_kg",
    }


def test_element_errors_and_warnings():
    bad = validate_field({"elements": [{"type": "obstacle", "shape": "rect", "pos_in": [0, 0]}]})
    assert not bad.ok and "needs size_in" in str(bad.issues)
    bad = validate_field({"elements": [{"type": "obstacle", "shape": "circle", "pos_in": [0, 0]}]})
    assert not bad.ok and "needs diameter_in" in str(bad.issues)
    outside = validate_field({"elements": [{**BALL, "pos_in": [80, 0]}]})
    assert not outside.ok and "outside the walls" in str(outside.issues)
    overlapping = validate_field(
        {
            "elements": [
                {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [20, 4]},
                {**BALL, "pos_in": [8, 4]},
                {**BALL, "pos_in": [30, 0]},
                {**BALL, "pos_in": [34, 0]},
            ]
        }
    )
    assert overlapping.ok
    messages = [i.message for i in overlapping.warnings]
    assert messages == [
        "the piece starts overlapping obstacle elements[0]",
        "the piece starts overlapping piece elements[3]",
    ]


# --- geometry --------------------------------------------------------------------------------


def test_shapes_measure_distances_and_rays():
    rect = Shape(False, np.array([0.0, 0.0]), math.pi / 2, (1.0, 0.25))  # long along y
    d, n, _ = rect.signed_distance(np.array([0.5, 0.0]))
    assert d == pytest.approx(0.25) and n == pytest.approx([1.0, 0.0])
    d, n, _ = rect.signed_distance(np.array([0.0, 0.9]))
    assert d == pytest.approx(-0.1) and n == pytest.approx([0.0, 1.0])  # inside, near an end
    assert rect.ray(np.array([-2.0, 0.0]), np.array([1.0, 0.0])) == pytest.approx(1.75)
    assert rect.ray(np.array([-2.0, 2.0]), np.array([1.0, 0.0])) is None
    circle = Shape(True, np.array([1.0, 1.0]), 0.0, (0.5, 0.5))
    assert circle.signed_distance(np.array([1.0, 2.0]))[0] == pytest.approx(0.5)
    assert circle.ray(np.array([1.0, -1.0]), np.array([0.0, 1.0])) == pytest.approx(1.5)


# --- the robot against obstacles ------------------------------------------------------------


def test_robot_stops_at_a_barrier_and_squares_up():
    barrier = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [48, 3]}
    sim = sim_on(field(barrier), Pose(-6, -30, 80))  # approaching at an angle
    drive(sim)
    sim.run_for(3.0)
    x, y, heading = pose_in(sim)
    assert y == pytest.approx(-1.5 - 7.5, abs=0.05)  # flush against the barrier's face
    assert heading == pytest.approx(90.0, abs=0.5)
    assert sim.robot.wall_contacts  # obstacle contacts count with the walls'


def test_robot_stops_at_a_round_goal():
    goal = {"type": "obstacle", "shape": "circle", "pos_in": [0, 0], "diameter_in": 10}
    sim = sim_on(field(goal), Pose(-40, 0, 0))
    drive(sim)
    sim.run_for(3.0)
    assert pose_in(sim)[0] == pytest.approx(-5 - 7.5, abs=0.05)


def test_robot_meeting_a_corner_turns_flat_against_a_face():
    # A diamond's corner, met 2 in off center: the robot pivots onto the nearer face.
    post = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [6, 6]}
    sim = sim_on(field({**post, "heading_deg": 45}), Pose(-30, 2, 0))
    drive(sim)
    sim.run_for(3.0)
    assert pose_in(sim)[2] == pytest.approx(-45.0, abs=0.5)
    footprint = Shape(False, np.array(sim.robot.pose[:2]), sim.robot.heading, (0.1905, 0.1905))
    diamond = sim.arena.obstacles[0]
    deepest = min(
        [footprint.signed_distance(c)[0] for c in diamond.corners()]
        + [diamond.signed_distance(c)[0] for c in footprint.corners()]
    )
    assert deepest > -0.002  # m: never more than a step's travel inside


# --- thin obstacles ----------------------------------------------------------------------------

SHAPED = load_robot(ROOT / "examples" / "robots" / "shaped_6m.yaml")  # round at the back
OVERRIDE = load_field(ROOT / "examples" / "fields" / "override_2026-27.yaml")


def thrown(config, fld, start, speed, push_n=200.0, shove_in=0.0, seconds=0.25):
    """A robot moving at ``speed`` (in/s, x and y) from ``start``, pushed on the way it goes and,
    a tenth of a second in, moved ``shove_in`` that way at once: (what it touched, the corners of
    its edge (in)) after each step."""
    arena = Arena.of(fld)
    pose = in_to_m(start[0]), in_to_m(start[1]), math.radians(start[2])
    robot = Robot(config, pose=pose, walls=arena)
    way = np.array(speed, dtype=float) / math.hypot(*speed)
    c, s = math.cos(robot.heading), math.sin(robot.heading)
    robot.qdot[:2] = np.array([[c, s], [-s, c]]) @ (in_to_m(1.0) * np.array(speed, dtype=float))
    for k in range(round(seconds / 0.001)):
        if k == 100 and shove_in:
            robot.cg_position = robot.cg_position + way * in_to_m(shove_in)
        robot.external_force = way * push_n
        robot.advance(0.001)
        c, s = math.cos(robot.heading), math.sin(robot.heading)
        corners = robot.cg_position + robot.footprint_corners @ np.array([[c, s], [-s, c]])
        yield {contact.hit for contact in robot.wall_contacts}, m_to_in(1.0) * corners


@pytest.mark.parametrize("config", [CONFIG, SHAPED], ids=["footprint", "shape"])
@pytest.mark.parametrize("speed", [56, 81, 130])
def test_a_toggle_keeps_the_robot_off_the_wall(config, speed):
    """A Toggle is 0.10 in thick. A corner past its middle in one step went back out by the
    nearest side, the wall's: the run then said the robot had touched the wall."""
    for k, heading in enumerate((0, 180, 0, 90, 30, -45, 200)):
        start = (55 + 0.017 * k, 1.0 - k / 2, heading)
        met = set()
        for touched, corners in thrown(config, OVERRIDE, start, (speed, 0)):
            assert corners[:, 0].max() < 70.2 - 0.1 + 1e-6
            met |= touched
        assert met == {"right toggle"}


def test_a_robot_set_against_the_wall_under_a_toggle_drives_away():
    """Its back is in the Toggle, nearer the wall's side of it, which there's no way out by: it
    was held there, whatever its motors did."""
    for gap in (0.0, 0.03):
        sim = sim_on(OVERRIDE, Pose(70.2 - 7.5 - gap, 0, 180))
        drive(sim)
        sim.run_for(0.6)
        assert pose_in(sim)[0] < 60 and not sim.robot.wall_hits


@pytest.mark.parametrize("config", [CONFIG, SHAPED], ids=["footprint", "shape"])
@pytest.mark.parametrize("shape", ["rect", "polygon"])
def test_nothing_goes_through_a_thin_barrier(config, shape):
    """From either side, straight and at an angle, faster than it's thick in a step, and shoved
    4 in at once."""
    half = 0.06
    size = (
        {"size_in": [2 * half, 140]}
        if shape == "rect"
        else {"points_in": [[-half, -70], [half, -70], [half, 70], [-half, 70]]}
    )
    barrier = field({"type": "obstacle", "shape": shape, "pos_in": [0, 0], "name": "net", **size})
    for side in (1, -1):
        for speed, heading, shove in ((70, 0, 0), (150, 0, 0), (110, 35, 0), (60, 180, 4)):
            start = (side * -14, 3, heading)
            met = set()
            for touched, corners in thrown(config, barrier, start, (side * speed, 9), 200, shove):
                assert (side * corners[:, 0]).max() < -half + 1e-6
                met |= touched
            assert met == {"net"}


def test_a_robot_between_a_thin_barrier_and_the_wall_stays_there():
    barrier = field({"type": "obstacle", "shape": "rect", "pos_in": [56, 0], "size_in": [0.1, 90]})
    sim = sim_on(barrier, Pose(64, 0, 0))  # 15 in long, in 15.95
    for push in (1.0, -1.0, 1.0, -1.0):
        for _ in range(20):
            sim.robot.external_force = np.array([400.0 * push, 0.0])
            sim.run_for(0.01)
            x, _, heading = pose_in(sim)
            assert 56.05 + 7.5 - 1e-6 < x < 72 - 7.5 + 1e-6 and abs(heading) < 2


def test_a_robot_carried_over_a_thin_barrier_did_not_go_through_it():
    barrier = field({"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [0.1, 90]})
    sim = sim_on(barrier, Pose(-20, 0, 0))
    sim.run_for(0.01)
    sim.robot.place((in_to_m(20), 0, 0))
    sim.run_for(0.01)
    assert pose_in(sim)[0] == pytest.approx(20) and not sim.robot.contact_names


def test_a_piece_pushed_into_a_toggle_stops_there():
    ball = {**BALL, "pos_in": [58, 0]}
    toggle = {"type": "obstacle", "shape": "rect", "pos_in": [71.95, 0], "size_in": [0.1, 26]}
    sim = sim_on(field(ball, toggle), Pose(30, 0, 0))
    drive(sim, 1.0, 1.0)
    for _ in range(250):
        sim.run_for(0.01)
        assert piece_in(sim)[0] < 72 - 0.1 - 3.5 + 1e-6
    assert pose_in(sim)[0] == pytest.approx(72 - 0.1 - 7 - 7.5, abs=0.05)


# --- never in an obstacle ------------------------------------------------------------------------


def deep_in(robot, arena) -> float:
    """How far (in) the robot and the solid obstacles go into each other, by points a quarter of
    an inch apart along the edges of each: the furthest of them from the other's edge."""
    outline = robot.outline
    if outline is None:
        outline = Outline([Polygon.of(robot.footprint_corners.tolist())])
    c, s = math.cos(robot.heading), math.sin(robot.heading)
    rotate = np.array([[c, s], [-s, c]])

    def along(corners):
        for a, b in zip(corners, np.roll(corners, -1, axis=0), strict=True):
            yield from (
                a + (b - a) * np.linspace(0, 1, 2 + int(m_to_in(math.dist(a, b)) / 0.25))[:, None]
            )

    edge = [
        robot.cg_position + p @ rotate for loop in outline.loops() for p in along(np.array(loop))
    ]
    deep = 0.0
    for shape in arena.solid:
        if math.dist(shape.center, robot.cg_position) > shape.radius + robot.footprint_radius:
            continue
        angles = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        corners = (
            shape.center + shape.radius * np.column_stack((np.cos(angles), np.sin(angles)))
            if shape.circle
            else shape.corners()
        )
        deep = max([deep, *(-shape.signed_distance(p)[0] for p in edge)])
        for p in along(corners):
            local = rotate @ (p - robot.cg_position)
            if np.hypot(*local) < robot.footprint_radius:
                deep = max(deep, -outline.signed_distance(local)[0])
    return m_to_in(deep)


def shoved(fld, distance: float):
    """The field, with one shove in its first 20 ms."""
    pushes = {"count": 1, "distance_in": distance, "after_s": 0, "within_s": 0.02}
    return fld.model_copy(update={"pushes": load_field({"pushes": pushes}).pushes})


SHAPES = {
    "half an inch thick": {"shape": "rect", "size_in": [40, 0.5]},
    "2 in thick": {"shape": "rect", "size_in": [40, 2]},
    "a wedge": {"shape": "polygon", "points_in": [[-20, -3], [20, -3], [0, 3]]},
    "narrow and thin": {"shape": "rect", "size_in": [5, 0.1]},
    "a post": {"shape": "circle", "diameter_in": 2.4},
}


@pytest.mark.parametrize("config", [CONFIG, SHAPED], ids=["footprint", "shape"])
@pytest.mark.parametrize("kind", SHAPES)
def test_a_shove_stops_at_what_is_in_its_way(config, kind):
    """It was a jump of its whole distance: past an obstacle too thick to cross in a step, or
    narrower than the robot, its corners were on the far side, or it was, and it stayed."""
    side = 7.0 if config is SHAPED else 7.5  # from its center to its left and right edges
    post = SHAPES[kind]
    thick = post.get("diameter_in") or (post["size_in"][1] if "size_in" in post else 6)
    y = side + 1 + thick / 2  # an inch clear, on each side
    pair = [
        {"type": "obstacle", "name": "it", "pos_in": [0, sign * y], "heading_deg": turned, **post}
        for sign, turned in ((1, 180), (-1, 0))
    ]
    for distance in (4, 8, 12):
        sim = Simulation(config, field=shoved(field(*pair), distance), seed=distance, echo=None)
        sim.run_for(0.03)
        assert deep_in(sim.robot, sim.arena) < 0.05
        assert abs(pose_in(sim)[1]) == pytest.approx(1.0, abs=0.02)
        ((_, left),) = sim.pushes  # how far it really went
        assert left == pytest.approx(pose_in(sim)[1], abs=0.02)
        assert sim.robot.contact_names == {"it"}


def test_a_shove_slides_along_what_it_meets():
    slope = {"type": "obstacle", "shape": "rect", "pos_in": [0, 14], "size_in": [60, 2]}
    sim = sim_on(field({**slope, "heading_deg": 30}), Pose(0, 0, 0))
    drive(sim)
    sim.run_for(0.01)
    speed = sim.robot.qdot.copy()
    sim.robot.shove((0.0, in_to_m(10)))
    assert speed[0] > 0 and np.array_equal(sim.robot.qdot, speed)
    x, y, heading = pose_in(sim)
    assert x > 1 and 1 < y < 9 and heading == pytest.approx(0, abs=1e-3)
    assert deep_in(sim.robot, sim.arena) < 0.05


def test_a_shove_past_nothing_is_one_jump():
    goal = {"type": "obstacle", "shape": "circle", "pos_in": [0, 30], "diameter_in": 10}
    sim = sim_on(field(goal, {**BALL, "pos_in": [-30, 0]}), Pose(0, 0, 20))
    drive(sim)
    sim.run_for(0.5)
    robot = sim.robot
    by = np.array([0.05, -0.09])
    for _ in range(2):  # by itself, and near enough to the goal to look
        there, speed = robot.cg_position + by, robot.qdot.copy()
        went = robot.shove(by)
        assert np.array_equal(robot.cg_position, there) and np.array_equal(robot.qdot, speed)
        assert went == pytest.approx(by, abs=1e-15)
        robot.place((0.0, in_to_m(30 - 5 - 7.6), 0.0))
        by = np.array([in_to_m(8), 0.0])


@pytest.mark.parametrize("fld", [field(), field({**BALL, "pos_in": [-40, 0]})])
def test_a_shove_never_leaves_the_field(fld):
    """Until the step after it, the robot was past the wall: its sensors and the run's log had
    it there."""
    sides = set()
    for seed in range(6):
        sim = sim_on(shoved(fld, 6), Pose(62, 0, 90), seed=seed)
        seen = []
        sim.world.every(1, lambda w, sim=sim, seen=seen: seen.append(pose_in(sim)[0]), priority=99)
        sim.run_for(0.05)
        assert max(seen) < 72 - 7.5 + 1e-6
        ((_, left),) = sim.pushes
        sides.add(round(left, 2))
        assert bool(sim.robot.wall_hits) == (left < 0)  # (its right is the wall's side)
    assert sides == {6.0, -2.5}


def test_pieces_go_ahead_of_a_shove_or_stop_it():
    """The robot jumped onto them, and they came out of it by its nearest side."""
    balls = [{**BALL, "pos_in": [0, y]} for y in (11.2, -11.2)]  # 7 in across
    sim = sim_on(shoved(field(*balls), 12), Pose(0, 0, 0))
    sim.run_for(0.03)
    side = math.copysign(1, sim.pushes[0][1])
    assert sim.pushes[0][1] == 12 * side
    assert pose_in(sim)[1] == pytest.approx(12 * side, abs=0.02)
    ahead, behind = sorted((piece_in(sim, i)[1] * side for i in (0, 1)), reverse=True)
    assert ahead == pytest.approx(12 + 7.5 + 3.5, abs=0.05)
    assert behind == pytest.approx(-11.2)
    # against the walls, with 2 in to go
    room = {"size_in": [144, 2 * (7.5 + 2 + 7)]}
    balls = [{**BALL, "pos_in": [0, y]} for y in (13, -13)]
    sim = sim_on(shoved(field(*balls).model_copy(update=room), 9), Pose(0, 0, 0))
    sim.run_for(0.03)
    assert abs(sim.pushes[0][1]) == pytest.approx(2, abs=0.01)
    assert abs(pose_in(sim)[1]) == pytest.approx(2, abs=0.02)


# Barriers met at an end, corner against corner: x, y and heading of the robot (in, deg), its
# speed (in/s) and the push on it (N); the barrier's middle, size and heading. All but the last
# leave a gap to the wall.
ENDS = [
    ((-12.39, 62.8, 0), (35.8, 5.6), 400, (-1.89, 40.94), (59.73, 0.26), 90),
    ((-9.42, 63.07, 0), (93.7, 3.5), 400, (1.89, 41.8), (57.21, 0.41), 88),
    ((15.82, 61.96, 289.84), (-35.5, 13.4), 400, (4.35, 58.46), (22.99, 0.43), 90),
    ((-12.79, 3.88, 270), (-49.4, -35.2), 60, (-22.87, 9.7), (30.14, 0.95), 90),
]


@pytest.mark.parametrize("start, speed, push, middle, size, heading", ENDS)
def test_a_corner_never_slips_past_a_barriers_end(start, speed, push, middle, size, heading):
    """A corner of the robot that met the barrier's was sent out by the side nearest to it, not
    the one it came in by: over the end, and then right through."""
    config = load_robot(ROOT / "examples" / "robots" / "lemlib_example.yaml")  # 15 x 14 in
    if start[2] == 0:
        config = CONFIG
    barrier = {"type": "obstacle", "shape": "rect", "pos_in": middle, "size_in": size}
    arena = Arena.of(field({**barrier, "heading_deg": heading}))
    turn = math.radians(start[2])
    c, s = math.cos(turn), math.sin(turn)
    for k in range(-3, 4):
        pose = in_to_m(start[0] + 0.03 * k), in_to_m(start[1]), turn
        robot = Robot(config, pose=pose, walls=arena)
        robot.qdot[:2] = np.array([[c, s], [-s, c]]) @ (in_to_m(1.0) * np.array(speed))
        robot.external_force = push * np.array(speed) / math.hypot(*speed)
        met = False
        for _ in range(5):
            robot.run(0.05)
            met |= bool(robot.contact_names)
            assert deep_in(robot, arena) < 0.06
        assert met


@pytest.mark.parametrize("config", [CONFIG, SHAPED], ids=["footprint", "shape"])
@pytest.mark.parametrize("thick", [0.1, 2.0])
@pytest.mark.parametrize("start", [(3, 0, 0), (-2, 5, 90), (1, 0, 45), (0, 0, 0)])
def test_a_robot_that_starts_astride_a_barrier_is_set_down_beside_it(config, thick, start):
    """It was held there: neither end nor corner of either is in the other, or the corners that
    are push it both ways. It's moved off by the shorter way, is told, and drives away."""
    net = {"type": "obstacle", "name": "net", "shape": "rect", "pos_in": [0, 0]}
    fld = field({**net, "size_in": [thick, 60]})
    sim = Simulation(config, field=fld, start=Pose(*start), echo=None)
    sim.run_for(0.001)
    assert deep_in(sim.robot, sim.arena) < 0.01
    x, y, heading = pose_in(sim)
    assert y == pytest.approx(start[1], abs=0.01) and heading == pytest.approx(start[2], abs=0.1)
    assert abs(x) < 12 and (x > 0) == (start[0] >= 0)  # ahead, where both ways are as long
    (said,) = sim.console
    assert "on top of net" in said
    moved = float(said.split("moved ")[1].split(" in")[0])
    assert moved == pytest.approx(abs(x - start[0]), abs=0.06)
    away = np.array([math.copysign(200.0, x), 0.0])
    for _ in range(30):
        sim.robot.external_force = away
        sim.run_for(0.01)
    assert abs(pose_in(sim)[0]) > 30


def test_an_obstacle_put_back_under_the_robot_moves_it_off():
    post = {"type": "obstacle", "name": "post", "shape": "circle", "diameter_in": 3}
    fld = field({**post, "pos_in": [2, 0], "changes": True, "present": False})
    sim = sim_on(fld, Pose(0, 0, 0))
    sim.run_for(0.01)
    sim.arena.set_present("post", True)
    sim.run_for(0.002)
    assert pose_in(sim)[0] == pytest.approx(2 - 1.5 - 7.5, abs=0.02)
    assert "on top of post" in sim.console[-1]


# --- pieces ----------------------------------------------------------------------------------


def test_robot_pushes_a_piece_into_the_wall_and_stalls():
    sim = sim_on(field({**BALL, "pos_in": [24, 0]}), Pose(0, 0, 0))
    drive(sim)
    sim.run_for(1.0)
    bx, by = piece_in(sim)
    assert bx == pytest.approx(pose_in(sim)[0] + 7.5 + 3.5, abs=0.2)  # ahead, touching
    assert abs(by) < 0.1
    sim.run_for(2.5)
    bx, _ = piece_in(sim)
    assert bx == pytest.approx(72 - 3.5, abs=0.05)  # against the wall...
    assert pose_in(sim)[0] == pytest.approx(72 - 7 - 7.5, abs=0.05)  # ...and the robot behind it
    assert abs(sim.robot.body_velocity[0]) < 0.02  # stalled, not creeping through


def test_pushed_piece_slides_to_a_stop():
    sim = sim_on(field({**BALL, "pos_in": [0, 30], "friction": 0.4}), Pose(-40, -40, 0))
    sim.arena.pieces.velocity[0] = [1.5, 0.0]
    sim.run_for(1.0)
    expected = 1.5**2 / (2 * 0.4 * 9.81)  # v^2 / (2 mu g)
    assert in_to_m(piece_in(sim)[0]) == pytest.approx(expected, rel=0.02)
    assert np.abs(sim.arena.pieces.velocity).max() == 0.0


def test_piece_bounces_off_a_wall():
    ball = {**BALL, "pos_in": [60, 0], "friction": 0.0, "restitution": 0.5}
    sim = sim_on(field(ball), Pose(-40, -40, 0))
    sim.arena.pieces.velocity[0] = [2.0, 0.0]
    sim.run_for(0.2)
    assert sim.arena.pieces.velocity[0] == pytest.approx([-1.0, 0.0])


def test_pieces_trade_momentum():
    a = {**BALL, "pos_in": [0, 0], "friction": 0.0, "restitution": 1.0}
    b = {**BALL, "pos_in": [20, 0], "friction": 0.0, "restitution": 1.0}
    sim = sim_on(field(a, b), Pose(-40, -40, 0))
    sim.arena.pieces.velocity[0] = [1.0, 0.0]
    sim.run_for(0.6)
    v = sim.arena.pieces.velocity
    assert v[0] == pytest.approx([0.0, 0.0], abs=1e-6)  # equal masses, elastic: they swap
    assert v[1] == pytest.approx([1.0, 0.0], abs=1e-6)


def test_still_field_matches_an_empty_one():
    def run(fld):
        sim = sim_on(fld, Pose(-40, -40, 0))
        drive(sim, 0.5, 0.25)
        sim.run_for(2.0)
        return sim.robot.pose

    far = field({**BALL, "pos_in": [60, 60]})
    assert run(far) == run(None)
    assert sim_on(None, Pose(0, 0, 0)).arena is None  # an empty field just has walls


def test_obstacles_out_of_reach_are_skipped_and_nothing_changes(monkeypatch):
    """Phase 15.1: the arena checks no obstacle while the robot still has the room it had at
    its last check. The run is the same, to the last bit, as with every one checked every
    step: across open floor, into a barrier, along it and away again."""
    from vexsim.physics.arena import Arena

    barrier = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [48, 3]}
    goal = {"type": "obstacle", "shape": "circle", "pos_in": [40, -30], "diameter_in": 10}

    def run(skip: bool):
        with monkeypatch.context() as patch:
            if not skip:
                patch.setattr(Arena, "_remember_room", lambda self, robot: None)
            sim = sim_on(field(barrier, goal), Pose(-6, -50, 80))
            states, skipped, close, touched = [], 0, 0, 0
            for k in range(500):
                drive(sim, 0.5, 0.5) if k < 300 else drive(sim, -0.4, -0.6)  # in, then away
                sim.run_for(0.01)
                skipped += bool(sim.arena._room)
                close += bool(sim.arena._clear)
                touched += bool(sim.robot.wall_contacts)
                states.append((*sim.robot.pose, *sim.robot.qdot))
            return states, skipped, close, touched

    plain, *never, _ = run(skip=False)
    quick, skipped, close, touched = run(skip=True)
    assert quick == plain
    assert never == [0, 0] and skipped > 100  # the open floor, on the way in and out
    assert close > 20  # and beside the barrier, touching nothing
    assert touched > 50  # and it did meet the barrier


def test_a_robots_room_ends_at_the_nearest_obstacle():
    from vexsim.physics.arena import ROOM_SLACK_M

    goal = {"type": "obstacle", "shape": "circle", "pos_in": [40, 0], "diameter_in": 10}
    sim = sim_on(field(goal), Pose(0, 0, 0))
    sim.run_for(0.001)
    x, y, room = sim.arena._room[sim.robot]
    reach = math.hypot(7.5, 7.5)  # the footprint's corners, from its center (the CG's here)
    assert m_to_in(room + ROOM_SLACK_M) == pytest.approx(40 - 5 - reach, abs=0.05)
    assert (m_to_in(x), m_to_in(y)) == pytest.approx((0, 0), abs=0.01)
    near = sim_on(field(goal), Pose(40 - 5 - reach + 1, 0, 0))  # circles overlap, corners don't
    near.run_for(0.001)
    assert not near.arena._room and not near.robot.wall_contacts


# --- sensing ---------------------------------------------------------------------------------


def test_distance_sensor_sees_elements():
    barrier = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [48, 3]}
    sim = sim_on(field(barrier), Pose(-10, -40, 90), noise="ideal")
    sim.run_for(0.1)
    assert sim.sensors.devices[13].value == round((40 - 7 - 1.5) * 25.4)  # sensor 7 in ahead
    sim = sim_on(field({**BALL, "pos_in": [-10, -10]}), Pose(-10, -40, 90), noise="ideal")
    sim.run_for(0.1)
    assert sim.sensors.devices[13].value == round((30 - 7 - 3.5) * 25.4)


def test_low_elements_block_only_the_beams_below_their_top():
    data = load_yaml_file(EXAMPLE_ROBOT)
    data["sensors"] = [
        {"type": "distance", "port": 13, "pos_in": [7, 0], "height_in": 4},
        {"type": "distance", "port": 14, "pos_in": [7, 1], "height_in": 9},
        {"type": "distance", "port": 15, "pos_in": [7, -1]},  # height unknown: sees everything
    ]
    cfg = load_robot(data)
    base = {"type": "obstacle", "shape": "rect", "pos_in": [40, 0], "size_in": [5, 5]}
    near, wall = 40 - 2.5 - 27, 72 - 27  # from sensors 27 in out
    for element, low, high, unknown in (
        ({**base, "height_in": 6, "solid": False}, near, wall, near),
        (base, near, near, near),  # no height: taller than any sensor
    ):
        sim = Simulation(cfg, field=field(element), start=Pose(20, 0, 0), noise="ideal", echo=None)
        sim.run_for(0.1)
        readings = [sim.sensors.devices[p].value / 25.4 for p in (13, 14, 15)]
        assert readings == pytest.approx([low, high, unknown], abs=0.03)


def test_robots_and_pieces_pass_over_elements_that_are_not_solid():
    base = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [5, 5],
            "height_in": 6, "solid": False}  # fmt: skip
    other = {**base, "pos_in": [-40, 40]}
    ball = {**BALL, "pos_in": [-40, 60], "friction": 0.0}
    sim = sim_on(field(base, other, ball), Pose(-30, 0, 0))
    sim.arena.pieces.velocity[0] = [0.0, -1.0]
    drive(sim)
    sim.run_for(1.5)
    assert pose_in(sim)[0] > 10  # drove straight over the base
    assert abs(pose_in(sim)[1]) < 0.01 and not sim.robot.wall_hits
    assert piece_in(sim) == pytest.approx((-40, 60 - 1.5 / 0.0254))  # and the piece over the other
    report = validate_field({"elements": [base, {**BALL, "pos_in": [0, 0]}]})
    assert report.ok and report.issues == []  # a piece may sit on a low element


def test_obstacles_hide_the_gps_code_strip():
    data = load_yaml_file(EXAMPLE_ROBOT)
    data["sensors"].append({"type": "gps", "port": 15, "pos_in": [0, 0], "mount_yaw_deg": 0})
    cfg = load_robot(data)
    wall = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [4, 140]}
    strip = field(wall).model_copy(update={"gps_strip": True})
    open_sim = Simulation(
        cfg, field=strip.model_copy(update={"elements": ()}), start=Pose(-30, 0, 0), echo=None
    )
    blocked = Simulation(cfg, field=strip, start=Pose(-30, 0, 0), echo=None)
    for sim in (open_sim, blocked):
        sim.run_for(0.2)
    assert open_sim.sensors.devices[15].value.fix
    assert blocked.sensors.devices[15].value is None  # never saw the strip


def test_viewer_draws_elements(tmp_path, practice):
    pytest.importorskip("pygame")
    from vexsim.viz.viewer import LiveSource, Viewer

    sim = sim_on(load_field(practice), Pose(-48, 24, 0))
    snap = LiveSource(lambda: sim).snapshot()
    assert len(snap.obstacles) == 3 and len(snap.pieces) == 6
    assert snap.obstacles[1][0] == "circle" and snap.obstacles[0][0] == "polygon"
    assert all(solid for *_, solid in snap.obstacles)
    viewer = Viewer(LiveSource(lambda: sim), headless=True)
    viewer.draw(snap)
    viewer.save(str(tmp_path / "field.png"))
    assert (tmp_path / "field.png").stat().st_size > 5000


@pytest.mark.parametrize(
    "geometry",
    [
        {"shape": "circle", "diameter_in": 10},
        {"shape": "rect", "size_in": [10, 10]},
        {"shape": "polygon", "points_in": [[-5, -5], [5, -5], [5, 5], [-5, 5]]},
    ],
)
def test_scripted_robot_crosses_a_beam_even_on_a_field_without_pieces(geometry):
    from vexsim.app.frames import field_scene
    from vexsim.physics.arena import Arena

    cfg = field(
        dict(
            geometry,
            type="obstacle",
            pos_in=[30, -20],
            solid=False,
            name="blue",
            changes=True,
            trajectory=[[1, 30, 20], [2, 40, 0]],
        )
    )
    arena = Arena.of(cfg)

    def distance():
        return m_to_in(arena.ray((0, 0), 0, height=0.1))

    assert distance() == pytest.approx(72)
    arena.advance(0.5)
    assert distance() == pytest.approx(25)
    motion = field_scene(cfg, arena)["obstacles"][0]["motion"]
    assert np.allclose(motion, [[0, 0, -20], [1, 0, 20], [2, 10, 0]])
    arena.set_present("blue", False)
    arena.advance(3)
    assert distance() == pytest.approx(72)
    arena.set_present("blue", True)
    assert distance() == pytest.approx(35)
    assert not arena.solid


def test_scripted_robot_validates_the_clock_and_field():
    item = dict(type="obstacle", shape="circle", pos_in=[0, 0], diameter_in=10, solid=False)
    for path in ([[0, 1, 1]], [[1, 1, 1], [1, 1, 2]], [[1, 75, 0]], [[1, 1, float("nan")]]):
        assert not validate_field({"elements": [dict(item, trajectory=path)]}).ok
    assert not validate_field({"elements": [dict(item, solid=True, trajectory=[[1, 2, 3]])]}).ok


def test_scripted_match_example_moves_before_the_first_push():
    cfg = load_field(EXAMPLE_ROBOT.parents[1] / "fields" / "scripted_match.yaml")
    sim = sim_on(cfg, Pose(0, 0, 0), noise="ideal")
    try:
        sim.run_for(3)
        assert sim.sensors.device(13).value == round((72 - 7) * 25.4)
        sim.run_for(1)
        assert sim.sensors.device(13).value == round((36 - 7.5 - 7) * 25.4)
        sim.run_for(0.9)
        assert sim.sensors.device(13).value == round((72 - 7) * 25.4)
    finally:
        sim.close()
