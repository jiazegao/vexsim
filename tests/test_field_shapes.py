"""Field elements as a real field has them: any convex outline (a goal's octagon, a loader's
trapezoid), raised above the floor (a loader's tube, a pin standing on a goal), and objects of
several parts that the robot code takes away or puts back together (a cup and the pin in it):
the config, the physics, the sensors, the scene and the drawings, and what it costs."""

import math

import numpy as np
import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.algorithms.localization.base import Pose
from vexsim.app.frames import field_scene, off_field
from vexsim.config import load_field, load_robot, validate_field
from vexsim.config.yaml_io import load_yaml_file
from vexsim.physics.arena import Arena, Shape, cast_rays
from vexsim.physics.starts import start_blocked
from vexsim.runtime.simulation import Simulation
from vexsim.units import in_to_m, m_to_in

CONFIG = load_robot(EXAMPLE_ROBOT)  # 15 x 15 in
SHAPED = load_robot(ROOT / "examples" / "robots" / "shaped_6m.yaml")
# A goal's outline: 5.6 in across its flats, its corners cut (an octagon), and the same turned
OCTAGON = [[2.8, -1.2], [2.8, 1.2], [1.2, 2.8], [-1.2, 2.8], [-2.8, 1.2], [-2.8, -1.2],
           [-1.2, -2.8], [1.2, -2.8]]  # fmt: skip
BALL = {"type": "piece", "diameter_in": 4, "mass_kg": 0.25}


def polygon(points=OCTAGON, at=(0, 0), **more) -> dict:
    return {"type": "obstacle", "shape": "polygon", "pos_in": list(at), "points_in": points, **more}


def field(*elements):
    return load_field({"elements": list(elements)})


def errors(*elements) -> dict[str, str]:
    report = validate_field({"elements": list(elements)})
    return {i.location: i.message for i in report.issues if i.severity == "error"}


def drive(sim, left=0.5, right=0.5):
    for name, f in (("left", left), ("right", right)):
        group = sim.robot.group(name)
        group.set_velocity(f * group.rated_speed)


def pose_in(sim):
    x, y, h = sim.robot.pose
    return m_to_in(x), m_to_in(y), math.degrees(h)


# --- config ----------------------------------------------------------------------------------


def test_a_polygon_is_its_corners_from_its_center_either_way_round():
    square = [[1, -1], [1, 1], [-1, 1], [-1, -1]]
    ccw = field(polygon(square, at=(10, 20), heading_deg=90)).obstacles[0]
    cw = field(polygon(square[::-1], at=(10, 20), heading_deg=90)).obstacles[0]
    assert ccw.corners_in() == cw.corners_in()
    assert np.array(ccw.corners_in()) == pytest.approx(
        np.array([(11, 21), (9, 21), (9, 19), (11, 19)])
    )  # (turned a quarter: counter-clockwise from +x, as a rect's)
    assert ccw.radius_in == pytest.approx(math.sqrt(2))
    rect = {"type": "obstacle", "shape": "rect", "pos_in": [10, 20], "size_in": [2, 2]}
    turned = field({**rect, "heading_deg": 90}).obstacles[0].corners_in()
    assert np.array(sorted(turned)) == pytest.approx(np.array(sorted(ccw.corners_in())))


@pytest.mark.parametrize(
    ("points", "said"),
    [
        (None, "at least three corners are needed"),
        ([[0, 0], [1, 0]], "at least three corners are needed"),
        ([[0, 0], [0, 0], [2, 0], [1, 1]], "points 0 and 1 are the same point"),
        ([[0, 0], [1, 0], [2, 0]], "its points are all on one line"),
        ([[0, 0], [2, 0], [0, 2], [2, 2]], "it crosses itself"),
        ([[0, 0], [2, 0], [1, 0.5], [2, 2], [0, 2]], "it isn't convex: it turns inward at point 2"),
    ],
)
def test_a_polygon_is_convex(points, said):
    found = errors(polygon(points))
    assert len(found) == 1 and said in next(iter(found.values())), found
    assert "a polygon obstacle's points_in: " in next(iter(found.values()))


def test_a_raised_part_starts_below_its_top():
    assert field(polygon()).obstacles[0].bottom_in == 0  # on the floor
    assert not errors(polygon(bottom_in=3.4, height_in=14.7))  # a loader's tube
    assert not errors(polygon(bottom_in=6))  # no top: as tall as anything
    for bad in ({"bottom_in": 6, "height_in": 6}, {"bottom_in": 7, "height_in": 6}):
        assert "bottom_in must be below its height_in" in str(errors(polygon(**bad)))
    assert errors(polygon(bottom_in=-1))


def test_a_piece_on_a_polygon_is_warned_of():
    report = validate_field({"elements": [polygon(), {**BALL, "pos_in": [4, 0]}]})
    said = "the piece starts overlapping obstacle elements[0]"
    assert [i.message for i in report.issues] == [said]
    clear = validate_field({"elements": [polygon(), {**BALL, "pos_in": [4.81, 0]}]})
    assert clear.ok and not clear.issues  # (2.8 to the flat, 2 the ball's radius)


# --- the physics -----------------------------------------------------------------------------


def test_a_polygon_measures_distances_and_rays_as_a_rect_of_its_corners():
    rng = np.random.default_rng(1)
    for _ in range(20):
        center, heading = rng.uniform(-1, 1, 2), rng.uniform(-math.pi, math.pi)
        half = tuple(rng.uniform(0.05, 0.5, 2))
        rect = Shape(False, center, heading, half)
        hx, hy = half
        local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
        poly = Shape(False, center, heading, (math.hypot(*half),) * 2, points=local)
        assert poly.corners() == pytest.approx(rect.corners(), abs=1e-12)
        for _ in range(20):
            p = center + rng.uniform(-1, 1, 2)
            d1, n1, q1 = rect.signed_distance(p)
            d2, n2, q2 = poly.signed_distance(p)
            assert d2 == pytest.approx(d1, abs=1e-12) and q2 == pytest.approx(q1, abs=1e-12)
            assert n2 == pytest.approx(n1, abs=1e-9)
            angle = rng.uniform(-math.pi, math.pi)
            direction = np.array([math.cos(angle), math.sin(angle)])
            t1, t2 = rect.ray(p, direction), poly.ray(p, direction)
            assert (t1 is None) == (t2 is None) and (t1 is None or t2 == pytest.approx(t1))
    triangle = Shape(False, np.zeros(2), 0.0, (1.0, 1.0), points=np.array([[0, 0], [1, 0], [0, 1]]))
    assert triangle.ray(np.array([0.2, 0.2]), np.array([1.0, 0.0])) == 0.0  # from inside
    assert triangle.ray(np.array([-1.0, 0.0]), np.array([1.0, 0.0])) == pytest.approx(1.0)
    assert triangle.ray(np.array([-1.0, -0.5]), np.array([1.0, 0.0])) is None  # below it
    d, n, q = triangle.signed_distance(np.array([1.0, 1.0]))  # off its long edge
    assert d == pytest.approx(math.sqrt(0.5) - 0.0) and n == pytest.approx([0.5**0.5] * 2)


def test_the_robot_stops_flat_against_a_polygon_and_never_goes_into_it():
    sim = Simulation(CONFIG, field=field(polygon()), start=Pose(-30, 0, 0), echo=None)
    drive(sim)
    sim.run_for(3.0)
    x, y, heading = pose_in(sim)
    assert x == pytest.approx(-2.8 - 7.5, abs=0.05)  # flush against its flat face
    assert heading == pytest.approx(0.0, abs=0.5) and sim.robot.wall_contacts
    # met off center, the robot swings round it, as round a round post, and stays outside it
    sim = Simulation(CONFIG, field=field(polygon()), start=Pose(-30, 4, 10), echo=None)
    goal, deepest = sim.arena.solid[0], 0.0
    for _ in range(300):
        drive(sim)
        sim.run_for(0.01)
        footprint = Shape(False, np.array(sim.robot.pose[:2]), sim.robot.heading, (0.1905,) * 2)
        deepest = min(
            deepest,
            *[footprint.signed_distance(c)[0] for c in goal.corners()],
            *[goal.signed_distance(c)[0] for c in footprint.corners()],
        )
    assert pose_in(sim)[0] > 0 and deepest > -0.002  # m: never more than a step's travel in


@pytest.mark.parametrize("config", [CONFIG, SHAPED], ids=["footprint", "shape"])
def test_a_polygon_of_a_rects_corners_stops_the_robot_as_the_rect(config):
    rect = {"type": "obstacle", "shape": "rect", "pos_in": [0, 0], "size_in": [6, 6],
            "heading_deg": 30}  # fmt: skip
    square = polygon([[3, 3], [-3, 3], [-3, -3], [3, -3]], heading_deg=30)

    def run(element):
        sim = Simulation(config, field=field(element), start=Pose(-30, 2, 0), echo=None)
        drive(sim)
        sim.run_for(3.0)
        assert sim.robot.wall_contacts
        return pose_in(sim)

    assert run(square) == pytest.approx(run(rect), abs=1e-6)


def test_robots_and_pieces_meet_only_the_outer_of_parts_inside_each_other():
    """A goal's tiers stand inside its base: whatever reaches a tier meets the base first, so
    the robot and the pieces are checked against the base alone, and run as if there were no
    tiers."""
    tiers = [polygon([[x * k for x in p] for p in OCTAGON], bottom_in=b, height_in=b + 1)
             for k, b in ((1.0, 0), (0.8, 1), (0.6, 2))]  # fmt: skip
    ball = {**BALL, "pos_in": [0, 20], "friction": 0.0}

    def run(*elements):
        sim = Simulation(CONFIG, field=field(*elements, ball), start=Pose(-30, 2, 10), echo=None)
        sim.arena.pieces.velocity[0] = [0.0, -0.8]
        states = []
        for _ in range(300):
            drive(sim)
            sim.run_for(0.01)
            states.append((*sim.robot.pose, *sim.arena.pieces.position[0]))
        return sim, states

    goal, states = run(*tiers)
    assert [shape.bottom for shape in goal.arena.solid] == [0.0]  # the base alone
    assert len(goal.arena.obstacles) == 3  # (the sensors see every tier)
    base, alone = run(tiers[0])
    assert states == alone
    # the ball came down onto the goal, and never into it
    base = goal.arena.solid[0]
    gaps = [base.signed_distance(np.array(state[-2:]))[0] for state in states]
    assert in_to_m(2) - 1e-4 < min(gaps) < in_to_m(2.4)  # (sampled every 10 ms, at 0.8 m/s)


# --- the sensors -----------------------------------------------------------------------------


def sensing(heights, element):
    """What distance sensors at ``heights`` (None: unknown), 7 in ahead of a robot at (20, 0)
    facing +x, read of a field with ``element``: inches."""
    data = load_yaml_file(EXAMPLE_ROBOT)
    data["sensors"] = [
        {"type": "distance", "port": 13 + k, "pos_in": [7, 0]} for k in range(len(heights))
    ]
    for sensor, height in zip(data["sensors"], heights, strict=True):
        if height is not None:
            sensor["height_in"] = height
    sim = Simulation(load_robot(data), field=field(element), start=Pose(20, 0, 0), noise="ideal",
                     echo=None)  # fmt: skip
    sim.run_for(0.1)
    return [sim.sensors.devices[13 + k].value / 25.4 for k in range(len(heights))]


def test_a_beam_passes_under_a_raised_part_and_over_a_low_one():
    tube = polygon([[-2, -2], [2, -2], [2, 2], [-2, 2]], at=(40, 0), bottom_in=3, height_in=6)
    near, wall = 40 - 2 - 27, 72 - 27  # from sensors 27 in out
    assert sensing([1, 3, 4, 6, 9, None], tube) == pytest.approx(
        [wall, near, near, wall, wall, near], abs=0.03
    )  # under it, its bottom, in it, its top, over it, and a sensor of no known height


def test_the_cone_meets_a_polygons_edge_at_its_angle():
    """A cone of rays meets a polygon's edge as a rectangle's: square on, the cosine is 1;
    and at 30 degrees off, its cosine."""
    edge = polygon([[0, -30], [2, -30], [2, 30], [0, 30]], at=(30, 0))
    angles = np.radians([0.0, 30.0])
    arena = Arena.of(field(edge))
    meters, cos_inc, wall, reflect = arena.rays((0.0, 0.0), angles)
    assert m_to_in(meters) == pytest.approx([30, 30 / math.cos(math.radians(30))])
    assert cos_inc == pytest.approx([1.0, math.cos(math.radians(30))])
    assert not wall.any() and reflect == pytest.approx([1.0, 1.0])


def random_field(rng, n=60):
    """Every kind of element, at random heights, some raised, some seen only up close."""
    elements = []
    for k in range(n):
        at = rng.uniform(-60, 60, 2).round(2).tolist()
        kind = k % 3
        if kind == 0:
            shape = {"shape": "circle", "diameter_in": float(rng.uniform(1, 6))}
        elif kind == 1:
            shape = {"shape": "rect", "size_in": rng.uniform(1, 8, 2).tolist(),
                     "heading_deg": float(rng.uniform(-180, 180))}  # fmt: skip
        else:
            r, turns = rng.uniform(1, 4), np.sort(rng.uniform(0, 2 * math.pi, 6))
            points = [[r * math.cos(t), r * math.sin(t)] for t in turns]
            turn = float(rng.uniform(-90, 90))
            shape = {"shape": "polygon", "points_in": points, "heading_deg": turn}
        bottom = float(rng.choice([0, 0, 2, 4]))
        extra = {"bottom_in": bottom, "height_in": bottom + float(rng.uniform(0.5, 6))}
        if k % 7 == 0:
            extra = {"seen_within_in": 20.0}
        elements.append({"type": "obstacle", "pos_in": at, "solid": False, **shape, **extra,
                         "reflectivity": float(rng.uniform(0.2, 1))})  # fmt: skip
    elements.append({**BALL, "pos_in": [5, -5]})
    return field(*elements)


def test_a_ray_is_tested_only_against_what_it_can_meet_and_reads_the_same():
    """Each height's obstacles are kept, with the circle around each, and a ray is tested only
    against those whose circle it meets before the walls: it reads what it would of all of
    them, to the last bit, a single ray and a cone alike."""
    rng = np.random.default_rng(7)
    arena = Arena.of(random_field(rng))
    tested = 0
    for _ in range(300):
        origin = rng.uniform(-1.6, 1.6, 2)
        height = rng.choice([None, in_to_m(1.0), in_to_m(3.0), in_to_m(5.5)])
        angle = float(rng.uniform(-math.pi, math.pi))
        everything = [o for o in arena.obstacles if o.seen_at(height)]
        # one ray: as Arena.ray was, every obstacle in turn
        from vexsim.devices.devices import ray_to_walls

        best = ray_to_walls(origin[0], origin[1], angle, *arena.half_size) / 1000.0
        d = np.array([math.cos(angle), math.sin(angle)])
        for shape in everything:
            t = shape.ray(origin, d)
            if t is not None and t < best and (shape.seen_within is None or t <= shape.seen_within):
                best = t
        center, r = arena.pieces.position[0], arena.pieces.radius[0]
        t = Shape(True, center, 0.0, (r, r)).ray(origin, d)
        best = t if t is not None and t < best else best
        assert arena.ray(origin, angle, height=height) == best
        # a cone of 25 rays: as cast_rays on all of them
        angles = angle + np.radians(np.linspace(-8, 8, 25))
        pieces = [Shape(True, center, 0.0, (r, r))]
        expected = cast_rays(origin, angles, arena.half_size, everything + pieces)
        for got, want in zip(arena.rays(origin, angles, height=height), expected, strict=True):
            assert np.array_equal(got, want)
        tested += len(everything)
    assert tested > 300 * 20  # (most of the field at each height)


def test_what_a_beam_sees_follows_the_field_as_it_changes():
    """The obstacles each height sees are kept until the field changes: a part the code takes
    away isn't seen, and is again once it's put back."""
    pin = polygon([[-1, -1], [1, -1], [1, 1], [-1, 1]], at=(40, 0), bottom_in=3, height_in=9,
                  name="pin", changes=True)  # fmt: skip
    arena = Arena.of(field(pin))
    low, high = in_to_m(2), in_to_m(4)
    assert m_to_in(arena.ray((0.0, 0.0), 0.0, height=low)) == pytest.approx(72)  # under it
    assert m_to_in(arena.ray((0.0, 0.0), 0.0, height=high)) == pytest.approx(39)
    assert arena.seen(high).shapes and arena.set_present("pin", False)
    assert m_to_in(arena.ray((0.0, 0.0), 0.0, height=high)) == pytest.approx(72)
    assert not arena.seen(high).shapes
    assert arena.set_present("pin", True)
    assert m_to_in(arena.ray((0.0, 0.0), 0.0, height=high)) == pytest.approx(39)


# --- objects of several parts ----------------------------------------------------------------


def cup_with_pin(name: str, at: tuple[float, float], **more) -> list[dict]:
    """A cup (two bands) with a pin standing in it, above it: one object, of one name."""
    part = {"type": "obstacle", "name": name, "pos_in": list(at), "solid": False,
            "changes": True, **more}  # fmt: skip
    return [
        {**part, "shape": "circle", "diameter_in": 3.16, "height_in": 0.4},  # its rim
        {**part, "shape": "circle", "diameter_in": 2.8, "bottom_in": 0.4, "height_in": 6.5},
        {**part, "shape": "polygon", "points_in": OCTAGON[::2], "bottom_in": 6.5, "height_in": 9.9},
    ]


def test_the_code_takes_every_part_of_a_name_away_and_puts_it_back():
    cups = field(*cup_with_pin("cup 1", (24, 24)), *cup_with_pin("cup 2", (-24, 24)))
    arena = Arena.of(cups)
    assert [len(arena.changeable[name]) for name in ("cup 1", "cup 2")] == [3, 3]
    assert off_field(arena) == [] and arena.on_field("cup 1")
    assert arena.set_present("cup 1", False) and not arena.set_present("cup 1", False)
    assert {o.name for o in arena.obstacles} == {"cup 2"} and len(arena.obstacles) == 3
    assert off_field(arena) == ["cup 1"]  # the name once, however many parts
    assert not arena.set_present("cup 3", False)  # (no such element)
    scene = field_scene(cups, arena)
    assert [o["name"] for o in scene["off_field"]] == ["cup 1"] * 3  # each part, to draw
    assert arena.set_present("cup 1", True) and off_field(arena) == []
    assert len(arena.obstacles) == 6


def test_a_run_follows_the_code_for_every_part():
    """vexsim::set_element (here as the bridge calls it) takes the cup and the pin in it away
    at once: the sensor at the pin's height no longer reads it, nor the one at the cup's."""
    data = load_yaml_file(EXAMPLE_ROBOT)
    data["sensors"] = [
        {"type": "distance", "port": 13, "pos_in": [7, 0], "height_in": 3},  # the cup's
        {"type": "distance", "port": 14, "pos_in": [7, 0], "height_in": 8},  # the pin's
    ]
    sim = Simulation(load_robot(data), field=field(*cup_with_pin("cup", (48, 0))),
                     start=Pose(0, 0, 0), noise="ideal", echo=None)  # fmt: skip
    sim.run_for(0.1)
    reads = lambda: [sim.sensors.devices[p].value / 25.4 for p in (13, 14)]  # noqa: E731
    pin = 2.8 - 1.6 * 1.2 / 4  # (its square's edge from (-2.8, 1.2) to (-1.2, -2.8), at y 0)
    assert reads() == pytest.approx([48 - 1.4 - 7, 48 - pin - 7], abs=0.05)
    sim.arena.set_present("cup", False)
    sim.run_for(0.1)
    assert reads() == pytest.approx([72 - 7, 72 - 7], abs=0.05)


# --- the scene, the viewer, the start, the calibration plan ---------------------------------


def test_the_scene_has_the_tape_on_the_floor():
    """A run is judged by crossing an ``autonomous_line``, which the page couldn't draw: it was
    left out of the scene. A field without any has a scene as it was."""
    from vexsim.app.frames import preview_of
    from vexsim.ui.protocol import FieldScene

    zone = {"type": "autonomous_line", "name": "zone", "pos_in": [-47, 52], "heading_deg": 0,
            "role": "load_zone", "length_in": 34.5, "width_in": 1, "color": "#d50032"}  # fmt: skip
    taped = field({"type": "autonomous_line", "pos_in": [0, 1]}, BALL | {"pos_in": [9, 9]}, zone)
    drawn = [
        {"name": "line 0", "role": "divider", "x": 0, "y": 1, "heading": 90, "length": None,
         "width": None, "color": None},
        {"name": "zone", "role": "load_zone", "x": -47, "y": 52, "heading": 0, "length": 34.5,
         "width": 1, "color": "#d50032"},
    ]  # fmt: skip
    scene = field_scene(taped, Arena.of(taped))
    assert scene["lines"] == drawn
    assert FieldScene.model_validate(scene).model_dump()["lines"] == drawn
    assert preview_of(CONFIG, taped)["field"]["lines"] == drawn  # before a run too
    only = field(zone)  # (a field with nothing on it but tape)
    assert field_scene(only, None)["lines"] == [drawn[1]]
    bare = field_scene(field(BALL | {"pos_in": [9, 9]}), None)
    assert "lines" not in bare and FieldScene.model_validate(bare).lines == []


def test_the_scene_has_each_parts_outline_top_and_bottom():
    from vexsim.ui.protocol import FieldScene

    tube = polygon([[0, -2], [3, -1], [3, 1], [0, 2]], at=(60, 50), bottom_in=3.4, height_in=14.7,
                   heading_deg=90, name="loader", color="#c33")  # fmt: skip
    post = {"type": "obstacle", "shape": "circle", "pos_in": [0, 0], "diameter_in": 3}
    loaded = field(tube, post)
    scene = field_scene(loaded, Arena.of(loaded))
    FieldScene.model_validate(scene)
    first, second = scene["obstacles"]
    assert first["shape"] == "polygon" and first["name"] == "loader"
    corners = np.array([[62, 50], [61, 53], [59, 53], [58, 50]])
    assert np.array(first["points"]) == pytest.approx(corners, abs=1e-3)
    assert (first["bottom"], first["height"], first["solid"]) == (3.4, 14.7, True)
    assert (second["bottom"], second["height"]) == (0.0, None)  # on the floor, as tall as any


def test_the_viewer_draws_lower_parts_first():
    pytest.importorskip("pygame")
    from vexsim.viz.viewer import LiveSource, Viewer

    parts = [polygon(height_in=6), polygon(OCTAGON[::2], height_in=9),
             polygon([[x / 2 for x in p] for p in OCTAGON], height_in=3, solid=False)]  # fmt: skip
    sim = Simulation(CONFIG, field=field(*parts), start=Pose(-40, 0, 0), echo=None)
    snap = LiveSource(lambda: sim).snapshot()
    assert [len(geometry) for kind, geometry, *_ in snap.obstacles] == [8, 8, 4]
    assert [solid for *_, solid in snap.obstacles] == [False, True, True]  # 3 in, 6, then 9
    viewer = Viewer(LiveSource(lambda: sim), headless=True)
    viewer.draw(snap)


def test_a_robot_cant_start_on_a_polygon():
    goal = [polygon(name="goal"), polygon([[x / 2 for x in p] for p in OCTAGON], name="goal",
                                         bottom_in=1)]  # fmt: skip
    fld = field(*goal)
    assert start_blocked(CONFIG, fld, (-10, 0, 0)) == ["goal"]  # once, for its two parts
    assert start_blocked(CONFIG, fld, (-10.31, 0, 0)) == []  # 7.5 + 2.8: just clear
    assert start_blocked(CONFIG, fld, (-10.29, 0, 0)) == ["goal"]
    assert start_blocked(SHAPED, fld, (0, 0, 0)) == ["goal"]
    assert start_blocked(SHAPED, fld, (-30, 0, 0)) == []


def test_the_calibration_plan_measures_polygons_as_the_physics_does():
    from vexsim.calibration.plan import element_distance, ray_lengths

    tube = polygon(at=(30, 10), heading_deg=20, bottom_in=3, height_in=6)
    fld = field(tube)
    arena = Arena.of(fld)
    rng = np.random.default_rng(3)
    points = rng.uniform(-50, 50, (40, 2))
    shape = arena.obstacles[0]
    expected = [m_to_in(shape.signed_distance(in_to_m(p))[0]) for p in points]
    assert element_distance(fld.obstacles[0], points) == pytest.approx(expected, abs=1e-9)
    angles = rng.uniform(-math.pi, math.pi, 40)
    for height in (1.0, 4.0, 7.0):
        got = ray_lengths(fld, points, angles, np.full(40, height))
        want = [
            m_to_in(arena.ray(in_to_m(p), a, height=in_to_m(height)))
            for p, a in zip(points, angles, strict=True)
        ]
        assert got == pytest.approx(want, abs=1e-9)
