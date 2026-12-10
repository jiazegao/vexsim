import pytest

from tests.conftest import EXAMPLE_FIELD
from vexsim.config import FieldConfig, load_field, validate_field


def test_default_field():
    assert load_field() == FieldConfig()
    assert load_field().size_in == (144.0, 144.0)


def test_example_field_file():
    report = validate_field(EXAMPLE_FIELD)
    assert report.ok and report.issues == []
    assert report.config.size_in == (144.0, 144.0)


def test_custom_and_invalid_sizes():
    assert load_field({"size_in": [140.5, 140.5]}).size_in == (140.5, 140.5)
    assert not validate_field({"size_in": [144, 0]}).ok
    assert not validate_field({"size_in": [144, 144], "walls": True}).ok


def test_other_robots_shove_yours():
    """A field's pushes (phase 25.10) move the robot sideways at once, at random moments in
    their window, without changing its heading or speed."""
    import math

    from tests.conftest import EXAMPLE_ROBOT
    from vexsim.config import load_robot
    from vexsim.runtime.simulation import Simulation
    from vexsim.units import in_to_m

    field = FieldConfig(pushes={"count": 3, "distance_in": 4, "after_s": 0.2, "within_s": 0.5})
    sim = Simulation(load_robot(EXAMPLE_ROBOT), field=field, seed=0, echo=None)
    x0, y0, heading = sim.robot.pose
    sim.run_for(1.0)
    assert len(sim.pushes) == 3 and all(0.2 <= at <= 0.7 for at, _ in sim.pushes)
    x, y, after = sim.robot.pose
    sideways = sum(left for _, left in sim.pushes)  # inches to its left (+y, facing +x)
    assert y - y0 == pytest.approx(in_to_m(sideways), abs=1e-3)
    assert x == pytest.approx(x0, abs=1e-3) and after == pytest.approx(heading, abs=1e-6)
    for bad in ({"count": 0}, {"count": 2, "distance_in": -1}):
        with pytest.raises(ValueError):
            FieldConfig(pushes=bad)
    assert math.isfinite(sideways)


def test_the_obstacles_of_a_name_the_code_changes_all_change_and_start_alike():
    """vexsim::set_element takes every obstacle of a name away, or puts it back, at once (a
    cup and the pin standing in it), and the app draws the field so. So a name the code
    changes is no fixed obstacle's too, and its obstacles start alike: all on the field, or
    all off it. A name shared by fixed obstacles alone is fine."""

    def cup(x: float, **more) -> dict:
        return {"type": "obstacle", "name": "cup", "shape": "circle", "pos_in": [x, 24],
                "diameter_in": 4, "solid": False, **more}  # fmt: skip

    def errors(*elements: dict) -> list[tuple[str, str]]:
        report = validate_field({"elements": list(elements)})
        return [(issue.location, issue.message) for issue in report.errors]

    fixed = "another obstacle is called 'cup' too, which the robot code doesn't change: " + (
        "the obstacles of a name it changes (changes: true) all change"
    )
    assert errors(cup(24, changes=True), cup(24, changes=True, bottom_in=3)) == []  # one object
    assert errors(cup(24), cup(-24, changes=True)) == [("elements[1].name", fixed)]
    assert errors(cup(24, changes=True), cup(-24)) == [("elements[0].name", fixed)]
    assert errors(cup(24), cup(-24)) == []  # (fixed: nothing finds them by name)
    piece = {"type": "piece", "name": "cup", "pos_in": [0, 0], "diameter_in": 3, "mass_kg": 0.1}
    assert errors(piece, cup(-24, changes=True)) == []  # (a piece isn't an obstacle)
    # all there at the start, or all away
    away = cup(-24, changes=True, present=False)
    assert errors(cup(24, changes=True), away) == [
        ("elements[1].present", "another obstacle called 'cup' is there at the start: the "
         "obstacles of a name the robot code changes leave and come back together, so they "
         "start alike"),
    ]  # fmt: skip
    assert errors(away, {**away, "pos_in": [24, 24]}) == []
    # an unnamed obstacle is "obstacle <n>" (its place among the obstacles), as the physics has it
    unnamed = {"type": "obstacle", "shape": "circle", "pos_in": [0, 48], "diameter_in": 4}
    named = {**cup(24, changes=True), "name": "obstacle 0"}
    assert errors(unnamed, named) == [
        ("elements[1].name", fixed.replace("'cup'", "'obstacle 0'")),
    ]
    assert load_field({"elements": [unnamed, {**named, "name": "obstacle 1"}]})  # (its own)
