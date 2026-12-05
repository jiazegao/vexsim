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
