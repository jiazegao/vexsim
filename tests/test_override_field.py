"""The V5RC Override (2026-27) field (examples/fields/v5rc_override.yaml, and its Skills twin),
written by examples/scripts/make_override_field.py from the game's drawings and field CAD
(docs/research/v5rc_override_field.md): what's on it, how close its bands are to the real goals,
what the sensors see of it, that 1239E's code finds every element it changes there, and that the
six-bar program's saved runs are on it."""

import importlib.util
import math
import re

import numpy as np
import pytest

from tests.conftest import ROOT
from vexsim.config import load_field, validate_field
from vexsim.physics.arena import Arena
from vexsim.units import in_to_m, m_to_in

FIELDS = ROOT / "examples" / "fields"
OVERRIDE = FIELDS / "v5rc_override.yaml"
SKILLS = FIELDS / "v5rc_override_skills.yaml"
COMPETITION = FIELDS / "override_2026-27.yaml"
NO_PIECES = FIELDS / "override_2026-27_no_pieces.yaml"
SCRIPT = ROOT / "examples" / "scripts" / "make_override_field.py"
FBLIB_PORT = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
GOALS = {
    "red goal 1": (-47.09, -23.55), "red goal 2": (-23.55, -47.09),
    "blue goal 1": (47.09, 23.55), "blue goal 2": (23.55, 47.09),
    "neutral goal 1": (-47.09, 23.55), "neutral goal 2": (-23.55, 47.09),
    "neutral goal 3": (47.09, -23.55), "neutral goal 4": (23.55, -47.09),
    "center goal": (0, 0),
}  # fmt: skip


def script():
    spec = importlib.util.spec_from_file_location("make_override_field", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def parts(field, name: str):
    return [o for o in field.obstacles if o.name == name]


def test_the_fields_are_as_the_script_writes_them():
    """The YAML is the script's: change the script and run it, and this says when they part."""
    for path, text in script().fields().items():
        assert path.read_text(encoding="utf-8") == text, f"{path.name}: run {SCRIPT.name}"


def test_the_fields_have_what_the_game_starts_with():
    for path in (OVERRIDE, SKILLS):
        report = validate_field(path)
        assert report.ok and report.issues == [], path.name
    field, skills = load_field(OVERRIDE), load_field(SKILLS)
    assert field.size_in == (140.4, 140.4) and field.pieces == []
    names = {o.name for o in field.obstacles}
    assert set(GOALS) <= names
    for name, at in GOALS.items():
        goal = parts(field, name)
        assert {o.pos_in for o in goal} == {at} and all(o.solid for o in goal)
        assert goal[0].bottom_in == 0 and max(o.height_in for o in goal) == {
            "red": 3.25, "blue": 3.25, "neutral": 5.77, "center": 8.77,
        }[name.split()[0]]  # fmt: skip
    # only the goals and the loaders are solid: the game objects are driven through
    solid = {o.name for o in field.obstacles if o.solid}
    assert solid == set(GOALS) | {f"{side} loader {k}" for side in ("red", "blue") for k in (1, 2)}
    # the 12 inside the field, which the code takes away, and the pins it scores
    changing = {o.name: o.present for o in field.obstacles if o.changes}
    assert changing == {f"pin or cup {i}": True for i in range(12)} | {
        f"scored alliance base {i}": False for i in range(4)
    }
    stacks = {o.name for o in field.obstacles if "wall stack" in o.name}
    assert len(stacks) == 8 and all(len(parts(field, name)) == 3 * 4 + 5 for name in stacks)
    # pins stand in the neutral goals head to head, and Skills starts with none there
    on_goals = [o for o in field.obstacles if o.name.startswith("pin on")]
    assert {o.name for o in on_goals} == {f"pin on {n}" for n in GOALS if "red" not in n
                                          and "blue" not in n}  # fmt: skip
    assert [o for o in field.obstacles if o not in on_goals] == list(skills.obstacles)
    assert not any(o.name.startswith("pin on") for o in skills.obstacles)


def test_the_field_to_calibrate_on_is_the_match_field_without_its_pieces():
    """Its goals, loaders, toggles and tape are the competition field's, each as it is there."""
    assert NO_PIECES in script().fields()
    report = validate_field(NO_PIECES)
    assert report.ok and report.issues == []
    full, cleared = load_field(COMPETITION), load_field(NO_PIECES)
    pieces = [e for e in full.elements if re.search(r"\bpin\b|scored|wall stack", e.name)]
    assert len({e.name for e in pieces}) == 5 + 12 + 8 + 4
    kept = tuple(e for e in full.elements if e not in pieces)
    named = {"name": "Override 2026-27 without pins and cups", "elements": kept}
    assert cleared == full.model_copy(update=named)
    kinds = {re.sub(r" [1-4]$", "", o.name) for o in cleared.obstacles}
    assert kinds == {"red goal", "blue goal", "neutral goal", "center goal", "red loader",
                     "blue loader", "left toggle", "right toggle", "bottom toggle",
                     "top toggle"}  # fmt: skip


def outline(side: float, corner: float, n: int = 4000) -> np.ndarray:
    """Points every so often round a square ``side`` from its center to each side, its corners
    cut by a circle of radius ``corner``: a goal's outline in plan."""
    angles = np.linspace(0, 2 * np.pi, n, endpoint=False)
    # where a ray from the center leaves the square and the circle: the nearer
    reach = np.minimum(side / np.maximum(np.abs(np.cos(angles)), np.abs(np.sin(angles))), corner)
    return np.column_stack((reach * np.cos(angles), reach * np.sin(angles)))


def real_goal(stand: float, height: float) -> tuple[float, float]:
    """A goal's outline at a height, as the research has it (section 2): the base's below the
    plate's top, then a frustum narrowing at its rates for 2.60 in, then straight up."""
    plate_top = stand + 0.40
    if height < plate_top:
        return 2.808, 3.225
    rise = min(height - plate_top, 2.60)
    return 2.586 - 0.317 * rise, 2.939 - 0.349 * rise


def apart(a: np.ndarray, b: np.ndarray) -> float:
    """The furthest any point of ``a`` (n, 2) is from its nearest point of ``b`` (m, 2)."""
    gaps = np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])
    return float(gaps.min(axis=1).max())


def test_each_goal_band_is_within_0_15_in_of_the_real_goal_at_every_height():
    """In plan, at every height of every band of every goal (the real outline changes steadily
    with height, so at each band's bottom, middle and top): no point of the real outline further
    than 0.15 in from the band's edge, nor of the band's edge from the real outline."""
    field = load_field(OVERRIDE)
    worst = 0.0
    for name, at in GOALS.items():
        stand = {"red": 0.0, "blue": 0.0, "neutral": 2.52, "center": 5.52}[name.split()[0]]
        for band in parts(field, name):
            corners = [(x - at[0], y - at[1]) for x, y in band.corners_in()]
            edge = np.concatenate([
                np.linspace(a, b, 40, endpoint=False)
                for a, b in zip(corners, corners[1:] + corners[:1], strict=True)
            ])  # fmt: skip
            bottom, top = band.bottom_in, band.height_in - 1e-6  # (its top is the next one's)
            for height in (bottom, (bottom + top) / 2, top):
                real = outline(*real_goal(stand, height), n=2000)
                worst = max(worst, apart(real, edge), apart(edge, real))
    assert 0.1 < worst <= 0.15


def test_a_beam_sees_each_goal_up_to_its_top():
    """A beam 3.03 in up sees an alliance goal (3.25 tall), and one 3.33 in up passes over it, as
    all of the six-bar's do (5.33 to 5.53 in up); those see the short neutral goals (5.77) but not
    over them, and every beam sees the center goal (8.77)."""
    arena = Arena.of(load_field(OVERRIDE))

    def reads(height: float, start, angle: float) -> float:
        return m_to_in(arena.ray(in_to_m(np.array(start)), math.radians(angle),
                                 height=in_to_m(height), pieces=False))  # fmt: skip

    wall = 70.2 - 30.0
    toward_blue = ((30.0, 23.55), 0.0)  # toward blue goal 1 (47.09, 23.55), its flat facing
    assert reads(3.025, *toward_blue) == pytest.approx(47.09 - 1.8 - 30.0, abs=0.15)
    assert reads(3.327, *toward_blue) == pytest.approx(wall)  # over it, to the wall
    toward_neutral = ((35.0, -23.55), 0.0)  # neutral goal 3 (47.09, -23.55)
    assert reads(5.525, *toward_neutral) == pytest.approx(47.09 - 1.8 - 35.0, abs=0.15)
    assert reads(2.078, *toward_neutral) == pytest.approx(47.09 - 2.808 - 35.0, abs=1e-9)  # stand
    toward_center = ((-12.0, 0.0), 0.0)
    for height in (2.078, 3.025, 3.327, 5.525):
        assert reads(height, *toward_center) < 12.0 - 1.5


def test_a_wall_stacks_cups_are_lost_at_range_where_the_pin_still_reads():
    """Phase 25.6's bench, square to a stack: at 12 in the cups read, their side 2.8 to 2.9 in
    from the wall at the beam's height; at 24 in they're lost, and a beam at the bench's 5.0 in
    reaches the pin in the middle cup, 2.4 in from the wall (2.7 at the six-bar's 5.5), where the
    bench read 2.6, but one under the pin reads the wall. (Over blue goal 2, 3.25 in tall, which
    stands 23.1 in in front of the stack: a beam under its top starts 21 in out.)"""
    arena = Arena.of(load_field(OVERRIDE))

    def from_wall(away: float, height: float) -> float:
        start = in_to_m(np.array([23.55, 70.2 - away]))
        return away - m_to_in(arena.ray(start, math.pi / 2, height=in_to_m(height)))

    cup_center = 70.2 - 68.63
    assert from_wall(12, 5.0) == pytest.approx(cup_center + 1.31, abs=0.01)  # its upper half
    assert from_wall(12, 2.0) == pytest.approx(cup_center + 1.22, abs=0.01)  # its waist
    assert from_wall(24, 5.0) == pytest.approx(2.42, abs=0.01)  # the pin
    assert from_wall(24, 5.525) == pytest.approx(2.72, abs=0.01)
    assert from_wall(21, 2.0) == pytest.approx(0.0, abs=1e-6)  # the wall


def map_places(text: str, array: str) -> list[tuple[float, float]]:
    """The centers of the boxes or crosses of an MCL map's array of lines in configs.hpp (its
    lines in fours for a box, twos for a cross)."""
    body = re.search(rf"{array}\[(\d+)\] = \{{(.*?)\n\}};", text, re.S)
    numbers = [float(v) for v in re.findall(r"-?\d+\.\d+", body.group(2))]
    points = np.array(numbers).reshape(-1, 2)
    per = 8 if array == "alliance_bases" else 4  # (points to an element)
    return [tuple(points[k : k + per].mean(axis=0)) for k in range(0, len(points), per)]


def test_the_code_finds_every_element_it_changes():
    """Each name 1239E's six-bar code on FBLib gives the simulator's setElement (when it takes a
    pin or cup, by its MCL map's index, or scores an alliance base) is an element that changes,
    every part of it, on both Override fields; a pin or cup is the real object nearest the map's,
    and a scored base's pin is on the real goal nearest the map's base."""
    fblib = (FBLIB_PORT / "src" / "custom" / "util_funcs.cpp").read_text(encoding="utf-8")
    said = re.compile(r'set_?[eE]lement\("([^"]+)" \+ std::to_string\(index\)')
    assert set(said.findall(fblib)) == {"pin or cup ", "scored alliance base "}
    # (the program's own calls, besides FBLib's: none but these two)
    own = [p for p in (FBLIB_PORT / "src").rglob("*.cpp") if "FBLib" not in p.parts]
    calls = [line for p in own for line in p.read_text(errors="replace").splitlines()
             if "simulator::setElement(" in line]  # fmt: skip
    assert len(calls) == 2
    configs = (FBLIB_PORT / "include" / "custom" / "configs.hpp").read_text(encoding="utf-8")
    pins, bases = map_places(configs, "pins_and_cups"), map_places(configs, "alliance_bases")
    assert len(pins) == 12 and len(bases) == 4
    auton = (FBLIB_PORT / "src" / "auton.cpp").read_text(encoding="utf-8")
    used = {int(i) for i in re.findall(r"setPinAndCupDisability\((\d+),", auton)}
    scored = {int(i) for i in re.findall(r"setAllianceBaseScored\((\d+),", auton)}
    assert used <= set(range(12)) and scored <= set(range(4)) and used and scored
    names = [f"pin or cup {i}" for i in range(12)] + [f"scored alliance base {i}" for i in range(4)]
    for path in (OVERRIDE, SKILLS):
        field = load_field(path)
        for name in names:
            found = parts(field, name)
            assert found and all(o.changes for o in found), (path.name, name)
    override = load_field(OVERRIDE)
    real = {o.pos_in for o in override.obstacles if o.name.startswith("pin or cup")}
    cups = {
        o.pos_in
        for o in override.obstacles
        if o.name.startswith("pin or cup") and o.shape == "circle" and o.bottom_in == 0
    }
    for i, place in enumerate(pins):
        nearest = min(cups, key=lambda at: math.dist(at, place))
        assert nearest in {o.pos_in for o in parts(override, f"pin or cup {i}")}
        assert math.dist(nearest, place) < 1.0
    assert len(real) > 12  # (the clusters' lying pins have places of their own)
    goals = {name: at for name, at in GOALS.items() if "red" in name or "blue" in name}
    for i, place in enumerate(bases):
        nearest = min(goals.values(), key=lambda at: math.dist(at, place))
        assert {o.pos_in for o in parts(override, f"scored alliance base {i}")} == {nearest}


def test_the_six_bar_on_fblib_runs_on_the_override_field():
    """Its saved runs: L_5P, R_5P, L_4P_E, driver and the replay of an MCL log on the Override
    field, Skills on its Skills twin, on the robot as its CAD has it: Skills with both lift
    motors, the others as it plays a match, with lift motor 20 unplugged."""
    from vexsim.app.launch import read_configurations

    saved = {c.name: c for c in read_configurations(ROOT)}
    six_bar = {name: c for name, c in saved.items() if "1239E six-bar" in name}
    fblib = "1239E six-bar on FBLib"
    for run in ("L_5P", "R_5P", "L_4P_E", "driver", "replay an MCL log"):
        assert six_bar[f"{fblib}: {run}"].field == "examples/fields/v5rc_override.yaml", run
    assert six_bar[f"{fblib}: Skills"].field == "examples/fields/v5rc_override_skills.yaml"
    assert len(six_bar) == 6
    robots = {name: c.robot for name, c in six_bar.items()}
    assert robots.pop(f"{fblib}: Skills") == "examples/robots/1239e_six_bar_cad.yaml"
    assert set(robots.values()) == {"examples/robots/1239e_six_bar_cad_match.yaml"}
