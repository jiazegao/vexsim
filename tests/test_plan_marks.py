"""The marks of the plan's phases 18 to 25, and what runs them again (plan_marks.py)."""

import re

import pytest

from tests.conftest import ROOT
from vexsim.bench.compare import read_run
from vexsim.bench.scenario import load_scenario

SCENARIOS = ROOT / "examples" / "scenarios"


@pytest.fixture(scope="module")
def script():
    """The script, with those beside it that it uses."""
    with pytest.MonkeyPatch.context() as patch:
        patch.syspath_prepend(ROOT / "examples" / "scripts")
        import plan_marks

        yield plan_marks


def test_every_mark_of_the_plan_is_listed_with_what_checks_it(script):
    plan = (ROOT / "PLAN.md").read_text(encoding="utf-8")
    marks = re.findall(r"^\| ((?:1[89]|2[0-5])\.\d+) \|", plan, re.MULTILINE)
    assert len(marks) > 30 and script.numbers() == marks
    named = [where for checks in script.CHECKED.values() for _, where in checks]
    tests = [where.split("::") for where in named if "::" in where]
    assert len(tests) > 40
    for file, name in tests:
        assert f"\ndef {name}(" in (ROOT / "tests" / file).read_text(encoding="utf-8"), name
    for file in (word.strip(",") for where in named for word in where.split()):
        if file.endswith(".py"):
            assert (ROOT / "examples" / "scripts" / file).is_file(), file


def test_the_s_curves_variants_are_the_same_trials_but_for_what_they_change(script, tmp_path):
    script.write_variants(tmp_path)
    original = load_scenario(SCENARIOS / "s_curve.yaml")
    said = {"name", "description", "robot", "localizers", "controllers"}
    changed = {
        "ideal": {"disturbances", "noise", "randomize"},
        "shoved": set(),
        "turning_limits": set(),
        "halves": {"disturbances", "task"},
        "halves_shoved": {"task"},
    }
    for name in script.VARIANTS:
        made = load_scenario(tmp_path / f"s_curve_{name}.yaml")
        ours, theirs = (s.scenario.model_dump(exclude=said) for s in (made, original))
        differ = {key for key in ours if ours[key] != theirs[key]}
        assert differ == changed.get(name, {"disturbances"}), name
        assert made.path(made.scenario.robot) == original.path(original.scenario.robot)
        # what they share, they share: the battery and the friction, on ideal sensors too
        randomize = made.scenario.randomize
        assert randomize.battery_soc and randomize.params == original.scenario.randomize.params
    # the plan's time that a settle is measured against is this path's
    path = script.exported_motions
    assert original.scenario.task.waypoints == (path.START, *path.PATHS["S-curve"])


@pytest.mark.parametrize("copy", ["s_curve_caps", "s_curve_gain_sweep"])
def test_the_scenarios_copied_from_the_s_curve_still_are(copy):
    """The files under examples/ are whole, so the app opens them; what they don't mean to change
    has to be changed in each."""
    ours, theirs = (load_scenario(SCENARIOS / f"{n}.yaml").scenario for n in (copy, "s_curve"))
    means = {"s_curve_caps": {"assume"}, "s_curve_gain_sweep": {"localizers", "controllers"}}
    omit = {"name", "description"} | means[copy]
    assert ours.model_dump(exclude=omit) == theirs.model_dump(exclude=omit)
    if copy == "s_curve_caps":
        assert ours.controllers == theirs.controllers


def test_a_mark_runs_again_and_keeps_its_trials(script, tmp_path, in_cache, capsys):
    with in_cache():
        script.main(["24.3", "--seeds", "2", "--workers", "2", "--out", str(tmp_path / "before")])
    said = capsys.readouterr().out
    assert said.startswith("24.3  two halves chained are 0.3 s quicker")
    assert re.search(r"\n      (met|NOT MET): clean: 0\.\d+ s saved", said)
    assert re.search(r"\n1 marks in \d+ s: 1 (met|NOT MET)\n$", said)
    # as `vexsim bench` keeps them, to compare the next ones with
    kept = read_run(tmp_path / "before" / "halves")
    assert [c for _, c in kept.combinations()] == ["a stop between", "on"] and kept.task
    runs = script.Runs(tmp_path, range(2), 1, None, tmp_path / "before")
    assert [row["seed"] for row in runs.before("halves", "on")] == ["0", "1"]


def test_a_mark_nothing_measures_says_where_to_look(script, capsys):
    with pytest.raises(SystemExit):
        script.main(["21.1"])
    assert "nothing here measures 21.1: --list says what checks it" in capsys.readouterr().err
