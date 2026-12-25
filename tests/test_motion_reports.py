"""The motions robot code reports (vexsim::motion_started and motion_ended), against where
the robot really was; how the autonomous period ended; the perimeter check."""

import json
import math
from pathlib import Path

import pytest

from tests.test_bridge import ROBOT, TEST_PROJECT
from vexsim.algorithms.localization.base import Pose
from vexsim.api import delay
from vexsim.bridge.program import CppProgram
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.runtime.motions import (
    GAVE_UP,
    PASSED,
    SETTLED,
    TOUCHING_IN,
    MotionLog,
    Target,
    motion_lines,
    perimeter_gap_in,
    period_line,
)
from vexsim.runtime.simulation import Simulation

FIELD = Path(__file__).parent.parent / "examples" / "fields" / "v5rc_empty.yaml"


@pytest.fixture(scope="module")
def reported(build):
    """The test program's five motions, run as an autonomous."""
    program = CppProgram(build(TEST_PROJECT).executable, env={"VEXSIM_TEST": "motions"})
    sim = Simulation(load_robot(ROBOT), program=program, field=load_field(FIELD), echo=None)
    sim.start("autonomous")
    try:
        assert sim.run_until_finished(20)
    finally:
        sim.close()
    return sim


def test_each_motion_is_judged_against_where_the_robot_really_was(reported):
    rows = reported.motions.rows()
    assert [row["number"] for row in rows] == [1, 2, 3, 4, 5]
    assert [row["label"] for row in rows] == [
        "drive (12, 0)", "drive (24, 0)", "turn 180°", "drive (30, 0)",
        "turn to face (0, 24), 180° off",
    ]  # fmt: skip
    assert [row["end"] for row in rows] == [SETTLED, SETTLED, GAVE_UP, PASSED, None]
    assert [row["result"] for row in rows] == ["settled", "settled", "timeout", "passed", None]
    first = rows[0]
    # the code's position is an inch ahead of the truth: it stops an inch short and thinks
    # it's past, and what it believes and what is true differ by no more than that inch
    # (give or take what the tracking wheel itself is off by)
    assert first["localization_in"] == pytest.approx(1.0, abs=0.15)
    ahead = first["estimate"][0] - first["pose"][0]
    assert ahead == pytest.approx(first["localization_in"], abs=0.01)
    assert abs(first["error_in"] - first["believed_in"]) <= first["localization_in"] + 1e-6
    assert first["error_in"] == pytest.approx(abs(first["pose"][0] - 12.0), abs=1e-3)
    assert first["exit_speed_in_s"] < 0.5 and not first["moving"] and not first["missed"]
    assert first["duration_s"] == pytest.approx(first["ended_s"] - first["started_s"], abs=1e-3)
    assert first["phase"] == "autonomous" and first["started_s"] == pytest.approx(0.0, abs=0.01)


def test_settled_while_moving_and_outside_its_tolerance_are_flagged(reported):
    second, third, fourth, last = reported.motions.rows()[1:]
    assert second["exit_speed_in_s"] > 10 and second["moving"]  # called settled at speed
    assert second["error_in"] > 0.25 and second["missed"]  # and an inch short of (24, 0)
    assert third["error_deg"] == pytest.approx(90.0, abs=1.0) and third["error_in"] is None
    assert not third["moving"] and not third["missed"]  # it gave up: it claims nothing
    assert fourth["end"] == PASSED and not fourth["moving"]  # passing through isn't settling
    assert last["ended_s"] is None and last["error_deg"] is None and last["pose"] is None


def test_the_period_says_how_autonomous_ended(reported):
    period = reported.motions.autonomous.row()
    true = Pose.from_si(reported.robot.pose)
    assert period["name"] == "autonomous" and not period["cut"] and not period["overran"]
    assert period["seconds"] == pytest.approx(reported.world.time, abs=0.02)
    # 15 in long, facing +x: its front is 7.5 in ahead of its center
    half = load_field(FIELD).size_in[0] / 2
    assert period["perimeter_gap_in"] == pytest.approx(half - true.x - 7.5, abs=0.3)
    assert period["perimeter_clear"]
    text = period_line(period)
    assert text.startswith("autonomous took") and "clear of the perimeter" in text


def test_the_table_reads(reported):
    lines = motion_lines(reported.motions.rows())
    assert len(lines) == 6 and "how it ended" in lines[0] and "really off" in lines[0]
    assert "drive (24, 0)" in lines[2] and "called settled while moving" in lines[2]
    assert "outside its tolerance" in lines[2]
    assert "still going" in lines[5]
    assert motion_lines([]) == []


def test_a_run_prints_them_and_writes_them(tmp_path, capsys, in_cache, monkeypatch):
    out = tmp_path / "motions.json"
    with in_cache():
        monkeypatch.setenv("VEXSIM_TEST", "motions")
        code = main(
            ["run", str(ROBOT), "--program", str(TEST_PROJECT), "--field", str(FIELD),
             "--headless", "--motions", str(out)]
        )  # fmt: skip
    printed = capsys.readouterr().out
    assert code == 0
    assert "the motions the robot code reported (5), each against its own target:" in printed
    assert "autonomous took" in printed and "from the nearest wall" in printed
    data = json.loads(out.read_text())
    assert len(data["motions"]) == 5 and data["motions"][1]["moving"]
    assert [p["name"] for p in data["periods"]] == ["initialize", "autonomous"]


def test_targets():
    at = Pose(10.0, 0.0, 0.0)  # facing +x: LemLib's theta 90
    assert Target(x=13, y=4).distance(at) == pytest.approx(5.0)
    assert Target(x=13, y=4).turn(at) is None
    assert Target(theta=80).turn(at) == pytest.approx(10.0)
    assert Target(theta=350).turn(Pose(0, 0, 80.0)) == pytest.approx(20.0)  # theta 10
    assert Target(x=20, y=0, facing=True).turn(at) == pytest.approx(0.0)
    assert Target(x=20, y=0, theta=180, facing=True).turn(at) == pytest.approx(180.0)
    assert Target(x=20, y=0, facing=True).distance(at) is None  # nowhere to be
    assert Target(x=10, y=10, facing=True).turn(at) == pytest.approx(90.0)
    assert Target().label() == "" and Target(x=1, y=2, theta=90).label() == "(1, 2) at 90°"


def test_events_that_do_not_read_are_left_out():
    sim = Simulation(load_robot(ROBOT), echo=None)
    log: MotionLog = sim.motions
    for event in ("", "start", "start x 0 1 2 3 4 5 name", "end 9 0 settled", "end x", "jump 1"):
        log.read(event)
    assert log.motions == []
    log.read("start 7 0 12 nan nan nan nan drive")  # no y: no position to reach
    log.read("end 7 2 gave up at once")
    (row,) = log.rows()
    assert row["label"] == "drive" and row["result"] == "gave up at once" and row["end"] == GAVE_UP
    assert row["error_in"] is None and math.isfinite(row["duration_s"])


def drive_forward(bot):
    while True:
        bot.chassis.tank(100, 100)
        yield delay(10)


class Forward:
    autonomous = staticmethod(drive_forward)


def test_resting_flush_reads_touching_and_a_hair_away_clear():
    """The win point's perimeter check: a robot against a wall touches it, however it got
    there, and one 0.05 in away doesn't."""
    config, field = load_robot(ROBOT), load_field(FIELD)
    half = field.size_in[0] / 2
    flush = Simulation(config, field=field, start=Pose(half - 7.5, 0, 0), echo=None)
    assert perimeter_gap_in(flush) == pytest.approx(0.0, abs=1e-6)
    away = Simulation(config, field=field, start=Pose(half - 7.5 - 0.05, 0, 0), echo=None)
    assert perimeter_gap_in(away) == pytest.approx(0.05, abs=1e-6)
    assert 0.05 > TOUCHING_IN
    turned = Simulation(config, field=field, start=Pose(0, 0, 45), echo=None)
    assert perimeter_gap_in(turned) == pytest.approx(half - 7.5 * math.sqrt(2), abs=1e-6)
    # driven into the wall and left pushing against it for the rest of the period
    near = Pose(half - 20, 0, 0)
    driven = Simulation(config, program=Forward, field=field, start=near, echo=None)
    driven.start("autonomous", autonomous_limit_s=3.0)
    driven.run_for(6.0)  # (2 s of calibration first)
    period = driven.motions.autonomous.row()
    assert period["cut"] and period["seconds"] == pytest.approx(3.0, abs=0.01)
    assert period["perimeter_gap_in"] <= TOUCHING_IN and not period["perimeter_clear"]
    assert "touching the perimeter" in period_line(period)


def test_the_periods_line_has_the_15_s_check_the_line_crossed_and_what_it_touched():
    """``vexsim run --headless`` and the app's Motions tab left these to the JSON."""
    from types import SimpleNamespace

    from vexsim.config.field import FieldConfig

    elements = [
        {"type": "autonomous_line", "pos_in": (10, 0)},
        {"type": "obstacle", "name": "red goal", "shape": "rect", "pos_in": (18, 0),
         "size_in": (2, 30)},
    ]  # fmt: skip

    def drive(volts):
        def autonomous(bot):
            bot.chassis.tank(volts, volts)
            for _ in range(100):
                yield
            bot.chassis.stop()

        program = SimpleNamespace(autonomous=autonomous)
        field = FieldConfig(elements=elements)
        sim = Simulation(load_robot(ROBOT), program=program, field=field, echo=None)
        sim.start("autonomous")
        assert sim.run_until_finished(6)
        return sim

    sim = drive(100)
    line = period_line(sim.motions.autonomous.row())
    assert line.endswith("; it crossed the autonomous line; it touched red goal")
    assert "15 s in" not in line  # (it ended before; nobody watched it that long)
    sim.motions.observe_awp(30)
    gap = sim.motions.autonomous.awp_gap_in
    expected = f"; 15 s in it was {gap:.2f} in from the nearest wall (clear of the perimeter); it"
    assert expected in period_line(sim.motions.autonomous.row())
    still = period_line(drive(0).motions.autonomous.row())
    assert still.endswith("; it didn't cross the autonomous line")
    # judged at 15 s already: said once
    row = {**sim.motions.autonomous.row(), "at_s": 15.0}
    assert "15 s in" not in period_line(row)


def test_a_routine_that_runs_past_its_time_is_measured_when_the_time_is_up():
    """Without field control a routine may run past 15 s: where the robot was at 15 s is
    what the period's end counts, not where it stopped later."""

    def late(bot):
        yield delay(15500)
        while True:
            bot.chassis.tank(100, 100)
            yield delay(10)

    class Late:
        autonomous = staticmethod(late)

    field = load_field(FIELD)
    half = field.size_in[0] / 2
    sim = Simulation(load_robot(ROBOT), program=Late, field=field, start=Pose(40, 0, 0), echo=None)
    sim.start("autonomous")
    sim.run_for(21.0)
    period = sim.motions.autonomous
    assert period.ended is None and period.at_limit is not None  # still going
    assert period.at_limit.time_s == pytest.approx(period.started_s + 15.0, abs=0.002)
    row = period.row()
    assert row["overran"] and row["seconds"] is None
    assert row["perimeter_gap_in"] == pytest.approx(half - 47.5, abs=0.05)  # it hadn't moved yet
    assert row["perimeter_clear"]
    assert perimeter_gap_in(sim) <= TOUCHING_IN  # though by now it's against the wall
