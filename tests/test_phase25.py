"""Regression checks for the Phase 25 log experiments (docs/mcl-replay.md), on made-up logs."""

import math

import numpy as np
import pytest

from examples.scripts import mcl_inputs, mcl_motion, mcl_sensors
from examples.scripts.mcl_motion import (
    MOUNTS,
    SENSOR_LAG_S,
    drive_as_logged,
    sideways,
    slide,
    where,
)
from tests.conftest import as_drawn
from vexsim.config import load_robot
from vexsim.config.field import FieldConfig
from vexsim.mcllog import STATS, MclLog, Update
from vexsim.physics.params import resolve_params
from vexsim.physics.robot import Robot

HALF = 70.2
FLOOR = FieldConfig(size_in=(400, 400))


def a_log(path, travel, *, half=HALF, gain=1.0, estimate=None, readings=None, **stats):
    """A log of a robot that was at ``path`` (x, y, heading an update, 30 ms apart) while its wheel
    said ``travel``: its sensors see the walls ``half`` in from the center and nothing else, from
    where it was SENSOR_LAG_S before."""
    updates = []
    then = np.arange(len(path)) - SENSOR_LAG_S / 0.03
    seen_from = [np.interp(then, np.arange(len(path)), v) for v in zip(*path, strict=True)]
    for k, (ax, ay, ah) in enumerate(path):
        x, y, heading = (v[k] for v in seen_from)
        ex, ey, eh = (ax, ay, ah) if estimate is None else estimate[k]
        c, s = math.cos(heading), math.sin(heading)
        lines = []
        for i, (forward, left, points) in enumerate(MOUNTS):
            px, py = x + c * forward - s * left, y + s * forward + c * left
            dx, dy = math.cos(heading + points), math.sin(heading + points)
            to = min((math.copysign(half, d) - p) / d for d, p in ((dx, px), (dy, py)) if d)
            mm = to * 25.4 * gain
            mm = mm if mm <= 2500 else 9999
            line = [mm, px + ex - x, py + ey - y, eh + points, 63 if mm < 9999 else 0, 90, 0,
                    0 if mm <= 2000 else 2]  # fmt: skip
            if readings is not None:
                line = readings(k, i, line)
            lines.append(tuple(map(float, line)))
        values = [0.0] * len(STATS)
        values[STATS.index("d_vert")] = travel[k] - travel[k - 1] if k else 0.0
        values[STATS.index("imu_theta")] = ah
        for name, value in stats.items():
            values[STATS.index(name)] = value(k) if callable(value) else value
        updates.append(
            Update(5 + 0.03 * k, tuple(r[:4] for r in lines), (), (ex, ey, eh), (0, 0),
                   tuple(lines), tuple(values))
        )  # fmt: skip
    return MclLog("made up", updates)


def a_backing_turn(slid_in):
    """45 in backward from the right wall toward the center, turning 60 degrees, and ``slid_in``
    to the robot's left on the way: the path, and the wheel's travel, which doesn't see that."""
    t = np.arange(180) * 0.03
    part = np.clip((t - 1.2) / 1.4, 0, 1)
    part = part * part * (3 - 2 * part)
    travel, heading, slid = -45 * part, math.radians(-60) * part, slid_in * part
    middle = 0.5 * (heading[1:] + heading[:-1])
    x = np.diff(travel) * np.cos(middle) - np.diff(slid) * np.sin(middle)
    y = np.diff(travel) * np.sin(middle) + np.diff(slid) * np.cos(middle)
    x, y = 45 + np.r_[0, np.cumsum(x)], np.r_[0, np.cumsum(y)]
    return list(zip(x, y, heading, strict=True)), travel


@pytest.mark.parametrize("slid", [0.0, -6.0, 6.0])
def test_the_walls_give_the_slide_that_the_wheel_misses(slid):
    path, travel = a_backing_turn(slid)
    # the estimate stays behind, as MCL's did: only its start counts
    log = a_log(path, travel, estimate=[path[0]] * len(path))
    found = where(log)
    assert found["travel"][-1] == pytest.approx(-45)
    assert sideways(found, 20, len(path) - 20) == pytest.approx(slid, abs=0.9)
    end = found["dead_x"][-1] + found["slid_x"][-1], found["dead_y"][-1] + found["slid_y"][-1]
    assert end == pytest.approx(path[-1][:2], abs=1.2)


def test_a_wider_field_looks_like_a_slide_until_it_is_told():
    """What the logs' open question does to the inference: a field 3.3 in wider than the map."""
    path, travel = a_backing_turn(0.0)
    log = a_log(path, travel, half=71.85)
    swing = dict(at_s=1.9, window=(-0.9, 1.5))
    assert abs(slide(log, swing)[1]) > 0.5
    assert slide(log, swing, half=71.85)[1] == pytest.approx(0.0, abs=0.3)
    # and sensors that read long by as much
    log = a_log(path, travel, gain=71.85 / HALF)
    assert slide(log, swing, gain=71.85 / HALF)[1] == pytest.approx(0.0, abs=0.3)


def test_an_openings_clock_starts_where_it_has_turned():
    """The same turn, begun late in one log, reads the same at each time after it began."""
    found = []
    for wait in (0.6, 1.5):
        t = np.arange(160) * 0.03
        part = np.clip((t - wait) / 1.0, 0, 1)
        path = [(60.0, 0.0, math.radians(-120) * p) for p in part]
        found.append(mcl_motion.logged_opening(a_log(path, -17 * part)))
    assert found[0]["deg_1000"] > 100 and found[0]["back_in_500"] > 5
    for name in ("deg_250", "deg_500", "deg_750", "back_in_500"):
        assert found[0][name] == pytest.approx(found[1][name], abs=1.0), name
    still = a_log([(60.0, 0.0, 0.0)] * 60, [0.0] * 60)
    assert mcl_motion.logged_opening(still) is None
    # a simulated robot too heavy for its drive to turn has no such moment either
    robot = load_robot(mcl_inputs.CAD_ROBOT)
    robot = robot.model_copy(
        update={"sensors": tuple(s for s in robot.sensors if s.type != "distance")}
    )
    stuck = mcl_motion.opening(mcl_motion.with_drive(robot, lateral_mu=0.9, mass_kg=30.0), FLOOR)
    assert math.isnan(stuck["deg_1000"])
    turned = mcl_motion.opening(mcl_motion.with_drive(robot, lateral_mu=0.45), FLOOR)
    assert turned["deg_250"] == pytest.approx(13, abs=3) and turned["deg_1000"] > 100


def test_swings_are_the_hard_ones_and_not_the_opening():
    path, travel = a_backing_turn(0.0)
    (swing,) = mcl_motion.swings(a_log(path, travel))
    assert swing["kind"] == "fast" and swing["at_s"] == pytest.approx(1.9, abs=0.1)
    assert swing["speed"] < -45 and swing["turned"] == pytest.approx(60, abs=3)
    path, travel = a_backing_turn(0.0)
    slow = a_log(path, 0.5 * travel)
    assert mcl_motion.swings(slow) == []


def test_the_simulated_robot_does_as_the_wheel_and_imu_say_and_slides_by_its_grip():
    """Driven by a log's wheel and heading alone, the robot follows both; its slide is its own,
    and a robot with less grip slides further."""
    path, travel = a_backing_turn(-30.0)  # (a slide its log doesn't give: it mustn't follow that)
    log = a_log(path, travel)
    robot = load_robot(mcl_inputs.CAD_ROBOT)
    robot = robot.model_copy(
        update={"sensors": tuple(s for s in robot.sensors if s.type != "distance")}
    )
    slid = {}
    for mu in (0.05, 0.45):
        run = drive_as_logged(log, mcl_motion.with_drive(robot, lateral_mu=mu))
        assert run["wheel_error_in"] < 2.0 and run["heading_error_deg"] < 6.0
        slid[mu] = sideways(run, 0, len(run["t"]) - 1)
    assert -10 < slid[0.45] < -1  # outward: backing, it turns to its right
    assert slid[0.05] < slid[0.45] - 2


def test_the_middle_wheels_carry_less_the_higher_they_are():
    """A hundredth of an inch is a third of what they carry: the logs' slides are looked for with
    them level, a little up, and gone."""
    robot = as_drawn(load_robot(mcl_inputs.CAD_ROBOT))
    carried = {}
    for up in (0.0, 0.01, 0.02, None):
        config = mcl_motion.with_middle(robot, up)
        assert set(config.drivetrain.gearing["left"].wheels) <= {
            w.name for w in config.drivetrain.wheels
        }
        body = Robot(config, params=resolve_params(config.overrides), pose=(0.0, 0.0, 0.0))
        for _ in range(20):
            body.advance(0.001)
        middle = [abs(w.pos_in[0]) < 1 for w in config.drivetrain.wheels]
        carried[up] = float(np.sum(body.contacts.normal[middle]) / np.sum(body.contacts.normal))
    assert carried == pytest.approx({0.0: 0.33, 0.01: 0.22, 0.02: 0.11, None: 0.0}, abs=0.01)


def test_a_robot_fits_the_logs_by_how_near_its_opening_and_its_swings_are():
    keys = [f"{name}_{ms}" for name in mcl_motion.OFF_BY for ms in (250, 500, 750, 1000)]
    began = [dict.fromkeys(keys, at) for at in (9.0, 10.0, 12.0)]
    swung = [
        {"kind": kind, "outward": outward, "map_left_in": outward * slid}
        for kind in ("fast", "tight")
        for outward, slid in ((1, 2.0), (-1, 3.0), (1, 4.0))
    ]
    logs = mcl_motion.from_logs(began, swung, "map")
    assert logs["deg_250"] == 10 and logs["fast"] == pytest.approx((3.0, 1 / math.sqrt(3)))
    robot = {**dict.fromkeys(keys, 10.0), "fast": 3.0, "tight": 3.0}
    assert mcl_motion.misfit(robot, logs) == (0, 0)
    turned = {**robot, **{f"deg_{ms}": 16.0 for ms in (250, 500, 750)}, "deg_1000": 18.0}
    assert mcl_motion.misfit(turned, logs) == pytest.approx((4 / 3, 0))  # as far off as may be
    slid = {**robot, "tight": 3.0 + 2 / math.sqrt(3)}
    assert mcl_motion.misfit(slid, logs) == pytest.approx((0, 4))


# --- the sensors by the logs' own rules -------------------------------------------------------


def _ruled(k, i, line):
    """A log whose code refused what the rules refuse: a low confidence, and out of range."""
    if i == 2 and k % 2:
        line[4], line[7] = 12, 3
    if i == 0 and k % 3 == 0:
        line[0], line[4], line[7] = 9999, 0, 2
    return line


def test_the_logs_rules_give_its_flags_back():
    path = [(20 + 0.1 * k, 5.0, 0.1) for k in range(40)]
    log = a_log(path, [0.1 * k for k in range(40)], readings=_ruled)
    readings = mcl_sensors.Readings(log)
    judge, expected, _ = mcl_sensors.rules(readings, 128)
    assert (judge(readings.mm, readings.confidence) == readings.status).all()
    # a left route of 11/30's: the beams over the middle of the field cross its lines
    judge, _, _ = mcl_sensors.rules(readings, 163)
    status = judge(np.full_like(readings.mm, 900), np.full_like(readings.mm, 63))
    assert (status[:, 1] == 4).all() and not (status[:, 0] == 4).any()
    # steep: the left sensor meets the right wall 65 degrees off square
    steep = a_log([(60.0, -20.0, math.radians(-25))] * 3, [0.0] * 3)
    judge, _, target = mcl_sensors.rules(mcl_sensors.Readings(steep), 128)
    assert judge(np.full((3, 6), 900.0), np.full((3, 6), 63.0))[0, 2] == 5


def _field(*names):
    return FieldConfig(
        size_in=(2 * HALF, 2 * HALF),
        elements=[
            dict(type="obstacle", name=name, pos_in=at, shape="circle", diameter_in=4,
                 solid=False, changes=name.startswith("pin"))
            for name, at in names
        ],
    )  # fmt: skip


def test_elements_are_hidden_past_where_the_logs_read_them():
    """The model's own sensor, along a log's path: it reads a pin 40 in off as the historical field
    has it, the wall behind it as the logs have it, and the pin again from near; and it reads
    nothing of a pin the log's code said was gone."""
    robot = load_robot(mcl_inputs.CAD_ROBOT)
    field = _field(("pin or cup 0", (40.0, 6.5)), ("alliance base 1", (0.0, 30.0)))
    logged = mcl_inputs.as_logged_field(field)

    def front(x, fld, **stats):
        log = a_log([(x, 0.0, 0.0)] * 20, [0.0] * 20, **stats)
        return np.median(mcl_sensors.modeled(mcl_sensors.Readings(log), robot, fld)[0][:, 0]) / 25.4

    far, near = 40 - 2 - 2.75 - 40, 40 - 2 - 2.75 - 20
    assert front(far, field) == pytest.approx(40, abs=4)
    assert front(far, logged) == pytest.approx(HALF - far - 2.75, abs=7)
    assert front(near, logged) == pytest.approx(20, abs=2)
    assert front(near, logged, pins_off=1) == pytest.approx(HALF - near - 2.75, abs=5)
    # an alliance base with nothing on it is seen by none, and the side sensors pass under a pin
    beam = {e.name: e for e in logged.elements}
    assert beam["alliance base 1"].seen_within_in < 1
    assert beam["pin or cup 0"].bottom_in > 2.08


def test_the_loaders_go_unread_on_the_day_the_logs_say():
    field = _field(("match loader 1", (68.0, 58.75)))
    seen = [mcl_inputs.as_logged_field(field, n).elements[0].seen_within_in for n in (128, 163)]
    assert seen == [0.5, None]


def test_the_robot_as_logged_keeps_its_sensors_places_and_takes_the_cads_wheels():
    """The CAD's wheels and body, at the size and mass that the friction was fitted at: that file
    holds what has been measured on the robot since."""
    robot = load_robot(mcl_inputs.ROOT / "examples" / "robots" / "full_omni_6m.yaml")
    cad = load_robot(mcl_inputs.CAD_ROBOT)
    historical = robot.model_copy(update={"sensors": cad.sensors, "overrides": {}})
    logged = mcl_inputs.as_logged_robot(historical)
    drawn = as_drawn(cad)
    assert logged.drivetrain == drawn.drivetrain and logged.body == drawn.body
    assert logged.overrides["wheel.omni.lateral_mu"] == mcl_inputs.ROLLER_MU
    for before, after in zip(cad.sensors, logged.sensors, strict=True):
        if before.type == "distance":
            assert after.pos_in == before.pos_in and after.height_in == before.height_in
            assert after.scale == mcl_inputs.SENSOR_GAIN and after.offset_in == 0
        else:
            assert after == before


def test_the_robot_as_logged_opens_as_the_document_says():
    """docs/mcl-replay.md's row "As logged". (The historical robot and field, which aren't here,
    have only sensors and what the robot drives over besides.)"""
    robot = mcl_inputs.as_logged_robot(as_drawn(load_robot(mcl_inputs.CAD_ROBOT)))
    robot = robot.model_copy(
        update={"sensors": tuple(s for s in robot.sensors if s.type != "distance")}
    )
    found = mcl_motion.opening(robot, mcl_inputs.solid_bases(_field()))
    turned, slid = ([found[f"{k}_{ms}"] for ms in (250, 500, 750, 1000)] for k in ("deg", "x_in"))
    assert turned == pytest.approx([12, 59, 94, 94], abs=1.5)
    assert slid == pytest.approx([0, -0.6, -3.8, -3.8], abs=0.3)


# --- a replay as the log's own code ran -------------------------------------------------------


def _with_a_claw(k, i, line):
    if i == 1 and 20 <= k < 40:
        line[0], line[4], line[7] = 90, 10, 0  # the claw, 90 mm behind it
    return line


def _pins(k):
    return 0b1000 if k >= 30 else 0


def test_a_replay_is_given_what_its_log_had():
    path = [(20.0, 5.0, 0.0)] * 60
    log = a_log(path, [0.0] * 60, readings=_with_a_claw, pins_off=_pins,
                bases_scored=lambda k: 4 * (k >= 45))  # fmt: skip
    assert mcl_inputs.element_changes(log) == [(0, 0, 0), (0.9, 8, 0), (1.35, 8, 4)]
    blocked = mcl_inputs.blocked_readings(log, 128)
    assert blocked[21] == [None] * 20 + [90.0] * 20 + [None] * 20
    assert blocked[2] == [None] * 60
    settings = mcl_inputs.replay_settings(log, 128)
    assert settings["FBLIB_MCL_PARTICLES"] == "1024"
    assert settings["FBLIB_REPLAY_ELEMENTS"] == "0.0:0:0 0.9:8:0 1.35:8:4"
    assert settings["FBLIB_REPLAY_DISABLED"] == ""
    assert "FBLIB_MCL_PARTICLES" not in mcl_inputs.replay_settings(log, 1001)

    def without_the_back(k, i, line):
        return line[:7] + [1] if i == 1 else line

    log = a_log(path, [0.0] * 60, readings=without_the_back)
    assert mcl_inputs.replay_settings(log, 1001)["FBLIB_REPLAY_DISABLED"] == "1"


def test_the_replays_program_takes_the_logs_pins_away(build, tmp_path):
    """The program's copy for replays, run along a made-up log: its filter and the field lose the
    pin when the log's code said so, the back sensor's claw reads as it did and is used, as the
    logs' code did, and the program it's copied from stays as it is. The filter has its sensors
    where the robot has them, which is where the logs' code had them."""
    from examples.scripts.paired_mcl import replay

    source = (mcl_inputs.PROGRAM / "src" / "main.cpp").read_text(encoding="utf-8")
    exe = build(mcl_inputs.replay_program(tmp_path)).executable
    assert (mcl_inputs.PROGRAM / "src" / "main.cpp").read_text(encoding="utf-8") == source
    log = a_log(
        [(20.0, 5.0, 0.0)] * 60, [0.0] * 60, readings=_with_a_claw, pins_off=_pins
    )  # fmt: skip
    card = tmp_path / "card"
    field = _field(("pin or cup 3", (30.0, 30.0)))
    robot = as_drawn(load_robot(mcl_inputs.CAD_ROBOT))
    sim, follower = replay(log, robot, field, 1, card, str(exe), "on", 128)
    assert follower.done
    written = MclLog.read(next(card.glob("mcl_log*")))
    pins = [(u.t, int(u.stat("pins_off"))) for u in written.updates]
    assert {p for t, p in pins if t < 0.6} == {0} and {p for t, p in pins if t > 1.2} == {8}
    assert sim.arena.off_field() == ["pin or cup 3"]
    claw = [u.readings[1] for u in written.updates if 0.75 < u.t < 1.0]
    assert claw and all(r[0] == pytest.approx(90, abs=30) and r[7] == 0 for r in claw)
    assert written.updates[-1].stat("valid_particles") <= 1024
    x, y, heading = written.updates[-1].estimate
    places = {s.port: (*s.pos_in, s.heading_deg) for s in robot.sensors if s.type == "distance"}
    for port, mount, ray in zip(
        mcl_sensors.PORTS, MOUNTS, written.updates[-1].readings, strict=True
    ):
        dx, dy, points = ray[1] - x, ray[2] - y, ray[3] - heading
        c, s = math.cos(heading), math.sin(heading)
        assert (c * dx + s * dy, c * dy - s * dx) == pytest.approx(mount[:2], abs=0.02), port
        assert math.cos(points - mount[2]) == pytest.approx(1, abs=1e-4), port
        assert places[port][:2] == pytest.approx(mount[:2], abs=0.001), port
        assert math.cos(math.radians(places[port][2]) - mount[2]) == pytest.approx(1), port


@pytest.mark.parametrize("gone", [".sensorMounts", ".nearCuts"])
def test_a_program_a_replay_cant_correct_is_refused(gone, tmp_path, monkeypatch):
    team = tmp_path / "team"
    for file in ("src/main.cpp", "include/custom/configs.hpp"):
        (team / file).parent.mkdir(parents=True)
        text = (mcl_inputs.PROGRAM / file).read_text(encoding="utf-8")
        (team / file).write_text(text.replace(gone, ".renamed"), encoding="utf-8")
    monkeypatch.setattr(mcl_inputs, "PROGRAM", team)
    with pytest.raises(AssertionError, match=f"0 {gone}"):
        mcl_inputs.replay_program(tmp_path / "copy")
