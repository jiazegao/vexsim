"""Phase 5: the PROS 4-style Python device API."""

import math
import types

import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from vexsim.algorithms.control.base import DriveCommand
from vexsim.api import delay
from vexsim.api.devices import PROS_ERR_F
from vexsim.config import load_robot
from vexsim.runtime.simulation import Simulation
from vexsim.units import rad_s_to_rpm, rpm_to_rad_s

CONFIG = load_robot(EXAMPLE_ROBOT)


def sim_with(autonomous=None, noise="ideal", **kw):
    program = types.SimpleNamespace(autonomous=autonomous) if autonomous else None
    sim = Simulation(CONFIG, program=program, noise=noise, echo=None, **kw)
    return sim


def test_readings_before_the_first_sample_are_pros_err():
    sim = sim_with()
    assert sim.bot.Motor(1).get_position() == PROS_ERR_F
    assert sim.bot.Imu(10).get_rotation() == PROS_ERR_F


def test_a_motor_says_which_it_is():
    """PROS 4's get_type(): "exp" for a 5.5 W motor, "v5" for an 11 W one (phase 17.2)."""
    data = CONFIG.model_dump(exclude_none=True)
    data["mechanisms"] = {"intake": {"motors": [9], "cartridge": "5.5w"}}
    sim = Simulation(type(CONFIG).model_validate(data), echo=None)
    assert sim.bot.Motor(9).get_type() == "exp" and sim.bot.Motor(-1).get_type() == "v5"


def test_negative_port_reverses_commands_and_readings():
    sim = sim_with()
    raw, reversed_ = sim.bot.Motor(4), sim.bot.Motor(-4)
    reversed_.move_voltage(6000)
    sim.run_for(0.5)
    assert sim.robot.motors[4].velocity < 0  # raw direction is backwards...
    assert reversed_.get_actual_velocity() > 0  # ...the reversed object reads forwards
    assert raw.get_position() == pytest.approx(-reversed_.get_position())


def test_move_velocity_and_group_getters():
    sim = sim_with()
    left = sim.bot.MotorGroup([1, 2, 3])
    left.move_velocity(300)
    sim.run_for(1.0)
    assert left.get_actual_velocity() == pytest.approx(300, rel=0.03)
    assert len(left.get_position_all()) == 3
    left.brake()
    assert all(m.mode.value == "stopped" for m in (sim.robot.motors[p] for p in (1, 2, 3)))


def test_the_chassis_velocity_mode_gives_each_motor_its_own_rpm():
    """1239E's six-bar has a 5.5 W motor a side among blue ones, geared to turn the wheels as
    fast at its 200 rpm: for a wheel speed it needs a third of their rpm. Told theirs, it ran
    into its 200 rpm cap and pushed against them, the blue motors braking. A drive of one kind
    gets the rpm it always has."""
    six_bar = load_robot(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml")
    sim = Simulation(six_bar, noise="ideal", echo=None, walls=False)
    sim.bot.chassis.apply(DriveCommand(30.0, 30.0, mode="velocity"))
    told = {p: rad_s_to_rpm(m._velocity_cmd) for p, m in sim.robot.motors.items()}
    wheel_in = six_bar.drivetrain.wheels[0].diameter_in
    blue = 30.0 * 60 / (math.pi * wheel_in * 0.75)  # about 280 rpm: 30 in/s at the wheels
    assert [told[p] for p in (14, 13, 7, 10)] == pytest.approx([-blue, -blue, blue, blue])
    assert told[15] == pytest.approx(-blue / 3) and told[8] == pytest.approx(blue / 3)
    sim.run_for(1.5)
    assert sim.robot.body_velocity[0] / 0.0254 == pytest.approx(30.0, rel=0.01)
    torque = {p: sim.robot.motors[p].torque for p in (8, 7, 10)}  # sharing the load
    assert 0 < torque[8] < 2 * torque[7] and torque[7] == pytest.approx(torque[10])
    # one kind of motor: each its side's rpm for the speed, as ever
    sim = sim_with()
    sim.bot.chassis.apply(DriveCommand(20.0, -31.0, mode="velocity"))
    ratio = CONFIG.drivetrain.gearing["left"].speed_ratio
    per_in_s = 60.0 / (math.pi * sim.bot.chassis.geometry.wheel_diameter_in * ratio)
    for port in (1, 2, 3, -4, -5, -6):  # the left side, then the right, reversed
        speed, way = (20.0, 1) if port > 0 else (-31.0, -1)
        assert sim.robot.motors[abs(port)]._velocity_cmd == way * rpm_to_rad_s(speed * per_in_s)


def test_move_absolute_relative_and_tare():
    # Both drive sides together, so no motor has to drag the robot sideways on its own.
    sim = sim_with()
    left, right = sim.bot.MotorGroup([1, 2, 3]), sim.bot.MotorGroup([-4, -5, -6])
    sim.run_for(0.02)
    for side in (left, right):
        side.move_absolute(360, 200)
    sim.run_for(2.0)
    count = 360 / 300  # blue cartridge encoder resolution
    assert left.get_position() == pytest.approx(360, abs=2 * count)
    assert right.get_position() == pytest.approx(360, abs=2 * count)
    left.tare_position()
    assert left.get_position() == pytest.approx(0, abs=1e-9)
    for side in (left, right):
        side.move_relative(-90, 200)
    sim.run_for(1.5)
    assert left.get_position() == pytest.approx(-90, abs=2 * count)


def test_set_zero_position_follows_pros4():
    # PROS 4: the current position becomes the given value, for every object on that port;
    # like the C API, the zero ignores reversal.
    sim = sim_with()
    motor = sim.bot.Motor(1)
    motor.move_velocity(100)
    sim.run_for(0.5)
    motor.brake()
    sim.run_for(0.3)
    motor.set_zero_position(80)
    assert motor.get_position() == pytest.approx(80)
    assert sim.bot.Motor(-1).get_position() == pytest.approx(-80)
    motor.tare_position()
    assert motor.get_position() == pytest.approx(0)


def test_brake_mode_and_current_limit():
    sim = sim_with()
    motor = sim.bot.Motor(2)
    motor.set_brake_mode("hold")
    motor.set_current_limit(1200)
    physics = sim.robot.motors[2]
    assert physics.brake_mode.value == "hold"
    assert physics.current_limit_a == pytest.approx(1.2)
    motor.move(127)
    sim.run_for(0.05)
    assert motor.get_current_draw() <= 1200 + 1


def test_imu_api_is_clockwise_and_resettable():
    sim = sim_with()
    imu = sim.bot.Imu(10)
    assert imu.is_calibrating()
    sim.run_for(2.1)
    assert not imu.is_calibrating()
    sim.bot.chassis.tank(-60, 60)  # counter-clockwise turn
    sim.run_for(0.5)
    sim.bot.chassis.stop()
    sim.run_for(0.5)
    turned_ccw = math.degrees(sim.robot.pose[2])
    assert imu.get_rotation() == pytest.approx(-turned_ccw, abs=0.5)
    assert 0 <= imu.get_heading() < 360
    imu.set_rotation(90)
    assert imu.get_rotation() == pytest.approx(90)
    imu.reset()
    assert imu.is_calibrating() and imu.get_rotation() == PROS_ERR_F


def test_rotation_and_distance_api():
    sim = sim_with()
    tracker = sim.bot.Rotation(11)
    sim.bot.chassis.tank(60, 60)
    sim.run_for(0.5)
    assert tracker.get_position() > 0
    tracker.reset_position()
    assert tracker.get_position() == 0
    tracker.set_reversed(True)
    assert 0 <= tracker.get_angle() < 36000
    distance = sim.bot.Distance(13)
    assert 0 < distance.get() < 9999
    assert distance.get_confidence() == 63 and distance.get_object_size() == 400
    assert distance.get_object_velocity() == 0.0
    distance._device.blocked_mm = 5000.0  # out of range: what the sensor gives for nothing
    sim.run_for(0.2)
    assert (distance.get(), distance.get_confidence(), distance.get_object_size()) == (9999, 0, -1)
    assert distance.get_object_velocity() == 0.0


def test_wrong_device_type_is_a_clear_error():
    sim = sim_with()
    with pytest.raises(ValueError, match="port 10 has ImuDevice"):
        sim.bot.Motor(10)
    with pytest.raises(ValueError, match="port 20 has nothing"):
        sim.bot.Rotation(20)


def test_controller_api():
    sim = sim_with()
    c = sim.bot.controller
    c.update({"LEFT_Y": 200, "RIGHT_X": -50}, {"R1", "bogus"})
    assert c.get_analog("LEFT_Y") == 127 and c.get_analog("ANALOG_RIGHT_X") == -50
    assert c.get_digital("R1") and c.get_digital("DIGITAL_R1") and not c.get_digital("L1")
    assert c.get_digital_new_press("R1")
    c.update({}, {"R1"})
    assert not c.get_digital_new_press("R1")


def test_delay_validation():
    assert delay(5).ms == 5
    with pytest.raises(ValueError):
        delay(-1)


def test_a_program_says_which_settings_it_reads_and_takes_the_runs(monkeypatch):
    """``bot.setting``: a value the program takes from its run's environment, as its
    default's kind, and said to vexsim with that default, for the app's form of a program's
    settings (vexsim/runtime/settings.py)."""
    monkeypatch.setenv("TEST_KP", "4")
    monkeypatch.setenv("TEST_FAST", "on")
    monkeypatch.setenv("TEST_COUNT", "12")
    monkeypatch.setenv("TEST_GAIN", "not a number")
    monkeypatch.delenv("TEST_SIDE", raising=False)
    sim = sim_with()
    bot = sim.bot
    assert bot.setting("TEST_KP", 2.5, group="Drive", about="per inch") == 4.0
    assert bot.setting("TEST_FAST", False) is True
    assert bot.setting("TEST_COUNT", 3) == 12 and isinstance(bot.setting("TEST_COUNT", 3), int)
    assert bot.setting("TEST_GAIN", 1.5) == 1.5  # (what the run gives doesn't read: its own)
    assert bot.setting("TEST_SIDE", "left", choices=["left", "right"], label="Side") == "left"
    assert bot.setting("TEST_NOTE") == ""
    assert sim.settings.rows() == [
        {"name": "TEST_KP", "kind": "number", "value": "2.5", "label": "", "group": "Drive",
         "about": "per inch", "choices": []},
        {"name": "TEST_FAST", "kind": "flag", "value": "off", "label": "", "group": "",
         "about": "", "choices": []},
        {"name": "TEST_COUNT", "kind": "number", "value": "3", "label": "", "group": "",
         "about": "", "choices": []},
        {"name": "TEST_GAIN", "kind": "number", "value": "1.5", "label": "", "group": "",
         "about": "", "choices": []},
        {"name": "TEST_SIDE", "kind": "choice", "value": "left", "label": "Side", "group": "",
         "about": "", "choices": ["left", "right"]},
        {"name": "TEST_NOTE", "kind": "text", "value": "", "label": "", "group": "",
         "about": "", "choices": []},
    ]  # fmt: skip
    version = sim.settings.version
    bot.setting("TEST_KP", 2.5, group="Drive", about="per inch")  # said again, the same
    assert sim.settings.version == version
    bot.setting("not a name", 1)  # (isn't a variable's name: left out)
    assert len(sim.settings.rows()) == 6


def test_a_python_programs_motions_are_told_to_the_run():
    """The chassis says of each motion what it aims for and how it ended, and a program can say
    it of a motion it drives itself (bot.motion_started): the run then lists them against
    where the robot really was, as it lists the motions C++ code reports."""

    def autonomous(bot):
        chassis = bot.chassis
        chassis.set_pose(0, 0, 0)
        yield from chassis.move_to_point(24, 0)
        yield from chassis.turn_to_heading(90)
        yield from chassis.drive(12)
        yield from chassis.turn_to_point(0, 0, timeout_ms=50)  # (not nearly long enough)
        yield from chassis.turn_to_heading(180)
        yield from chassis.move_to_pose(0, 12, 180)
        yield from chassis.follow([(0, 12), (-12, 6), (-24, 12)])
        # one of its own: creep forward for a quarter of a second
        number = bot.motion_started("creep", x=6, y=0, heading=0, tolerance_in=30)
        for _ in range(25):
            chassis.tank(30, 30)
            yield
        chassis.stop()
        bot.motion_ended(number, "ran out", "gave up")
        turn = chassis.turn_to_heading(180)  # started, and dropped before it was done
        for _ in range(3):
            next(turn)
        turn.close()

    sim = sim_with(autonomous)
    sim.start("autonomous")
    assert sim.run_until_finished(40)
    rows = sim.motions.rows()
    assert [(r["label"], r["result"], r["end"]) for r in rows] == [
        ("move_to_point (24, 0)", "SETTLED", "settled"),
        ("turn_to_heading 90°", "SETTLED", "settled"),  # (as the program wrote it: from +x)
        ("drive 12 in", "SETTLED", "settled"),
        ("turn_to_point to face (0, 0)", "TIMEOUT", "gave up"),
        ("turn_to_heading 180°", "SETTLED", "settled"),
        ("move_to_pose (0, 12) at 180°", "SETTLED", "settled"),
        ("follow (pure_pursuit) (-24, 12)", "SETTLED", "settled"),
        ("creep (6, 0) at 0°", "ran out", "gave up"),
        ("turn_to_heading 180°", "CANCELLED", "gave up"),
    ]
    # targets are kept as every run's are: a heading clockwise from +y
    assert rows[1]["target"]["theta"] == 0.0 and rows[1]["target"]["tolerance_deg"] == 1.0
    assert rows[5]["target"]["theta"] == 270.0
    # the drive aims 12 in along the heading it started with: straight up the field from (24, 0)
    assert rows[2]["target"]["x"] == pytest.approx(24, abs=0.5)
    assert rows[2]["target"]["y"] == pytest.approx(12, abs=0.5)
    # with ideal sensors each motion that settled ended where it thought, and by its target
    for row in rows[:3]:
        far, turned = row["error_in"], row["error_deg"]
        assert (far if far is not None else turned) < 1.5, row
        assert row["duration_s"] > 0.2 and row["started_s"] < row["ended_s"]
    assert rows[3]["duration_s"] == pytest.approx(0.05, abs=0.011) and rows[3]["error_deg"] > 30
    assert rows[7]["duration_s"] == pytest.approx(0.25, abs=0.011)
    assert rows[8]["duration_s"] < 0.05
    assert not sim.motions.going
    with pytest.raises(ValueError, match="how a motion ended"):
        sim.bot.motion_ended(99, "done", "finished")
