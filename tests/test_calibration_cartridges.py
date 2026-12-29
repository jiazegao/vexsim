"""Whether the brain counted a log's drive motors by the config's cartridges (calibration/
cartridges.py), and what a session's fit, its hardware report and the quick fit do where it
didn't. The logs are the simulator's; an old calibration program's are made of them, their blue
motors' speed and travel a third of what they were, as a brain that takes them for green logs them.
"""

import re
from types import SimpleNamespace

import numpy as np
import pytest

from tests.conftest import ROOT
from vexsim.app.calhardware import hardware_state
from vexsim.app.calibrate import calibrate as quick_fit_in_app
from vexsim.app.calsession import run_result, session_state
from vexsim.calibration import cartridges, hardware
from vexsim.calibration.log import RobotLog
from vexsim.calibration.routine import Step, drive_tests, inches_per_rev, run_routine
from vexsim.calibration.session import PROGRAM, Session, add, collect
from vexsim.calibration.session_fit import SessionError, calibrate, last_pushes
from vexsim.cli import main
from vexsim.config import load_robot
from vexsim.physics.kinematics import DriveKinematics

ROBOTS = ROOT / "examples" / "robots"
SIX_BAR = load_robot(ROBOTS / "1239e_six_bar_cad.yaml")
BLUE = (7, 10, 13, 14)  # its 11 W motors: the other two are 5.5 W ones
OMNI = load_robot(ROBOTS / "full_omni_6m.yaml")


def counted(log: RobotLog, shares: dict[int, float]) -> RobotLog:
    """The log as the brain would have made it, had it counted these motors by other cartridges."""
    columns = dict(log.columns)
    for port, share in shares.items():
        for name in (f"m{port}_deg", f"m{port}_rpm"):
            if name in columns:
                columns[name] = columns[name] * share
    return RobotLog(columns, marks=list(log.marks), info=dict(log.info))


def as_test(log: RobotLog, test: str, **info) -> RobotLog:
    """The log as one of the calibration program's."""
    said = dict(program=PROGRAM, robot=SIX_BAR.name, test=test, run="1", ended="finished")
    said |= {"name": test, **{key: str(value) for key, value in info.items()}}
    return RobotLog(dict(log.columns), marks=list(log.marks), info=said)


def pushed(config, back=False, **share) -> RobotLog:
    """A push along a 96 in lane, each drive motor turned as the config's gearing has it;
    ``share``: by port (m14), how much of that."""
    along = np.linspace(0.0, 96.0, 200)
    columns = {"time_ms": np.arange(200) * 10.0}
    for port, per_turn in inches_per_rev(config).items():
        turned = along / per_turn * 360 * share.get(f"m{port}", 1.0)
        columns[f"m{port}_deg"] = -turned if back else turned
    log = RobotLog(columns)
    return as_test(log, "push", length_in=96.0, direction="back" if back else "forward")


@pytest.fixture(scope="module")
def driven() -> dict[str, RobotLog]:
    """The six-bar's straight, spin and arc, and (at 9 V and 12 V, on its wheels) a free spin."""
    tests = drive_tests(SIX_BAR)
    volts = [Step("9 V", 0.8, forward=0.75), Step("12 V", 0.8, forward=1.0)]
    logs = {test: as_test(run_routine(SIX_BAR, steps), test) for test, steps in tests.items()}
    spin = run_routine(SIX_BAR, volts)
    spin.marks[:] = [(0.0, "9 V"), (800.0, "12 V")]
    return {"free_spin": as_test(spin, "free_spin"), **logs}


def visit(driven: dict[str, RobotLog], shares=None, pushes=True) -> list[RobotLog]:
    """One visit's logs, in the order the program runs its tests."""
    checked = as_test(RobotLog({"time_ms": np.arange(3) * 10.0}), "device_check", check="passed")
    there_and_back = [pushed(SIX_BAR), pushed(SIX_BAR, back=True)] if pushes else []
    logs = [checked, driven["free_spin"], *there_and_back]
    logs += [driven[test] for test in ("straight", "spin", "arc")]
    return [counted(log, shares or {}) for log in logs]


def card(folder, logs: list[RobotLog], first=1, clock=2000):
    """The logs saved to a card as the program numbers them, each a minute after the one before
    by the brain's clock, which began with the program."""
    folder.mkdir(parents=True, exist_ok=True)
    for k, log in enumerate(logs):
        log.info["started_ms"] = str(clock + 60_000 * k)
        name = f"vexsim_{first + k:04d}_{log.info['test']}.csv"
        (folder / name).write_text(log.to_csv(), encoding="utf-8")
    return sorted(folder.glob("*.csv"))


OLD = dict.fromkeys(BLUE, 1 / 3)  # as a program that didn't tell the brain logs them


# --- how a motor was counted --------------------------------------------------------------------


def of_cartridge(config, cartridge: str):
    """The robot with other cartridges in its drive's 11 W motors, in it and its config."""
    gearing = {
        name: gear.model_copy(update={"cartridge": cartridge})
        for name, gear in config.drivetrain.gearing.items()
    }
    drivetrain = config.drivetrain.model_copy(update={"gearing": gearing})
    return config.model_copy(update={"drivetrain": drivetrain})


@pytest.mark.parametrize("name", ["1239e_six_bar_cad", "full_omni_6m", "traction_6m", "xdrive_4m"])
def test_voltage_and_current_say_by_which_cartridge_a_motor_was_counted(name):
    config = load_robot(ROBOTS / f"{name}.yaml")
    for over in ({}, {"wheel.omni.rolling_resistance": 0.2, "motor.coulomb_fraction": 0.2}):
        log = run_routine(config, overrides=over)
        shares = cartridges.speed_shares(config, log)
        assert shares and all(0.85 < share < 1.35 for share in shares.values())
        assert cartridges.why_not_log(config, log) is None
        third = counted(log, dict.fromkeys(shares, 1 / 3))
        assert cartridges.miscounted(config, third).keys() == shares.keys()
    if name == "1239e_six_bar_cad":  # (a 5.5 W motor has no cartridge, and isn't among them)
        assert set(shares) == set(BLUE)


@pytest.mark.parametrize(("color", "share"), [("green", 1 / 2), ("green", 3.0), ("red", 2.0)])
def test_green_and_red_motors_are_told_too(color, share):
    """A green one the brain was told is red, or blue; and a red one it wasn't told of."""
    config = of_cartridge(OMNI, color)
    log = run_routine(config)
    assert cartridges.why_not_log(config, log) is None
    ports = cartridges.speed_shares(config, log).keys()
    assert cartridges.miscounted(config, counted(log, dict.fromkeys(ports, share))).keys() == ports


@pytest.mark.parametrize("color", ["blue", "red"])
def test_a_motor_the_robot_drives_on_isnt_called_miscounted(color):
    """On the inside of an arc, hardly dragged, a motor turns faster than its voltage would turn it,
    and its current, which has no sign, looks as if it drove. So does one that brakes the robot."""
    config = of_cartridge(SIX_BAR, color)
    slippery = {"wheel.omni.rolling_resistance": 0.02}
    arc = drive_tests(config, 0.7)["arc"]
    eased = [Step("go", 0.3, forward=1.0), Step("ease", 0.6, forward=0.3), Step("coast", 0.3)] * 2
    for steps in (arc, eased):
        log = run_routine(config, steps, overrides=slippery)
        assert cartridges.why_not_log(config, log) is None


def test_a_config_calibrated_from_an_old_programs_logs_doesnt_hide_them(driven):
    """That gave it a motor a third as fast. By it, old logs would be right, and good ones not."""
    fooled = {**SIX_BAR.overrides, "motor.natural_free_rpm": 37.7}
    config = SIX_BAR.model_copy(update={"overrides": fooled})
    assert cartridges.why_not_log(config, driven["straight"]) is None
    assert cartridges.miscounted(config, counted(driven["straight"], OLD)).keys() == set(BLUE)


# --- a session's fit ----------------------------------------------------------------------------


def test_a_session_of_an_old_program_isnt_fitted(driven, tmp_path):
    session = Session.open(tmp_path / "session")
    collect(session, card(tmp_path / "card", visit(driven, OLD)))
    with pytest.raises(SessionError) as caught:
        calibrate(SIX_BAR, session)
    said = str(caught.value)
    assert "from an older calibration program" in said and "run the session again" in said
    assert "motors 7, 10, 13 and 14 read 0.3" in said


def test_the_app_says_so_as_the_first_logs_come_in(driven, tmp_path):
    """After the free spin, not once the whole session is run; and by the robot that's picked."""
    session = Session.open(tmp_path / "s")
    logs = card(tmp_path / "card", visit(driven, OLD))
    collect(session, logs[:1])  # the device check, which drives nothing long enough to tell
    assert session_state(tmp_path, session.folder, SIX_BAR)["refused"] is None
    collect(session, logs[:2])
    state = session_state(tmp_path, session.folder, SIX_BAR)
    assert "older calibration program" in state["refused"]
    assert [run["quality"] for run in state["runs"]] == ["good", "good"]
    assert session_state(tmp_path, session.folder, None)["refused"] is None  # no robot picked
    collect(session, logs)
    with pytest.raises(SessionError) as fit:
        calibrate(SIX_BAR, session)
    assert session_state(tmp_path, session.folder, SIX_BAR)["refused"] == str(fit.value)
    good = Session.open(tmp_path / "good")
    collect(good, card(tmp_path / "card2", visit(driven)))
    assert session_state(tmp_path, good.folder, SIX_BAR)["refused"] is None


def test_the_logs_of_two_programs_arent_fitted_together(driven, tmp_path):
    """The old program's session run again with a new one, into the same folder: the new logs are
    good, and the old driving runs would be fitted with them."""
    session = Session.open(tmp_path / "session")
    old = visit(driven, OLD)
    collect(session, card(tmp_path / "card", old, clock=900_000))
    # (the brain's clock began again, so by it the old logs were the later ones)
    collect(session, card(tmp_path / "card", visit(driven), first=len(old) + 1))
    with pytest.raises(SessionError) as caught:
        calibrate(SIX_BAR, session)
    said = str(caught.value)
    assert "logs of two programs" in said and "older calibration program" in said
    drives = [f"vexsim_000{k}_{test}.csv" for k, test in ((5, "straight"), (6, "spin"), (7, "arc"))]
    assert all(file in said for file in drives) and "vexsim_0012" not in said

    # left out, as it says, what's left can be fitted
    for run in session.runs:
        run.use = run.use and run.file not in drives
    logs = session.logs()
    assert [int(run.file[7:11]) for run, _ in logs] == [1, 2, 3, 4, *range(8, 15)]
    pushes = last_pushes(session.logs("push"))
    assert [run.file[7:11] for run, _ in pushes] == ["0010", "0011"]
    used = [item for item in logs if item[0].file > "vexsim_0008"]
    assert cartridges.why_not_session(SIX_BAR, used, pushes) is None


def test_only_the_other_programs_logs_are_named(driven):
    """The old program run again after the new one, from its slot: the push of the good visit can't
    tell by itself, and is of the program of the straight after it."""
    logs = [
        ("free_spin", driven["free_spin"]),
        ("push", pushed(SIX_BAR)),
        ("push_back", pushed(SIX_BAR, back=True)),
        ("straight", driven["straight"]),
        ("push_old", pushed(SIX_BAR, **{f"m{port}": 1 / 3 for port in BLUE})),
        ("spin", counted(driven["spin"], OLD)),
        ("arc", counted(driven["arc"], OLD)),
    ]
    runs = [(SimpleNamespace(file=name, test=name.split("_")[0]), log) for name, log in logs]
    said = cartridges.why_not_session(SIX_BAR, runs, runs[1:3])
    assert "In push_old, spin, arc, motors" in said


@pytest.mark.parametrize("name", ["1239e_six_bar_cad", "xdrive_4m", "hdrive_5m", "mecanum_4m"])
def test_a_pushs_line_counts_the_robots_travel_not_its_wheels(name, tmp_path):
    """An X-drive goes 1.41 times as far as its wheels roll, and a push doesn't turn an H-drive's
    strafing motor: a good push of either isn't 29% or 20% short, as the brain's screen knows."""
    config = load_robot(ROBOTS / f"{name}.yaml")
    along, columns = np.linspace(0.0, 96.0, 200), {"time_ms": np.arange(200) * 10.0}
    matrix = DriveKinematics.from_config(config).matrix
    for gear, row in zip(config.drivetrain.gearing.values(), matrix, strict=True):
        for port in map(abs, gear.motors):
            per_in = np.degrees(row[0]) * 0.0254 * gear.motor_gear(port)
            columns[f"m{port}_deg"] = along * per_in
    log = as_test(RobotLog(columns), "push", length_in=96.0, direction="forward")
    path = tmp_path / "push.csv"
    path.write_text(log.to_csv(), encoding="utf-8")
    session = Session.open(tmp_path / "s")
    run = add(session, log, path.read_bytes(), path.name)
    said = run_result(path, run, config)
    assert re.fullmatch(r"the wheels say 96\.0 in for 96 in: 0\.0% (more|less)", said), said


def test_a_wrong_gear_ratio_isnt_blamed_on_the_program(driven, tmp_path):
    """The config's ratio typed the wrong way round: the logs are good, and only it needs putting
    right."""
    text = (ROBOTS / "1239e_six_bar_cad.yaml").read_text(encoding="utf-8")
    assert text.count('ratio: "36:48"') == 2
    wrong = tmp_path / "robot.yaml"
    wrong.write_text(text.replace('ratio: "36:48"', 'ratio: "48:36"'), encoding="utf-8")
    session = Session.open(tmp_path / "session")
    collect(session, card(tmp_path / "card", visit(driven)))
    with pytest.raises(SessionError) as caught:
        calibrate(load_robot(wrong), session)
    said = str(caught.value)
    assert "turned 1.78 times what the lane's length takes" in said
    assert "Check the drive's gear ratio" in said and "the same logs can be fitted" in said
    assert "older" not in said


def test_other_cartridges_in_the_motors_than_the_configs_are_said_to_be(driven):
    """Green ones, where the config and so the program say blue: the brain counts three turns for
    each. Its speeds agree with its voltage all the same, as it's the turns it was told of."""
    green = {f"m{port}": 3.0 for port in BLUE}
    pushes = [(None, pushed(SIX_BAR, **green))]
    said = cartridges.why_not_session(SIX_BAR, [(None, driven["straight"]), *pushes], pushes)
    assert "motors 7, 10, 13 and 14 turned 3.00 times" in said
    assert "Check which cartridges those motors really have" in said

    # as they are, or by wheels a tenth off and a lane lined up by eye: nothing to say
    near = {f"m{port}": 1.15 for port in inches_per_rev(SIX_BAR)}
    for push in (pushed(SIX_BAR), pushed(SIX_BAR, back=True), pushed(SIX_BAR, **near)):
        assert cartridges.why_not_session(SIX_BAR, [(None, push)], [(None, push)]) is None
    # nor of an H-drive's strafing wheel, which a push doesn't turn
    hdrive = load_robot(ROBOTS / "hdrive_5m.yaml")
    (strafing,) = (abs(port) for port in hdrive.drivetrain.gearing["strafe"].motors)
    push = pushed(hdrive, **{f"m{strafing}": 0.01})
    assert cartridges.why_not_session(hdrive, [(None, push)], [(None, push)]) is None


# --- the order of a session's runs ---------------------------------------------------------------


def test_the_last_run_is_the_last_one_made_whatever_the_brains_clock_says(driven, tmp_path):
    session = Session.open(tmp_path / "session")
    first = visit(driven)
    first[0].info["check"] = "failed"
    collect(session, card(tmp_path / "a", first, clock=900_000))
    session.runs[0].use = True  # (a failed check is read all the same)
    collect(session, card(tmp_path / "a", visit(driven), first=8))
    (check, _), *_ = reversed(session.logs("device_check", used=False))
    assert check.file == "vexsim_0008_device_check.csv"
    session.save()
    again = Session.open(session.folder)
    assert [run.file for run in again.runs] == sorted(run.file for run in session.runs)

    # a card emptied since, count and all: its numbers begin again, and it's collected later
    for run in session.runs:
        run.collected = "2026-12-26 10:00:00"
    collect(session, card(tmp_path / "b", visit(driven), clock=100))
    pushes = [run.file for run, _ in last_pushes(session.logs("push"))]
    assert pushes == ["vexsim_0003_push.2.csv", "vexsim_0004_push.2.csv"]


# --- the hardware tests --------------------------------------------------------------------------


def test_the_hardware_report_leaves_out_only_the_cap_an_old_free_spin_cant_tell(driven, tmp_path):
    """It needs no push, and the rest of it doesn't go by how fast an 11 W motor ran."""
    pulses = np.array([[t, 6000 * (t % 400 in range(40, 150)), 0] for t in range(0, 10_000, 2)])
    pulses[12:, 2] = np.where(pulses[:-12, 1] > 0, 900, 0)  # the current, 24 ms after its command
    columns = dict(zip(("time_ms", "m7_cmd_mv", "m7_ma"), pulses.T.astype(float), strict=True))
    latency = as_test(RobotLog(columns), "latency")

    def report_on(name: str, shares) -> tuple[dict, dict, str]:
        session = Session.open(tmp_path / name)
        logs = [*visit(driven, shares, pushes=False), latency]
        collect(session, card(tmp_path / f"{name}_card", logs))
        report, _ = hardware.identify(SIX_BAR, session)
        return report["tests"], report["notes"], hardware_state(session.folder, name, SIX_BAR)

    old, notes, state = report_on("old", OLD)
    assert old["T5"] == {} and "motors 7, 10, 13 and 14 read 0.3" in notes["T5"]
    assert state["refused"] == ""  # (so the page offers what the fit does)
    good, notes, _ = report_on("good", {})
    assert "motor.voltage_cap" in good["T5"] and "T5" not in notes
    assert good["T4"]["motor.command_latency_ms"] > 0
    assert {k: v for k, v in old.items() if k != "T5"} == {
        k: v for k, v in good.items() if k != "T5"
    }


# --- the quick fit -------------------------------------------------------------------------------


def test_the_quick_fit_refuses_an_old_routines_log(tmp_path, capsys):
    robot = ROBOTS / "full_omni_6m.yaml"
    log = run_routine(OMNI)
    ports = [abs(p) for g in OMNI.drivetrain.gearing.values() for p in g.motors]
    old = tmp_path / "old.csv"
    counted(log, dict.fromkeys(ports, 1 / 3)).write(old)
    assert main(["calibrate", str(robot), str(old), "--fit", "none"]) != 0
    said = capsys.readouterr().out
    assert "read 0.3" in said and "write it again" in said
    assert "takes a motor for a green one until it's told" in said
    params = {"robot": str(robot), "log": str(old), "results": str(tmp_path / "results")}
    with pytest.raises(ValueError, match=r"old\.csv: in this log, motors .* read 0\.3"):
        quick_fit_in_app({**params, "compare_only": True}, lambda text: None)
    assert not (tmp_path / "results").exists()  # (nothing was made of it)

    good = tmp_path / "good.csv"
    log.write(good)
    assert main(["calibrate", str(robot), str(good), "--fit", "none"]) == 0
