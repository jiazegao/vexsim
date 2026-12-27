"""Phase 14.4: collecting a calibration session, and the pieces of fitting it.

The fits are tested here on data made to a known answer (fast); fitting whole sessions of
simulated "real" robots, as a student records them, is test_calibration_sessions.py.
"""

import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest
import yaml

from tests.conftest import EXAMPLE_ROBOT, ROOT, on_four_wheels
from vexsim.app.configs import parse_location
from vexsim.app.yamledit import Change, apply
from vexsim.calibration import feedforward, sweep_fit
from vexsim.calibration import fit as fit_module
from vexsim.calibration import session as sessions
from vexsim.calibration import session_fit as fits
from vexsim.calibration.fit import BODY, FitResult
from vexsim.calibration.log import BEGIN, END, RobotLog
from vexsim.calibration.plan import balanced
from vexsim.calibration.replay import simulate
from vexsim.calibration.report import (
    STAMP,
    Write,
    apply_changes,
    changes,
    report_text,
    why_not,
)
from vexsim.calibration.routine import Step as Drive
from vexsim.calibration.routine import (
    drive_tests,
    inches_per_rev,
    run_routine,
    standard_routine,
)
from vexsim.calibration.session import Session, check, collect
from vexsim.calibration.session_fit import (
    Calibration,
    Readings,
    SessionError,
    Step,
    Value,
    calibrate,
    imu_noise,
    spun_motors,
    voltage_cap,
)
from vexsim.cli import main
from vexsim.config import load_field, load_robot
from vexsim.config.loader import validate_robot
from vexsim.devices.devices import DistanceDevice
from vexsim.devices.specs import sensor_spec
from vexsim.physics.params import resolve_params
from vexsim.physics.robot import Robot
from vexsim.physics.world import World

CONFIG = load_robot(EXAMPLE_ROBOT)
# Team 1239E's six-bar as its CAD has it: six distance sensors, a tracking wheel
ROBOT_CAD = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"


def program_log(test: str, *, run=1, started=0, ended="finished", robot=None, **info) -> RobotLog:
    """A short log as the calibration program writes one."""
    names = ["time_ms", "m1_deg", "m1_rpm", "imu10_deg"]
    rows = [[t * 10.0, t * 3.0, 50.0, -0.1 * t] for t in range(30)]
    head = {
        "robot": robot or CONFIG.name,
        "field": "Practice field",
        "program": "vexsim calibration",
        "test": test,
        "run": str(run),
        "name": test,
        "started_ms": str(started),
        "ended": ended,
        **{k: str(v) for k, v in info.items()},
    }
    return RobotLog.from_rows(names, rows, head)


def card(folder: Path, logs: list[tuple[str, RobotLog]]) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    for name, log in logs:
        (folder / name).write_text(log.to_csv(), encoding="utf-8")
    return folder


# --- collecting -------------------------------------------------------------------------------


def test_collect_copies_each_new_log_once_and_checks_it(tmp_path):
    other = program_log("free_spin", robot="Someone else's robot")
    plain = RobotLog.from_rows(["time_ms", "m1_rpm"], [[0.0, 1.0], [10.0, 2.0]], {"name": "x"})
    sd = card(
        tmp_path / "card",
        [
            ("vexsim_0001_device_check.csv", program_log("device_check", check="passed")),
            ("vexsim_0002_free_spin.csv", program_log("free_spin", started=1000)),
            (
                "vexsim_0003_straight.csv",
                program_log("straight", started=2000, ended="stopped: a button"),
            ),
            ("vexsim_0004_free_spin.csv", other),
            ("vexsim_0005_auton.csv", plain),
        ],
    )
    said = []
    session = Session.open(tmp_path / "session")
    added = collect(session, sessions.card_logs(sd), say=said.append)
    assert [r.test for r in added] == ["device_check", "free_spin", "straight"]
    assert session.robot == CONFIG.name and session.field_name == "Practice field"
    assert any("Someone else's robot" in s for s in said)
    assert any("not the calibration program's" in s for s in said)
    stopped = next(r for r in added if r.test == "straight")
    assert not stopped.use and stopped.quality == "stopped: a button"

    again = Session.open(tmp_path / "session")  # session.yaml, read back
    assert [(r.file, r.use) for r in again.runs] == [(r.file, r.use) for r in session.runs]
    assert collect(again, sessions.card_logs(sd)) == []  # nothing new the second time
    assert [run.test for run, _ in again.logs()] == ["device_check", "free_spin"]
    assert len(again.logs(used=False)) == 3
    assert "use: false" in again.file.read_text()


def test_a_log_of_the_same_name_is_kept_beside_the_first(tmp_path):
    session = Session.open(tmp_path / "session")
    collect(
        session,
        [
            card(tmp_path / "a", [("vexsim_0001_spin.csv", program_log("spin"))])
            / "vexsim_0001_spin.csv"
        ],
    )
    later = card(tmp_path / "b", [("vexsim_0001_spin.csv", program_log("spin", run=2, started=5))])
    (run,) = collect(session, [later / "vexsim_0001_spin.csv"])
    assert run.file == "vexsim_0001_spin.2.csv" and run.run == 2
    assert {r.file for r in session.runs} == {"vexsim_0001_spin.csv", "vexsim_0001_spin.2.csv"}


def test_a_log_thats_gone_is_put_back_by_collecting_it_again(tmp_path):
    """It was added a second time under its old name, so the fits counted that run twice."""
    logs = [
        ("vexsim_0001_spin.csv", program_log("spin")),
        ("vexsim_0002_arc.csv", program_log("arc", started=9)),
    ]
    sd = card(tmp_path / "card", logs)
    session = Session.open(tmp_path / "session")
    collect(session, sessions.card_logs(sd))
    session.runs[0].use = False  # (left out by hand: it stays so)
    session.save()
    for run in session.runs:
        (session.runs_dir / run.file).unlink()
    said = []
    again = Session.open(tmp_path / "session")
    back = collect(again, sessions.card_logs(sd), say=said.append)
    assert [r.file for r in back] == [r.file for r in again.runs] == [name for name, _ in logs]
    assert said[0] == "vexsim_0001_spin.csv: put back: spin, run 1"
    assert [r.use for r in Session.open(tmp_path / "session").runs] == [False, True]
    assert [run.test for run, _ in again.logs()] == ["arc"]
    # another run's log under the name of one that's gone isn't it
    (again.runs_dir / "vexsim_0001_spin.csv").unlink()
    later = card(tmp_path / "b", [("vexsim_0001_spin.csv", program_log("spin", run=2, started=5))])
    (run,) = collect(again, sessions.card_logs(later))
    assert run.file == "vexsim_0001_spin.2.csv" and len(again.runs) == 3


@pytest.mark.parametrize(
    ("log", "quality"),
    [
        (program_log("imu_turns", turns=10), "not 10 turns"),  # it turned 2.9 degrees
        (program_log("device_check", check="failed"), "the device check failed"),
        (program_log("spin", ended="?"), "it didn't finish"),
    ],
)
def test_check_leaves_out_runs_the_fit_cant_use(log, quality):
    found, use, _ = check(log)
    assert found.startswith(quality) and not use


def test_a_run_that_slowed_suddenly_is_left_out():
    log = program_log("straight")
    log.marks.append((100.0, "slowed suddenly"))
    quality, use, warnings = check(log)
    assert not use and "hit something" in quality and warnings == ["slowed suddenly"]


def test_logs_framed_in_a_terminal_are_collected_over_usb(tmp_path):
    texts = [program_log("free_spin").to_csv(), program_log("spin", started=9).to_csv()]
    printed = "".join(f"noise\n{BEGIN}\n{t}{END}\n" for t in texts)
    script = tmp_path / "terminal.py"
    script.write_text(f"print({printed!r})\n", encoding="utf-8")
    session = Session.open(tmp_path / "session")
    added = sessions.from_usb(session, [sys.executable, "-I", str(script)])
    assert [r.test for r in added] == ["free_spin", "spin"]
    assert all((session.runs_dir / r.file).is_file() for r in added)


def test_collecting_over_usb_runs_the_pros_cli_vexsim_pros_names(tmp_path, monkeypatch):
    """Where `pros` isn't on PATH (an app started from a shortcut, say), VEXSIM_PROS names the
    PROS CLI: one program, run as `<it> terminal`, with no shell. The app's Toolchain card sets
    it; one that isn't there says how to name another."""
    ran: list[list[str]] = []

    class Terminal:  # a terminal with nothing to say
        stdout = iter(())

        def terminate(self) -> None:
            pass

    def popen(command, **kwargs):
        ran.append(command)
        return Terminal()

    monkeypatch.setattr(sessions.subprocess, "Popen", popen)
    session = Session.open(tmp_path / "session")
    monkeypatch.setenv("VEXSIM_PROS", "/opt/pros cli/pros")
    assert sessions.from_usb(session) == []
    monkeypatch.delenv("VEXSIM_PROS")
    sessions.from_usb(session)
    assert ran == [["/opt/pros cli/pros", "terminal"], ["pros", "terminal"]]

    def missing(command, **kwargs):
        raise FileNotFoundError(2, "No such file or directory")

    monkeypatch.setattr(sessions.subprocess, "Popen", missing)
    with pytest.raises(OSError, match="couldn't run pros terminal: .* name it: VEXSIM_PROS"):
        sessions.from_usb(session)


def test_the_terminal_and_the_app_each_say_how_to_name_the_pros_cli_their_own_way(
    tmp_path, monkeypatch, capsys
):
    """`vexsim calibration collect --usb` runs the PROS CLI VEXSIM_PROS names too, unless
    --command says what to run; one it can't run says to name it so. The app's Over USB… says
    to name it on the Build page's Toolchain card instead, which the terminal's vexsim doesn't
    read; and a command the user named themselves gets no advice on naming pros."""
    from vexsim.app import calsession

    ran: list[list[str]] = []

    class Terminal:  # a terminal with nothing to say
        stdout = iter(())

        def terminate(self) -> None:
            pass

    def popen(command, **kwargs):
        ran.append(command)
        return Terminal()

    def missing(command, **kwargs):
        raise FileNotFoundError(2, "No such file or directory")

    folder = str(tmp_path / "session")
    monkeypatch.setattr(sessions.subprocess, "Popen", popen)
    monkeypatch.setenv("VEXSIM_PROS", "/opt/pros cli/pros")
    assert main(["calibration", "collect", folder, "--usb"]) == 0
    assert main(["calibration", "collect", folder, "--usb", "--command", "my-pros terminal"]) == 0
    assert ran == [["/opt/pros cli/pros", "terminal"], ["my-pros", "terminal"]]

    monkeypatch.setattr(sessions.subprocess, "Popen", missing)
    monkeypatch.delenv("VEXSIM_PROS")
    capsys.readouterr()
    assert main(["calibration", "collect", folder, "--usb"]) == 1
    said = capsys.readouterr().out
    assert said.startswith("error: couldn't run pros terminal: [Errno 2] No such file")
    assert said.endswith("Where `pros` isn't on PATH, name it: VEXSIM_PROS, or --command\n")
    assert main(["calibration", "collect", folder, "--usb", "--command", "my-pros terminal"]) == 1
    said = capsys.readouterr().out
    assert said == "error: couldn't run my-pros terminal: [Errno 2] No such file or directory\n"

    class Report:  # the job's: what it says, and its stop
        stopping = None

        def __call__(self, line: str) -> None:
            pass

    with pytest.raises(OSError) as raised:
        calsession.usb_job({"session": folder}, Report())
    assert str(raised.value).startswith("couldn't run pros terminal: [Errno 2] No such file")
    assert str(raised.value).endswith("name it: PROS CLI under Toolchain on the Build page")


def test_the_card_is_the_mounted_drive_with_vexsims_logs(tmp_path, monkeypatch):
    empty, with_logs = tmp_path / "USB", tmp_path / "V5 card"
    empty.mkdir()
    card(with_logs, [("vexsim_0001_free_spin.csv", program_log("free_spin"))])
    monkeypatch.setattr(sessions.sys, "platform", "linux")
    monkeypatch.setattr(sessions, "_children", lambda folder: [empty, with_logs])
    assert sessions.find_card() == with_logs
    monkeypatch.setattr(sessions, "_children", lambda folder: [empty])
    assert sessions.find_card() is None


def test_collect_command(tmp_path, capsys):
    sd = card(
        tmp_path / "card",
        [("vexsim_0001_device_check.csv", program_log("device_check", check="passed"))],
    )
    assert main(["calibration", "collect", str(tmp_path / "s"), "--from", str(sd)]) == 0
    out = capsys.readouterr().out
    assert "1 new run(s)" in out and "device_check: 1 used" in out
    assert (
        main(["calibration", "collect", str(tmp_path / "s"), "--from", str(tmp_path / "none")]) != 0
    )


# --- what the replays and the models learned --------------------------------------------------


def free_speed(cap: float) -> float:
    """A lifted robot's drive motors at 12 V (rpm, as a fraction of rated)."""
    world = World(seed=0)
    robot = world.add_system(Robot(CONFIG, params=resolve_params({"motor.voltage_cap": cap})))
    robot.lifted = True
    for motor in robot.motors.values():
        motor.set_voltage(12.0)
    world.run_for(1.5)
    motor = robot.motors[abs(CONFIG.drivetrain.gearing["left"].motors[0])]
    return abs(motor.velocity) / motor.rated_speed


def test_a_motor_whose_voltage_commands_are_capped_runs_no_faster_than_rated():
    assert free_speed(0.0) > 1.1  # a V5 motor runs past its rated speed at 12 V
    assert free_speed(1.0) == pytest.approx(1.0, abs=0.01)


def beam(spec_overrides: dict, angle_deg: float, mm: float) -> DistanceDevice:
    """A distance sensor at the robot's center, its beam meeting the +x wall ``mm`` away at
    ``angle_deg`` off square."""
    sensor = next(s for s in CONFIG.sensors if s.type == "distance").model_copy(
        update={"pos_in": (0.0, 0.0), "heading_deg": 0.0}
    )
    field = load_field(ROOT / "examples" / "fields" / "v5rc_empty.yaml")
    half = field.size_in[0] / 2 * 0.0254
    a = math.radians(angle_deg)
    robot = types.SimpleNamespace(pose=(half - mm / 1000 * math.cos(a), 0.0, a))
    spec = sensor_spec("distance", "default", spec_overrides)
    return DistanceDevice(sensor, robot, field, spec, np.random.default_rng(1))


def readings(device: DistanceDevice, n: int = 400) -> tuple[list, list]:
    values, confidences = [], []
    for k in range(n):
        device.sample(k * 33_000)
        device.publish(k * 33_000 + 100_000)
        values.append(device.value)
        confidences.append(device.confidence)
    return values, confidences


def test_distance_sensors_by_default_never_miss_and_are_sure():
    values, confidences = readings(beam({}, 60.0, 1800.0))
    assert all(v is not None for v in values) and set(confidences) == {63}


def test_distance_sensors_miss_glancing_beams_far_away_and_say_how_sure():
    shaped = {
        "glancing_miss": 0.9,
        "glancing_deg": 45.0,
        "glancing_mm": 1500.0,
        "confidence_per_m": 8.0,
        "confidence_per_deg": 0.25,
    }
    values, _ = readings(beam(shaped, 60.0, 1800.0))
    assert np.mean([v is None for v in values]) == pytest.approx(0.9, abs=0.05)
    values, confidences = readings(beam(shaped, 30.0, 1800.0))
    assert all(v is not None for v in values)  # not glancing enough to miss
    assert set(confidences) == {round(63 - 8 * 1.6 - 0.25 * 30)}


def test_replays_start_with_the_imu_calibrated_and_can_leave_out_distance_sensors():
    config = load_robot(ROBOT_CAD)
    log = run_routine(config, standard_routine(config)[:4], seed=2)
    whole = simulate(config, log)
    bare = simulate(config, log, distance=False)
    assert not bare.ports("d") and whole.ports("d")
    for name in bare.columns:
        np.testing.assert_array_equal(bare[name], whole[name])


def test_replays_read_ideal_sensors_whatever_noise_the_config_gives_them():
    log = run_routine(CONFIG, standard_routine(CONFIG)[:4], seed=2)
    noisy = CONFIG.model_copy(
        update={
            "overrides": {
                "sensor.motor.velocity_noise": 0.01,
                "sensor.imu.heading_noise_deg": 0.05,
                "sensor.rotation.noise_deg": 0.1,
            }
        }
    )
    plain, replayed = simulate(CONFIG, log), simulate(noisy, log)
    for name in plain.columns:
        np.testing.assert_array_equal(plain[name], replayed[name])


def test_the_drive_model_fits_several_logs_at_once():
    log = run_routine(CONFIG, standard_routine(CONFIG), seed=3)
    one, both = feedforward.fit(CONFIG, log), feedforward.fit_logs(CONFIG, [log, log])
    assert both.samples == 2 * one.samples
    assert (both.kS, both.kV, both.kA, both.kT) == pytest.approx((one.kS, one.kV, one.kA, one.kT))


def test_the_drive_model_reads_each_motors_speed_by_its_own_gearing():
    """The six-bar's sides: two blue motors and a 5.5 W one each, geared to turn the wheels as
    fast at its 200 rpm as they do at their 600. A side's wheel speed is the wheels', whichever
    motor's rpm it's read from."""
    config = load_robot(ROBOT_CAD)
    wheel_in = config.drivetrain.wheels[0].diameter_in
    per_rpm = 0.75 * math.pi * wheel_in / 60  # in/s for a blue motor's rpm, at 36:48
    ports = (-15, -14, -13, 8, 7, 10)
    names = ["time_ms", *(f"m{abs(p)}_{k}" for p in ports for k in ("mv", "rpm"))]
    rows = []
    for k in range(50):  # straight ahead, the blue motors at 480 rpm and the 5.5 W ones at 160
        row = [k * 10.0]
        for p in ports:
            way = 1 if p > 0 else -1  # (the left side's motors run reversed)
            row += [way * 8000.0, way * (160.0 if abs(p) in (15, 8) else 480.0)]
        rows.append(row)
    log = RobotLog.from_rows(names, rows, {})
    for _, _, speed, _, _ in feedforward.side_samples(config, log):
        assert speed == pytest.approx(np.full(50, 480 * per_rpm))
    sides = feedforward.sides(config)
    assert [p for p, _ in sides["left"]] == [-15, -14, -13]
    assert [v for _, v in sides["left"]] == pytest.approx([3 * per_rpm, per_rpm, per_rpm])
    assert [v for _, v in sides["right"]] == pytest.approx([3 * per_rpm, per_rpm, per_rpm])


def test_the_drive_model_reads_a_sides_voltage_from_its_11w_motors():
    """A 5.5 W motor's drive is held to 8 V (docs/models.md): told 12 V, the six-bar's 5.5 W
    motors log 8 where its blue ones log 12. The side was driven with the 12 V the blue motors
    say; a mean with the 5.5 W motor's said 10.67, which fitted the drive model to the wrong
    volts at speed. A drive of one kind: the mean of its motors', as ever."""
    config = load_robot(ROBOT_CAD)
    ports = (-15, -14, -13, 8, 7, 10)
    names = ["time_ms", *(f"m{abs(p)}_{k}" for p in ports for k in ("mv", "rpm"))]
    rows = []
    for k in range(50):  # straight ahead at 6 V, then at 12
        told = 6000.0 if k < 25 else 12000.0
        row = [k * 10.0]
        for p in ports:
            way, small = (1 if p > 0 else -1), abs(p) in (15, 8)  # (the left side reversed)
            row += [way * (min(told, 8000.0) if small else told), way * (100 if small else 300)]
        rows.append(row)
    log = RobotLog.from_rows(names, rows, {})
    samples = feedforward.side_samples(config, log)
    assert len(samples) == 2
    for _, volts, _, _, _ in samples:
        assert volts == pytest.approx(np.r_[np.full(25, 6.0), np.full(25, 12.0)])
    # one kind of motor: every motor's voltage counts, as it always has
    log = run_routine(CONFIG, standard_routine(CONFIG), seed=1)
    for (_, volts, _, _, _), ports in zip(
        feedforward.side_samples(CONFIG, log), ((1, 2, 3), (-4, -5, -6)), strict=True
    ):
        mean = np.nanmean([np.sign(p) * log[f"m{abs(p)}_mv"] / 1000.0 for p in ports], axis=0)
        np.testing.assert_array_equal(volts, mean)


def test_override_keys_are_written_as_quoted_locations():
    assert parse_location('overrides["wheel.omni.lateral_mu"]') == [
        "overrides",
        "wheel.omni.lateral_mu",
    ]
    text = "name: r  # the robot\nversion: 1\noverrides:\n  motor.free_current_a: 0.2\n"
    text = apply(text, [Change("set", 'overrides["motor.voltage_cap"]', 1.0)])
    assert "# the robot" in text
    assert yaml.safe_load(text)["overrides"] == {
        "motor.free_current_a": 0.2,
        "motor.voltage_cap": 1.0,
    }


# --- the fits, on data made to a known answer -------------------------------------------------


def test_imu_noise_comes_from_the_allan_variance_of_a_still_imu():
    rng = np.random.default_rng(4)
    n, dt = 60_000, 0.01  # 10 minutes, for a sharp answer
    heading, rate, walk = 0.01, 0.05, 0.0005
    bias = np.cumsum(rng.normal(0.0, walk * math.sqrt(dt), n))
    theta = np.cumsum((bias + rng.normal(0.0, rate, n)) * dt) + rng.normal(0.0, heading, n)
    found = imu_noise(theta, dt, 0.01)
    assert found["sensor.imu.heading_noise_deg"][0] == pytest.approx(heading, rel=0.05)
    assert found["sensor.imu.rate_noise_deg_s"][0] == pytest.approx(rate, rel=0.3)
    assert found["sensor.imu.bias_walk_deg_s"][0] == pytest.approx(walk, rel=0.5)


def free_spin_log(speeds: dict[str, float]) -> RobotLog:
    """A free spin's steady stretches, each motor at a fraction of its rated 600 rpm."""
    ports = [abs(p) for g in CONFIG.drivetrain.gearing.values() for p in g.motors]
    names = ["time_ms", *[f"m{p}_rpm" for p in ports]]
    rows, marks = [], []
    for k, (mark, fraction) in enumerate(speeds.items()):
        marks.append((k * 1500.0, mark))
        for t in range(k * 1500, (k + 1) * 1500, 10):
            rows.append([float(t)] + [fraction * 600.0] * len(ports))
    return RobotLog.from_rows(names, rows, {}, marks)


def test_a_free_spin_tells_whether_voltage_commands_are_capped():
    free = {"3 V": 0.27, "6 V": 0.56, "9 V": 0.85, "12 V": 1.13}
    capped = {**free, "12 V": 1.0}
    assert voltage_cap(CONFIG, free_spin_log(free))[0] == 0.0
    cap, why = voltage_cap(CONFIG, free_spin_log(capped))
    assert cap == 1.0 and "held to rated speed" in why
    assert voltage_cap(CONFIG, free_spin_log({"3 V": 0.27}))[0] is None


def test_a_free_spin_reads_the_11w_motors_and_not_the_5_5w_ones():
    """Phase 17.3: a 5.5 W motor's drive is held to 8 V, so it runs as fast at 9 V as at 12, at
    150% of its 200 rpm, which would read as a cap among capped blue motors. The free spin
    reads the 11 W motors alone; a drive of 5.5 W motors alone can't tell a cap."""
    gearing = CONFIG.drivetrain.gearing
    mixed = CONFIG.model_copy(
        update={
            "drivetrain": CONFIG.drivetrain.model_copy(
                update={
                    "gearing": {
                        name: g.model_copy(update={"motors_5_5w": (g.motors[-1],)})
                        for name, g in gearing.items()
                    }
                }
            )
        }
    )
    group, rated = spun_motors(mixed)
    assert group == "motor" and sorted(rated) == [1, 2, 4, 5]
    assert fits.rated_rpm(mixed)[3] == 200.0 and fits.rated_rpm(mixed)[1] == 600.0
    eleven = {"3 V": 0.27, "6 V": 0.56, "9 V": 0.85, "12 V": 1.0}  # capped
    small = {"3 V": 0.4, "6 V": 0.8, "9 V": 1.5, "12 V": 1.5}  # 8 V at 9 and 12 V
    names = ["time_ms", *[f"m{p}_rpm" for p in range(1, 7)]]
    rows, marks = [], []
    for k, mark in enumerate(eleven):
        marks.append((k * 1500.0, mark))
        for t in range(k * 1500, (k + 1) * 1500, 10):
            row = [eleven[mark] * 600.0] * 6
            row[2] = row[5] = small[mark] * 200.0  # ports 3 and 6
            rows.append([float(t), *row])
    log = RobotLog.from_rows(names, rows, {}, marks)
    assert voltage_cap(mixed, log)[0] == 1.0
    channels = {
        c.name: c.scale for c in fit_module.channels(mixed, log) if c.group == "motor velocity"
    }
    assert channels["m3_rpm"] == 2.0 and channels["m1_rpm"] == 6.0  # 1% of each one's rated
    only_small = mixed.model_copy(
        update={
            "drivetrain": mixed.drivetrain.model_copy(
                update={
                    "gearing": {
                        name: g.model_copy(update={"cartridge": "5.5w", "motors_5_5w": ()})
                        for name, g in gearing.items()
                    }
                }
            )
        }
    )
    assert spun_motors(only_small)[0] == "motor_5_5w"
    cap, why = voltage_cap(only_small, log)
    assert cap is None and "held to 8 V" in why


def made_readings(rng, n=6000) -> Readings:
    """A sensor's sweep readings, made by the sensor model with known values."""
    true = rng.uniform(150.0, 3000.0, n)
    angle = rng.uniform(0.0, 89.0, n)
    reading = true + rng.normal(0.0, 1.0, n) * np.where(true < 200, 1.5, 0.003 * true)
    glancing = (angle > 45.0) & (true > 1500.0) & (rng.random(n) < 0.9)
    gone = (true > 2300.0) | glancing
    reading = np.where(gone, np.nan, np.round(reading))
    lost = 8.0 * np.maximum(true / 1000.0 - 0.2, 0.0) + 0.25 * angle
    confidence = np.where(gone, 0.0, np.clip(np.round(63 - lost), 0, 63))
    order = np.argsort(angle)  # a slow sweep: neighbouring readings meet the same surface
    true, angle, reading, confidence = true[order], angle[order], reading[order], confidence[order]
    return Readings(
        port=1,
        time_ms=np.arange(n) * 33.0,
        reading=reading,
        confidence=confidence,
        true_mm=true,
        angle=angle,
        new=np.ones(n, dtype=bool),
        sweep=np.zeros(n, dtype=int),
    )


def test_the_distance_fits_find_the_noise_range_misses_and_confidence():
    r = made_readings(np.random.default_rng(5))
    spec = sensor_spec("distance")
    reach, known, _ = fits._range([r], spec)
    assert reach == pytest.approx(2300.0, abs=50) and known == fits.RANGE_SD_MM
    # with nothing read or missed near where it ends, that's as well as it's known
    gap = (r.true_mm < 2150) | (r.true_mm > 2550)
    kept = {k: getattr(r, k)[gap] for k in ("time_ms", "reading", "confidence", "true_mm")}
    some = Readings(1, **kept, angle=r.angle[gap], new=r.new[gap], sweep=r.sweep[gap])
    reach, known, _ = fits._range([some], spec)
    assert 2150 < reach < 2550 and known == pytest.approx(400 / math.sqrt(12), rel=0.15)
    glancing = fits._glancing([r], reach)
    assert glancing["miss"] == pytest.approx(0.9, abs=0.05)
    assert glancing["deg"] == pytest.approx(45.0, abs=2.5)
    assert glancing["mm"] == pytest.approx(1500.0, abs=100)
    confidence = fits._confidence([r])
    assert confidence["sensor.distance.confidence_per_m"][0] == pytest.approx(8.0, rel=0.05)
    assert confidence["sensor.distance.confidence_per_deg"][0] == pytest.approx(0.25, rel=0.05)


@pytest.mark.parametrize(
    ("back", "furthest", "said"),
    [
        (lambda mm: mm < 2500, 2100.0, "at least"),  # every beam the sweeps sent came back
        (lambda mm: np.clip((2600 - mm) / 600, 0, 1), 2600.0, "no one range"),
        (lambda mm: np.where(mm < 2000, 1.0, 0.5), 2600.0, "no one range"),
    ],
)
def test_a_range_the_sweeps_cant_tell_isnt_certain(back, furthest, said):
    """It was certain to 25 mm whatever the beams did: written as the furthest that came back
    where all of them did, and as a place where they'd stop where they faded out."""
    for seed in range(3):
        rng = np.random.default_rng(seed)
        true = rng.uniform(200, furthest, 1500)
        none = np.zeros(1500, dtype=int)
        r = Readings(
            port=1,
            time_ms=np.arange(1500) * 33.0,
            reading=np.where(rng.random(1500) < back(true), true, np.nan),
            confidence=np.full(1500, 63.0),
            true_mm=true,
            angle=np.zeros(1500),
            new=np.ones(1500, dtype=bool),
            sweep=none,
        )
        _, known, how = fits._range([r], sensor_spec("distance"))
        assert known > fits.TOLERANCE_OF["sensor.distance.max_range_mm"] and said in how, how


@pytest.mark.parametrize("lost", [0.0, 0.1])
def test_a_range_that_ends_is_found_however_many_beams_are_lost(lost):
    rng = np.random.default_rng(1)
    true = rng.uniform(200, 2900, 3000)
    back = (true < 2300) & (rng.random(3000) >= lost)
    r = Readings(
        port=1,
        time_ms=np.arange(3000) * 33.0,
        reading=np.where(back, true, np.nan),
        confidence=np.full(3000, 63.0),
        true_mm=true,
        angle=np.zeros(3000),
        new=np.ones(3000, dtype=bool),
        sweep=np.zeros(3000, dtype=int),
    )
    reach, known, _ = fits._range([r], sensor_spec("distance"))
    assert reach == pytest.approx(2300, abs=20) and known <= 1.5 * fits.RANGE_SD_MM


def test_a_miss_logged_in_several_rows_is_one_miss():
    """The program logs every 10 ms and a sensor reads every 33: each beam, missed or not, is in
    three rows or four. Taken as that many beams, a rate looked twice as sure as it was."""
    r = made_readings(np.random.default_rng(5), n=1500)
    held = {k: np.repeat(v, 3) for k, v in vars(r).items() if isinstance(v, np.ndarray)}
    held["new"] = np.tile([True, False, False], 1500)
    once, thrice = fits._glancing([r], 2300.0), fits._glancing([Readings(1, **held)], 2300.0)
    assert (thrice["miss"], thrice["deg"], thrice["mm"]) == (once["miss"], once["deg"], once["mm"])
    assert thrice["sd"] == pytest.approx(once["sd"], rel=0.02)
    assert thrice["n"] == pytest.approx(once["n"], abs=2)


def test_the_noise_comes_from_neighbouring_readings():
    rng = np.random.default_rng(6)
    n = 3000
    true = 1000.0 + 300.0 * np.sin(np.arange(n) / 200.0)  # a wall, slowly nearer and farther
    r = Readings(
        port=1,
        time_ms=np.arange(n) * 33.0,
        reading=np.round(true + rng.normal(0.0, 0.004 * true)),
        confidence=np.full(n, 60.0),
        true_mm=true,
        angle=np.full(n, 10.0),
        new=np.ones(n, dtype=bool),
        sweep=np.zeros(n, dtype=int),
    )
    found = fits._noise([r])
    assert found["sensor.distance.long_noise_fraction"][0] == pytest.approx(0.004, rel=0.1)


# --- the session's fit: what stops it --------------------------------------------------------


def session_of(tmp_path: Path, logs: list[RobotLog]) -> Session:
    session = Session.open(tmp_path / "session")
    for k, log in enumerate(logs, 1):
        sessions.add(session, log, log.to_csv().encode(), f"vexsim_{k:04d}_{log.info['test']}.csv")
    session.save()
    return session


def test_a_failed_device_check_stops_the_fit_saying_what_to_fix(tmp_path):
    failed = program_log("device_check", check="failed")
    failed.marks += [
        (0.0, "to fix: motor 9 runs backward: make it -9"),
        (0.0, "to fix: ports 1 and 8 are swapped"),
    ]
    session = session_of(tmp_path, [failed, program_log("free_spin", started=10)])
    with pytest.raises(SessionError) as caught:
        calibrate(CONFIG, session)
    assert "motor 9 runs backward" in str(caught.value) and "ports 1 and 8" in str(caught.value)


def test_a_session_without_a_device_check_or_a_test_it_needs_says_so(tmp_path):
    with pytest.raises(SessionError, match="no device check"):
        calibrate(CONFIG, session_of(tmp_path / "a", [program_log("free_spin")]))
    passed = program_log("device_check", check="passed")
    with pytest.raises(SessionError, match="no free spin"):
        calibrate(CONFIG, session_of(tmp_path / "b", [passed]))


def pushed(config, back=False, **counted) -> RobotLog:
    """A 96 in push, each drive motor turned as its gearing has it; ``counted``: by port (m14),
    what share of that the brain counted."""
    along = np.linspace(0.0, 96.0, 200)
    columns = {"time_ms": np.arange(200) * 10.0}
    for port, per_turn in inches_per_rev(config).items():
        share = counted.get(f"m{port}", 1.0)
        columns[f"m{port}_deg"] = (-1 if back else 1) * along / per_turn * 360 * share
    info = program_log("push").info | {"length_in": "96.0"}
    return RobotLog(columns, info=info | {"direction": "back" if back else "forward"})


def test_a_push_the_brain_counted_by_other_cartridges_stops_the_fit(tmp_path):
    """1239E's first session on the robot: its blue motors, which the program hadn't told the brain
    of, counted a third of their turns. The fit went on, and had its 2.75 in wheels 6.2 in."""
    third = dict.fromkeys(("m14", "m13", "m7", "m10"), 1 / 3)
    pushes = [(types.SimpleNamespace(file="push.csv"), pushed(SIX_BAR, **third))]
    with pytest.raises(SessionError) as caught:
        fits.check_cartridges(SIX_BAR, pushes)
    said = str(caught.value)
    assert "motors 7, 10, 13 and 14 counted 0.33 times" in said and "write it again" in said

    # as they are, or by wheels a tenth off and a lane lined up by eye: nothing to say
    fits.check_cartridges(SIX_BAR, [(None, pushed(SIX_BAR)), (None, pushed(SIX_BAR, back=True))])
    near = {f"m{port}": 1.15 for port in inches_per_rev(SIX_BAR)}
    fits.check_cartridges(SIX_BAR, [(None, pushed(SIX_BAR, **near))])
    # an H-drive's strafing wheel, which a push doesn't turn, isn't one
    hdrive = load_robot(ROOT / "examples" / "robots" / "hdrive_5m.yaml")
    (strafing,) = (abs(p) for p in hdrive.drivetrain.gearing["strafe"].motors)
    fits.check_cartridges(hdrive, [(None, pushed(hdrive, **{f"m{strafing}": 0.01}))])

    # the whole session's fit stops there, before it has fitted anything
    logs = [program_log("device_check", check="passed"), program_log("free_spin", started=10)]
    session = session_of(tmp_path, [*logs, pushed(CONFIG, m1=1 / 3)])
    with pytest.raises(SessionError, match="motor 1 counted 0.33 times"):
        calibrate(CONFIG, session)


def test_a_session_of_another_robot_isnt_fitted_to_this_one(tmp_path):
    passed = program_log("device_check", check="passed", robot="Another robot")
    with pytest.raises(SessionError, match="Another robot"):
        calibrate(CONFIG, session_of(tmp_path, [passed]))


def test_calibrate_command_stops_at_a_failed_device_check(tmp_path, capsys):
    failed = program_log("device_check", check="failed")
    failed.marks.append((0.0, "to fix: IMU: it reads turns backward"))
    session = session_of(tmp_path, [failed])
    assert main(["calibrate", str(EXAMPLE_ROBOT), str(session.folder)]) != 0
    assert "IMU: it reads turns backward" in capsys.readouterr().out


# --- the report and --apply -------------------------------------------------------------------


def a_calibration(config) -> Calibration:
    imu = next(s for s in config.sensors if s.type == "imu")
    steps = [
        Step(
            "Free spin: the motors",
            values=[
                Value("motor.voltage_cap", 0.0, 1.0, 0.0, 0.02),
                Value("motor.natural_free_rpm", 121.0, 121.05, 0.05, 1.21),  # the same
            ],
        ),
        Step(
            "IMU: scale error, noise and drift",
            values=[
                Value(f"sensors.{imu.port}.scale_error", math.nan, 0.004, 0.0002, 0.0005),
                Value("sensor.imu.bias_walk_deg_s", 0.0005, 0.0001, 0.005, 0.00005),  # not pinned
            ],
        ),
        Step(
            "Push: wheel diameters",
            values=[Value("wheels.left.diameter_in", 3.25, 3.21, 0.002, 0.016)],
            warnings=["the left wheels look worn"],
        ),
    ]
    return Calibration(
        robot=config.name,
        session=Path("sessions/first"),
        steps=steps,
        config=config,
        overrides={"motor.voltage_cap": 1.0},
        diameters={"left": 3.21},
        tracking={},
        imu_scales={imu.port: 0.004},
    )


def test_apply_writes_only_what_the_logs_pin_down_and_changed():
    calibration = a_calibration(CONFIG)
    writes = changes(CONFIG, calibration)
    where = {w.location: w.value for w in writes}
    imu = next(i for i, s in enumerate(CONFIG.sensors) if s.type == "imu")
    left = [
        i
        for i, w in enumerate(CONFIG.drivetrain.wheels)
        if w.name in CONFIG.drivetrain.gearing["left"].wheels
    ]
    assert where == {
        'overrides["motor.voltage_cap"]': 1.0,
        f"sensors[{imu}].scale_error": 0.004,
        **{f"drivetrain.wheels[{i}].diameter_in": 3.21 for i in left},
    }
    notes = {v.key: why_not(v) for s in calibration.steps for v in s.values}
    assert "the same" in notes["motor.natural_free_rpm"]
    assert "don't pin it down" in notes["sensor.imu.bias_walk_deg_s"]


def test_apply_keeps_every_comment_and_names_the_session(tmp_path):
    text = EXAMPLE_ROBOT.read_text(encoding="utf-8")
    writes = changes(CONFIG, a_calibration(CONFIG))
    once = apply_changes(text, writes, "first", "2026-11-01")
    comments = [line.strip() for line in text.splitlines() if line.strip().startswith("#")]
    for comment in comments:
        assert comment in once
    assert f"{STAMP}first on 2026-11-01" in once
    path = tmp_path / "robot.yaml"
    path.write_text(once, encoding="utf-8")
    report = validate_robot(str(path))
    assert report.ok, report.issues
    assert report.config.overrides["motor.voltage_cap"] == 1.0
    assert {
        w.diameter_in for w in report.config.drivetrain.wheels if w.name in ("lf", "lm", "lb")
    } == {3.21}
    twice = apply_changes(once, writes, "second", "2026-11-02")
    assert twice.count(STAMP) == 1 and "second on 2026-11-02" in twice


def test_the_report_says_what_was_found_and_why_some_isnt_written():
    calibration = a_calibration(CONFIG)
    writes = changes(CONFIG, calibration)
    text = report_text(CONFIG, calibration, writes, {}, when="2026-11-01")
    assert text.startswith(f"# Calibration of {CONFIG.name}")
    assert "the left wheels look worn" in text
    assert 'overrides["motor.voltage_cap"]' in text
    assert "don't pin it down" in text and "the same as the config's" in text
    assert "ChassisConfig" not in text
    # the drive model it fitted, as a route takes it and as an FBLib project does
    calibration.drive = feedforward.characterize(CONFIG)
    text = report_text(CONFIG, calibration, writes, {}, when="2026-11-01")
    assert f"    {feedforward.drive_section(calibration.drive)}\n" in text
    cpp = feedforward.drive_cpp(CONFIG, calibration.drive)
    said = "`ChassisConfig` after any `stallTimeoutMs`, in place of its own"
    limit = "its maxLateralAccel is the config's, not measured on the robot"  # (it gives one)
    assert f"{said} ({limit}):\n\n    {cpp}\n" in text
    assert [w for w in writes if isinstance(w, Write)]


def test_calibrate_finds_the_sessions_field_by_the_name_its_logs_give(tmp_path, capsys):
    from vexsim.cli import _session_field

    # (a session's field: the six-bar's sessions are on an empty one)
    session = Session(
        tmp_path, field_name=load_field(ROOT / "examples" / "fields" / "v5rc_empty.yaml").name
    )
    field = _session_field(session, str(ROBOT_CAD), None)
    assert field is not None and field.name == session.field_name
    assert "v5rc_empty.yaml" in capsys.readouterr().out
    assert (
        _session_field(Session(tmp_path, field_name="No such field"), str(ROBOT_CAD), None) is None
    )


# --- the distance sweeps: where the robot was, and each sensor's scale and delay --------------

# The six-bar on its corner wheels alone. Nothing in its middle holds it there as it turns, so it
# turns about a point several inches from it, which is what these sweeps have to find
SIX_BAR = on_four_wheels(load_robot(ROBOT_CAD))
EMPTY = load_field(ROOT / "examples" / "fields" / "v5rc_empty.yaml")
SPOTS = ((-48.0, 24.0, 0.0), (6.0, 48.0, 0.0))
IMU_AGE_MS = 10.0  # its latency and half its period, as the fit takes it


def turning(back: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """A sweep's heading (deg from where it began) at each ms: up to 60 deg/s, one turn
    counterclockwise, half a second still, and back the same way (``back``)."""
    rate = np.r_[np.linspace(0, 60, 300), np.full(5_700, 60.0), np.linspace(60, 0, 300)]
    parts = [rate, np.zeros(500)]
    if back:
        parts += [-rate, np.zeros(500)]
    turned = np.cumsum(np.concatenate(parts)) / 1000.0
    return np.arange(len(turned), dtype=float), turned


def made_sweep(
    config,
    spot,
    *,
    about=(-3.4, 0.3),
    beams=None,
    put=(0.0, 0.0, 0.0),
    moved=None,
    back=True,
    field=EMPTY,
    seed=0,
):
    """A sweep as the calibration program logs it, of a robot that comes to turn about the point
    ``about`` (in, its own frame), an inch from its middle at first. ``beams``: a sensor's scale
    and delay (ms) by its port; ``put``: how far from its spot the robot was put (in, in, deg);
    ``moved``: sensors that aren't where the config says (by port: in, in, deg). The log, and the
    robot's true center at each of its rows."""
    rng = np.random.default_rng(seed)
    ms, turned = turning(back)
    way = np.cumsum(np.abs(np.gradient(turned)))
    settled = 1 - 0.7 * np.exp(-way / 60.0)
    h = np.radians(spot[2] + put[2] + turned)
    dh = np.gradient(h)
    px, py = about[0] * settled, about[1] * settled
    x = spot[0] + put[0] + np.cumsum((np.sin(h) * px + np.cos(h) * py) * dh)
    y = spot[1] + put[1] + np.cumsum((-np.cos(h) * px + np.sin(h) * py) * dh)
    rows = np.arange(0, len(ms), 10)
    imu = next(s for s in config.sensors if s.type == "imu")
    reads = turned * (1 + (imu.scale_error or 0.0)) + 0.01 * ms / 1000.0  # and it drifts a little
    columns = {
        "time_ms": ms[rows],
        f"imu{imu.port}_deg": -np.interp(ms[rows] - IMU_AGE_MS, ms, reads),
    }
    for sensor in config.sensors:
        if sensor.type != "distance":
            continue
        scale, delay = (beams or {}).get(sensor.port, (0.0, 10))
        dx, dy, dheading = (moved or {}).get(sensor.port, (0.0, 0.0, 0.0))
        real = sensor.model_copy(
            update={
                "pos_in": (sensor.pos_in[0] + dx, sensor.pos_in[1] + dy),
                "heading_deg": sensor.heading_deg + dheading,
            }
        )
        taken = np.arange(int(rng.integers(0, 33)), len(ms) - delay, 33)
        mm = 25.4 * sweep_fit.ranges_in(field, real, x[taken], y[taken], h[taken])
        mm = np.round(mm * (1 + scale) * (1 + rng.normal(0.0, 0.003, len(taken))))
        last = np.searchsorted(taken + delay, ms[rows], side="right") - 1
        columns[f"d{sensor.port}_mm"] = np.where(last >= 0, mm[np.maximum(last, 0)], np.nan)
    walls = " ".join("1" if v > 0 else "-1" for v in spot[:2])  # measured from the nearer ones
    info = {"spot": " ".join(map(str, spot)), "spot_from": walls, "field_in": "144.0 144.0"}
    return RobotLog(columns, info=info), np.column_stack([x, y])[rows]


def swept(config, made, field=EMPTY, pushes=()):
    """The distance step of a session with these sweeps, and these pushes."""
    runs = [(types.SimpleNamespace(file=f"sweep_{k}.csv"), log) for k, (log, _) in enumerate(made)]
    return fits.fit_distance(config, field, runs, pushes=[(None, log) for log in pushes])[1]


def made_push(
    config,
    *,
    beams=None,
    field=EMPTY,
    lane=(None, 0.0, 0.0),
    length=96.0,
    turned=0.0,
    moved=None,
    back=False,
    tracking=True,
    seed=0,
):
    """The push as the calibration program logs it: 96 in along a lane, or back, with the sensors
    that face along it reading what's there. ``lane``: where it starts (in, in; None: 24 in from
    the -x wall) and its way (deg). ``length``: how long it really is; ``turned``: how far the
    robot turns on it (deg); ``moved``: sensors that don't face where the config says (deg)."""
    rng = np.random.default_rng(seed)
    ms = np.arange(10_000, dtype=float)
    part = 0.5 * (1 - np.cos(np.pi * np.clip((ms - 1000) / 8000, 0, 1)))  # by a hand
    gone, along = part * length, (1 - part if back else part)
    x0 = 24.0 - field.size_in[0] / 2 if lane[0] is None else lane[0]
    way = math.radians(lane[2])
    x = x0 + along * length * math.cos(way)
    y = lane[1] + along * length * math.sin(way)
    heading = way + np.radians(turned) * along
    rows = np.arange(0, len(ms), 10)
    sign = -1 if back else 1
    columns = {"time_ms": ms[rows]}
    for sensor in config.sensors:
        if sensor.type == "imu":
            degrees = np.degrees(heading - heading[0]) * (1 + (sensor.scale_error or 0.0))
            columns[f"imu{sensor.port}_deg"] = -degrees[rows]
    for port in (p for ports in fits.drive_ports(config).values() for p in ports):
        columns[f"m{port}_deg"] = sign * gone[rows] / (2.7 * math.pi) * 360 * 1.02
    for sensor in config.sensors:
        if sensor.type == "rotation" and tracking:
            columns[f"r{sensor.port}_cdeg"] = np.round(sign * gone[rows] / (2.75 * math.pi) * 36000)
        if sensor.type != "distance":
            continue
        off = (moved or {}).get(sensor.port, 0.0)
        real = sensor.model_copy(update={"heading_deg": sensor.heading_deg + off})
        scale, delay = (beams or {}).get(sensor.port, (0.0, 10))
        taken = np.arange(int(rng.integers(0, 33)), len(ms) - delay, 33)
        mm = 25.4 * sweep_fit.ranges_in(field, real, x[taken], y[taken], heading[taken])
        read = np.round(mm * (1 + scale) * (1 + rng.normal(0.0, 0.003, len(taken))))
        read[mm > 2300] = np.nan
        last = np.searchsorted(taken + delay, ms[rows], side="right") - 1
        columns[f"d{sensor.port}_mm"] = np.where(last >= 0, read[np.maximum(last, 0)], np.nan)
    info = {"length_in": "96.0", "direction": "back" if back else "forward"}
    if lane[0] is None:  # by the config: its start line is measured from the -x wall
        info |= {"spot": f"-48.0 {lane[1]} 0.0", "spot_from": "-1 0", "field_in": "144.0 144.0"}
    else:
        info |= {"spot": " ".join(map(str, lane)), "spot_from": "-1 -1"}
    return RobotLog(columns, info=info)


def there_and_back(config, **how):
    return [made_push(config, back=back, seed=int(back), **how) for back in (False, True)]


HIDDEN = {
    2: (0.02, 25),
    21: (-0.015, 12),
    3: (0.0, 31),
    5: (0.01, 8),
    4: (-0.02, 19),
    11: (0.005, 36),
}


def test_the_sweeps_say_where_the_robot_turned_and_each_sensors_scale_and_delay():
    """A robot whose weight is over its back axle turns about a point there, several inches from
    its middle: nothing in the config says so, or how grippy its wheels are, and the readings do."""
    made = [made_sweep(SIX_BAR, spot, beams=HIDDEN, seed=k) for k, spot in enumerate(SPOTS)]
    runs = [(None, log) for log, _ in made]
    found = fits.follow_sweeps(SIX_BAR, EMPTY, runs)
    for turn, (_, truth) in zip(found.turns.values(), made, strict=True):
        went = np.max(np.hypot(*(truth - truth[0]).T))
        assert went > 5.5 and turn.moved_in == pytest.approx(went, abs=0.5)
        at = np.interp(turn.log.time_ms - IMU_AGE_MS, turn.log.time_ms, np.arange(len(truth)))
        there = truth[np.round(at).astype(int)]
        assert np.sqrt(np.mean((turn.x - there[:, 0]) ** 2 + (turn.y - there[:, 1]) ** 2)) < 0.4
    step = swept(SIX_BAR, made)
    assert not step.warnings
    assert sum("center moved up to" in note for note in step.notes) == 2
    for port, (scale, delay) in HIDDEN.items():
        s, late = step.value(f"sensors.{port}.scale"), step.value(f"sensors.{port}.latency_ms")
        assert s.pinned and s.after == pytest.approx(scale, abs=s.tolerance), port
        assert late.pinned and late.after == pytest.approx(delay, abs=late.tolerance), port


def test_a_robot_put_down_by_hand_is_found_where_it_was():
    """Half an inch and a degree off its spot, its sensors measured with a ruler, its IMU's scale
    never measured: none of it goes into the sensors' scales."""
    made = [
        made_sweep(
            SIX_BAR,
            spot,
            beams=HIDDEN,
            put=put,
            moved={2: (0.2, -0.1, 0.8), 3: (0.0, 0.2, -1.0), 11: (-0.15, 0.1, 0.5)},
            seed=k,
        )
        for k, (spot, put) in enumerate(
            zip(SPOTS, ((0.5, -0.3, 0.9), (-0.4, 0.4, -0.7)), strict=True)
        )
    ]
    imu = next(s for s in SIX_BAR.sensors if s.type == "imu")
    unmeasured = SIX_BAR.model_copy(
        update={
            "sensors": tuple(
                s.model_copy(update={"scale_error": imu.scale_error + 0.008}) if s is imu else s
                for s in SIX_BAR.sensors
            )
        }
    )
    step = swept(unmeasured, made)
    assert not step.warnings
    for port, (scale, delay) in HIDDEN.items():
        s, late = step.value(f"sensors.{port}.scale"), step.value(f"sensors.{port}.latency_ms")
        assert s.after == pytest.approx(scale, abs=0.004), port
        assert late.after == pytest.approx(delay, abs=6), port


# --- the tracking wheels: placed by the point the robot turned about ---------------------------


def with_wheels(across: float, back: float):
    """The six-bar with a second tracking wheel, sideways, like most four-wheel robots that have
    one: the forward one this far to the right of its middle, and the sideways one this far
    behind it."""
    text = SIX_BAR.model_dump(mode="json", exclude_unset=True)
    forward = next(s for s in text["sensors"] if s["port"] == 9)["tracking_wheel"]
    forward["pos_in"] = [forward["pos_in"][0], -across]
    wheel = {"pos_in": [-back, 1.0], "heading_deg": 90, "diameter_in": 2.75}
    text["sensors"].append({"type": "rotation", "port": 12, "tracking_wheel": wheel})
    return load_robot(text)


def carried(config, made, spot):
    """A made sweep's log with each tracking wheel's reading, as the robot carried it."""
    log, center = made
    heading = np.radians(spot[2]) + np.radians(turning()[1][::10])
    steps = np.diff(center, axis=0, prepend=center[:1])
    turned = np.diff(heading, prepend=heading[:1])
    columns = dict(log.columns)
    for sensor in config.sensors:
        if sensor.type != "rotation":
            continue
        wheel = sensor.tracking_wheel
        way = heading + math.radians(wheel.heading_deg)
        beta, (x, y) = math.radians(wheel.heading_deg), wheel.pos_in
        rolled = steps[:, 0] * np.cos(way) + steps[:, 1] * np.sin(way)
        rolled = np.cumsum(rolled + turned * (x * math.sin(beta) - y * math.cos(beta)))
        turns = rolled / (math.pi * wheel.diameter_in) * (-1 if sensor.reversed else 1)
        rows = np.maximum(np.arange(len(turns)) - round(IMU_AGE_MS / 10), 0)
        columns[f"r{sensor.port}_cdeg"] = np.round(36000 * turns[rows])
    return RobotLog(columns, info=log.info)


def balance(height: float, left: float, sure: float = 0.02) -> list[str]:
    """What the drive's step warns of, with the robot found to balance there (its config: 5.55 in
    up, in its middle)."""
    step = fits.Step("Drive")
    step.values = [
        fits.Value("body.cg_in[1]", 0.0, left, sure, 0.15),
        fits.Value("body.cg_in[2]", 5.55, height, 0.45, 0.15),
    ]
    fits.say_balance(step)
    return step.warnings


def test_a_balance_point_that_cant_be_right_is_said():
    """The logs check how high a robot balances, no better than tipping it does, so that isn't
    written; and one side that drags looks like weight on that side."""
    assert balance(6.3, 0.9) == []
    (high,) = balance(7.1, 0.0)
    assert "balances 7.1 in above the floor, and its config says 5.55" in high and "tip it" in high
    (left,) = balance(5.5, 1.2)
    assert "1.2 in further to its left" in left and "rub or drag" in left
    assert "to its right" in balance(5.5, -1.2)[0]
    assert balance(5.5, 1.2, sure=0.3) == []  # (not certain: nothing is written either)


def driven(*tests) -> list:
    """These driving tests of the example robot: the run and its log, each."""
    steps = drive_tests(CONFIG)
    return [
        (
            types.SimpleNamespace(file=f"{n}_{test}.csv", test=test),
            run_routine(CONFIG, steps[test], seed=n, noise="ideal"),
        )
        for n, test in enumerate(tests)
    ]


def test_without_an_arc_where_it_balances_stays_as_the_config_has_it():
    """Straight runs left the grip sideways, the rollers' speed and the balance point to make up
    for each other. The fit found some that suited them, 2 in and six times off, was sure of
    each, and the run it was checked with matched: that was a straight one as well."""
    _, step, held = fits.fit_drive(CONFIG, driven("straight", "straight"), max_iterations=1)
    assert not any(step.value(key) for key in (*BODY, "wheel.omni.lateral_velocity_m_s"))
    assert not step.value("wheel.omni.lateral_mu").pinned
    assert any("no arc to fit" in note for note in step.notes) and held.matches


def test_a_balance_point_that_doesnt_explain_the_runs_is_looked_for_further_off(monkeypatch):
    """A robot turns near the axle with more weight on it, so a fit that begins with the weight
    on the other one can end there. It said so of a robot 1.7 in off, and was certain."""
    runs = driven("arc", "arc")
    sims, starts = [log for _, log in runs[:1]], []
    ends = {0.0: (0.6, 9.0), -1.5: (-1.7, 1.0), 1.5: (0.7, 8.0)}  # where each ends, what's left

    def fit(config, logs, parameters, **_):
        begun = config.body.cg_in[0]
        starts.append(begun)
        ahead, cost = ends[begun]
        names = [*parameters, *BODY]
        after = {name: fits.current_value(config, name) for name in names} | {BODY[0]: ahead}
        sure = dict.fromkeys(names, 1e-3)
        return FitResult(names, after, after, sure, {}, {}, 1, 1, 10, 0, sims_after=sims, cost=cost)

    left = {0.6: 4.0, -1.7: 1.0}
    unexplained = lambda config, runs, result: left[result.after[BODY[0]]]  # noqa: E731
    monkeypatch.setattr(fits, "fit_logs", fit)
    monkeypatch.setattr(fits, "_unexplained", unexplained)
    monkeypatch.setattr(fits, "as_configured", lambda *_, **__: fit(CONFIG, [], []))
    _, step, _ = fits.fit_drive(CONFIG, runs)
    assert starts == [0.0, -1.5, 1.5, 0.0] and step.value(BODY[0]).after == -1.7
    assert step.value(BODY[0]).pinned
    height = step.value(BODY[2])  # (which the logs only check, however sure of it they are)
    assert not height.pinned and "tip the robot" in height.note and why_not(height)

    # nothing explains them: it's known that much less well (and the second round doesn't look)
    starts.clear()
    _, step, _ = fits.fit_drive(CONFIG, runs, look_around=False)
    assert starts == [0.0, 0.0]
    assert step.value(BODY[0]).uncertainty == pytest.approx(1e-3 * 4 / fits.NOISE_MARGIN)
    assert any("4.0 times the sensors' noise" in note for note in step.notes)


def test_a_push_leaves_out_a_wheel_it_doesnt_turn():
    """An H-drive's strafing wheel rolls across the push. It came out as 0 in across, certain."""
    config = load_robot(ROOT / "examples" / "robots" / "hdrive_5m.yaml")
    across = fits.drive_ports(config)["strafe"]
    runs = []
    for back in (False, True):
        log = made_push(config, back=back, seed=int(back))
        for port in across:  # (it hardly moves, on a bearing that isn't quite free)
            log.columns[f"m{port}_deg"] = 0.01 * log.columns[f"m{port}_deg"]
        runs.append((types.SimpleNamespace(file=f"push_{back}.csv"), log))
    diameters, _, step = fits.fit_push(config, runs)
    of = {w.name: w.diameter_in for w in config.drivetrain.wheels}
    assert diameters["strafe"] == of[config.drivetrain.gearing["strafe"].wheels[0]]
    assert [v.key for v in step.values if v.key.startswith("wheels.")] == [
        "wheels.left.diameter_in",
        "wheels.right.diameter_in",
    ]
    assert any("doesn't turn the strafe wheels" in note for note in step.notes)


def test_tracking_wheels_are_placed_whatever_the_configs_balance_point():
    """A robot on four omni wheels turns about a point near the axle with more weight on it. With
    its balance point 0.4 in from where its config says that's another axle, 6 in away, and the
    spin replayed turns about the wrong one. The drive's own wheels still say how far to the side
    it turned, which places a wheel that rolls forward; how far ahead it did takes the sweeps."""
    config, built = with_wheels(0.0, 3.0), with_wheels(0.3, 3.3)
    spin = run_routine(balanced(built, 0.4), [Drive("spin", 5.0, turn=0.3)], noise="ideal")
    run = types.SimpleNamespace(file="slow_spin.csv")
    found, step = fits.fit_tracking(config, (run, spin))
    forward, sideways = step.values
    assert forward.pinned and forward.after == pytest.approx(-0.3, abs=0.1)
    assert found == {9: {"pos_in": (0.14, forward.after)}}  # (as far ahead as configured)
    assert not sideways.pinned and abs(sideways.after + 3.3) > 1  # what the replay made of it
    assert any("tracking wheel 12" in note and "turned about" in note for note in step.notes)

    made = [made_sweep(SIX_BAR, spot, seed=k) for k, spot in enumerate(SPOTS)]
    logs = [carried(built, m, spot) for m, spot in zip(made, SPOTS, strict=True)]
    followed = fits.follow_sweeps(config, EMPTY, [(None, log) for log in logs])
    found, step = fits.fit_tracking(config, (run, spin), swept=followed)
    forward, sideways = step.values
    assert forward.pinned and forward.after == pytest.approx(-0.3, abs=0.1)
    assert sideways.pinned and sideways.after == pytest.approx(-3.3, abs=0.1)
    assert found[12]["pos_in"] == (sideways.after, 1.0)


def one_sensor():
    kept = tuple(s for s in SIX_BAR.sensors if s.type != "distance" or s.port == 2)
    return SIX_BAR.model_copy(update={"sensors": kept})


def test_a_sweep_one_way_cant_tell_a_late_sensor_from_a_crooked_one():
    """Turning one way, a sensor mounted a degree off reads as one 17 ms late. A session from
    before the sweeps turned back still gives its scales; its delays aren't written."""
    config = one_sensor()
    both, one_way = (
        swept(config, [made_sweep(config, spot, beams=HIDDEN, back=back) for spot in SPOTS])
        for back in (True, False)
    )
    late = both.value("sensors.2.latency_ms")
    assert late.pinned and late.after == pytest.approx(25, abs=late.tolerance)
    unsure = one_way.value("sensors.2.latency_ms")
    assert not unsure.pinned and unsure.uncertainty > 2 * late.uncertainty


def test_a_sensor_that_isnt_where_the_config_says_is_named_and_not_written():
    made = [
        made_sweep(
            SIX_BAR, spot, beams=HIDDEN, moved={5: (0.0, 1.5, 0.0), 4: (0.0, 0.0, 6.0)}, seed=k
        )
        for k, spot in enumerate(SPOTS)
    ]
    step = swept(SIX_BAR, made)
    assert len(step.warnings) == 2, step.warnings
    assert any("port 5 looks to be" in w and "in away" in w for w in step.warnings)
    assert any("port 4 looks to be turned" in w and "counterclockwise" in w for w in step.warnings)
    for port in HIDDEN:
        crooked = port in (4, 5)
        assert step.value(f"sensors.{port}.scale").pinned is not crooked, port
        assert step.value(f"sensors.{port}.latency_ms").pinned is not crooked, port


def test_a_robot_that_wasnt_on_its_spot_is_named():
    made = [
        made_sweep(SIX_BAR, spot, beams=HIDDEN, put=put, seed=k)
        for k, (spot, put) in enumerate(zip(SPOTS, ((3.0, 0.0, 0.0), (0.0, 0.0, 0.0)), strict=True))
    ]
    (warning,) = swept(SIX_BAR, made).warnings
    assert warning.startswith("sweep 1 looks to have begun") and "from its spot" in warning


def test_a_biased_sensor_is_flagged_and_its_scale_not_written():
    beams = {**HIDDEN, 4: (0.12, 19)}
    made = [made_sweep(SIX_BAR, spot, beams=beams, seed=k) for k, spot in enumerate(SPOTS)]
    step = swept(SIX_BAR, made, pushes=there_and_back(SIX_BAR, beams=beams))
    assert any("port 4 reads 12% off" in w for w in step.warnings), step.warnings
    assert not step.value("sensors.4.scale").pinned
    others = [w for w in step.warnings if "port 4" not in w]
    assert not others and step.value("sensors.2.scale").pinned


def on_a_field(size):
    """The field as it is, and sweeps on it from spots the student measures from the walls."""
    real = EMPTY.model_copy(update={"size_in": (size, size)})
    out = (144.0 - size) / 2  # (each from the two it's nearer, in from the config's 144)
    made = [
        made_sweep(SIX_BAR, spot, beams=HIDDEN, field=real, seed=k, put=(*put, 0.0))
        for k, (spot, put) in enumerate(zip(SPOTS, ((out, -out), (-out, -out)), strict=True))
    ]
    return real, made


def scales_of(step) -> dict:
    """Each sensor's scale as the step found it, and how far that is from the truth."""
    values = {port: step.value(f"sensors.{port}.scale") for port in HIDDEN}
    return {port: (v, abs(v.after - HIDDEN[port][0])) for port, v in values.items()}


@pytest.mark.parametrize("size", [143.0, 140.4])
def test_a_field_that_isnt_the_size_its_config_says_is_measured(size):
    """Turning on the spot, sensors that all read 2.5% short see just what they'd see on a field
    2.5% smaller, and 1239E's field is, by its config's 144 in. Every scale came out that far
    off, and certain. The push tells: its lane was taped."""
    real, made = on_a_field(size)
    pushes = there_and_back(SIX_BAR, beams=HIDDEN, field=real)
    step = swept(SIX_BAR, made, pushes=pushes)
    (said,) = [w for w in step.warnings if "the field is about" in w]
    assert float(said.split("about ")[1].split(" in")[0]) == pytest.approx(size, abs=0.3)
    assert not any(v.pinned for v, _ in scales_of(step).values())  # (it could be the lane, too)
    # with its size put right, everything is found
    step = swept(SIX_BAR, made, field=real, pushes=pushes)
    assert not step.warnings
    assert all(v.pinned and off <= v.tolerance for v, off in scales_of(step).values())
    # the sweeps alone can't tell, and say so
    alone = swept(SIX_BAR, made)
    assert not any(v.pinned for v, _ in scales_of(alone).values())
    assert any("the sweeps can't tell which" in w for w in alone.warnings)


def test_a_smaller_field_isnt_missed_where_the_sensors_read_as_much_long():
    """Between them they read right, but the robot wasn't where its spot was measured to be."""
    real, _ = on_a_field(140.4)
    out = (144.0 - 140.4) / 2
    beams = {port: (0.025, late) for port, (_, late) in HIDDEN.items()}
    made = [
        made_sweep(SIX_BAR, spot, beams=beams, field=real, seed=k, put=(*put, 0.0))
        for k, (spot, put) in enumerate(zip(SPOTS, ((out, -out), (-out, -out)), strict=True))
    ]
    step = swept(SIX_BAR, made)
    assert all("from its spot" in w for w in step.warnings) and step.warnings
    assert not any(step.value(f"sensors.{port}.scale").pinned for port in HIDDEN)


def test_a_lane_taped_wrong_leaves_what_goes_by_it_open():
    """Two inches short: every scale came out 2% off, and certain, and so did the wheels."""
    _, made = on_a_field(144.0)
    pushes = there_and_back(SIX_BAR, beams=HIDDEN, length=94.0)
    step = swept(SIX_BAR, made, pushes=pushes)
    assert any("the lane's lines weren't as far apart" in w for w in step.warnings)
    assert not any(v.pinned for v, _ in scales_of(step).values())
    followed = fits.follow_sweeps(SIX_BAR, EMPTY, [(None, log) for log, _ in made])
    runs = [(types.SimpleNamespace(file="push.csv"), log) for log in pushes]
    fits.check_field(SIX_BAR, EMPTY, followed, runs)
    *_, wheels = fits.fit_push(SIX_BAR, runs, doubt=followed.lane_doubt)
    assert wheels.values and not any(v.pinned for v in wheels.values)
    *_, wheels = fits.fit_push(SIX_BAR, runs)  # (with no reason to doubt it)
    assert all(v.pinned for v in wheels.values)


@pytest.mark.parametrize("size", [144.0, 143.6, 143.2])
@pytest.mark.parametrize("tracking", [True, False])
def test_a_scale_is_as_certain_as_the_field_and_the_lane_make_it(size, tracking):
    """A field that's a little off by the push, but not clearly: it was taken to be the size its
    config says, to a quarter inch."""
    real, made = on_a_field(size)
    pushes = there_and_back(SIX_BAR, beams=HIDDEN, field=real, tracking=tracking)
    step = swept(SIX_BAR, made, pushes=pushes)
    for v, off in scales_of(step).values():
        assert off < 1.5 * v.uncertainty and (size < 144.0 or v.pinned)


def test_a_lane_at_an_angle_to_the_walls_says_little():
    """At 30 degrees a sensor that faces a degree aside, or a robot pushed a degree off its way,
    reads as one with 1% more scale. Every scale came out that far off, and certain."""
    _, made = on_a_field(144.0)
    beams = fits.follow_sweeps(SIX_BAR, EMPTY, [(None, log) for log, _ in made]).beams
    lane = (-42.0, -24.0, 30.0)
    for off in ({"turned": 1.0}, {"moved": {2: 1.0, 21: 1.0}}):
        pushes = there_and_back(SIX_BAR, beams=HIDDEN, lane=lane, **off)
        found, _ = fits.lane_scales(SIX_BAR, EMPTY, [(None, log) for log in pushes], beams)
        for port, (scale, known) in found.items():
            assert known > fits.LANE_TELLS and abs(scale - HIDDEN[port][0]) < 1.5 * known
        step = swept(SIX_BAR, made, pushes=pushes)
        assert all(off < v.tolerance for v, off in scales_of(step).values())


def test_the_push_lane_tells_the_scale_of_a_sensor_that_faces_along_it():
    log, _ = made_sweep(SIX_BAR, SPOTS[0], beams=HIDDEN)
    beams = fits.follow_sweeps(SIX_BAR, EMPTY, [(None, log)]).beams
    pushes = [(None, log) for log in there_and_back(SIX_BAR, beams=HIDDEN, turned=3.0)]
    found, lane = fits.lane_scales(SIX_BAR, EMPTY, pushes, beams)
    assert set(found) == {2, 21}  # ahead and behind
    for port, (scale, known) in found.items():
        assert scale == pytest.approx(HIDDEN[port][0], abs=0.0015) and known < 0.001
    assert lane == pytest.approx(fits.LANE_IN / 96)
    # by the drive's own wheels, which creep unevenly, less well
    pushes = [(None, made_push(SIX_BAR, beams=HIDDEN, tracking=False))]
    assert fits.lane_scales(SIX_BAR, EMPTY, pushes, beams)[1] > 1.5 * lane


def test_an_older_programs_push_doesnt_vouch_for_the_fields_size():
    """Its lane's end line was taped from the far wall: on a field an inch smaller the lane was
    an inch shorter, so the push seemed to say the field was right. Every scale came out 0.7%
    off, and certain."""
    real, made = on_a_field(143.0)
    pushes = there_and_back(SIX_BAR, beams=HIDDEN, field=real, length=95.0)
    for log in pushes:
        del log.info["spot_from"]
    step = swept(SIX_BAR, made, pushes=pushes)
    assert not any(v.pinned for v, _ in scales_of(step).values())
    *_, wheels = fits.fit_push(SIX_BAR, [(types.SimpleNamespace(file="push"), g) for g in pushes])
    assert not any(v.pinned for v in wheels.values)
    assert any("older calibration program" in note for note in wheels.notes)


def test_the_report_says_when_nothing_checked_the_fields_size():
    _, made = on_a_field(144.0)
    checked = swept(SIX_BAR, made, pushes=there_and_back(SIX_BAR, beams=HIDDEN))
    alone = swept(SIX_BAR, made)
    said = [any("was it measured?" in note for note in step.notes) for step in (checked, alone)]
    assert said == [False, True]


def test_a_push_done_again_stands_for_the_ones_before():
    logs = [types.SimpleNamespace(info={"direction": way}) for way in ("forward", "back")] * 2
    pushes = list(enumerate(logs))
    assert fits.last_pushes(pushes) == pushes[2:]
    assert fits.last_pushes(pushes[:3]) == pushes[2:3]  # (not back yet, on the new lane)
    assert fits.last_pushes(pushes[1:2]) == pushes[1:2] and fits.last_pushes([]) == []


@pytest.mark.parametrize("odd", ["silent", "stuck", "short"])
def test_a_sensor_or_a_sweep_that_says_nothing_doesnt_stop_the_fit(odd):
    """A sensor with no new reading in one sweep stopped it all with a NumPy error."""
    made = [made_sweep(SIX_BAR, spot, beams=HIDDEN, seed=k) for k, spot in enumerate(SPOTS)]
    log, _ = made[0]
    if odd == "short":
        made[0] = RobotLog({k: v[:5] for k, v in log.columns.items()}, info=log.info), None
    else:
        log.columns["d4_mm"][:] = np.nan if odd == "silent" else 500.0
    step = swept(SIX_BAR, made)
    for port in (2, 3, 5, 21):
        found = step.value(f"sensors.{port}.scale")
        assert found.after == pytest.approx(HIDDEN[port][0], abs=0.004), port


def test_a_sweep_with_next_to_no_readings_leaves_the_sensors_as_they_are():
    log, _ = made_sweep(SIX_BAR, SPOTS[0])
    for port in HIDDEN:
        log.columns[f"d{port}_mm"][20:] = np.nan
    step = swept(SIX_BAR, [(log, None)])
    assert not any(v.key.startswith("sensors.") for v in step.values)


def test_sweep_repeated_first_timestamp_keeps_the_command_row_and_preserves_input():
    data = RobotLog(
        {
            "time_ms": np.array([0, 0, 10, 20]),
            "imu10_deg": np.zeros(4),
            "d13_mm": np.array([np.nan, 700, 700, 710]),
        },
        info={"spot": "0 0 0"},
    )
    beam = fits.sweep_readings(CONFIG, load_field({}), [(None, data)])[13]
    assert list(beam.time_ms) == [0, 10, 20]
    assert list(beam.reading) == [700, 700, 710]
    assert list(beam.new) == [True, False, True]
    assert len(data) == 4
    data.columns["time_ms"] = np.array([0, 10, 9, 20])
    assert fits.sweep_readings(CONFIG, load_field({}), [(None, data)]) == {}
