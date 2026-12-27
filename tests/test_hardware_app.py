"""The hardware tests in the app: what each run of the program's optional tests measured, in the
session's runs table; and the Calibrate page's card over ``vexsim calibration hardware``: its job
against the command, the taped survey kept in the session, applying what was found."""

import json
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from examples.scripts import hardware_session
from tests.conftest import ROOT
from tests.test_calibration_in_app import finished, serve
from tests.test_hardware import turns
from vexsim.app import calhardware, calsession, runs
from vexsim.bridge.cpu import KEYS
from vexsim.calibration.log import RobotLog
from vexsim.calibration.plan import OPTIONAL
from vexsim.calibration.session import PROGRAM, Session, add
from vexsim.cli import main
from vexsim.config import load_robot

pytest.importorskip("fastapi")

ROBOT = "examples/robots/1239e_six_bar_cad.yaml"  # six distance sensors, 5.5 W motors in its drive
FIELD = "examples/fields/v5rc_empty.yaml"
CONFIG = load_robot(ROOT / ROBOT)
SESSION = "calibration/2026-11-07"
PRACTICE = "calibration/practice"
PARKED = "calibration/parked"


@pytest.fixture(autouse=True)
def elsewhere(tmp_path, monkeypatch):
    """Runs and results go to a temporary folder, not the repository's .vexsim."""
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))


@pytest.fixture(scope="module")
def made(tmp_path_factory):
    """The practice sessions of docs/hardware.md: every test but T9 and T10 on a mixed drive, and
    a taped field with the six-bar parked at 13 places."""
    folder = tmp_path_factory.mktemp("made")
    hardware_session.collect(folder / "practice")
    hardware_session.collect_survey(folder / "parked")
    return folder


@pytest.fixture
def workspace(tmp_path):
    folder = tmp_path / "workspace"
    for name in (ROBOT, FIELD):
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / name, folder / name)
    return folder


@pytest.fixture
def client(workspace):
    with serve(workspace) as test_client:
        yield test_client


def log_of(test: str, names: list[str], rows, marks=(), **info) -> RobotLog:
    said = dict(program=PROGRAM, robot=CONFIG.name, test=test, ended="finished")
    said.update({key: str(value) for key, value in info.items()})
    return RobotLog.from_rows(["time_ms", *names], rows, said, list(marks))


def session_of(folder: Path, *logs: RobotLog, check: str | None = "passed") -> Session:
    """A real robot's session of these logs, after a device check that ended as ``check``."""
    session = Session.open(folder)
    if check:
        fix = [(5, "to fix: ports 3 and 5 are swapped")] if check == "failed" else []
        first = log_of("device_check", ["m1_deg"], [[0, 0], [10, 0]], fix, check=check)
        logs = (first, *logs)
    for n, log in enumerate(logs, len(session.runs) + 1):
        add(session, log, log.to_csv().encode(), f"vexsim_{n:04d}_{log.info['test']}.csv")
    for run in session.runs:
        run.use = run.use or run.test == "device_check"  # (a failed one too, to be read)
    session.save()
    return session


def cpu_log(source: str = "v5") -> RobotLog:
    times = {f"cpu_{key}": 50 + 10 * k for k, key in enumerate(KEYS)}
    return log_of("cpu", ["m7_deg"], [[0, 0], [10, 0]], cpu_source=source, **times)


def tape_log(front: float, left: float) -> RobotLog:
    """Parked: the front and left sensors (ports 2 and 3) read these, the right one nothing."""
    rows = [[t, front, left, np.nan] for t in range(0, 3000, 100)]
    return log_of("tape", ["d2_mm", "d3_mm", "d5_mm"], rows)


# --- the runs table ---------------------------------------------------------------------------


def test_the_optional_tests_runs_say_what_they_are_and_measured(tmp_path):
    """They had their raw keys, "0.1 s, wheels up to 0 in/s, turned 0 deg" and Play and Quick
    fit, as a driving run has."""
    port, small = 7, 8  # an 11 W motor of the drive's right side, and a 5.5 W one
    pulses = [[t, 6000 if t % 400 in range(40, 150) else 0, 0] for t in range(0, 2000, 2)]
    for row in pulses:  # the current comes 24 ms after each command
        row[2] = 900 if (row[0] - 24) % 400 in range(40, 150) else 0
    wheel_in = CONFIG.drivetrain.wheels[0].diameter_in
    per_in = 360 / (np.pi * wheel_in * 0.75)  # a turn of the wheels is 48/36 of the motor's
    rolled = [[t, min(t, 500) / 500 * 6 * per_in] for t in range(0, 1500, 10)]
    pushed = [[t, (6 + min(t - 1500, 500) / 500 * 2) * per_in] for t in range(1500, 2500, 10)]
    stop = log_of(
        "stops",
        [f"m{port}_deg", f"m{small}_deg"],
        [[t, deg, deg / 3] for t, deg in [*rolled, *pushed]],
        [(0, "stop"), (1500, "push")],
        stop_mode="hold",
        action="zero",
        spot="0 0 0",
    )
    heat = [[s * 1000, 2400, 25 + 5 * (s // 40)] for s in range(0, 241, 10)]
    turn = [[t, 0.36 * min(t, 2000 - t)] for t in range(0, 2001, 10)]
    session = session_of(
        tmp_path / "s",
        log_of("heat", ["m14_ma", "m14_temp"], heat, port=14),
        tape_log(1000, 400),
        stop,
        log_of("latency", [f"m{port}_cmd_mv", f"m{port}_ma"], pulses),
        cpu_log(),
        cpu_log("simulator"),
        log_of("sweep_1", ["imu6_deg"], turn, spot="0 0 0"),
        log_of("push", [f"m{port}_deg"], [[0, 0], [10, 0]], spot="0 0 0", length_in=96),
    )
    state = calsession.session_state(tmp_path, session.folder, CONFIG)
    found = {r["file"].split("_", 2)[2]: r for r in state["runs"]}
    assert found["heat.csv"]["result"] == "motor 14 went from 25 to 55 °C in 4.0 min, at 2.4 A"
    assert found["tape.csv"]["result"] == (
        "parked, its distance sensors read 1000 mm (port 2), 400 mm (port 3); nothing on 5"
    )
    assert found["stops.csv"]["result"] == (
        "hold, stopped with 0 V: rolled 6.0 in more, then moved 2.0 when pushed"
    )
    age = 24 - 14  # (a motor's reading is 5 ms late, and up to 10 more old)
    delay = int(
        re.fullmatch(r"the motors acted (\d+) ms after .*", found["latency.csv"]["result"])[1]
    )
    assert delay == pytest.approx(age, abs=5)
    timed = [r["result"] for r in state["runs"] if r["test"] == "cpu"]
    assert timed[0].startswith("the brain timed seven kernels: trig 50.0, rays 60.0,")
    assert timed[1].startswith("timed in vexsim, on this computer, not on a brain: trig 50.0")
    # a sweep turns back again: it isn't "turned 0 deg"
    assert found["sweep_1.csv"]["result"].endswith("turned 360 deg and back")

    # something to play: those on a spot; to fit alone: those the code drove
    assert {n for n, r in found.items() if r["plays"]} == {"stops.csv", "sweep_1.csv", "push.csv"}
    assert {n for n, r in found.items() if r["quick_fit"]} == {"sweep_1.csv"}
    # each by its title on the menu, with no plan here to say it; the optional ones last
    tests = {t["key"]: t for t in state["tests"]}
    assert [*tests][-5:] == list(OPTIONAL) and [*tests][0] == "device_check"
    assert tests["tape"] == {
        "key": "tape", "title": "Tape survey (stationary)", "runs": 0, "optional": True,
    }  # fmt: skip
    assert tests["stops"]["title"] == "Stop comparison (6 runs)" and tests["stops"]["runs"] == 6
    assert not tests["push"]["optional"]


def test_a_run_whose_log_is_gone_offers_nothing(tmp_path):
    session = session_of(tmp_path / "s", log_of("straight", ["m7_deg"], [[0, 0]], spot="0 0 0"))
    (session.runs_dir / "vexsim_0002_straight.csv").unlink()
    run = calsession.session_state(tmp_path, session.folder, CONFIG)["runs"][-1]
    assert run["result"] == "its log is missing" and not run["plays"] and not run["quick_fit"]


# --- the fit, through the server ---------------------------------------------------------------


def hardware(client, session: str, robot: str = ROBOT) -> dict:
    found = client.get("/api/calibration/hardware", params={"session": session, "robot": robot})
    assert found.status_code == 200, found.text
    return found.json()


def fit(client, session: str, robot: str = ROBOT, **more) -> dict:
    request = {"kind": "calibration_hardware", "robot": robot, "session": session, **more}
    return finished(client, {"field": FIELD, **request})


def by_test(state: dict) -> dict[str, dict]:
    return {test["test"]: test for test in state["report"]["tests"]}


def unstamped(text: str) -> str:
    return "\n".join(line for line in text.splitlines() if "Hardware tests from" not in line)


def test_the_app_finds_and_writes_what_the_command_does(client, workspace, made, capsys):
    shutil.copytree(made / "practice", workspace / PRACTICE)
    robot = f"{PRACTICE}/nominal.yaml"
    before = hardware(client, PRACTICE, robot)
    assert before["practice"] and before["report"] is None and not before["refused"]
    assert before["heat_logs"] == 2 and before["tape_logs"] == []

    job = fit(client, PRACTICE, robot, room_c=22)
    assert job["state"] == "succeeded", job["error"]
    assert job["result"]["found"] == [f"T{n}" for n in range(1, 9)]
    out = workspace / "out"
    args = ["calibration", "hardware", str(workspace / robot), str(workspace / PRACTICE)]
    assert (
        main([*args, "--field", str(workspace / FIELD), "--room-c", "22", "--out", str(out)]) == 0
    )
    capsys.readouterr()

    # its download is the command's hardware.json
    served = client.get(
        "/api/calibration/file", params={"path": f"{PRACTICE}/report/hardware.json"}
    )
    assert served.status_code == 200
    assert served.json() == json.loads((out / "hardware.json").read_text(encoding="utf-8"))
    # ...and its Apply writes the command's robot.yaml
    text = (workspace / robot).read_text(encoding="utf-8")
    applied = client.post(
        "/api/calibration/apply", json={"session": PRACTICE, "text": text, "fit": "hardware"}
    ).json()
    assert applied["changes"] == job["result"]["changes"] == 15
    assert applied["check"]["robot"] and applied["check"]["issues"] == []
    assert unstamped(applied["text"]) == unstamped((out / "robot.yaml").read_text(encoding="utf-8"))
    assert "# Hardware tests from session practice on " in applied["text"]
    assert (workspace / robot).read_text(encoding="utf-8") == text  # the file stays as it was

    state = hardware(client, PRACTICE, robot)
    tests = by_test(state)
    zero, hold = tests["T1"]["values"]
    assert (zero["key"], zero["before"], zero["after"]) == (
        "motor.zero_voltage", "brake_mode", "coast",
    )  # fmt: skip
    assert hold["after"] == "rest" and not hold["why_not"]
    cw = tests["T7"]["values"][0]
    assert (cw["key"], cw["port"], cw["before"]) == ("scale_error_cw", 10, None)
    heat = state["report"]["heat"]
    assert heat["factor"] == pytest.approx(0.6, abs=0.02) and heat["room_c"] == 22
    assert heat["starts_c"] == pytest.approx(hardware_session.STARTS_C, abs=0.5)
    assert {(row["port"], row["condition"]) for row in state["report"]["imu"]} == {
        (10, "cold"), (10, "warm"),
    }  # fmt: skip
    assert tests["T9"]["note"] == "a practice session has no brain to time"
    assert state["report"]["field_size"] is None

    # the config edited since the fit: refused, as the session's own fit is
    changed = client.post(
        "/api/calibration/apply",
        json={"session": PRACTICE, "text": text + "# edited\n", "fit": "hardware"},
    )
    assert changed.status_code == 422
    assert "has changed since practice's hardware tests were fitted" in changed.json()["error"]


def test_without_the_rooms_temperature_the_heat_log_says_so(client, workspace, made):
    shutil.copytree(made / "practice", workspace / PRACTICE)
    assert fit(client, PRACTICE, f"{PRACTICE}/nominal.yaml")["state"] == "succeeded"
    test = by_test(hardware(client, PRACTICE, f"{PRACTICE}/nominal.yaml"))["T3"]
    assert not test["found"] and test["note"] == "give the room's temperature as the motors warmed"


def test_a_session_whose_device_check_failed_is_refused_in_the_commands_words(client, workspace):
    session_of(workspace / SESSION, *turns(6, -0.01, -0.01), check="failed")
    state = hardware(client, SESSION)
    assert "found what to fix first" in state["refused"] and "are swapped" in state["refused"]
    job = fit(client, SESSION)
    assert job["state"] == "failed" and job["error"] == state["refused"]
    # another robot's session: the session fit's words
    other = session_of(workspace / "calibration/other")
    other.robot = "Another robot"
    other.save()
    assert "the session is Another robot's" in hardware(client, "calibration/other")["refused"]


def test_each_test_that_found_nothing_says_what_it_needs(client, workspace):
    """A session with some of the tests: each other one by the run, or the device, it lacks."""
    session_of(workspace / SESSION, tape_log(1000, 400), cpu_log("simulator"))
    job = fit(client, SESSION)
    assert job["state"] == "succeeded" and job["result"]["found"] == []
    state = hardware(client, SESSION)
    notes = {name: test["note"] for name, test in by_test(state).items()}
    assert notes["T1"] == "the session has no Stop comparison: its six runs tell"
    assert "95% or more" in notes["T2"] and "60% or less" in notes["T2"]
    assert notes["T3"] == "the session has no Heat log"
    assert notes["T9"] == "the session has no CPU test run on a real brain"
    assert notes["T10"] == "fill in the taped survey, and fit with it"
    assert all(notes.values()) and not any("--" in note for note in notes.values())
    refused = client.post(
        "/api/calibration/apply",
        json={
            "session": SESSION,
            "text": (workspace / ROBOT).read_text("utf-8"),
            "fit": "hardware",
        },
    )
    assert refused.status_code == 422 and "found nothing to change" in refused.json()["error"]


def test_the_brains_speed_is_told_by_a_profile_and_a_log_of_the_program(
    client, workspace, tmp_path, monkeypatch
):
    """T9: the workspace's CPU profiles, a recorded run's among them, and its robot logs that time
    the localization on a real brain, are listed; nothing else is."""
    from tests.test_runfiles import recorded

    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "runs"))
    session_of(workspace / SESSION, cpu_log())
    profile = {
        "host_kernels_us": {key: 2.0 + 0.4 * k for k, key in enumerate(KEYS)},  # 25 times less
        "tasks": [{"name": "MCL", "mean_ms": 0.2}],
    }
    (workspace / "cpu.json").write_text(json.dumps(profile), encoding="utf-8")
    (workspace / "bad.json").write_text('{"host_kernels_us": {"trig": 1}}', encoding="utf-8")
    (workspace / "other.json").write_text("[1, 2]", encoding="utf-8")
    routine = {"time_ms,battery_mv": [f"{t},12000" for t in range(0, 100, 10)]}
    for name, source in (("brain.csv", "v5"), ("simulated.csv", "simulator")):
        ((header, rows),) = routine.items()
        info = ["# vexsim-log: 2", f"# localization_source: {source}", "# localization_us: 5100.0"]
        (workspace / name).write_text("\n".join([*info, header, *rows]) + "\n", encoding="utf-8")
    state = hardware(client, SESSION)
    assert state["profiles"] == [{"path": "cpu.json", "detail": "times MCL"}]
    # a run that measured its code left one in its folder, wherever the runs are kept
    folder = recorded(tmp_path / "runs")
    record = runs.read_record(tmp_path / "runs", folder.name)
    runs._write_record(folder, record.model_copy(update={"cpu_costs": True}))
    (folder / "cpu.json").write_text(json.dumps(profile), encoding="utf-8")
    kept = {"path": f".vexsim/runs/{folder.name}/cpu.json", "detail": "times MCL"}
    assert hardware(client, SESSION)["profiles"] == [kept, *state["profiles"]]
    assert state["localization_logs"] == [{"path": "brain.csv", "detail": "5100 µs an update"}]

    assert fit(client, SESSION)["state"] == "succeeded"
    note = by_test(hardware(client, SESSION))["T9"]["note"]
    assert note == "pick the CPU profile recorded on this computer"
    job = fit(client, SESSION, profile=kept["path"], localization_log="brain.csv")
    assert job["state"] == "succeeded", job["error"]
    report = hardware(client, SESSION)["report"]
    brain = report["brain"]
    assert brain["factor"] == pytest.approx(25, abs=0.01) and set(brain["ratios"]) == set(KEYS)
    assert brain["predicted_us"] == pytest.approx(5000, rel=0.001)
    assert brain["measured_us"] == 5100 and brain["ratio"] == pytest.approx(25.5)
    assert (report["profile"], report["localization_log"]) == (kept["path"], "brain.csv")

    # a file that isn't one is said to be, and one outside the folder isn't taken
    job = fit(client, SESSION, profile="bad.json")
    assert job["state"] == "failed" and "bad.json isn't a CPU profile" in job["error"]
    for more in ({"profile": "../outside.json"}, {"localization_log": "../outside.csv"}):
        request = {"kind": "calibration_hardware", "robot": ROBOT, "session": SESSION, **more}
        assert client.post("/api/jobs", json=request).status_code == 422
    # a practice session is offered none
    session = Session.open(workspace / SESSION)
    session.practice = True
    session.save()
    state = hardware(client, SESSION)
    assert state["profiles"] == state["localization_logs"] == []


# --- the taped survey ---------------------------------------------------------------------------


def test_a_survey_written_by_hand_shows_and_fits(client, workspace, made):
    shutil.copytree(made / "parked", workspace / PARKED)
    state = hardware(client, PARKED)
    tape = yaml.safe_load((workspace / PARKED / "tape.yaml").read_text(encoding="utf-8"))
    assert state["survey"]["x_in"] == tape["x_in"] and not state["survey_problem"]
    assert len(state["survey"]["spots"]) == len(state["tape_logs"]) == 13
    first = {"log": "park-00.csv", "x": 62, "y": 6.5, "heading": 0, "hold_out": False}
    assert state["survey"]["spots"][0] == first and state["survey"]["spots"][-1]["hold_out"]

    job = fit(client, PARKED, tape=True)
    assert job["state"] == "succeeded", job["error"]
    report = hardware(client, PARKED)["report"]
    survey = report["survey"]
    assert survey["size_in"] == pytest.approx([143.7, 143.2]) and survey["before_in"] == [144, 144]
    assert survey["spread_in"] == [0.04, 0.04] and survey["missing_ports"] == []
    assert [s["port"] for s in survey["sensors"]] == [2, 3, 4, 5, 11, 21]
    assert all(s["holdout_max_mm"] < 2 and s["spots"] >= 5 for s in survey["sensors"])
    # the size goes into the field's config, its comments kept
    assert report["field_size"] == [143.7, 143.2] and report["field_file"] == FIELD
    text = (workspace / FIELD).read_text(encoding="utf-8")
    put = {"session": PARKED, "text": text, "fit": "field_size"}
    applied = client.post("/api/calibration/apply", json=put).json()
    assert applied["check"]["field"]["size_in"] == [143.7, 143.2]
    comments = [line for line in text.splitlines() if line.startswith("#")]
    assert comments and all(line in applied["text"] for line in comments)
    put["text"] = text + "# edited\n"
    refused = client.post("/api/calibration/apply", json=put)
    assert (
        refused.status_code == 422 and "the field's config has changed" in refused.json()["error"]
    )
    # left out of the fit when it's asked to be
    assert fit(client, PARKED)["result"]["found"] == []


def survey(*spots: tuple, x=(143.7, 143.7, 143.8), y=(143.2, 143.1, 143.2)) -> dict:
    keys = ("log", "x", "y", "heading", "hold_out")
    rows = [dict(zip(keys, spot, strict=False)) for spot in spots]
    return {"x_in": list(x), "y_in": list(y), "spots": rows}


def test_the_survey_is_kept_as_the_command_takes_it(client, workspace, capsys):
    session_of(workspace / SESSION, tape_log(1000, 400), tape_log(600, 800))
    logs = ("vexsim_0002_tape.csv", "vexsim_0003_tape.csv")
    assert [log["file"] for log in hardware(client, SESSION)["tape_logs"]] == list(logs)
    body = {
        "session": SESSION,
        "survey": survey((logs[0], 10, -5.5, 0), (logs[1], 20, 0, 90, True)),
    }
    saved = client.put("/api/calibration/tape", params={"robot": ROBOT}, json=body)
    assert saved.status_code == 200, saved.text
    assert saved.json()["survey"]["spots"][1] == {
        "log": logs[1], "x": 20, "y": 0, "heading": 90, "hold_out": True,
    }  # fmt: skip
    file = workspace / SESSION / "tape.yaml"
    assert file.read_text(encoding="utf-8") == (
        calhardware.TAPE_HEAD + "x_in: [143.7, 143.7, 143.8]\n"
        "y_in: [143.2, 143.1, 143.2]\n"
        "spots:\n"
        "  - {log: vexsim_0002_tape.csv, pose: [10, -5.5, 0]}\n"
        "  - {log: vexsim_0003_tape.csv, pose: [20, 0, 90], hold_out: true}\n"
    )
    args = ["calibration", "hardware", str(workspace / ROBOT), str(workspace / SESSION)]
    assert main([*args, "--tape", str(file)]) == 0
    assert '"size_in": [143.7, 143.2]' in capsys.readouterr().out

    # refused as the fit would refuse it, and the file as it was
    kept = file.read_text(encoding="utf-8")
    for wrong, says in (
        (survey(x=(143, 143, None)), "give three positive spans for x_in"),
        (survey(("vexsim_0009_tape.csv", 0, 0, 0)), "no enabled, finished tape log named"),
        (survey((logs[0], 90, 0, 0)), "its pose is outside the field"),
        (survey((logs[0], 1, None, 0)), "its pose isn't three numbers"),
        (survey((logs[0], 1, 1, 0), (logs[0], 2, 2, 0)), "duplicate tape log"),
    ):
        refused = client.put("/api/calibration/tape", json={"session": SESSION, "survey": wrong})
        assert refused.status_code == 422 and says in refused.json()["error"], refused.text
        assert file.read_text(encoding="utf-8") == kept
    # a session isn't the workspace, nor outside it
    for name in (".", "../elsewhere"):
        body["session"] = name
        assert client.put("/api/calibration/tape", json=body).status_code == 422


def test_a_survey_changed_in_the_form_keeps_what_was_written_by_hand(client, workspace):
    session_of(workspace / SESSION, tape_log(1000, 400), tape_log(600, 800), tape_log(700, 300))
    names = [f"vexsim_000{n}_tape.csv" for n in (2, 3, 4)]
    file = workspace / SESSION / "tape.yaml"
    file.write_text(
        "# Measured by two of us, with the long tape\n"
        "x_in: [143.7, 143.7, 143.8]  # the audience's side first\n"
        "y_in: [143.2, 143.1, 143.2]\n"
        "spots:\n"
        f"  - {{log: {names[0]}, pose: [10, -5.5, 0]}}  # by the match loader\n"
        f"  - {{log: {names[1]}, pose: [20, 0, 90], hold_out: true}}\n",
        encoding="utf-8",
    )
    assert hardware(client, SESSION)["survey"]["spots"][0]["y"] == -5.5
    now = survey((names[0], 10.25, -5.5, 0), (names[2], 0, 30, 180), y=(143.2, 143.1, 143.25))
    saved = client.put("/api/calibration/tape", json={"session": SESSION, "survey": now})
    assert saved.status_code == 200, saved.text
    text = file.read_text(encoding="utf-8")
    assert text.startswith("# Measured by two of us") and "# the audience's side first" in text
    assert f"{{log: {names[0]}, pose: [10.25, -5.5, 0]}}  # by the match loader" in text
    assert names[1] not in text
    assert yaml.safe_load(text) == {
        "x_in": [143.7, 143.7, 143.8],
        "y_in": [143.2, 143.1, 143.25],
        "spots": [
            {"log": names[0], "pose": [10.25, -5.5, 0]},
            {"log": names[2], "pose": [0, 30, 180]},
        ],
    }
    # the same again writes nothing
    client.put("/api/calibration/tape", json={"session": SESSION, "survey": now})
    assert file.read_text(encoding="utf-8") == text


def test_a_survey_that_doesnt_read_says_so_and_isnt_lost(client, workspace):
    session_of(workspace / SESSION, tape_log(1000, 400))
    file, name = workspace / SESSION / "tape.yaml", "vexsim_0002_tape.csv"
    # one that reads, with a log that isn't there: shown, and what's wrong with it
    stray = "{log: gone.csv, pose: [1, 2]}"
    file.write_text(f"x_in: [1, 2]\ny_in: far\nspots: [{stray}]\n", encoding="utf-8")
    state = hardware(client, SESSION)
    assert state["survey_problem"] == "give three positive spans for x_in"
    assert state["survey"]["x_in"] == [1, 2, None] and state["survey"]["y_in"] == [None] * 3
    spot = {"log": "gone.csv", "x": 1, "y": 2, "heading": None, "hold_out": False}
    assert state["survey"]["spots"] == [spot]
    # one that doesn't
    file.write_text("x_in: [143.7, 143.7\ny_in: 1\n", encoding="utf-8")
    state = hardware(client, SESSION)
    says = "tape.yaml doesn't read: expected ',' or ']', but got ':' (line 2)"
    assert state["survey"] is None and state["survey_problem"] == says
    job = fit(client, SESSION, tape=True)
    assert job["state"] == "failed" and "tape.yaml" in job["error"]
    now = survey((name, 10, 0, 0))
    saved = client.put("/api/calibration/tape", json={"session": SESSION, "survey": now})
    assert saved.status_code == 200 and not saved.json()["survey_problem"]
    kept = file.with_name("tape.yaml.bak").read_text(encoding="utf-8")
    assert kept == "x_in: [143.7, 143.7\ny_in: 1\n"  # somebody measured it


def test_a_survey_can_be_typed_before_the_first_log(client, workspace):
    """The form is there for today's session, whose folder nothing has made yet."""
    assert not (workspace / SESSION).exists()
    assert hardware(client, SESSION)["survey"] is None
    body = {"session": SESSION, "survey": survey()}
    saved = client.put("/api/calibration/tape", json=body)
    assert saved.status_code == 200, saved.text
    assert saved.json()["survey"]["x_in"] == [143.7, 143.7, 143.8]
    assert [p.name for p in (workspace / SESSION).iterdir()] == ["tape.yaml"]


def test_a_survey_in_another_encoding_isnt_lost_nor_is_one_kept_before(client, workspace):
    session_of(workspace / SESSION, tape_log(1000, 400))
    file, body = workspace / SESSION / "tape.yaml", {"session": SESSION, "survey": survey()}
    ours = "# \u573a\u5730\nx_in: [143, 143, 143]\ny_in: [143, 143, 143]\nspots: []\n".encode("gbk")
    file.write_bytes(ours)
    assert "doesn't read" in hardware(client, SESSION)["survey_problem"]
    saved = client.put("/api/calibration/tape", json=body)
    assert saved.status_code == 200, saved.text
    assert file.with_name("tape.yaml.bak").read_bytes() == ours
    file.write_text("x_in: [2, \n", encoding="utf-8")
    assert client.put("/api/calibration/tape", json=body).status_code == 200
    assert file.with_name("tape.yaml.bak").read_bytes() == ours
    assert file.with_name("tape.yaml.bak2").read_text(encoding="utf-8") == "x_in: [2, \n"


def test_a_fit_at_a_terminal_is_kept_for_the_app(client, workspace, made, monkeypatch, capsys):
    """The command kept nothing in the session, so the card opened on the fit before it, or on
    none."""
    shutil.copytree(made / "parked", workspace / PARKED)
    monkeypatch.chdir(workspace)
    args = ["calibration", "hardware", ROBOT, PARKED, "--field", FIELD, "--room-c", "22"]
    assert hardware(client, PARKED)["report"] is None
    assert main([*args, "--tape", f"{PARKED}/tape.yaml"]) == 0
    said = capsys.readouterr().out
    assert f"kept in {PARKED}/report (the app shows it: Calibrate, Session, The hardware" in said
    theirs = hardware(client, PARKED)["report"]
    assert theirs["fitted"] and theirs["robot_file"] == ROBOT and theirs["field_file"] == FIELD
    kept = (workspace / PARKED / "report" / "hardware.json").read_text(encoding="utf-8")
    # as the app's own, to the last value
    job = fit(client, PARKED, tape=True, room_c=22)
    assert job["state"] == "succeeded", job["error"]
    assert hardware(client, PARKED)["report"] == theirs
    assert (workspace / PARKED / "report" / "hardware.json").read_text(encoding="utf-8") == kept

    # a session outside this folder keeps it too, and one that can't be written does no harm
    monkeypatch.chdir(workspace / "examples")
    args = ["calibration", "hardware", str(workspace / ROBOT), str(workspace / PARKED)]
    assert main([*args, "--tape", str(workspace / PARKED / "tape.yaml")]) == 0
    assert "the app shows it once it's opened on a folder that has the session" in (
        capsys.readouterr().out
    )
    shutil.rmtree(workspace / PARKED / "report")
    (workspace / PARKED / "report").write_text("not a folder", encoding="utf-8")
    assert main([*args, "--tape", str(workspace / PARKED / "tape.yaml")]) == 0
    said = capsys.readouterr().out
    assert "(not kept in the session, for the app: " in said and "add --apply" in said


def test_a_tape_log_left_out_of_the_fit_takes_its_place_with_it(client, workspace, made, capsys):
    """Unticking *Use* on one of the 13 stopped the whole survey, and the way out offered was to
    throw its measured place away."""
    shutil.copytree(made / "parked", workspace / PARKED)
    use = {"session": PARKED, "file": "park-03.csv", "use": False}
    assert client.post("/api/calibration/use", json=use).status_code == 200
    state = hardware(client, PARKED)
    assert state["tape_unused"] == ["park-03.csv"] and not state["survey_problem"]
    assert len(state["tape_logs"]) == 12 and len(state["survey"]["spots"]) == 13
    job = fit(client, PARKED, tape=True)
    assert job["state"] == "succeeded", job["error"]
    says = "without park-03.csv: left out of the session's fits"
    # what it found isn't "0 values" either: the field's size, and each sensor's
    assert job["log"][-1] == f"T10: the field's size and 12 values: {says}"
    report = hardware(client, PARKED)["report"]
    assert by_test(hardware(client, PARKED))["T10"]["note"] == says
    assert report["survey"]["size_in"] == pytest.approx([143.7, 143.2])
    # its place is kept through a save, for when it's used again
    now = {**state["survey"], "x_in": [143.7, 143.7, 143.7]}
    saved = client.put("/api/calibration/tape", json={"session": PARKED, "survey": now})
    assert saved.status_code == 200, saved.text
    assert "park-03.csv" in (workspace / PARKED / "tape.yaml").read_text(encoding="utf-8")
    # and the command says the same of the same file
    args = ["calibration", "hardware", str(workspace / ROBOT), str(workspace / PARKED)]
    assert main([*args, "--tape", str(workspace / PARKED / "tape.yaml")]) == 0
    assert says in capsys.readouterr().out


def test_a_tape_log_thats_gone_is_one_place_less(client, workspace, made):
    """Every row said its log wasn't there, and the fit that there was "No such file", with the
    whole path and no way on."""
    shutil.copytree(made / "parked", workspace / PARKED)
    (workspace / PARKED / "runs" / "park-03.csv").unlink()
    state = hardware(client, PARKED)
    assert len(state["tape_logs"]) == 12
    why = "park-03.csv is gone from the session's runs folder: put it back, or leave the run out"
    assert state["refused"] == f"{why} of the fit (use: false in session.yaml)"
    job = fit(client, PARKED, tape=True)
    assert (job["state"], job["error"]) == ("failed", state["refused"])
    # what needs none of that run's test goes on: a Brain's speed, the device check
    session = Session.open(workspace / PARKED)
    assert session.logs("device_check") and not session.logs("cpu")
    with pytest.raises(OSError, match="park-03.csv is gone"):
        session.logs("tape")
    # and left out, it's gone from the fit alone
    use = {"session": PARKED, "file": "park-03.csv", "use": False}
    assert client.post("/api/calibration/use", json=use).status_code == 200
    assert not hardware(client, PARKED)["refused"]
    assert len(Session.open(workspace / PARKED).logs("tape", used=False)) == 12
    job = fit(client, PARKED, tape=True)
    assert job["state"] == "succeeded", job["error"]


def test_a_field_edited_while_it_was_fitted_isnt_written_into(workspace, made, monkeypatch):
    """The mark that says which text was fitted was of the field as it was after the fit."""
    from vexsim.calibration import hardware as fits

    shutil.copytree(made / "parked", workspace / PARKED)
    field = workspace / FIELD
    text = field.read_text(encoding="utf-8")
    identify = fits.identify

    def edited_meanwhile(*args, **kwargs):
        found = identify(*args, **kwargs)
        field.write_text(text + "# edited while it was fitted\n", encoding="utf-8")
        return found

    monkeypatch.setattr(fits, "identify", edited_meanwhile)
    params = {"robot": str(workspace / ROBOT), "session": str(workspace / PARKED),
              "field": str(field), "field_name": FIELD, "tape": True}  # fmt: skip
    calhardware.hardware_job(params, lambda line: None)
    with pytest.raises(ValueError, match="the field's config has changed"):
        calhardware.apply_field_size(workspace / PARKED, field.read_text(encoding="utf-8"))
    assert "size_in: [143.7, 143.2]" in calhardware.apply_field_size(workspace / PARKED, text)[0]


def test_a_sessions_own_files_dont_lead_out_of_the_folder(client, workspace, tmp_path):
    """Its report, its logs and its survey are written and read where the session is."""
    session_of(workspace / SESSION, tape_log(1000, 400))
    outside = tmp_path / "outside"
    outside.mkdir()
    link = workspace / SESSION / "report"
    if sys.platform == "win32":  # (a junction: a link to a folder takes a right most don't have)
        import _winapi

        _winapi.CreateJunction(str(outside), str(link))
    else:
        link.symlink_to(outside, target_is_directory=True)
    for kind in ("calibration_hardware", "calibration_fit"):
        request = {"kind": kind, "robot": ROBOT, "session": SESSION}
        refused = client.post("/api/jobs", json=request)
        assert refused.status_code == 422 and "outside the workspace" in refused.json()["detail"]
    body = {"session": SESSION, "survey": survey()}
    assert client.put("/api/calibration/tape", json=body).status_code == 422
    asked = {"robot": ROBOT, "program": ROBOT, "cpu": {"mode": "measure", "session": SESSION}}
    refused = client.post("/api/sessions", json={"spec": asked})
    assert refused.status_code == 422 and "outside the workspace" in refused.json()["error"]
    assert list(outside.iterdir()) == []
