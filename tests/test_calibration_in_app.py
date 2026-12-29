"""Phase 27.4: calibration all in the app. vexsim's logger added to a project (``vexsim logger
add``), the check's routine and environment, any parameter for the quick fit, the plan alone and
the program over another's main.cpp, logs from the card, and what the commands made (a session's
fit, a check) seen in the app: each test's endpoints and jobs, on a workspace of its own."""

import shutil
from pathlib import Path

import pytest

from tests.conftest import ROOT
from tests.teamproject import team_workspace
from vexsim.bridge.logger import MAIN_CPP, MAIN_CPP_LEMLIB, logger_files

pytest.importorskip("fastapi")

TOKEN = "test-token"
# A session's plan and program: team 1239E's six-bar as its CAD has it, on an empty field (on
# the game's field as it starts, its pins and cups leave the plan no room)
ROBOT = "examples/robots/1239e_six_bar_cad.yaml"
FIELD = "examples/fields/v5rc_empty.yaml"
# The check's: a team's competition code (tests/teamproject.py, in the workspace as the examples
# lay theirs out), its robot and the game's field. Its left40() leaves the robot at about
# (33.3, 1.1) facing -x: two of its corners' tape marks.
TEAM_ROBOT = "robots/lemlib_example.yaml"
TEAM_FIELD = "fields/v5rc_override.yaml"
TEAM_PROJECT = "pros_projects/team"
LEFT_40_END = "front-left: 44.5 from +x, 64.25 from -y; back-right: 29.5 from +x, 62 from +y"
LOG = "examples/logs/full_omni_routine.csv"


@pytest.fixture(autouse=True)
def elsewhere(tmp_path, monkeypatch):
    """Runs and results go to a temporary folder, not the repository's .vexsim."""
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))


def serve(folder: Path):
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        folder, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    client = TestClient(app)
    client.headers["authorization"] = f"Bearer {TOKEN}"
    return client


@pytest.fixture
def workspace(tmp_path):
    """A workspace of the test's own: the six-bar's robot and the empty field, and a PROS
    project with no logger."""
    folder = tmp_path / "workspace"
    for name in (ROBOT, FIELD):
        (folder / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / name, folder / name)
    project = folder / "auton"
    (project / "src").mkdir(parents=True)
    (project / "project.pros").write_text("{}\n")
    (project / "src" / "main.cpp").write_text("void autonomous() {}\n")
    return folder


@pytest.fixture
def team(workspace) -> Path:
    """The team's competition code in the workspace (TEAM_PROJECT), its robot and field beside
    it: LemLib, vexsim's logger, routines left40() and right30(). The project."""
    return team_workspace(workspace)


@pytest.fixture
def client(workspace):
    with serve(workspace) as test_client:
        yield test_client


# --- vexsim's logger in the competition code --------------------------------------------------


def test_the_logger_is_added_to_a_project_as_the_command_adds_it(client, workspace):
    found = client.get("/api/logger", params={"project": "auton"}).json()
    assert found == {
        "project": "auton",
        "files": [
            {"path": "auton/include/vexsim_log.hpp", "state": "new"},
            {"path": "auton/src/vexsim_log.cpp", "state": "new"},
        ],
        "starts": False,
        "lemlib": False,
        "main_cpp": MAIN_CPP,
        "wrote": [],
    }
    added = client.post("/api/logger", json={"project": "auton"}).json()
    assert [f["state"] for f in added["wrote"]] == ["new", "new"]
    assert [f["state"] for f in added["files"]] == ["same", "same"]
    for path, text in logger_files(workspace / "auton"):
        assert path.read_text(encoding="utf-8") == text
    # a copy that isn't vexsim's is written over, and says so
    (workspace / "auton" / "src" / "vexsim_log.cpp").write_text("// changed\n")
    found = client.get("/api/logger", params={"project": "auton"}).json()
    assert [f["state"] for f in found["files"]] == ["same", "different"]
    again = client.post("/api/logger", json={"project": "auton"}).json()
    assert [f["state"] for f in again["wrote"]] == ["same", "updated"]


def test_the_logger_says_whether_the_code_starts_a_log(client, workspace):
    main = workspace / "auton" / "src" / "main.cpp"
    main.write_text('#include "vexsim_log.hpp"\nvoid autonomous() { vexsim_log::start("x"); }\n')
    assert client.get("/api/logger", params={"project": "auton"}).json()["starts"]
    main.write_text("// vexsim_log::start is in the comment, not a call\nvoid autonomous() {}\n")
    assert not client.get("/api/logger", params={"project": "auton"}).json()["starts"]
    (workspace / "auton" / "include" / "lemlib").mkdir(parents=True)
    found = client.get("/api/logger", params={"project": "auton"}).json()
    assert found["lemlib"] and found["main_cpp"] == MAIN_CPP_LEMLIB
    assert "lemlib::Pose p = chassis.getPose();" in found["main_cpp"]


def test_the_logger_goes_only_into_a_pros_project_of_the_workspace(client, workspace):
    for project, says in (
        ("examples", "isn't a PROS project"),
        ("../outside", "outside the workspace"),
        ("nowhere", "isn't a PROS project"),
    ):
        for refused in (
            client.get("/api/logger", params={"project": project}),
            client.post("/api/logger", json={"project": project}),
        ):
            assert refused.status_code == 422 and says in refused.json()["error"], refused.text
    assert not (workspace / "examples" / "src").exists()


def test_a_teams_code_has_the_logger_and_starts_a_log(team, client):
    found = client.get("/api/logger", params={"project": TEAM_PROJECT}).json()
    assert [f["state"] for f in found["files"]] == ["same", "same"]
    assert found["starts"] and found["lemlib"]


# --- the check: its routine and the program's environment -------------------------------------


def test_the_check_runs_the_routine_and_environment_given(monkeypatch, tmp_path, workspace, team):
    from vexsim.app import calsession
    from vexsim.calibration import auton

    seen = {}

    def check_auton(*args, **kwargs):
        seen.update(kwargs)
        raise auton.AutonError("seen")

    monkeypatch.setattr(auton, "check_auton", check_auton)
    params = {
        "robot": str(workspace / TEAM_ROBOT),
        "field": str(workspace / TEAM_FIELD),
        "program": str(team),
        "logs": [str(ROOT / LOG)],
        "ends": [LEFT_40_END],
        "routine": "left40",
        "env": {"VEXSIM_TRACKING": "odom"},
        "root": str(workspace),
        "results": str(tmp_path / "checks"),
    }
    with pytest.raises(ValueError, match="seen"):
        calsession.check_job(params, lambda line: None)
    assert seen["routine"] == "left40" and seen["env"] == {"VEXSIM_TRACKING": "odom"}
    seen.clear()
    with pytest.raises(ValueError, match="seen"):
        calsession.check_job({**params, "routine": None, "env": {}}, lambda line: None)
    assert seen["routine"] is None and not seen["env"]  # as the logs name it, as it is


def test_the_check_takes_only_a_routine_the_project_has(team, client, workspace):
    (workspace / LOG).parent.mkdir(parents=True)
    shutil.copy(ROOT / LOG, workspace / LOG)
    check = {
        "kind": "calibration_check",
        "robot": TEAM_ROBOT,
        "field": TEAM_FIELD,
        "program": TEAM_PROJECT,
        "logs": [LOG],
        "ends": [LEFT_40_END],
    }
    for routine, says in (
        ("left41", "has no routine left41() (its routines: left40, right30)"),
        ("autonomous", "has no routine autonomous()"),
    ):
        refused = client.post("/api/jobs", json={**check, "routine": routine})
        assert refused.status_code == 422 and says in refused.json()["detail"], refused.text
    bare = {**check, "program": "auton", "routine": "run"}  # (a project with no routines)
    refused = client.post("/api/jobs", json=bare)
    assert refused.status_code == 422
    assert "has no include/custom/auton.hpp" in refused.json()["detail"], refused.text
    env = {"VEXSIM_TRACKING": "odom"}
    started = client.post("/api/jobs", json={**check, "routine": "left40", "env": env})
    assert started.status_code == 200, started.text
    job = started.json()
    assert job["params"]["routine"] == "left40" and job["params"]["env"] == env
    client.delete(f"/api/jobs/{job['id']}")


def test_the_check_takes_a_recorded_runs_log(team, client, tmp_path):
    """By the name the app gives it, wherever the runs are kept; and no other file by one."""
    from tests.test_runfiles import POSED, RUN, recorded

    card = recorded(tmp_path / "recorded-runs") / "sd"
    (card / "vexsim_0001_left_40.csv").write_text(POSED, encoding="utf-8")
    log = f".vexsim/runs/{RUN}/sd/vexsim_0001_left_40.csv"
    check = {
        "kind": "calibration_check",
        "robot": TEAM_ROBOT,
        "field": TEAM_FIELD,
        "program": TEAM_PROJECT,
        "routine": "left40",
        "ends": [LEFT_40_END],
    }
    started = client.post("/api/jobs", json={**check, "logs": [log]})
    assert started.status_code == 200, started.text
    assert started.json()["title"] == "Autonomous check: vexsim_0001_left_40.csv"
    client.delete(f"/api/jobs/{started.json()['id']}")
    outside = client.post("/api/jobs", json={**check, "logs": [f".vexsim/runs/{RUN}/../../x.csv"]})
    assert outside.status_code == 422, outside.text


# --- the quick fit: any parameter -------------------------------------------------------------


def test_the_quick_fit_lists_every_parameter_it_can_fit():
    with serve(ROOT) as client:
        setup = client.get(
            "/api/calibrate/parameters", params={"robot": "examples/robots/full_omni_6m.yaml"}
        ).json()
    defaults = [p["name"] for p in setup["parameters"]]
    others = {p["name"]: p for p in setup["others"]}
    assert defaults == [
        "wheel.omni.longitudinal_mu", "wheel.omni.lateral_mu", "wheel.omni.rolling_resistance",
    ]  # fmt: skip
    assert not set(defaults) & set(others)
    assert others["motor.free_current_a"] == {
        "name": "motor.free_current_a", "value": 0.15, "overridden": False,
    }  # fmt: skip
    assert "battery.internal_resistance_ohm" in others and "chassis.gravity_m_s2" in others
    assert not any(name.startswith("sensor.") for name in others)  # only physics is fitted
    assert "motor.zero_voltage" not in others  # a word, not a number
    # only what a replay of its log uses: no other wheel's, no 5.5W motor's (it has none), no
    # field's (a replay has no walls)
    unused = ("wheel.traction.", "wheel.mecanum.", "motor_5_5w.", "thermal_5_5w.", "field.")
    assert not [name for name in others if name.startswith(unused)]
    assert "wheel.omni.mass_kg" in others  # (its own wheels' others)
    with serve(ROOT) as client:
        setup = client.get("/api/calibrate/parameters", params={"robot": ROBOT}).json()
    others = {p["name"] for p in setup["others"]}  # (the six-bar's: 5.5W motors beside 11W)
    assert {"motor.free_current_a", "motor_5_5w.free_current_a", "thermal_5_5w.ambient_c"} <= others


def test_the_quick_fit_refuses_a_parameter_it_cant_fit_when_it_starts():
    request = {"kind": "calibrate", "robot": "examples/robots/full_omni_6m.yaml"}
    request["log"] = "examples/logs/full_omni_routine.csv"
    with serve(ROOT) as client:
        for fit, says in (
            (["motor.free_currant_a"], "can't fit motor.free_currant_a: unknown motor parameter"),
            (["wheels.omni.mu"], "can't fit wheels.omni.mu: unknown parameter group"),
            (["sensor.imu.scale_error"], "only physics parameters can be fitted"),
            (["motor.zero_voltage"], "it's a setting, one of a few words"),
        ):
            refused = client.post("/api/jobs", json={**request, "fit": fit})
            assert refused.status_code == 422 and says in refused.json()["detail"], refused.text
        twice = ["motor.free_current_a", "wheel.omni.lateral_mu", "motor.free_current_a"]
        started = client.post("/api/jobs", json={**request, "fit": twice})
        assert started.status_code == 200, started.text
        job = started.json()
        assert job["params"]["fit"] == ["motor.free_current_a", "wheel.omni.lateral_mu"]
        client.delete(f"/api/jobs/{job['id']}")


def test_a_fit_takes_parameters_that_are_only_valid_apart():
    from vexsim.calibration.fit import check_parameters

    # (a free current of 1 A is a stall current of 1 A: no matter, both are only names here)
    check_parameters(["motor.free_current_a", "motor.natural_stall_current_a"])
    with pytest.raises(ValueError, match="can't fit motor.speed"):
        check_parameters(["motor.speed"])


def test_a_fit_keeps_each_parameter_where_it_makes_a_robot():
    """A fraction up to 1, a current limit up to the stall current...: the fit looks only
    there, and a step past one isn't taken (motor.coulomb_fraction, from 0.3, failed on its
    first step: 'invalid overrides: motor.coulomb_fraction must be in [0, 1]')."""
    import numpy as np

    from vexsim.calibration.fit import fit
    from vexsim.calibration.log import RobotLog
    from vexsim.config import load_robot

    config = load_robot(ROOT / "examples/robots/full_omni_6m.yaml")
    log = RobotLog.read(ROOT / "examples/logs/full_omni_routine.csv")
    found = fit(config, log, ["motor.coulomb_fraction"], max_iterations=1)
    assert 0.3 < found.after["motor.coulomb_fraction"] <= 1.0

    from vexsim.calibration.fit import makes_a_robot, search_range

    names = ["motor.coulomb_fraction", "motor.current_limit_a", "motor.natural_stall_current_a"]
    names += ["field.wall_restitution", "thermal.ambient_c", "wheel.omni.lateral_mu"]

    def valid(theta) -> bool:
        return makes_a_robot(dict(zip(names, np.exp(theta).tolist(), strict=True)))

    start = np.log([0.3, 2.5, 4.69, 0.2, 25.0, 0.2])
    lower, upper = (np.exp(bound) for bound in search_range(valid, start))
    # each 20 times smaller to 20 times larger, but where it's valid, the others as they are
    assert upper == pytest.approx([1.0, 4.69, 4.69 * 20, 1.0, 55.0, 0.2 * 20])
    assert lower == pytest.approx([0.3 / 20, 2.5 / 20, 2.5, 0.2 / 20, 25 / 20, 0.2 / 20])
    now = start.copy()
    now[1] = np.log(1.0)  # the current limit fitted down: the stall current can follow it
    lower, upper = (np.exp(bound) for bound in search_range(valid, start, now))
    assert lower[2] == pytest.approx(1.0) and upper[1] == pytest.approx(4.69)


def test_a_parameter_the_log_cant_tell_leaves_the_others_known():
    """A traction wheel's grip on an omni drive changes nothing: its spread is unknown, and
    the omni wheels' isn't (both were, and the wheels' good fit read 'poorly determined')."""
    from vexsim.calibration.fit import fit
    from vexsim.calibration.log import RobotLog
    from vexsim.config import load_robot

    config = load_robot(ROOT / "examples/robots/full_omni_6m.yaml")
    log = RobotLog.read(ROOT / "examples/logs/full_omni_routine.csv")
    found = fit(config, log, ["wheel.omni.lateral_mu", "wheel.traction.mu"], max_iterations=1)
    assert found.uncertainty["wheel.traction.mu"] == float("inf")
    assert found.uncertainty["wheel.omni.lateral_mu"] < 0.05
    assert found.after["wheel.traction.mu"] == 1.1  # (as it was)


def test_a_fit_says_why_it_cant_start_from_a_value(tmp_path):
    from vexsim.calibration.fit import fit
    from vexsim.calibration.log import RobotLog
    from vexsim.config import load_robot

    config = load_robot(ROOT / "examples/robots/full_omni_6m.yaml")
    log = RobotLog.read(ROOT / "examples/logs/full_omni_routine.csv")
    with pytest.raises(ValueError, match="can't fit motor.max_drive_v: a fit scales its value"):
        fit(config, log, ["motor.max_drive_v"])
    with serve(ROOT) as client:
        setup = client.get(
            "/api/calibrate/parameters", params={"robot": "examples/robots/full_omni_6m.yaml"}
        ).json()
    assert "motor.max_drive_v" not in {p["name"] for p in setup["others"]}  # (no limit)


# --- the session's plan and program -----------------------------------------------------------


def finished(client, request: dict, timeout: float = 300) -> dict:
    import time

    started = client.post("/api/jobs", json=request)
    assert started.status_code == 200, started.text
    job = started.json()
    deadline = time.monotonic() + timeout
    while job["state"] in ("queued", "running"):
        assert time.monotonic() < deadline, f"{request['kind']} took too long"
        time.sleep(0.3)
        job = client.get(f"/api/jobs/{job['id']}").json()
    return job


def test_the_plan_alone_goes_in_the_folders_plan_and_its_files_download(client, workspace):
    plan = {"robot": ROBOT, "field": FIELD, "folder": "calibration/try", "workers": 2}
    job = finished(client, {"kind": "calibration_plan", **plan})
    assert job["state"] == "succeeded", job["error"]
    wrote = [f["path"] for f in job["result"]["wrote"]]
    assert wrote[:3] == [f"calibration/try/plan/plan.{x}" for x in ("txt", "yaml", "json")]
    assert not (workspace / "calibration" / "try" / "src").exists()  # no program
    program = client.get("/api/calibration/program", params={"folder": "calibration/try"}).json()
    assert not program["written"] and not program["other_main"]
    assert program["plan_files"] == [
        "calibration/try/plan/plan.txt",
        "calibration/try/plan/plan.yaml",
    ]
    placed = [t for t in program["plan"]["tests"] if t["place"]]
    assert placed and all(t["clearance_in"] > 0 for t in placed)  # each spot's room to spare

    text = client.get("/api/calibration/file", params={"path": "calibration/try/plan/plan.txt"})
    assert text.status_code == 200 and text.headers["content-type"].startswith("text/plain")
    assert 'filename="plan.txt"' in text.headers["content-disposition"]
    assert "Room to spare: " in text.text
    data = client.get("/api/calibration/file", params={"path": "calibration/try/plan/plan.yaml"})
    assert data.status_code == 200 and data.headers["content-type"].startswith("text/yaml")
    for path in (ROBOT, "calibration/try/plan/plan.json", "../outside/plan/plan.txt", "plan.txt"):
        missing = client.get("/api/calibration/file", params={"path": path})
        assert missing.status_code == 404, path

    # the program, written: what it wrote, file by file; then its plan is the program's
    job = finished(client, {"kind": "calibration_program", **plan})
    assert job["state"] == "succeeded", job["error"]
    states = {f["path"]: f["state"] for f in job["result"]["wrote"]}
    assert states["calibration/try/src/main.cpp"] == "new"
    assert states["calibration/try/plan/plan.txt"] == "written"
    refused = client.post("/api/jobs", json={"kind": "calibration_plan", **plan})
    assert refused.status_code == 422 and "has the calibration program" in refused.text


def test_the_program_is_written_over_another_programs_main_only_when_asked(client, workspace):
    team = workspace / "calibration" / "team"
    (team / "src").mkdir(parents=True)
    (team / "src" / "main.cpp").write_text("void opcontrol() { drive(); }\n")
    program = client.get("/api/calibration/program", params={"folder": "calibration/team"}).json()
    assert program["other_main"] and not program["written"] and program["other_code"] == []
    write = {"kind": "calibration_program", "robot": ROBOT, "field": FIELD}
    write.update(folder="calibration/team", workers=2)
    job = finished(client, write)
    assert job["state"] == "failed"
    assert job["error"].startswith("calibration/team/src/main.cpp isn't the calibration program's")
    assert job["error"].endswith("or tick Write over its src/main.cpp to write over it")
    job = finished(client, {**write, "force": True})
    assert job["state"] == "succeeded", job["error"]
    program = client.get("/api/calibration/program", params={"folder": "calibration/team"}).json()
    assert program["written"] and not program["other_main"]


def test_a_folder_with_code_of_its_own_is_never_written_over(client, workspace):
    """A team's competition project: its main.cpp is another program's, but so is the rest of
    its code, which writing over main.cpp wouldn't lift (the page offered to, all the same)."""
    team = workspace / "calibration" / "competition"
    (team / "src").mkdir(parents=True)
    (team / "src" / "main.cpp").write_text("void opcontrol() { drive(); }\n")
    (team / "src" / "autons.cpp").write_text("void left40() {}\n")
    folder = {"folder": "calibration/competition"}
    program = client.get("/api/calibration/program", params=folder).json()
    assert program["other_main"] and program["other_code"] == ["src/autons.cpp"]
    write = {"kind": "calibration_program", "robot": ROBOT, "field": FIELD, **folder}
    job = finished(client, {**write, "force": True})
    assert job["state"] == "failed"
    assert job["error"].startswith("calibration/competition has code of its own (src/autons.cpp)")
    assert (team / "src" / "main.cpp").read_text() == "void opcontrol() { drive(); }\n"


def test_the_programs_refusals_name_the_folder_as_the_page_does(tmp_path):
    """By its workspace path, / and all (on Windows, the folder's path replaced in the
    message left calibration/team\\src\\main.cpp); the command's, by the folder it was given."""
    from vexsim.calibration.program import ProgramError, check_folder

    folder = tmp_path / "team"
    (folder / "src").mkdir(parents=True)
    (folder / "src" / "main.cpp").write_text("void opcontrol() {}\n")
    with pytest.raises(ProgramError) as refused:
        check_folder(folder, force_it="tick it", name="calibration/team")
    said = str(refused.value)
    assert said.startswith("calibration/team/src/main.cpp isn't the calibration program's")
    assert said.endswith("or tick it") and str(tmp_path) not in said
    with pytest.raises(ProgramError) as refused:
        check_folder(folder)
    assert str(refused.value).startswith(f"{folder / 'src' / 'main.cpp'} isn't")
    assert str(refused.value).endswith("or --force writes over it")
    (folder / "src" / "autons.cpp").write_text("void left40() {}\n")
    with pytest.raises(ProgramError, match=r"^calibration/team has code of its own \(src/aut"):
        check_folder(folder, force=True, name="calibration/team")


def test_a_folders_plan_and_its_program_wait_for_each_other(client, workspace):
    """One plan of a folder at a time: the program asked for while its plan alone is being
    made is refused, not answered with the plan's job (which writes no program); and the plan
    asked for while the program is being written."""
    jobs = []
    try:
        for kind, other, says in (
            ("calibration_plan", "calibration_program", "a plan of calibration/a is being made"),
            ("calibration_program", "calibration_plan", "being written into calibration/b"),
        ):
            request = {"robot": ROBOT, "field": FIELD, "workers": 1}
            request["folder"] = "calibration/a" if kind == "calibration_plan" else "calibration/b"
            started = client.post("/api/jobs", json={"kind": kind, **request})
            assert started.status_code == 200, started.text
            jobs.append(started.json()["id"])
            refused = client.post("/api/jobs", json={"kind": other, **request})
            assert refused.status_code == 422 and says in refused.json()["detail"], refused.text
            again = client.post("/api/jobs", json={"kind": kind, **request})
            assert again.json()["id"] == jobs[-1]  # (the same, asked again: joined)
    finally:
        for job in jobs:
            client.delete(f"/api/jobs/{job}")


# --- logs from the card -----------------------------------------------------------------------


def card_log(path: Path, name: str, rows: int = 20) -> Path:
    """A routine's log as vexsim's logger saves it on the card."""
    lines = ["# vexsim-log: 2", f"# name: {name}", "time_ms,battery_mv,pose_odom_x_in"]
    lines += [f"{10 * k},12800,{k * 0.5}" for k in range(rows)]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_the_cards_logs_are_listed_and_copied_in(client, workspace, tmp_path, monkeypatch):
    from vexsim.calibration import session

    monkeypatch.setattr(session, "find_card", lambda: None)
    assert client.get("/api/calibration/card").json() == {"card": None, "logs": []}
    refused = client.post("/api/calibration/card", json={"names": ["x.csv"], "folder": "auton"})
    assert refused.status_code == 422 and "no SD card" in refused.json()["error"]

    card = tmp_path / "card"
    card.mkdir()
    card_log(card / "vexsim_0001_left_40.csv", "Left 40")
    card_log(card / "vexsim_0002_left_40.csv", "Left 40", rows=30)
    (card / "notes.txt").write_text("not a log\n")
    monkeypatch.setattr(session, "find_card", lambda: card)
    found = client.get("/api/calibration/card").json()
    assert found["card"] == str(card)
    assert [(log["name"], log["detail"]) for log in found["logs"]] == [
        ("vexsim_0001_left_40.csv", "robot log: Left 40"),
        ("vexsim_0002_left_40.csv", "robot log: Left 40"),
    ]
    names = ["vexsim_0001_left_40.csv", "vexsim_0002_left_40.csv"]
    copied = client.post(
        "/api/calibration/card", json={"names": names, "folder": "calibration/auton"}
    ).json()
    assert copied["copied"] == [f"calibration/auton/{n}" for n in names] and not copied["there"]
    assert (workspace / "calibration/auton/vexsim_0002_left_40.csv").read_bytes() == (
        card / "vexsim_0002_left_40.csv"
    ).read_bytes()
    # again: there already; another card's log of the same name goes beside it
    card_log(card / "vexsim_0001_left_40.csv", "Left 40", rows=40)
    again = client.post(
        "/api/calibration/card", json={"names": names, "folder": "calibration/auton"}
    ).json()
    assert again["copied"] == ["calibration/auton/vexsim_0001_left_40-2.csv"]
    assert again["there"] == ["calibration/auton/vexsim_0002_left_40.csv"]
    items = {
        i["path"] for i in client.get("/api/workspace", params={"fresh": True}).json()["items"]
    }
    assert "calibration/auton/vexsim_0001_left_40-2.csv" in items  # a robot log, to pick

    for request, says in (
        ({"names": ["notes.txt"], "folder": "auton"}, "isn't one of the card's logs"),
        ({"names": ["../../etc/passwd"], "folder": "auton"}, "isn't one of the card's logs"),
        ({"names": names, "folder": "../outside"}, "outside the workspace"),
        ({"names": names, "folder": "."}, "isn't a folder of its own"),
    ):
        refused = client.post("/api/calibration/card", json=request)
        assert refused.status_code == 422 and says in refused.json()["error"], refused.text
    assert not (tmp_path / "outside").exists()


def test_the_cards_logs_are_listed_from_another_drive(
    client, workspace, workspace_on_its_own_drive, tmp_path, monkeypatch
):
    """On Windows the card is a drive of its own (E:\\), which no path from the workspace's
    (C:\\...) leads to: os.path.relpath raises there, and the card's listing answered 500."""
    from vexsim.calibration import session

    card = tmp_path / "card"  # (not in the workspace: the drive the card is)
    card.mkdir()
    card_log(card / "vexsim_0001_left_40.csv", "Left 40")
    monkeypatch.setattr(session, "find_card", lambda: card)
    found = client.get("/api/calibration/card")
    assert found.status_code == 200, found.text
    logs = [(log["name"], log["detail"]) for log in found.json()["logs"]]
    assert logs == [("vexsim_0001_left_40.csv", "robot log: Left 40")]
    request = {"names": ["vexsim_0001_left_40.csv"], "folder": "calibration/auton"}
    copied = client.post("/api/calibration/card", json=request).json()
    assert copied["copied"] == ["calibration/auton/vexsim_0001_left_40.csv"]


# --- a session fitted with the command, seen in the app -------------------------------------


def test_a_session_fitted_with_the_command_shows_in_the_app_and_applies(
    workspace, monkeypatch, capsys
):
    from vexsim.calibration import session_fit
    from vexsim.calibration.session import Run, Session
    from vexsim.cli import main
    from vexsim.config import load_robot

    robot = workspace / ROBOT
    config = load_robot(robot)
    folder = workspace / "calibration" / "2026-11-07"
    run = Run("vexsim_0001_push.csv", "push", 1, "push", 0, "finished", "good", True)
    Session(folder, config.name, [run]).save()
    value = session_fit.Value("wheel.omni.rolling_resistance", 0.004, 0.006, 0.0001, 0.0005)
    step = session_fit.Step("Push: the wheels' rolling", [value], runs=[run.file])
    found = session_fit.Calibration(config.name, folder, [step], config, {}, {}, {}, {})
    monkeypatch.setattr(session_fit, "calibrate", lambda *args, **kwargs: found)
    assert main(["calibrate", str(robot), str(folder)]) == 0  # (a terminal's fit: no --apply)
    assert "1 change(s) to write" in capsys.readouterr().out
    assert {"report.md", "changes.yaml", "report.json"} <= {
        p.name for p in (folder / "report").iterdir()
    }
    with serve(workspace) as client:
        session = "calibration/2026-11-07"
        state = client.get("/api/calibration/session", params={"path": session, "robot": ROBOT})
        report = state.json()["report"]
        assert report["robot_file"] == ROBOT  # (the command's full path, as the workspace names it)
        location = 'overrides["wheel.omni.rolling_resistance"]'
        assert [(c["location"], c["value"]) for c in report["changes"]] == [(location, 0.006)]
        text = robot.read_text(encoding="utf-8")
        applied = client.post("/api/calibration/apply", json={"session": session, "text": text})
        assert applied.status_code == 200 and applied.json()["changes"] == 1
        assert "wheel.omni.rolling_resistance: 0.006" in applied.json()["text"]
        for name, says in (("report.md", "# "), ("changes.yaml", location)):
            served = client.get(
                "/api/calibration/file", params={"path": f"{session}/report/{name}"}
            )
            assert served.status_code == 200 and says in served.text, name


@pytest.mark.filterwarnings("ignore:No artists with labels")  # (made-up runs read nothing)
def test_a_check_made_with_the_command_is_kept_with_the_apps(workspace, team, monkeypatch, capsys):
    from tests.test_auton_check import drive, made_check
    from vexsim.calibration import auton
    from vexsim.cli import main

    check = made_check(drive(), (110.3, 0.2, 0.5), [drive()] * 3, [(110.0, 0.0, 0.0)] * 3)
    seen = {}

    def check_auton(*args, **kwargs):
        seen.update(kwargs)
        return check

    monkeypatch.setattr(auton, "check_auton", check_auton)
    monkeypatch.chdir(workspace)
    (workspace / "logs").mkdir()
    card_log(workspace / "logs" / "vexsim_0001_left_40.csv", "Left 40")
    end = LEFT_40_END
    args = ["calibration", "check-auton", TEAM_ROBOT, "logs/vexsim_0001_left_40.csv"]
    args += ["--program", TEAM_PROJECT, "--field", TEAM_FIELD, "--end", end]
    assert main([*args, "--env", "VEXSIM_TRACKING=odom", "--out", "left40_check"]) == 0
    said = capsys.readouterr().out
    assert "kept with the app's checks, as left40 against 1 real run" in said
    assert seen["env"] == {"VEXSIM_TRACKING": "odom"}
    assert (workspace / "left40_check" / "report.md").is_file()  # where the command wrote it

    with serve(workspace) as client:
        (about,) = client.get("/api/results/checks").json()
        assert about["title"] == "left40 against 1 real run"
        shown = client.get(f"/api/results/checks/{about['id']}").json()
        report = client.get(f"/api/results/checks/{about['id']}/files/report.md")
    named = (shown["robot"], shown["field"], shown["program"])
    assert named == (TEAM_ROBOT, TEAM_FIELD, TEAM_PROJECT)
    assert shown["runs"][0]["log"] == "logs/vexsim_0001_left_40.csv"  # as the workspace names it
    assert shown["runs"][0]["end"] == end and shown["env"] == {"VEXSIM_TRACKING": "odom"}
    assert shown["passed"] and len(shown["sims"]) == 3
    assert report.status_code == 200
    written = (workspace / "left40_check" / "report.md").read_text(encoding="utf-8")
    assert report.text.replace("\r\n", "\n") == written  # (the computer's own line ends)
    plots = {p.name for p in (workspace / "left40_check").glob("*.png")}
    assert set(shown["plots"]) == plots  # (copied, with the report: none without matplotlib)


def test_a_checks_report_downloads_from_its_result(client, workspace):
    from vexsim.app import results

    store = results.results_root(workspace, "checks")
    result_id, folder = results.new_result(store)
    (folder / "report.md").write_bytes(b"# Autonomous check: left40\n")  # (as is, on Windows too)
    results.write_result(folder, "checks", "left40 against 1 real run", "passes", {})
    served = client.get(f"/api/results/checks/{result_id}/files/report.md")
    assert served.status_code == 200 and served.text == "# Autonomous check: left40\n"
    assert served.headers["content-type"].startswith("text/markdown")
    assert 'attachment; filename="report.md"' in served.headers["content-disposition"]
