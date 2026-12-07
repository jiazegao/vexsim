"""Phase 27.4: calibration all in the app. vexsim's logger added to a project (``vexsim logger
add``), through the server; each test's endpoints and jobs, on a workspace of its own."""

import shutil
from pathlib import Path

import pytest

from tests.conftest import ROOT
from vexsim.bridge.logger import MAIN_CPP, MAIN_CPP_LEMLIB, logger_files

pytest.importorskip("fastapi")

TOKEN = "test-token"
ROBOT = "examples/robots/1239e_2026-27.yaml"
FIELD = "examples/fields/1239e_2026-27.yaml"
PROJECT = "examples/pros_projects/1239e_2026-27"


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
    """A workspace of the test's own: 1239E's robot and field, and a PROS project with no
    logger."""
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


def test_1239es_code_has_the_logger_and_starts_a_log():
    with serve(ROOT) as client:
        found = client.get("/api/logger", params={"project": PROJECT}).json()
    assert [f["state"] for f in found["files"]] == ["same", "same"]
    assert found["starts"] and found["lemlib"]


# --- the check: its routine and the program's environment -------------------------------------


def test_the_check_runs_the_routine_and_environment_given(monkeypatch, tmp_path):
    from vexsim.app import calsession
    from vexsim.calibration import auton

    seen = {}

    def check_auton(*args, **kwargs):
        seen.update(kwargs)
        raise auton.AutonError("seen")

    monkeypatch.setattr(auton, "check_auton", check_auton)
    params = {
        "robot": str(ROOT / ROBOT),
        "field": str(ROOT / FIELD),
        "program": str(ROOT / PROJECT),
        "logs": [str(ROOT / "examples/logs/full_omni_routine.csv")],
        "ends": ["front-left: 27 from +x, 56.75 from +y; back-right: 19.5 from +x, 39.5 from +y"],
        "routine": "left40",
        "env": {"VEXSIM_TRACKING": "odom"},
        "root": str(ROOT),
        "results": str(tmp_path / "checks"),
    }
    with pytest.raises(ValueError, match="seen"):
        calsession.check_job(params, lambda line: None)
    assert seen["routine"] == "left40" and seen["env"] == {"VEXSIM_TRACKING": "odom"}
    seen.clear()
    with pytest.raises(ValueError, match="seen"):
        calsession.check_job({**params, "routine": None, "env": {}}, lambda line: None)
    assert seen["routine"] is None and not seen["env"]  # as the logs name it, as it is


def test_the_check_takes_only_a_routine_the_project_has():
    check = {
        "kind": "calibration_check",
        "robot": ROBOT,
        "field": FIELD,
        "program": PROJECT,
        "logs": ["examples/logs/full_omni_routine.csv"],
        "ends": ["front-left: 27 from +x, 56.75 from +y; back-right: 19.5 from +x, 39.5 from +y"],
    }
    with serve(ROOT) as client:
        for routine, says in (
            ("left41", "has no routine left41() (its routines: "),
            ("autonomous", "has no routine autonomous()"),
        ):
            refused = client.post("/api/jobs", json={**check, "routine": routine})
            assert refused.status_code == 422 and says in refused.json()["detail"], refused.text
        bare = {**check, "program": "examples/pros_projects/calibration", "routine": "run"}
        refused = client.post("/api/jobs", json=bare)
        assert refused.status_code == 422
        assert "has no include/custom/auton.hpp" in refused.json()["detail"], refused.text
        env = {"VEXSIM_TRACKING": "odom"}
        started = client.post("/api/jobs", json={**check, "routine": "left40", "env": env})
        assert started.status_code == 200, started.text
        job = started.json()
        assert job["params"]["routine"] == "left40" and job["params"]["env"] == env
        client.delete(f"/api/jobs/{job['id']}")
