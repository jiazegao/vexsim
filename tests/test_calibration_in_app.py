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
