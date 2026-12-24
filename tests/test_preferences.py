"""This computer's settings for builds and runs (phase 27, vexsim/app/preferences.py): the
compiler, LemLib's source and version, the physics step and the PROS CLI, kept in vexsim's
folder for this user (the tests' own: tests/conftest.py), each checked as it's saved, and set
in the server's environment, where every build, job and run inherits it. A variable set before
vexsim started wins. And the build and the compiler's check as the Build page starts them:
with parallel compiles, and with the g++ to check."""

from __future__ import annotations

import json
import shutil
import sys
import time
from pathlib import Path

import pytest

from tests.conftest import ROOT
from vexsim.app import jobs, preferences
from vexsim.app.preferences import VARIABLES, PreferenceError, Preferences, check

TOKEN = "test-token"


@pytest.fixture
def environment(monkeypatch) -> dict[str, str]:
    """None of the settings' variables set, as at a plain start (and as they were after)."""
    for var in VARIABLES.values():
        monkeypatch.delenv(var, raising=False)
    return {}


def lemlib_checkout(folder: Path) -> Path:
    for part in ("src/lemlib", "include/lemlib"):
        (folder / part).mkdir(parents=True)
    return folder


def test_each_setting_is_checked_as_its_saved(tmp_path):
    gxx = shutil.which("g++") or sys.executable  # (a program that's there)
    source = lemlib_checkout(tmp_path / "LemLib")
    values = {"cxx": gxx, "lemlib_source": str(source), "lemlib_version": "0.5.6", "step": "python"}
    assert check(values) == {**values, "pros": ""}
    assert check({}) == dict.fromkeys(VARIABLES, "")  # nothing set: vexsim as it is
    for given, why in (
        ({"cxx": "g++ -O2"}, "Compiler: g++ -O2 isn't a program on PATH or a file"),
        ({"cxx": "bin/g++"}, "Compiler: bin/g++ isn't a full path"),
        ({"cxx": "g++\nrm -rf x"}, "Compiler: one program, its name or its full path"),
        ({"pros": str(tmp_path / "nowhere")}, "PROS CLI: "),
        ({"lemlib_source": str(tmp_path)}, "isn't a LemLib checkout"),
        ({"lemlib_source": "LemLib"}, "isn't a folder's full path"),
        ({"lemlib_version": "latest"}, "LemLib version: latest isn't a version"),
        ({"step": "fast"}, "Physics step: one of python, compiled, check, or automatic"),
        ({"jobs": "4"}, "there's no setting jobs"),
    ):
        with pytest.raises(PreferenceError, match=why.replace("+", r"\+")):
            check(given)


@pytest.fixture
def unsaved():
    """No settings saved, before and after."""
    preferences.path().unlink(missing_ok=True)
    yield
    preferences.path().unlink(missing_ok=True)


def test_saved_settings_are_set_in_the_environment_but_one_set_before_wins(unsaved):
    environ = {"PATH": "x", "VEXSIM_STEP": "check"}  # (vexsim's own tests' step, say)
    held = Preferences(environ)
    assert held.fixed == {"step": "check"} and held.saved == dict.fromkeys(VARIABLES, "")
    held.save({"lemlib_version": "0.5.6", "step": "python"})
    assert environ == {"PATH": "x", "VEXSIM_STEP": "check", "VEXSIM_LEMLIB_VERSION": "0.5.6"}
    saved = json.loads(preferences.path().read_text(encoding="utf-8"))
    assert saved == {"lemlib_version": "0.5.6", "step": "python"}  # kept, though it doesn't win
    again = Preferences({})  # the next start: what's saved
    assert again.environ == {"VEXSIM_LEMLIB_VERSION": "0.5.6", "VEXSIM_STEP": "python"}
    again.save({"step": "python"})  # a setting emptied leaves its variable unset
    assert again.environ == {"VEXSIM_STEP": "python"}
    with pytest.raises(PreferenceError):
        again.save({"step": "fast"})
    assert again.environ == {"VEXSIM_STEP": "python"}  # (nothing saved)
    again.save({})
    assert again.environ == {} and not json.loads(preferences.path().read_text())
    # a file that doesn't read, or a value that doesn't, is as nothing saved
    preferences.path().write_text('{"step": "fast", "lemlib_version": "0.5.7"}', encoding="utf-8")
    assert Preferences({}).saved == {**dict.fromkeys(VARIABLES, ""), "lemlib_version": "0.5.7"}
    preferences.path().write_text("[unclosed", encoding="utf-8")
    assert Preferences({}).saved == dict.fromkeys(VARIABLES, "")


@pytest.fixture
def client(environment, unsaved):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        ROOT, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as test_client:
        test_client.headers["authorization"] = f"Bearer {TOKEN}"
        yield test_client


def test_the_server_reads_and_saves_the_settings_for_its_builds_and_runs(client, tmp_path):
    import os

    first = client.get("/api/preferences").json()
    assert first["saved"] == {
        "cxx": "", "lemlib_source": "", "lemlib_version": "", "step": "", "pros": "",
    }  # fmt: skip
    assert first["environment"] == {} and first["variables"]["cxx"] == "VEXSIM_CXX"
    assert first["file"] == str(preferences.path())
    source = str(lemlib_checkout(tmp_path / "LemLib"))
    wanted = {"lemlib_source": source, "lemlib_version": "0.5.6", "step": "python"}
    saved = client.put("/api/preferences", json=wanted).json()
    assert saved["saved"] == {**first["saved"], **wanted}
    # set in the server's environment: every job and run it starts from now on has them
    assert os.environ["VEXSIM_LEMLIB_SOURCE"] == source and os.environ["VEXSIM_STEP"] == "python"
    assert saved["problem"] is None
    # one that isn't right saves none, and the answer says why
    refused = client.put("/api/preferences", json={**wanted, "cxx": "g++ && echo hi"}).json()
    assert "Compiler: g++ && echo hi isn't a program on PATH" in refused["problem"]
    assert refused["saved"] == saved["saved"]  # as it was
    wrong = client.put("/api/preferences", json={"step": "fast"})
    assert wrong.status_code == 422  # not a step
    assert client.get("/api/preferences").json()["saved"] == saved["saved"]
    # both steps, compared at every step (slow, to diagnose the physics): a setting like any other
    both = client.put("/api/preferences", json={**wanted, "step": "check"}).json()
    assert both["problem"] is None and both["saved"]["step"] == "check"
    assert os.environ["VEXSIM_STEP"] == "check"
    client.put("/api/preferences", json=wanted)
    client.put("/api/preferences", json={})
    assert "VEXSIM_STEP" not in os.environ and "VEXSIM_LEMLIB_SOURCE" not in os.environ
    # saved by another vexsim since (one open on another folder): a look reads them again
    preferences.write({"lemlib_version": "0.5.7"})
    assert client.get("/api/preferences").json()["saved"]["lemlib_version"] == "0.5.7"
    assert os.environ["VEXSIM_LEMLIB_VERSION"] == "0.5.7"
    client.put("/api/preferences", json={})


def test_a_variable_set_before_the_server_started_wins_and_the_page_is_told(
    environment, unsaved, monkeypatch
):
    pytest.importorskip("fastapi")
    import os

    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_CXX", "g++-14")
    app = create_app(
        ROOT, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        assert client.get("/api/preferences").json()["environment"] == {"cxx": "g++-14"}
        gxx = shutil.which("g++") or sys.executable
        saved = client.put("/api/preferences", json={"cxx": gxx}).json()
        assert saved["saved"]["cxx"] == gxx and os.environ["VEXSIM_CXX"] == "g++-14"
        client.put("/api/preferences", json={})
    assert os.environ["VEXSIM_CXX"] == "g++-14"


def test_what_a_setting_its_variable_sets_names_may_have_gone_and_the_rest_still_save(
    environment, unsaved, monkeypatch, tmp_path
):
    """A Mac's g++-14 saved, then Homebrew's g++-15 named by VEXSIM_CXX (the saved one gone);
    a LemLib checkout saved, then deleted; a PROS CLI saved, then moved. Their variables set
    them now, so the card shows those, and sends what's saved, unseen, with every save: that
    mustn't stop the user saving the others. Without its variable, a setting is used, so what
    it names must be there (the card shows it, to put right)."""
    pytest.importorskip("fastapi")
    import os

    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    gone = {
        "cxx": "no-such-g++",
        "lemlib_source": str(tmp_path / "LemLib"),
        "pros": str(tmp_path / "gone" / "pros"),  # (a full path here: C:\... on Windows)
    }
    preferences.write(gone)
    gxx = shutil.which("g++") or sys.executable
    monkeypatch.setenv("VEXSIM_CXX", gxx)
    monkeypatch.setenv("VEXSIM_LEMLIB_SOURCE", str(lemlib_checkout(tmp_path / "LemLib-2")))
    monkeypatch.setenv("VEXSIM_PROS", "pros")
    app = create_app(
        ROOT, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        shown = client.get("/api/preferences").json()
        assert shown["saved"] == {**shown["saved"], **gone}
        assert set(shown["environment"]) == set(gone)
        # the page's draft: what's saved, with LemLib's version typed in
        draft = {**shown["saved"], "lemlib_version": "0.5.6"}
        saved = client.put("/api/preferences", json=draft).json()
        assert saved["problem"] is None
        assert saved["saved"] == draft  # (those three kept as they were)
        assert os.environ["VEXSIM_LEMLIB_VERSION"] == "0.5.6" and os.environ["VEXSIM_CXX"] == gxx
        # what they name needn't be there, but each must still read as one
        relative = client.put("/api/preferences", json={**draft, "cxx": "bin/g++"}).json()
        assert relative["problem"] == (
            "Compiler: bin/g++ isn't a full path (a name on PATH has no / in it)"
        )
        client.put("/api/preferences", json={})
    with pytest.raises(PreferenceError, match="Compiler: no-such-g\\+\\+ isn't a program on PATH"):
        Preferences({}).save(gone)


def test_the_compilers_check_takes_the_g_plus_plus_named(client):
    """`vexsim doctor --cxx` from the Build page: the g++ in its Compiler box, checked before
    it's saved, run as the command runs it (no shell)."""
    started = client.post("/api/jobs", json={"kind": "doctor", "cxx": "no-such-g++"}).json()
    assert started["params"] == {"cxx": "no-such-g++"}
    assert started["title"] == "Check the compiler: no-such-g++"
    deadline = time.monotonic() + 180  # (a busy CI runner has taken over a minute to start a job)
    job = started
    while job["state"] in ("queued", "running"):
        assert time.monotonic() < deadline
        time.sleep(0.1)
        job = client.get(f"/api/jobs/{started['id']}").json()
    assert job["result"] == {"ok": False}
    assert "[FAIL] compiler   compiler not found: no-such-g++" in job["log"]
    relative = client.post("/api/jobs", json={"kind": "doctor", "cxx": "bin/g++"})
    assert relative.status_code == 422 and "isn't a full path" in relative.json()["detail"]


def test_a_build_takes_its_parallel_compiles(client, monkeypatch):
    """`vexsim build --jobs N` from the Build page: the build job has them (a job that stands
    in for it here), and gives them to the build (one that stands in for it)."""
    project = "examples/pros_projects/minimal_pros4"

    def submit(kind: str, params: dict, *, title: str = "", key: str | None = None) -> jobs.Job:
        return jobs.Job("job1", kind, title, params, key or "job1")

    monkeypatch.setattr(client.app.state.server.jobs, "submit", submit)
    asked = {"kind": "build", "project": project, "workers": 3}
    params = client.post("/api/jobs", json=asked).json()["params"]
    assert params["workers"] == 3 and params["project"] == str(ROOT / project)
    alone = client.post("/api/jobs", json={"kind": "build", "project": project}).json()
    assert "workers" not in alone["params"]  # one compile per core, as vexsim build has it
    refused = client.post("/api/jobs", json={**asked, "workers": 0})
    assert refused.status_code == 422

    class Built:
        executable, linked, compiled, total, seconds = Path("robot_host"), True, 1, 1, 0.5
        routines, functions_left_out, notes = ["left"], {}, ["a note"]

    given = {}

    def build_project(project, **kwargs):
        given.update(kwargs)
        return Built()

    monkeypatch.setattr("vexsim.bridge.build.build_project", build_project)
    result = jobs.build({**params, "project": str(ROOT / project)}, lambda line: None)
    assert given["workers"] == 3 and given["route"] is None
    assert result["routines"] == ["left"] and result["notes"] == ["a note"]
