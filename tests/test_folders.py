"""The app itself (phase 27, vexsim/app/folders.py, vexsim/ui/server/desktop.py): the folders it
can open, which are those vexsim was started on from outside the browser and the folders inside
the one open that vexsim opens as their own, never one the browser names; another folder opened
in place of the one open, on the same server and key, while no run or job is going; a page
loaded on the folder left does nothing to the new one; Stop vexsim; and where vexsim keeps its
files.

Each test keeps its own list of folders (VEXSIM_USER_DIR), never the real user's."""

from __future__ import annotations

import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from urllib.parse import quote

import pytest

from tests.conftest import ROOT
from vexsim.app import folders

TOKEN = "test-token"
ROBOT = ROOT / "examples" / "robots" / "full_omni_6m.yaml"
FIELD = ROOT / "examples" / "fields" / "v5rc_empty.yaml"


@pytest.fixture(autouse=True)
def own_user_folder(tmp_path, monkeypatch):
    """This test's own folder for the user (the list of folders), and its own runs' folder."""
    monkeypatch.setenv("VEXSIM_USER_DIR", str(tmp_path / "user"))
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))


def project(folder: Path, library: str = "") -> Path:
    """A PROS project's bones: project.pros, its src/ and include/ (with a library's headers)."""
    (folder / "src").mkdir(parents=True)
    (folder / "include").mkdir()
    (folder / "project.pros").write_text("{}\n", encoding="utf-8")
    if library == "fblib":
        (folder / "include" / "FBLib").mkdir()
        (folder / "include" / "FBLib" / "Chassis.hpp").write_text("// FBLib\n")
    return folder


@pytest.fixture
def team(tmp_path) -> Path:
    """A team's folder: a robot and a program of its own; an FBLib checkout inside it (a PROS
    project with its own saved runs and robots, the list's one item); a season's folder with
    saved runs of its own; a PROS project with nothing of vexsim's; and folders the list never
    looks in."""
    team = tmp_path / "team"
    (team / "robots").mkdir(parents=True)
    shutil.copy(ROBOT, team / "robots" / "bot.yaml")
    shutil.copy(ROOT / "examples" / "programs" / "tour.py", team / "tour.py")
    fblib = project(team / "fblib", "fblib")
    (fblib / ".vexsim").mkdir()
    (fblib / ".vexsim" / "launch.yaml").write_text(
        "configurations:\n  - name: Left\n    robot: sim/robots/six_bar.yaml\n", encoding="utf-8"
    )
    (fblib / "sim" / "robots").mkdir(parents=True)
    shutil.copy(ROBOT, fblib / "sim" / "robots" / "six_bar.yaml")
    shutil.copy(FIELD, fblib / "sim" / "field.yaml")
    season = team / "seasons" / "2026"
    (season / ".vexsim").mkdir(parents=True)
    (season / ".vexsim" / "launch.yaml").write_text("configurations: []\n", encoding="utf-8")
    project(team / "plain")  # nothing of vexsim's: the list's item is all there is to it
    project(team / ".hidden" / "fblib", "fblib")
    (team / ".hidden" / "fblib" / ".vexsim").mkdir()
    project(team / "node_modules" / "thing")
    (team / "node_modules" / "thing" / ".vexsim").mkdir()
    return team


@pytest.fixture
def client(team):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        team, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as test_client:
        test_client.headers["authorization"] = f"Bearer {TOKEN}"
        yield test_client


# --- the folders the app can open -----------------------------------------------------------


def test_the_folders_vexsim_is_started_on_are_kept_for_this_user(tmp_path):
    first, second = tmp_path / "first", tmp_path / "second"
    first.mkdir()
    second.mkdir()
    assert folders.recent() == []
    folders.record(first)
    folders.record(second)
    folders.record(first)  # again: first again, once
    assert folders.recent() == [first.resolve(), second.resolve()]
    assert folders.path() == tmp_path / "user" / "folders.json"  # beside preferences.json
    second.rmdir()  # gone: not offered, though it stays in the list (a drive may come back)
    assert folders.recent() == [first.resolve()]
    assert len(json.loads(folders.path().read_text(encoding="utf-8"))["folders"]) == 2
    for n in range(folders.KEEP + 3):
        (tmp_path / f"f{n}").mkdir()
        folders.record(tmp_path / f"f{n}")
    kept = folders.recent()
    assert len(kept) == folders.KEEP and kept[0] == (tmp_path / f"f{folders.KEEP + 2}").resolve()
    # a list that doesn't read, or an entry that isn't a folder's full path, is as nothing kept
    folders.path().write_text('{"folders": ["relative", 3, null]}', encoding="utf-8")
    assert folders.recent() == []
    folders.path().write_text("[unclosed", encoding="utf-8")
    assert folders.recent() == []


# the repository's scripts that start vexsim ui (VS Code's panel starts it for run.mjs), and the
# environments they give it, by the key that names each
SCRIPTS = {
    "frontend/playwright.config.ts": "env",
    "frontend/vscode-test/run.mjs": "extensionTestsEnv",
    "frontend/scripts/pictures.mjs": "env",
}


def test_the_repositorys_own_scripts_leave_the_users_list_alone():
    """The browser tests, the VS Code test and the pictures script start vexsim ui on this
    repository, which puts its folder in the user's list: each gives it a user's folder of its
    own (VEXSIM_USER_DIR), so the list it writes is theirs, not the real user's."""
    for name, key in SCRIPTS.items():
        text = (ROOT / name).read_text(encoding="utf-8")
        environments = re.findall(rf"\b{key}: \{{([^}}]*)\}}", text)
        assert environments, f"{name} has no {key}"
        for environment in environments:
            assert "VEXSIM_USER_DIR" in environment, f"{name}: {key}: {{{environment}}}"


def test_the_folders_inside_one_that_vexsim_opens_as_their_own(team):
    found = {item.relative: item for item in folders.inside(team)}
    assert sorted(found) == ["fblib", "seasons/2026"]  # not plain, nor what the list skips
    assert found["fblib"].path == (team / "fblib").resolve()
    fblib = "PROS project with FBLib, with its own saved runs, robots and fields"
    assert found["fblib"].detail == fblib
    assert found["seasons/2026"].detail == "Folder, with its own saved runs"
    (team / "plain" / ".vexsim").mkdir()  # vexsim was opened on it: it has files of its own
    plain = {item.relative: item for item in folders.inside(team)}["plain"]
    assert plain.detail == "PROS project, opened in vexsim before"
    assert folders.inside(team / "fblib") == []  # a project's own folders are its code


def test_only_those_folders_can_be_opened(team, tmp_path):
    root, other = team.resolve(), tmp_path / "other"
    elsewhere, was = tmp_path / "elsewhere", tmp_path / "was"
    for folder in (other, elsewhere, was):
        folder.mkdir()
    folders.record(was)
    folders.record(other)
    was.rmdir()
    started = root
    assert folders.openable(str(other), root, started) == other.resolve()  # started on before
    assert folders.openable(str(team / "fblib"), root, started) == (team / "fblib").resolve()
    assert folders.openable(str(root), root, started) == root  # (the one open)
    # once a folder inside is open, the one vexsim was started on can be opened again
    assert folders.openable(str(team), (team / "fblib").resolve(), started) == root
    refused = [
        str(elsewhere),  # never opened from outside the browser, nor inside this one
        str(tmp_path),  # the folder above
        str(team / ".." / "elsewhere"),
        str(team / "fblib" / ".." / "fblib"),  # (offered, but not by this path)
        # inside, but not folders vexsim opens as their own: the dialog doesn't offer them
        str(team / "plain"),
        str(team / "robots"),
        str(team / ".hidden" / "fblib"),
        "team/fblib",  # (not a full path)
        "",
        str(team / "robots" / "bot.yaml"),  # inside, but not a folder
        str(team / "gone"),
        str(was),
    ]
    for wanted in refused:
        with pytest.raises(ValueError):
            folders.openable(wanted, root, started)
    with pytest.raises(ValueError, match="start vexsim on it once"):
        folders.openable(str(elsewhere), root, started)
    with pytest.raises(ValueError, match="nor one inside team that it opens as a folder of its"):
        folders.openable(str(team / "plain"), root, started)
    for gone in (team / "gone", was):  # (offered once, say: the dialog was open meanwhile)
        with pytest.raises(ValueError, match="isn't there any more"):
            folders.openable(str(gone), root, started)
    if sys.platform != "win32":  # (a link inside that leads outside is outside)
        (team / "link").symlink_to(elsewhere, target_is_directory=True)
        with pytest.raises(ValueError, match="isn't a folder vexsim was started on"):
            folders.openable(str(team / "link"), root, started)


def test_a_folder_the_page_made_up_is_refused_without_a_look(team, tmp_path, monkeypatch):
    """The path the page sends is compared with those it was offered before anything on disk
    is looked at: on Windows, looking at a network share's folder (\\\\computer\\share) would
    connect to that computer, with the user's credentials, before it was refused."""
    root = team.resolve()
    made_up = [tmp_path / "share" / "folder", team / ".." / "share" / "folder"]
    if sys.platform == "win32":
        made_up += [Path(r"\\computer\share\folder"), Path(rf"\\?\{root / 'fblib'}")]
    looked: list[Path] = []

    def spying(real):
        def spy(self, *args, **kwargs):
            if any(self == path or path in self.parents for path in made_up):
                looked.append(self)
            return real(self, *args, **kwargs)

        return spy

    for name in ("resolve", "is_dir", "exists", "stat"):
        monkeypatch.setattr(Path, name, spying(getattr(Path, name)))
    for wanted in made_up:
        with pytest.raises(ValueError, match="isn't a folder vexsim was started on"):
            folders.openable(str(wanted), root, root)
    assert looked == []
    assert folders.openable(str(team / "fblib"), root, root) == root / "fblib"  # (offered)


# --- opening one: the same server, on another folder ------------------------------------------


def test_the_page_lists_the_folders_it_can_open(client, team, tmp_path):
    other = tmp_path / "other"
    other.mkdir()
    folders.record(other)
    listed = client.get("/api/folders").json()
    assert listed["folder"] == str(team.resolve()) and listed["busy"] is None
    # the folder this vexsim was started on is offered, if the list doesn't have it (the server
    # was made here, not by `vexsim ui`, which keeps it in the list)
    assert [f["path"] for f in listed["recent"]] == [str(team.resolve()), str(other.resolve())]
    assert [f["name"] for f in listed["recent"]] == ["team", "other"]
    inside = {f["name"]: f for f in listed["inside"]}
    assert sorted(inside) == ["fblib", "seasons/2026"]
    assert inside["fblib"]["path"] == str((team / "fblib").resolve())
    assert inside["fblib"]["detail"].startswith("PROS project with FBLib")


def test_another_folder_opens_in_place_of_this_one_on_the_same_key(client, team, tmp_path):
    assert any(i["path"] == "fblib" and i["kind"] == "project" for i in items(client))
    opened = client.post("/api/folders/open", json={"path": str(team / "fblib")})
    assert opened.status_code == 200, opened.text
    fblib = str((team / "fblib").resolve())
    assert opened.json()["workspace"] == fblib and opened.json()["workspace_name"] == "fblib"
    assert client.get("/api/info").json()["workspace"] == fblib
    # its own robots, fields and saved runs, which the team's list had as one item
    paths = {i["path"] for i in items(client)}
    assert {"sim/robots/six_bar.yaml", "sim/field.yaml"} <= paths
    assert "robots/bot.yaml" not in paths
    saved = client.get("/api/configurations").json()["configurations"]
    assert [c["name"] for c in saved] == ["Left"]
    # the same key, and no other
    assert client.get("/api/info", headers={"authorization": "Bearer wrong"}).status_code == 401
    client.cookies.clear()
    assert client.get(f"/api/info?token={TOKEN}").status_code == 200
    # what it reaches is inside the folder open now
    outside = client.post("/api/preview", json={"robot": "../robots/bot.yaml"})
    assert outside.status_code == 422 and "outside the workspace" in outside.json()["error"]
    # nothing inside it to offer; the team's folder, which vexsim was started on, to go back to
    listed = client.get("/api/folders").json()
    assert listed["folder"] == fblib and listed["inside"] == []
    assert [f["path"] for f in listed["recent"]] == [str(team.resolve())]
    back = client.post("/api/folders/open", json={"path": str(team)})
    assert back.status_code == 200 and back.json()["workspace"] == str(team.resolve())
    assert "robots/bot.yaml" in {i["path"] for i in items(client)}
    again = client.post("/api/folders/open", json={"path": str(team)})  # the one open: as it is
    assert again.status_code == 200 and again.json()["workspace"] == str(team.resolve())


def items(client) -> list[dict]:
    return client.get("/api/workspace?fresh=true").json()["items"]


def test_the_page_opens_no_folder_of_its_own(client, team, tmp_path):
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    offered = {f["path"] for f in client.get("/api/folders").json()["inside"]}
    assert str(team / "plain") not in offered  # (a PROS project with nothing of vexsim's)
    for wanted in (str(elsewhere), str(tmp_path), str(team / ".." / "elsewhere"), "fblib", "/"):
        refused = client.post("/api/folders/open", json={"path": wanted})
        assert refused.status_code == 422, wanted
    refused = client.post("/api/folders/open", json={"path": str(team / "plain")})
    assert refused.status_code == 422 and "start vexsim on it once" in refused.json()["detail"]
    assert client.get("/api/info").json()["workspace"] == str(team.resolve())


def test_a_run_or_a_job_going_keeps_the_folder_open(client, team):
    server = client.app.state.server
    started = client.post("/api/sessions", json={"spec": {"robot": "robots/bot.yaml"}})
    assert started.status_code == 200, started.text
    session = started.json()["id"]
    wanted = {"path": str(team / "fblib")}
    refused = client.post("/api/folders/open", json=wanted)
    why = "a run is going (bot.yaml): stop it first"
    assert refused.status_code == 409
    assert refused.json()["detail"] == f"can't open another folder now: {why}"
    assert client.get("/api/folders").json()["busy"] == why
    client.delete(f"/api/sessions/{session}")
    job = server.jobs.submit("echo", {"sleep_s": 60}, title="Echo for a minute")
    refused = client.post("/api/folders/open", json=wanted)
    assert refused.status_code == 409
    assert "a job is going (Echo for a minute)" in refused.json()["detail"]
    server.jobs.cancel(job)
    assert server.jobs.wait(job, 20)
    assert client.post("/api/folders/open", json=wanted).status_code == 200
    # the runs and jobs of the folder left are forgotten: a page here finds none to show
    assert client.get("/api/sessions").json() == [] and client.get("/api/jobs").json() == []
    assert server.sessions == {}


def test_a_page_loaded_on_the_folder_left_does_nothing_to_this_one(client, team):
    team_page = {"x-vexsim-folder": quote(str(team.resolve()))}
    assert client.get("/api/workspace", headers=team_page).status_code == 200
    client.post("/api/folders/open", json={"path": str(team / "fblib")})
    fblib = (team / "fblib").resolve()
    launch = fblib / ".vexsim" / "launch.yaml"
    before = launch.read_text(encoding="utf-8")
    # the team's page saves its saved runs: refused, and fblib's are as they were
    stale = client.put("/api/configurations", headers=team_page, json={"configurations": []})
    assert stale.status_code == 409
    assert "vexsim has opened another folder since this page was loaded" in stale.json()["detail"]
    assert stale.headers["x-vexsim-folder"] == quote(str(fblib))
    assert launch.read_text(encoding="utf-8") == before
    assert client.get("/api/workspace", headers=team_page).status_code == 409
    # a page loaded on fblib, and a request that doesn't say, go on
    fblib_page = {"x-vexsim-folder": quote(str(fblib))}
    assert client.get("/api/workspace", headers=fblib_page).status_code == 200
    assert client.get("/api/workspace").status_code == 200
    # a folder's name in any script, %-encoded as a page sends it
    named = team / "équipe 1"
    named.mkdir()
    (named / ".vexsim").mkdir()
    client.post("/api/folders/open", json={"path": str(team)})
    client.post("/api/folders/open", json={"path": str(named)})
    page = {"x-vexsim-folder": quote(str(named.resolve()))}
    assert client.get("/api/workspace", headers=page).status_code == 200


# --- Stop vexsim, and where it keeps its files ------------------------------------------------


def test_the_page_stops_vexsim(client):
    server = client.app.state.server
    assert client.get("/api/info").json()["stops_when_closed"] is False
    refused = client.post("/api/quit")  # nothing serves it here: no way to stop it
    assert refused.status_code == 409
    asked = []
    server.quit = lambda: asked.append(True)
    assert client.post("/api/quit").status_code == 204 and asked == [True]


def test_a_server_for_a_window_or_vs_code_says_it_stops_when_closed(team):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        team, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"},
        stops_when_closed=True,
    )  # fmt: skip
    with TestClient(app) as client:
        info = client.get("/api/info", headers={"authorization": f"Bearer {TOKEN}"}).json()
        assert info["stops_when_closed"] is True


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def call(url: str, method: str = "GET") -> int:
    """A request to the server, straight to it (not through a proxy): its status."""
    request = urllib.request.Request(url, method=method)
    request.add_header("authorization", f"Bearer {TOKEN}")
    direct = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with direct.open(request, timeout=10) as response:
            return response.status
    except urllib.error.HTTPError as exc:
        return exc.code


def test_vexsim_ui_keeps_its_folder_and_stops_from_the_page(team, tmp_path):
    """`vexsim ui FOLDER` in a terminal: the folder goes in the list the page opens from, and
    the page's Stop vexsim stops it, as Ctrl+C does."""
    pytest.importorskip("uvicorn")
    port = free_port()
    command = [sys.executable, "-m", "vexsim", "ui", str(team), "--no-browser"]
    command += ["--port", str(port), "--token", TOKEN]
    env = {**os.environ, "VEXSIM_STEP": "python"}  # (no compiled step built for this)
    server = subprocess.Popen(
        command, env=env, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    base = f"http://127.0.0.1:{port}"
    try:
        deadline = time.monotonic() + 60
        while True:
            try:
                if call(f"{base}/api/info") == 200:
                    break
            except OSError:
                pass
            assert server.poll() is None and time.monotonic() < deadline, "it didn't start"
            time.sleep(0.2)
        assert folders.recent() == [team.resolve()]
        assert call(f"{base}/api/quit", "POST") == 204
        output, _ = server.communicate(timeout=30)
    finally:
        if server.poll() is None:
            server.kill()
            server.communicate()
    assert server.returncode == 0, output
    assert "(or Stop vexsim, in the app's menu)" in output and "Stopped from the app." in output


def test_the_page_says_where_vexsim_keeps_its_files(client, team, tmp_path, monkeypatch):
    from vexsim import __version__
    from vexsim.bridge.build import cache_root

    monkeypatch.delenv("VEXSIM_RESULTS_DIR", raising=False)
    monkeypatch.setenv("VEXSIM_CACHE_DIR", str(tmp_path / "builds"))
    about = client.get("/api/about").json()
    root = team.resolve()
    assert about["folder"] == str(root) and about["version"] == __version__
    assert about["executable"] == sys.executable and about["python"]
    kept = {k["what"]: k for k in about["kept"]}
    assert kept["runs"] == {
        "what": "runs",
        "path": str(tmp_path / "recorded-runs"),
        "variable": "VEXSIM_RUNS_DIR",
        "moved": True,
    }
    assert kept["results"]["path"] == str(root / ".vexsim") and not kept["results"]["moved"]
    assert kept["builds"]["path"] == str(cache_root()) == str(tmp_path / "builds")
    assert kept["builds"]["moved"] and kept["builds"]["variable"] == "VEXSIM_CACHE_DIR"
    assert kept["settings"]["path"] == str(tmp_path / "user")
    assert kept["settings"]["variable"] == "VEXSIM_USER_DIR"
    monkeypatch.delenv("VEXSIM_RUNS_DIR")
    runs = {k["what"]: k for k in client.get("/api/about").json()["kept"]}["runs"]
    assert runs["path"] == str(root / ".vexsim" / "runs") and not runs["moved"]
