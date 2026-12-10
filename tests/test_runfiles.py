"""Phase 27.2: a run's files in the app. What a run's code wrote to its SD card (its folder's
sd/, what it opened under /usd/) is listed, each file found as the workspace's list finds it,
and downloaded; a log of it plays on the field, is followed and fitted by the name the app
gives it (.vexsim/runs/<id>/...), wherever the runs are kept."""

import shutil
from contextlib import contextmanager
from pathlib import Path

import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from tests.test_ui import TOKEN, Messages, Recorder, authorized, doing, tour_workspace, wait_for
from vexsim.app import runs
from vexsim.app.runspec import Follow, RunSpec, check
from vexsim.app.session import Session
from vexsim.app.workspace import Workspace

MCL_LOG = ROOT / "examples" / "logs" / "left40_simulated.1239e"  # a simulated 1239E run's
ROBOT_LOG = ROOT / "examples" / "logs" / "full_omni_routine.csv"  # the quick fit's routine's
RUN = "20261207-101500-ab12"
POSED = """\
# vexsim-log: 2
# name: Left 40
time_ms,battery_mv,pose_odom_x_in,pose_odom_y_in,pose_odom_theta_deg
0,12800,-60,0,90
10,12800,-60,0.5,90
20,12800,-60,1,90
"""  # a routine's log with the pose its code logged (vexsim_log::pose)
SPOT = """\
# vexsim-log: 2
# program: vexsim calibration
# test: push
# spot: -60.00 0.00 90.0
time_ms,battery_mv,m1_deg
0,12800,0
10,12800,1
"""  # a calibration test's, from a spot of its plan's
STILL = """\
from vexsim.api import delay


def autonomous(bot):
    yield delay(300)
"""


@pytest.fixture(autouse=True)
def told_where(monkeypatch):
    """A worker or job process still going after 15 s prints where it is (test_ui.py's)."""
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


def recorded(root: Path, run_id: str = RUN, **spec) -> Path:
    """A recorded run's folder in ``root``, as the app leaves it: its record, and its card."""
    record = runs.RunRecord(
        id=run_id, name="Left 40", created=1000.0, spec=RunSpec(robot="robot.yaml", **spec),
        command="vexsim run robot.yaml", mode="autonomous", robot="r", field="f",
        duration=15.0, ended="finished", message=None, pose_error=None, samples=300,
    )  # fmt: skip
    folder = root / run_id
    (folder / runs.SD_DIR).mkdir(parents=True)
    runs._write_record(folder, record)
    return folder


@pytest.fixture(scope="module")
def logging_workspace(build, tmp_path_factory):
    """A workspace with a robot and a PROS project whose autonomous logs itself with vexsim's
    logger (test_logger.py's: to the card when there is one), built: the workspace, and the
    project's executable."""
    from tests.test_logger import MAIN_H, PROGRAM
    from vexsim.bridge.logger import add_logger

    workspace = tmp_path_factory.mktemp("logging")
    project = workspace / "project"
    (project / "include").mkdir(parents=True)
    (project / "src").mkdir()
    (project / "include" / "main.h").write_text(MAIN_H.read_text())
    (project / "src" / "main.cpp").write_text(PROGRAM)
    add_logger(project)
    shutil.copy(EXAMPLE_ROBOT, workspace / "robot.yaml")
    return workspace, build(project).executable


def run_in_the_app(
    workspace: Path, executable, spec: RunSpec, timeout: float = 60, robot_log: bool = False
) -> dict:
    """Run ``spec`` as the app does (a session's worker, recorded), as fast as it goes, to
    its end: its record. ``robot_log``: its robot's sensors logged."""
    heard = Recorder()
    session = Session("s-files", spec, base=workspace, listener=heard, robot_log=robot_log)
    session.start(str(executable))
    try:
        session.command({"cmd": "speed", "value": 0})
        wait_for(lambda: heard.of("recorded"), timeout=timeout, about=lambda: doing(session))
    finally:
        session.stop()
    return heard.of("recorded")[0]["run"]


@contextmanager
def serving(workspace: Path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        workspace, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        yield authorized(client)


def link(path: Path, to: Path) -> None:
    """A link at ``path`` to the folder ``to`` (the test is skipped where none can be made:
    on Windows, unless links are allowed)."""
    try:
        path.symlink_to(to, target_is_directory=True)
    except OSError as exc:
        pytest.skip(f"can't make a link here: {exc}")


def test_a_runs_files_are_named_in_the_workspace_wherever_the_runs_are(tmp_path, monkeypatch):
    """The app names a run's files as the workspace's .vexsim/runs/<id>/..., and a log to read
    (to play, follow or fit) is taken by that name: the folder's own file by default, or the
    one in the run's folder where VEXSIM_RUNS_DIR keeps the runs. Any other path, and every
    path to write, is the workspace's. Nothing outside the workspace or the run is reached."""
    (tmp_path / "ws").mkdir()
    workspace = Workspace(tmp_path / "ws")
    name = f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
    monkeypatch.delenv("VEXSIM_RUNS_DIR", raising=False)
    assert workspace.path(name) == workspace.path(name, run_file=True) == workspace.root / name
    elsewhere = (tmp_path / "kept").resolve()
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    assert workspace.path(name, run_file=True) == elsewhere / RUN / "sd" / "mcl_log1.1239e"
    assert workspace.path(name) == workspace.root / name  # (to write in: the workspace's)
    for other in (".vexsim/runs", ".vexsim/runs/x.yaml", ".vexsim/runs/not-a-run/x.csv"):
        assert workspace.path(other, run_file=True) == workspace.root / other  # (not a run's)
    assert workspace.path(".vexsim/runs/../launch.yaml") == workspace.root / ".vexsim/launch.yaml"
    (elsewhere / RUN / "sd").mkdir(parents=True)
    (tmp_path / "secrets").mkdir()
    link(elsewhere / RUN / "sd" / "out", tmp_path / "secrets")
    for path in (".vexsim/runs/../../../x", f".vexsim/runs/{RUN}/../../../../x", "../x"):
        for read in (False, True):
            with pytest.raises(ValueError, match="outside the workspace"):
                workspace.path(path, run_file=read)
    with pytest.raises(ValueError, match="outside the workspace"):  # (out of its run's folder)
        workspace.path(f".vexsim/runs/{RUN}/sd/out/x.yaml", run_file=True)
    # a run takes it as its log to follow: its path, made absolute where the runs are; the
    # run's other files are the workspace's
    spec = RunSpec(robot="robot.yaml", follow={"log": name}, sd=f".vexsim/runs/{RUN}/sd")
    resolved = spec.resolved(workspace.root)
    assert resolved.follow.log == str(elsewhere / RUN / "sd/mcl_log1.1239e")
    assert resolved.sd == str(workspace.root / ".vexsim/runs" / RUN / "sd")
    assert spec.resolved(None).follow.log == resolved.follow.log  # (in a terminal too)


def test_a_link_in_the_workspaces_runs_folder_leads_nowhere_outside_it(tmp_path, monkeypatch):
    """With the runs in the workspace (no VEXSIM_RUNS_DIR), its .vexsim/runs is a folder of the
    workspace like any other: a link there to a folder outside the workspace takes no path
    the page sends out of it, to read or to write."""
    monkeypatch.delenv("VEXSIM_RUNS_DIR", raising=False)
    (tmp_path / "ws" / ".vexsim").mkdir(parents=True)
    workspace = tour_workspace(tmp_path / "ws")
    (tmp_path / "outside").mkdir()
    shutil.copy(EXAMPLE_ROBOT, tmp_path / "outside" / "theirs.yaml")
    shutil.copy(MCL_LOG, tmp_path / "outside" / "mcl_log1.1239e")
    link(workspace / ".vexsim" / "runs", tmp_path)  # the folder the workspace is in
    theirs = ".vexsim/runs/outside/theirs.yaml"
    with serving(workspace) as client:
        got = client.get("/api/config", params={"path": theirs})
        assert got.status_code == 400 and "outside the workspace" in got.json()["detail"]
        made = {"path": ".vexsim/runs/outside/made.yaml", "name": "Made"}
        assert client.post("/api/config/new", json=made).status_code == 422
        assert not (tmp_path / "outside" / "made.yaml").exists()
        played = client.get("/api/mcllog", params={"path": ".vexsim/runs/outside/mcl_log1.1239e"})
        assert played.status_code == 422 and "outside the workspace" in played.json()["error"]
        assert client.get("/api/config", params={"path": "robot.yaml"}).status_code == 200
    for read in (False, True):
        with pytest.raises(ValueError, match="outside the workspace"):
            Workspace(workspace).path(theirs, run_file=read)


def test_with_the_runs_elsewhere_nothing_is_written_where_they_are(tmp_path, monkeypatch):
    """Where VEXSIM_RUNS_DIR keeps the runs, a run's files are only read by their names: a
    config saved by such a name is the workspace's own file, not one in the run's folder."""
    (tmp_path / "ws").mkdir()
    workspace = tour_workspace(tmp_path / "ws")
    elsewhere = tmp_path / "recorded-runs"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    recorded(elsewhere)
    made = {"path": f".vexsim/runs/{RUN}/sd/made.yaml", "name": "Made"}
    with serving(workspace) as client:
        assert client.post("/api/config/new", json=made).json()["path"] == made["path"]
    assert (workspace / made["path"]).is_file()
    assert not (elsewhere / RUN / "sd" / "made.yaml").exists()


def test_a_runs_command_follows_a_runs_file_in_a_terminal_too(tmp_path, monkeypatch, capsys):
    """The command a run shows, typed in the workspace, follows a run's file where the app did
    (where VEXSIM_RUNS_DIR keeps the runs), from where it starts unless it says otherwise."""
    from vexsim.cli import main

    workspace = tmp_path / "ws"
    workspace.mkdir()
    for path in ("examples/robots/traction_6m.yaml", "examples/programs/tank_drive.py"):
        shutil.copy(ROOT / path, workspace / Path(path).name)
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    shutil.copy(MCL_LOG, recorded(tmp_path / "recorded-runs") / runs.SD_DIR / "mcl_log1.1239e")
    log = f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
    spec = RunSpec(
        robot="traction_6m.yaml", program="tank_drive.py", start=(59.87, 0.0, 0.0),
        follow={"log": log},
    )  # fmt: skip
    assert check(spec, workspace).follow is not None  # (the app's run)
    monkeypatch.chdir(workspace)
    assert spec.command_line().endswith(f"--follow {log}")
    for start in ((59.87, 0.0, 0.0), (0.0, 0.0, 0.0)):  # (none: where the log starts)
        args = spec.model_copy(update={"start": start}).to_args()
        assert main([*args, "--headless", "--seconds", "0.5"]) == 0, capsys.readouterr().out
    gone = f".vexsim/runs/{RUN}/sd/gone.1239e"
    assert main(["run", "traction_6m.yaml", "--follow", gone, "--headless"]) != 0
    assert gone in capsys.readouterr().out


def test_a_runs_card_is_listed_with_what_each_file_is_and_downloads(tmp_path, monkeypatch):
    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    elsewhere = tmp_path / "recorded-runs"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    card = recorded(elsewhere) / runs.SD_DIR
    shutil.copy(MCL_LOG, card / "mcl_log1.1239e")
    (card / "logs").mkdir()
    shutil.copy(ROBOT_LOG, card / "logs" / "vexsim_0001_routine.csv")
    (card / "PIDValues.1239e").write_text("1.5 0 3\n", encoding="utf-8")
    (elsewhere / "secret.txt").write_text("not the run's", encoding="utf-8")
    (tmp_path / "secret.txt").write_text("neither the runs' nor the workspace's", encoding="utf-8")
    with serving(workspace) as client:
        listed = client.get(f"/api/runs/{RUN}/files").json()
        assert [(f["name"], f["kind"], f["detail"]) for f in listed] == [
            ("sd/PIDValues.1239e", "other", ""),
            ("sd/mcl_log1.1239e", "mcllog", "MCL log: 5 sensors, starts at (59.9, 0.0)"),
            ("sd/logs/vexsim_0001_routine.csv", "robotlog", "robot log"),
        ]
        assert listed[1]["path"] == f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
        assert listed[1]["size"] == MCL_LOG.stat().st_size
        # each downloads, as itself
        got = client.get(f"/api/runs/{RUN}/files/sd/mcl_log1.1239e")
        assert got.status_code == 200 and got.content == MCL_LOG.read_bytes()
        assert got.headers["content-disposition"] == 'attachment; filename="mcl_log1.1239e"'
        assert got.headers["content-type"] == "application/octet-stream"
        robot_log = client.get(f"/api/runs/{RUN}/files/sd/logs/vexsim_0001_routine.csv")
        assert robot_log.headers["content-type"].startswith("text/csv")
        # nothing outside the run's folder, and no folder
        for name in ("sd/..%2F..%2Fsecret.txt", "..%2Fsecret.txt", "sd", "sd/missing.txt"):
            response = client.get(f"/api/runs/{RUN}/files/{name}")
            assert response.status_code == 404, name
        assert client.get("/api/runs/..%2Fescape/files").status_code == 404
        assert client.get("/api/runs/20200101-000000-0000/files").status_code == 404
        # a log of it plays on the field by the name the list gives it
        tape = client.get("/api/mcllog", params={"path": listed[1]["path"]}).json()
        assert tape["path"] == listed[1]["path"] and tape["summary"]["updates"] == 502
        fit = client.get("/api/robotlog", params={"path": listed[2]["path"], "robot": "robot.yaml"})
        assert fit.json()["kind"] == "none"  # the routine's log is for a fit: nothing to play
        for path in ("../secret.txt", ".vexsim/runs/../../../secret.txt"):
            outside = client.get("/api/mcllog", params={"path": path})
            assert outside.status_code == 422 and "outside the workspace" in outside.json()["error"]


def test_a_runs_logs_say_whether_they_play_and_a_run_can_follow_them(tmp_path, monkeypatch):
    """A run's Files offer to play a log only if it has a path on the field, and to follow it
    only if that's a pose (an MCL log's, or one its code logged), told by its opening lines:
    the robot's own sensors' log (robot_log.csv) has no pose of its code's, so it's for a fit."""
    from vexsim.calibration.log import BEGIN, END

    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    elsewhere = tmp_path / "recorded-runs"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    folder = recorded(elsewhere)
    card = folder / runs.SD_DIR
    shutil.copy(ROBOT_LOG, folder / runs.ROBOT_LOG_FILE)  # (as the app's: no pose)
    shutil.copy(MCL_LOG, card / "mcl_log1.1239e")
    (card / "vexsim_0001_left_40.csv").write_text(POSED, encoding="utf-8")
    (card / "vexsim_0002_push.csv").write_text(SPOT, encoding="utf-8")
    captured = f"hello\n{BEGIN}\n{POSED}{END}\n{BEGIN}\n{SPOT}{END}\n"  # (its last log is read)
    (card / "terminal.txt").write_text(captured, encoding="utf-8")
    (card / "notes.txt").write_text("not a log\n", encoding="utf-8")
    with serving(workspace) as client:
        listed = client.get(f"/api/runs/{RUN}/files").json()
        assert {f["name"]: (f["kind"], f["plays"], f["followable"]) for f in listed} == {
            "robot_log.csv": ("robotlog", False, False),
            "sd/mcl_log1.1239e": ("mcllog", True, True),
            "sd/notes.txt": ("other", False, False),
            "sd/terminal.txt": ("robotlog", True, False),
            "sd/vexsim_0001_left_40.csv": ("robotlog", True, True),
            "sd/vexsim_0002_push.csv": ("robotlog", True, False),
        }
        # as the field plays them
        log = {f["name"]: f["path"] for f in listed}
        played = client.get("/api/robotlog", params={"path": log["robot_log.csv"]}).json()
        assert played["kind"] == "none"
        played = client.get("/api/robotlog", params={"path": log["sd/vexsim_0001_left_40.csv"]})
        assert played.json()["kind"] == "robot" and played.json()["summary"]["pose"] == "odom"


def test_a_card_that_is_a_link_lists_nothing_of_where_it_leads(tmp_path, monkeypatch):
    """A run's files are the ones in its folder: a card that is a link to a folder outside
    the run, or a folder on it that is one, lists (and reads) nothing of that folder."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    elsewhere = tmp_path / "recorded-runs"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    outside = tmp_path / "outside"
    outside.mkdir()
    shutil.copy(EXAMPLE_ROBOT, outside / "secret.yaml")
    shutil.copy(MCL_LOG, outside / "mcl_log1.1239e")
    card = recorded(elsewhere) / runs.SD_DIR
    card.rmdir()
    link(card, outside)
    other = "20261207-101501-cd34"
    card = recorded(elsewhere, other) / runs.SD_DIR
    shutil.copy(MCL_LOG, card / "mcl_log1.1239e")
    link(card / "theirs", outside)
    with serving(workspace) as client:
        assert client.get(f"/api/runs/{RUN}/files").json() == []
        listed = client.get(f"/api/runs/{other}/files").json()
        assert [f["name"] for f in listed] == ["sd/mcl_log1.1239e"]


def test_a_run_follows_a_log_from_another_runs_card(tmp_path, monkeypatch):
    """A log on a run's card replays as any log does: a virtual driver follows its path, from
    where it starts. The server checks it, and the run's worker finds it, where the runs are."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    for path in ("examples/robots/traction_6m.yaml", "examples/programs/tank_drive.py"):
        shutil.copy(ROOT / path, workspace / Path(path).name)
    elsewhere = tmp_path / "recorded-runs"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    shutil.copy(MCL_LOG, recorded(elsewhere) / runs.SD_DIR / "mcl_log1.1239e")
    log = f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
    spec = RunSpec(
        robot="traction_6m.yaml", program="tank_drive.py", start=(59.87, 0.0, 0.0),
        follow={"log": log},
    )  # fmt: skip
    assert check(spec, workspace).follow is not None
    with serving(workspace) as client:
        started = client.post("/api/sessions", json={"spec": spec.model_dump(mode="json")})
        assert started.status_code == 200, started.json()
        with client.websocket_connect(f"/api/sessions/{started.json()['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            assert messages.until(lambda m: m["type"] == "following")["start"] >= 0
        client.delete(f"/api/sessions/{started.json()['id']}")
        gone = spec.model_copy(update={"follow": Follow(log=f".vexsim/runs/{RUN}/sd/gone.1239e")})
        refused = client.post("/api/sessions", json={"spec": gone.model_dump(mode="json")})
        assert refused.status_code == 422
        assert refused.json()["error"] == f"log not found: .vexsim/runs/{RUN}/sd/gone.1239e"


def test_what_a_runs_code_writes_to_its_card_is_listed_and_plays(logging_workspace, monkeypatch):
    """Each run in the app has a card of its own, in its folder: what its code writes under
    /usd/ (here vexsim's logger's log of its routine, and files of its own) is listed with
    what each is, and its routine's log plays on the field."""
    workspace, executable = logging_workspace
    monkeypatch.delenv("VEXSIM_RUNS_DIR", raising=False)  # the workspace's own .vexsim/runs
    run = run_in_the_app(workspace, executable, RunSpec(robot="robot.yaml", program="project"))
    listed = runs.list_files(runs.runs_root(workspace), run["id"])
    assert [(f["name"], f["kind"], f["detail"]) for f in listed] == [
        ("sd/c.txt", "other", ""),
        ("sd/stream.txt", "other", ""),
        ("sd/vexsim_0001_left_40.csv", "robotlog", "robot log: Left 40"),
        ("sd/vexsim_count.txt", "other", ""),
    ]
    assert listed[2]["plays"] and listed[2]["followable"]  # (its code's pose)
    with serving(workspace) as client:
        assert client.get(f"/api/runs/{run['id']}/files").json() == listed
        got = client.get(f"/api/runs/{run['id']}/files/sd/c.txt")
        assert got.text == "from fopen\n"
        log = listed[2]["path"]
        assert log == f".vexsim/runs/{run['id']}/sd/vexsim_0001_left_40.csv"
        assert (workspace / log).is_file()  # (the folder's own runs: the name is the file)
        tape = client.get("/api/robotlog", params={"path": log, "robot": "robot.yaml"}).json()
        assert tape["kind"] == "robot" and tape["path"] == log
        assert tape["summary"]["pose"] == "odom" and tape["summary"]["routine"] == "Left 40"


def test_a_log_the_code_leaves_running_is_with_the_runs_files_as_it_ends(
    logging_workspace, monkeypatch, tmp_path
):
    """A run in the app keeps its simulation after it ends, for the viewers to look at, but its
    program stops as the run is recorded: a log its code left running is saved then (vexsim's
    logger saves it as vexsim stops the program), with the run's files and in its console."""
    workspace, executable = logging_workspace
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    spec = RunSpec(robot="robot.yaml", program="project", env={"NO_STOP": "1"})
    heard = Recorder()
    session = Session("s-running", spec, base=workspace, listener=heard)
    session.start(str(executable))
    try:
        session.command({"cmd": "speed", "value": 0})
        wait_for(lambda: heard.of("recorded"), timeout=60, about=lambda: doing(session))
        run = heard.of("recorded")[0]["run"]
        root = runs.runs_root(workspace)
        listed = runs.list_files(root, run["id"])  # (its session still open)
        console = runs.read_console(root, run["id"])
    finally:
        session.stop()
    assert [(f["name"], f["detail"]) for f in listed] == [
        ("sd/vexsim_0001_left_40.csv", "robot log: Left 40"),
        ("sd/vexsim_count.txt", ""),
    ]
    assert console[-1].endswith("] vexsim_log: saved 101 rows to /usd/vexsim_0001_left_40.csv")


def test_a_simulated_1239e_runs_mcl_log_plays_on_the_field_and_replays_from_its_run(
    build, monkeypatch, tmp_path
):
    """Phase 27.2's mark: the six-bar program, run in the app, writes the team's MCL log to its
    run's card (initLog(), as on the robot); the log is listed as one, plays on the field, and a
    run follows its path."""
    project = "examples/pros_projects/1239e_six_bar_fblib"
    executable = build(ROOT / project).executable
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    spec = RunSpec(  # the saved run "1239E six-bar on FBLib: L_5P"
        robot="examples/robots/1239e_six_bar_cad.yaml", program=project,
        field="examples/fields/v5rc_override.yaml", start=(62, 6.5, 0),
        env={"FBLIB_AUTON": "L_5P"},
    )  # fmt: skip
    run = run_in_the_app(ROOT, executable, spec, timeout=180)
    listed = runs.list_files(runs.runs_root(ROOT), run["id"])
    mcl = next(f for f in listed if f["name"] == "sd/mcl_log1.1239e")
    assert mcl["kind"] == "mcllog" and mcl["detail"].startswith("MCL log: 6 sensors")
    with serving(ROOT) as client:
        tape = client.get("/api/mcllog", params={"path": mcl["path"]}).json()
        assert tape["path"] == mcl["path"] and tape["summary"]["updates"] > 300
        # replayed: the Python tank drive's run follows its path, from where it starts
        replay = RunSpec(
            robot="examples/robots/traction_6m.yaml", program="examples/programs/tank_drive.py",
            start=tape["summary"]["start"], follow={"log": mcl["path"]},
        )  # fmt: skip
        started = client.post("/api/sessions", json={"spec": replay.model_dump(mode="json")})
        assert started.status_code == 200, started.json()
        with client.websocket_connect(f"/api/sessions/{started.json()['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            assert messages.until(lambda m: m["type"] == "following")["start"] >= 0


# --- a folder of the workspace's for the card, kept from run to run -------------------------------


def test_a_card_of_the_workspaces_is_kept_from_run_to_run(logging_workspace, monkeypatch, tmp_path):
    """A run can take a folder of the workspace's for its SD card (``RunSpec.sd``, as ``vexsim
    run --sd`` does): what its code wrote there is there for the next run (the logger numbers
    its logs on, as on a robot), and the run's own folder has no card."""
    workspace, executable = logging_workspace
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    spec = RunSpec(robot="robot.yaml", program="project", sd="cards/left")
    first = run_in_the_app(workspace, executable, spec)
    second = run_in_the_app(workspace, executable, spec)
    card = workspace / "cards" / "left"
    assert sorted(p.name for p in card.iterdir()) == [
        "c.txt", "stream.txt", "vexsim_0001_left_40.csv", "vexsim_0002_left_40.csv",
        "vexsim_count.txt",
    ]  # fmt: skip
    assert (card / "vexsim_count.txt").read_text().strip() == "2"
    root = runs.runs_root(workspace)
    assert not (root / first["id"] / runs.SD_DIR).exists()
    assert runs.list_files(root, second["id"]) == []  # (its card's files are the workspace's)
    assert second["command"] == "vexsim run robot.yaml --program project --sd cards/left"


def test_the_card_is_a_folder_of_the_workspaces_and_a_saved_run_keeps_it(tmp_path):
    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    run = {"robot": "robot.yaml", "program": "tour.py"}
    with serving(workspace) as client:
        for sd, error in (
            ("../card", "../card is outside the workspace"),
            (".", "the SD card needs a folder of its own, not the workspace itself"),
            ("tour.py", "the SD card is a folder, and tour.py is a file"),
        ):
            response = client.post("/api/sessions", json={"spec": {**run, "sd": sd}})
            assert response.status_code == 422 and response.json()["error"] == error, sd
        saved = [{"name": "Tour, its card kept", **run, "sd": "cards/tour"}]
        answer = client.put("/api/configurations", json={"configurations": saved}).json()
        assert answer["configurations"][0]["sd"] == "cards/tour"
        assert "    sd: cards/tour\n" in (workspace / ".vexsim" / "launch.yaml").read_text()
        assert client.get("/api/configurations").json()["configurations"][0]["sd"] == "cards/tour"


# --- the robot's sensors, logged as vexsim's logger does ---------------------------------------


def test_a_run_logs_its_robots_sensors_when_asked_and_the_log_fits(tmp_path, monkeypatch):
    """A run asked to (``StartSession.robot_log``: the run bar's *Log the robot's sensors*)
    logs what its robot's sensors read as ``vexsim run --robot-log`` does: robot_log.csv, first
    among its files, a robot log the quick fit fits to as it does a real robot's."""
    import numpy as np

    from tests.test_pages import finished
    from vexsim.calibration.log import RobotLog
    from vexsim.cli import main

    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    spec = {"robot": "robot.yaml", "program": "tour.py"}
    with serving(workspace) as client:
        started = client.post("/api/sessions", json={"spec": spec, "robot_log": True}).json()
        with client.websocket_connect(f"/api/sessions/{started['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            run = messages.until(lambda m: m["type"] == "recorded")["run"]
        listed = client.get(f"/api/runs/{run['id']}/files").json()
        assert [(f["name"], f["kind"], f["detail"]) for f in listed] == [
            ("robot_log.csv", "robotlog", "robot log: tour in vexsim")
        ]
        assert not listed[0]["plays"] and not listed[0]["followable"]  # (no pose: for a fit)
        # what `vexsim run --robot-log` writes of the same run
        ours = RobotLog.read(runs.runs_root(workspace) / run["id"] / runs.ROBOT_LOG_FILE)
        cli = tmp_path / "cli.csv"
        argv = ["run", str(workspace / "robot.yaml"), "--program", str(workspace / "tour.py")]
        assert main([*argv, "--headless", "--robot-log", str(cli)]) == 0
        theirs = RobotLog.read(cli)
        assert ours.info == theirs.info and list(ours.columns) == list(theirs.columns)
        assert abs(len(ours) - len(theirs)) < 10 and len(ours) > 1000
        rows = slice(0, 1000)
        for column in ours.columns:
            np.testing.assert_array_equal(ours[column][rows], theirs[column][rows], err_msg=column)

        # the quick fit takes it by its name, as any robot log of the workspace's
        request = {"kind": "calibrate", "robot": "robot.yaml", "log": listed[0]["path"]}
        request |= {"fit": ["wheel.omni.lateral_mu"], "max_iterations": 2}
        fitted = finished(client, request)["result"]["id"]
        result = client.get(f"/api/results/calibrations/{fitted}").json()
        assert result["log"] == listed[0]["path"] and result["log_facts"]["rows"] == len(ours)
        assert [p["name"] for p in result["parameters"]] == ["wheel.omni.lateral_mu"]

        def recorded(session: dict) -> list[str]:  # its run, to its end: the files it left
            with client.websocket_connect(f"/api/sessions/{session['id']}/ws") as socket:
                messages = Messages(socket)
                socket.send_json({"cmd": "speed", "value": 0})
                run = messages.until(lambda m: m["type"] == "recorded")["run"]
            return [f["name"] for f in client.get(f"/api/runs/{run['id']}/files").json()]

        # run again with its code changed (a new session, checked afresh), it still logs them
        (workspace / "tour.py").write_text((workspace / "tour.py").read_text() + "\n")
        again = client.post(f"/api/sessions/{started['id']}/restart").json()
        assert again["id"] != started["id"] and recorded(again) == ["robot_log.csv"]
        # a run not asked to logs nothing
        assert recorded(client.post("/api/sessions", json={"spec": spec}).json()) == []


def test_restart_logs_the_robots_sensors_as_the_switch_is_now(tmp_path, monkeypatch):
    """Restart (its button, R, Run on save) runs with the page's switch as it is now: turned on
    or off since the run started, the run starts afresh, as a new session, logging or not; as
    it was (or not said), the session runs again in place."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    with serving(workspace) as client:

        def files(run: str) -> list[str]:
            return [f["name"] for f in client.get(f"/api/runs/{run}/files").json()]

        def ran(session: dict) -> str:
            """The session's run, as fast as it goes, to its end: its id."""
            with client.websocket_connect(f"/api/sessions/{session['id']}/ws") as socket:
                messages = Messages(socket)
                socket.send_json({"cmd": "speed", "value": 0})
                return messages.until(lambda m: m["type"] == "recorded")["run"]["id"]

        def restart(session: dict, **said) -> dict:
            again = client.post(f"/api/sessions/{session['id']}/restart", json=said or None)
            assert again.status_code == 200, again.json()
            return again.json()

        def in_place(session: dict, **said) -> str:
            """The session's run again in its own worker (as fast as it went), to its end."""
            with client.websocket_connect(f"/api/sessions/{session['id']}/ws") as socket:
                messages = Messages(socket)
                assert restart(session, **said)["id"] == session["id"]
                return messages.until(lambda m: m["type"] == "recorded")["run"]["id"]

        spec = {"robot": "robot.yaml", "program": "tour.py"}
        first = client.post("/api/sessions", json={"spec": spec}).json()
        assert files(ran(first)) == []
        on = restart(first, robot_log=True)  # ticked since it ran: afresh, logging
        assert on["id"] != first["id"] and files(ran(on)) == ["robot_log.csv"]
        assert files(in_place(on, robot_log=True)) == ["robot_log.csv"]  # as it was
        off = restart(on, robot_log=False)  # unticked: afresh, not logging
        assert off["id"] != on["id"] and files(ran(off)) == []
        assert files(in_place(off)) == []  # not said: as it was


def test_a_runs_robot_log_keeps_its_first_minutes(tmp_path, monkeypatch):
    """A run's robot log stops at ``ROBOT_LOG_LIMIT_S`` (a long session's would fill the
    worker's memory), as vexsim's logger on a robot stops at its limit; the console says so."""
    import math

    from vexsim.app import worker
    from vexsim.calibration.log import RobotLog

    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_SD_DIR", "")  # (the worker sets it, here in this process)
    monkeypatch.setattr(runs, "ROBOT_LOG_LIMIT_S", 0.5)

    class Heard:
        def __init__(self):
            self.messages = []

        def send(self, message):
            self.messages.append(message)

    heard = Heard()
    spec = RunSpec(robot="robot.yaml", program="tour.py").model_dump(mode="json")
    run = worker.Worker(heard, spec, str(workspace), None, robot_log=True)
    assert run.prepare() and run.create()
    run.speed, run.state = math.inf, "running"
    for _ in range(200):  # 2 s
        run.step(10)
    run.finish_run("stopped")
    run.close_sim()
    record = next(m for m in heard.messages if m["type"] == "recorded")["run"]
    folder = runs.runs_root(workspace) / record["id"]
    log = RobotLog.read(folder / runs.ROBOT_LOG_FILE)
    assert len(log) == 50 and log.time_ms[-1] == 490
    said = "robot_log.csv has the run's first 0.00833333 min, the most a run's log keeps"
    assert said in runs.read_console(runs.runs_root(workspace), record["id"])


def test_a_project_opened_as_the_workspace_names_its_robot_log(logging_workspace, tmp_path):
    """A PROS project opened as the workspace is the run's program "." : its robot log is
    named for the project's folder, as ``vexsim run --robot-log`` names it there."""
    workspace, executable = logging_workspace
    project = tmp_path / "left_side"
    shutil.copytree(workspace / "project", project)
    shutil.copy(workspace / "robot.yaml", project / "robot.yaml")
    spec = RunSpec(robot="robot.yaml", program=".")
    run = run_in_the_app(project, executable, spec, robot_log=True)
    listed = runs.list_files(runs.runs_root(project), run["id"])
    assert listed[0]["name"] == "robot_log.csv"
    assert listed[0]["detail"] == "robot log: left_side in vexsim"
    from vexsim.calibration.record import program_name  # (what names it)

    assert program_name(project / "project.pros") == "left_side"
    assert program_name(workspace / "tour.py") == "tour" and program_name(None) == "no program"


# --- the console and the motions as files ---------------------------------------------------------


def test_a_runs_console_and_motions_download_as_the_command_writes_them(tmp_path, monkeypatch):
    """A recorded run's console downloads as a text file (as ``vexsim run --headless > FILE``
    saves it), and its motions as ``vexsim run --motions`` writes them: every run keeps them,
    a run with no motions its periods; a run recorded before has them from its motions.json."""
    import json

    from vexsim.cli import main

    workspace = tmp_path / "ws"
    workspace.mkdir()
    tour_workspace(workspace)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    with serving(workspace) as client:

        def recorded(program: str) -> str:  # a run of it, to its end: its id
            spec = {"robot": "robot.yaml", "program": program}
            started = client.post("/api/sessions", json={"spec": spec}).json()
            with client.websocket_connect(f"/api/sessions/{started['id']}/ws") as socket:
                messages = Messages(socket)
                socket.send_json({"cmd": "speed", "value": 0})
                return messages.until(lambda m: m["type"] == "recorded")["run"]["id"]

        run = recorded("tour.py")
        console = client.get(f"/api/runs/{run}/console.txt")
        assert console.headers["content-disposition"] == f'attachment; filename="{run}-console.txt"'
        assert console.headers["content-type"] == "text/plain; charset=utf-8"
        lines = client.get(f"/api/runs/{run}").json()["console"]
        assert "autonomous start" in console.text
        # (the file has the computer's own line ends, as the command's output saved to a file has)
        assert console.text.replace("\r\n", "\n") == "".join(f"{line}\n" for line in lines)

        got = client.get(f"/api/runs/{run}/motions.json")
        assert got.headers["content-disposition"] == f'attachment; filename="{run}-motions.json"'
        report = got.json()
        assert got.text == json.dumps(report, indent=1) + "\n"  # (laid out as the command does)
        written = tmp_path / "motions.json"
        argv = ["run", str(workspace / "robot.yaml"), "--program", str(workspace / "tour.py")]
        assert main([*argv, "--headless", "--motions", str(written)]) == 0
        theirs = json.loads(written.read_text(encoding="utf-8"))
        assert len(report["motions"]) == 8 and report["motions"] == theirs["motions"]
        assert [p["name"] for p in report["periods"]] == [p["name"] for p in theirs["periods"]]

        # recorded before runs kept them: from its motions.json, whose steps were the code's
        folder = runs.runs_root(workspace) / run
        (folder / runs.REPORTED_FILE).unlink()
        assert client.get(f"/api/runs/{run}/motions.json").json() == report
        (folder / runs.MOTIONS_FILE).unlink()  # (nor that: nothing to tell)
        assert client.get(f"/api/runs/{run}/motions.json").status_code == 404
        # code that reports no motions: how its periods went, all the same
        still = client.get(f"/api/runs/{recorded('still.py')}/motions.json").json()
        assert still["motions"] == [] and [p["name"] for p in still["periods"]] == [
            "initialize", "autonomous",
        ]  # fmt: skip
        for missing in ("console.txt", "motions.json"):
            assert client.get(f"/api/runs/20200101-000000-0000/{missing}").status_code == 404
            assert client.get(f"/api/runs/..%2Fescape/{missing}").status_code == 404
