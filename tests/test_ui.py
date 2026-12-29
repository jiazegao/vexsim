"""The UI's services and server (vexsim/app, vexsim/ui): run specs, the workspace, jobs,
live sessions in worker processes, the HTTP/WebSocket API and the generated protocol."""

import json
import queue
import shutil
import sys
import threading
import time
from pathlib import Path

import pytest
from pydantic import TypeAdapter

from tests.conftest import ROOT, practice_field
from vexsim.app import runs
from vexsim.app.jobs import JobManager
from vexsim.app.launch import (
    LaunchFileError,
    RunConfiguration,
    change_configurations,
    read_configurations,
    write_configurations,
)
from vexsim.app.runspec import RunError, RunSpec, check, log_start, quote_arg
from vexsim.app.session import Session
from vexsim.app.workspace import Workspace
from vexsim.cli import build_parser, main
from vexsim.ui.protocol import MclLogTape, ServerMessage, Tape, Telemetry, typescript

ROBOT = "examples/robots/full_omni_6m.yaml"
TOUR = "examples/programs/tour.py"
MESSAGES = TypeAdapter(ServerMessage)


@pytest.fixture(autouse=True)
def runs_elsewhere(tmp_path, monkeypatch):
    """Runs these tests start are recorded in a temporary folder, not the repository's
    .vexsim/runs (worker processes inherit the variable). A worker or job process that's
    still going after 15 s prints where it is, which a failed test's message shows."""
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


def wait_for(predicate, timeout=20.0, interval=0.05, about=None):
    """Wait until predicate() is true; fail after ``timeout`` seconds, saying ``about()``."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(interval)
    raise AssertionError(f"timed out after {timeout} s" + (f"; {about()}" if about else ""))


def doing(session) -> str:
    """What a session was doing, for a failed test's message."""
    console = "\n".join(list(session.console)[-80:])
    return f"state {session.state!r} ({session.message}); its console:\n{console}"


# --- run specs ----------------------------------------------------------------------------


def test_run_spec_round_trips_vexsim_run():
    argv = ["run", ROBOT, "--program", TOUR, "--field", "f.yaml", "--start=-12,3.5,90"]
    argv += ["--seed", "4", "--noise", "ideal", "--mode", "driver"]
    argv += ["--env", "VEXSIM_AUTON=Left 40", "--env", "X=1"]
    spec = RunSpec.from_args(build_parser().parse_args(argv))
    assert spec.start == (-12, 3.5, 90) and spec.env == {"VEXSIM_AUTON": "Left 40", "X": "1"}
    again = RunSpec.from_args(build_parser().parse_args(spec.to_args()))
    assert again == spec
    assert spec.command_line() == (
        "vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py "
        "--field f.yaml --mode driver --start=-12,3.5,90 --seed 4 --noise ideal "
        '--env "VEXSIM_AUTON=Left 40" --env X=1'
    )
    assert RunSpec(robot="r.yaml").to_args() == ["run", "r.yaml"]  # defaults left out
    assert quote_arg('say "hi" now') == '"say \\"hi\\" now"'


def test_check_names_files_as_the_spec_does(tmp_path):
    with pytest.raises(RunError) as error:
        check(RunSpec(robot="nope.yaml"), tmp_path)
    assert error.value.message == "nope.yaml: invalid robot config"
    assert error.value.issues[0].message == "file not found"
    with pytest.raises(RunError, match="program not found: missing.py"):
        check(RunSpec(robot=ROBOT, program="missing.py"), ROOT)
    (tmp_path / "field.yaml").write_text("version: 1\nsize_in: [144, -3]\n")
    with pytest.raises(RunError) as error:
        check(RunSpec(robot=str(ROOT / ROBOT), field="field.yaml"), tmp_path)
    assert error.value.message == "field.yaml: invalid field config" and error.value.issues

    prepared = check(RunSpec(robot=ROBOT, program="examples/pros_projects/minimal_pros4"), ROOT)
    assert prepared.project == ROOT / "examples" / "pros_projects" / "minimal_pros4"
    pros = "examples/pros_projects/minimal_pros4/project.pros"
    assert check(RunSpec(robot=ROBOT, program=pros), ROOT).project == prepared.project
    assert check(RunSpec(robot=ROBOT, program=TOUR), ROOT).program_file == ROOT / TOUR


def test_check_warns_when_the_robot_starts_on_an_obstacle(practice, capsys):
    def start_warnings(start):
        prepared = check(RunSpec(robot=ROBOT, field=str(practice), start=start), ROOT)
        return [w.message for w in prepared.warnings if w.location == "start"]

    assert start_warnings((0, 0, 0)) == ["the robot starts on top of barrier; move its start"]
    assert start_warnings((-48, 48, 45)) == ["the robot starts on top of red goal; move its start"]
    outside = "the robot starts partly outside the walls; move its start in"
    assert start_warnings((70, 0, 0)) == [outside]
    assert start_warnings((-48, -24, 0)) == []
    assert start_warnings((0, 9, 0)) == []  # half its 15 in width + the barrier's 1.5: touching
    robot, field = str(ROOT / ROBOT), str(practice)
    assert main(["run", robot, "--field", field, "--headless", "--seconds", "0.05"]) == 0
    said = capsys.readouterr().out
    assert "warning: the robot starts on top of barrier" in said
    assert "The robot was on top of barrier: it's been moved" in said


# --- saved runs ---------------------------------------------------------------------------


LAUNCH = """\
# ours: ask before you change it
version: 1
configurations:
  - name: Drive  # the driver's
    robot: r.yaml

  - name: Right, in a match
    robot: r.yaml
    program: bot
    env: {FBLIB_AUTON: Right side, KP: "8"}  # as the selector lists it
  - {name: By its function, robot: r.yaml, program: bot, routine: 'robot::rightSide'}
  # and one more
  - name: Block
    robot: r.yaml
    program: bot
    env:
      # which one
      FBLIB_AUTON: Right side
"""


@pytest.mark.parametrize("ends", ["\n", "\r\n"])
def test_a_renamed_routines_name_is_written_where_saved_runs_have_the_old(tmp_path, ends):
    """The team's file: only the words that change are, its comments and its order kept. (A save
    from the run bar writes it afresh.)"""
    path = tmp_path / ".vexsim" / "launch.yaml"
    path.parent.mkdir()
    path.write_bytes(LAUNCH.replace("\n", ends).encode())
    name = 'Right "far", 5 pin'  # (which a mapping on one line needs quotes for)
    changes = [
        ("Right, in a match", {"env.FBLIB_AUTON": name}),
        ("Block", {"env.FBLIB_AUTON": "12"}),
        ("By its function", {"routine": "robot::rightFar"}),
    ]
    change_configurations(tmp_path, changes)
    text = path.read_bytes().decode()
    written = LAUNCH.replace("{FBLIB_AUTON: Right side,", r'{FBLIB_AUTON: "Right \"far\", 5 pin",')
    written = written.replace("robot::rightSide", "robot::rightFar")
    written = written.replace("      FBLIB_AUTON: Right side", '      FBLIB_AUTON: "12"')
    assert text == written.replace("\n", ends)
    runs = {run.name: run for run in read_configurations(tmp_path)}
    assert runs["Right, in a match"].env == {"FBLIB_AUTON": name, "KP": "8"}
    assert runs["Block"].env == {"FBLIB_AUTON": "12"}

    # one that isn't there, or whose words are shared: nothing is written, and why
    with pytest.raises(LaunchFileError, match="has no saved run named 'Gone'"):
        change_configurations(tmp_path, [("Block", {"routine": "x"}), ("Gone", {"routine": "y"})])
    assert path.read_bytes().decode() == text
    path.write_text(
        "configurations:\n  - {name: a, robot: r, env: &e {FBLIB_AUTON: x}}\n"
        "  - {name: b, robot: r, env: *e}\n",
        encoding="utf-8",
    )
    with pytest.raises(LaunchFileError, match="anchor"):
        change_configurations(tmp_path, [("b", {"env.FBLIB_AUTON": "y"})])


SWEEPS = """\
# what we compare before a match
version: 1
sweeps:
  - name: Both sides  # each night
    runs: [Block]
    vary:
      FBLIB_AUTON: [Right side, Left side]  # as the selector lists them
      KP: [8, "9"]
  - {name: By line, runs: [Block], vary: {FBLIB_AUTON: ['Right side']}, seeds: 2}
  - name: In lines
    runs: [Block]
    vary:
      FBLIB_AUTON:
        # the far one
        - Right side
        - "Skills"
"""


@pytest.mark.parametrize("ends", ["\n", "\r\n"])
def test_a_renamed_routines_name_is_written_into_sweeps_and_by_the_page(tmp_path, ends):
    """As into the saved runs: only the words that change, the file's comments, order and line
    endings kept."""
    from tests.test_runfiles import serving
    from vexsim.app.sweeps import SweepError, change_routines, read_sweeps

    path = tmp_path / ".vexsim" / "sweeps.yaml"
    path.parent.mkdir()
    path.write_bytes(SWEEPS.replace("\n", ends).encode())
    names = ["Both sides", "By line", "In lines"]
    asked = [{"name": name, "values": {"Right side": "Right far, 5 pin"}} for name in names]
    with serving(tmp_path) as client:
        answer = client.patch("/api/sweeps", json={"sweeps": asked})
        assert answer.status_code == 200, answer.text
        gone = client.patch("/api/sweeps", json={"sweeps": [{"name": "Gone", "values": {}}]})
        assert gone.status_code == 409 and "'Gone'" in gone.json()["detail"]
    written = SWEEPS.replace("['Right side']", "['Right far, 5 pin']")
    written = written.replace("Right side", '"Right far, 5 pin"')
    assert path.read_bytes().decode() == written.replace("\n", ends)
    kept = [sweep.vary["FBLIB_AUTON"] for sweep in read_sweeps(tmp_path)]
    new = "Right far, 5 pin"
    assert kept == [[new, "Left side"], [new], [new, "Skills"]]
    assert [sweep["vary"]["FBLIB_AUTON"] for sweep in answer.json()["sweeps"]] == kept
    with pytest.raises(SweepError, match="has no sweep named 'Gone'"):
        change_routines(tmp_path, [("By line", {new: "x"}), ("Gone", {new: "x"})])
    assert path.read_bytes().decode() == written.replace("\n", ends)


def test_the_page_writes_a_renamed_routines_name_into_saved_runs(tmp_path):
    from tests.test_runfiles import serving

    launch = tmp_path / ".vexsim" / "launch.yaml"
    launch.parent.mkdir()
    launch.write_text(LAUNCH, encoding="utf-8")
    runs = [{"name": "Block", "auton": "Right far"}, {"name": "By its function", "routine": "f"}]
    with serving(tmp_path) as client:
        answer = client.patch("/api/configurations", json={"runs": runs})
        assert answer.status_code == 200, answer.text
        gone = [{"name": "Gone", "auton": "x"}]
        refused = client.patch("/api/configurations", json={"runs": gone})
        assert refused.status_code == 409 and "'Gone'" in refused.json()["detail"]
    found = {run["name"]: run for run in answer.json()["configurations"]}
    assert found["Block"]["env"] == {"FBLIB_AUTON": "Right far"}
    assert found["By its function"]["routine"] == "f"
    assert launch.read_text(encoding="utf-8").startswith("# ours: ask before you change it\n")


def test_run_configurations_round_trip_through_launch_yaml(tmp_path):
    assert read_configurations(tmp_path) == []
    saved = [
        RunConfiguration(
            name="Left 40", robot="r.yaml", program="p", start=(60, 0, 0), env={"A": "Left 40"}
        ),
        RunConfiguration(name="Drive", robot="r.yaml", mode="driver", start=(-12.5, 3, 90)),
    ]
    path = write_configurations(tmp_path, saved)
    assert path == tmp_path / ".vexsim" / "launch.yaml"
    text = path.read_text(encoding="utf-8")
    assert "start: [60, 0, 0]" in text and "env: {A: Left 40}" in text
    assert "start: [-12.5, 3, 90]" in text and "seed" not in text  # defaults left out
    assert read_configurations(tmp_path) == saved
    with pytest.raises(LaunchFileError, match="two run configurations are named 'drive'"):
        write_configurations(tmp_path, [*saved, RunConfiguration(name="drive", robot="r.yaml")])
    path.write_text("configurations:\n  - {name: x}\n", encoding="utf-8")
    with pytest.raises(LaunchFileError, match=r"configuration 1 \(x\): robot: Field required"):
        read_configurations(tmp_path)
    path.write_text("configurations: [unclosed\n", encoding="utf-8")
    with pytest.raises(LaunchFileError, match="launch.yaml"):
        read_configurations(tmp_path)


def test_the_example_run_configurations_check_out():
    configurations = read_configurations(ROOT)
    names = {c.name for c in configurations}
    six_bar = "1239E six-bar on FBLib"
    assert {"Drive: full omni", "Tour (Python)", f"{six_bar}: L_5P", f"{six_bar}: driver"} <= names
    replays = [c for c in configurations if c.follow is not None]
    assert {c.name for c in replays} == {
        "Replay an MCL log (Python tank drive)",
        f"{six_bar}: replay an MCL log",
    }
    log = "examples/logs/left40_simulated.1239e"
    for configuration in configurations:
        if configuration.follow is not None:  # it replays whichever log it's given: give it one
            follow = configuration.follow.model_copy(update={"log": log})
            configuration = configuration.model_copy(
                update={"follow": follow, "start": log_start(ROOT / log)}
            )
        prepared = check(configuration, ROOT)  # its files are there and its configs load
        assert not [w for w in prepared.warnings if w.location == "start"], configuration.name


# --- the workspace --------------------------------------------------------------------------


def test_workspace_finds_what_vexsim_can_use(tmp_path):
    examples = ROOT / "examples"
    (tmp_path / "robots").mkdir()
    shutil.copy(examples / "robots" / "full_omni_6m.yaml", tmp_path / "robots")
    practice_field(tmp_path)  # practice_elements.yaml
    shutil.copy(examples / "programs" / "tour.py", tmp_path)
    shutil.copy(examples / "scenarios" / "s_curve.yaml", tmp_path)
    shutil.copy(examples / "inputs" / "strafe_square.csv", tmp_path)
    shutil.copytree(examples / "pros_projects" / "minimal_pros4", tmp_path / "minimal")
    (tmp_path / "run.csv").write_text("time_s,phase,x_in,y_in,heading_deg,est_x_in\n0,a,0,0,0,0\n")
    shutil.copy(examples / "logs" / "full_omni_routine.csv", tmp_path)  # a robot log
    (tmp_path / "terminal.txt").write_text("PROS terminal\n#vexsim-log begin\ntime_ms,battery_mv\n")
    (tmp_path / "notes.txt").write_text("nothing to see\n")
    (tmp_path / "broken.yaml").write_text("drivetrain: [unclosed\n")
    (tmp_path / "notes.yaml").write_text("anything: else\n")  # not a vexsim config
    (tmp_path / "helper.py").write_text("def helper():\n    pass\n")  # not a program
    for hidden in ("node_modules", ".git"):
        (tmp_path / hidden).mkdir()
        shutil.copy(examples / "robots" / "mecanum_4m.yaml", tmp_path / hidden)

    workspace = Workspace(tmp_path)
    found = {(i.kind, i.path): i for i in workspace.scan()}
    assert set(found) == {
        ("robot", "robots/full_omni_6m.yaml"),
        ("field", "practice_elements.yaml"),
        ("program", "tour.py"),
        ("project", "minimal"),
        ("scenario", "s_curve.yaml"),
        ("input", "strafe_square.csv"),
        ("log", "run.csv"),
        ("robotlog", "full_omni_routine.csv"),
        ("robotlog", "terminal.txt"),
        ("invalid", "broken.yaml"),
    }
    assert found[("robot", "robots/full_omni_6m.yaml")].detail == "differential, 6 drive motors"
    assert found[("program", "tour.py")].detail == "Python: autonomous, opcontrol"
    assert found[("invalid", "broken.yaml")].problem
    assert (
        workspace.path("robots/full_omni_6m.yaml")
        == tmp_path.resolve() / "robots" / "full_omni_6m.yaml"
    )
    with pytest.raises(ValueError, match="outside the workspace"):
        workspace.path("../elsewhere.yaml")


def test_a_project_opened_as_the_workspace_lists_what_it_keeps_beside_its_code(tmp_path):
    """A team's repository is its PROS project, with its saved runs in its .vexsim: the
    robots, fields and scenarios it keeps (FBLib's sim/ folder) are listed, its code and SDK
    aren't looked into. A project inside a workspace is listed alone, as before."""
    examples = ROOT / "examples"
    shutil.copytree(examples / "pros_projects" / "minimal_pros4", tmp_path, dirs_exist_ok=True)
    (tmp_path / "sim" / "scenarios").mkdir(parents=True)
    shutil.copy(examples / "robots" / "full_omni_6m.yaml", tmp_path / "sim" / "robot.yaml")
    practice_field(tmp_path / "sim" / "field.yaml")
    shutil.copy(examples / "robots" / "mecanum_4m.yaml", tmp_path)  # beside project.pros
    for code in ("src", "include", "firmware", "static", "bin"):  # the project's own
        (tmp_path / code).mkdir(exist_ok=True)
        shutil.copy(examples / "robots" / "xdrive_4m.yaml", tmp_path / code)
    found = {(i.kind, i.path) for i in Workspace(tmp_path).scan()}
    assert found == {
        ("project", "."),
        ("robot", "mecanum_4m.yaml"),
        ("robot", "sim/robot.yaml"),
        ("field", "sim/field.yaml"),
    }

    outer = tmp_path.parent / (tmp_path.name + "_outer")
    shutil.copytree(tmp_path, outer / "bot")
    assert {(i.kind, i.path) for i in Workspace(outer).scan()} == {("project", "bot")}

    # a project.pros of another shape is a project with no templates, not a list that fails
    for odd in ("[]", '{"py/state": {"templates": []}}', '{"templates": [1, 2]}', "7"):
        (tmp_path / "project.pros").write_text(odd)
        listed = [i for i in Workspace(tmp_path).scan(fresh=True) if i.kind == "project"]
        assert [(i.path, i.libraries) for i in listed] == [(".", ())], odd


def test_a_checkout_of_vexsim_leaves_its_own_projects_out(tmp_path, monkeypatch):
    """vexsim's repository opened as a workspace: the PROS projects in its package (vexsim
    bench's motions) and in its tests (the test suite's programs) aren't a team's to run, so the
    list leaves those two folders out, and a change in them doesn't make it scan again; its
    examples are listed. VEXSIM_LIST_OWN=1 lists them (vexsim's own browser tests pick one). In
    a folder that isn't vexsim's, folders of those names are listed as any other."""
    project = ROOT / "examples" / "pros_projects" / "minimal_pros4"
    for place in ("vexsim/bridge/cpp/bench_motions", "tests/cpp/bridge_test", "examples/mine"):
        shutil.copytree(project, tmp_path / place)
    (tmp_path / "vexsim" / "__init__.py").write_text("")
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "vexsim"\nversion = "1"\n')
    monkeypatch.delenv("VEXSIM_LIST_OWN", raising=False)

    def projects() -> list[str]:
        return sorted(i.path for i in Workspace(tmp_path).scan(fresh=True) if i.kind == "project")

    assert projects() == ["examples/mine"]
    before = Workspace(tmp_path).stamp().digest
    (tmp_path / "tests" / "robot.yaml").write_text("version: 1\n")
    assert Workspace(tmp_path).stamp().digest == before
    monkeypatch.setenv("VEXSIM_LIST_OWN", "1")
    own = ["tests/cpp/bridge_test", "vexsim/bridge/cpp/bench_motions"]
    assert projects() == ["examples/mine", *own]
    monkeypatch.delenv("VEXSIM_LIST_OWN")
    (tmp_path / "pyproject.toml").write_text('[project]\nname = "team-robot"\n')  # not vexsim
    assert len(projects()) == 3


def test_a_run_tells_how_its_motions_went_as_it_makes_them_and_its_record_keeps_them(build):
    """The Simulate page's Motions tab: a live run says how its routine goes whenever a motion
    or a period starts or ends (a ``motions`` message, which a viewer who joins late gets
    too), and its record keeps the last of it (motions.json) for when the run is opened
    again. A run with nothing to tell of (no steps, and no autonomous period) says and keeps
    nothing (test_runview.py)."""
    from tests.test_bridge import TEST_PROJECT
    from vexsim.ui.protocol import MotionsMessage, RunMotions

    executable = build(TEST_PROJECT).executable
    heard = Recorder()
    spec = RunSpec(
        robot=ROBOT, program=str(TEST_PROJECT), field="examples/fields/v5rc_empty.yaml",
        env={"VEXSIM_TEST": "motions"},
    )  # fmt: skip
    session = Session("s-motions", spec, base=ROOT, listener=heard)
    session.start(str(executable))
    try:
        session.command({"cmd": "speed", "value": 0})
        wait_for(lambda: heard.of("recorded"), timeout=60, about=lambda: doing(session))
        caught_up = [m for m in session.catch_up()[0] if m["type"] == "motions"]
    finally:
        session.stop()
    sent = heard.of("motions")
    # said as the run goes (with each frame in which something of it changed), not at its end
    assert len(sent) >= 2 and len(sent[0]["steps"]) < 5
    assert [len(m["steps"]) for m in sent] == sorted(len(m["steps"]) for m in sent)
    last = MotionsMessage.model_validate(sent[-1])
    assert caught_up == [sent[-1]]
    assert not last.route and [step.label for step in last.steps] == [
        "drive (12, 0)", "drive (24, 0)", "turn 180°", "drive (30, 0)",
        "turn to face (0, 24), 180° off",
    ]  # fmt: skip
    assert [step.result for step in last.steps] == ["settled", "settled", "timeout", "passed", None]
    autonomous = next(p for p in last.periods if p.name == "autonomous")
    assert autonomous.seconds is not None and autonomous.perimeter_clear
    # a step's time on the run's own clock: where a recording of the run shows its end
    first = last.steps[0]
    assert first.time_s > first.ended_s > 0 and last.steps[4].time_s is None
    record = heard.of("recorded")[0]["run"]
    assert first.time_s < record["duration"]
    # the run goes on for a motion its program left going when it finished (autonomous() may
    # return while one does), as `vexsim run --headless` waits for it: here one that never ends
    began = first.time_s - first.ended_s
    assert record["duration"] == pytest.approx(began + autonomous.seconds + 5, abs=0.1)
    kept = runs.read_motions(runs.runs_root(ROOT), record["id"])
    assert RunMotions.model_validate(kept) == RunMotions(
        steps=last.steps, periods=last.periods, route=False
    )
    assert runs.read_motions(runs.runs_root(ROOT), "20200101-000000-0000") is None


SETTINGS_PROGRAM = """\
from vexsim.api import delay


def initialize(bot):
    kp = bot.setting("DEMO_KP", 2.5, group="Drive", about="volts per inch")
    side = bot.setting("DEMO_SIDE", "left", label="Side", choices=["left", "right"])
    bot.print(f"kp {kp} side {side}")
    yield delay(10)


def autonomous(bot):
    yield delay(50)
"""


def test_a_run_says_its_programs_settings_and_the_app_keeps_them(tmp_path, monkeypatch):
    """The run bar's form of a program's settings: a live run tells its viewers which
    settings its program says it reads (a ``settings`` message, a late viewer's too), and
    vexsim keeps them by the program's path, for ``GET /api/settings`` to answer with before
    the program runs again."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.protocol import ProgramSettings, SettingsMessage
    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_CACHE_DIR", str(tmp_path / "cache"))  # (the worker's too)
    workspace = tmp_path / "ws"
    workspace.mkdir()
    shutil.copy(ROOT / ROBOT, workspace / "robot.yaml")
    (workspace / "demo.py").write_text(SETTINGS_PROGRAM)
    (workspace / "other.py").write_text("def autonomous(bot):\n    yield\n")
    app = create_app(
        workspace, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        before = client.get("/api/settings", params={"program": "demo.py"}).json()
        assert before == {"program": "demo.py", "known": False, "settings": []}

        heard = Recorder()
        spec = RunSpec(robot="robot.yaml", program="demo.py", env={"DEMO_KP": "4"})
        session = Session("s-settings", spec, base=workspace, listener=heard)
        session.start()
        try:
            session.command({"cmd": "speed", "value": 0})
            wait_for(lambda: heard.of("recorded"), timeout=60, about=lambda: doing(session))
            caught_up = [m for m in session.catch_up()[0] if m["type"] == "settings"]
        finally:
            session.stop()
        assert "kp 4.0 side left" in "\n".join(session.console)  # the run's value, and its own
        sent = heard.of("settings")
        assert len(sent) == 1 and caught_up == sent
        said = SettingsMessage.model_validate(sent[0]).settings
        assert [(s.name, s.kind, s.value, s.group) for s in said] == [
            ("DEMO_KP", "number", "2.5", "Drive"), ("DEMO_SIDE", "choice", "left", ""),
        ]  # fmt: skip
        assert said[1].label == "Side" and said[1].choices == ["left", "right"]

        after = client.get("/api/settings", params={"program": "demo.py"})
        kept = ProgramSettings.model_validate(after.json())
        assert kept.known and kept.settings == said
        other = client.get("/api/settings", params={"program": "other.py"}).json()
        assert other["known"] is False
        assert client.get("/api/settings", params={"program": "../x.py"}).status_code == 422


STOPS_PROGRAM = """\
def initialize(bot):
    bot.setting("DEMO_KP", 2.5)
    raise RuntimeError("no gyro on port 9")
    yield
"""

STOPS_LATER_PROGRAM = """\
def initialize(bot):
    bot.setting("DEMO_KP", 2.5)
    yield


def autonomous(bot):
    yield
    spin_the_wheels()
"""


def test_the_app_asks_a_program_for_its_settings_before_its_first_run(tmp_path, monkeypatch):
    """The run bar's Settings form used to wait for a program's first run. Now the app asks
    the program itself (``POST /api/settings/find``): the server runs it for a moment, on
    the robot the form has, until its ``initialize()`` is over, and keeps what it said as a
    run's would be kept. Nothing else of the run it describes matters (a route, a routine, a
    mode), nothing of it is recorded, and a program that can't be asked says why."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.protocol import FoundSettings, ProgramSettings
    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_CACHE_DIR", str(tmp_path / "cache"))  # (the job's too)
    workspace = tmp_path / "ws"
    workspace.mkdir()
    shutil.copy(ROOT / ROBOT, workspace / "robot.yaml")
    (workspace / "demo.py").write_text(SETTINGS_PROGRAM)
    (workspace / "quiet.py").write_text("def opcontrol(bot):\n    yield\n")
    (workspace / "stops.py").write_text(STOPS_PROGRAM)
    (workspace / "stops_later.py").write_text(STOPS_LATER_PROGRAM)
    app = create_app(
        workspace, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )

    def ask(client, **spec):
        return client.post("/api/settings/find", json={"spec": {"robot": "robot.yaml", **spec}})

    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        before = client.get("/api/settings", params={"program": "demo.py"}).json()
        assert before == {"program": "demo.py", "known": False, "settings": []}

        asked = ask(
            client, program="demo.py", env={"DEMO_KP": "4"},
            route="no-such-route.yaml", routine="nothing", mode="skills",
        )  # fmt: skip
        assert asked.status_code == 200, asked.text
        found = FoundSettings.model_validate(asked.json())
        assert found.program == "demo.py" and found.known and found.problem is None
        # the code's own values, whatever the run gives
        assert [(s.name, s.kind, s.value, s.group) for s in found.settings] == [
            ("DEMO_KP", "number", "2.5", "Drive"), ("DEMO_SIDE", "choice", "left", ""),
        ]  # fmt: skip
        kept = client.get("/api/settings", params={"program": "demo.py"})
        assert ProgramSettings.model_validate(kept.json()).settings == found.settings
        assert client.get("/api/runs").json() == []  # (it was no run of anyone's)

        # a program that says none is known to say none, so it isn't asked again
        quiet = {"program": "quiet.py", "known": True, "settings": []}
        assert ask(client, program="quiet.py").json() == quiet | {"problem": None}
        assert client.get("/api/settings", params={"program": "quiet.py"}).json() == quiet

        # one that can't be asked isn't an error (the page asked on its own): the answer says
        # why, and nothing is kept of it
        stopped = ask(client, program="stops.py").json()
        assert (stopped["known"], stopped["settings"]) == (False, [])
        assert "no gyro on port 9" in stopped["problem"]
        assert client.get("/api/settings", params={"program": "stops.py"}).json()["known"] is False
        assert "missing.py" in ask(client, program="missing.py").json()["problem"]
        assert ask(client).json()["problem"] == "the run has no program to ask"
        outside = ask(client, program="../demo.py").json()  # (not the workspace's)
        assert outside["known"] is False and outside["problem"]
        # what stops a program once its initialize() is over is its run's business
        later = ask(client, program="stops_later.py").json()
        assert later["known"] is True and [s["name"] for s in later["settings"]] == ["DEMO_KP"]
        jobs = [(job["title"], job["state"]) for job in client.get("/api/jobs").json()]
        assert jobs == [
            ("Settings of demo.py", "succeeded"),
            ("Settings of quiet.py", "succeeded"),
            ("Settings of stops.py", "failed"),
            ("Settings of stops_later.py", "succeeded"),
        ]


def test_the_app_asks_a_pros_project_for_its_settings(client, in_cache, build):
    """A project is built first, by the build a run of it would share, and then asked: what
    its globals' constructors and its ``initialize()`` say."""
    from tests.test_bridge import TEST_PROJECT

    authorized(client)
    program = TEST_PROJECT.relative_to(ROOT).as_posix()
    spec = {"robot": ROBOT, "program": program, "env": {"VEXSIM_TEST": "settings"}}
    with in_cache():
        asked = client.post("/api/settings/find", json={"spec": spec})
        assert asked.status_code == 200, asked.text
        kept = client.get("/api/settings", params={"program": program}).json()
    assert asked.json() == kept | {"problem": None} and kept["known"] is True
    assert [row["name"] for row in kept["settings"]] == [
        "TEST_KP", "TEST_PARTICLES", "TEST_MCL", "TEST_AUTON", "TEST_NOTE", "TEST_KD",
    ]  # fmt: skip
    jobs = [(job["title"], job["state"]) for job in client.get("/api/jobs").json()]
    assert jobs == [("Build bridge_test", "succeeded"), ("Settings of bridge_test", "succeeded")]


def test_a_runs_record_measures_its_pose_while_the_program_ran_the_robot(tmp_path):
    """Robot code may report a pose before it has been told where it is: a library whose
    odometry starts with its chassis says (0, 0) all through initialize. The record's error
    is over autonomous and driver control, as a sweep's is and `vexsim run` prints."""
    from vexsim.config import load_robot
    from vexsim.runtime.recorder import ACTIVE_PHASES
    from vexsim.runtime.simulation import Simulation

    sim = Simulation(load_robot(ROOT / ROBOT), echo=None)
    blank = [0.0] * (len(sim.recorder.columns) - 8)
    nan = float("nan")
    sim.recorder.rows = [
        [0.00, "initialize", 60.0, 6.0, 0.0, nan, nan, nan, *blank],  # no pose yet
        [0.01, "initialize", 60.0, 6.0, 0.0, 0.0, 0.0, 0.0, *blank],  # odometry's own zero
        [2.00, "initialize", 60.0, 6.0, 0.0, 0.0, 0.0, 0.0, *blank],
        [2.01, "autonomous", 60.0, 6.0, 0.0, 60.0, 5.0, 0.0, *blank],  # told its start: 1 in off
        [3.00, "autonomous", 50.0, 6.0, 0.0, 50.0, 3.0, 2.0, *blank],  # 3 in off
        [3.01, "opcontrol", 50.0, 6.0, 0.0, 50.0, 4.0, 0.0, *blank],  # 2 in off
    ]
    assert sim.recorder.pose_error().mean_in > 25  # every row: mostly the 60 in of start-up
    assert sim.recorder.pose_error("autonomous").mean_in == pytest.approx(2.0)
    active = sim.recorder.pose_error(ACTIVE_PHASES)
    assert active.mean_in == pytest.approx(2.0) and active.final_in == pytest.approx(2.0)
    assert active.max_in == pytest.approx(3.0) and active.max_at_s == 3.0

    base = {"spec": RunSpec(robot=ROBOT), "command": "vexsim run r.yaml", "mode": "match"}
    base |= {"id": "20261206-000000-0000", "name": "a run", "created": 1.0, "kept": False}
    base |= {"robot": "r", "field": "f"}
    tape = runs.TapeRecorder(tmp_path / base["id"], base, {"type": "scene"})
    record = tape.finish("finished", None, duration=3.01, recorder=sim.recorder)
    assert record.pose_error.mean_in == pytest.approx(2.0) and record.pose_error.max_in == 3.0
    sim.recorder.rows = sim.recorder.rows[:3]  # stopped before the program ran the robot
    early = runs.TapeRecorder(tmp_path / "20261206-000000-0001", base, {"type": "scene"})
    assert early.finish("stopped", None, duration=2.0, recorder=sim.recorder).pose_error is None
    sim.close()


# --- jobs -----------------------------------------------------------------------------------


def test_a_program_in_a_string_isnt_a_program(tmp_path):
    """A Python file is a robot program by what it defines, not by what its text holds: a
    test with a program in a string (vexsim's own have them) isn't one. A file that doesn't
    parse, one being typed, still is."""
    program = "def autonomous(bot):\n    yield\n"
    (tmp_path / "real.py").write_text(program + "\n\ndef opcontrol(bot):\n    yield\n")
    (tmp_path / "test_it.py").write_text(
        f'PROGRAM = """\n{program}"""\n\n\ndef test_it():\n    pass\n'
    )
    (tmp_path / "half.py").write_text(program + "\n\ndef opcontrol(bot:\n")
    found = {item.path: item.detail for item in Workspace(tmp_path).scan()}
    programs = "Python: autonomous, opcontrol"
    assert found == {"real.py": programs, "half.py": programs}


def test_jobs_run_in_their_own_processes():
    jobs = JobManager()
    heard = []
    jobs.add_listener(lambda event, job, line: heard.append((event, job.id, line)))
    job = jobs.submit("echo", {"lines": ["one", "two"], "sleep_s": 0.3, "result": 7}, key="k")
    assert jobs.submit("echo", {}, key="k") is job  # the same key joins the running job
    assert jobs.wait(job, 30)
    assert (job.state, job.log, job.result) == ("succeeded", ["one", "two"], {"echo": 7})
    assert ("log", job.id, "two") in heard and ("state", job.id, None) in heard
    failed = jobs.submit("echo", {"fail": "it broke"})
    assert jobs.wait(failed, 30) and (failed.state, failed.error) == ("failed", "it broke")
    slow = jobs.submit("echo", {"sleep_s": 60})
    wait_for(lambda: slow.state == "running")
    jobs.cancel(slow)
    assert jobs.wait(slow, 30) and slow.state == "cancelled"


# --- live sessions --------------------------------------------------------------------------


class Recorder:
    def __init__(self):
        self.messages = []

    def __call__(self, session, seq, message):
        self.messages.append((seq, message))

    def of(self, kind):
        return [m for _, m in self.messages if m["type"] == kind]


def test_a_session_runs_a_python_program_in_its_own_process():
    heard = Recorder()
    session = Session("s1", RunSpec(robot=ROBOT, program=TOUR), base=ROOT, listener=heard)
    session.start()
    try:
        wait_for(
            lambda: session.frame is not None and session.frame["t"] > 0.5,
            about=lambda: doing(session),
        )
        assert session.state == "running" and session.scene["robot"]["name"]
        session.command({"cmd": "pause"})
        wait_for(lambda: session.state == "paused")
        frozen = session.frame["t"]
        time.sleep(0.3)
        assert session.frame["t"] == frozen
        session.command({"cmd": "step", "ms": 50})
        wait_for(lambda: session.frame["t"] > frozen)
        assert session.frame["t"] == pytest.approx(frozen + 0.05)
        session.command({"cmd": "speed", "value": 0})  # as fast as possible
        session.command({"cmd": "resume"})
        wait_for(lambda: session.frame["t"] > 10)
        session.command({"cmd": "restart"})
        wait_for(lambda: len(heard.of("scene")) == 2)
        # the restart's console starts empty, then the program runs from the start again
        wait_for(lambda: any("autonomous start" in line for line in session.console))
        kinds = [m["type"] for _, m in heard.messages]
        restarted = len(kinds) - kinds[::-1].index("scene")
        assert next(m for _, m in heard.messages[restarted:] if m["type"] == "frame")["t"] < 1
        caught_up, last = session.catch_up()
        assert caught_up[0]["type"] == "session" and last == session.seq
    finally:
        session.stop()
    assert session.state == "stopped" and not session.child.alive
    seqs = [seq for seq, _ in heard.messages]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    for _, message in heard.messages:
        MESSAGES.validate_python(message)  # every message matches the protocol


def test_a_speed_asked_before_the_worker_starts_is_the_runs_speed():
    """The page sends the run bar's speed as soon as its socket opens, which is before the
    session's worker has started (always while a PROS project builds; often for a Python
    program, whose worker starts on a thread of its own). The session keeps the last one for
    the worker, so the run goes at it from its first frame, not at 1x."""
    heard = Recorder()
    session = Session("s-speed", RunSpec(robot=ROBOT, program=TOUR), base=ROOT, listener=heard)
    try:
        assert session.command({"cmd": "speed", "value": 2})
        assert session.command({"cmd": "speed", "value": 8})  # the last one asked
        assert not session.command({"cmd": "pause"})  # this one needs a worker running
        session.start()
        wait_for(
            lambda: session.frame is not None and session.frame["t"] > 1,
            about=lambda: doing(session),
        )
        running = [frame for frame in heard.of("frame") if frame["state"] == "running"]
        assert running and {frame["speed"] for frame in running} == {8}
    finally:
        session.stop()


def test_a_speed_asked_while_the_worker_starts_reaches_it(monkeypatch):
    """One asked after the session has begun starting its worker, before it has one (the
    process starting), is sent to the worker as soon as it's there."""
    from vexsim.app import child

    session = Session("s-speed-2", RunSpec(robot=ROBOT, program=TOUR), base=ROOT)
    started = child.ChildProcess

    def starting(*args, **kwargs):
        made = started(*args, **kwargs)
        assert session.child is None and session.command({"cmd": "speed", "value": 0})
        return made

    monkeypatch.setattr(child, "ChildProcess", starting)
    session.start()
    try:
        wait_for(
            lambda: session.frame is not None and session.frame["t"] > 1,
            about=lambda: doing(session),
        )
        assert session.frame["speed"] is None  # as fast as possible
    finally:
        session.stop()


def test_a_session_reports_a_program_that_fails(tmp_path):
    (tmp_path / "bad.py").write_text("def autonomous(bot):\n    yield\n\n1 / 0\n")
    shutil.copy(ROOT / ROBOT, tmp_path / "robot.yaml")
    session = Session("s2", RunSpec(robot="robot.yaml", program="bad.py"), base=tmp_path)
    session.start()
    try:
        wait_for(lambda: session.state == "error", about=lambda: doing(session))
        assert "ZeroDivisionError" in session.message
        assert "1 / 0" in session.error["traceback"]
    finally:
        session.stop()


def test_a_session_stops_a_program_that_never_yields(tmp_path):
    stuck = "def autonomous(bot):\n    while True:\n        pass\n    yield\n"
    (tmp_path / "stuck.py").write_text(stuck)
    shutil.copy(ROOT / ROBOT, tmp_path / "robot.yaml")
    session = Session("s3", RunSpec(robot="robot.yaml", program="stuck.py"), base=tmp_path)
    session.start()
    wait_for(
        lambda: session.frame is not None and session.frame["t"] > 1.5, about=lambda: doing(session)
    )
    time.sleep(1.0)  # autonomous starts at 2 s and never gives the simulation back
    stuck_at = session.frame["t"]
    time.sleep(0.3)
    assert session.frame["t"] == stuck_at < 2.1
    started = time.monotonic()
    session.stop(timeout=1.0)  # it can't hear "stop": killed after the timeout
    assert 0.9 <= time.monotonic() - started < 5  # (Windows clocks tick every 15.6 ms)
    assert session.state == "stopped" and not session.child.alive


def test_a_session_takes_the_controller_and_times_a_match(practice):
    heard = Recorder()
    spec = RunSpec(robot=ROBOT, field=str(practice), mode="match", start=(-48, -24, 0))
    session = Session("s4", spec, base=ROOT, listener=heard)
    session.start()
    try:
        wait_for(
            lambda: session.frame is not None and session.frame["phase"] == "autonomous",
            about=lambda: doing(session),
        )
        left = session.frame["period_left"]
        assert 0 < left <= 15
        session.command({"cmd": "speed", "value": 0})
        wait_for(lambda: session.frame["phase"] == "opcontrol")
        assert 100 < session.frame["period_left"] <= 105
        session.command({"cmd": "speed", "value": 1})
        session.command({"cmd": "input", "analog": {"LEFT_Y": 127}, "digital": ["L1", "A"]})
        wait_for(lambda: session.frame["controller"]["analog"]["LEFT_Y"] == 127)
        assert session.frame["controller"]["digital"] == ["A", "L1"]
        wait_for(lambda: session.frame["pose"][0] > -40)  # driven forward, along +x
        frame = session.frame
        assert len(frame["wheels"][0]) == 5 and frame["imu"] and frame["mechanisms"] == []
    finally:
        session.stop()
    scene = heard.of("scene")[0]
    assert {o["name"] for o in scene["field"]["obstacles"]} == {"barrier", "red goal", "blue goal"}
    for _, message in heard.messages:
        MESSAGES.validate_python(message)


def test_a_session_warns_when_its_robot_starts_on_an_obstacle(practice):
    session = Session("s5", RunSpec(robot=ROBOT, field=str(practice)), base=ROOT)
    session.start()
    try:
        wait_for(
            lambda: any("starts on top of barrier" in line for line in session.console),
            about=lambda: doing(session),
        )
    finally:
        session.stop()


# --- recorded runs --------------------------------------------------------------------------


def tour_workspace(folder: Path) -> Path:
    """A workspace with a robot, the tour, and an empty field: the tour's own."""
    shutil.copy(ROOT / ROBOT, folder / "robot.yaml")
    shutil.copy(ROOT / TOUR, folder / "tour.py")
    return folder


def test_every_run_is_recorded(tmp_path):
    workspace = tour_workspace(tmp_path)
    heard = Recorder()
    spec = RunSpec(robot="robot.yaml", program="tour.py")
    session = Session("s6", spec, base=workspace, listener=heard, name="The tour")
    session.start()
    try:
        session.command({"cmd": "speed", "value": 0})  # as fast as possible
        # it finished, and was written
        wait_for(lambda: heard.of("recorded"), timeout=60, about=lambda: doing(session))
        first = heard.of("recorded")[0]["run"]
        assert first["ended"] == "finished" and first["name"] == "The tour"
        assert first["id"] == heard.of("scene")[0]["run_id"] == session.info()["run_id"]
        session.command({"cmd": "restart"})
        wait_for(lambda: session.frame is not None and session.frame["t"] > 1)
    finally:
        session.stop()
    # the second run's record is written as its session stops: a slow CI runner, on the Python
    # step, has taken longer than the default 20 s
    wait_for(lambda: len(heard.of("recorded")) == 2, timeout=60)
    second = heard.of("recorded")[1]["run"]
    assert second["ended"] == "stopped" and second["id"] != first["id"]

    root = runs.runs_root(workspace)
    assert [r.id for r in runs.list_runs(root)] == [second["id"], first["id"]]  # newest first
    record = runs.read_record(root, first["id"])
    assert record.duration > 10 and record.pose_error.final_in < 3
    assert record.command == "vexsim run robot.yaml --program tour.py"
    folder = root / first["id"]
    assert {p.name for p in folder.iterdir()} == {
        "run.json",
        "tape.json.gz",
        "telemetry.csv.gz",
        "console.txt",
        "motions.json",  # (a Python program's chassis motions are reported too: the tour's)
        "reported.json",  # (as `vexsim run --motions` writes them)
        "sd",
    }
    told = runs.read_motions(root, first["id"])
    assert [step["label"] for step in told["steps"]][:3] == [
        "move_to_point (30, 0)", "turn_to_heading 90°", "drive 24 in",
    ]  # fmt: skip
    tape = Tape.model_validate(runs.read_tape(root, first["id"]))
    times = [s.t for s in tape.samples]
    assert times[0] == 0 and times[-1] == record.duration and len(times) == record.samples
    assert all(0.04 < b - a < 0.06 for a, b in zip(times[:-2], times[1:-1], strict=True))
    assert tape.scene.run_id == first["id"] and tape.events.overlay  # the tour's motions
    # what the tour draws (bot.draw): its stops, numbered, sent and recorded when drawn (each
    # run starts with nothing drawn: the browser forgets the run before's drawings)
    drawn = [message["layers"] for message in heard.of("drawings")]
    assert drawn[:2] == [{}, {"stops": drawn[1]["stops"]}] and drawn[2] == {}
    events = runs.read_tape(root, first["id"])["events"]["drawings"]
    assert [layers for _, layers in events] == [drawn[1]]
    assert drawn[1]["stops"][:2] == [["point", 30, 0, "violet", 6], ["text", 32.5, 2.5, "1", "ink"]]
    assert "autonomous start" in (folder / "console.txt").read_text(encoding="utf-8")
    plots = Telemetry.model_validate(runs.telemetry_columns(folder / "telemetry.csv.gz"))
    assert len(plots.columns["time_s"]) == len(plots.columns["error_in"]) > 1000
    assert [name for _, name in plots.phases] == ["initialize", "autonomous"]
    assert main(["plot", str(folder / "telemetry.csv.gz"), "--out", str(tmp_path / "p.png")]) == 0


def test_old_runs_go_unless_kept(tmp_path):
    root = tmp_path / "runs"
    base = {"spec": RunSpec(robot="r.yaml"), "command": "vexsim run r.yaml", "mode": "driver"}
    base |= {"robot": "r", "field": "f", "duration": 1.0, "ended": "stopped", "message": None}
    for i in range(5):
        record = runs.RunRecord(
            id=f"20261027-00000{i}-000{i}",
            name=f"run {i}",
            created=1000.0 + i,
            pose_error=None,
            samples=1,
            kept=i == 0,
            **base,
        )
        (root / record.id).mkdir(parents=True)
        runs._write_record(root / record.id, record)
    assert runs.prune(root, keep=2) == ["20261027-000002-0002", "20261027-000001-0001"]
    assert [r.name for r in runs.list_runs(root)] == ["run 4", "run 3", "run 0"]  # 0 is kept
    with pytest.raises(ValueError, match="no run"):
        runs.run_dir(root, "../elsewhere")


def test_protocol_typescript_is_current():
    path = ROOT / "frontend" / "src" / "protocol.ts"
    assert path.read_text(encoding="utf-8") == typescript(), (
        "regenerate it: python -m vexsim.ui.protocol frontend/src/protocol.ts"
    )


# --- the server -----------------------------------------------------------------------------

TOKEN = "test-token"


@pytest.fixture
def client():
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        ROOT, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as test_client:
        yield test_client


def authorized(client):
    response = client.get(f"/api/info?token={TOKEN}")
    assert response.status_code == 200
    assert "vexsim_token_8642" in response.headers["set-cookie"]
    return client


def test_the_server_needs_its_token(client):
    assert client.get("/api/info").status_code == 401
    page = client.get("/", headers={"accept": "text/html"})
    assert page.status_code == 401 and "needs its key" in page.text
    assert client.get("/api/info?token=wrong").status_code == 401
    bearer = {"authorization": f"Bearer {TOKEN}"}
    assert client.get("/api/info", headers=bearer).status_code == 200
    authorized(client)
    assert client.get("/api/info").status_code == 200  # the cookie
    assert client.get("/api/info", headers={"host": "evil.example"}).status_code == 403
    from starlette.websockets import WebSocketDisconnect

    evil = {"origin": "http://evil.example"}  # a WebSocket from another site's page
    with pytest.raises(WebSocketDisconnect) as refused:
        with client.websocket_connect("/api/sessions/s1/ws", headers=evil):
            pass
    assert refused.value.code == 4403
    # A page on another port of this computer is the same site, so its browser sends our
    # cookie with the POSTs it makes, no-cors ones too: each has its Origin, which isn't ours.
    other_port = {"origin": "http://127.0.0.1:1", "content-type": "text/plain"}
    for method, path, body in (
        ("POST", "/api/jobs", '{"kind": "doctor", "cxx": "anything"}'),
        ("POST", "/api/sessions", '{"spec": {"robot": "examples/robots/full_omni_6m.yaml"}}'),
        ("PUT", "/api/configurations", "{}"),
        ("POST", "/api/quit", None),  # it would stop vexsim
        ("POST", "/api/shortcut", None),  # it would make shortcuts on the desktop
        ("POST", "/api/jobs", '{"kind": "vscode", "editor": "code"}'),  # an install
        ("GET", "/api/info", None),
    ):
        refused = client.request(method, path, content=body, headers=other_port)
        assert (refused.status_code, refused.json()) == (403, {"detail": "wrong origin"}), path
    ours = {"origin": "http://testserver"}  # our own page's: as before
    assert client.get("/api/info", headers=ours).status_code == 200
    assert client.get("/api/jobs").status_code == 200  # a GET of our own page's has none


def test_the_server_lists_the_workspace_and_serves_the_app(client):
    authorized(client)
    info = client.get("/api/info").json()
    assert info["workspace"] == str(ROOT)
    items = client.get("/api/workspace").json()["items"]
    assert {"kind": "robot", "path": ROBOT} in [
        {"kind": i["kind"], "path": i["path"]} for i in items
    ]
    page = client.get("/")
    assert page.status_code == 200 and '<div id="root">' in page.text


def test_the_server_says_why_a_run_cant_start(client):
    authorized(client)
    response = client.post("/api/sessions", json={"spec": {"robot": "examples/robots/nope.yaml"}})
    assert response.status_code == 422
    assert response.json() == {
        "error": "examples/robots/nope.yaml: invalid robot config",
        "issues": [{"severity": "error", "location": "", "message": "file not found"}],
    }
    response = client.post("/api/sessions", json={"spec": {"robot": "../outside.yaml"}})
    assert response.status_code == 422 and "outside the workspace" in response.json()["error"]
    follow = {"robot": ROBOT, "program": TOUR, "follow": {"log": "../mcl_log1.1239e"}}
    response = client.post("/api/sessions", json={"spec": follow})
    assert response.status_code == 422 and "outside the workspace" in response.json()["error"]


def test_the_server_plays_mcl_logs(client):
    authorized(client)
    tape = MclLogTape.model_validate(
        client.get("/api/mcllog", params={"path": "examples/logs/left40_simulated.1239e"}).json()
    )
    assert tape.name == "left40_simulated.1239e" and tape.summary.updates == len(tape.times) == 502
    assert tape.summary.start == (59.87, 0.0, 0.0) and tape.times[0] == 0
    assert set(tape.drawings[0][1]) == {"rays", "particles", "spread"}
    for path, message in (("../x.1239e", "outside the workspace"), (TOUR, "not an MCL log")):
        response = client.get("/api/mcllog", params={"path": path})
        assert response.status_code == 422 and message in response.json()["error"]


def test_the_server_lists_a_projects_routines(client):
    authorized(client)
    listed = client.get("/api/routines", params={"project": "tests/cpp/routine_test"}).json()
    assert listed["header"] == "include/custom/auton.hpp" and listed["found"]
    alpha = listed["routines"][0]
    assert alpha == {"name": "alpha", "line": 5, "source": "src/auton.cpp", "start": [-60, 24.5, 0]}
    assert {"name": "ghost", "line": 12, "source": None, "start": None} in listed["routines"]
    assert listed["others"][0] == {"name": "drive_for", "line": 13, "why": "takes arguments"}
    minimal_pros4 = {"project": "examples/pros_projects/minimal_pros4"}  # no auton.hpp
    minimal = client.get("/api/routines", params=minimal_pros4)
    assert minimal.json() == {
        "header": "include/custom/auton.hpp", "found": False, "routines": [], "others": [],
    }  # fmt: skip
    for project in ("examples/robots", "../outside"):
        assert client.get("/api/routines", params={"project": project}).status_code == 422


def test_the_server_previews_a_robot_and_field(practice):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    workspace = practice.parent  # the practice field, and the robot beside it
    shutil.copy(ROOT / ROBOT, workspace / "robot.yaml")
    app = create_app(
        workspace, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        request = {"robot": "robot.yaml", "field": practice.name}
        preview = client.post("/api/preview", json=request).json()
        assert preview["robot"]["footprint"] == [15.0, 15.0]
        assert len(preview["robot"]["wheels"]) == 6
        assert {o["name"] for o in preview["field"]["obstacles"]} == {
            "barrier",
            "red goal",
            "blue goal",
        }
        assert len(preview["pieces"]) == 6 and preview["pieces"][0] == [-24.0, 24.0]
        empty = client.post("/api/preview", json={"robot": "robot.yaml"}).json()
        assert empty["field"]["size"] == [144.0, 144.0] and empty["pieces"] == []
        assert client.post("/api/preview", json={"robot": "nope.yaml"}).status_code == 422
        outside = client.post("/api/preview", json={"robot": "../x.yaml"})
        assert outside.status_code == 422 and "outside the workspace" in outside.json()["error"]


def test_the_server_keeps_run_configurations(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    launch = tmp_path / ".vexsim" / "launch.yaml"
    with TestClient(app) as client:
        authorized(client)
        empty = {"file": ".vexsim/launch.yaml", "configurations": [], "error": None}
        assert client.get("/api/configurations").json() == empty
        left = {"name": "Left 40", "robot": "robot.yaml", "start": [60, 0, 0], "env": {"A": "1"}}
        saved = client.put("/api/configurations", json={"configurations": [left]}).json()
        assert [c["name"] for c in saved["configurations"]] == ["Left 40"] and launch.is_file()
        twice = client.put("/api/configurations", json={"configurations": [left, left]})
        assert twice.status_code == 422 and "named 'Left 40'" in twice.json()["detail"]
        launch.write_text("configurations: [unclosed\n", encoding="utf-8")
        broken = client.get("/api/configurations").json()
        assert broken["configurations"] == [] and "launch.yaml" in broken["error"]
        refused = client.put("/api/configurations", json={"configurations": [left]})
        assert refused.status_code == 409  # someone's broken file isn't overwritten
        assert launch.read_text(encoding="utf-8") == "configurations: [unclosed\n"


class Messages:
    """A test WebSocket's messages, read in the background, so a test that waits for one
    fails (and says what came instead) rather than hangs."""

    def __init__(self, socket):
        self.queue: queue.Queue = queue.Queue()
        self.seen: list[dict] = []
        threading.Thread(target=self._pump, args=(socket,), daemon=True).start()

    def _pump(self, socket) -> None:
        try:
            while True:
                self.queue.put(json.loads(socket.receive_text()))
        except Exception as exc:  # the socket closed
            self.queue.put(exc)

    def until(self, predicate, timeout: float = 90.0) -> dict:
        deadline = time.monotonic() + timeout
        while True:
            try:
                item = self.queue.get(timeout=max(0.001, deadline - time.monotonic()))
            except queue.Empty:
                raise AssertionError(f"not within {timeout} s; lately: {self.lately()}") from None
            if isinstance(item, Exception):
                raise AssertionError(f"the socket closed ({item!r}); lately: {self.lately()}")
            self.seen.append(item)
            if predicate(item):
                return item

    def lately(self) -> list[str]:
        """The last few messages, and the last lines of output (they may say where a worker
        or a build is stuck)."""

        def brief(m: dict) -> str:
            detail = {k: m[k] for k in ("state", "message", "t") if k in m}
            return f"{m['type']} {detail}"[:300]

        printed = ("console", "build")
        output = [line for m in self.seen if m["type"] in printed for line in m["lines"]]
        recent = [brief(m) for m in self.seen if m["type"] not in printed][-8:]
        return recent + (["output:\n" + "\n".join(output[-80:])] if output else [])


def test_the_server_streams_a_session_and_takes_commands(client):
    authorized(client)
    response = client.post("/api/sessions", json={"spec": {"robot": ROBOT, "program": TOUR}})
    assert response.status_code == 200
    session = response.json()
    assert session["command"] == f"vexsim run {ROBOT} --program {TOUR}"
    with client.websocket_connect(f"/api/sessions/{session['id']}/ws") as socket:
        messages = Messages(socket)
        first = messages.until(lambda m: True)
        assert first["type"] == "session" and first["session"]["id"] == session["id"]
        messages.until(lambda m: m["type"] == "frame" and m["t"] > 0.5)
        socket.send_json({"cmd": "pause"})
        messages.until(lambda m: m["type"] == "status" and m["state"] == "paused")
        socket.send_json({"cmd": "jump"})
        error = messages.until(lambda m: m["type"] == "error")
        assert error["message"].startswith("bad command")
    assert client.delete(f"/api/sessions/{session['id']}").status_code == 204
    assert client.get(f"/api/sessions/{session['id']}").json()["state"] == "stopped"


def test_the_server_builds_a_pros_project_then_runs_it(client, in_cache):
    authorized(client)
    spec = {"robot": ROBOT, "program": "examples/pros_projects/minimal_pros4", "start": [0, 0, 90]}
    with in_cache():
        response = client.post("/api/sessions", json={"spec": spec})
        assert response.status_code == 200 and response.json()["state"] == "building"
        session_id = response.json()["id"]
        with client.websocket_connect(f"/api/sessions/{session_id}/ws") as socket:
            frame = Messages(socket).until(lambda m: m["type"] == "frame" and m["t"] > 2.5, 300)
        assert frame["estimate"] is not None  # the program reports its own pose
    jobs = client.get("/api/jobs").json()
    assert [(j["title"], j["state"]) for j in jobs] == [("Build minimal_pros4", "succeeded")]
    client.delete(f"/api/sessions/{session_id}")


def test_a_failed_build_says_where(tmp_path, in_cache):
    """The browser's Problems tab reads file:line:col from this message."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    project = tmp_path / "bot"
    shutil.copytree(ROOT / "examples" / "pros_projects" / "minimal_pros4", project)
    main_cpp = project / "src" / "main.cpp"
    lines = main_cpp.read_text(encoding="utf-8").splitlines(keepends=True)
    at = next(i for i, line in enumerate(lines) if "void autonomous()" in line) + 1
    lines.insert(at, "\tdrive_in_circles(3);\n")  # not declared anywhere
    main_cpp.write_text("".join(lines), encoding="utf-8")
    shutil.copy(ROOT / ROBOT, tmp_path / "robot.yaml")
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with in_cache(), TestClient(app) as client:
        authorized(client)
        spec = {"robot": "robot.yaml", "program": "bot"}
        session_id = client.post("/api/sessions", json={"spec": spec}).json()["id"]
        with client.websocket_connect(f"/api/sessions/{session_id}/ws") as socket:
            error = Messages(socket).until(lambda m: m["type"] == "error", 300)
    line = next(t for t in error["message"].splitlines() if "error:" in t and "drive_in" in t)
    path = Path(line.split(f":{at + 1}:")[0])  # the project's own file, not a build copy
    assert path.is_absolute() and path.parts[-3:] == ("bot", "src", "main.cpp")


def test_the_server_serves_recorded_runs(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    workspace = tour_workspace(tmp_path)
    app = create_app(
        workspace, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        spec = {"robot": "robot.yaml", "program": "tour.py"}
        started = client.post("/api/sessions", json={"spec": spec, "name": "Tour"}).json()
        with client.websocket_connect(f"/api/sessions/{started['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            recorded = messages.until(lambda m: m["type"] == "recorded")["run"]
        run_id = recorded["id"]
        assert [r["id"] for r in client.get("/api/runs").json()] == [run_id]
        details = client.get(f"/api/runs/{run_id}").json()
        assert details["run"]["name"] == "Tour" and details["console"]
        tape = client.get(f"/api/runs/{run_id}/tape", headers={"accept-encoding": "gzip"})
        assert tape.headers["content-encoding"] == "gzip"
        assert len(tape.json()["samples"]) == recorded["samples"]
        plots = client.get(f"/api/runs/{run_id}/telemetry").json()
        assert "error_in" in plots["columns"]
        csv = client.get(f"/api/runs/{run_id}/telemetry.csv")
        assert csv.text.startswith("time_s,phase,x_in,y_in,heading_deg")
        kept = client.patch(f"/api/runs/{run_id}", json={"kept": True, "name": "Best"}).json()
        assert kept["kept"] is True and kept["name"] == "Best"
        assert client.get("/api/runs/..%2Fescape/tape").status_code == 404
        assert client.delete(f"/api/runs/{run_id}").status_code == 204
        assert client.get("/api/runs").json() == []
        assert client.get(f"/api/runs/{run_id}").status_code == 404

        # a telemetry log in the workspace opens as a replay
        robot, log = str(workspace / "robot.yaml"), str(workspace / "log.csv")
        argv = ["run", robot, "--program", str(workspace / "tour.py"), "--headless"]
        assert main([*argv, "--seconds", "4", "--record", log]) == 0
        replay = client.post("/api/replay", json={"log": "log.csv", "robot": "robot.yaml"})
        body = replay.json()
        Tape.model_validate(body["tape"])
        assert body["name"] == "log.csv (replay)" and len(body["tape"]["samples"]) == 80
        assert body["tape"]["scene"]["command"] == "vexsim replay robot.yaml log.csv"
        assert body["telemetry"]["columns"]["time_s"][-1] == pytest.approx(4.0, abs=0.02)
        not_a_log = client.post("/api/replay", json={"log": "tour.py", "robot": "robot.yaml"})
        assert not_a_log.status_code == 422


def test_the_server_edits_configs_in_place(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    # the six-bar's: its distance sensors a line each, their numbers lined up, a comment after
    shutil.copy(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml", tmp_path / "robot.yaml")
    (tmp_path / "notes.txt").write_text("not a config\n")
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)
        opened = client.get("/api/config", params={"path": "robot.yaml"}).json()
        assert opened["kind"] == "robot"
        [issue] = opened["check"]["issues"]  # a warning: it has 99 W of motors
        assert (issue["severity"], issue["location"]) == ("warning", "mechanisms")
        assert opened["check"]["robot"]["sensors"][2]["port"] == 2  # the front distance sensor
        lines = opened["text"].splitlines()
        at = next(k for k, line in enumerate(lines, 1) if "type: distance, port: 2," in line)
        assert opened["check"]["places"]["sensors[2]"]["line"] == at

        # a drag on the diagram: one number changes, in place
        drag = {"location": "sensors[2].pos_in", "value": [3.25, 6.51089]}
        request = {"kind": "robot", "text": opened["text"], "edits": [drag]}
        patched = client.post("/api/config/patch", json=request).json()
        changed = [
            (a, b)
            for a, b in zip(opened["text"].splitlines(), patched["text"].splitlines(), strict=True)
            if a != b
        ]
        assert len(changed) == 1 and changed[0][1].endswith("height_in: 5.327048}  # front")
        assert "pos_in: [ 3.25,  6.510890]" in changed[0][1]
        assert patched["check"]["robot"]["sensors"][2]["pos_in"] == [3.25, 6.51089]
        nowhere = {**request, "edits": [{"location": "sensors[9].pos_in", "value": [1, 2]}]}
        refused = client.post("/api/config/patch", json=nowhere)
        assert refused.status_code == 422 and "isn't in the file" in refused.json()["detail"]

        # typing: checked as it goes, the issue at its line
        front = "height_in: 5.327048}  # front"
        typo = patched["text"].replace(front, "hight_in: 5.327048}  # front")
        check = client.post("/api/config/check", json={"kind": "robot", "text": typo}).json()
        assert check["robot"] is None
        assert check["issues"][0]["span"]["line"] == at

        # saving writes the text; a save from an old version is refused
        save = {"path": "robot.yaml", "text": patched["text"], "version": opened["version"]}
        saved = client.put("/api/config", json=save)
        assert saved.status_code == 200
        assert (tmp_path / "robot.yaml").read_text(encoding="utf-8") == patched["text"]
        stale = client.put("/api/config", json={**save, "text": opened["text"]})
        assert stale.status_code == 409 and stale.json()["version"] == saved.json()["version"]

        # only YAML files in the workspace
        assert client.get("/api/config", params={"path": "../robot.yaml"}).status_code == 400
        assert client.get("/api/config", params={"path": "notes.txt"}).status_code == 400
        assert client.get("/api/config", params={"path": "gone.yaml"}).status_code == 404


def test_the_server_puts_a_fields_elements_in_another_order_and_a_copy_between_them(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    goal = "  # ours\n  - {type: obstacle, shape: rect, pos_in: [9, 9], size_in: [5, 5]}\n"
    ball = "  - {type: piece, name: ball, pos_in: [0, 0], diameter_in: 7, mass_kg: 0.2}  # loose\n"
    text = f"version: 1\nelements:\n{goal}{ball}"
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        authorized(client)

        def patched(edit: dict) -> dict:
            request = {"kind": "field", "text": text, "edits": [edit]}
            return client.post("/api/config/patch", json=request).json()

        moved = patched({"op": "move", "location": "elements[0]", "value": 1})
        assert moved["text"] == f"version: 1\nelements:\n{ball}{goal}"  # its comment with it
        assert [e["name"] for e in moved["check"]["field"]["elements"]] == ["ball", None]
        value = {"type": "piece", "pos_in": [6, 0], "diameter_in": 7, "mass_kg": 0.25}
        copied = patched({"op": "insert", "location": "elements[1]", "value": value})
        copy = "  - {type: piece, pos_in: [6, 0], diameter_in: 7, mass_kg: 0.25}\n"
        assert copied["text"] == f"version: 1\nelements:\n{goal}{copy}{ball}"


def test_vexsim_ui_needs_a_folder(capsys):
    assert main(["ui", "no/such/folder"]) == 1
    assert "is not a folder" in capsys.readouterr().out


def test_vexsim_ui_says_how_to_install_what_it_needs(monkeypatch, capsys):
    monkeypatch.delitem(sys.modules, "vexsim.ui.server", raising=False)
    monkeypatch.setitem(sys.modules, "fastapi", None)  # as if it weren't installed
    assert main(["ui", str(ROOT), "--no-browser"]) == 1
    assert 'the UI needs fastapi; install it with: pip install -e ".[ui]"' in (
        capsys.readouterr().out
    )


def test_a_speed_the_computer_cant_reach_keeps_its_frame_rate():
    """Phase 15.1: the worker simulates what real time owes for most of a frame's time at
    most, so 8x asked of a computer that manages 2x shows 2x at a full frame rate (it used
    to simulate a quarter second at a time: a few frames a second)."""
    from vexsim.app import worker

    class Nobody:
        def send(self, message):
            pass

    run = worker.Worker(Nobody(), {}, None, None)
    run.state, run.speed = "running", 8.0
    stepped = []

    def slow(ms):  # this computer runs it at twice real time
        end = time.perf_counter() + ms / 2000
        while time.perf_counter() < end:
            pass
        stepped.append(ms)

    run.step = slow
    longest = 0.0
    for _ in range(20):
        began = time.perf_counter()
        run.advance(worker.FRAME_S)
        longest = max(longest, time.perf_counter() - began)
    assert longest < 2 * worker.FRAME_S  # not the 125 ms that 0.25 s of simulation takes
    assert 0 < run.debt <= worker.MAX_LAG_S  # behind, and no further than it may be
    assert sum(stepped) / 20 >= 10  # and still simulating all a frame has time for

    # a speed it does reach: every millisecond owed is simulated, as before
    run.speed, run.debt, run.step = 1.0, 0.0, stepped.append
    stepped.clear()
    for _ in range(60):
        run.advance(worker.FRAME_S)
    assert sum(stepped) == pytest.approx(1000, abs=1) and run.debt < 0.002
