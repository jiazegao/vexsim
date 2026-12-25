"""Phase 27.3: a run on the page as ``vexsim run --headless`` prints it. A robot log followed from
the run bar, from where it starts; the autonomous period's line for code that reports no
motions; a run's length and its time limit; a telemetry log's plots with no robot to draw it;
the elements the code takes off the field, live and in its recording, and the distance sensors
its localizer used; the battery's charge."""

import gzip
import shutil

import pytest

from tests.conftest import ROOT, practice_field
from tests.test_runfiles import MCL_LOG, POSED, ROBOT_LOG, RUN, STILL, recorded, serving
from tests.test_ui import Recorder, doing, tour_workspace, wait_for
from vexsim.app import runs
from vexsim.app.runspec import RunSpec, log_start
from vexsim.app.session import Session
from vexsim.cli import build_parser, main


@pytest.fixture(autouse=True)
def told_where(monkeypatch):
    """A worker or job process still going after 15 s prints where it is (test_ui.py's)."""
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


def run_to_the_end(
    workspace, spec: RunSpec, timeout: float = 60, executable: str | None = None, **options
) -> Recorder:
    """Run ``spec`` as the app does (a session's worker, recorded), as fast as it goes, to its
    end: what its session said. ``executable``: its built program. ``options``: the session's
    own (``Session``'s)."""
    heard = Recorder()
    session = Session("s-runview", spec, base=workspace, listener=heard, **options)
    session.start(executable)
    try:
        session.command({"cmd": "speed", "value": 0})
        ended = lambda: heard.of("recorded") or session.state == "error"  # noqa: E731
        wait_for(ended, timeout=timeout, about=lambda: doing(session))
        assert heard.of("recorded"), doing(session)
    finally:
        session.stop()
    return heard


def test_the_server_says_where_a_log_to_follow_starts(tmp_path, monkeypatch):
    """The run bar's Follow takes a robot log (vexsim's logger, with the pose its code logged)
    as it takes an MCL log, and moves the run's start to where the log starts, as
    ``vexsim run --follow LOG`` starts it without --start: the server says where that is, for a
    log of the workspace's or a run's. A log a run can't follow says why."""
    workspace = tmp_path / "ws"
    (workspace / "card").mkdir(parents=True)
    posed = workspace / "card" / "vexsim_0001_left_40.csv"
    posed.write_text(POSED)
    shutil.copy(MCL_LOG, workspace / "mcl_log1.1239e")
    shutil.copy(ROBOT_LOG, workspace / "routine.csv")  # (the quick fit's routine: no pose)
    kept = tmp_path / "kept"
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(kept))
    card = recorded(kept) / "sd"
    shutil.copy(MCL_LOG, card / "mcl_log1.1239e")
    with serving(workspace) as client:

        def start(path: str) -> list[float]:
            answer = client.get("/api/logstart", params={"path": path})
            assert answer.status_code == 200, answer.text
            assert answer.json()["path"] == path
            return answer.json()["start"]

        # where the code's first pose has the robot: x, y and heading (counter-clockwise from
        # +x; the log's theta is LemLib's, clockwise from +y)
        assert start("card/vexsim_0001_left_40.csv") == [-60.0, 0.0, 0.0]
        args = build_parser().parse_args(["run", "robot.yaml", "--follow", str(posed)])
        assert RunSpec.from_args(args).start == (-60.0, 0.0, 0.0)  # as the command starts it
        assert start("mcl_log1.1239e") == list(log_start(MCL_LOG)) == [59.87, 0.0, 0.0]
        assert start(f".vexsim/runs/{RUN}/sd/mcl_log1.1239e") == [59.87, 0.0, 0.0]  # a run's

        def why(path: str) -> str:
            answer = client.get("/api/logstart", params={"path": path})
            assert answer.status_code == 422
            return answer.json()["error"]

        assert why("routine.csv") == "routine.csv: the robot log has no pose to follow " + (
            "(vexsim_log::pose logs one)"
        )
        assert why("missing.csv").startswith("missing.csv: can't read")
        assert why("../out.csv") == "../out.csv: ../out.csv is outside the workspace"


def test_the_folder_says_which_logs_a_run_can_follow(tmp_path):
    """The run bar's Follow lists the logs a run can follow, as the folder's list marks them: MCL
    logs, and robot logs with a pose their code logged (vexsim_log::pose), in a file of their
    own or in a terminal's output. Not the others (the quick fit's routine, a calibration
    test's), which a run could only say it can't follow."""
    workspace = tmp_path / "ws"
    (workspace / "card").mkdir(parents=True)
    (workspace / "card" / "vexsim_0001_left_40.csv").write_text(POSED)
    (workspace / "terminal.txt").write_text(
        f"PROS terminal\n#vexsim-log begin\n{POSED}#vexsim-log end\ndone\n"
    )
    shutil.copy(MCL_LOG, workspace / "mcl_log1.1239e")
    shutil.copy(ROBOT_LOG, workspace / "routine.csv")  # (the quick fit's routine: no pose)
    (workspace / "push.csv").write_text(
        "# vexsim-log: 2\n# program: vexsim calibration\n# test: push\n"
        "time_ms,battery_mv,m1_deg\n0,12800,0\n10,12800,1\n"
    )  # (a calibration test's: no pose)
    with serving(workspace) as client:
        items = client.get("/api/workspace").json()["items"]
    logs = {i["path"]: i["followable"] for i in items if i["kind"] in ("robotlog", "mcllog")}
    assert logs == {
        "card/vexsim_0001_left_40.csv": True,
        "terminal.txt": True,
        "mcl_log1.1239e": True,
        "routine.csv": False,
        "push.csv": False,
    }
    assert not any(i["followable"] for i in items if i["kind"] not in ("robotlog", "mcllog"))


def test_a_run_of_code_that_reports_no_motions_tells_how_its_autonomous_period_went(
    tmp_path, capsys
):
    """``vexsim run --headless`` prints how long autonomous() took and where the robot was then
    (clear of the perimeter or touching it) for code that reports no motions too (a team's own
    LemLib routines, a Python program without bot.chassis): the live run says it (a
    ``motions`` message with no steps), and its record keeps it, for the Motions tab. A run with
    no autonomous period (driven by hand) has nothing to tell."""
    from vexsim.runtime.motions import period_line
    from vexsim.ui.protocol import MotionsMessage, RunMotions

    workspace = tour_workspace(tmp_path)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    heard = run_to_the_end(workspace, RunSpec(robot="robot.yaml", program="still.py"))
    told = [MotionsMessage.model_validate(m) for m in heard.of("motions")]
    assert told and all(m.steps == [] and not m.route for m in told)
    last = told[-1]
    assert [period.name for period in last.periods] == ["initialize", "autonomous"]
    autonomous = last.periods[1]
    assert autonomous.seconds == pytest.approx(0.3, abs=0.02) and autonomous.perimeter_clear
    record = heard.of("recorded")[0]["run"]
    kept = runs.read_motions(runs.runs_root(workspace), record["id"])
    assert RunMotions.model_validate(kept) == RunMotions(
        steps=[], periods=last.periods, route=False
    )
    # the line the command prints (the Motions tab says it in the same words: motions.ts)
    argv = ["run", str(workspace / "robot.yaml"), "--program", str(workspace / "still.py")]
    assert main([*argv, "--headless"]) == 0
    printed = capsys.readouterr().out
    line = period_line(autonomous.model_dump())
    assert line.startswith("autonomous took 0.30 s; when it ended the robot was")
    assert f"  {line}\n" in printed

    # an autonomous period still going when the run ends (its 3 s wait, at 3 s): nothing to
    # tell, as the command prints nothing of it, until it ends or its time is up
    (workspace / "slow.py").write_text(STILL.replace("300", "3000"), encoding="utf-8")
    heard = run_to_the_end(workspace, RunSpec(robot="robot.yaml", program="slow.py"), seconds=3)
    assert heard.of("motions") == []
    unended = heard.of("recorded")[0]["run"]["id"]
    assert runs.read_motions(runs.runs_root(workspace), unended) is None
    argv = ["run", str(workspace / "robot.yaml"), "--program", str(workspace / "slow.py")]
    assert main([*argv, "--headless", "--seconds", "3"]) == 0
    assert "autonomous took" not in (printed := capsys.readouterr().out)
    assert "still going" not in printed

    # driven by hand: no autonomous period, nothing to tell
    heard = Recorder()
    session = Session("s-driven", RunSpec(robot="robot.yaml"), base=workspace, listener=heard)
    session.start()
    try:
        wait_for(lambda: session.frame is not None and session.frame["t"] > 0.3)
    finally:
        session.stop()
    wait_for(lambda: heard.of("recorded"))
    assert heard.of("motions") == []
    driven = heard.of("recorded")[0]["run"]["id"]
    assert runs.read_motions(runs.runs_root(workspace), driven) is None


def test_a_run_lasts_as_long_as_asked_or_gives_up_on_its_program(tmp_path):
    """Under the run bar's More, *Stop at* and *Give up after*: a session's runs last exactly
    so long (``vexsim run --headless --seconds``), whatever the program does (a driver run, or
    one with recorded input, never ends by itself; a program that has ended stays ended), or
    give up on a program still running after so long (``--max-seconds``), and say so; each is
    recorded then, its end pose and pose error over what ran."""
    workspace = tour_workspace(tmp_path)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")  # (autonomous: 0.3 s)
    driven = RunSpec(robot="robot.yaml")  # driven by hand: it never ends by itself

    record = run_to_the_end(workspace, driven, seconds=1.25).of("recorded")[0]["run"]
    assert (record["ended"], record["duration"]) == ("finished", 1.25)
    assert record["message"] == "driver stopped at 1.25 s, as asked"
    tape = runs.read_tape(runs.runs_root(workspace), record["id"])
    assert tape["samples"][-1]["t"] == 1.25  # (where it ended)
    # past its program's end, as the command runs it: exactly so long
    program = RunSpec(robot="robot.yaml", program="still.py")
    assert run_to_the_end(workspace, program, seconds=4).of("recorded")[0]["run"]["duration"] == 4

    heard = run_to_the_end(workspace, driven, max_seconds=0.75)
    record = heard.of("recorded")[0]["run"]
    assert (record["ended"], record["duration"]) == ("stopped", 0.75)
    said = "stopped after 0.75 s (the program was still running)"
    finished = [m for m in heard.of("status") if m["state"] == "finished"]
    assert record["message"] == said and finished[-1]["message"] == said
    # a program that ends in time ends as it would
    record = run_to_the_end(workspace, program, max_seconds=60).of("recorded")[0]["run"]
    assert record["ended"] == "finished" and record["duration"] < 60


def test_the_server_keeps_a_runs_length_when_it_runs_it_again(tmp_path, monkeypatch):
    """A session started with a length (or a time limit) keeps it: Restart runs it so long again,
    in its own worker or, its files changed, in a new session. A length that's no length is
    refused."""
    from tests.test_ui import Messages

    workspace = tour_workspace(tmp_path)
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    with serving(workspace) as client:
        spec = {"robot": "robot.yaml"}
        started = client.post("/api/sessions", json={"spec": spec, "seconds": 0.5}).json()
        with client.websocket_connect(f"/api/sessions/{started['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            first = messages.until(lambda m: m["type"] == "recorded")["run"]
            again = client.post(f"/api/sessions/{started['id']}/restart", json={}).json()
            assert again["id"] == started["id"]
            second = messages.until(lambda m: m["type"] == "recorded")["run"]
        assert first["duration"] == second["duration"] == 0.5 and second["id"] != first["id"]
        # its files changed: a new session in its place, as long
        robot = workspace / "robot.yaml"
        robot.write_text(robot.read_text(encoding="utf-8") + "\n", encoding="utf-8")
        moved = client.post(f"/api/sessions/{started['id']}/restart", json={}).json()
        assert moved["id"] != started["id"]
        with client.websocket_connect(f"/api/sessions/{moved['id']}/ws") as socket:
            messages = Messages(socket)
            socket.send_json({"cmd": "speed", "value": 0})
            assert messages.until(lambda m: m["type"] == "recorded")["run"]["duration"] == 0.5
        for wrong in ({"seconds": 0}, {"max_seconds": -1}, {"seconds": "soon"}):
            refused = client.post("/api/sessions", json={"spec": spec, **wrong})
            assert refused.status_code == 422


def test_a_telemetry_log_plays_and_plots_with_no_robot_picked(tmp_path):
    """``vexsim plot LOG`` needs no robot, and nor does the app: a telemetry log of the
    workspace's opens with no robot picked (a folder of logs alone), drawn with a stand-in, an
    18-inch square, with the mechanisms the log has; its plots are the log's all the same."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    six_bar = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
    log = workspace / "six.csv"
    argv = ["run", str(six_bar), "--program", str(workspace / "still.py"), "--headless"]
    assert main([*argv, "--seconds", "1", "--record", str(log)]) == 0
    practice_field(workspace / "field.yaml")
    with serving(workspace) as client:
        alone = client.post("/api/replay", json={"log": "six.csv"})
        assert alone.status_code == 200, alone.text
        replay = alone.json()
        robot = replay["tape"]["scene"]["robot"]
        assert robot["footprint"] == [18.0, 18.0] and robot["wheels"] == robot["sensors"] == []
        mechanisms = [m["name"] for m in robot["mechanisms"]]
        assert mechanisms == ["lift", "front_intake", "claw", "claw_rollers"]  # as the log has them
        assert replay["tape"]["scene"]["command"] == "vexsim plot six.csv --out six.png"
        assert len(replay["tape"]["samples"]) == 20 and replay["telemetry"]["columns"]["lift_deg"]
        on_field = client.post("/api/replay", json={"log": "six.csv", "field": "field.yaml"})
        assert {o["name"] for o in on_field.json()["tape"]["scene"]["field"]["obstacles"]} == {
            "barrier", "red goal", "blue goal",
        }  # fmt: skip
        # drawn with its robot: the same plots, the same path
        shutil.copy(six_bar, workspace / "robot.yaml")
        drawn = client.post("/api/replay", json={"log": "six.csv", "robot": "robot.yaml"}).json()
        assert drawn["telemetry"] == replay["telemetry"]
        assert [s["pose"] for s in drawn["tape"]["samples"]] == [
            s["pose"] for s in replay["tape"]["samples"]
        ]
        assert drawn["tape"]["scene"]["command"] == "vexsim replay robot.yaml six.csv"
        # a field that isn't one, or isn't the workspace's, says why
        (workspace / "bad.yaml").write_text("version: 1\nsize_in: oops\n", encoding="utf-8")
        refused = client.post("/api/replay", json={"log": "six.csv", "field": "bad.yaml"})
        assert refused.status_code == 422 and refused.json()["error"] == (
            "bad.yaml: invalid field config"
        )
        outside = client.post("/api/replay", json={"log": "six.csv", "field": "../f.yaml"})
        assert outside.status_code == 422


def test_a_mechanism_whose_name_starts_with_motor_plays_and_plots(tmp_path):
    """A mechanism's angle is a column of its own (``<name>_deg``), whatever its name, and a
    motor's columns are ``motor<port>_...``: a mechanism called motor_arm is played and plotted
    as any other, with no robot picked or with its robot, and ``vexsim plot`` draws it."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    six_bar = (ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml").read_text(encoding="utf-8")
    robot = workspace / "robot.yaml"
    robot.write_text(six_bar.replace("\n  lift: {", "\n  motor_arm: {"), encoding="utf-8")
    log = workspace / "arm.csv"
    argv = ["run", str(robot), "--program", str(workspace / "still.py"), "--headless"]
    assert main([*argv, "--seconds", "1", "--record", str(log)]) == 0
    assert main(["plot", str(log), "--out", str(tmp_path / "arm.png")]) == 0
    with serving(workspace) as client:
        for picked in ({}, {"robot": "robot.yaml"}):
            answer = client.post("/api/replay", json={"log": "arm.csv", **picked})
            assert answer.status_code == 200, answer.text
            replay = answer.json()
            names = [m["name"] for m in replay["tape"]["scene"]["robot"]["mechanisms"]]
            assert names == ["motor_arm", "front_intake", "claw", "claw_rollers"]
            assert replay["telemetry"]["columns"]["motor_arm_deg"]


CHANGING_FIELD = """\
version: 1
elements:
  - {type: obstacle, name: pin, shape: circle, pos_in: [24, 24], diameter_in: 4, solid: false,
     changes: true, height_in: 3}
  - {type: obstacle, name: pin, shape: polygon, pos_in: [24, 24], points_in: [[1, 0], [0, 1],
     [-1, 0], [0, -1]], solid: false, changes: true, bottom_in: 3, height_in: 9}
  - {type: obstacle, name: base post, shape: circle, pos_in: [-24, 24], diameter_in: 1.5,
     solid: false, changes: true, present: false}
  - {type: obstacle, name: stack, shape: rect, pos_in: [0, 60], size_in: [10, 3]}
"""  # (a pin the code picks up, of two parts; a base it scores, its post put on it then)
TAKES_THEM = """\
from vexsim.api import delay


def autonomous(bot):
    yield delay(200)
    bot._sim.arena.set_present("pin", False)  # (as vexsim::set_element("pin", false) does)
    yield delay(200)
    bot._sim.arena.set_present("base post", True)
    yield delay(200)
"""


def test_the_page_is_told_which_elements_the_code_takes_off_the_field(tmp_path):
    """Robot code takes an element off the field or puts one on it (vexsim::set_element, for a
    field element marked ``changes: true``): the physics and the sensors go by it, and so does
    the drawing now, live and in the recording. The scene has the elements off the field as the
    run starts (``off_field``), and each frame says which are off it then, each name once
    however many parts it has; a field whose elements don't change says nothing of it."""
    from vexsim.ui.protocol import SceneMessage, Tape

    workspace = tour_workspace(tmp_path)
    (workspace / "field.yaml").write_text(CHANGING_FIELD, encoding="utf-8")
    (workspace / "takes.py").write_text(TAKES_THEM, encoding="utf-8")
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    spec = RunSpec(robot="robot.yaml", program="takes.py", field="field.yaml", start=(0, -36, 90))
    heard = run_to_the_end(workspace, spec)
    scene = SceneMessage.model_validate(heard.of("scene")[0])
    assert [o.name for o in scene.field.obstacles] == ["pin", "pin", "stack"]
    assert [(o.shape, o.bottom, o.height) for o in scene.field.obstacles[:2]] == [
        ("circle", 0, 3),
        ("polygon", 3, 9),
    ]
    assert [o.name for o in scene.field.off_field] == ["base post"]
    frames = heard.of("frame")
    assert frames[0]["off_field"] == ["base post"] and frames[-1]["off_field"] == ["pin"]
    # the recording: when each changed (autonomous starts at 2 s, after initialize)
    record = heard.of("recorded")[0]["run"]
    tape = Tape.model_validate(runs.read_tape(runs.runs_root(workspace), record["id"]))
    changes, last = [], None
    for sample in tape.samples:
        if sample.off_field != last:
            changes.append((sample.t, sample.off_field))
            last = sample.off_field
    began = next(sample.t for sample in tape.samples if sample.phase == "autonomous")
    assert [(round(t - began, 2), off) for t, off in changes[1:]] == [
        (0.2, ["pin", "base post"]),
        (0.4, ["pin"]),
    ]
    assert changes[0][1] == ["base post"]
    # the tour's field changes nothing: its frames say nothing of it
    tour = run_to_the_end(workspace, RunSpec(robot="robot.yaml", program="still.py"))
    assert all("off_field" not in frame for frame in tour.of("frame"))
    assert "off_field" not in tour.of("scene")[0]["field"]


SAYS_USE = """\
from vexsim.api import delay


def autonomous(bot):
    yield delay(200)
    bot.sensor_use({13: "used"})  # (as vexsim::sensor_use({{13, "used"}}) does)
    yield delay(200)
    bot.sensor_use({13: "obstacle", 5: "out of range", 0: "used", 12: ""})
    yield delay(200)
    bot.sensor_use({})  # its localizer stopped
    yield delay(200)
"""  # (the robot's distance sensor is on port 13)


def test_the_page_is_told_which_distance_sensors_the_codes_localizer_used(tmp_path):
    """Robot code says, after each update of its localizer, which distance sensors' readings it
    used, and in a word why it left the others out (vexsim::sensor_use, bot.sensor_use): from
    then on each frame says so, live and in the recording, for the page to draw the beams left
    out faint and its readings to say why. A space in a word becomes an underscore, no word is
    "unused", and a port that isn't one is left out. Code that never says has frames that say
    nothing of it, as recordings made before have."""
    from vexsim.ui.protocol import FrameMessage, Tape

    workspace = tour_workspace(tmp_path)
    (workspace / "says.py").write_text(SAYS_USE, encoding="utf-8")
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    heard = run_to_the_end(workspace, RunSpec(robot="robot.yaml", program="says.py"))
    frames = heard.of("frame")
    assert "sensor_use" not in frames[0] and frames[-1]["sensor_use"] == {}
    FrameMessage.model_validate(frames[-1])
    # the recording: when each changed (autonomous starts at 2 s, after initialize)
    record = heard.of("recorded")[0]["run"]
    kept = runs.read_tape(runs.runs_root(workspace), record["id"])
    assert "sensor_use" not in kept["samples"][0]
    tape = Tape.model_validate(kept)
    changes, last = [], None
    for sample in tape.samples:
        if sample.sensor_use != last:
            changes.append((sample.t, sample.sensor_use))
            last = sample.sensor_use
    began = next(sample.t for sample in tape.samples if sample.phase == "autonomous")
    assert [(round(t - began, 2), use) for t, use in changes] == [
        (0.2, {"13": "used"}),
        (0.4, {"5": "out_of_range", "12": "unused", "13": "obstacle"}),
        (0.6, {}),
    ]
    # code that says nothing of it: its frames say nothing either
    still = run_to_the_end(workspace, RunSpec(robot="robot.yaml", program="still.py"))
    assert all("sensor_use" not in frame for frame in still.of("frame"))


def test_a_run_whose_codes_pose_isnt_a_number_goes_on_and_is_recorded(tmp_path, build, capsys):
    """A program run on a robot without the IMU it reads: its heading is infinite. The app's run
    ended there, its process gone and nothing recorded, where ``vexsim run`` went on."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    shutil.copy(ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml", workspace / "robot.yaml")
    project = ROOT / "examples" / "pros_projects" / "minimal_pros4"
    spec = RunSpec(robot="robot.yaml", program=str(project))
    program = str(build(project).executable)
    heard = run_to_the_end(workspace, spec, executable=program, seconds=2.5)
    [record] = [event["run"] for event in heard.of("recorded")]
    assert (record["ended"], record["duration"]) == ("finished", 2.5)
    assert record["pose_error"] is None  # (nothing to measure)
    root = runs.runs_root(workspace)
    assert [run.id for run in runs.list_runs(root)] == [record["id"]]
    samples = runs.read_tape(root, record["id"])["samples"]
    assert samples[-1]["t"] == 2.5 and samples[-1]["estimate"] is None
    said = [line for line in runs.read_console(root, record["id"]) if "isn't a number" in line]
    assert len(said) == 1 and "the code's own pose isn't a number (x " in said[0]

    # a log of `vexsim run --record` from before has the infinity itself
    from vexsim.config import load_field, load_robot
    from vexsim.runtime.recorder import Log
    from vexsim.viz.viewer import ReplaySource

    with gzip.open(runs.telemetry_path(root, record["id"]), "rt", encoding="utf-8") as f:
        lines = f.read().splitlines()
    at = lines[0].split(",").index("est_x_in")
    rows = [line.split(",") for line in lines]
    old = [rows[0], *([*r[:at], "0.0000", "0.0000", "inf", *r[at + 3 :]] for r in rows[1:])]
    log = tmp_path / "old.csv"
    log.write_text("\n".join(",".join(row) for row in old) + "\n", encoding="utf-8")
    robot = load_robot(workspace / "robot.yaml")
    tape = runs.replay_of(log, robot, load_field(None), "robot.yaml")["tape"]
    assert {sample["estimate"] is None for sample in tape["samples"]} == {True}
    assert ReplaySource(robot, Log.read(log)).snapshot().est_pose is None


def test_a_run_starts_on_a_battery_as_charged_as_asked(tmp_path, capsys):
    """Under More, *Battery charge (%)*: a run spec's ``battery_soc``, as ``vexsim run
    --battery PERCENT`` sets it, given to the simulation (a battery run down gives the motors
    less voltage), kept with a saved run, and in the run's command. Full unless it's said."""
    from vexsim.app.runspec import RunError, check, program_factory, simulation_factory

    def parsed(*more: str) -> RunSpec:
        return RunSpec.from_args(build_parser().parse_args(["run", "robot.yaml", *more]))

    assert parsed().battery_soc == 1.0 and "--battery" not in RunSpec(robot="r").to_args()
    spec = parsed("--battery", "60")
    assert spec.battery_soc == 0.6 and spec.command_line() == "vexsim run robot.yaml --battery 60"
    assert RunSpec.from_args(build_parser().parse_args(spec.to_args())) == spec
    for wrong in ("120", "-5"):
        with pytest.raises(RunError, match="--battery is a charge in percent, 0 to 100"):
            parsed("--battery", wrong)

    workspace = tour_workspace(tmp_path)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    spec = RunSpec(robot="robot.yaml", program="still.py", battery_soc=0.6)
    prepared = check(spec, workspace)
    make, mode = program_factory(prepared)
    sim = simulation_factory(prepared, make, mode, echo=None)()
    full = simulation_factory(check(spec.model_copy(update={"battery_soc": 1.0}), workspace),
                              make, mode, echo=None)()  # fmt: skip
    assert sim.robot.power.battery.soc == 0.6
    assert sim.robot.power.battery.open_circuit_voltage() < (
        full.robot.power.battery.open_circuit_voltage()
    )
    # the app's run: its frames, its record and its command
    heard = run_to_the_end(workspace, spec)
    assert heard.of("frame")[0]["battery"][1] == pytest.approx(0.6, abs=1e-3)
    record = heard.of("recorded")[0]["run"]
    assert record["spec"]["battery_soc"] == 0.6
    assert record["command"] == "vexsim run robot.yaml --program still.py --battery 60"
