"""Phase 27.3: a run on the page as ``vexsim run --headless`` prints it. A robot log followed from
the run bar, from where it starts; the autonomous period's line for code that reports no
motions; a run's length and its time limit; the elements the code takes off the field, live
and in its recording; the battery's charge."""

import shutil

from tests.test_runfiles import MCL_LOG, POSED, ROBOT_LOG, RUN, recorded, serving
from vexsim.app.runspec import RunSpec, log_start
from vexsim.cli import build_parser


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
