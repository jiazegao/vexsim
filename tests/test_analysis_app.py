"""Phase 27.6: the Analyze page as the commands are. ``vexsim mcl-stats`` as a job, over the
workspace's MCL logs and those a recorded run's code wrote to its SD card, with the numbers the
command writes."""

import json
import shutil

import pytest

from tests.conftest import ROOT
from tests.test_pages import finished
from tests.test_runfiles import RUN, recorded, serving
from vexsim.cli import main
from vexsim.ui.protocol import MclStats

MCL_LOG = "examples/logs/left40_simulated.1239e"  # a simulated 1239E run's, before 11/29


@pytest.fixture(autouse=True)
def elsewhere(tmp_path, monkeypatch):
    """Runs and results go to a temporary folder, not the repository's .vexsim (job processes
    inherit the variables)."""
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


def stack_log(n: int = 30) -> str:
    """A robot driving +x along y = 23.5 (1239E's latest format: each sensor line with its
    confidence, size, velocity and status, and the filter's stats line), its one sensor reading
    a wall stack's face where the team's map puts it by default, 67.4 in from the middle."""
    lines = []
    for i in range(n):
        x = 30 + 0.6 * i
        ray = x + 2  # the sensor, 2 in ahead of the robot, looking along +x
        mm = round((67.4 - ray) * 25.4)
        lines += [f"{mm},{ray},23.5,0,63,-1,0,0", f"{x},23.5", f"{1 + 0.03 * i:.3f}", f"{x},23.5,0"]
        stats = [1, 1, x, 23.5, 90, 20, 0, 0, 0.6, 0, 0, 0, 0, 0, 900, 0, 0, 2048, 0.35, 0, 0, 1,
                 0, 4.0]  # fmt: skip
        lines.append(",".join(map(str, stats)))
    return "\n".join(lines) + "\n"


def test_the_mcl_statistics_are_the_commands(tmp_path):
    """The job's result is what `vexsim mcl-stats --json` writes, number for number."""
    out = tmp_path / "stats.json"
    assert main(["mcl-stats", str(ROOT / MCL_LOG), "--json", str(out)]) == 0
    written = json.loads(out.read_text(encoding="utf-8"))
    with serving(ROOT) as client:
        job = finished(client, {"kind": "mcl_stats", "logs": [MCL_LOG]})
    assert job["state"] == "succeeded", job["error"]
    assert job["result"] == written
    assert MclStats.model_validate(job["result"]).pooled.updates == 502
    assert job["title"] == "MCL statistics: left40_simulated.1239e"
    assert job["params"]["logs"] == [str(ROOT / MCL_LOG)] and job["progress"] == [1, 1]
    assert job["log"] == ["1 log(s), 502 updates over 15.0 s, 2510 readings"]


def test_a_recorded_runs_logs_are_scored_beside_the_workspaces(tmp_path, monkeypatch):
    """A run's MCL log, by the name the app gives it (.vexsim/runs/<id>/sd/...), wherever the
    runs are kept, scores beside the workspace's own; the wall stacks' face moves as the
    command's --stack-face moves it. Nothing outside the workspace or a run is read."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    (workspace / "near_a_stack.1239e").write_text(stack_log(), encoding="utf-8")
    (workspace / "notes.txt").write_text("not a log\n", encoding="utf-8")
    card = recorded(tmp_path / "recorded-runs") / "sd"
    shutil.copy(ROOT / MCL_LOG, card / "mcl_log1.1239e")
    run_log = f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
    with serving(workspace) as client:
        job = finished(client, {"kind": "mcl_stats", "logs": [run_log, "near_a_stack.1239e"]})
        assert job["state"] == "succeeded", job["error"]
        found = MclStats.model_validate(job["result"])
        assert [e.log for e in found.each] == ["mcl_log1.1239e", "near_a_stack.1239e"]
        assert found.pooled.formats == [4, 8] and found.logs == 2
        # read off the stack's face where the map has it, then where the code of logs 99-110
        # had it, 0.6 in further out
        assert found.pooled.confidence["63"].median_in == pytest.approx(0.0, abs=0.03)
        moved = {"kind": "mcl_stats", "logs": ["near_a_stack.1239e"], "stack_face": 68.0}
        job = finished(client, moved)
        assert MclStats.model_validate(job["result"]).pooled.confidence[
            "63"
        ].median_in == pytest.approx(-0.6, abs=0.03)

        failed = finished(client, {"kind": "mcl_stats", "logs": ["notes.txt"]})
        assert failed["state"] == "failed"
        assert failed["error"] == "notes.txt: not an MCL log: no update in it reads"
        for logs, why in (
            (["../outside.1239e"], "outside the workspace"),
            (["missing.1239e"], "missing.1239e doesn't exist"),
            ([f".vexsim/runs/{RUN}/../../../../x.1239e"], "outside the workspace"),
        ):
            refused = client.post("/api/jobs", json={"kind": "mcl_stats", "logs": logs})
            assert refused.status_code == 422 and why in refused.json()["detail"]
        for wrong in ({"logs": []}, {"logs": ["near_a_stack.1239e"], "stack_face": 80}):
            refused = client.post("/api/jobs", json={"kind": "mcl_stats", **wrong})
            assert refused.status_code == 422
