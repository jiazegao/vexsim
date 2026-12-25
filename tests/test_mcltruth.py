"""A simulated run's MCL log against where its robot really was (vexsim.mcltruth): when the log's
clock started, worked out from the pose the robot's code had in the log and in the run's telemetry,
and vexsim mcl-stats --truth with it."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from vexsim.cli import main
from vexsim.mcllog import MclLog, parse
from vexsim.mclstats import TeamMap
from vexsim.mcltruth import find_start
from vexsim.runtime.recorder import BASE_COLUMNS, Log

STARTED = 2.345  # when the made-up run's code started its log's clock


def drove(t: float, moving: bool = True) -> tuple[float, float, float]:
    """Where the robot's code had it at ``t`` seconds of the run: still for a second and a half,
    then round a curve, faster and slower. x, y (in), and radians counter-clockwise from +x."""
    s = max(0.0, t - 1.5) if moving else 0.0
    along = 14 * s + 5 * math.sin(1.7 * s)
    return -20 + 24 * math.sin(along / 24), -30 + 24 * (1 - math.cos(along / 24)), along / 24


def telemetry(path, *, seconds=9.0, moving=True, off=4.0) -> None:
    """A run's telemetry: the pose its code reported every 10 ms, and the robot really ``off``
    inches further up the field."""
    rows = [",".join(BASE_COLUMNS)]
    for k in range(int(seconds * 100) + 1):
        t = k / 100
        x, y, theta = drove(t, moving)
        pose = f"{x:.4f},{y + off:.4f},{math.degrees(theta):.4f}"
        code = f"{x:.4f},{y:.4f},{math.degrees(theta):.4f}"
        rows.append(f"{t:.4f},{'autonomous' if t >= 1 else 'initialize'},{pose},{code},0,0,12,1")
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")


def mcl_log(*, n=200, moving=True, chassis=True, astray=0.0) -> str:
    """The log its code wrote, an update every 25 ms or so: one sensor looking down the field,
    reading what the team's map has there. MCL's own estimate wanders 0.6 in from the pose the
    code reports, which only the stats line has (``chassis``: False leaves that line out, as
    older logs do)."""
    lines = []
    for i in range(n):
        t = 0.010 + 0.025 * i + 0.003 * (i % 3)
        x, y, theta = drove(STARTED + t, moving)
        x += astray
        ex, ey = x + 0.6 * math.sin(i / 9), y + 0.6 * math.cos(i / 7)
        down = [np.array([v], float) for v in (ex, ey, -math.pi / 2, 0, 0)]
        mm = round(float(TeamMap().cast(*down)[0][0]) * 25.4)
        ray = f"{mm},{ex},{ey},{-math.pi / 2}"
        lines += [ray + (",63,-1,0,0" if chassis else ""), "nan,nan", f"{t:.3f}"]
        lines.append(f"{ex},{ey},{theta}")
        vex = 90 - math.degrees(theta)
        stats = [1, 1, x, y, vex, 0, 0, 0, "nan", "nan", "nan", 0, 0, theta, 900, 0, 0, 2048]
        stats += [0.3, 0, 0, "nan", 0, "nan"]
        lines.append(",".join(map(str, stats if chassis else stats[:2])))
    return "\n".join(lines) + "\n"


@pytest.fixture
def run(tmp_path):
    telemetry(tmp_path / "telemetry.csv")
    (tmp_path / "mcl.1239e").write_text(mcl_log(), encoding="utf-8")
    return tmp_path


def test_a_logs_start_is_found_by_the_pose_the_code_had(run):
    """To the millisecond or two: 5 ms at speed is what the readings are off by."""
    rec = Log.read(run / "telemetry.csv")
    found = find_start(MclLog("a", parse(mcl_log())), rec)
    assert found.seconds == pytest.approx(STARTED, abs=0.0025)
    assert found.apart_in < 0.05 and found.updates == 200
    # an older log has MCL's estimate alone, which wanders from what the code reports
    older = find_start(MclLog("b", parse(mcl_log(chassis=False))), rec)
    assert older.seconds == pytest.approx(STARTED, abs=0.02) and 0.3 < older.apart_in < 1


def test_what_cant_be_lined_up_says_why(tmp_path):
    telemetry(tmp_path / "moves.csv")
    telemetry(tmp_path / "parked.csv", moving=False)
    telemetry(tmp_path / "short.csv", seconds=3)
    moves, parked, short = (Log.read(tmp_path / f"{n}.csv") for n in ("moves", "parked", "short"))

    def why(text: str, rec: Log) -> str:
        with pytest.raises(ValueError) as raised:
            find_start(MclLog("log", parse(text)), rec)
        return str(raised.value)

    assert why(mcl_log(moving=False), parked).startswith("the robot moves too little")
    assert "aren't of one run" in why(mcl_log(astray=-9), moves)
    assert "is longer than the telemetry (5.0 s, and 3.0 s)" in why(mcl_log(), short)
    blind = Log(moves.columns, moves.phase, moves._data.copy())
    blind._data[:, [blind._index[c] for c in ("est_x_in", "est_y_in")]] = np.nan
    assert "no pose of the robot code's" in why(mcl_log(), blind)


def test_mcl_stats_finds_the_start_and_takes_one(run, capsys):
    """--truth alone says when the log's clock started and scores from there, as --mcl-start-s
    with that time does; the JSON has the comparison the same way."""
    log, rec, out = (str(run / n) for n in ("mcl.1239e", "telemetry.csv", "stats.json"))
    assert main(["mcl-stats", log, "--truth", rec, "--json", out]) == 0
    said = capsys.readouterr().out.splitlines()
    assert said[0].startswith("The log's clock started 2.34") and "0.0" in said[0]
    assert said[1] == "Used rays off map (%) from estimate 0.00, from truth 100.00"
    truth = json.loads((run / "stats.json").read_text(encoding="utf-8"))["truth"]
    assert truth["off_pct"] == 0 and truth["truth_off_pct"] == 100 and truth["updates"] == 200
    seconds = said[0].split(" s into")[0].split()[-1]
    assert main(["mcl-stats", log, "--truth", rec, "--mcl-start-s", seconds, "--json", out]) == 0
    assert capsys.readouterr().out.splitlines()[0] == said[1]
    assert json.loads((run / "stats.json").read_text(encoding="utf-8"))["truth"] == truth

    def refused(*args: str) -> str:
        assert main(["mcl-stats", *args]) != 0
        return capsys.readouterr().out.strip()

    assert "one simulated log" in refused(log, log, "--truth", rec)
    assert "one simulated log" in refused(log, "--mcl-start-s", "2")
    late = refused(log, "--truth", rec, "--mcl-start-s", "6")
    assert late.startswith("error: the telemetry (0 to 9 s) doesn't cover the MCL log, which would")
    parked = run / "parked.csv"
    telemetry(parked, moving=False)
    (run / "still.1239e").write_text(mcl_log(moving=False), encoding="utf-8")
    told = refused(str(run / "still.1239e"), "--truth", str(parked))
    assert told.endswith("when its clock started: --mcl-start-s gives it, if you know it")
