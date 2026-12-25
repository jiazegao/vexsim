"""25.0: the MCL review's numbers over 1239E's MCL logs (vexsim.mclstats, vexsim mcl-stats),
computed alike for a real robot's log and a simulated one's."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from tests.conftest import ROOT
from vexsim.cli import main
from vexsim.mcllog import STATS, MclLog, parse
from vexsim.mclstats import TARGETS, TeamMap, stats


def cast(x, y, degrees, pins_off=0, bases_scored=0, face=67.4):
    distance, kind = TeamMap(stack_face=face).cast(
        np.array([x], float), np.array([y], float), np.array([math.radians(degrees)]),
        np.array([pins_off]), np.array([bases_scored]),
    )  # fmt: skip
    return round(float(distance[0]), 3), TARGETS[int(kind[0])]


def test_the_map_is_the_teams_as_mcl_reads_it():
    assert cast(60, 0, 0) == (10.2, "wall")  # the right wall at 70.2
    assert cast(60, 23.5, 0) == (7.4, "stack")  # a wall stack's face, 2.8 in off the wall
    assert cast(60, 23.5, 0, face=68.0) == (8.0, "stack")  # as in the code of logs 99-110
    assert cast(60, 58, 0) == (6.5, "loader")
    assert cast(0, -10, 90) == (8.406, "pole")  # the high center base; the low one unseen
    assert cast(0, 10, 90) == (13.5, "pin")  # the pin at (0, 23.5), a 4 in cross (its arm
    # along the ray is parallel to it: no hit, as in the team's code)
    assert cast(0, 10, 90, pins_off=1 << 8) == (60.2, "wall")  # picked up: off the map
    assert cast(30, 23.5, 0) == (37.4, "stack")  # past the unscored alliance base at (47, 23.5)
    assert cast(30, 23.5, 0, bases_scored=1 << 2) == (14.5, "alliance base")
    assert cast(-30, 23.5, 180) == (14.5, "neutral base")  # every sensor sees them


MOUNT = 2.0  # each made-up sensor sits this far ahead of the pose, pointing forward


def log_text(n=40, *, step=0.5, extra_mcl=0.0) -> str:
    """A robot driving +x from (20, 10), each update about ``step`` (faster and slower by a
    third, so a delay would show), logging four sensors: one reads
    the wall right (used), one nothing, one the lift 150 mm away, one 5 in short (used).
    Nothing of the map stands between y = 10 and the wall."""
    lines = []
    xs = [20.0]
    for i in range(1, n):
        xs.append(xs[-1] + step * (1 + math.sin(i / 3) / 3))
    for i in range(n):
        x = xs[i]
        before = xs[max(i - 1, 0)]  # the rays start from the estimate before
        ox = before + MOUNT
        wall_mm = round((70.2 - ox) * 25.4)
        short_mm = round((70.2 - ox - 5) * 25.4)
        lines += [
            f"{wall_mm},{ox},10,0,63,90,0,0",
            f"9999,{ox},10,0,0,-1,0,2",
            f"150,{ox},10,0,10,11,0,2",
            f"{short_mm},{ox},10,0,40,-1,0,0",
            f"{x},10",
            f"{1.0 + 0.03 * i:.3f}",
            f"{x + extra_mcl * (i % 2)},10,0",
        ]
        moved = x - xs[max(i - 1, 0)]
        stats_line = [1.0, 1.0, x, 10, 90, 16.7, 0, 0, moved, 0, 0, 0, 0, 0,
                      "nan" if i == 7 else 900, int(i % 10 == 0), int(i == 7), 2048, 0.35, 0,
                      0, 1, 0, 4.0]  # fmt: skip
        lines.append(",".join(map(str, stats_line)))
    return "\n".join(lines) + "\n"


def test_the_numbers_over_a_log():
    found = stats([MclLog("made-up", parse(log_text()))])
    sensor, filter_ = found["pooled"]["sensor"], found["pooled"]["filter"]
    assert sensor["nothing_pct"] == 25.0 and sensor["nothing_size_minus1_pct"] == 100.0
    assert sensor["nothing_confidence_0_pct"] == 100.0
    assert sensor["close_confidence_10_pct"] == 100.0  # the lift, 150 mm away
    assert sensor["in_range_size_minus1_pct"] == pytest.approx(100 / 3, abs=0.01)
    # of 39 moves by 3 sensors in range, the lift repeats every time, and the other two once,
    # between the first two updates (their rays start from the same estimate)
    assert sensor["repeats_while_moving_pct"] == pytest.approx(100 * 41 / 117, abs=0.01)
    # where the scene changes (the wall and the short reading; not the lift), the one repeat
    # each in 38 ticks: a sample every 30.8 ms, as a 30 ms loop would see it
    assert sensor["repeats_while_changing_pct"] == pytest.approx(100 * 2 / 76, abs=0.01)
    assert sensor["sample_period_ms"] == pytest.approx(30 / (1 - 2 / 76), abs=0.05)
    assert filter_["used_per_update"] == 2.0
    assert filter_["used_off_map_pct"] == 50.0  # the reading 5 in short of the wall
    assert filter_["used_wall_short_pct"] == 50.0 and filter_["used_wall_long_pct"] == 0.0
    assert filter_["jitter_rms_in"] == 0.0 and filter_["jumps_over_1in_pct"] == 0.0
    assert filter_["lag_ms"]["median"] == 0.0  # the estimate is odometry's, no later
    assert filter_["collapses"] == 1 and filter_["particles"] == 2048
    assert filter_["resamples_per_s"] == pytest.approx(4 / 1.17, abs=0.01)
    assert filter_["period_ms"]["median"] == pytest.approx(30.0)
    assert filter_["compute_ms"] == {"median": 4.0, "max": 4.0}
    # the readings over 200 mm by confidence, as section 4.7 counts them: the wall's (63) on
    # the map, the other's (40) 5 in short; each counted once the sensor has moved half an inch
    table = found["pooled"]["confidence"]
    assert table["63 bare wall"]["within_1in_pct"] == 100.0 and table["63"]["over_3in_pct"] == 0.0
    assert table["40-62"]["over_3in_pct"] == 100.0 and table["40-62"]["median_in"] == -5.0
    assert table["20-39"]["readings"] == 0 and table["20-39"]["median_in"] is None
    assert 20 < table["63"]["readings"] == table["40-62"]["readings"] < 40
    # each reading shows the wall from the estimate before (the rays start there): a tick, 30
    # ms, behind the wheel; the short reading's confidence keeps it out
    delay = found["pooled"]["delay"]
    assert delay["sensor 0"]["ms"] == pytest.approx(30.0, abs=1.0)
    assert delay["sensor 0"]["runs"] == 1 and delay["sensor 3"]["runs"] == 0
    assert delay["all"]["ms"] == delay["sensor 0"]["ms"]
    # MCL moving its estimate an inch more than odometry every other update: jitter, jumps
    jumpy = stats([MclLog("jumpy", parse(log_text(extra_mcl=1.2)))])["pooled"]["filter"]
    assert jumpy["jitter_rms_in"] == pytest.approx(1.2) and jumpy["jumps_over_1in_pct"] == 100.0


def test_parked_repeats_count_once():
    still = stats([MclLog("still", parse(log_text(step=0.0)))])["pooled"]
    assert still["filter"]["used_per_update"] == 2.0  # used every update...
    assert still["sensor"]["repeats_while_moving_pct"] is None  # (it never moved)
    # ...but its two readings counted once: one on the map, one 5 in short
    assert still["filter"]["used_off_map_pct"] == 50.0
    assert still["confidence"]["63"]["readings"] == still["confidence"]["40-62"]["readings"] == 1


def test_a_parked_robots_wandering_estimate_counts_once_too():
    """A parked robot's estimate keeps moving a little: its readings still count once, until
    a sensor has moved more than half an inch or turned more than 2 degrees (the review's rule)."""
    text = log_text(step=0.0)
    wandering = []
    for k, line in enumerate(text.splitlines()):
        numbers = line.split(",")
        if len(numbers) == 8:  # a sensor line: wobble its ray by 0.2 in and 0.9 degrees each way
            numbers[1] = f"{float(numbers[1]) + 0.2 * math.sin(k):.3f}"
            numbers[3] = f"{math.radians(0.9) * math.cos(k):.4f}"
        wandering.append(",".join(numbers))
    pooled = stats([MclLog("wandering", parse("\n".join(wandering) + "\n"))])["pooled"]
    assert pooled["confidence"]["63"]["readings"] == 1
    assert pooled["filter"]["used_off_map_pct"] == 50.0


def stepped_log(period_ms=36.0, ticks=(25, 35), n=60) -> str:
    """A robot driving +x at 30 in/s, its loop waiting 25 ms and 35 ms by turns (the team's
    since 1862a9e), its one sensor sampling the wall every ``period_ms`` and holding it."""
    lines, t, x = [], 1.0, 0.0
    for i in range(n):
        held = math.floor(t * 1000 / period_ms) * period_ms / 1000  # the latest sample's time
        wall_mm = round((70.2 - (20 + 30 * (held - 1.0)) - MOUNT) * 25.4)
        lines += [f"{wall_mm},{20 + x + MOUNT},10,0,63,90,0,0", f"{20 + x},10", f"{t:.3f}",
                  f"{20 + x},10,0"]  # fmt: skip
        stats_line = [1.0, 1.0, 20 + x, 10, 90, 30, 0, 0, 0, 0, 0, 0, 0, 0, 900, 0, 0, 2048,
                      0.35, 0, 0, 1, 0, 4.0]  # fmt: skip
        lines.append(",".join(map(str, stats_line)))
        step = ticks[i % len(ticks)] / 1000
        t, x = t + step, x + 30 * step
    return "\n".join(lines) + "\n"


def test_the_sample_period_from_a_loop_of_two_tick_lengths():
    """Each new sample shows on one tick while the loop is quicker than the sensor, so the
    counted ticks' time over the new samples among them is the period, whatever the ticks."""
    found = stats([MclLog("stepped", parse(stepped_log()))])["pooled"]["sensor"]
    assert found["sample_period_ms"] == pytest.approx(36.0, abs=0.7)
    steady = stats([MclLog("steady", parse(stepped_log(ticks=(30,))))])["pooled"]["sensor"]
    assert steady["sample_period_ms"] == pytest.approx(36.0, abs=0.7)


def test_mcl_stats_prints_and_writes_them(tmp_path, capsys):
    (tmp_path / "mcl_log1.1239e").write_text(log_text())
    out = tmp_path / "stats.json"
    assert main(["mcl-stats", str(tmp_path / "mcl_log1.1239e"), "--json", str(out)]) == 0
    printed = capsys.readouterr().out
    assert "1 log(s), 40 updates over 1.2 s, 160 readings" in printed
    assert "used_off_map_pct             50.0" in printed
    assert "delay (ms) of each sensor's readings behind the tracking wheel:" in printed
    assert "  40-62                        readings " in printed
    assert json.loads(out.read_text())["pooled"]["filter"]["used_per_update"] == 2.0
    assert main(["mcl-stats", str(tmp_path / "nothing.1239e")]) == 1


def test_what_the_six_bar_program_on_fblib_doesnt_log_is_unknown():
    """The six-bar program on FBLib writes the team's format with NaN where FBLib doesn't
    report: the particle line, the odometry step (d_vert, d_horiz, d_theta), the set_pose()
    count and the compute time. What needs them is unknown; the rest scores as before."""
    lines = log_text().splitlines()
    for k in range(0, len(lines), 8):  # an update: 4 sensor lines, a particle, time, pose, stats
        lines[k + 4] = "nan,nan"
        stats_line = lines[k + 7].split(",")
        for name in ("d_vert", "d_horiz", "d_theta", "set_pose_count", "compute_ms"):
            stats_line[STATS.index(name)] = "nan"
        lines[k + 7] = ",".join(stats_line)
    log = MclLog("on FBLib", parse("\n".join(lines) + "\n"))
    assert len(log.updates) == 40 and not any(u.particles for u in log.updates)
    found = stats([log])["pooled"]
    filter_, sensor = found["filter"], found["sensor"]
    assert filter_["jitter_rms_in"] is None and filter_["jumps_over_1in_pct"] is None
    assert filter_["lag_ms"] == {"median": None, "windows": 0}
    assert filter_["compute_ms"] == {"median": None, "max": None}
    assert all(row["runs"] == 0 for row in found["delay"].values())
    assert filter_["used_per_update"] == 2.0 and filter_["used_off_map_pct"] == 50.0
    assert filter_["collapses"] == 1 and filter_["particles"] == 2048
    assert sensor["sample_period_ms"] == pytest.approx(30 / (1 - 2 / 76), abs=0.05)


def test_what_older_logs_dont_have_is_unknown(capsys):
    """Logs from before 11/29 (a reading and a ray a sensor, no stats line) score what they
    have: what MCL used, the confidence and the filter's stats are unknown, not zero."""
    log = MclLog.read(ROOT / "examples" / "logs" / "left40_simulated.1239e")
    found = stats([log, MclLog("made-up", parse(log_text()))])
    assert found["pooled"]["formats"] == [4, 8]
    old, new = found["each"]
    assert old["used_per_update"] is None and old["used_off_map_pct"] is None
    assert new["used_per_update"] == 2.0
    alone = stats([log])["pooled"]
    assert alone["sensor"]["nothing_pct"] > 0
    assert alone["sensor"]["nothing_confidence_0_pct"] is None
    assert alone["filter"]["resamples_per_s"] is None and alone["filter"]["collapses"] is None
    assert main(["mcl-stats", str(ROOT / "examples" / "logs" / "left40_simulated.1239e")]) == 0
    assert "nothing_confidence_0_pct     -" in capsys.readouterr().out


def test_height_check_is_opt_in_and_respects_each_beam():
    count = 6

    def distances(x, y, a):
        return TeamMap().cast(
            *(np.full(count, v) for v in (x, y, a, 0, 0)), height_sensor=np.arange(count)
        )[0]

    assert np.allclose(distances(30, 23.5, 0), [37.4, 14.5, 14.5, 14.5, 37.4, 37.4])
    assert np.allclose(distances(0, -10, math.pi / 2), [7.1945] * 4 + [8.4062925] * 2)
    assert cast(30, 23.5, 0) == (37.4, "stack")


def test_truth_scores_the_same_parked_rays_in_a_rotated_frame(tmp_path):
    from vexsim.mclstats import used_residuals
    from vexsim.runtime.recorder import BASE_COLUMNS

    sample = MclLog("still", parse(log_text(n=4, step=0)))
    # At (10,30) the sensor is at (10,32), facing north. Both returns miss by >3 in.
    truth = np.array([[0, 10, 30, 89], [2, 10, 30, 91]])
    result = used_residuals(sample, truth=truth)
    assert result == dict(updates=4, counted=2, used_per_update=2, off_pct=50, truth_off_pct=100)
    with pytest.raises(ValueError, match="span"):
        used_residuals(sample, truth=truth[::-1])
    with pytest.raises(ValueError, match="span"):
        used_residuals(sample, truth=truth + np.array([5, 0, 0, 0]))
    path = tmp_path / "mcl.1239e"
    path.write_text(log_text(n=4, step=0))
    csv = tmp_path / "truth.csv"
    csv.write_text(
        ",".join(BASE_COLUMNS)
        + "\n"
        + "".join(f"{t},opcontrol,10,30,90,0,0,0,0,0,12,1\n" for t in [2, 4])
    )
    out = tmp_path / "report.json"
    args = ["mcl-stats", str(path), "--truth", str(csv), "--json", str(out)]
    assert main(args) != 0
    assert main(args + ["--mcl-start-s", "2"]) == 0
    assert json.loads(out.read_text())["truth"] == {"start_s": 2, **result}
