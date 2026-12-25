"""Phase 27.6: the Analyze page as the commands are. ``vexsim mcl-stats`` as a job, over the
workspace's MCL logs and those a recorded run's code wrote to its SD card, with the numbers the
command writes; and the results of the other analyses, from which the page builds the CSVs the
commands print: every sample, to the digits they write."""

import csv
import gzip
import io
import json
import math
import os
import shutil
from decimal import ROUND_HALF_UP, Decimal

import pytest

from tests.conftest import ROOT
from tests.test_mcltruth import STARTED, mcl_log, telemetry
from tests.test_pages import finished
from tests.test_runfiles import RUN, recorded, serving
from vexsim.app import analyze
from vexsim.app.jsonsafe import dumps, finite
from vexsim.cli import main
from vexsim.ui.protocol import MclStats

MCL_LOG = "examples/logs/left40_simulated.1239e"  # a simulated 1239E run's, before 11/29
ROBOT = "examples/robots/full_omni_6m.yaml"
# what frontend/tests/analysis.test.ts reads: each analysis's result, as the page gets it, and
# the command's CSV (VEXSIM_WRITE_FIXTURES=1 writes them again)
FIXTURES = ROOT / "frontend" / "tests" / "fixtures"
KEPT = 25  # samples of the odometry kept there (all of the others')
HEADERS = ("command,", "lateral_mu,", "time_s,")  # how the commands' CSVs begin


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
        # the wall stacks' face: 60 to 72 in from the middle, as the page's field takes it
        log = {"logs": ["near_a_stack.1239e"]}
        for wrong in ({"logs": []}, log | {"stack_face": 50}, log | {"stack_face": 80}):
            refused = client.post("/api/jobs", json={"kind": "mcl_stats", **wrong})
            assert refused.status_code == 422, wrong


def test_a_runs_log_is_scored_against_where_its_robot_really_was(tmp_path, capsys):
    """A recorded run's MCL log and that run's telemetry, by the names the app gives a run's files:
    when the log's clock started, found from the two, and the job's numbers with it, which are
    `vexsim mcl-stats --truth --json`'s. Where it can't be told, the answer says why; a start with
    no telemetry, telemetry for two logs and a file outside the workspace are refused."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    folder = recorded(tmp_path / "recorded-runs")
    telemetry(tmp_path / "telemetry.csv")
    (folder / "telemetry.csv.gz").write_bytes(
        gzip.compress((tmp_path / "telemetry.csv").read_bytes())
    )
    (folder / "sd" / "mcl_log1.1239e").write_text(mcl_log(), encoding="utf-8")
    (workspace / "parked.1239e").write_text(mcl_log(moving=False), encoding="utf-8")
    telemetry(workspace / "parked.csv", moving=False)
    log = f".vexsim/runs/{RUN}/sd/mcl_log1.1239e"
    truth = f".vexsim/runs/{RUN}/telemetry.csv.gz"
    out = tmp_path / "stats.json"
    argv = ["mcl-stats", str(folder / "sd" / "mcl_log1.1239e")]
    argv += ["--truth", str(folder / "telemetry.csv.gz"), "--json", str(out)]
    assert main(argv) == 0
    written = json.loads(out.read_text(encoding="utf-8"))
    with serving(workspace) as client:

        def start(log: str, truth: str) -> dict:
            answer = client.get("/api/mclstart", params={"log": log, "truth": truth})
            assert answer.status_code == 200, answer.text
            return answer.json()

        found = start(log, truth)
        assert found["start_s"] == pytest.approx(STARTED, abs=0.0025) and found["why"] is None
        assert found["apart_in"] < 0.05 and (found["log"], found["truth"]) == (log, truth)
        asked = {"kind": "mcl_stats", "logs": [log], "truth": truth}
        for more in ({"mcl_start_s": found["start_s"]}, {}):  # (left out: found again)
            job = finished(client, asked | more)
            assert job["state"] == "succeeded", job["error"]
            assert job["result"] == written
            assert job["params"]["truth_name"] == truth
        scored = MclStats.model_validate(job["result"]).truth
        assert scored.truth_off_pct == 100 and scored.start_s == found["start_s"]

        assert "moves too little" in start("parked.1239e", "parked.csv")["why"]
        assert start(log, "parked.1239e")["why"] == "parked.1239e isn't a vexsim telemetry log"
        assert start("parked.csv", truth)["why"].startswith("parked.csv: not an MCL log")
        assert "outside the workspace" in start(log, "../telemetry.csv")["why"]
        assert start(log, f".vexsim/runs/{RUN}/none.csv")["start_s"] is None
        # a damaged log is said to be one: a gzip cut about, and a line that never ends
        data = bytearray((folder / "telemetry.csv.gz").read_bytes())
        data[40:60] = b"\xff" * 20
        (workspace / "damaged.csv.gz").write_bytes(bytes(data))
        (workspace / "long.csv").write_text("x" * 200_000 + "\n1\n", encoding="utf-8")
        for name in ("damaged.csv.gz", "long.csv"):
            assert start(log, name)["why"] == f"{name} isn't a vexsim telemetry log"
        late = finished(client, asked | {"mcl_start_s": 7})
        assert late["state"] == "failed" and "doesn't cover the MCL log" in late["error"]
        for wrong, why in (
            ({"logs": [log, "parked.1239e"]}, "one log only"),
            ({"truth": None, "mcl_start_s": 2}, "goes with the telemetry"),
            ({"truth": "../telemetry.csv"}, "outside the workspace"),
            ({"truth": "missing.csv"}, "missing.csv doesn't exist"),
        ):
            refused = client.post("/api/jobs", json=asked | wrong)
            assert refused.status_code == 422 and why in refused.json()["detail"], wrong


def test_a_robot_that_breaks_the_motor_rules_isnt_driven(tmp_path, capsys):
    """Drift and Odometry hold the robot to the motor rules picked, as --rules does, and refuse one
    that breaks them in the command's words; the rules it keeps change nothing."""
    with serving(ROOT) as client:
        for kind in ("drift", "odometry"):
            assert main([kind, str(ROOT / ROBOT), "--rules", "override"]) != 0
            printed = capsys.readouterr().out
            why = printed.split("drivetrain.gearing: ")[1].strip()
            assert why == "override R11a drive 66 W exceeds 55 W"
            job = finished(client, {"kind": kind, "robot": ROBOT, "rules": "override"})
            assert job["state"] == "failed"
            assert job["error"] == (
                f"{ROBOT} isn't a valid robot config under Override's motor rules: "
                f"drivetrain.gearing: {why}"
            )
        plain, held = (
            finished(client, {"kind": "drift", "robot": ROBOT, "seconds": 0.5} | rules)
            for rules in ({}, {"rules": "pinnacle"})
        )
        assert held["state"] == "succeeded" and held["result"] == plain["result"]
        refused = client.post("/api/jobs", json={"kind": "drift", "robot": ROBOT, "rules": "vexu"})
        assert refused.status_code == 422


# --- the other analyses: what the page's CSVs are built from -------------------------------


class Quiet:
    """A job's report, for a job's function called here: nothing to say."""

    def __call__(self, line: str) -> None:
        pass

    def progress(self, done: int, total: int) -> None:
        pass


def as_the_page_gets_it(result: dict) -> dict:
    return json.loads(dumps(finite(result)))


def printed_csv(argv: list[str], capsys) -> str:
    """What a command prints from its CSV's header on (the lines before it say what it found)."""
    assert main(argv) == 0
    lines = capsys.readouterr().out.splitlines(keepends=True)
    start = next(i for i, line in enumerate(lines) if line.startswith(HEADERS))
    return "".join(lines[start:])


def analyses(capsys) -> dict[str, tuple[dict, str]]:
    """Each analysis's result, as the page gets it, and the command's CSV for the same run: a
    blue motor at 7 speeds, a 0.3 s arc at two frictions, the aggressive drive's first samples."""
    robot = str(ROOT / ROBOT)
    motor = analyze.motor_curves({"cartridge": "blue", "points": 7}, Quiet())
    argv = ["motor-curves", "--cartridge", "blue", "--points", "7", "--csv"]
    motor_csv = printed_csv(argv, capsys)
    drift = analyze.drift({"robot": robot, "seconds": 0.3, "lateral_mu": [0.4, 0.1]}, Quiet())
    argv = ["drift", robot, "--seconds", "0.3", "--lateral-mu", "0.4,0.1", "--csv"]
    drift_csv = printed_csv(argv, capsys)
    odometry = analyze.odometry({"robot": robot, "script": "aggressive"}, Quiet())
    odometry_csv = printed_csv(["odometry", robot, "--script", "aggressive", "--csv"], capsys)
    sources = 1 + len(odometry["estimates"])  # the truth's rows, then each localizer's
    keep = ("path", "position_error_in", "heading_error_deg")
    odometry |= {
        "time_s": odometry["time_s"][:KEPT],
        "truth": odometry["truth"][:KEPT],
        "estimates": [e | {k: e[k][:KEPT] for k in keep} for e in odometry["estimates"]],
    }
    odometry_csv = "".join(odometry_csv.splitlines(keepends=True)[: 1 + KEPT * sources])
    return {
        "motor_curves": (as_the_page_gets_it(motor), motor_csv),
        "drift": (as_the_page_gets_it(drift), drift_csv),
        "odometry": (as_the_page_gets_it(odometry), odometry_csv),
    }


def near(a, b) -> bool:
    """Equal, but for a last digit a nanometre can flip: the compiled physics step and the Python
    one agree to a nanometre over a run, not to the digit."""
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(near(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return isinstance(b, list) and len(a) == len(b) and all(map(near, a, b))
    if isinstance(a, float) and isinstance(b, (int, float)):
        return math.isclose(a, b, abs_tol=0.0101)
    return a == b


def near_csv(a: str, b: str) -> bool:
    """The same CSV, each number with the same digits, but for a last one a nanometre can flip."""
    rows = [[line.split(",") for line in text.splitlines()] for text in (a, b)]
    if len(rows[0]) != len(rows[1]):
        return False
    for x, y in zip(*rows, strict=True):
        if len(x) != len(y):
            return False
        for u, v in zip(x, y, strict=True):
            digits = len(u.partition(".")[2]), len(v.partition(".")[2])
            try:
                close = math.isclose(float(u), float(v), abs_tol=1.01 * 10 ** -digits[0])
            except ValueError:
                close = False
            if u != v and (digits[0] != digits[1] or not close):
                return False
    return True


def test_the_pages_csvs_are_built_from_what_the_commands_print(capsys):
    """frontend/tests/analysis.test.ts builds each analysis's CSV from its result as the page gets
    it (``FIXTURES``), and finds the command's: these are what vexsim makes now. It compares the
    CSVs byte for byte, so their lines end in LF wherever they're checked out: .gitattributes
    keeps Git for Windows from giving them CRLF."""
    for name, (result, text) in analyses(capsys).items():
        written, csv_file = FIXTURES / f"{name}.json", FIXTURES / f"{name}.csv"
        if os.environ.get("VEXSIM_WRITE_FIXTURES"):
            FIXTURES.mkdir(exist_ok=True)
            written.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8")
            csv_file.write_text(text, encoding="utf-8", newline="")
        again = "write them again: VEXSIM_WRITE_FIXTURES=1 pytest tests/test_analysis_app.py"
        assert near(json.loads(written.read_text(encoding="utf-8")), result), f"{name}: {again}"
        assert near_csv(csv_file.read_text(encoding="utf-8"), text), f"{name}: {again}"
        assert b"\r" not in csv_file.read_bytes(), f"{csv_file.name} has CRLF: see .gitattributes"


def test_the_results_hold_every_sample_the_commands_write_to_their_digits(capsys):
    """Every sample of the longest arc and drive the page asks for (10 s; the gentle drive) is in
    its result, each number rounded as the command's CSV writes it: the page's CSV is the
    command's."""
    robot = str(ROOT / ROBOT)
    drift = analyze.drift({"robot": robot, "seconds": 10, "lateral_mu": [0.4]}, Quiet())
    rows = printed_csv(["drift", robot, "--seconds", "10", "--lateral-mu", "0.4", "--csv"], capsys)
    assert len(drift["runs"][0]["true"]) == len(rows.splitlines()) - 1 == 1000
    odometry = analyze.odometry({"robot": robot, "script": "gentle"}, Quiet())
    rows = printed_csv(["odometry", robot, "--script", "gentle", "--csv"], capsys)
    sources = 1 + len(odometry["estimates"])
    assert len(odometry["time_s"]) * sources == len(rows.splitlines()) - 1

    def rounded_to(values, digits: int) -> bool:
        flat = [v for row in values for v in (row if isinstance(row, list) else [row])]
        return all(round(v, digits) == v for v in flat)

    run = drift["runs"][0]
    assert rounded_to(run["true"], 2) and rounded_to(run["odometry"], 2)
    assert rounded_to(odometry["time_s"], 3) and rounded_to(odometry["truth"], 3)
    assert all(rounded_to(e["path"], 3) for e in odometry["estimates"])
    curve = analyze.motor_curves({"cartridge": "red"}, Quiet())["curves"][0]
    digits = {"speed_rpm": 2, "torque_nm": 4, "current_a": 4, "power_w": 3}
    assert all(rounded_to(curve[key], n) for key, n in digits.items())


def to_fixed(value: float, digits: int) -> str:
    """JavaScript's ``value.toFixed(digits)``: the nearest number with that many digits to the
    value exactly as it's stored, a tie away from zero."""
    nearest = Decimal(abs(value)).quantize(Decimal(1).scaleb(-digits), rounding=ROUND_HALF_UP)
    return f"{'-' if value < 0 else ''}{nearest:.{digits}f}"


def csv_number(value: float, digits: int) -> str:
    """A number in the page's CSVs (analysis.ts pyFixed): -0 as "-0.00", as Python writes it."""
    negative_zero = value == 0 and math.copysign(1, value) < 0
    return f"-{to_fixed(0, digits)}" if negative_zero else to_fixed(value, digits)


def table_number(value: float, digits: int) -> str:
    """A number in the page's tables (pose.ts fixed): no minus on a zero."""
    text = to_fixed(value, digits)
    return to_fixed(0, digits) if text == f"-{to_fixed(0, digits)}" else text


def page_csv(command: str, result: dict) -> str:
    """The CSV the page saves from an analysis's result (analysis.ts motorCsv, driftCsv,
    odometryCsv): each number to the digits the command's CSV has."""
    if command == "motor-curves":
        rows = [["command", "speed_rpm", "torque_nm", "current_a", "power_out_w"]]
        for c in result["curves"]:
            numbers = zip(c["speed_rpm"], c["torque_nm"], c["current_a"], c["power_w"], strict=True)
            rows += [[c["command"], *map(csv_number, row, (2, 4, 4, 3))] for row in numbers]
    elif command == "drift":
        rows = [["lateral_mu", "sample", "true_x_in", "true_y_in", "odom_x_in", "odom_y_in"]]
        for run in result["runs"]:
            for k, (true, odometry) in enumerate(zip(run["true"], run["odometry"], strict=True)):
                rows.append([run["lateral_mu"], k, *(csv_number(v, 2) for v in true + odometry)])
    else:
        rows = [["time_s", "source", "x_in", "y_in", "heading_deg"]]
        sources = [("truth", result["truth"])]
        sources += [(e["name"], e["path"]) for e in result["estimates"]]
        for k, t in enumerate(result["time_s"]):
            for name, path in sources:
                rows.append([csv_number(t, 3), name, *(csv_number(v, 3) for v in path[k])])
    out = io.StringIO()
    csv.writer(out, lineterminator="\n").writerows(rows)
    return out.getvalue()


def test_the_pages_csvs_are_the_commands_byte_for_byte(capsys):
    """Each analysis's result, written as the page writes its CSV, is the command's CSV to the
    last byte: the job rounds each number as the CSV's format does. (Rounded with np.round, the
    5.5 W motor's current 2.28394999.. A was 2.2840 on the page, where the command writes
    2.2839; the odometry's -66.7874999.. was -66.788.)"""
    robot = str(ROOT / ROBOT)
    motor = ["--cartridge", "5.5w", "--points", "61"]
    for command, params, argv in (
        ("motor-curves", {"cartridge": "5.5w", "points": 61}, motor),
        ("drift", {"robot": robot}, [robot]),  # 1.0 and 0.4 of top speed for 1.5 s; 0.4, 0.2, 0.1
        ("odometry", {"robot": robot}, [robot]),  # the aggressive drive, as configured, seed 0
    ):
        job = getattr(analyze, command.replace("-", "_"))
        result = as_the_page_gets_it(job(params, Quiet()))
        assert page_csv(command, result) == printed_csv([command, *argv, "--csv"], capsys), command


def test_the_tables_show_the_numbers_the_commands_print(capsys):
    """The drift table's ends and errors and the odometry table's errors are what `vexsim drift`
    and `vexsim odometry` print, each rounded once from the run. (Shown from the path's end,
    already rounded to 0.01 in, an arc's end at y = 1.1534 in showed as 1.1, where the command
    prints 1.2; an error of 4.1455 in, rounded to 0.001 first, showed as 4.14 for 4.15.)"""
    robot = str(ROOT / ROBOT)
    arc = {"left": 0.44, "right": -0.54, "seconds": 3.8, "lateral_mu": [0.4, 0.2]}
    drift = as_the_page_gets_it(analyze.drift({"robot": robot, **arc}, Quiet()))
    argv = ["--left", "0.44", "--right", "-0.54", "--seconds", "3.8", "--lateral-mu", "0.4,0.2"]
    assert main(["drift", robot, *argv]) == 0
    shown = [
        f"roller friction {run['lateral_mu']:g}: ends at ({table_number(run['end_in'][0], 1)}, "
        f"{table_number(run['end_in'][1], 1)}) in, drive-encoder odometry off by "
        f"{table_number(run['final_error_in'], 1)} in"
        for run in drift["runs"]
    ]
    assert shown == capsys.readouterr().out.splitlines()
    assert shown[0].startswith("roller friction 0.4: ends at (0.4, 1.2) in")

    odometry = analyze.odometry({"robot": robot, "script": "gentle"}, Quiet())
    odometry = as_the_page_gets_it(odometry)
    assert main(["odometry", robot, "--script", "gentle"]) == 0
    width = max(len(e["name"]) for e in odometry["estimates"])
    shown = [
        f"  {e['name']:<{width}}  final error {table_number(e['final_in'], 2):>6} in "
        f"{table_number(e['final_deg'], 2):>6} deg   worst {table_number(e['worst_in'], 2):>6} in"
        for e in odometry["estimates"]
    ]
    assert shown == capsys.readouterr().out.splitlines()[1:]
    assert shown[0].startswith("  drive encoders         final error   4.15 in")


# --- a new field ----------------------------------------------------------------------------


def test_a_new_field_is_made_never_over_a_file(tmp_path):
    """New field: an empty field (its walls only) or a copy of one of vexsim's example fields,
    named as asked, written where asked in the workspace and never over a file; it's listed, and
    opens in its editor with nothing to fix."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    with serving(workspace) as client:
        examples = {e["file"]: e for e in client.get("/api/fields/examples").json()}
        assert examples["v5rc_override.yaml"]["detail"] == "140.4 x 140.4 in, 356 elements"
        assert examples["v5rc_empty.yaml"]["name"] == "V5RC field (empty)"
        made = client.post("/api/fields/new", json={"path": "fields/home.yaml", "name": "Home"})
        assert made.status_code == 200 and made.json() == {"path": "fields/home.yaml"}
        text = (workspace / "fields" / "home.yaml").read_text(encoding="utf-8")
        assert "name: Home\n" in text and "size_in: [144, 144]\n" in text
        request = {"path": "fields/practice.yaml", "name": "Our practice field"}
        request["example"] = "v5rc_override.yaml"
        assert client.post("/api/fields/new", json=request).status_code == 200
        items = {i["path"]: i for i in client.get("/api/workspace").json()["items"]}
        assert items["fields/home.yaml"] | {"problem": ""} == {
            "kind": "field", "path": "fields/home.yaml", "name": "Home",
            "detail": "144 x 144 in", "problem": "", "followable": False,
        }  # fmt: skip
        assert items["fields/practice.yaml"]["name"] == "Our practice field"
        assert items["fields/practice.yaml"]["detail"] == "140.4 x 140.4 in, 356 elements"
        opened = client.get("/api/config", params={"path": "fields/home.yaml"}).json()
        assert opened["kind"] == "field" and opened["check"]["issues"] == []

        for wrong, why in (
            ({"path": "fields/home.yaml", "name": "Again"}, "home.yaml is already there"),
            ({"path": "../away.yaml", "name": "Away"}, "outside the workspace"),
            ({"path": "fields/notes.txt", "name": "Notes"}, "isn't a YAML file"),
            ({"path": "x.yaml", "name": "X", "example": "../robots/a.yaml"}, "no example field"),
        ):
            refused = client.post("/api/fields/new", json=wrong)
            assert refused.status_code == 422 and why in refused.json()["detail"]
    assert "Again" not in (workspace / "fields" / "home.yaml").read_text(encoding="utf-8")
    assert not (tmp_path / "away.yaml").exists() and not (workspace / "x.yaml").exists()


# --- a config that doesn't read as one --------------------------------------------------------


def test_a_robot_with_its_drivetrain_misspelled_is_listed_to_fix(tmp_path):
    """A robot config whose drivetrain is misspelled still has a body: a robot by the editor's
    rule (``configs.kind_of``). The workspace lists it under Unreadable configs, saying what's
    wrong, and it opens in its editor, the misspelling marked. YAML that's neither a robot nor a
    field stays unlisted."""
    workspace = tmp_path / "ws"
    workspace.mkdir()
    text = (ROOT / ROBOT).read_text(encoding="utf-8").replace("\ndrivetrain:", "\ndrivetrian:")
    (workspace / "robot.yaml").write_text(text, encoding="utf-8")
    (workspace / "workflow.yaml").write_text("on: push\njobs: {}\n", encoding="utf-8")
    with serving(workspace) as client:
        items = client.get("/api/workspace").json()["items"]
        why = "drivetrain: required key is missing (+1 more)"
        assert [(i["kind"], i["path"], i["problem"]) for i in items] == [
            ("invalid", "robot.yaml", why)
        ]
        opened = client.get("/api/config", params={"path": "robot.yaml"}).json()
        assert opened["kind"] == "robot"
        marked = {(i["location"], i["message"]) for i in opened["check"]["issues"]}
        assert ("drivetrian", "unknown key 'drivetrian' (did you mean 'drivetrain'?)") in marked
