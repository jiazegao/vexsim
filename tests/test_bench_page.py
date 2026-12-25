"""The Bench page in the app (phase 27.5): two benchmarks compared as `vexsim bench compare`
compares them, results kept from pruning, what a benchmark assumed, and the benchmarks run at a
terminal that the workspace's folders hold."""

import csv
import importlib.util
import json
import os
import shutil
import time
from pathlib import Path

import pytest

from tests.conftest import ROOT
from tests.test_bench_compare import DRIVE, FIELDS, RAN, rows
from vexsim.app import results
from vexsim.app.benchmarks import read_bench_folder, run_benchmark
from vexsim.app.jsonsafe import finite
from vexsim.bench.compare import read_run
from vexsim.bench.report import write_csv, write_settings
from vexsim.bench.runner import run_bench
from vexsim.cli import main
from vexsim.ui.protocol import BenchComparison, BenchResult, ResultAbout

TOKEN = "test-token"
S_CURVE = "docs/benchmarks/s_curve_100"  # vexsim bench examples/scenarios/s_curve.yaml --seeds 100
PURE_PURSUIT = "tracking wheels + IMU / pure pursuit"
RAMSETE = "robot code / RAMSETE"
LTV = "robot code / LTV"
ASSUMED = {
    "motor.zero_voltage": "brake_mode",
    "motor.hold_target": "command",
    "motor.voltage_cap": "none",
}
WORST = "worst_tracking_wheels_imu__pure_pursuit.csv"


@pytest.fixture(autouse=True)
def elsewhere(tmp_path, monkeypatch):
    """Results go to a temporary folder, not the repository's .vexsim."""
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))


def serve(folder: Path):
    """A test client of the app's server for ``folder``."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    app = create_app(
        folder, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    client = TestClient(app)
    client.headers["authorization"] = f"Bearer {TOKEN}"
    return client


@pytest.fixture
def client():
    with serve(ROOT) as test_client:
        yield test_client


def kept_result(*sides: list[dict], assumes: dict | None = None, **ran) -> str:
    """A benchmark the app keeps, as its job writes one (trials.csv, bench.json and
    result.json): made-up trials (``test_bench_compare.rows``), and what they ``ran`` under;
    its id."""
    store = results.results_root(ROOT, "bench")
    result_id, folder = results.new_result(store)
    with open(folder / "trials.csv", "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for side in sides:
            writer.writerows(side)
    settings = {"vexsim-bench": 1, "assumes": assumes or ASSUMED, "ambient_c": 25.0, **ran}
    (folder / "bench.json").write_text(json.dumps(settings), encoding="utf-8")
    results.write_result(folder, "bench", "Made up", f"{len(sides)} combinations", {})
    return result_id


def command_json(tmp_path: Path, *args: str) -> list[dict]:
    """What ``vexsim bench compare ARGS --json`` writes, as the server sends it (NaN: null)."""
    out = tmp_path / "compared.json"
    assert main(["bench", "compare", *args, "--json", str(out)]) == 0
    return finite(json.loads(out.read_text(encoding="utf-8")))


def as_the_page_names(compared: list[dict], folder: str) -> list[dict]:
    """The command's comparisons with ``folder`` named as the page names it. The command names
    a folder as it was given it, with the computer's own separators (docs\\benchmarks\\... on
    Windows); the page names it by its workspace path, always with "/"."""
    given = str(Path(folder))
    return [
        {**c, "a": c["a"].replace(given, folder), "b": c["b"].replace(given, folder)}
        for c in compared
    ]


# --- vexsim bench compare --------------------------------------------------------------------


def test_the_page_compares_two_combinations_of_a_benchmark_as_the_command_does(
    client, tmp_path, monkeypatch
):
    monkeypatch.chdir(ROOT)  # (the command names the folder as the page does: from the workspace)
    for trades in (False, True):
        flags = ["--trades-time"] if trades else []
        said = command_json(tmp_path, S_CURVE, "--a", RAMSETE, "--b", LTV, *flags)
        request = {
            "a": {"folder": S_CURVE},
            "a_combination": RAMSETE,
            "b_combination": LTV,
            "trades_time": trades,
        }
        answer = client.post("/api/bench/compare", json=request)
        assert answer.status_code == 200, answer.text
        assert answer.json() == as_the_page_names(said, S_CURVE)
    # (docs/benchmarking.md: LTV is sooner, and stops further from its target by its own account)
    (compared,) = [BenchComparison.model_validate(c) for c in answer.json()]
    assert compared.a == f"{RAMSETE} ({S_CURVE})" and compared.verdict == "regression"
    assert [r.name for r in compared.rules if not r.holds] == ["control error up 0.15 in at most"]
    error = compared.metrics[0]
    assert error.metric == "final_error_in" and -0.01 < error.low < error.high < 0.1
    assert (compared.success.gained, compared.success.lost) == (1, 2)
    assert compared.assumes.a == compared.assumes.b == ASSUMED


def test_the_page_compares_two_kept_results_as_the_command_does(client, tmp_path):
    before = kept_result(rows("RAMSETE"), rows("pure pursuit"))
    after = kept_result(rows("RAMSETE", final_error_in=0.3), rows("pure pursuit"))
    store = results.results_root(ROOT, "bench")
    folders = [str(results.result_dir(store, i)) for i in (before, after)]

    # each combination the two share, against itself
    both = {"a": {"result": before}, "b": {"result": after}}
    answer = client.post("/api/bench/compare", json=both)
    assert answer.status_code == 200, answer.text
    assert answer.json() == command_json(tmp_path, *folders)
    assert [c["verdict"] for c in answer.json()] == ["regression", "no regression"]
    assert answer.json()[0]["a"] == f"loc / RAMSETE ({folders[0]})"  # (outside the workspace)

    # one combination of each, named
    request = {**both, "b_combination": "loc / RAMSETE"}
    answer = client.post("/api/bench/compare", json={**request, "a_combination": "pure pursuit"})
    flags = ["--a", "pure pursuit", "--b", "loc / RAMSETE"]
    assert answer.json() == command_json(tmp_path, *folders, *flags)

    # what can't be compared says why
    def refused(request: dict) -> tuple[int, str]:
        answer = client.post("/api/bench/compare", json=request)
        return answer.status_code, str(answer.json()["detail"])

    status, why = refused({"a": {"result": before}, "a_combination": "RAMSETE"})
    assert status == 422 and why == "two combinations of one benchmark: pick A's and B's"
    status, why = refused({**request, "a_combination": "boomerang"})
    assert status == 422 and "'boomerang' names none of" in why
    other = kept_result(rows("boomerang"))
    status, why = refused({"a": {"result": before}, "b": {"result": other}})
    assert status == 422 and "share no combination" in why
    assert refused({"a": {"result": "20200101-000000-abcd"}})[0] == 404
    assert refused({"a": {"result": "../../etc"}})[0] == 404
    status, why = refused({"a": {"folder": "../elsewhere"}})
    assert status == 404 and "outside the workspace" in why
    assert refused({"a": {"folder": "docs"}})[0] == 404  # no benchmark's there
    assert refused({"a": {}})[0] == 422  # a result or a folder


def test_the_page_says_what_two_benchmarks_differ_in_or_why_they_cant_pair(client, tmp_path):
    ours, theirs, longer = (
        kept_result(rows("RAMSETE"), **{**RAN, **changed})
        for changed in (
            {},
            {"robot": {"path": "robots/tank.yaml", "digest": "bb"}},
            {"task": {**DRIVE, "distance_in": 48.0}},
        )
    )
    request = {"a": {"result": ours}, "b": {"result": theirs}}
    answer = client.post("/api/bench/compare", json=request)
    (compared,) = [BenchComparison.model_validate(c) for c in answer.json()]
    (differs,) = compared.differs
    assert (differs.what, differs.a, differs.b) == (
        "robot", "robots/clawbot.yaml", "robots/tank.yaml",
    )  # fmt: skip
    store = results.results_root(ROOT, "bench")
    folders = [str(results.result_dir(store, i)) for i in (ours, theirs)]
    assert answer.json() == command_json(tmp_path, *folders)
    refused = client.post("/api/bench/compare", json={**request, "b": {"result": longer}})
    assert refused.status_code == 422
    assert "A and B ran different tasks" in refused.json()["detail"]


# --- results kept ----------------------------------------------------------------------------


def test_a_kept_result_stays_when_the_others_are_pruned(tmp_path):
    root = tmp_path / "bench"
    made = []
    for i, title in enumerate(("first", "second", "third")):
        result_id, folder = results.new_result(root)
        about = results.write_result(folder, "bench", title, "", {})
        # each a second after the last (Python 3.11's time.time() ticks every 16 ms on Windows)
        results._write(folder, {"about": {**about, "created": 1000.0 + i}})
        made.append(result_id)
    first, second, third = made
    about = results.keep_result(root, first, True)
    assert about["kept"] is True and results.read_result(root, first)["about"]["kept"] is True
    assert results.prune(root, keep=1) == [second]  # the newest, and the kept one, stay
    assert [a["id"] for a in results.list_results(root)] == [third, first]
    results.keep_result(root, first, False)
    assert results.prune(root, keep=1) == [first]
    with pytest.raises(OSError):
        results.keep_result(root, first, True)


def test_the_server_keeps_a_result_from_pruning(client):
    result_id = kept_result(rows("RAMSETE"))
    answer = client.patch(f"/api/results/bench/{result_id}", json={"kept": True})
    assert answer.status_code == 200, answer.text
    assert ResultAbout.model_validate(answer.json()).kept is True
    (listed,) = client.get("/api/results/bench").json()
    assert listed["id"] == result_id and listed["kept"] is True
    again = client.patch(f"/api/results/bench/{result_id}", json={"kept": False}).json()
    assert again["kept"] is False
    for path in ("bench/20200101-000000-abcd", f"nope/{result_id}"):
        assert client.patch(f"/api/results/{path}", json={"kept": True}).status_code == 404


# --- what a benchmark assumed, and bench.json ------------------------------------------------


def test_a_benchmark_keeps_what_it_assumed_and_its_bench_json_without_matplotlib(
    tmp_path, monkeypatch
):
    found = importlib.util.find_spec
    monkeypatch.setattr(
        importlib.util,
        "find_spec",
        lambda name, *args: None if name == "matplotlib" else found(name, *args),
    )
    said = []

    class Report:
        def __call__(self, line):
            said.append(line)

        def progress(self, done, total):
            pass

    store = tmp_path / "bench"
    params = {
        "scenario": str(ROOT / "examples" / "scenarios" / "s_curve.yaml"),
        "root": str(ROOT),
        "results": str(store),
        "seeds": 2,
        "workers": 1,
        "localizers": ["tracking wheels + IMU"],
        "controllers": ["pure pursuit"],
        "worst_cases": False,
    }
    result_id = run_benchmark(params, Report())["id"]
    result = BenchResult.model_validate(results.read_result(store, result_id))
    assert result.assumes == ASSUMED and result.ambient_c == 25.0
    assert result.report is None and result.files == ["bench.json", "trials.csv"]
    assert 'The HTML report needs matplotlib: pip install -e ".[viz]"' in said
    # bench.json, for vexsim bench compare: the same as vexsim bench writes
    run = read_run(results.result_dir(store, result_id))
    assert run.assumes == ASSUMED and run.ambient_c == 25.0 and run.settings["seeds"] == [0, 1]


def test_a_benchmark_under_both_voltage_caps_says_their_ranking(tmp_path):
    """As ``vexsim bench`` prints it: for one the page ran, and for one run at a terminal."""

    class Report:
        def __call__(self, line):
            pass

        def progress(self, done, total):
            pass

    controllers = [f"Python at {v} V [cap={cap}]" for cap in ("none", "rated") for v in (12, 10)]
    params = {
        "scenario": str(ROOT / "examples" / "scenarios" / "straight_caps.yaml"),
        "root": str(ROOT),
        "results": str(tmp_path / "bench"),
        "seeds": 1,
        "workers": 1,
        "controllers": controllers,
        "worst_cases": False,
    }
    result_id = run_benchmark(params, Report())["id"]
    ran = BenchResult.model_validate(results.read_result(tmp_path / "bench", result_id))
    assert ran.cap_ranking.startswith("Ranking ") and "Python at 12 V" in ran.cap_ranking
    folder = results.result_dir(tmp_path / "bench", result_id)
    assert read_bench_folder(folder, tmp_path)["cap_ranking"] == ran.cap_ranking
    assert read_bench_folder(ROOT / S_CURVE, ROOT)["cap_ranking"] == ""


# --- benchmarks run at a terminal ------------------------------------------------------------


def test_a_scenarios_controllers_say_their_options(client):
    path = "examples/scenarios/s_curve.yaml"
    info = client.get(f"/api/bench/scenario?path={path}").json()
    options = {c["name"]: c["options"] for c in info["controllers"]}
    assert options["LTV on drive encoders"] == {"odometry": "drive"}
    assert options["RAMSETE"] == {"ltv": False} and options["LTV"] == options["pure pursuit"] == {}


def test_a_scenario_whose_robot_is_on_another_drive(tmp_path, workspace_on_its_own_drive):
    """On Windows no path leads there from the workspace's, which was all the page said of a
    scenario that vexsim bench runs: the robot and the field are named by their whole paths."""
    robot = (ROOT / "examples" / "robots" / "full_omni_6m.yaml").as_posix()
    field = (ROOT / "examples" / "fields" / "v5rc_empty.yaml").as_posix()
    broken = tmp_path / "robot.yaml"
    broken.write_text("name: nothing else\n", encoding="utf-8")
    project = tmp_path / "project"
    project.mkdir()
    for name, config in (("scenario", robot), ("broken", broken.as_posix())):
        data = {
            "name": "Elsewhere",
            "robot": config,
            "field": field,
            "task": {"type": "move_to_point", "x": 24, "y": 0},
            "controllers": [{"name": "there", "kind": "move_to_point"}],
        }
        (project / f"{name}.yaml").write_text(json.dumps(data), encoding="utf-8")  # (is YAML)
    with serve(project) as client:
        shown = client.get("/api/bench/scenario?path=scenario.yaml")
        assert shown.status_code == 200, shown.text
        assert (shown.json()["robot"], shown.json()["field"]) == (robot, field)
        refused = client.get("/api/bench/scenario?path=broken.yaml")
        assert refused.status_code == 422
        assert refused.json()["error"] == f"{broken.as_posix()}: invalid robot config"


def test_the_server_opens_a_benchmark_run_at_a_terminal(client):
    listed = client.get("/api/bench/folders").json()
    (s_curve,) = [f for f in listed if f["path"] == S_CURVE]
    assert s_curve["title"] == "S-curve under a mid-path shove"
    settings = json.loads((ROOT / S_CURVE / "bench.json").read_text(encoding="utf-8"))
    assert s_curve["summary"] == f"7 combinations x 100 seeds in {settings['wall_time_s']:.0f} s"

    answer = client.get(f"/api/bench/folder?path={S_CURVE}")
    assert answer.status_code == 200, answer.text
    result = BenchResult.model_validate(answer.json())
    assert result.folder == result.about.id == S_CURVE and result.about.kind == "bench"
    assert result.scenario.robot == "examples/robots/full_omni_6m.yaml"  # its scenario, read
    assert (result.seeds, result.first_seed, len(result.rows)) == (100, 0, 700)
    # summed up as vexsim bench sums them (README: 77%, 7%, 76%, 65%, 77%, 76%, 77%)
    rates = [0.77, 0.07, 0.76, 0.65, 0.77, 0.76, 0.77]
    assert [s.success_rate for s in result.summary] == rates
    assert [(s.timeouts, s.gave_up) for s in result.summary] == [(0, 0)] * 7
    with open(ROOT / S_CURVE / "summary.csv", newline="", encoding="utf-8") as f:
        written = list(csv.DictReader(f))
    for entry, line in zip(result.summary, written, strict=True):
        mean = float(line["final_error_in_mean"])
        assert entry.stats["final_error_in"].mean == pytest.approx(mean, abs=1e-3)
    assert result.assumes == ASSUMED and result.ambient_c == 25.0
    assert result.report == "report.html" and "bench.json" in result.files
    worst = sorted(w.file for w in result.worst)
    assert worst == [name for name in result.files if name.startswith("worst_")]
    assert result.command == (
        "vexsim bench examples/scenarios/s_curve.yaml --seeds 100 --out docs/benchmarks/s_curve_100"
    )

    report = client.get(f"/api/bench/file?path={S_CURVE}/report.html")
    assert report.status_code == 200 and report.headers["content-security-policy"] == "sandbox"
    trials = client.get(f"/api/bench/file?path={S_CURVE}/trials.csv")
    assert "attachment" in trials.headers["content-disposition"]
    for path in ("pyproject.toml", f"{S_CURVE}/../../../pyproject.toml", "../outside.csv"):
        assert client.get(f"/api/bench/file?path={path}").status_code == 404
    assert client.get("/api/bench/folder?path=docs").status_code == 404
    assert client.get("/api/bench/folder?path=../elsewhere").status_code == 404

    # a worst case, on the field with its scenario's robot, named as a kept result's is
    worst = result.worst[0]
    request = {"folder": S_CURVE, "file": worst.file}
    replay = client.post("/api/bench/replay", json=request)
    assert replay.status_code == 200, replay.text
    assert replay.json()["name"] == (
        f"S-curve under a mid-path shove: the worst of {PURE_PURSUIT} (seed {worst.seed})"
    )
    unknown = client.post("/api/bench/replay", json={**request, "file": "trials.csv"})
    assert unknown.status_code == 404


def test_benchmark_folders_are_found_where_the_workspace_keeps_its_files(tmp_path):
    def bench(folder: Path, *files: str) -> None:
        folder.mkdir(parents=True)
        for name in files:
            shutil.copy(ROOT / S_CURVE / name, folder / name)

    bench(tmp_path / "bench_s_curve", "trials.csv", "bench.json", WORST)
    bench(tmp_path / ".hidden" / "bench", "trials.csv", "bench.json")  # hidden: not looked in
    bench(tmp_path / "sweep", "trials.csv")  # no bench.json: not a benchmark's
    bench(tmp_path / "app_result", "trials.csv", "bench.json")  # the app's own result
    (tmp_path / "app_result" / "result.json").write_text("{}", encoding="utf-8")
    (tmp_path / "project").mkdir()  # a PROS project's own folders aren't the workspace's
    (tmp_path / "project" / "project.pros").write_text("{}", encoding="utf-8")
    bench(tmp_path / "project" / "src" / "bench", "trials.csv", "bench.json")
    later = time.time() + 60
    os.utime(tmp_path / "bench_s_curve" / "trials.csv", (later, later))

    with serve(tmp_path) as client:
        listed = client.get("/api/bench/folders").json()
        assert [f["path"] for f in listed] == ["bench_s_curve"]
        assert listed[0]["created"] == pytest.approx(later)
        # its scenario isn't in this folder: what bench.json says of it
        answer = client.get("/api/bench/folder?path=bench_s_curve")
        result = BenchResult.model_validate(answer.json())
        assert result.scenario.name == "S-curve under a mid-path shove"
        assert result.scenario.robot == ""  # (no robot to watch its worst cases with)
        assert result.report is None and len(result.worst) == 1
        assert result.command.startswith("vexsim bench examples/scenarios/s_curve.yaml --seeds 100")
        request = {"folder": "bench_s_curve", "file": result.worst[0].file}
        unseen = client.post("/api/bench/replay", json=request)
        assert unseen.status_code == 422
        assert "its scenario isn't in this folder" in unseen.json()["error"]
        # the same trials: no change
        same = {"a": {"folder": "bench_s_curve"}, "b": {"folder": "bench_s_curve"}}
        compared = client.post("/api/bench/compare", json=same).json()
        assert [c["verdict"] for c in compared] == ["no regression"] * 7
    with pytest.raises(ValueError, match="isn't a benchmark's folder"):
        read_bench_folder(tmp_path / "sweep", tmp_path)
    # a trials.csv mangled by hand says so
    mangled = tmp_path / "bench_s_curve" / "trials.csv"
    lines = mangled.read_text(encoding="utf-8").splitlines()
    lines[1] = "seven," + lines[1].split(",", 1)[1] + ",an extra cell"
    mangled.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with serve(tmp_path) as client:
        answer = client.get("/api/bench/folder?path=bench_s_curve")
        assert answer.status_code == 422 and "can't read bench_s_curve" in answer.json()["detail"]


def test_benchmark_folders_edited_by_hand_are_listed_and_say_why_they_cant_compare(tmp_path):
    """A trials.csv with a row short of cells can't be compared, and says so; a bench.json
    whose seeds or combinations aren't lists says less of itself in the list, and the list
    is still there."""
    for name in ("short", "seeds", "neither"):
        (tmp_path / name).mkdir()
        for file in ("trials.csv", "bench.json"):
            shutil.copy(ROOT / S_CURVE / file, tmp_path / name / file)
    trials = tmp_path / "short" / "trials.csv"
    lines = trials.read_text(encoding="utf-8").splitlines()
    lines[1] = ",".join(lines[1].split(",")[:10])  # (pure pursuit's seed 0: no temperature)
    trials.write_text("\n".join(lines) + "\n", encoding="utf-8")
    settings = json.loads((ROOT / S_CURVE / "bench.json").read_text(encoding="utf-8"))
    edits = {"seeds": {"seeds": 100}, "neither": {"seeds": None, "combinations": 7}}
    for name, edited in edits.items():
        said = json.dumps({**settings, **edited})
        (tmp_path / name / "bench.json").write_text(said, encoding="utf-8")

    with serve(tmp_path) as client:
        request = {"a": {"folder": "short"}, "a_combination": PURE_PURSUIT}
        answer = client.post("/api/bench/compare", json={**request, "b_combination": LTV})
        assert answer.status_code == 422 and answer.json()["detail"]
        listed = {f["path"]: f["summary"] for f in client.get("/api/bench/folders").json()}
        elapsed = f"{settings['wall_time_s']:.0f} s"
        assert listed == {
            "short": f"7 combinations x 100 seeds in {elapsed}",
            "seeds": f"7 combinations in {elapsed}",
            "neither": f"a benchmark in {elapsed}",
        }


def link(path: Path, to: Path) -> None:
    """A link at ``path`` to the file ``to`` (the test is skipped where none can be made: on
    Windows, unless links are allowed)."""
    try:
        path.symlink_to(to)
    except OSError as exc:
        pytest.skip(f"can't make a link here: {exc}")


def test_a_benchmark_folders_files_that_link_elsewhere_arent_read(tmp_path):
    """A benchmark's files are its folder's own: a trials.csv, bench.json, worst case or other
    file that links to a file outside the workspace isn't read, listed or played, as the
    workspace's paths aren't; and the server says so rather than failing."""
    workspace, elsewhere = tmp_path / "workspace", tmp_path / "elsewhere"
    elsewhere.mkdir()
    for name in ("trials.csv", "bench.json", WORST, "summary.csv"):
        shutil.copy(ROOT / S_CURVE / name, elsewhere / name)
    for folder, linked in (("trials", "trials.csv"), ("settings", "bench.json"), ("worst", WORST)):
        (workspace / folder).mkdir(parents=True)
        for name in ("trials.csv", "bench.json", WORST):
            if name == linked:
                link(workspace / folder / name, elsewhere / name)
            else:
                shutil.copy(ROOT / S_CURVE / name, workspace / folder / name)
    link(workspace / "worst" / "summary.csv", elsewhere / "summary.csv")

    with serve(workspace) as client:
        assert [f["path"] for f in client.get("/api/bench/folders").json()] == ["worst"]
        for folder in ("trials", "settings"):
            assert client.get(f"/api/bench/folder?path={folder}").status_code == 404
            both = {"a": {"folder": folder}, "b": {"folder": "worst"}}
            assert client.post("/api/bench/compare", json=both).status_code == 404
        result = BenchResult.model_validate(client.get("/api/bench/folder?path=worst").json())
        assert result.worst == [] and result.files == ["bench.json", "trials.csv"]
        request = {"folder": "worst", "file": WORST}
        assert client.post("/api/bench/replay", json=request).status_code == 404


def test_a_benchmark_says_its_task_for_a_folder_without_its_scenario(tmp_path):
    """bench.json says what the trials were told to do, so a benchmark run at a terminal whose
    scenario isn't in the workspace still says what its final error measures: the page takes a
    task with no position to reach for a turn, and shows its heading error, and else the
    position's (a pose's heading error isn't its final error)."""
    scenario = ROOT / "examples" / "scenarios" / "pose_approach.yaml"
    bench = run_bench(scenario, [0], controllers=["boomerang 9V"], workers=1)
    folder = tmp_path / "bench_pose"
    folder.mkdir()
    write_csv(folder / "trials.csv", bench.rows)
    write_settings(folder / "bench.json", bench)
    settings = json.loads((folder / "bench.json").read_text(encoding="utf-8"))
    pose = {"type": "move_to_pose", "x": 30.0, "y": 30.0, "heading": 90.0}
    assert settings["task"] == {**pose, "tolerance_in": 2.0, "heading_tolerance_deg": 3.0}

    def task(said: dict) -> tuple[str, float | None]:
        (folder / "bench.json").write_text(json.dumps(said), encoding="utf-8")
        answer = client.get("/api/bench/folder?path=bench_pose")
        scenario = BenchResult.model_validate(answer.json()).scenario
        assert scenario.robot == ""  # (its scenario isn't in this folder)
        return scenario.task, scenario.tolerance_in

    with serve(tmp_path) as client:
        assert task(settings) == ("move to (30, 30) facing 90°, tolerance 2 in / 3°", 2.0)
        turn = {**settings, "task": {"type": "turn_to_heading", "heading": 90}}
        assert task(turn) == ("turn to 90°, tolerance 2°", None)
        # a bench.json from before it said, or one edited by hand: no task known
        assert task({k: v for k, v in settings.items() if k != "task"}) == ("", None)
        assert task({**settings, "task": {"type": "fly"}}) == ("", None)
