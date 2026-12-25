"""A run's CPU time and its motors' heat, as the app asks for them and as ``vexsim run`` does
(``--cpu``, ``--motor-temp``): in its spec, its command and its record; the costs it leaves, to
charge another run with; and what a run says it was told, apart from what it assumes."""

import json
import shutil

import pytest

from tests.conftest import EXAMPLE_ROBOT, ROOT
from tests.test_runfiles import STILL, recorded, run_in_the_app, serving
from tests.test_runview import run_to_the_end
from tests.test_ui import tour_workspace
from vexsim.app import results, runs
from vexsim.app.launch import RunConfiguration, read_configurations, write_configurations
from vexsim.app.runspec import (
    Cpu,
    RunError,
    RunSpec,
    check,
    program_factory,
    simulation_factory,
)
from vexsim.app.settings import asking
from vexsim.app.workspace import Workspace
from vexsim.bridge import cpu
from vexsim.cli import build_parser, main
from vexsim.ui.protocol import SweepResult

MINIMAL = ROOT / "examples" / "pros_projects" / "minimal_pros4"


@pytest.fixture(autouse=True)
def told_where(monkeypatch):
    """A worker or job process still going after 15 s prints where it is (test_ui.py's)."""
    monkeypatch.setenv("VEXSIM_CHILD_DUMP_S", "15")


def parsed(*more: str) -> RunSpec:
    return RunSpec.from_args(build_parser().parse_args(["run", "robot.yaml", *more]))


@pytest.fixture(scope="module")
def measured(build, tmp_path_factory):
    """A workspace with a robot and a small PROS project, the project's executable, and the
    record of a run of it in the app that measured its code's time."""
    patch = pytest.MonkeyPatch()
    patch.setenv("VEXSIM_CHILD_DUMP_S", "15")
    patch.delenv("VEXSIM_RUNS_DIR", raising=False)  # (the workspace's own .vexsim/runs)
    workspace = tmp_path_factory.mktemp("measured")
    shutil.copytree(MINIMAL, workspace / "minimal", ignore=shutil.ignore_patterns("bin", ".d"))
    shutil.copy(EXAMPLE_ROBOT, workspace / "robot.yaml")
    executable = build(workspace / "minimal").executable
    spec = RunSpec(robot="robot.yaml", program="minimal", cpu=Cpu(mode="measure"))
    run = run_in_the_app(workspace, executable, spec)
    patch.undo()
    return workspace, executable, run


# --- the spec ------------------------------------------------------------------------------------


def test_a_runs_spec_has_its_commands_cpu_options():
    """Under More, *Brain CPU*: what ``--cpu``, ``--cpu-costs``, ``--cpu-session`` and
    ``--cpu-factor`` say, in the run's spec, and in the command it's shown as."""
    assert parsed().cpu is None and "--cpu" not in RunSpec(robot="r").to_args()
    asked = parsed("--cpu", "measure", "--cpu-session", "sessions/a")
    assert asked.cpu == Cpu(mode="measure", session="sessions/a")
    charged = parsed("--cpu", "charge", "--cpu-costs", "cpu.json", "--cpu-factor", "35")
    assert charged.cpu == Cpu(mode="charge", costs="cpu.json", factor=35)
    assert charged.command_line() == (
        "vexsim run robot.yaml --cpu charge --cpu-costs cpu.json --cpu-factor 35"
    )
    for spec in (asked, charged, parsed("--cpu", "measure")):
        assert RunSpec.from_args(build_parser().parse_args(spec.to_args())) == spec
    for wrong, why in (
        (["--cpu-factor", "30"], "select --cpu measure or --cpu charge first"),
        (["--cpu-out", "out.json"], "select --cpu measure or --cpu charge first"),
        (["--cpu", "charge"], "requires --cpu-costs"),
        (["--cpu", "measure", "--cpu-factor", "-1"], "CPU factor must be finite and positive"),
        (["--cpu", "measure", "--cpu-factor", "9", "--cpu-session", "s"], "with a session or"),
    ):
        with pytest.raises(RunError, match=why):
            parsed(*wrong)
    # only a PROS project's code can be timed, and a recording has to be there
    with pytest.raises(RunError, match="CPU profiling requires a PROS program"):
        check(RunSpec(robot=str(EXAMPLE_ROBOT), cpu=Cpu(mode="measure")))
    gone = RunSpec(robot=str(EXAMPLE_ROBOT), program=str(MINIMAL),
                   cpu=Cpu(mode="charge", costs="gone.json"))  # fmt: skip
    with pytest.raises(RunError, match=r"^CPU costs not found: gone\.json$"):
        check(gone, ROOT)
    # the program is asked which settings it reads as it starts, whatever its time costs
    assert asking(gone).cpu is None


def test_a_saved_run_keeps_its_cpu_choice_and_its_motors_heat(tmp_path):
    saved = RunConfiguration(
        name="Late in the day", robot="robot.yaml", program="project", motor_temp_c=45.0,
        cpu=Cpu(mode="charge", costs="cpu.json", factor=35.0),
    )  # fmt: skip
    text = write_configurations(tmp_path, [saved]).read_text(encoding="utf-8")
    assert "    motor_temp_c: 45\n" in text
    assert "    cpu: {mode: charge, costs: cpu.json, factor: 35}\n" in text
    assert read_configurations(tmp_path) == [saved]


# --- a run that's measured, and one that's charged ------------------------------------------------


def test_a_measured_run_leaves_its_codes_costs_to_charge_another_with(measured, tmp_path):
    workspace, executable, run = measured
    root = runs.runs_root(workspace)
    assert run["cpu_costs"] is True and run["spec"]["cpu"]["mode"] == "measure"
    assert run["command"] == "vexsim run robot.yaml --program minimal --cpu measure"
    (file,) = runs.list_files(root, run["id"])
    assert (file["name"], file["kind"], file["plays"]) == ("cpu.json", "cpucosts", False)
    assert file["detail"] == "CPU costs of minimal" and file["path"].endswith("/cpu.json")
    table = cpu.read_table(root / run["id"] / "cpu.json")  # (as --cpu-out writes it)
    assert table["made_from"]["program"] == "minimal"
    kept = runs.read_motions(root, run["id"])["cpu"]
    assert kept["mode"] == "measure" and "costs" not in kept

    costs = Cpu(mode="charge", costs=file["path"], factor=50)
    charged = run_in_the_app(
        workspace, executable, RunSpec(robot="robot.yaml", program="minimal", cpu=costs)
    )
    kept = runs.read_motions(root, charged["id"])["cpu"]
    assert (kept["mode"], kept["factor"]) == ("charge", 50)
    assert charged["command"].endswith(f"--cpu charge --cpu-costs {file['path']} --cpu-factor 50")
    # its own profile downloads too, but has nothing to charge: its costs are the other's
    assert charged["cpu_costs"] is False
    (own,) = runs.list_files(root, charged["id"])
    assert (own["name"], own["kind"], own["detail"]) == ("cpu.json", "other", "")


def test_the_costs_a_run_is_charged_are_the_workspaces_and_its_own_programs(
    measured, tmp_path, monkeypatch
):
    """The page names the costs: a file of the workspace, or a recorded run's by the name the app
    gives it, wherever the runs are. Nothing outside is read, and another program's are refused."""
    workspace, executable, run = measured
    source = runs.runs_root(workspace) / run["id"] / "cpu.json"
    elsewhere = tmp_path / "recorded-runs"
    shutil.copy(source, recorded(elsewhere, run["id"]) / "cpu.json")
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    shutil.copy(source, tmp_path / "outside.json")
    other = json.loads(source.read_text(encoding="utf-8"))
    other["made_from"].update(program="another", build="0")
    (workspace / "other.json").write_text(json.dumps(other), encoding="utf-8")

    with serving(workspace) as client:

        def start(costs: str | None = None, **more) -> tuple[int, dict]:
            choice = {"mode": "charge", "costs": costs} if costs else {"mode": "measure"}
            spec = {"robot": "robot.yaml", "program": "minimal", "cpu": {**choice, **more}}
            answer = client.post("/api/sessions", json={"spec": spec})
            return answer.status_code, answer.json()

        for outside in ("../recorded-runs/x.json", str(tmp_path / "outside.json")):
            status, problem = start(outside)
            assert status == 422 and "outside" in problem["error"], problem
        assert start("gone.json")[1]["error"] == "CPU costs not found: gone.json"
        gone = f".vexsim/runs/{run['id']}/gone.json"
        assert start(gone)[1]["error"] == f"CPU costs not found: {gone}"
        assert "isn't a CPU JSON file" in start("robot.yaml")[1]["error"]
        assert "no complete, enabled CPU test" in start(session="minimal")[1]["error"]
        assert "outside" in start(session="../sessions")[1]["error"]
        assert start(None, factor=-1)[0] == 422
        for job in ({"kind": "bench", "scenario": "s.yaml"},
                    {"kind": "sweep", "sweep": {"name": "x", "runs": ["y"]}}):  # fmt: skip
            asked = {"mode": "charge", "costs": "../recorded-runs/x.json"}
            refused = client.post("/api/jobs", json={**job, "cpu": asked})
            assert refused.status_code == 422 and "outside" in refused.json()["detail"]

    named = f".vexsim/runs/{run['id']}/cpu.json"
    spec = RunSpec(robot="robot.yaml", program="minimal", cpu=Cpu(mode="charge", costs=named))
    assert check(spec, workspace).cpu["made_from"]["program"] == "minimal"
    spec = spec.model_copy(update={"cpu": Cpu(mode="charge", costs="other.json")})
    make, _ = program_factory(check(spec, workspace), executable)
    with pytest.raises(Exception, match=r"other\.json was recorded from another, and this is min"):
        simulation_factory(check(spec, workspace), make, "autonomous", echo=None)()


def test_the_workspace_lists_a_runs_costs_and_no_other_json(measured, tmp_path):
    workspace, _, run = measured
    source = runs.runs_root(workspace) / run["id"] / "cpu.json"
    text = source.read_text(encoding="utf-8")
    (tmp_path / "cpu.json").write_text(text, encoding="utf-8")
    profile = json.loads(text)
    # a run that was charged, one from before a recording said its program, a benchmark's (of many
    # runs), and JSON that's something else: a run can't be charged with those
    charged = {**profile, "mode": "charge"}
    old = {k: v for k, v in profile.items() if k != "made_from"}
    many = {"mode": "measure", "source": "", "points": [{}], "trials": [{"profile": profile}]}
    for name, data in (("charged", charged), ("old", old), ("many", many), ("other", {"a": 1})):
        (tmp_path / f"{name}.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    (tmp_path / "cut.json").write_text(text[: text.index('"made_from"') + 20], encoding="utf-8")
    found = [(item.kind, item.path, item.detail) for item in Workspace(tmp_path).scan()]
    assert found == [("cpucosts", "cpu.json", "CPU costs of minimal")]


def test_a_sweeps_trials_run_again_as_they_ran_charged_or_measured(
    measured, in_cache, tmp_path, monkeypatch
):
    """A trial watched on the field is the spec its row has: a charged sweep's says so. A saved
    run's own choice is kept where the sweep asks nothing, and the sweep's wins where it does."""
    from vexsim.app.sweeps import run_sweep
    from vexsim.bridge.cpu import ADVICE, summary_lines

    workspace, _, run = measured
    monkeypatch.delenv("VEXSIM_RUNS_DIR", raising=False)
    costs = f".vexsim/runs/{run['id']}/cpu.json"
    write_configurations(
        workspace,
        [
            RunConfiguration(name="Plain", robot="robot.yaml", program="minimal"),
            RunConfiguration(name="Measured", robot="robot.yaml", program="minimal",
                             cpu=Cpu(mode="measure")),
            RunConfiguration(name="Charged", robot="robot.yaml", program="minimal",
                             cpu=Cpu(mode="charge", costs=costs, factor=50)),
            RunConfiguration(name="Before", robot="robot.yaml", program="minimal",
                             env={"VEXSIM_CPU": "measure"}),
            RunConfiguration(name="Python", robot="robot.yaml", program="still.py"),
        ],
    )  # fmt: skip
    (workspace / "still.py").write_text(STILL, encoding="utf-8")

    class Told(list):
        progress = item = staticmethod(lambda *_: None)
        stopping = None

        def __call__(self, line):
            self.append(line)

    def sweep(*names, **params):
        store = tmp_path / f"sweeps{len(list(tmp_path.iterdir()))}"
        asked = {"name": "It", "runs": list(names), "seeds": 1, "max_seconds": 0.2}
        with in_cache():
            done = run_sweep(
                {"sweep": asked, "root": str(workspace), "results": str(store), "workers": 1,
                 **params},
                Told(),
            )  # fmt: skip
        return SweepResult.model_validate(results.read_result(store, done["id"]))

    charge = {"mode": "charge", "costs": costs, "factor": 30}
    result = sweep("Plain", "Measured", "Python", cpu=charge)
    assert [t.spec.cpu for t in result.trials] == [Cpu(**charge), Cpu(**charge), None]
    assert not any(t.error for t in result.trials)
    assert result.cpu.mode == "charge" and result.cpu.factor == 30
    assert {p.run for p in result.cpu.points} == {"Plain", "Measured"}
    result = sweep("Plain", "Measured", cpu_limits={"budget": 5})
    assert [t.spec.cpu for t in result.trials] == [None, Cpu(mode="measure")]
    assert result.cpu.mode == "measure" and result.cpu.budget == 5
    # nothing counted, whatever they were saved with, in the environment too (as it once was)
    result = sweep("Measured", "Charged", "Before", cpu="off")
    assert [(t.spec.cpu, t.spec.env, t.error) for t in result.trials] == [(None, {}, None)] * 3
    assert result.cpu is None and "cpu.json" not in result.files
    # (the plain one's code wasn't timed: that isn't a trial without a result)
    result = sweep("Plain", "Measured", cpu_limits={"budget": 5})
    assert [(p.run, p.asked) for p in result.cpu.points] == [("Measured", 1)]
    # two saved runs that ask for different things: what each comes to under its own heading
    for first, then in (("Measured", "Charged"), ("Charged", "Measured")):
        cpu = sweep(first, then).cpu
        assert [p.run for p in cpu.points] == [first]
        assert [[p.run for p in way.points] for way in cpu.others] == [[then]]
        said = {"Measured": ("measure", 25, [15, 35]), "Charged": ("charge", 50, [50, 50])}
        for run, way in ((first, cpu), (then, cpu.others[0])):
            assert (way.mode, way.factor, way.band) == said[run]
        lines = summary_lines(cpu.model_dump())
        assert sum(line.startswith("Brain CPU • ") for line in lines) == 2
        assert sum(line == ADVICE for line in lines) == 1


def test_costs_that_are_gone_are_named_as_they_were_picked(measured):
    """Bench and Sweeps gave this computer's whole path to them, where a run gave their name."""
    workspace, _, _ = measured
    gone = {"mode": "charge", "costs": "gone.json"}
    sweep = {"name": "It", "runs": ["Plain"], "seeds": 1}
    with serving(workspace) as client:
        for job in (
            {"kind": "bench", "scenario": "any.yaml", "cpu": gone},
            {"kind": "sweep", "sweep": sweep, "cpu": gone},
        ):
            refused = client.post("/api/jobs", json=job)
            assert refused.status_code == 422, refused.text
            assert refused.json()["error"] == "CPU costs not found: gone.json"


def test_the_sweep_command_counts_nothing_with_cpu_off_and_what_each_run_asks_without(
    monkeypatch, tmp_path
):
    """``--cpu off`` was the default, so it couldn't be told from not saying: a run saved to be
    measured or charged still was."""
    asked = []
    monkeypatch.setattr("vexsim.app.sweeps.run_sweep", lambda params, _: asked.append(params))
    monkeypatch.chdir(tmp_path)
    args = ["sweep", "--runs", "Any", "--json"]
    for more in ([], ["--cpu", "off"], ["--cpu", "measure"]):
        with pytest.raises(TypeError):  # (nothing ran, so there's no result)
            main([*args, *more])
    kept = {"mode": "measure", "costs": None, "session": None, "factor": None}
    assert [params["cpu"] for params in asked] == [None, "off", kept]
    assert main([*args, "--cpu", "off", "--cpu-factor", "20"]) == 1  # (as without --cpu)
    # a run and a benchmark have nothing of their own to ask for: off is what they do anyway
    for command in (["run", "robot.yaml"], ["bench", "scenario.yaml"]):
        assert build_parser().parse_args(command).cpu == "off"


@pytest.mark.parametrize("elsewhere", [False, True])
def test_a_charged_sweep_run_at_a_terminal_is_watched_in_the_app(
    measured, in_cache, tmp_path, monkeypatch, elsewhere
):
    """Its trials had this computer's own path to the costs: with the runs kept outside the
    workspace the app refused to run one again, as it names only the workspace's files."""
    workspace, _, run = measured
    plain = RunConfiguration(name="Plain", robot="robot.yaml", program="minimal")
    write_configurations(workspace, [plain])
    monkeypatch.setenv("VEXSIM_RESULTS_DIR", str(tmp_path / "results"))
    if elsewhere:
        source = runs.runs_root(workspace) / run["id"] / "cpu.json"
        shutil.copy(source, recorded(tmp_path / "recorded-runs", run["id"]) / "cpu.json")
        monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "recorded-runs"))
    else:
        monkeypatch.delenv("VEXSIM_RUNS_DIR", raising=False)
    monkeypatch.chdir(workspace)
    costs = f".vexsim/runs/{run['id']}/cpu.json"
    args = ["sweep", "--runs", "Plain", "--seeds", "1", "--max-seconds", "0.2", "--workers", "1"]
    with in_cache():
        assert main([*args, "--cpu", "charge", "--cpu-costs", costs]) == 0
    (result,) = (results.results_root(workspace, "sweeps")).glob("*/result.json")
    spec = json.loads(result.read_text(encoding="utf-8"))["trials"][0]["spec"]
    assert spec["cpu"] == {"mode": "charge", "costs": costs, "session": None, "factor": None}
    with serving(workspace) as client:
        answer = client.post("/api/sessions", json={"spec": spec})
        assert answer.status_code == 200, answer.text
        assert client.delete(f"/api/sessions/{answer.json()['id']}").status_code < 300


def test_the_bench_command_takes_a_runs_costs_by_the_name_the_app_gives_them(
    measured, tmp_path, monkeypatch, capsys
):
    """The Bench page shows ``--cpu-costs .vexsim/runs/ID/cpu.json``: in a terminal, with the
    runs kept elsewhere, ``vexsim run`` and ``vexsim sweep`` found it and this didn't."""
    workspace, _, run = measured
    elsewhere = tmp_path / "recorded-runs"
    source = runs.runs_root(workspace) / run["id"] / "cpu.json"
    shutil.copy(source, recorded(elsewhere, run["id"]) / "cpu.json")
    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(elsewhere))
    monkeypatch.chdir(tmp_path)
    asked = []
    monkeypatch.setattr("vexsim.bench.runner.run_bench", lambda *_, cpu, **__: asked.append(cpu))
    scenario = str(ROOT / "examples" / "scenarios" / "s_curve.yaml")
    args = ["bench", scenario, "--cpu", "charge", "--cpu-costs"]
    with pytest.raises(AttributeError):  # (no result: nothing ran)
        main([*args, f".vexsim/runs/{run['id']}/cpu.json"])
    assert asked[0]["made_from"]["program"] == "minimal"
    assert main([*args, "gone.json"]) == 1 and len(asked) == 1
    assert "error: CPU costs not found: " in capsys.readouterr().out


# --- the motors' heat ----------------------------------------------------------------------------


def test_a_run_starts_its_motors_as_hot_as_asked(tmp_path, capsys):
    """Under More, *Motors start at (°C)*: every motor's temperature as the run starts, as
    ``vexsim run --motor-temp`` sets it, whichever its size; and the record says how long heat
    held a motor back, as the command prints it."""
    assert parsed().motor_temp_c is None and "--motor-temp" not in RunSpec(robot="r").to_args()
    spec = parsed("--motor-temp", "45")
    assert spec.motor_temp_c == 45
    assert spec.command_line() == "vexsim run robot.yaml --motor-temp 45"
    for shown in (spec, parsed("--motor-temp", "-5.5")):
        assert RunSpec.from_args(build_parser().parse_args(shown.to_args())) == shown
    with pytest.raises(RunError, match="--motor-temp must be finite"):
        parsed("--motor-temp", "nan")

    workspace = tour_workspace(tmp_path)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    config = check(RunSpec(robot="robot.yaml", motor_temp_c=45), workspace).config
    assert config.overrides["thermal.initial_c"] == 45
    assert config.overrides["thermal_5_5w.initial_c"] == 45  # (a 5.5W motor's too)

    spec = RunSpec(robot="robot.yaml", program="still.py", motor_temp_c=54.9)
    heard = run_to_the_end(workspace, spec)
    assert {round(motor[2], 1) for motor in heard.of("frame")[0]["motors"]} == {54.9}
    record = heard.of("recorded")[0]["run"]
    assert record["command"].endswith("--motor-temp 54.9")
    assert record["derated_s"] == 0.0  # (it stood still, and they cooled)
    assert record["assumes"]["thermal.initial_c"] == "54.9"
    hot = run_to_the_end(workspace, spec.model_copy(update={"motor_temp_c": 60.0}))
    assert hot.of("recorded")[0]["run"]["derated_s"] > 0
    capsys.readouterr()
    argv = [
        "run",
        str(workspace / "robot.yaml"),
        "--program",
        str(workspace / "still.py"),
        "--headless",
    ]
    assert main([*argv, "--motor-temp", "60"]) == 0
    said = hot.of("recorded")[0]["run"]["derated_s"]
    assert f"motor derating: {said:.3f} s (any motor)" in capsys.readouterr().out


def test_a_run_says_what_it_was_told_apart_from_what_nobody_measured(tmp_path, capsys):
    """Its sensors' preset, its motor rules and how hot its motors start were listed as "not
    measured on a robot"."""
    workspace = tour_workspace(tmp_path)
    (workspace / "still.py").write_text(STILL, encoding="utf-8")
    argv = ["run", str(workspace / "robot.yaml"), "--program", str(workspace / "still.py")]
    argv += ["--headless", "--noise", "ideal", "--motor-temp", "40", "--rules", "pinnacle"]
    assert main(argv) == 0
    lines = capsys.readouterr().out.splitlines()
    (told,) = [line for line in lines if line.startswith("  with ")]
    (assumed,) = [line for line in lines if "not measured on a robot" in line]
    assert told == "  with thermal.initial_c: 40, sensor.preset: ideal, rules: pinnacle"
    assert assumed.startswith("  assuming motor.zero_voltage: ")
    assert not any(word in assumed for word in ("sensor.preset", "rules", "thermal"))
