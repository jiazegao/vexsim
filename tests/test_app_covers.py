"""Everything the commands take has a way in the app (phases 23 and 27), or is on the list of what
the app leaves out (README, section 7). This walks the options of every command and the keys of
every file, so a new one that has neither fails here.

What stands for a control is a browser test that uses it: its test id or label, as a string of
``frontend/e2e``'s tests, which fail if it isn't on the page. The keys of a robot, a field, a
scenario and a route are carried out one by one by those tests, from ``frontend/e2e/keys/*.json``:
the control, what's done to it, and what the file says after. A name that ends in * is the start of
one the tests put together.
"""

import argparse
import json
import re
from collections.abc import Iterator

import pytest

from tests.conftest import ROOT
from vexsim.app.launch import RunConfiguration
from vexsim.app.routes import DRIVE, MOTIONS, PAUSES, Route
from vexsim.app.runspec import Cpu, Follow
from vexsim.app.sweeps import Sweep
from vexsim.bench.scenario import SCENARIO_MODELS
from vexsim.cli import build_parser
from vexsim.cli.bench import compare_parser
from vexsim.config.field import FIELD_MODELS
from vexsim.config.robot import ROBOT_MODELS

E2E = ROOT / "frontend" / "e2e"

CPU = ("--cpu", "--cpu-costs", "--cpu-session", "--cpu-factor")
LIMITS = ("--cpu-budget", "--cpu-epsilon", "--cpu-control-ms")


def cpu(prefix: str, options: tuple[str, ...]) -> dict[str, str]:
    return {o: f"{prefix}{o.removeprefix('--cpu').removesuffix('-ms')}" for o in options}


# each command's options, and the control for each: what a browser test finds it by
CONTROLS: dict[str, dict[str, str]] = {
    "validate-config": {
        "robot": "config-state",  # (checked as it's typed, with its errors in the text)
        "--rules": "rules",  # (the run bar's: the robot held to them, its file as it is)
        "--field": "config-state",
    },
    "mcl-stats": {
        "logs": "mcl-log-*",
        "--stack-face": "stack-face",
        "--json": "mcl-json",
        "--truth": "mcl-truth-log",
        "--mcl-start-s": "mcl-start",
    },
    "motor-curves": {
        "--cartridge": "cartridge",
        "--supply-voltage": "supply-voltage",
        "--points": "motor-points",
        "--out": "motor-picture",
        "--csv": "motor-csv",
    },
    "drift": {
        "robot": "analyze-robot",
        "--rules": "drift-rules",
        "--left": "Left (% of top speed)",
        "--right": "Right (% of top speed)",
        "--seconds": "For (s)",
        "--lateral-mu": "Roller friction",
        "--out": "drift-picture",
        "--csv": "drift-csv",
    },
    "odometry": {
        "robot": "analyze-robot",
        "--rules": "odometry-rules",
        "--script": "odometry-script",
        "--noise": "odometry-noise",
        "--seed": "odometry-seed",
        "--gps-strip": "odometry-strip",
        "--out": "odometry-picture",
        "--csv": "odometry-csv",
    },
    "run": {
        "robot": "robot",
        "--program": "program",
        "--routine": "routine",
        "--route": "routine",
        "--mode": "mode",
        "--field": "field-select",
        "--start": "Start x (in)",
        "--seed": "Seed",
        "--rules": "rules",
        "--noise": "noise",
        "--battery": "battery",
        "--speed": ".controls .speed select",
        "--input": "input",
        "--follow": "follow",
        "--sticks": "sticks",
        "--curve": "curve",
        "--record": "run-csv",
        "--robot-log": "robot-log",
        **cpu("cpu", CPU),
        "--cpu-out": "download-cpu.json",
        "--motions": "motions-json",
        "--settings": "settings-json",
        "--seconds": "stop-at",
        "--motor-temp": "motor-temp",
        "--max-seconds": "give-up-after",
        "--screenshot": "save-picture",
        "--busy-timeout": "busy",
        "--env": "env",
        "--sd": "sd",
    },
    "routines": {"project": "routines-*"},
    "route check": {"file": "edit-*", "routine": "edit-*", "--functions": "route-header-other"},
    "route run": {
        "file": "route-run",
        "routine": "route-run",
        "--robot": "robot",  # (a routine's: the run bar's)
        "--field": "field-select",
        "--start": "Start x (in)",
        "--seed": "route-seed",
        "--noise": "route-noise",
        "--json": "route-run-save",
    },
    "route convert": {
        "file": "convert",
        "--dry-run": "convert-dialog",  # (what it would write comes first)
        "--diff": "convert-file-*",
    },
    "route export": {
        "project": "export",
        "--dry-run": "export-dialog",
        "--diff": "export-file-*",
        "--update-library": "export-update-library",
    },
    "build": {
        "project": "build-*",
        "--debug": "build-debug-*",
        "--jobs": "build-jobs",
        "--cxx": "pref-cxx",
    },
    "doctor": {"--cxx": "pref-cxx"},
    "bench": {
        "scenario": "bench-scenario",
        "--rules": "bench-rules",
        "--seeds": "bench-seeds",
        "--first-seed": "bench-first-seed",
        "--robot-seeds": "bench-robot-seeds",
        "--run-seeds": "bench-run-seeds",
        "--workers": "bench-workers",
        "--localizers": "bench-localizers",
        "--controllers": "bench-controllers",
        "--no-worst": "bench-worst",
        **cpu("bench-cpu", (*CPU, *LIMITS)),
    },
    "bench compare": {
        "run_a": "compare-a",
        "run_b": "compare-b",
        "--a": "compare-a-combo",
        "--b": "compare-b-combo",
        "--trades-time": "compare-trades-time",
        "--json": "compare-json",
    },
    "sweep": {
        "name": "sweep-pick",
        "--list": "sweep-pick",
        "--runs": "sweep-editor",
        "--vary": "vary-key",
        "--follow": "sweep-logs",
        "--seeds": "sweep-seeds",
        "--first-seed": "sweep-first-seed",
        "--placement": "sweep-placement-*",
        "--max-seconds": "sweep-seconds",
        "--workers": "sweep-workers",
        **cpu("sweep-cpu", (*CPU, *LIMITS)),
        "--json": "result.json",
    },
    "plot": {"log": "plots-tab", "--out": "plots-picture", "--title": "plots-title"},
    "replay": {
        "robot": "robot",
        "log": "item-tour.csv",
        "--rules": "rules",
        "--speed": "playback-speed",
        "--at": "scrubber",
        "--screenshot": "save-picture",
    },
    "calibration-routine": {"robot": "calibrate-robot", "project": "calibrate-project"},
    "calibration hardware": {
        "robot": "session-robot",
        "session": "session-path",
        "--tape": "hardware-tape",
        "--field": "session-field",
        "--profile": "hardware-profile",
        "--localization-log": "hardware-localization",
        "--room-c": "hardware-room",
        "--apply": "hardware-apply",
    },
    "calibration plan": {
        "robot": "session-robot",
        "field": "session-field",
        "--margin": "program-margin",
        "--workers": "program-workers",
    },
    "calibration program": {
        "robot": "session-robot",
        "field": "session-field",
        "folder": "program-folder",
        "--margin": "program-margin",
        "--workers": "program-workers",
        "--force": "program-force",
    },
    "calibration collect": {
        "session": "session-path",
        "--from-card": "collect-card",
        "--from": "collect-folder",
        "--again": "collect-again",
        "--usb": "usb-start",
    },
    "calibration check-auton": {
        "robot": "check-robot",
        "logs": "check-log",
        "--program": "check-program",
        "--field": "check-field",
        "--end": "check-end",
        "--routine": "check-routine",
        "--seeds": "check-seeds",
        "--max-distance": "mark-distance",
        "--max-heading": "mark-heading",
        "--env": "check-env",
        "--workers": "check-workers",
    },
    "logger add": {"project": "logger-add"},
    "calibrate": {
        "robot": "calibrate-robot",
        "log": "calibrate-log",
        "--field": "session-field",
        "--apply": "session-apply",
        "--fit": "fit-*",
        "--max-iterations": "Iterations, at most",
        "--workers": "calibrate-workers",
    },
    "shortcut": {"folder": "shortcuts-make", "--remove": "shortcuts-remove"},
    "vscode": {"--code": "vscode-editor", "--out": "vscode-vsix", "--no-install": "vscode-vsix"},
}

# a saved run's keys, and the option of vexsim run each keeps
SAVED_RUN = {
    "robot": "robot",
    **{
        key: f"--{key}"
        for key in ("program", "routine", "route", "field", "mode", "start", "seed", "noise")
    },
    **{key: f"--{key}" for key in ("rules", "input", "env", "sd")},
    "busy_timeout": "--busy-timeout",
    "battery_soc": "--battery",
    "motor_temp_c": "--motor-temp",
    "follow.log": "--follow",
    "follow.sticks": "--sticks",
    "follow.curve": "--curve",
    "cpu.mode": "--cpu",
    "cpu.costs": "--cpu-costs",
    "cpu.session": "--cpu-session",
    "cpu.factor": "--cpu-factor",
}
# a sweep's keys, and the control for each
SWEEP = {
    "name": "sweep-name",
    "description": "sweep-description",
    "runs": "sweep-editor",
    "follow": "sweep-logs",
    "vary": "vary-key",
    "seeds": "sweep-seeds",
    "first_seed": "sweep-first-seed",
    "placement_sd": "sweep-placement-*",
    "max_seconds": "sweep-seconds",
}


# --- what the app leaves out ------------------------------------------------------------------

# README's section 7 says each of these, in the words given, and why it isn't in the app
LEFT_OUT: dict[tuple[str, str], str] = {
    ("", "--version"): "vexsim's version (`--version`)",
    ("validate-config", "--strict"): "`--strict`",
    ("validate-config", "--quiet"): "`--quiet`",
    ("run", "--headless"): "`--headless`",
    ("replay", "--headless"): "`--headless`",
    ("bench", "--out"): "`--out`",
    ("sweep", "--out"): "`--out`",
    ("calibrate", "--out"): "`--out`",
    ("calibration hardware", "--out"): "`--out`",
    ("calibration plan", "--out"): "`--out`",
    ("calibration check-auton", "--out"): "`--out`",
    ("bench compare", "--fail-on-regression"): "`--fail-on-regression`",
    ("sweep", "--root"): "`sweep --root`",
    ("calibration collect", "--command"): "`calibration collect --command`",
    ("ui", "*"): "`vexsim ui`, which starts it",
}
# keys no form has: there's only one value for each
UNFORMED = {
    "RobotConfig.version",
    "FieldConfig.version",
    "Scenario.version",
    "BodyConfig.battery",  # (a V5 robot's battery is the V5's)
}


def commands() -> Iterator[tuple[str, argparse.ArgumentParser]]:
    """Every command, and its parser: the options that take a command's place too."""

    def walk(parser: argparse.ArgumentParser, name: str) -> Iterator:
        yield name, parser
        for action in parser._actions:
            if isinstance(action, argparse._SubParsersAction):
                for word, below in action.choices.items():
                    yield from walk(below, f"{name} {word}".strip())

    yield from walk(build_parser(), "")
    yield "bench compare", compare_parser()  # (it's handed what follows the two words)


def options(parser: argparse.ArgumentParser) -> dict[str, argparse.Action]:
    """What a command takes: each option by its long name, each argument by its own. (Those it
    hides are the app's own, for the VS Code panel and its development.)"""
    skip = argparse._HelpAction | argparse._SubParsersAction
    taken = [a for a in parser._actions if not isinstance(a, skip) and a.help != argparse.SUPPRESS]
    return {a.option_strings[-1] if a.option_strings else a.dest: a for a in taken}


def in_browser_tests() -> str:
    """The browser tests, without their comments and the lines that check something isn't there."""
    tests = "\n".join(path.read_text(encoding="utf-8") for path in sorted(E2E.glob("*.ts")))
    tests = re.sub(r"(?ms)^\s*/\*.*?\*/", "", tests)
    return re.sub(r"(?m)(^|\s)//.*$|^.*toHaveCount\(0\).*$", "", tests)


def used(name: str, tests: str) -> bool:
    """Whether a browser test finds a control by this name: in a call that looks for one; a name
    that couldn't be another word (it has a hyphen, say) may be in a list the test goes through."""
    start, end = (name[:-1], "") if name.endswith("*") else (name, "[\"'`]")
    quoted = f"[\"'`]{re.escape(start)}{end}"
    if re.search(rf"(?:getByTestId|getByLabel|locator)\({quoted}|name: {quoted}", tests):
        return True
    return not start.isalpha() and re.search(quoted, tests) is not None


def test_every_option_of_every_command_has_a_way_in_the_app():
    asked = {name: options(parser) for name, parser in commands()}
    asked = {name: taken for name, taken in asked.items() if taken}
    tests = in_browser_tests()
    problems = []
    for name, taken in asked.items():
        for option in taken:
            left_out = (name, option) in LEFT_OUT or (name, "*") in LEFT_OUT
            control = CONTROLS.get(name, {}).get(option)
            where = f"vexsim {name} {option}"
            if control and left_out:
                problems.append(f"{where} has a control, and is on the list of what's left out")
            elif control and not used(control, tests):
                problems.append(f"{where}: no browser test uses its control ({control})")
            elif not control and not left_out:
                problems.append(f"{where} has no control in the app, and isn't on the list")
    for name, option in [(c, o) for c, table in CONTROLS.items() for o in table] + list(LEFT_OUT):
        if name not in asked or (option != "*" and option not in asked[name]):
            problems.append(f"vexsim {name} {option} is listed here, and the command hasn't got it")
    assert problems == []


def test_every_word_an_option_takes_is_one_the_page_has():
    """A new --noise, say: the page's lists are its own."""
    page = [path for path in (E2E.parent / "src").rglob("*.ts*") if path.name != "protocol.ts"]
    source = "\n".join(path.read_text(encoding="utf-8") for path in page)
    words = {
        (name, option, word)
        for name, parser in commands()
        for option, action in options(parser).items()
        for word in action.choices or ()
    }
    assert len(words) > 50
    assert [said for said in sorted(words) if f'"{said[2]}"' not in source] == []


def test_what_the_app_leaves_out_is_said_with_why():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    said = readme[readme.index("\nEvery command has its way in the app but") :]
    said = said[: said.index("\nThe commands and the pygame viewer work as before.")]
    keys = {f"`{key.partition('.')[2]}`" for key in UNFORMED} - {"`battery`"} | {"`body.battery`"}
    assert [words for words in {*LEFT_OUT.values(), *keys} if words not in said] == []


@pytest.mark.parametrize(
    "file, models",
    [("robot", ROBOT_MODELS), ("field", FIELD_MODELS), ("scenario", SCENARIO_MODELS)],
)
def test_every_key_of_a_config_has_a_control(file, models):
    rows = json.loads((E2E / "keys" / f"{file}.json").read_text(encoding="utf-8"))
    keys = {f"{model.__name__}.{key}" for model in models for key in model.model_fields}
    assert keys - UNFORMED == {row["key"] for row in rows}


def test_every_key_of_a_route_has_a_control():
    rows = json.loads((E2E / "keys" / "route.json").read_text(encoding="utf-8"))
    # (its steps and its drive: section are below; library: only an old FBLib route has one, to
    # convert, and there's one version)
    keys = {f"route.{f}" for f in Route.__dataclass_fields__}
    keys -= {f"route.{f}" for f in ("steps", "drive", "library", "version", "lib")}
    keys |= {f"drive.{key}" for key in DRIVE}
    keys |= {f"step.{pause}" for pause in PAUSES} | {"step.call", "step.call.args"}
    for name, motion in MOTIONS.items():
        own = ("timeout", "async", *motion.options, *(("locked_side",) if motion.swing else ()))
        keys |= {f"step.{name}", *(f"step.{name}.{key}" for key in own)}
    assert keys == {row["key"] for row in rows}


def test_every_key_of_a_saved_run_and_a_sweep_has_a_control():
    """What the run bar keeps in .vexsim/launch.yaml, and the Sweeps page in sweeps.yaml."""
    parts = {"follow": Follow, "cpu": Cpu}
    keys = {key for key in RunConfiguration.model_fields if key not in parts}
    keys |= {f"{part}.{key}" for part, model in parts.items() for key in model.model_fields}
    assert keys == {"name", *SAVED_RUN}
    assert [option for option in SAVED_RUN.values() if option not in CONTROLS["run"]] == []
    assert set(Sweep.model_fields) == set(SWEEP)
    tests = in_browser_tests()
    assert [name for name in ("config-name", *SWEEP.values()) if not used(name, tests)] == []
