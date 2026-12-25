"""The hardware tests in the app: the Calibrate page's card for a session's optional tests, over
``vexsim calibration hardware`` (``vexsim.calibration.hardware``, docs/hardware.md).

    the fit            ``hardware_job``: the session's tests fitted, and ``keep``, which the
                       command calls too: kept in its report/ (hardware.json, as the command's
                       ``--out`` writes it, to download; hardware_report.json, what the page
                       shows and Apply writes)
    the taped field    ``save_survey`` and ``read_survey``: the survey the page's form fills in,
                       in the session's tape.yaml (what the command's ``--tape`` takes)
    what it can take   ``hardware_state``: whether the session can be fitted, its Tape survey
                       logs, the survey and the latest fit; ``cpu_profiles`` and
                       ``localization_logs``, the workspace's files for the brain's speed (T9)
    applying it        ``apply_hardware`` and ``apply_field_size``: what was found, written into
                       the robot's config, and the taped size into the field's
"""

from __future__ import annotations

import datetime
import json
import math
import os
from pathlib import Path
from typing import TYPE_CHECKING

import yaml

from vexsim.app.calsession import digest
from vexsim.app.jsonsafe import finite

if TYPE_CHECKING:
    from vexsim.app.jobs import Report
    from vexsim.app.workspace import Workspace
    from vexsim.calibration.session import Run, Session
    from vexsim.config.robot import RobotConfig

TAPE = "tape.yaml"  # the survey, in the session's folder
KEPT = "hardware.json"  # the fit as the command writes it, in the session's report/
SHOWN = "hardware_report.json"  # and as the page shows it (``HardwareReport``)
TESTS = tuple(f"T{n}" for n in range(1, 11))
TAPE_HEAD = "# The taped field survey (docs/hardware.md): vexsim calibration hardware --tape\n"
MAX_PROFILE = 20 * 1024 * 1024  # bytes: a bigger .json isn't looked into for a CPU profile


# --- the fit ----------------------------------------------------------------------------------


def hardware_job(params: dict, report: Report) -> dict:
    """``vexsim calibration hardware``: fit the session's hardware tests, and keep what they
    found in its report/. Params: ``robot`` and ``session`` (absolute), ``robot_name`` (the
    workspace's), ``field`` and ``field_name`` (None: none), ``room_c``, ``tape`` (whether to
    fit the session's survey), ``profile`` and ``localization_log`` (absolute, or None), and
    their ``*_name``."""
    from vexsim.calibration import hardware
    from vexsim.calibration.log import RobotLog
    from vexsim.calibration.session import Session
    from vexsim.calibration.session_fit import SessionError
    from vexsim.config import load_field, load_robot
    from vexsim.config.yaml_io import load_yaml_file

    robot = Path(params["robot"])
    text = robot.read_text(encoding="utf-8")
    config = load_robot(robot)
    session = Session.open(params["session"])
    field_text = _text(params["field"]) if params.get("field") else None
    field = load_field(params["field"]) if params.get("field") else None
    hardware.check_session(config, session)
    tape = None
    if params.get("tape"):
        if not (session.folder / TAPE).is_file():
            raise ValueError(f"{session.folder.name} has no {TAPE}: save the survey first")
        tape = load_yaml_file(session.folder / TAPE)
    profile = log = None
    if params.get("profile"):
        profile = json.loads(_text(params["profile"]))
        if not _is_profile(profile):
            raise ValueError(
                f"{params.get('profile_name')} isn't a CPU profile, as vexsim run --cpu measure "
                "--cpu-out writes one"
            )
    if params.get("localization_log"):
        log = RobotLog.read(params["localization_log"])
        if "localization_us" not in log.info:
            raise ValueError(
                f"{params.get('localization_log_name')} times no localization update "
                "(vexsim_log::localization_update_us)"
            )
    try:
        result, _ = hardware.identify(
            config,
            session,
            field=field,
            profile=profile,
            localization=log,
            tape=tape,
            room_c=params.get("room_c"),
        )
    except SessionError as exc:
        raise ValueError(str(exc)) from None

    shown = keep(config, session, result, field, params, text, field_text)
    for test in shown["tests"]:
        report(f"{test['test']}: {_told(test)}" + (f": {test['note']}" if test["note"] else ""))
    return {
        "session": session.folder.name,
        "changes": len(shown["changes"]),
        "found": [t["test"] for t in shown["tests"] if t["found"]],
    }


def keep(
    config: RobotConfig, session: Session, result: dict, field, params: dict, text: str,
    field_text: str | None,
) -> dict:  # fmt: skip
    """What the tests found (``hardware.identify``'s), kept in the session's report/ for the page,
    as it shows it (``report_data``). ``text`` and ``field_text``: the configs' files as they were
    read: one edited meanwhile isn't what was fitted. ``vexsim calibration hardware`` keeps its
    own so."""
    shown = report_data(config, session, result, field, params)
    shown["config_digest"] = digest(text)
    if field_text is not None:
        shown["field_digest"] = digest(field_text)
    folder = session.folder / "report"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / KEPT).write_text(
        json.dumps(result, allow_nan=False, indent=2) + "\n", encoding="utf-8"
    )
    (folder / SHOWN).write_text(json.dumps(finite(shown), indent=1) + "\n", encoding="utf-8")
    return shown


def _told(test: dict) -> str:
    """What a test told, in a few words, for the fit's log."""
    if not test["found"]:
        return "nothing"
    count = len(test["values"])
    said = [{"T9": "the brain's speed", "T10": "the field's size"}.get(test["test"])]
    if count or said == [None]:
        said.append(f"{count} value{'' if count == 1 else 's'}")
    return " and ".join(filter(None, said))


def report_data(config: RobotConfig, session: Session, result: dict, field, params: dict) -> dict:
    """What the tests found as the page shows it (``HardwareReport``): each test by its number,
    with what it found and what the config has, or why it found nothing."""
    from vexsim.calibration import hardware

    tests, notes = result["tests"], result["notes"]
    values = hardware.values(config, tests)
    shown = {
        name: {"test": name, "found": bool(tests.get(name)), "values": [], "note": ""}
        for name in TESTS
    }
    for value in values:
        shown[value.test]["values"].append(_value(config, value))
    surveyed = tests.get("T10") or {}
    for port in surveyed.get("sensors", {}):
        if "scale" in tests["T8"].get(port, {}):  # (the sweeps' is the survey's to say)
            shown["T8"]["values"].append(
                {
                    "key": "scale",
                    "port": port,
                    "location": None,
                    "before": None,
                    "after": tests["T8"][port]["scale"],
                    "why_not": "the survey's is",
                }
            )
    for name, test in shown.items():
        test["values"].sort(key=lambda value: value["port"] or 0)
        # (the command's options aren't the page's: it has a box for each)
        note = notes.get(name, "").replace(" (--room-c)", "").replace(" (--field)", "")
        test["note"] = note or ("" if test["found"] else why_open(name, config, session, params))

    heat = result["heat"]
    brain = tests.get("T9") or None
    size = [round(v, 3) for v in surveyed["size_in"]] if surveyed else None
    before = list(field.size_in) if field is not None else None
    return {
        "robot": config.name,
        "robot_file": params.get("robot_name") or Path(params["robot"]).name,
        "field_file": params.get("field_name"),
        "config_digest": "",
        "field_digest": None,
        "fitted": datetime.date.today().isoformat(),
        "room_c": params.get("room_c"),
        "profile": params.get("profile_name"),
        "localization_log": params.get("localization_log_name"),
        "tests": list(shown.values()),
        "heat": {k: heat.get(k) for k in ("factor", "sd", "room_c", "starts_c", "rms_c")}
        if heat.get("factor") is not None
        else None,
        "imu": _imu_turns(result["imu_by_condition"]),
        "brain": None
        if brain is None
        else {
            "factor": brain["factor"],
            "band": list(brain["band"]),
            "ratios": brain["ratios"],
            "predicted_us": brain.get("predicted_localization_us"),
            "measured_us": brain.get("localization_us"),
            "ratio": brain.get("localization_ratio"),
        },
        "survey": None
        if not surveyed
        else {
            "size_in": size,
            "before_in": before,
            "spread_in": [round(v, 3) for v in surveyed["span_spread_in"]],
            "sensors": [{"port": p, **fit} for p, fit in sorted(surveyed["sensors"].items())],
            "missing_ports": sorted(surveyed["missing_ports"]),
        },
        "changes": [{"location": v.location, "value": v.value} for v in values if not v.same],
        "field_size": size if field is not None and size != before else None,
    }


def _value(config: RobotConfig, value) -> dict:
    """One of the tests' values: its key in the config, and whether Apply writes it."""
    inside, key = value.path[0], value.path[-1]
    before = value.before
    return {
        "key": key,
        "port": config.sensors[value.path[1]].port if inside == "sensors" else None,
        "location": value.location,
        "before": before if not isinstance(before, float) or math.isfinite(before) else None,
        "after": value.value,
        "why_not": "the same" if value.same else "",
    }


def _imu_turns(detail: dict[str, float]) -> list[dict]:
    """Each IMU's scale error as its turns read it, by how warm the robot was."""
    rows: dict[tuple[int, str], dict] = {}
    for key, error in detail.items():
        port, side, condition = key.split(".", 2)
        row = rows.setdefault(
            (int(port), condition),
            {"port": int(port), "condition": condition, "cw": None, "ccw": None},
        )
        row[side] = error
    return list(rows.values())


def why_open(test: str, config: RobotConfig, session: Session, params: dict) -> str:
    """Why a test found nothing, where the fit doesn't say: the run, the device or the file it
    needs."""
    runs = {r.test for r in session.runs if r.use and r.ended == "finished"}
    gearing = config.drivetrain.gearing.values()
    motors = {g.motor_cartridge(p) for g in gearing for p in g.motors}
    kinds = {s.type for s in config.sensors}
    if test == "T1":
        return "the session has no Stop comparison: its six runs tell"
    if test == "T2":
        return (
            "it takes a free spin and a straight run with the battery at 95% or more, and both "
            "again at 60% or less"
        )
    if test == "T3":
        if "heat" not in runs:
            return "the session has no Heat log"
        return "no heat log's motor warmed by two of its sensor's 5 °C steps"
    if test == "T4":
        if "latency" not in runs:
            return "the session has no Latency run"
        return "the motors' currents didn't rise alike after three commands or more: run it again"
    if test == "T5":
        if motors == {"5.5w"}:
            return "a drive of 5.5 W motors alone can't tell: they're held to 8 V"
        return "it takes a free spin, steady at 9 V and at 12 V"
    if test == "T6":
        if "5.5w" not in motors:
            return "the drive has no 5.5 W motors"
        if "free_spin" not in runs:
            return "the session has no free spin"
        return "the free spin has too little of its 5.5 W motors speeding up"
    if test == "T7":
        if "imu" not in kinds:
            return "the robot has no IMU"
        if "imu_turns" not in runs:
            return "the session has no IMU turns"
        return "the turns didn't agree closely enough: do them again, each way"
    if test == "T8":
        if "distance" not in kinds:
            return "the robot has no distance sensors"
        if not any(run.startswith("sweep") for run in runs):
            return "the session has no Distance sweep"
        return "the sweeps don't pin any sensor's scale or delay down"
    if test == "T9":
        if session.practice:
            return "a practice session has no brain to time"
        if not _timed_on_a_brain(session):
            return "the session has no CPU test run on a real brain"
        return "pick the CPU profile recorded on this computer"
    if "tape" not in runs:
        return "the session has no Tape survey logs, and no survey"
    return "fill in the taped survey, and fit with it"


def _timed_on_a_brain(session: Session) -> bool:
    return any(
        r.ended == "finished" and log.info.get("cpu_source") == "v5"
        for r, log in session.logs("cpu")
    )


# --- the taped field --------------------------------------------------------------------------


def tape_logs(session: Session) -> list[Run]:
    """The Tape survey logs the fit takes: finished, in use, and there to read (the runs' table
    says of one that isn't)."""
    from vexsim.calibration.log import RobotLog

    found = []
    for run in sorted(session.runs, key=lambda r: (r.started_ms, r.file)):
        if run.test == "tape" and run.use and run.ended == "finished":
            try:
                RobotLog.read(session.runs_dir / run.file)
            except (OSError, ValueError):
                continue
            found.append(run)
    return found


def left_out(session: Session) -> list[str]:
    """The Tape survey logs left out of the session's fits: their places are out with them."""
    return [run.file for run in session.runs if run.test == "tape" and not run.use]


def read_survey(folder: Path, names, unused=()) -> tuple[dict | None, str]:
    """The session's survey (``TapeSurvey``), however it was written, as far as it reads, and
    what's wrong with it ('': nothing). ``names``: the session's Tape survey logs; ``unused``:
    those left out of its fits."""
    from vexsim.calibration import hardware

    path = folder / TAPE
    if not path.is_file():
        return None, ""
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, yaml.YAMLError) as exc:
        return None, f"{TAPE} doesn't read: {_why(exc)}"
    if not isinstance(data, dict):
        return None, f"{TAPE} isn't a survey: it has no x_in, y_in and spots"
    survey: dict = {axis: _three(data.get(axis)) for axis in ("x_in", "y_in")}
    survey["spots"] = []
    spots = data.get("spots")
    for spot in spots if isinstance(spots, list) else []:
        if isinstance(spot, dict) and spot.get("log"):
            x, y, heading = _three(spot.get("pose"))
            held = bool(spot.get("hold_out", False))
            row = {"log": str(spot["log"]), "x": x, "y": y, "heading": heading, "hold_out": held}
            survey["spots"].append(row)
    try:
        hardware.read_survey(data, names, unused)
    except (TypeError, ValueError) as exc:
        return survey, str(exc)
    return survey, ""


def save_survey(folder: Path, survey: dict) -> None:
    """Keep a survey in the session's tape.yaml, checked as the fit checks it (ValueError), and
    written in place where there's one already: its comments kept. One that doesn't read is kept
    beside the new one (tape.yaml.bak): somebody measured it. The session's folder is made if
    nothing has been collected into it yet."""
    from vexsim.calibration import hardware
    from vexsim.calibration.session import Session

    tape: dict = {axis: [_tidy(v) for v in survey[axis]] for axis in ("x_in", "y_in")}
    tape["spots"] = []
    for spot in survey["spots"]:
        row = {"log": spot["log"], "pose": [_tidy(spot[k]) for k in ("x", "y", "heading")]}
        if spot.get("hold_out"):
            row["hold_out"] = True
        tape["spots"].append(row)
    session = Session.open(folder)
    hardware.read_survey(tape, {run.file for run in tape_logs(session)}, left_out(session))

    folder.mkdir(parents=True, exist_ok=True)
    path = folder / TAPE
    try:
        old = path.read_text(encoding="utf-8") if path.is_file() else ""
    except UnicodeDecodeError:  # (saved in another encoding)
        old = None
    text = None if old is None else _in_place(old, tape)
    if text is None:
        if old is None or old.strip():
            os.replace(path, _beside(path))
        text = _written(tape)
    if text != old:
        path.write_text(text, encoding="utf-8", newline="\n")


def _beside(path: Path) -> Path:
    """Where a file that's about to be replaced is kept: PATH.bak, or, where one is kept there
    already, PATH.bak2 and so on."""
    kept = path.with_name(f"{path.name}.bak")
    number = 2
    while kept.exists():
        kept, number = path.with_name(f"{path.name}.bak{number}"), number + 1
    return kept


def _in_place(old: str, tape: dict) -> str | None:
    """The file's text with the survey's numbers in place of its own; None if it can't be."""
    from vexsim.app.configs import PatchError
    from vexsim.app.yamledit import Change, apply

    try:
        data = yaml.safe_load(old)
        if not isinstance(data, dict):
            return None
        edits = [
            Change("set", axis, tape[axis])
            for axis in ("x_in", "y_in")
            if data.get(axis) != tape[axis]
        ]
        wanted = {spot["log"]: spot for spot in tape["spots"]}
        there = data.get("spots") or []
        gone = [i for i, spot in enumerate(there) if spot.get("log") not in wanted]
        for i, spot in enumerate(there):
            now = wanted.pop(spot.get("log"), None)
            if now is None:
                continue
            if spot.get("pose") != now["pose"]:
                edits.append(Change("set", f"spots[{i}].pose", now["pose"]))
            if bool(spot.get("hold_out", False)) != now.get("hold_out", False):
                held = now.get("hold_out", False)
                where = f"spots[{i}].hold_out"
                edits.append(Change("set", where, True) if held else Change("remove", where))
        edits += [Change("remove", f"spots[{i}]") for i in reversed(gone)]
        edits += [Change("add", "spots", spot) for spot in wanted.values()]
        text = apply(old, edits)
        kept = yaml.safe_load(text)
    except (AttributeError, PatchError, TypeError, yaml.YAMLError):
        return None
    same = all(kept.get(axis) == tape[axis] for axis in ("x_in", "y_in"))
    logs = [spot["log"] for spot in kept.get("spots") or []]
    return text if same and sorted(logs) == sorted(s["log"] for s in tape["spots"]) else None


def _written(tape: dict) -> str:
    """A survey as a new file: a line for each axis and each spot (docs/hardware.md)."""

    def line(value) -> str:
        return yaml.safe_dump(value, default_flow_style=True, sort_keys=False, width=1000).strip()

    lines = [f"{axis}: {line(tape[axis])}" for axis in ("x_in", "y_in")]
    spots = [f"  - {line(spot)}" for spot in tape["spots"]]
    return TAPE_HEAD + "\n".join([*lines, "spots:" if spots else "spots: []", *spots]) + "\n"


def _three(value) -> list[float | None]:
    """Three numbers of a survey's file, None for each that isn't one."""
    given = value if isinstance(value, list) else []
    numbers = [
        float(v) if isinstance(v, int | float) and not isinstance(v, bool) else None for v in given
    ]
    return [n if n is not None and math.isfinite(n) else None for n in [*numbers, *[None] * 3][:3]]


def _tidy(value: float | None) -> float | int | None:
    """62, not 62.0, as a person writes it."""
    return int(value) if value is not None and float(value).is_integer() else value


def _why(exc: Exception) -> str:
    """Why a file doesn't read, in a line: a YAML error's own words and its line."""
    mark = getattr(exc, "problem_mark", None)
    if mark is not None:
        return f"{exc.problem} (line {mark.line + 1})"
    return " ".join(str(exc).split())


# --- what the page shows, and can take --------------------------------------------------------


def hardware_state(folder: Path, name: str, config: RobotConfig | None) -> dict:
    """``HardwareState``: whether the session can be fitted (``refused``: why not, in the fit's
    own words), its Tape survey logs, its survey and its latest fit. ``name``: the session's, as
    the page names it."""
    from vexsim.calibration import hardware
    from vexsim.calibration.session import Session
    from vexsim.calibration.session_fit import SessionError, passed_device_check

    session = Session.open(folder)
    refused, taped = "", []
    if session.runs:
        try:
            if config is not None:
                hardware.check_session(config, session)
            passed_device_check(session)
        except (OSError, SessionError, ValueError) as exc:
            refused = str(exc)
        taped = [{"file": run.file, "run": run.run} for run in tape_logs(session)]
    unused = left_out(session)
    survey, problem = read_survey(folder, {log["file"] for log in taped}, unused)
    try:
        report = json.loads((folder / "report" / SHOWN).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        report = None
    return {
        "session": name,
        "practice": session.practice,
        "refused": refused,
        "heat_logs": sum(r.test == "heat" and r.use for r in session.runs),
        "tape_logs": taped,
        "tape_unused": unused,
        "survey": survey,
        "survey_problem": problem,
        "report": report,
    }


def cpu_profiles(workspace: Workspace) -> list[dict]:
    """The workspace's CPU profiles (``vexsim run --cpu measure --cpu-out FILE``) and those of
    its recorded runs that were measured, newest first: each with what it timed."""
    from vexsim.app.runs import CPU_FILE, RUNS_DIR, list_runs, run_dir, runs_root

    root = runs_root(workspace.root)
    measured = [run.id for run in list_runs(root) if run.cpu_costs]
    files = [(f"{RUNS_DIR}/{run}/{CPU_FILE}", run_dir(root, run) / CPU_FILE) for run in measured]
    files += [(workspace.relative(path), path) for path in _files(workspace, ".json")]
    found = []
    for name, path in files:
        try:
            if path.stat().st_size > MAX_PROFILE:
                continue
            text = path.read_text(encoding="utf-8")
            data = json.loads(text) if '"host_kernels_us"' in text else None
        except (OSError, ValueError):
            continue
        if not _is_profile(data):
            continue
        tasks = [str(task.get("name", "")) for task in data["tasks"]]
        mcl = next((name for name in tasks if "mcl" in name.lower()), None)
        detail = f"times {mcl}" if mcl else "no task named MCL: only the brain's speed"
        found.append({"path": name, "detail": detail})
    return found


def _is_profile(data) -> bool:
    """Whether JSON is a CPU profile with what the brain's speed is told by: the seven kernels
    timed on this computer, and the program's tasks."""
    from vexsim.bridge.cpu import KEYS

    if not isinstance(data, dict):
        return False
    kernels, tasks = data.get("host_kernels_us"), data.get("tasks")
    return (
        isinstance(kernels, dict)
        and all(isinstance(kernels.get(k), int | float) and kernels[k] > 0 for k in KEYS)
        and isinstance(tasks, list)
        and all(isinstance(task, dict) and "mean_ms" in task for task in tasks)
    )


def localization_logs(workspace: Workspace) -> list[dict]:
    """The workspace's robot logs that time the team's localization on a real brain
    (``vexsim_log::localization_update_us``), each with how long an update took."""
    from vexsim.calibration.log import read_head

    found = []
    for item in workspace.scan():
        if item.kind != "robotlog":
            continue
        try:
            info, _ = read_head(workspace.path(item.path))
            took = float(info["localization_us"])
        except (KeyError, OSError, ValueError):
            continue
        if info.get("localization_source") == "v5":  # (one from the simulator tells nothing)
            found.append({"path": item.path, "detail": f"{took:.0f} µs an update"})
    return found


def _files(workspace: Workspace, suffix: str) -> list[Path]:
    """The workspace's files with this suffix, in the folders its list reads."""
    from vexsim.app.workspace import MAX_DEPTH, MAX_FILES, SKIP_DIRS

    found: list[Path] = []
    seen, own = 0, workspace.own_dirs()
    for folder, dirs, files in os.walk(workspace.root):
        depth = len(Path(folder).relative_to(workspace.root).parts)
        dirs[:] = sorted(
            d
            for d in dirs
            if not d.startswith(".")
            and d not in SKIP_DIRS
            and depth < MAX_DEPTH
            and not (depth == 0 and d in own)
        )
        seen += len(files)
        if seen > MAX_FILES:
            break
        found += [Path(folder) / name for name in sorted(files) if name.lower().endswith(suffix)]
    return found


def _text(path: str | Path) -> str:
    return Path(path).read_text(encoding="utf-8")


# --- applying it ------------------------------------------------------------------------------


def _kept(folder: Path) -> dict:
    try:
        return json.loads(_text(folder / "report" / SHOWN))
    except (OSError, ValueError):
        raise ValueError(
            f"{folder.name}'s hardware tests haven't been fitted yet: fit them first"
        ) from None


def apply_hardware(folder: Path, text: str) -> tuple[str, int]:
    """A robot config's text with what the hardware tests found written in (as ``vexsim
    calibration hardware --apply`` writes it, its comments kept): the text, and how many
    changes. Raises ValueError if they haven't been fitted, found nothing to change, or the
    config has changed since."""
    from vexsim.calibration.hardware import STAMP
    from vexsim.calibration.report import Write, apply_changes

    data = _kept(folder)
    if digest(text) != data.get("config_digest"):
        raise ValueError(
            f"the robot's config has changed since {folder.name}'s hardware tests were fitted "
            f"(on {data.get('fitted')}): fit them again, then apply what they find"
        )
    writes = [Write(c["location"], c["value"]) for c in data.get("changes", [])]
    if not writes:
        raise ValueError("the hardware tests found nothing to change: the config says it already")
    when, by = datetime.date.today().isoformat(), "vexsim calibration hardware --apply"
    return apply_changes(text, writes, folder.name, when, STAMP, by), len(writes)


def apply_field_size(folder: Path, text: str) -> tuple[str, int]:
    """A field config's text with the size the survey measured (its comments kept), as the
    command's ``--out`` writes field.yaml; raises ValueError as ``apply_hardware`` does."""
    from vexsim.app.yamledit import Change, apply

    data = _kept(folder)
    if digest(text) != data.get("field_digest"):
        raise ValueError(
            f"the field's config has changed since {folder.name}'s hardware tests were fitted "
            f"(on {data.get('fitted')}): fit them again, then put the size in"
        )
    size = data.get("field_size")
    if not size:
        raise ValueError("the survey found nothing to change: the field is the size it says")
    return apply(text, [Change("set", "size_in", size)]), 1
