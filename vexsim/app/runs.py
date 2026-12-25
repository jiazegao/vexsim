"""Recorded runs: every run in the browser app is kept in the workspace's .vexsim/runs/.

A run's folder holds:

- ``run.json``: what ran (the spec, the command, robot and field), how it ended, how far
  the robot code's pose was from the truth, which physics step made it (``RunRecord``)
- ``tape.json.gz``: the field as the browser draws it, every ``TAPE_PERIOD_S`` of simulated
  time, for scrubbing back and forth (the scene, frames, and when the motion overlay, the
  screens and the robot code's drawings changed)
- ``telemetry.csv.gz``: the 10 ms telemetry log of ``vexsim run --record`` (for plots;
  ``vexsim plot`` and ``vexsim replay`` read it too)
- ``console.txt``: what the program printed
- ``motions.json``: how its routine went (``vexsim.app.frames.routine_of``): each step (a
  route's, or the motions its code reported) against where the robot really was, and its
  competition periods; none for a run with nothing to tell of (no steps, and no autonomous
  period that ended)
- ``reported.json``: the motions its code reported and how each period ended, as
  ``vexsim run --motions`` writes them (``read_reported``)
- ``sd/``: the robot's SD card (``VEXSIM_SD_DIR``), for programs that write logs to it; a
  fresh one for each run, but for a run whose card is a folder of the workspace's
  (``RunSpec.sd``, kept from run to run), which has none here
- ``robot_log.csv``: what the robot's own sensors read and what its code told its motors, as
  ``vexsim run --robot-log`` writes it, for a run asked to log them
- ``cpu.json``: the time its code took, as ``vexsim run --cpu-out`` writes it, for a run that
  measured it (``RunSpec.cpu``: its costs can then be charged to another) or was charged

What a run left besides its record (its card's files, its robot log, its CPU time) is listed by
``list_files``, each file found as the workspace's list finds it. Only the newest ``KEEP``
runs stay, plus the ones marked kept. ``VEXSIM_RUNS_DIR`` puts them somewhere else; the app
names their files as the workspace's .vexsim/runs all the same, and a log of them is read by
that name (``kept_elsewhere``).
"""

from __future__ import annotations

import gzip
import itertools
import json
import math
import os
import re
import secrets
import shutil
import time
from collections.abc import Iterator
from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, ValidationError

from vexsim.app.jsonsafe import finite
from vexsim.app.runspec import RunSpec
from vexsim.runtime.drawing import count, packed
from vexsim.runtime.recorder import ACTIVE_PHASES

RUNS_DIR = ".vexsim/runs"
MOTIONS_FILE = "motions.json"
REPORTED_FILE = "reported.json"
CONSOLE_FILE = "console.txt"
SD_DIR = "sd"
ROBOT_LOG_FILE = "robot_log.csv"
CPU_FILE = "cpu.json"
ROBOT_LOG_LIMIT_S = 600.0  # a run's robot log keeps its first 10 minutes (a match is 2)
MAX_FILES = 500  # a run's files listed, at most
LISTED = ("robotlog", "mcllog", "cpucosts")  # what a run's file can be, but for "other"
KEEP = 50
TAPE_PERIOD_S = 0.05
MAX_SAMPLES = 36_000  # 30 min at TAPE_PERIOD_S; past that, every other sample goes
MAX_DRAWN = 2_000_000  # shapes the robot code drew, kept; past that, every other drawing goes
PLOT_POINTS = 5_000  # telemetry rows sent for plots, at most
_ID = re.compile(r"^\d{8}-\d{6}-[0-9a-f]{4}$")

Ended = Literal["finished", "stopped", "restarted", "error"]
Physics = Literal["compiled", "python"]  # the physics steps (vexsim/physics/compiled)


class PoseErrorSummary(BaseModel):
    """How far the robot code's pose was from the true one (see ``Recorder.pose_error``)."""

    model_config = ConfigDict(extra="forbid")

    mean_in: float
    max_in: float
    max_at_s: float
    final_in: float
    mean_deg: float
    max_deg: float


class RunRecord(BaseModel):
    """A recorded run, as its run.json has it."""

    model_config = ConfigDict(extra="forbid")

    id: str
    name: str
    created: float  # when it started (Unix time)
    spec: RunSpec
    command: str
    mode: str
    robot: str  # the robot's and the field's names
    field: str
    duration: float  # simulated seconds
    ended: Ended
    message: str | None
    pose_error: PoseErrorSummary | None
    samples: int
    kept: bool = False
    # a run that follows a log (spec.follow): when it began to, the log's first moment
    follow_start: float | None = None
    # Which physics step made it. The two agree to a nanometre over a run, not to the
    # digit, so a record says which its numbers are. None: recorded before vexsim said,
    # or it ended before its first step.
    physics: Physics | None = None
    # What it assumed of what nobody has measured: motor.zero_voltage and motor.hold_target
    # (docs/models.md). None: recorded before vexsim said.
    assumes: dict[str, str] | None = None
    # How long the brain held some motor back for its heat (s). None: recorded before vexsim said.
    derated_s: float | None = None
    cpu_costs: bool = False  # its cpu.json has the time its code took, to charge another run


def runs_root(workspace: str | Path) -> Path:
    """Where a workspace's runs are recorded."""
    elsewhere = os.environ.get("VEXSIM_RUNS_DIR")
    return Path(elsewhere) if elsewhere else Path(workspace) / RUNS_DIR


def kept_elsewhere(name: str) -> tuple[Path, Path] | None:
    """Where a run's file is, by the name the app gives it (.vexsim/runs/<id>/...:
    ``list_files``'s ``path``), when ``VEXSIM_RUNS_DIR`` keeps the runs out of the workspace:
    its run's folder, which it must stay inside, and the file (neither resolved). None for
    any other name, and with the runs in the workspace, where the name is the file."""
    elsewhere = os.environ.get("VEXSIM_RUNS_DIR")
    if not elsewhere or Path(name).is_absolute():
        return None
    parts = Path(os.path.normpath(name)).parts
    if len(parts) < 4 or parts[:2] != tuple(RUNS_DIR.split("/")) or not _ID.match(parts[2]):
        return None
    folder = Path(elsewhere) / parts[2]
    return folder, folder.joinpath(*parts[3:])


def new_run_id() -> str:
    return time.strftime("%Y%m%d-%H%M%S") + "-" + secrets.token_hex(2)


def run_dir(root: Path, run_id: str) -> Path:
    """A run's folder; raises ValueError for anything that isn't a run id."""
    if not _ID.match(run_id):
        raise ValueError(f"no run {run_id!r}")
    return root / run_id


def default_name(spec: RunSpec, robot: str) -> str:
    """What a run is called when it wasn't started from a saved run."""
    if spec.program:
        program = Path(spec.program)
        what = program.parent.name if program.name == "project.pros" else program.name
    else:
        what = "driving"
    auton = spec.env.get("VEXSIM_AUTON")
    return f"{what}{f' ({auton})' if auton else ''} · {robot}"


# --- writing (in the run's worker process) ---------------------------------------------------


class TapeRecorder:
    """Records one run as it goes; ``finish`` writes its folder."""

    def __init__(self, folder: Path, record: dict[str, Any], scene: dict[str, Any]):
        self.folder = folder
        self.record = record  # RunRecord fields known at the start
        self.scene = {k: v for k, v in scene.items() if k != "type"}
        self.samples: list[dict] = []
        self.events: dict[str, list] = {
            "overlay": [],
            "lcd": [],
            "controller_screen": [],
            "drawings": [],
        }
        self.next_t = 0.0
        self.period = TAPE_PERIOD_S
        self.drawn = -1  # the version of the drawings last kept
        self.drawn_shapes = 0
        self.next_drawing_t = 0.0
        self.drawing_period = TAPE_PERIOD_S
        self.finished = False

    def due(self, t: float) -> bool:
        return not self.finished and t >= self.next_t - 1e-9

    def sample(self, frame: dict, overlay: dict, drawings=None) -> None:
        """Keep a frame (``frames.frame_of``) and anything that changed since the last,
        the robot code's drawings (``vexsim.runtime.drawing.Drawings``) included."""
        t = frame["t"]
        sample = {
            k: v
            for k, v in frame.items()
            if k not in ("type", "state", "speed", "rate", "lcd", "controller_screen")
        }
        self.samples.append(sample)
        self._event("overlay", t, {"path": overlay["path"], "target": overlay["target"]})
        self._event("lcd", t, frame["lcd"])
        self._event("controller_screen", t, frame["controller_screen"])
        if drawings is not None:
            self._drawings(t, drawings)
        self.next_t = t + self.period
        if len(self.samples) > MAX_SAMPLES:  # a long session: keep all of it, more coarsely
            self.samples = self.samples[::2]
            self.period *= 2

    def _drawings(self, t: float, drawings) -> None:
        if drawings.version == self.drawn or t < self.next_drawing_t - 1e-9:
            return
        self.drawn = drawings.version
        layers = packed(drawings.snapshot())  # a cloud of points as one shape
        events = self.events["drawings"]
        if (events[-1][1] if events else {}) == layers:  # nothing drawn is how a tape starts
            return
        events.append([t, layers])
        self.drawn_shapes += count(layers)
        self.next_drawing_t = t + self.drawing_period
        if self.drawn_shapes > MAX_DRAWN:  # robot code that draws a lot: keep it more coarsely
            events[:] = events[::2]
            self.drawn_shapes = sum(count(layers) for _, layers in events)
            self.drawing_period *= 2

    def _event(self, name: str, t: float, value) -> None:
        events = self.events[name]
        if not events or events[-1][1] != value:
            events.append([t, value])

    def finish(
        self,
        ended: Ended,
        message: str | None,
        *,
        duration: float,
        recorder=None,
        console: list[str] = (),
        follow_start: float | None = None,
        physics: str | None = None,
        assumes: dict[str, str] | None = None,
        routine: dict[str, Any] | None = None,
        reported: dict[str, Any] | None = None,
        robot_log=None,
        derated_s: float | None = None,
        cpu: dict[str, Any] | None = None,
    ) -> RunRecord:
        """Write the run's folder (once) and return its record. ``reported``: the motions its
        code reported and its periods, as ``vexsim run --motions`` writes them; ``robot_log``:
        what its sensors read (a ``vexsim.calibration.log.RobotLog``), for a run asked to log
        them; ``cpu``: the profile of a run that measured its code's time, or was charged."""
        self.finished = True
        self.folder.mkdir(parents=True, exist_ok=True)
        # while the program ran the robot, as a sweep measures it and `vexsim run` prints it:
        # before that, code may report a pose it hasn't been told yet (0, 0 at start-up)
        error = None
        if recorder is not None and recorder.rows:
            error = recorder.pose_error(ACTIVE_PHASES)
        record = RunRecord(
            **self.record,
            duration=round(duration, 3),
            ended=ended,
            message=message,
            pose_error=None if error is None else PoseErrorSummary(**_rounded(vars(error))),
            samples=len(self.samples),
            follow_start=None if follow_start is None else round(follow_start, 4),
            physics=physics or None,
            assumes=assumes or None,
            derated_s=None if derated_s is None else round(derated_s, 3),
            cpu_costs=bool(cpu and cpu.get("costs")),
        )
        tape = {"scene": self.scene, "samples": self.samples, "events": self.events}
        with gzip.open(self.folder / "tape.json.gz", "wt", encoding="utf-8") as f:
            json.dump(finite(tape), f, separators=(",", ":"))
        if recorder is not None and recorder.rows:
            recorder.write_csv(self.folder / "telemetry.csv.gz")
        (self.folder / CONSOLE_FILE).write_text(
            "".join(f"{line}\n" for line in console), encoding="utf-8"
        )
        if routine is not None:
            (self.folder / MOTIONS_FILE).write_text(json.dumps(finite(routine)), encoding="utf-8")
        if reported is not None:
            (self.folder / REPORTED_FILE).write_text(json.dumps(finite(reported)), encoding="utf-8")
        if robot_log is not None:
            robot_log.write(self.folder / ROBOT_LOG_FILE)
        if cpu is not None:
            from vexsim.bridge.cpu import write

            write(self.folder / CPU_FILE, finite(cpu))
        _write_record(self.folder, record)  # last: a run with a record has all of its files
        return record


def _rounded(values: dict) -> dict:
    return {k: round(float(v), 3) for k, v in values.items()}


def _write_record(folder: Path, record: RunRecord) -> None:
    path = folder / "run.json"
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(record.model_dump_json(indent=2), encoding="utf-8")
    temporary.replace(path)


def prune(root: Path, keep: int = KEEP) -> list[str]:
    """Delete all but the newest ``keep`` runs (and the kept ones); returns the ids gone."""
    gone = []
    for record in list_runs(root)[keep:]:
        if not record.kept:
            shutil.rmtree(root / record.id, ignore_errors=True)
            gone.append(record.id)
    return gone


# --- reading (in the server) -----------------------------------------------------------------


def list_runs(root: Path) -> list[RunRecord]:
    """Every recorded run, newest first (folders that don't read are skipped)."""
    records = []
    if root.is_dir():
        for folder in root.iterdir():
            if _ID.match(folder.name) and (folder / "run.json").is_file():
                try:
                    records.append(read_record(root, folder.name))
                except (OSError, ValueError, ValidationError):
                    continue
    return sorted(records, key=lambda r: r.created, reverse=True)


def read_record(root: Path, run_id: str) -> RunRecord:
    path = run_dir(root, run_id) / "run.json"
    return RunRecord.model_validate_json(path.read_text(encoding="utf-8"))


def update_record(root: Path, run_id: str, *, kept: bool | None = None, name=None) -> RunRecord:
    record = read_record(root, run_id)
    changes = {k: v for k, v in (("kept", kept), ("name", name)) if v is not None}
    record = record.model_copy(update=changes)
    _write_record(run_dir(root, run_id), record)
    return record


def delete_run(root: Path, run_id: str) -> None:
    folder = run_dir(root, run_id)
    if not folder.is_dir():
        raise FileNotFoundError(run_id)
    shutil.rmtree(folder)


def read_console(root: Path, run_id: str) -> list[str]:
    path = run_dir(root, run_id) / CONSOLE_FILE
    return path.read_text(encoding="utf-8").splitlines() if path.is_file() else []


def console_path(root: Path, run_id: str) -> Path:
    """Where a run's console is kept (raises ValueError for what isn't a run id)."""
    return run_dir(root, run_id) / CONSOLE_FILE


def read_reported(root: Path, run_id: str) -> dict | None:
    """The motions a recorded run's code reported and how each of its periods ended, as
    ``vexsim run --motions`` writes them (``MotionsReport``). A run recorded before runs kept
    them has them from its motions.json, if its steps were those motions (not a route's);
    None if it has neither."""
    folder = run_dir(root, run_id)
    try:
        return json.loads((folder / REPORTED_FILE).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    routine = read_motions(root, run_id)
    if routine is None or routine.get("route"):
        return None
    return {"motions": routine.get("steps", []), "periods": routine.get("periods", [])}


def list_files(root: Path, run_id: str) -> list[dict[str, Any]]:
    """What a recorded run left besides its record (``RunFile``): the robot log it recorded,
    the time its code took, and each file its code wrote to its SD card (``sd/``: what it
    opened under /usd/), each found as the workspace's list finds a file (a robot log, an MCL
    log, CPU costs, or another), named
    both in the run's folder (``name``) and as the workspace names it (``path``, in
    .vexsim/runs), and for a log, whether it plays on the field and a run can follow it
    (``vexsim.app.logtape.how_it_plays``). Raises FileNotFoundError for a run that isn't
    recorded, ValueError for what isn't a run id."""
    from vexsim.app.logtape import how_it_plays
    from vexsim.app.workspace import Workspace

    folder = run_dir(root, run_id)
    if not (folder / "run.json").is_file():
        raise FileNotFoundError(run_id)
    inside, card = folder.resolve(), folder / SD_DIR
    on_card = () if card.is_symlink() else _files_in(card)  # (a card that's a link isn't its own)
    reader = Workspace(folder)  # (what it lists is read as the workspace's files are)
    listed = []
    for path in itertools.chain([folder / ROBOT_LOG_FILE, folder / CPU_FILE], on_card):
        if path.is_symlink() or not path.is_file() or inside not in path.resolve().parents:
            continue  # (the code's own files only: a link could lead out of the run)
        if len(listed) == MAX_FILES:
            break
        item = reader.classify(path)
        kind = item.kind if item is not None and item.kind in LISTED else "other"
        plays = "pose" if kind == "mcllog" else how_it_plays(path) if kind == "robotlog" else None
        name = path.relative_to(folder).as_posix()
        listed.append(
            {
                "name": name,
                "path": f"{RUNS_DIR}/{run_id}/{name}",
                "kind": kind,
                "detail": item.detail if item is not None and kind != "other" else "",
                "size": path.stat().st_size,
                "plays": plays is not None,
                "followable": plays == "pose",
            }
        )
    return listed


def _files_in(folder: Path) -> Iterator[Path]:
    """The files in a folder and the folders in it, by name, its links to folders not
    followed."""
    for top, dirs, names in os.walk(folder):
        dirs.sort()
        yield from (Path(top) / name for name in sorted(names))


def run_file(root: Path, run_id: str, name: str) -> Path:
    """A file in a run's folder, by its name there (``sd/mcl_log1.1239e``): raises ValueError
    for a name that leads out of the folder, FileNotFoundError if there's no such file."""
    folder = run_dir(root, run_id).resolve()
    path = (folder / name).resolve()
    if folder not in path.parents:
        raise ValueError(f"{name} isn't in run {run_id}")
    if not path.is_file():
        raise FileNotFoundError(name)
    return path


def read_motions(root: Path, run_id: str) -> dict | None:
    """How a recorded run's routine went (its motions.json); None if it has none (a run with
    no routine, or one recorded before runs kept it)."""
    path = run_dir(root, run_id) / MOTIONS_FILE
    try:
        return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else None
    except (OSError, ValueError):
        return None


def read_tape(root: Path, run_id: str) -> dict:
    with gzip.open(run_dir(root, run_id) / "tape.json.gz", "rt", encoding="utf-8") as f:
        return json.load(f)


def telemetry_path(root: Path, run_id: str) -> Path:
    return run_dir(root, run_id) / "telemetry.csv.gz"


def telemetry_columns(path: Path, points: int = PLOT_POINTS) -> dict:
    """A telemetry log as columns for plots: at most ``points`` rows, every column, the
    pose error (in, deg) when there's an estimate, and where each phase begins."""
    import numpy as np

    from vexsim.runtime.recorder import Log

    log = Log.read(path)
    stride = max(1, math.ceil(len(log) / points))
    rows = slice(None, None, stride)
    columns = {c: _column(log[c][rows]) for c in log.columns}
    dx, dy = log["x_in"] - log["est_x_in"], log["y_in"] - log["est_y_in"]
    with np.errstate(invalid="ignore"):  # (an older log's infinite heading: no number)
        turn = (log["heading_deg"] - log["est_heading_deg"] + 180.0) % 360.0 - 180.0
    columns["error_in"] = _column(((dx**2 + dy**2) ** 0.5)[rows])
    columns["error_deg"] = _column(abs(turn)[rows])
    phases, last = [], None
    for t, phase in zip(log["time_s"], log.phase, strict=True):
        if phase != last:
            phases.append([round(float(t), 3), phase])
            last = phase
    return {"columns": columns, "phases": phases}


def _column(values) -> list:
    return [None if not math.isfinite(v) else round(float(v), 4) for v in values]


# --- a telemetry log as a tape ---------------------------------------------------------------


def replay_of(
    log_path: Path, config, field, robot_path: str | None, log_name: str | None = None
) -> dict:
    """A telemetry log (``vexsim run --record``) as a tape and plot columns, drawn with
    ``config`` on ``field``: the poses, estimate, speed, battery, motors and mechanisms
    move; wheels show no slip, and pieces stay where the field config puts them.
    ``log_name``: the log as the user names it (in the command), if not its file name.
    ``config`` None (and ``robot_path``): no robot to draw it with, only its plots need none;
    a stand-in is drawn (``frames.stand_in_robot``), with the mechanisms the log has."""
    from vexsim.app.frames import preview_of
    from vexsim.runtime.recorder import BASE_COLUMNS, Log

    log = Log.read(log_path)
    logged = [  # (a mechanism's output angle: recorder.py; a motor's columns don't end so)
        c[: -len("_deg")] for c in log.columns if c.endswith("_deg") and c not in BASE_COLUMNS
    ]
    preview = preview_of(config, field, logged)
    robot = preview["robot"]
    ports = log.motor_ports
    names = [m["name"] for m in robot["mechanisms"]]
    rows = range(0, len(log), max(1, round(TAPE_PERIOD_S / 0.01)))  # the log: every 10 ms
    still = {"analog": {"LEFT_X": 0, "LEFT_Y": 0, "RIGHT_X": 0, "RIGHT_Y": 0}, "digital": []}
    samples = []
    for i in rows:
        x, y, heading = (float(log[c][i]) for c in ("x_in", "y_in", "heading_deg"))
        est = [float(log[c][i]) for c in ("est_x_in", "est_y_in", "est_heading_deg")]
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        samples.append(
            {
                "t": round(float(log["time_s"][i]), 3),
                "phase": log.phase[i],
                "pose": [round(x, 3), round(y, 3), round(heading, 2)],
                "estimate": [round(v, 3) for v in est] if all(map(math.isfinite, est)) else None,
                "speed_in_s": round(float(log["speed_in_s"][i]), 2),
                "battery": [round(float(log["battery_v"][i]), 2), float(log["battery_soc"][i])],
                "wheels": [
                    [
                        round(x + c * w["x"] - s * w["y"], 3),
                        round(y + s * w["x"] + c * w["y"], 3),
                        round(heading + w["heading"], 2),
                        0.0,
                        0.0,
                    ]
                    for w in robot["wheels"]
                ],
                "distance": {},
                "pieces": preview["pieces"],
                "contacts": [],
                "motors": [
                    [
                        p,
                        round(float(log[f"motor{p}_current_a"][i]), 2),
                        round(float(log[f"motor{p}_temp_c"][i]), 1),
                        False,
                    ]
                    for p in ports
                ],
                "controller": still,
                "imu": {},
                "gps": {},
                "mechanisms": [
                    round(float(log[f"{n}_deg"][i]), 1) if f"{n}_deg" in log.columns else 0.0
                    for n in names
                ],
                "period_left": None,
            }
        )
    first = samples[0]["pose"] if samples else [0.0, 0.0, 0.0]
    shown = log_name or log_path.name
    scene = {
        "robot": robot,
        "field": preview["field"],
        "mode": "replay",
        "start": first,
        "seed": 0,
        "spec": RunSpec(robot=robot_path or "").model_dump(mode="json"),
        # (plotted alone: `vexsim plot` draws its charts, which need no robot)
        "command": f"vexsim replay {robot_path} {shown}"
        if robot_path
        else f"vexsim plot {shown} --out {Path(shown).stem.removesuffix('.csv')}.png",
        "run_id": None,
    }
    events = {"overlay": [], "lcd": [], "controller_screen": []}
    return {
        "name": f"{log_path.name} (replay)",
        "tape": finite({"scene": scene, "samples": samples, "events": events}),
        "telemetry": telemetry_columns(log_path),
    }


# --- an MCL log as a tape --------------------------------------------------------------------


def mcl_tape(path: Path, shown: str) -> dict:
    """A robot's MCL log (``vexsim.mcllog``) to play on the field (``MclLogTape``): its
    estimate and, as drawings, each update's rays, particles and spread. ``shown``: the log's
    path as the user names it. Raises MclLogError if it doesn't read."""
    from vexsim.mcllog import MclLog

    log = MclLog.read(path)
    times = [round(t, 4) for t in log.times()]
    return finite(
        {
            "kind": "mcl",
            "name": log.name,
            "path": shown,
            "summary": log.summary(),
            "times": times,
            "estimate": [[round(x, 3), round(y, 3), round(h, 2)] for x, y, h in log.estimates()],
            "drawings": [
                [t, packed(log.drawings(u))] for t, u in zip(times, log.updates, strict=True)
            ],
        }
    )
