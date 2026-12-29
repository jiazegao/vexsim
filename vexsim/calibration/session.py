"""A calibration session's logs, gathered into a folder with what each one is (phase 14.4).

    SESSION/
      session.yaml   the robot, the field, and each run: its log, test and run, how it
                     ended, its warnings and quality, and whether the fit uses it
      runs/          the logs, named as the program named them (vexsim_0007_straight.csv)
      report/        what vexsim calibrate found (calibration/session_fit.py)

``collect(session, files)`` copies in the logs of the calibration program (calibration/
program.py) that aren't there yet, and checks each: that it's the session robot's, how it
ended, what it warned of. ``vexsim calibration collect SESSION`` takes them from the SD card
(``--from-card`` finds it), a folder (``--from``), or over USB as they arrive (``--usb``,
around ``pros terminal``). session.yaml is the students' to edit too: ``use: false`` leaves a
run out of the fit.
"""

from __future__ import annotations

import hashlib
import os
import re
import string
import subprocess
import sys
import threading
from collections.abc import Callable, Iterable, Iterator
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

from vexsim.calibration.log import BEGIN, END, RobotLog

PROS_ENV = "VEXSIM_PROS"  # the PROS CLI collecting over USB runs (default: pros, on PATH)

PROGRAM = "vexsim calibration"  # the program's logs say so (info "program")
NUMBERED = re.compile(r"(?:vexsim|usb)_(\d+)_")  # a log's file, by the number it was given
TURN_SLACK = 0.05  # an IMU turns run more than 5% from 10 turns wasn't 10 turns
HEADER = (
    "# A calibration session (vexsim calibration collect adds its runs; vexsim calibrate fits\n"
    "# them). Set a run's use: false to leave it out of the fit.\n"
)


@dataclass
class Run:
    """One log of the session, and what to make of it."""

    file: str  # in runs/
    test: str  # the program's test (device_check, free_spin, ..., straight, sweep_1)
    run: int
    name: str  # the log's own name
    started_ms: int  # by the brain's clock, which begins again with the program
    ended: str  # "finished", or why it stopped
    quality: str  # "good", or what's wrong with it
    use: bool  # whether the fit uses it
    warnings: list[str] = field(default_factory=list)
    collected: str = ""  # when it came into the session ("": not known)

    def to_dict(self) -> dict:
        return {k: v for k, v in asdict(self).items() if v or k not in ("warnings", "collected")}

    def made(self) -> tuple:
        """What puts the session's runs in the order they were made in. The brain's clock begins
        again each time the program does, but the logger goes on numbering its files, and a card
        that has been emptied, whose numbers may begin again, is collected later."""
        number = NUMBERED.match(self.file)
        return self.collected, int(number[1]) if number else 0, self.started_ms, self.file


@dataclass
class Session:
    folder: Path
    robot: str | None = None  # the robot's name, from its logs
    runs: list[Run] = field(default_factory=list)
    field_name: str | None = None  # the field's name, from its logs
    practice: bool = (
        False  # its runs are the simulated student's (the app's practice), not a robot's
    )

    @property
    def runs_dir(self) -> Path:
        return self.folder / "runs"

    @property
    def file(self) -> Path:
        return self.folder / "session.yaml"

    @classmethod
    def open(cls, folder: str | Path) -> Session:
        """The session in ``folder``, or a new one if it has none yet."""
        folder = Path(folder)
        path = folder / "session.yaml"
        if not path.is_file():
            return cls(folder)
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        runs = [
            Run(**{k: v for k, v in r.items() if k in Run.__dataclass_fields__})
            for r in data.get("runs") or []
        ]
        return cls(folder, data.get("robot"), runs, data.get("field"), bool(data.get("practice")))

    def save(self) -> Path:
        """Write session.yaml, whole or not at all (a new file, then moved over the old)."""
        self.folder.mkdir(parents=True, exist_ok=True)
        runs = self.in_order()
        data: dict = {"robot": self.robot, "field": self.field_name}
        if self.practice:
            data["practice"] = True
        data["runs"] = [r.to_dict() for r in runs]
        text = yaml.safe_dump(data, sort_keys=False, width=200, default_flow_style=None)
        partial = self.file.with_name(self.file.name + ".new")
        partial.write_text(HEADER + text, encoding="utf-8", newline="\n")
        os.replace(partial, self.file)
        return self.file

    def in_order(self) -> list[Run]:
        """The runs, oldest first."""
        return sorted(self.runs, key=Run.made)

    def check_logs(self, test: str | None = None) -> None:
        """Raises OSError, saying what to do, where the log of a run the fit uses (of one test, if
        given) is gone."""
        used = [run.file for run in self.runs if run.use and test in (None, run.test)]
        gone = [file for file in used if not (self.runs_dir / file).is_file()]
        if gone:
            are, them, runs = ("is", "it", "run") if len(gone) == 1 else ("are", "them", "runs")
            raise FileNotFoundError(
                f"{', '.join(gone)} {are} gone from the session's runs folder: put {them} back, or "
                f"leave the {runs} out of the fit (use: false in session.yaml)"
            )

    def logs(self, test: str | None = None, *, used: bool = True) -> list[tuple[Run, RobotLog]]:
        """The session's runs (of one test, if given) and their logs, oldest first; only those
        the fit uses, unless ``used`` is False (then one that's gone is left out). Raises OSError
        where one the fit uses is gone."""
        self.check_logs(test)
        out = []
        for run in self.in_order():
            path = self.runs_dir / run.file
            if test in (None, run.test) and (run.use or (not used and path.is_file())):
                out.append((run, RobotLog.read(path)))
        return out


# --- collecting ------------------------------------------------------------------------------


def check(log: RobotLog) -> tuple[str, bool, list[str]]:
    """A calibration log's quality ("good", or what's wrong), whether the fit should use it,
    and its warnings."""
    info = log.info
    warnings = [v for k, v in info.items() if k == "warning"]
    warnings += [text for _, text in log.marks if text == "slowed suddenly"]
    ended = info.get("ended", "")
    test = info.get("test", "")
    if ended.startswith("stopped"):
        return ended, False, warnings
    if ended != "finished":
        return "it didn't finish (the program was stopped?)", False, warnings
    if test == "device_check" and info.get("check") != "passed":
        return "the device check failed", False, warnings
    if test == "imu_turns":
        turned = _turned(log)
        if turned is None or abs(abs(turned) / 3600.0 - 1) > TURN_SLACK:
            shown = "no IMU" if turned is None else f"{abs(turned):.0f} degrees"
            return f"not 10 turns ({shown})", False, warnings
    if "slowed suddenly" in warnings:
        return "it slowed suddenly: did it hit something?", False, warnings
    return "good", True, warnings


def _turned(log: RobotLog) -> float | None:
    ports = log.ports("imu")
    if not ports:
        return None
    rotation = log[f"imu{ports[0]}_deg"]
    known = rotation[np.isfinite(rotation)]
    return float(known[-1] - known[0]) if len(known) > 1 else None


def collect(
    session: Session, paths: Iterable[str | Path], *, say: Callable[[str], None] | None = None
) -> list[Run]:
    """Copy the calibration logs among ``paths`` that the session doesn't have into its
    runs/, check each, and list them in session.yaml; the runs added."""
    say = say or (lambda text: None)
    session.runs_dir.mkdir(parents=True, exist_ok=True)
    have = _digests(session)
    added = []
    now = _now()  # (one for all of them: their numbers say which came first)
    for path in sorted(Path(p) for p in paths):
        data = path.read_bytes()
        digest = _digest(data)
        if digest in have:
            continue
        try:
            log = RobotLog.parse(_text(data))
        except ValueError as exc:
            say(f"{path.name}: not a robot log ({exc})")
            continue
        run = add(session, log, data, path.name, say=say, now=now)
        if run is not None:
            have.add(digest)
            added.append(run)
    session.save()
    return added


def held_beside(session: Session, paths: Iterable[Path]) -> dict[Path, Session]:
    """The logs among ``paths`` that another session in the same folder has (calibration/2026-12-26
    beside 2026-12-28), each with that session: a card holds an earlier session's logs until
    they're moved off it."""
    others = []
    for folder in _children(session.folder.parent):
        if folder.name != session.folder.name and (folder / "session.yaml").is_file():
            try:
                others.append(Session.open(folder))
            except (OSError, AttributeError, TypeError, ValueError, yaml.YAMLError):
                continue  # one that doesn't read has no logs to go by
    theirs = [(other, _digests(other)) for other in others if not other.practice]
    own = _digests(session) if theirs else set()
    held = {}
    for path in paths:
        digest = _digest(path.read_bytes())
        other = next((other for other, logs in theirs if digest in logs), None)
        if other is not None and digest not in own:
            held[path] = other
    return held


def _digests(session: Session) -> set[str]:
    files = [session.runs_dir / run.file for run in session.runs]
    return {_digest(file.read_bytes()) for file in files if file.is_file()}


def add(
    session: Session,
    log: RobotLog,
    data: bytes,
    name: str,
    *,
    say: Callable[[str], None] | None = None,
    now: str | None = None,
) -> Run | None:
    """Add one log to the session (its bytes as they'll be saved, under ``name``, or a name
    like it if that's taken), or put it back where its run's is gone; None if it isn't one of
    the session's. ``now``: when it's collected, unless that's now."""
    say = say or (lambda text: None)
    info = log.info
    if info.get("program") != PROGRAM:
        say(f"{name}: not the calibration program's log; left out")
        return None
    robot = info.get("robot")
    if session.robot is None:
        session.robot = robot
    elif robot != session.robot:
        say(f"{name}: {robot}'s log, not {session.robot}'s; left out")
        return None
    if session.field_name is None:
        session.field_name = info.get("field")
    quality, use, warnings = check(log)
    run = Run(
        file=name,
        test=info.get("test", "?"),
        run=int(info.get("run", "1") or 1),
        name=info.get("name", ""),
        started_ms=int(float(info.get("started_ms", "0") or 0)),
        ended=info.get("ended", "?"),
        quality=quality,
        use=use,
        warnings=warnings,
        collected=now or _now(),
    )
    session.runs_dir.mkdir(parents=True, exist_ok=True)
    for had in session.runs:
        same = (had.test, had.run, had.started_ms) == (run.test, run.run, run.started_ms)
        if same and not (session.runs_dir / had.file).is_file():
            (session.runs_dir / had.file).write_bytes(data)
            say(f"{had.file}: put back: {had.test}, run {had.run}")
            return had
    stem, suffix = Path(name).stem, Path(name).suffix or ".csv"
    taken = {had.file for had in session.runs}
    n = 2
    while run.file in taken or (session.runs_dir / run.file).exists():
        run.file = f"{stem}.{n}{suffix}"
        n += 1
    (session.runs_dir / run.file).write_bytes(data)
    session.runs.append(run)
    say(f"{run.file}: {run.test}, run {run.run}: {quality}")
    return run


def _now() -> str:
    return datetime.now().isoformat(" ", "seconds")


def _digest(data: bytes) -> str:
    return hashlib.sha1(data.replace(b"\r\n", b"\n")).hexdigest()


def _text(data: bytes) -> str:
    return data.decode("utf-8", errors="replace")


# --- where the logs come from -------------------------------------------------------------------

CARD_LOG = re.compile(r"vexsim_\d{4}_.+\.csv$")


def card_logs(folder: Path) -> list[Path]:
    """The logs vexsim's logger saved at the root of a card (or a folder)."""
    try:
        return sorted(p for p in folder.iterdir() if p.is_file() and CARD_LOG.match(p.name))
    except OSError:
        return []


def find_card() -> Path | None:
    """The mounted SD card with vexsim's logs on it: a drive letter on Windows, under
    /Volumes on macOS, /media or /run/media on Linux. With several, the one written last."""
    if sys.platform == "win32":
        candidates = [Path(f"{letter}:\\") for letter in string.ascii_uppercase[3:]]
    elif sys.platform == "darwin":
        candidates = _children(Path("/Volumes"))
    else:
        user = os.environ.get("USER", "")
        candidates = [
            *_children(Path("/media") / user),
            *_children(Path("/run/media") / user),
            *_children(Path("/media")),
            *_children(Path("/mnt")),
        ]
    found = [(p, logs) for p in candidates if (logs := card_logs(p))]
    if not found:
        return None
    return max(found, key=lambda item: max(f.stat().st_mtime for f in item[1]))[0]


def _children(folder: Path) -> list[Path]:
    try:
        return [p for p in folder.iterdir() if p.is_dir()]
    except OSError:
        return []


def framed_logs(lines: Iterable[str]) -> Iterator[str]:
    """Each log framed between ``#vexsim-log begin`` and ``#vexsim-log end`` lines among the
    lines of a terminal, as it ends."""
    body: list[str] | None = None
    for line in lines:
        text = line.rstrip("\r\n")
        if text.strip() == BEGIN:
            body = [text]
        elif body is not None:
            body.append(text)
            if text.strip() == END:
                yield "\n".join(body) + "\n"
                body = None


def from_usb(
    session: Session,
    command: list[str] | None = None,
    *,
    port: str | None = None,
    say: Callable[[str], None] | None = None,
    stop: threading.Event | None = None,
    name_it: str = PROS_ENV,
) -> list[Run]:
    """Run ``pros terminal`` (or ``command``) and add each log the program prints over USB
    (with no card in the brain), until it ends, Ctrl+C or ``stop`` is set; the runs added.
    ``$VEXSIM_PROS`` names the PROS CLI (one program, run without a shell), where ``pros``
    isn't on PATH; ``port``, the brain's serial port, where PROS shouldn't pick one
    (``pros terminal PORT``). If it can't be run, the error says how to name it where this
    was asked from: ``name_it`` (a terminal's way, or the app's)."""
    say = say or (lambda text: None)
    ours = not command  # (pros terminal, as vexsim runs it)
    pros = [os.environ.get(PROS_ENV) or "pros", "terminal", *([port] if port else [])]
    command = command or pros
    added: list[Run] = []
    try:
        process = subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace"
        )
    except OSError as exc:
        why = f"couldn't run {' '.join(command)}: {exc}"
        if ours:
            why += f". Is the PROS CLI installed? Where `pros` isn't on PATH, name it: {name_it}"
        raise OSError(why) from exc
    if stop is not None:  # stopping ends the terminal, and so the reading
        threading.Thread(target=lambda: stop.wait() and process.terminate(), daemon=True).start()
    say(f"listening to {' '.join(command)}: run the tests; Ctrl+C when done")
    try:
        for text in framed_logs(process.stdout):
            log = RobotLog.parse(text)
            name = "usb_{:04d}_{}.csv".format(
                len(session.runs) + 1, _slug(log.info.get("name", "log"))
            )
            run = add(session, log, text.encode("utf-8"), name, say=say)
            if run is not None:
                added.append(run)
                session.save()
    except KeyboardInterrupt:
        pass
    finally:
        process.terminate()
    session.save()
    return added


def _slug(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_") or "log"
