"""The process behind a live simulation: it paces simulated time and streams what happens.

``run_worker`` runs in its own process (``vexsim.app.child``). It gets the run ready (see
``vexsim.app.runspec``), then loops: apply the commands that arrived, advance simulated
time by real time x speed, and about 60 times a second send a frame. Messages out are
dicts with a ``type``:

- ``status``: ``state`` (starting, running, paused, finished, error, stopped), ``message``
- ``scene``: the robot and field (``vexsim.app.frames.scene_of``), after every (re)start
- ``frame``: where everything is (``frame_of``)
- ``overlay``: a Python chassis motion's path and target, when they change
- ``drawings``: what the robot code has drawn on the field, by layer, when it changes
- ``following``: a run that follows a log began to, at ``start`` (simulated seconds)
- ``motions``: how the routine has gone so far (``vexsim.app.frames.routine_of``): its steps
  and periods, whenever one starts or ends
- ``settings``: the settings the program says it reads from its environment
  (``vexsim.runtime.settings``), once it has said them
- ``console``: new lines of program output
- ``error``: ``message``, config ``issues``, ``traceback``
- ``recorded``: a run ended and was written to the workspace's .vexsim/runs (``run``, its
  ``RunRecord``); every (re)start begins a new one (see ``vexsim.app.runs``). Asked to
  (``robot_log``), each also logs the robot's sensors, as ``vexsim run --robot-log`` does.
  A run ends with its program (and what that left going), or at ``seconds`` of simulated
  time whatever its program does, or at ``max_seconds`` with its program still going, as
  ``vexsim run --headless --seconds`` and ``--max-seconds`` end it
- ``sources``: the Python ``files`` in the workspace that the program imported, for the
  session to watch with the run's other files (``vexsim.app.runfiles``)

Commands in are dicts with a ``cmd``: pause, resume, step (``ms``), speed (``value``; 0
or less = as fast as possible), restart, input (``analog``, ``digital``), stop.
"""

from __future__ import annotations

import io
import math
import os
import sys
import time
import traceback
from collections import deque
from typing import Any

FRAME_S = 1 / 60
MAX_LAG_S = (
    0.25  # what a run can owe: slower than asked, it falls behind, and doesn't race to catch up
)
MAX_STEP_MS = 60_000
STEP_MS = 10  # simulated at a time, between looks at the clock


class RemoteInput:
    """Controller input from the UI (keyboard, gamepad, on-screen controller)."""

    def __init__(self) -> None:
        self.analog: dict[str, float] = {}
        self.digital: set[str] = set()

    def set(self, analog: dict[str, float], digital) -> None:
        self.analog = {str(k): float(v) for k, v in analog.items()}
        self.digital = {str(b) for b in digital}

    def poll(self, time_s: float) -> tuple[dict[str, float], set[str]]:
        return dict(self.analog), set(self.digital)


class _ConsoleStream(io.TextIOBase):
    """sys.stdout/stderr for the robot program: whole lines go to the UI's console."""

    def __init__(self, emit) -> None:
        self._emit = emit
        self._partial = ""

    def writable(self) -> bool:
        return True

    def write(self, text: str) -> int:
        lines = (self._partial + text).split("\n")
        self._partial = lines.pop()
        if lines:
            self._emit(lines)
        return len(text)

    def flush(self) -> None:
        if self._partial:
            self._emit([self._partial])
            self._partial = ""


class Worker:
    def __init__(
        self,
        conn,
        spec: dict,
        base: str | None,
        executable: str | None,
        name: str | None = None,
        robot_log: bool = False,
        seconds: float | None = None,
        max_seconds: float | None = None,
        speed: float = 1.0,
    ):
        from vexsim.app.runs import runs_root

        self.conn = conn
        self.spec_data = spec
        self.base = base
        self.executable = executable
        self.name = name  # what to call the runs (a saved run's name)
        self.robot_log = robot_log  # each run logs the robot's sensors, as vexsim's logger does
        self.seconds = seconds  # each run lasts exactly this long, whatever its program does
        self.max_seconds = max_seconds  # or gives up on its program after this long
        self.logger = None  # the current run's (vexsim.calibration.record.RobotLogger), if so
        self.runs = runs_root(base) if base else None  # where runs are recorded; None: not
        self.tape = None  # the current run's TapeRecorder
        self.console_log: list[str] = []  # the current run's console, for its record
        self.sim = None
        self.factory = None
        self.mode = ""
        self.input = None
        self.state = "starting"
        self.speed: float = math.inf if speed <= 0 else speed  # math.inf: as fast as possible
        self.stopping = False
        self.console_sent = 0
        self.overlay_key: Any = None
        self.drawn = -1  # the version of the robot code's drawings last sent
        self.route = None  # the route the run runs (app.routes.Route), if it runs one
        self.program_over: float | None = None  # when the program finished, while a motion goes on
        self.program = None  # the program's folder (a PROS project) or file (Python), if any
        self.settings_sent = 0  # the version of the program's settings last sent
        self.routine: Any = None  # the version of the routine's steps and periods last sent
        self.following: float | None = None  # when the run began following its log, as sent
        self.warnings: list[str] = []  # about the start, for the console
        self.debt = 0.0  # simulated seconds owed to real time
        self.rate_samples: deque[tuple[float, float]] = deque(maxlen=90)

    # --- messages --------------------------------------------------------------------------

    def send(self, message: dict) -> None:
        try:
            self.conn.send(message)
        except (OSError, EOFError):
            self.stopping = True  # the server is gone

    def status(self, state: str, message: str | None = None) -> None:
        self.state = state
        self.send({"type": "status", "state": state, "message": message, "mode": self.mode})
        if state in ("paused", "finished", "error"):
            self.send_frame()  # exactly where it stopped

    def error(self, message: str, *, issues=(), trace: str | None = None) -> None:
        self.send(
            {
                "type": "error",
                "message": message,
                "issues": [
                    {"severity": i.severity, "location": i.location, "message": i.message}
                    for i in issues
                ],
                "traceback": trace,
            }
        )
        self.status("error", message)
        self.finish_run("error", message)

    def console(self, lines: list[str]) -> None:
        if lines:
            lines = [str(line) for line in lines]
            self.console_log.extend(lines)
            self.send({"type": "console", "lines": lines})

    # --- getting ready ---------------------------------------------------------------------

    def prepare(self) -> bool:
        from vexsim.app.runspec import (
            RunError,
            RunSpec,
            check,
            program_factory,
            simulation_factory,
        )
        from vexsim.runtime.simulation import ScriptedInput

        loaded = set(sys.modules)
        try:
            spec = RunSpec.model_validate(self.spec_data)
            prepared = check(spec, self.base)
            self.route = prepared.steps  # (a route's, or an FBLib routine's run by its name)
            self.program = prepared.project or prepared.program_file
            try:
                make_program, self.mode = program_factory(prepared, self.executable)
            finally:
                self.send_sources(loaded)  # a program that failed to import is watched too
            if prepared.spec.input:
                self.input = ScriptedInput.from_csv(prepared.spec.input)
            else:
                self.input = RemoteInput()
            self.factory = simulation_factory(
                prepared,
                make_program,
                self.mode,
                input_source=self.input,
                echo=None,
                on_create=self.log_sensors if self.robot_log else None,
            )
        except RunError as exc:
            self.error(exc.message, issues=exc.issues)
            return False
        except Exception as exc:  # the robot program failed to import, say
            self.error(f"{type(exc).__name__}: {exc}", trace=traceback.format_exc())
            return False
        self.command_line = spec.command_line()
        self.warnings = [
            f"warning: {w.message}" for w in prepared.warnings if w.location == "start"
        ]
        return True

    def log_sensors(self, sim) -> None:
        """Log what the new run's robot's sensors read, as ``vexsim run --robot-log`` does,
        for its first ``ROBOT_LOG_LIMIT_S`` (a long session's log would fill the memory)."""
        from vexsim.app.runs import ROBOT_LOG_LIMIT_S
        from vexsim.calibration.record import RobotLogger

        logger = RobotLogger(sim.robot, sim.sensors, limit_s=ROBOT_LOG_LIMIT_S)
        self.logger = logger.attach(sim.world)

    def send_sources(self, before: set[str]) -> None:
        """Tell the session which of the workspace's Python files the program imported:
        a change to one of them is a change to the run."""
        from vexsim.app.runfiles import imported_from

        if self.base:
            files = imported_from(self.base, before)
            if files:
                self.send({"type": "sources", "files": files})

    def create(self) -> bool:
        """A fresh simulation from the start; False if it failed (reported)."""
        from vexsim.app.frames import scene_of
        from vexsim.app.runs import new_run_id

        self.finish_run("restarted")  # the run before, if any
        self.close_sim()
        self.console_sent = 0
        self.overlay_key = None
        self.drawn = -1
        self.routine = None
        self.settings_sent = 0
        self.program_over = None
        self.following = None
        self.debt = 0.0
        self.rate_samples.clear()
        self.console_log = []
        self.logger = None
        run_id = folder = None
        if self.runs is not None:
            run_id = new_run_id()
            folder = self.runs / run_id
            try:
                folder.mkdir(parents=True, exist_ok=True)
                # the robot's SD card: a fresh one in the run's folder, unless the run names
                # its own (a folder of the workspace's, kept from run to run)
                named = self.spec_data.get("sd") or "VEXSIM_SD_DIR" in self.spec_data.get("env", {})
                if not named:
                    (folder / "sd").mkdir(exist_ok=True)
                    os.environ["VEXSIM_SD_DIR"] = str(folder / "sd")
            except OSError as exc:
                self.console([f"warning: this run isn't recorded: {exc}"])
                run_id = folder = None
        try:
            self.sim = self.factory()
        except Exception as exc:
            self.sim = None
            self.error(f"{type(exc).__name__}: {exc}", trace=traceback.format_exc())
            return False
        scene = scene_of(
            self.sim, mode=self.mode, spec=self.spec_data, command=self.command_line, run_id=run_id
        )
        self.send(scene)
        if folder is not None:
            self.start_tape(run_id, folder, scene)
        self.console(self.warnings)
        self.status("running")
        self.send_frame()
        return True

    # --- recording -------------------------------------------------------------------------

    def start_tape(self, run_id: str, folder, scene: dict) -> None:
        from vexsim.app.runs import TapeRecorder, default_name
        from vexsim.app.runspec import RunSpec

        spec = RunSpec.model_validate(self.spec_data)
        robot = scene["robot"]["name"]
        record = {
            "id": run_id,
            "name": self.name or default_name(spec, robot),
            "created": time.time(),
            "spec": spec,
            "command": self.command_line,
            "mode": self.mode,
            "robot": robot,
            "field": scene["field"]["name"],
        }
        self.tape = TapeRecorder(folder, record, scene)
        self.record_sample()

    def record_sample(self) -> None:
        from vexsim.app.frames import frame_of, overlay_of

        sim = self.sim
        if self.tape is not None and sim is not None:
            frame = frame_of(sim, state=self.state, speed=None, rate=0.0)
            self.tape.sample(frame, overlay_of(sim), sim.drawings)

    def finish_run(self, ended: str, message: str | None = None) -> None:
        """Write the current run's record (once), and tell the server."""
        from vexsim.app.runs import ROBOT_LOG_LIMIT_S, prune

        tape, sim = self.tape, self.sim
        if tape is None or tape.finished or sim is None:
            return
        try:  # its program stops with it: what it saves then (a log still running) is the run's
            sim.close()
        except Exception:
            pass
        self.flush_console()
        logger = self.logger
        if logger is not None and logger.full:
            kept = f"{ROBOT_LOG_LIMIT_S / 60:g} min"
            self.console([f"robot_log.csv has the run's first {kept}, the most a run's log keeps"])
        try:
            if sim.world.time > tape.samples[-1]["t"]:
                self.record_sample()  # where it ended
            if getattr(sim.program, "cpu_report", None):
                self.routine = None  # one last update with the completed CPU profile
            self.send_routine()  # (how its last motion ended, for a viewer still watching)
            robot_log = logger.named(self.program) if logger is not None and logger.rows else None
            reported = {
                "motions": sim.motions.rows(),
                "periods": [period.row() for period in sim.motions.periods],
            }  # (as `vexsim run --motions` writes them)
            if profile := getattr(sim.program, "cpu_report", None):
                reported["cpu"] = profile
            record = tape.finish(
                ended,
                message,
                duration=sim.world.time,
                routine=self.routine_now(),
                reported=reported,
                recorder=sim.recorder,
                console=self.console_log,
                follow_start=getattr(sim.input_source, "start_s", None),
                physics=sim.robot.step_name,  # the step its robot took ("" if it took none)
                assumes=sim.assumptions,
                robot_log=robot_log,
                derated_s=sim.robot.derated_s,
                cpu=profile,
            )
            prune(self.runs)
        except (OSError, ValueError) as exc:
            tape.finished = True
            self.console([f"warning: couldn't record this run: {exc}"])
            return
        self.send({"type": "recorded", "run": record.model_dump(mode="json")})

    def close_sim(self) -> None:
        if self.sim is not None:
            try:
                self.sim.close()
            except Exception:
                pass
            self.sim = None

    # --- the loop --------------------------------------------------------------------------

    def run(self) -> None:
        if self.prepare():
            self.create()
        next_frame = time.perf_counter()
        last = next_frame
        while not self.stopping:
            if self.state != "running":
                timeout = 0.5  # idle: wait for a command
            elif math.isinf(self.speed) or self.debt >= STEP_MS / 1000:
                timeout = 0.0  # as fast as possible, or behind the speed asked: no waiting
            else:
                timeout = max(0.0, next_frame - time.perf_counter())
            try:
                while self.conn.poll(timeout):
                    self.handle(self.conn.recv())
                    timeout = 0.0
                    if self.stopping:
                        break
            except (EOFError, OSError):
                break  # the server is gone
            now = time.perf_counter()
            wall_dt, last = now - last, now
            if self.state != "running":
                next_frame = now
                continue
            self.advance(wall_dt)
            if self.state == "running" and time.perf_counter() >= next_frame:
                self.send_frame()
                next_frame = max(next_frame + FRAME_S, time.perf_counter())
        self.finish_run("stopped")
        self.close_sim()
        self.status("stopped")

    def advance(self, wall_dt: float) -> None:
        """Simulate the time real time owes (x speed), for most of a frame's time at most.

        A speed this computer can't reach then runs as fast as it can at a full frame rate
        (what's still owed, MAX_LAG_S of it at most, waits for the next frame), where
        simulating all that's owed at once would show a few frames a second."""
        deadline = time.perf_counter() + FRAME_S * 0.8
        if math.isinf(self.speed):
            while self.state == "running" and time.perf_counter() < deadline:
                self.step(STEP_MS)
            return
        self.debt = min(self.debt + wall_dt * self.speed, MAX_LAG_S)
        owed = int(self.debt * 1000)
        while owed > 0 and self.state == "running":
            ms = min(owed, STEP_MS)
            self.step(ms)
            owed -= ms
            self.debt -= ms / 1000
            if time.perf_counter() >= deadline:
                break

    def step(self, ms: int) -> None:
        """Advance ``ms`` simulated milliseconds, stopping at the end of the program."""
        from vexsim.bridge.host import HostError

        sim = self.sim
        if sim is None:
            return
        tape = self.tape
        end = None
        try:
            for _ in range(ms):
                sim.world.step()
                if tape is not None and tape.due(sim.world.time):
                    self.record_sample()
                end = self.end_of(sim)
                if end is not None:
                    break
        except HostError as exc:
            self.flush_console()
            self.error(str(exc))
            return
        except Exception as exc:
            self.flush_console()
            self.error(f"{type(exc).__name__}: {exc}", trace=traceback.format_exc())
            return
        if end is not None and self.state in ("running", "paused"):
            self.flush_console()
            ended, message = end
            self.status("finished", message)
            self.finish_run(ended, message)

    def end_of(self, sim) -> tuple[str, str] | None:
        """How the run ends now, if it does (how its record says it ended, and in words): at
        ``seconds``, whatever its program does; with its program (``over``); or at
        ``max_seconds``, given up on with its program still going. As ``vexsim run --headless``
        ends it, with ``--seconds`` or ``--max-seconds``."""
        t = sim.world.time
        if self.seconds is not None:
            done = t >= self.seconds - 1e-9
            return ("finished", f"{sim.mode} stopped at {t:.2f} s, as asked") if done else None
        if self.over(sim):
            return "finished", f"{sim.mode} finished at {t:.2f} s"
        if self.max_seconds is not None and t >= self.max_seconds - 1e-9:
            if sim.finished:  # (only what its program left going was: no more waiting for it)
                return "finished", f"{sim.mode} finished at {t:.2f} s"
            still = "the program was still running"
            return "stopped", f"stopped after {self.max_seconds:g} s ({still})"
        return None

    def over(self, sim) -> bool:
        """Whether the run is over: its program has finished, and so has what it left going (a
        route's last motion, or one its code reported: autonomous() may return while one goes
        on), or that hasn't ended in LAST_MOTION_S. As ``vexsim run --headless`` waits for it."""
        from vexsim.runtime.motions import LAST_MOTION_S

        if not sim.finished:
            return False
        if self.program_over is None:
            self.program_over = sim.world.time
        record = getattr(sim.program, "route_record", None)
        going = sim.motions.going or (record is not None and not record.done)
        return not going or sim.world.time - self.program_over >= LAST_MOTION_S

    def flush_console(self) -> None:
        sim = self.sim
        if sim is not None and len(sim.console) > self.console_sent:
            self.console(sim.console[self.console_sent :])
            self.console_sent = len(sim.console)

    def send_frame(self) -> None:
        from vexsim.app.frames import frame_of, overlay_of
        from vexsim.runtime.drawing import packed

        sim = self.sim
        if sim is None:
            return
        self.flush_console()
        now = time.perf_counter()
        self.rate_samples.append((now, sim.world.time))
        (w0, t0), (w1, t1) = self.rate_samples[0], self.rate_samples[-1]
        rate = (t1 - t0) / (w1 - w0) if w1 - w0 > 0.05 else 0.0
        speed = None if math.isinf(self.speed) else self.speed
        self.send(frame_of(sim, state=self.state, speed=speed, rate=rate))
        overlay = overlay_of(sim)
        key = (overlay["path"] and len(overlay["path"]), overlay["target"])
        if key != self.overlay_key:
            self.overlay_key = key
            self.send(overlay)
        if sim.drawings.version != self.drawn:
            self.drawn = sim.drawings.version
            self.send({"type": "drawings", "layers": packed(sim.drawings.snapshot())})
        self.send_routine()
        self.send_settings()
        start = getattr(sim.input_source, "start_s", None)
        if start is not None and start != self.following:
            self.following = start
            self.send({"type": "following", "start": round(start, 4)})

    def routine_now(self) -> dict | None:
        """How the run's routine has gone so far; None for a run with nothing to tell of: no
        steps (it runs no route, and its code reports no motions), and no autonomous period
        that has ended (or run out of time) with the robot somewhere, which is when
        ``vexsim run --headless`` prints its line for code that reports no motions."""
        from vexsim.app.frames import routine_of

        sim = self.sim
        if sim is None:
            return None
        routine = routine_of(sim, self.route)
        if profile := getattr(sim.program, "cpu_report", None):
            routine["cpu"] = {k: v for k, v in profile.items() if k != "costs"}
            return routine
        ended = any(  # (as cli/running.py's _print_motions tells it)
            period["name"] == "autonomous" and period["perimeter_gap_in"] is not None
            for period in routine["periods"]
        )
        return routine if routine["steps"] or ended else None

    def send_settings(self) -> None:
        """Tell the viewers which settings the program says it reads, once it has said them
        (and again if it says more), and keep them for the next time something asks."""
        from vexsim.runtime.settings import remember

        sim = self.sim
        if sim is None or sim.settings.version == self.settings_sent:
            return
        self.settings_sent = sim.settings.version
        rows = sim.settings.rows()
        self.send({"type": "settings", "settings": rows})
        if self.program is not None:
            remember(self.program, rows)

    def send_routine(self) -> None:
        """Tell the viewers how the routine has gone, if that has changed."""
        from vexsim.app.frames import routine_version

        sim = self.sim
        if sim is None:
            return
        version = routine_version(sim)
        if version == self.routine:
            return
        self.routine = version
        routine = self.routine_now()
        if routine is not None:
            self.send({"type": "motions", **routine})

    # --- commands --------------------------------------------------------------------------

    def handle(self, command: dict) -> None:
        cmd = command.get("cmd")
        if cmd == "stop":
            self.stopping = True
        elif cmd == "pause" and self.state == "running":
            self.status("paused")
        elif cmd == "resume" and self.state == "paused":
            self.debt = 0.0
            self.status("running")
        elif cmd == "step" and self.state == "paused":
            self.step(max(1, min(int(command.get("ms", 10)), MAX_STEP_MS)))
            self.send_frame()
        elif cmd == "speed":
            value = float(command.get("value", 1.0))
            self.speed = math.inf if value <= 0 else value
            self.send_frame()
        elif cmd == "restart" and self.factory is not None:
            self.create()
        elif cmd == "input" and hasattr(self.input, "set"):
            self.input.set(command.get("analog", {}), command.get("digital", ()))


def run_worker(
    conn,
    spec: dict,
    base: str | None = None,
    executable: str | None = None,
    name: str | None = None,
    robot_log: bool = False,
    seconds: float | None = None,
    max_seconds: float | None = None,
    speed: float = 1.0,
) -> None:
    """Run one live simulation until told to stop (see the module docstring); its runs are
    recorded under ``base`` (the workspace), called ``name``, logging the robot's sensors if
    ``robot_log``, each ``seconds`` long (None: to its end), or given up on after
    ``max_seconds`` (None: never), at ``speed`` (as the speed command takes it)."""
    worker = Worker(conn, spec, base, executable, name, robot_log, seconds, max_seconds, speed)
    stream = _ConsoleStream(worker.console)
    sys.stdout = sys.stderr = stream  # a Python program's print() goes to the console
    try:
        worker.run()
    finally:
        stream.flush()
