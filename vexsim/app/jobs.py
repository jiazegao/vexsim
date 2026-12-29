"""Long tasks, each in its own process, with a log, progress, a result and cancel.

A job runs the function ``JOB_KINDS`` names for its kind in a fresh process (so a crash
or a cancel can't hurt the caller), as ``function(params, report)``: ``report(line)``
adds a line to its log, ``report.progress(done, total)`` says how far along it is, and
``report.item(data)`` hands over part of the result early (each finished trial of a
sweep, say). What the function returns is the job's result.

Jobs with the same ``key`` don't run twice at once: asking again while one runs returns
the running one, which is how two runs of the same PROS project share one build.

Cancelling a job ends its process, except for the kinds in ``GRACEFUL``, which run until
told to stop (listening over USB, say): those are asked to stop (``report.stopping`` is set
in their process), finish as they do, and only if they don't within ``GRACE_S`` are ended.
"""

from __future__ import annotations

import importlib
import itertools
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any, Literal

from vexsim.app.jsonsafe import finite

JobState = Literal["queued", "running", "succeeded", "failed", "cancelled"]
ACTIVE: tuple[str, ...] = ("queued", "running")
KEEP = 50  # finished jobs remembered (results that last are written to disk)

# kind -> "module:function", imported in the job's process
JOB_KINDS: dict[str, str] = {
    "build": "vexsim.app.jobs:build",
    "doctor": "vexsim.app.jobs:doctor",
    "echo": "vexsim.app.jobs:echo",
    "motor_curves": "vexsim.app.analyze:motor_curves",
    "drift": "vexsim.app.analyze:drift",
    "odometry": "vexsim.app.analyze:odometry",
    "mcl_stats": "vexsim.app.analyze:mcl_stats",
    "bench": "vexsim.app.benchmarks:run_benchmark",
    "calibrate": "vexsim.app.calibrate:calibrate",
    "sweep": "vexsim.app.sweeps:run_sweep",
    "route": "vexsim.app.routes:route_job",
    "route_seeds": "vexsim.app.sweeps:try_seeds",
    "settings": "vexsim.app.settings:settings_job",
    "calibration_program": "vexsim.app.calsession:program_job",
    "calibration_plan": "vexsim.app.calsession:plan_job",
    "calibration_practice": "vexsim.app.calsession:practice_job",
    "calibration_usb": "vexsim.app.calsession:usb_job",
    "calibration_fit": "vexsim.app.calsession:fit_job",
    "calibration_check": "vexsim.app.calsession:check_job",
    "calibration_hardware": "vexsim.app.calhardware:hardware_job",
    "vscode": "vexsim.app.jobs:vscode",
}
GRACEFUL = {"calibration_usb"}  # asked to stop, they finish with what they have
GRACE_S = 5.0  # how long one has to finish, once asked


class Report:
    """How a job's function tells the UI how it's going (and, for the ``GRACEFUL`` kinds,
    hears that it's time to stop: ``stopping``)."""

    def __init__(self, conn, stopping: threading.Event | None = None) -> None:
        self._conn = conn
        self.stopping = stopping or threading.Event()

    def __call__(self, line: str) -> None:
        """A line of the job's log."""
        self._conn.send(("log", str(line)))

    def progress(self, done: int, total: int) -> None:
        self._conn.send(("progress", (int(done), int(total))))

    def item(self, data: dict) -> None:
        """Part of the result, ahead of the rest."""
        self._conn.send(("item", finite(data)))


def build(params: dict, report: Report) -> dict:
    """``vexsim build``, or a run's build: ``route`` (the headers of a route's functions) and
    ``route_library`` make it a route build, as ``runspec.build_options`` has them; ``workers``
    is ``--jobs``. What a run is checked against before it starts (``runspec.build_refusal``)
    is in the result."""
    from vexsim.bridge.build import RoutineBuild, build_project

    given = params.get("routine")  # (a routine build: an FBLib routine run by its name)
    routine = None
    if given is not None:
        spans = tuple(tuple(span) for span in given.get("spans", ()))
        routine = RoutineBuild(given["name"], given["file"], given["text"], spans)
    result = build_project(
        params["project"],
        debug=params.get("debug", False),
        log=report,
        route=params.get("route"),
        route_library=params.get("route_library", "lemlib"),
        workers=params.get("workers"),
        routine=routine,
    )
    return {
        "executable": str(result.executable),
        "linked": result.linked,
        "compiled": result.compiled,
        "total": result.total,
        "seconds": round(result.seconds, 3),
        "debug": params.get("debug", False),
        "routines": list(result.routines),
        "functions_left_out": dict(result.functions_left_out),
        "notes": list(result.notes),
    }


def doctor(params: dict, report: Report) -> dict:
    """``vexsim doctor``: is there a compiler that builds and runs PROS projects? ``cxx``:
    the one to check (``--cxx``), else the one builds use."""
    from vexsim.bridge.doctor import run_doctor

    return {"ok": run_doctor(params.get("cxx"), log=report)}


def vscode(params: dict, report: Report) -> dict:
    """``vexsim vscode``: vexsim's VS Code extension written as a .vsix (``out``) and installed
    with the command of ``editor`` (code, code-insiders, cursor or codium), found as the command
    finds it; what it said is in the log."""
    from pathlib import Path

    from vexsim.ui import vsix

    out = vsix.build(Path(params["out"]))
    report(f"Wrote the extension: {out}")
    editor = params.get("editor") or "code"
    code = vsix.find_code(editor)
    if code is None:
        raise RuntimeError(
            f"can't find the editor's command ({editor}). In the editor, install {out} from the "
            "Extensions view: its ... menu, Install from VSIX..."
        )
    report(f"Installing it with {code}")
    for line in vsix.install(out, code).splitlines():
        report(line)
    return {"vsix": str(out), "code": code}


def echo(params: dict, report: Report) -> dict:
    """For tests: log lines, report progress and items, optionally wait or fail."""
    for line in params.get("lines", []):
        report(line)
    items = params.get("items", [])
    for i, item in enumerate(items):
        report.item(item)
        report.progress(i + 1, len(items))
    time.sleep(params.get("sleep_s", 0.0))
    if params.get("fail"):
        raise RuntimeError(params["fail"])
    return {"echo": params.get("result")}


def run_job(conn, kind: str, params: dict) -> None:
    """The job's process: run it, sending ("log", line)s, ("progress", (done, total))es and
    ("item", data)s, then ("result" | "error", ...)."""
    import multiprocessing

    # Worker pools start fresh interpreters on every system, as on Windows (forking a
    # process that has threads, as this one does, can deadlock).
    multiprocessing.set_start_method("spawn", force=True)
    stopping = threading.Event()
    if kind in GRACEFUL:

        def hear() -> None:  # the parent's ("stop", None); a closed connection means stop too
            try:
                while conn.recv()[0] != "stop":
                    pass
            except (EOFError, OSError):
                pass
            stopping.set()

        threading.Thread(target=hear, daemon=True, name="vexsim-job-stop").start()
    try:
        module, name = JOB_KINDS[kind].split(":")
        function = getattr(importlib.import_module(module), name)
        conn.send(("result", finite(function(params, Report(conn, stopping)))))
    except BaseException as exc:  # report everything, even KeyboardInterrupt
        conn.send(("error", str(exc) or type(exc).__name__))


@dataclass
class Job:
    id: str
    kind: str
    title: str
    params: dict
    key: str
    state: JobState = "queued"
    log: list[str] = field(default_factory=list)
    result: dict | None = None
    error: str | None = None
    progress: tuple[int, int] | None = None  # (done, total)
    items: list[dict] = field(default_factory=list)  # parts of the result, as they came
    created: float = field(default_factory=time.time)
    started: float | None = None
    finished: float | None = None
    _done: threading.Event = field(default_factory=threading.Event, repr=False)
    _process: Any = field(default=None, repr=False)
    _cancelled: bool = field(default=False, repr=False)

    @property
    def active(self) -> bool:
        return self.state in ACTIVE

    def to_dict(self, since: int = 0, items_since: int = 0, *, brief: bool = False) -> dict:
        """The job as the UI shows it: its log from line ``since`` on, its items from
        ``items_since`` on; ``brief``: neither, nor its result."""
        if brief:
            since, items_since = len(self.log), len(self.items)
        return {
            "id": self.id,
            "kind": self.kind,
            "title": self.title,
            "params": self.params,
            "state": self.state,
            "log": self.log[since:],
            "log_size": len(self.log),
            "progress": self.progress,
            "items": self.items[items_since:],
            "items_size": len(self.items),
            "result": None if brief else self.result,
            "error": self.error,
            "created": self.created,
            "started": self.started,
            "finished": self.finished,
        }


# A listener hears every change to a job: ("state", job), ("log", job) with the new line,
# ("progress", job) or ("item", job).
Listener = Callable[[str, Job, str | None], None]


class JobManager:
    def __init__(self) -> None:
        self._jobs: dict[str, Job] = {}
        self._lock = threading.Lock()
        self._ids = itertools.count(1)
        self._listeners: list[Listener] = []

    def add_listener(self, listener: Listener) -> None:
        self._listeners.append(listener)

    def remove_listener(self, listener: Listener) -> None:
        if listener in self._listeners:
            self._listeners.remove(listener)

    def _notify(self, event: str, job: Job, line: str | None = None) -> None:
        for listener in list(self._listeners):
            try:
                listener(event, job, line)
            except Exception:  # a listener's failure is its own
                pass

    def submit(self, kind: str, params: dict, *, title: str = "", key: str | None = None) -> Job:
        """Start a job, or return the active job with the same ``key``."""
        if kind not in JOB_KINDS:
            raise ValueError(f"unknown job kind: {kind}")
        with self._lock:
            if key is not None:
                for job in self._jobs.values():
                    if job.key == key and job.active:
                        return job
            job_id = f"job{next(self._ids)}"
            job = Job(job_id, kind, title or kind, dict(params), key or job_id)
            self._jobs[job_id] = job
            finished = [j for j in self._jobs.values() if not j.active]
            for old in finished[: max(0, len(finished) - KEEP)]:
                del self._jobs[old.id]
        thread = threading.Thread(target=self._run, args=(job,), name=f"vexsim-{job_id}")
        thread.daemon = True
        thread.start()
        return job

    def _run(self, job: Job) -> None:
        from vexsim.app.child import ChildError, ChildProcess

        with self._lock:
            cancelled = job._cancelled
            if not cancelled:
                job.state, job.started = "running", time.time()
        if cancelled:
            with self._lock:
                self._finish(job, "cancelled")
            self._notify("state", job)
            return
        self._notify("state", job)

        def output(line: str) -> None:  # anything the job's process prints
            job.log.append(line)
            self._notify("log", job, line)

        outcome: JobState | None = None
        try:
            arguments = {"kind": job.kind, "params": job.params}
            child = ChildProcess("vexsim.app.jobs:run_job", arguments, on_output=output)
        except (ChildError, OSError) as exc:
            job.error, outcome = str(exc), "failed"
            child = None
        if child is not None:
            with self._lock:
                job._process = child
                if job._cancelled:
                    child.terminate()
            while True:
                try:
                    kind, value = child.recv()
                except (EOFError, OSError):
                    break
                if kind == "log":
                    output(value)
                elif kind == "progress":
                    job.progress = (int(value[0]), int(value[1]))
                    self._notify("progress", job)
                elif kind == "item":
                    job.items.append(value)
                    self._notify("item", job)
                elif kind == "result":
                    job.result, outcome = value, "succeeded"
                elif kind == "error":
                    job.error, outcome = value, "failed"
            child.close()
            if job._cancelled:
                outcome = "cancelled"
            elif outcome is None:
                job.error = f"the job's process stopped (exit code {child.process.returncode})"
                outcome = "failed"
        with self._lock:
            self._finish(job, outcome or "failed")
        self._notify("state", job)

    def _finish(self, job: Job, state: JobState) -> None:
        """Record the end of a job (with the lock held; the caller notifies)."""
        job.state, job.finished = state, time.time()
        job._process = None
        job._done.set()

    def get(self, job_id: str) -> Job | None:
        return self._jobs.get(job_id)

    def forget(self) -> None:
        """Forget the jobs that have ended (another folder is opened: theirs are its)."""
        with self._lock:
            for job in [j for j in self._jobs.values() if not j.active]:
                del self._jobs[job.id]

    def list(self) -> list[Job]:
        return list(self._jobs.values())

    def wait(self, job: Job, timeout: float | None = None) -> bool:
        """Wait for a job to end; False on timeout."""
        return job._done.wait(timeout)

    def cancel(self, job: Job) -> None:
        """End a job: a ``GRACEFUL`` one that's running is asked to stop, and ended only if it
        hasn't within ``GRACE_S``."""
        with self._lock:
            if not job.active:
                return
            process = job._process
            if job.kind in GRACEFUL and process is not None and not job._cancelled:
                try:
                    process.send(("stop", None))
                except OSError:
                    pass
                else:
                    timer = threading.Timer(GRACE_S, self._end, args=(job,))
                    timer.daemon = True
                    timer.start()
                    return
            job._cancelled = True
        if process is not None:
            process.terminate()

    def _end(self, job: Job) -> None:
        """A graceful job that didn't stop when asked: end it."""
        with self._lock:
            if not job.active:
                return
            job._cancelled = True
            process = job._process
        if process is not None:
            process.terminate()

    def shutdown(self, timeout: float = 5.0) -> None:
        """Cancel every active job and wait for them to end."""
        jobs = [j for j in self.list() if j.active]
        for job in jobs:
            self.cancel(job)
        deadline = time.monotonic() + timeout
        for job in jobs:
            self.wait(job, max(0.0, deadline - time.monotonic()))
