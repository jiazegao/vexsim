"""The server's state: its workspace, its live runs and jobs, the pages that have it open, and
the watch it keeps on a run's files. Another folder can be opened in its place (``open_folder``),
while no run or job is going, once the requests being answered on this one have been
(``Answering``)."""

from __future__ import annotations

import contextlib
import hashlib
import itertools
import platform
import sys
import threading
import time
from collections.abc import Callable
from pathlib import Path

from vexsim import __version__
from vexsim.app import preferences, results
from vexsim.app.benchmarks import check_seeds, describe_scenario
from vexsim.app.jobs import JobManager
from vexsim.app.launch import read_configurations
from vexsim.app.runfiles import run_files
from vexsim.app.runspec import (
    Cpu,
    Prepared,
    RunError,
    RunSpec,
    build_options,
    build_refusal,
    check,
)
from vexsim.app.session import Session
from vexsim.app.sweeps import as_run, expand, replay_seconds
from vexsim.app.workspace import SESSION_FILES, Workspace
from vexsim.ui.protocol import AppInfo, StartSession
from vexsim.ui.server.hub import Hub

WATCH_S = 0.5  # how often a run's files are looked at, while a page shows it
ASK_S = 120.0  # how long a program has to say its settings, once it is built (real time)
GOING = ("building", "starting", "running", "paused")  # a run's states while it's on the field
# how long opening another folder waits for the requests being answered on the one open
OPEN_WAIT_S = 10.0
# the editors of VS Code's kind the extension installs in, by their commands
EDITORS = {
    "code": "VS Code",
    "code-insiders": "VS Code Insiders",
    "cursor": "Cursor",
    "codium": "VSCodium",
}


class FolderBusy(RuntimeError):
    """Another folder can't be opened now: a run or a job is going, or a request is being
    answered (the message says which)."""


class FolderMoved(RuntimeError):
    """Another folder was opened since a request was checked against the one it's for."""


class Answering:
    """The requests being answered on the folder open (``desktop.FolderCheck`` counts them),
    and another folder being opened in its place, which waits for them: a request is answered
    on the folder it was checked against, start to end. One that passed the check just before
    another was opened would otherwise save into the new one, or start a job there."""

    def __init__(self) -> None:
        self._changed = threading.Condition()
        self._requests = 0
        self._opening = False

    def begin(self) -> bool:
        """A request is answered from now on. False while another folder is being opened:
        the request waits, to be checked against that one."""
        with self._changed:
            if self._opening:
                return False
            self._requests += 1
            return True

    def end(self) -> None:
        with self._changed:
            self._requests -= 1
            self._changed.notify_all()

    @contextlib.contextmanager
    def alone(self, timeout: float):
        """While another folder is opened: once no request is being answered (raises
        FolderBusy if one still is after ``timeout`` s), with no other starting meanwhile."""
        with self._changed:
            free = self._changed.wait_for(lambda: not self._requests and not self._opening, timeout)
            if not free:
                raise FolderBusy("a request to this folder is still being answered: try again")
            self._opening = True
        try:
            yield
        finally:
            with self._changed:
                self._opening = False
                self._changed.notify_all()


class Pages:
    """The app's pages open on this server: each holds a presence socket while it's open."""

    def __init__(self) -> None:
        self.open = 0
        self.ever = False  # whether a page has opened yet
        self._since = time.monotonic()  # when the last page closed (or the server started)
        self._lock = threading.Lock()

    def opened(self) -> None:
        with self._lock:
            self.open += 1
            self.ever = True

    def closed(self) -> None:
        with self._lock:
            self.open -= 1
            if self.open == 0:
                self._since = time.monotonic()

    def idle_for(self) -> float | None:
        """Seconds with no page open; None while one is."""
        with self._lock:
            return None if self.open else time.monotonic() - self._since


class UIServer:
    """Sessions, jobs and the workspace, shared by every request. ``stops_when_closed``: it
    was started for a window of its own or a VS Code panel, and stops when its last page
    closes."""

    def __init__(self, workspace: Workspace, *, stops_when_closed: bool = False):
        self.workspace = workspace
        # the folder it was started on, from outside the browser: it can always be opened again
        self.started_on = workspace.root
        self.stops_when_closed = stops_when_closed
        # stops the server (``serving.serve`` sets it); None where nothing serves it (a test's)
        self.quit: Callable[[], None] | None = None
        self.pages = Pages()
        self.jobs = JobManager()
        self.hub = Hub()
        self.sessions: dict[str, Session] = {}
        # build job id -> the sessions waiting for it, each with its checked spec (Prepared)
        self._waiting: dict[str, list[tuple[Session, Prepared]]] = {}
        self._ids = itertools.count(1)
        self._lock = threading.RLock()
        self._closing = threading.Event()
        self._watcher: threading.Thread | None = None  # looks at watched runs' files
        self.saving = threading.Lock()  # one config save at a time
        self.answering = Answering()  # the requests being answered (another folder waits)
        # this computer's settings for builds and runs, set in this process's environment
        # (where every job and run inherits them) before anything is built
        self.preferences = preferences.Preferences()
        self.jobs.add_listener(self._on_job)

    def info(self) -> AppInfo:
        return AppInfo(
            version=__version__,
            workspace=str(self.workspace.root),
            workspace_name=self.workspace.name,
            python=platform.python_version(),
            platform=sys.platform,
            pages=self.pages.open,
            stops_when_closed=self.stops_when_closed,
        )

    def busy(self) -> str | None:
        """Why another folder can't be opened now: a run or a job is going (None: it can)."""
        for session in list(self.sessions.values()):
            if not session.stopped and session.state in GOING:
                spec = session.spec
                named = session.name or Path(spec.program or spec.robot).name
                return f"a run is going ({named}): stop it first"
        for job in self.jobs.list():
            if job.active:
                return f"a job is going ({job.title}): let it end, or cancel it"
        return None

    def open_folder(self, folder: Path, checked: Workspace | None = None) -> None:
        """Work on ``folder`` from now on (one the caller checked the page may open, against
        ``checked``, the workspace open then): the runs left on show are stopped and
        forgotten, and so are the jobs that have ended, which were the last folder's. It waits
        for the requests being answered to end (``answering``), and those that come meanwhile
        wait for it. Raises FolderBusy while a run or a job is going (it would go on in the
        folder left) or a request still is after OPEN_WAIT_S; FolderMoved if ``checked``
        isn't open any more."""
        why = self.busy()
        if why:  # (at once, not after the requests being answered)
            raise FolderBusy(why)
        with self.answering.alone(OPEN_WAIT_S), self._lock:
            if checked is not None and self.workspace is not checked:
                raise FolderMoved(str(self.workspace.root))
            why = self.busy()  # (a request that was being answered may have started one)
            if why:
                raise FolderBusy(why)
            left = list(self.sessions.values())
            self.sessions.clear()
            self.workspace = Workspace(folder)
            self.jobs.forget()
        for session in left:
            session.stop()
        print(f"vexsim UI for {self.workspace.root} (opened in the app)", flush=True)

    def _publish(self, session: Session, seq: int, message: dict) -> None:
        self.hub.publish(f"session:{session.id}", seq, message)

    def check(self, spec: RunSpec):
        """``check`` the spec's files, which must be inside the workspace (raises RunError;
        the log to follow and the CPU costs may be a run's file, which is only read), and the
        folder that stands in for its SD card, which must be a folder of its own there: its
        code writes in it."""
        follow = spec.follow.log if spec.follow else None
        named = [(p, False) for p in (spec.robot, spec.program, spec.route, spec.field)]
        named += [(spec.input, False), (follow, True), (spec.sd, False), *_cpu_files(spec.cpu)]
        for path, read in named:
            if path:
                try:
                    self.workspace.path(path, run_file=read)
                except ValueError as exc:
                    raise RunError(str(exc)) from None
        if spec.sd and self.workspace.path(spec.sd) == self.workspace.root:
            raise RunError("the SD card needs a folder of its own, not the workspace itself")
        return check(spec, self.workspace.root)

    def start_session(self, request: StartSession) -> Session:
        """Check and start a run (raises RunError if it can't start)."""
        spec = request.spec
        workspace = self.workspace  # (another opened meanwhile refuses the run: see below)
        prepared = self.check(spec)
        if request.replace:
            for other in list(self.sessions.values()):
                other.stop()
        session = Session(
            f"s{next(self._ids)}",
            spec,
            base=workspace.root,
            listener=self._publish,
            name=request.name,
            robot_log=request.robot_log,
            seconds=request.seconds,
            max_seconds=request.max_seconds,
        )
        session.watching(run_files(prepared))  # as they are before the program is read
        with self._lock:
            if self.workspace is not workspace:
                raise RunError("another folder was opened meanwhile: start the run there")
            self.sessions[session.id] = session
        self._watch()
        if prepared.project is None:
            threading.Thread(target=session.start, daemon=True).start()
            return session
        # built as `vexsim run` builds it (a route's with its library), and checked as it is
        # once built (_job_done)
        job = self.submit_build(prepared.project.resolve(), **build_options(prepared))
        session.building()
        with self._lock:
            self._waiting.setdefault(job.id, []).append((session, prepared))
            session.sync_build_log(job.log)
            finished = not job.active
        if finished:
            self._job_done(job)
        return session

    def find_settings(self, spec) -> list[dict]:
        """The settings the program of the run ``spec`` says it reads from its environment,
        found by running it for a moment (``app.settings``: the program as it starts, with no
        route, routine or log of the run), in a job of its own. It waits for a project's
        build, which it shares with a run of the project. Raises RunError if the program
        can't start, doesn't build, or stops before its ``initialize()`` is over."""
        from vexsim.app.settings import asking

        spec = asking(spec)
        prepared = self.check(spec)
        program = prepared.project or prepared.program_file
        if program is None:
            raise RunError("the run has no program to ask")
        program = Path(program).resolve()
        executable = None
        if prepared.project is not None:
            build = self.submit_build(program)
            self.jobs.wait(build)
            if build.state != "succeeded":
                raise RunError(build.error or f"the build was {build.state}")
            executable = build.result["executable"]
        params = {
            "spec": spec.model_dump(mode="json"),
            "root": str(self.workspace.root),
            "executable": executable,
        }
        title = f"Settings of {program.name}"
        job = self.jobs.submit("settings", params, title=title, key=f"settings:{program}")
        if not self.jobs.wait(job, ASK_S):  # (a Python program that never waits, say)
            self.jobs.cancel(job)
            raise RunError(f"{program.name} didn't get through its initialize() in {ASK_S:g} s")
        if job.state != "succeeded" or job.result is None:
            raise RunError(job.error or f"asking {program.name} for its settings was {job.state}")
        return job.result["settings"]

    def restart_session(self, session: Session, robot_log: bool | None = None) -> Session:
        """The session's run from the start, with its code as it is now; the session that
        runs it. If none of its files has changed since it started, that's the session
        itself, at once, in its own worker. Otherwise the run is checked, built and started
        afresh, as a new session in its place (raises RunError if it can't be: the old one
        stays as it is). ``robot_log``: whether its runs log the robot's sensors from now on
        (None: as they did); a change starts it afresh too, its worker logging or not."""
        logging = session.robot_log if robot_log is None else robot_log
        if logging == session.robot_log:
            if session.state in ("building", "starting") and not session.stopped:
                return session  # on its way already
            if session.fresh() and session.command({"cmd": "restart"}):
                return session
        again = StartSession(
            spec=session.spec,
            name=session.name,
            robot_log=logging,
            seconds=session.seconds,  # (as long as it was)
            max_seconds=session.max_seconds,
        )
        return self.start_session(again)

    def _watch(self) -> None:
        """Start looking at the files of the runs on show, now and then (once)."""
        with self._lock:
            if self._watcher is None:
                self._watcher = threading.Thread(
                    target=self._look, name="vexsim-watch", daemon=True
                )
                self._watcher.start()

    def _look(self) -> None:
        while not self._closing.wait(WATCH_S):
            for session in list(self.sessions.values()):
                if self.hub.listening(f"session:{session.id}"):  # a page shows it
                    with contextlib.suppress(Exception):
                        session.look()

    def submit_build(
        self,
        project: Path,
        debug: bool = False,
        route: list[str] | None = None,
        route_library: str = "lemlib",
        workers: int | None = None,
        routine=None,
    ):
        """Build a PROS project (or join its build already running); ``route``: a route
        build, with the team's functions from these headers, its runner ``route_library``'s
        (``runspec.build_options``); ``routine``: a routine build (bridge/build.py's
        ``RoutineBuild``); ``workers``: parallel compiles (None: one per core)."""
        import hashlib

        title, key = f"Build {project.name}" + (" (debug)" if debug else ""), f"build:{project}"
        params: dict = {"project": str(project), "debug": debug}
        if route is not None:
            title += " for a route"
            key += f":route:{route_library}:" + "|".join(route)
            params.update(route=route, route_library=route_library)
        if routine is not None:
            title += f" for {routine.name}()"
            digest = hashlib.sha256(routine.text.encode("utf-8")).hexdigest()[:16]
            key += f":routine:{routine.name}:{digest}"
            params["routine"] = {
                "name": routine.name, "file": routine.file, "text": routine.text,
                "spans": [list(span) for span in routine.spans],
            }  # fmt: skip
        if workers:
            params["workers"] = workers
        return self.jobs.submit("build", params, title=title, key=key)

    def submit_job(self, request):
        """Start a job the browser asked for (a ``StartJob``), its workspace paths checked
        and made absolute. Raises ValueError (or RunError, ScenarioProblem, SweepError)
        when it can't start."""
        ws, kind = self.workspace, request.kind
        root = str(ws.root)
        if kind == "build":
            project = ws.path(request.project)
            if not (project / "project.pros").is_file() and not (project / "src").is_dir():
                raise ValueError(f"{request.project} isn't a PROS project")
            return self.submit_build(project, request.debug, workers=request.workers)
        if kind == "vscode":  # (one of EDITORS' commands, found as vexsim vscode finds it)
            name = EDITORS[request.editor]
            params = {"editor": request.editor, "out": str(preferences.user_dir() / "vexsim.vsix")}
            title = f"Install the VS Code extension in {name}"
            return self.jobs.submit(kind, params, title=title, key="vscode")
        if kind == "doctor":  # (the g++ named is run, as vexsim doctor --cxx runs it: no shell)
            cxx = preferences.program(request.cxx or "", "Compiler", found=False)
            title = f"Check the compiler: {cxx}" if cxx else "Check the compiler"
            key = f"doctor:{cxx}"  # (a check of the same g++ that's going is joined)
            return self.jobs.submit("doctor", {"cxx": cxx or None}, title=title, key=key)
        params = request.model_dump(exclude={"kind"})
        if kind == "motor_curves":
            title = f"Motor curves: {request.cartridge} at {request.supply_voltage:g} V"
            return self.jobs.submit(kind, params, title=title)
        if kind in ("drift", "odometry"):
            robot = self.robot_file(request.robot)
            params.update(robot=str(robot), robot_name=request.robot)
            title = f"{'Drift' if kind == 'drift' else 'Odometry'}: {robot.name}"
            return self.jobs.submit(kind, params, title=title)
        if kind == "mcl_stats":  # the workspace's logs, or a recorded run's (only read)
            logs = [self.log_file(log) for log in request.logs]
            params.update(logs=[str(log) for log in logs], log_names=list(request.logs))
            if request.truth is None and request.mcl_start_s is not None:
                raise ValueError("a start goes with the telemetry of the log's run")
            if request.truth is not None:
                if len(logs) != 1:
                    raise ValueError("a run's telemetry says where the robot was in one log only")
                params.update(truth=str(self.log_file(request.truth)), truth_name=request.truth)
            named = ", ".join(log.name for log in logs[:3])
            more = f" and {len(logs) - 3} more" if len(logs) > 3 else ""
            return self.jobs.submit(kind, params, title=f"MCL statistics: {named}{more}")
        if kind in ("bench", "sweep") and request.cpu not in (None, "off"):
            for path, read in _cpu_files(request.cpu):
                if path:
                    ws.path(path, run_file=read)
            request.cpu.request(ws.root)  # fails early on files it can't use
        if kind == "bench":
            from vexsim.bench.runner import check_grid

            scenario = ws.path(request.scenario)
            grid = request.robot_seeds, request.run_seeds
            if grid != (None, None):
                check_grid(*grid)
            # fails early on a broken one, one that asks for what its robot hasn't, or a robot its
            # motor rules don't allow
            chosen = {
                "localizers": request.localizers or None,
                "controllers": request.controllers or None,
            }
            info = describe_scenario(scenario, ws.root, request.rules, **chosen)
            check_seeds(request.seeds, *grid, info)
            store = results.results_root(ws.root, "bench")
            params.update(scenario=str(scenario), root=root, results=str(store))
            return self.jobs.submit(kind, params, title=f"Bench: {info['name']}")
        if kind == "calibrate":
            from vexsim.calibration.fit import check_parameters

            robot, log = self.robot_file(request.robot), ws.path(request.log, run_file=True)
            if not log.is_file():
                raise ValueError(f"{request.log} doesn't exist")
            if request.fit is not None:  # a typo fails now, not after the log is read
                check_parameters(request.fit)
                params["fit"] = list(dict.fromkeys(request.fit))
            store = results.results_root(ws.root, "calibrations")
            params.update(
                robot=str(robot),
                robot_name=request.robot,
                log=str(log),
                log_name=request.log,
                results=str(store),
            )
            return self.jobs.submit(kind, params, title=f"Calibrate: {log.name}")
        if kind == "sweep":
            sweep = request.sweep
            for log in sweep.follow:  # logs to replay: the workspace's, or a recorded run's
                if not ws.path(log, run_file=True).is_file():
                    raise ValueError(f"{log} doesn't exist")
            if sweep.follow:  # each replay to its log's end, however short the limit
                seconds = replay_seconds(list(sweep.follow), sweep.max_seconds, ws.root)
                sweep = sweep.model_copy(update={"max_seconds": seconds})
            # fails early on a bad one; the page names the trials as the runs it runs
            runs, configurations = as_run(sweep, read_configurations(ws.root), ws.root)
            expand(runs, configurations)
            store = results.results_root(ws.root, "sweeps")
            params.update(sweep=sweep.model_dump(), runs=runs.runs, root=root, results=str(store))
            return self.jobs.submit(kind, params, title=f"Sweep: {sweep.name}")
        if kind in ("route", "route_seeds"):
            route = ws.path(request.route)
            if not route.is_file():
                raise ValueError(f"{request.route} doesn't exist")
            params.update(route=ws.relative(route), root=root)
            title = f"Route: {route.name}"
            text = hashlib.blake2b((request.text or "").encode(), digest_size=8).hexdigest()
            seeds = f"0-{request.seeds - 1}" if kind == "route_seeds" else request.seed
            key = f"route:{route}:{seeds}:{request.noise}:{text}"  # the same run, joined
            if request.routine is not None:  # an FBLib routine, with the run bar's robot...
                from vexsim.ui.server.checks import project_of_file

                project = project_of_file(route)
                if project is None:
                    raise ValueError(f"{request.route} isn't in a PROS project")
                params.update(
                    project=ws.relative(project), robot=request.robot, field=request.field,
                    start=list(request.start) if request.start else None,
                    file=route.relative_to(project).as_posix(),
                )  # fmt: skip
                title = f"Routine: {request.routine}"
                where = f"{request.robot}:{request.field}:{request.start}"
                key += f":routine:{request.routine}:{where}"
            if kind == "route_seeds":
                title += f", {request.seeds} seed{'' if request.seeds == 1 else 's'}"
            return self.jobs.submit(kind, params, title=title, key=key)
        if kind.startswith("calibration_"):
            return self.submit_calibration(request, params)
        raise ValueError(f"unknown job kind {kind}")

    def submit_calibration(self, request, params: dict):
        """A calibration session's jobs (``vexsim.app.calsession``), their files checked."""
        ws, kind = self.workspace, request.kind
        root = str(ws.root)

        def folder(relative: str) -> Path:
            path = ws.path(relative)
            if path == ws.root or path.is_file():
                raise ValueError(f"{relative} isn't a folder of its own")
            return path

        if kind in ("calibration_program", "calibration_plan"):
            target = folder(request.folder)
            params.update(
                robot=str(self.robot_file(request.robot)),
                field=str(self.robot_file(request.field)),
                folder=str(target),
                root=root,
            )
            if kind == "calibration_plan":
                from vexsim.app.calsession import program_info

                if program_info(ws.root, target)["written"]:  # (its plan is the program's)
                    raise ValueError(
                        f"{request.folder} has the calibration program, written with its plan: "
                        "plan and write it again, or plan in another folder"
                    )
                title = f"Plan the calibration session: {target.name}"
            else:
                title = f"Plan and write the calibration program: {target.name}"
            # One plan of a folder at a time, the program's or its own: the same job asked for
            # again is joined, and the other kind waits for it
            job = self.jobs.submit(kind, params, title=title, key=f"calibration_plan:{target}")
            if job.kind != kind:
                raise ValueError(
                    f"a plan of {request.folder} is being made (Plan only): wait for it to end"
                    if job.kind == "calibration_plan"
                    else f"the calibration program is being written into {request.folder}: "
                    "wait for it to end"
                )
            return job
        if kind == "calibration_practice":
            session = ws.session_folder(request.session)
            params.update(
                robot=str(self.robot_file(request.robot)),
                field=str(self.robot_file(request.field)),
                program=str(folder(request.program)),
                session=str(session),
            )
            title = f"Practice in vexsim: {session.name}"
            return self.jobs.submit(kind, params, title=title, key=f"{kind}:{session}")
        if kind == "calibration_usb":
            session = ws.session_folder(request.session)
            params.update(session=str(session))
            title = f"Collect over USB: {session.name}"
            return self.jobs.submit(kind, params, title=title, key=kind)  # one port, one listener
        if kind == "calibration_fit":
            session = ws.session_folder(request.session)
            params.update(
                robot=str(self.robot_file(request.robot)),
                robot_name=request.robot,
                session=str(session),
                field=str(self.robot_file(request.field)) if request.field else None,
            )
            title = f"Fit the session: {session.name}"
            return self.jobs.submit(kind, params, title=title, key=f"{kind}:{session}")
        if kind == "calibration_hardware":
            session = ws.session_folder(request.session)
            field, profile, log = request.field, request.profile, request.localization_log
            params.update(
                robot=str(self.robot_file(request.robot)),
                robot_name=request.robot,
                session=str(session),
                field=str(self.robot_file(field)) if field else None,
                field_name=field,
                profile=str(self.log_file(profile)) if profile else None,
                profile_name=profile,
                localization_log=str(self.log_file(log)) if log else None,
                localization_log_name=log,
            )
            title = f"Fit the hardware tests: {session.name}"
            return self.jobs.submit(kind, params, title=title, key=f"{kind}:{session}")
        if kind == "calibration_check":
            if len(request.ends) != len(request.logs):
                raise ValueError("give where each run ended: two corners' tape marks per log")
            logs = [self.log_file(log) for log in request.logs]
            program = folder(request.program)
            if request.routine:  # one of the project's, or the check would build it for nothing
                _check_routine(program, request.program, request.routine)
            params.update(
                robot=str(self.robot_file(request.robot)),
                robot_name=request.robot,
                field=str(self.robot_file(request.field)),
                field_name=request.field,
                program=str(program),
                program_name=request.program,
                logs=[str(log) for log in logs],
                log_names=list(request.logs),
                root=root,
                results=str(results.results_root(ws.root, "checks")),
            )
            title = f"Autonomous check: {', '.join(log.name for log in logs)}"
            return self.jobs.submit(kind, params, title=title)
        raise ValueError(f"unknown job kind {kind}")

    def robot_file(self, relative: str) -> Path:
        """A robot config in the workspace (raises ValueError if it isn't one)."""
        path = self.workspace.path(relative)
        if not path.is_file():
            raise ValueError(f"{relative} doesn't exist")
        return path

    def log_file(self, relative: str) -> Path:
        """A log to read: a file of the workspace, or a recorded run's by the name the app
        gives it (.vexsim/runs/<id>/..., wherever the runs are kept); raises ValueError for
        anything else."""
        path = self.workspace.path(relative, run_file=True)
        if not path.is_file():
            raise ValueError(f"{relative} doesn't exist")
        return path

    def _on_job(self, event: str, job, line) -> None:
        if event == "log":
            with self._lock:
                for session, _ in self._waiting.get(job.id, ()):
                    session.sync_build_log(job.log)
        elif event == "state" and not job.active:
            self._job_done(job)

    def _job_done(self, job) -> None:
        """A build that runs were waiting for has ended: each starts, or fails saying why
        (the build's error, or why `vexsim run` wouldn't start it on this build)."""
        with self._lock:
            waiting = self._waiting.pop(job.id, [])
        for session, prepared in waiting:
            session.sync_build_log(job.log)
            if job.state != "succeeded" or job.result is None:
                session.fail(job.error or f"the build was {job.state}")
                continue
            built = job.result
            why = build_refusal(
                prepared,
                built.get("functions_left_out", {}),
                built.get("routines", []),
                built.get("notes", []),
            )
            if why:
                session.fail(why)
                continue
            executable = built["executable"]
            threading.Thread(target=session.start, args=(executable,), daemon=True).start()

    def stop_session(self, session: Session) -> None:
        session.stop()

    def shutdown(self) -> None:
        self._closing.set()
        for session in list(self.sessions.values()):
            session.stop()
        self.jobs.shutdown()


def _cpu_files(cpu: Cpu | None) -> list[tuple[str | None, bool]]:
    """The files a CPU choice names, each with whether it may be a recorded run's (only read)."""
    if cpu is None:
        return []
    session = [cpu.session, *(f"{cpu.session}/{part}" for part in SESSION_FILES)]
    return [(cpu.costs, True), *((path, False) for path in session if cpu.session)]


def _check_routine(project: Path, name: str, routine: str) -> None:
    """Raises ValueError unless ``routine`` is one of the project's routines."""
    from vexsim.bridge.routines import AUTON_HEADER, find_routines

    found = find_routines(project)
    if found is None:
        raise ValueError(f"{name} has no {AUTON_HEADER}, so no routines to pick from")
    if found.named(routine) is None:
        names = ", ".join(r.name for r in found.routines) or "none"
        raise ValueError(f"{name} has no routine {routine}() (its routines: {names})")
