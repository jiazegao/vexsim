"""Endpoints for recorded runs (/api/runs...), replays, and a real robot's logs."""

from __future__ import annotations

import json
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse, Response

from vexsim.app import runs
from vexsim.app.jsonsafe import dumps, finite
from vexsim.app.runspec import RunError, RunSpec, log_start
from vexsim.config.field import FieldConfig
from vexsim.ui.protocol import (
    LogStart,
    MclStart,
    ReplayRequest,
    RunDetails,
    RunFile,
    RunProblem,
    RunRecord,
    RunUpdate,
)
from vexsim.ui.server.common import FILE_TYPES, robot_config, run_problem
from vexsim.ui.server.state import UIServer


def add_runs(app: FastAPI, server: UIServer) -> None:
    """Endpoints: recorded runs, replays, and a real robot's logs played back."""

    # --- recorded runs (.vexsim/runs) ------------------------------------------------------

    def _runs_root() -> Path:
        return runs.runs_root(server.workspace.root)

    def _missing(run_id: str) -> JSONResponse:
        return JSONResponse({"detail": f"no run {run_id}"}, status_code=404)

    @app.get("/api/runs")
    def list_runs() -> list[RunRecord]:
        return runs.list_runs(_runs_root())

    @app.get("/api/runs/{run_id}", responses={404: {}})
    def run_details(run_id: str):
        try:
            record = runs.read_record(_runs_root(), run_id)
        except (OSError, ValueError):
            return _missing(run_id)
        return RunDetails(
            run=record,
            console=runs.read_console(_runs_root(), run_id),
            motions=runs.read_motions(_runs_root(), run_id),
        )

    @app.patch("/api/runs/{run_id}", responses={404: {}})
    def update_run(run_id: str, update: RunUpdate):
        try:
            return runs.update_record(_runs_root(), run_id, kept=update.kept, name=update.name)
        except (OSError, ValueError):
            return _missing(run_id)

    @app.delete("/api/runs/{run_id}", status_code=204, responses={404: {}})
    def delete_run(run_id: str) -> Response:
        try:
            runs.delete_run(_runs_root(), run_id)
        except (OSError, ValueError):
            return _missing(run_id)
        return Response(status_code=204)

    @app.get("/api/runs/{run_id}/tape", responses={404: {}})
    def run_tape(run_id: str) -> Response:
        """The run to scrub (``Tape``), passed through from its file unchecked: it's big."""
        try:
            tape = runs.read_tape(_runs_root(), run_id)
        except (OSError, ValueError):
            return _missing(run_id)
        return Response(dumps(tape), media_type="application/json")

    @app.get("/api/runs/{run_id}/telemetry", responses={404: {}})
    def run_telemetry(run_id: str) -> Response:
        """The run's telemetry for plots (``Telemetry``)."""
        try:
            columns = runs.telemetry_columns(runs.telemetry_path(_runs_root(), run_id))
        except (OSError, ValueError):
            return _missing(run_id)
        return Response(dumps(columns), media_type="application/json")

    @app.get("/api/runs/{run_id}/telemetry.csv", responses={404: {}})
    def run_csv(run_id: str) -> Response:
        """The 10 ms telemetry log, as ``vexsim run --record`` writes it."""
        import gzip

        try:
            path = runs.telemetry_path(_runs_root(), run_id)
            text = gzip.decompress(path.read_bytes()).decode("utf-8")
        except (OSError, ValueError):
            return _missing(run_id)
        name = f"{run_id}.csv"
        return PlainTextResponse(
            text,
            media_type="text/csv",
            headers={"content-disposition": f'attachment; filename="{name}"'},
        )

    @app.get("/api/runs/{run_id}/console.txt", responses={404: {}})
    def run_console(run_id: str) -> Response:
        """What the run's program printed, as a text file (as ``vexsim run --headless > FILE``
        saves it, for the quick fit to read the robot logs in it, say)."""
        try:
            path = runs.console_path(_runs_root(), run_id)
            if not path.is_file():
                raise FileNotFoundError(path)
        except (OSError, ValueError):
            return _missing(run_id)
        name = f"{run_id}-console.txt"
        return FileResponse(path, media_type="text/plain; charset=utf-8", filename=name)

    @app.get("/api/runs/{run_id}/motions.json", responses={404: {}})
    def run_motions(run_id: str) -> Response:
        """The motions the run's code reported and how each period ended, as a file in the
        form ``vexsim run --motions`` writes (``MotionsReport``)."""
        try:
            reported = runs.read_reported(_runs_root(), run_id)
        except (OSError, ValueError):
            return _missing(run_id)
        if reported is None:
            return JSONResponse({"detail": f"run {run_id} kept no motions"}, status_code=404)
        name = f"{run_id}-motions.json"
        return Response(
            json.dumps(finite(reported), indent=1) + "\n",
            media_type="application/json",
            headers={"content-disposition": f'attachment; filename="{name}"'},
        )

    @app.get("/api/runs/{run_id}/files", responses={404: {}})
    def run_files(run_id: str):
        """What the run left besides its record (``RunFile``): what its code wrote to its SD
        card, each file found as the workspace's list finds it."""
        try:
            return [RunFile(**found) for found in runs.list_files(_runs_root(), run_id)]
        except (OSError, ValueError):
            return _missing(run_id)

    @app.get("/api/runs/{run_id}/files/{name:path}", responses={404: {}})
    def run_file(run_id: str, name: str) -> Response:
        """One of the run's files, to download: nothing outside its folder."""
        try:
            path = runs.run_file(_runs_root(), run_id, name)
        except (OSError, ValueError):
            return JSONResponse({"detail": f"no file {name} in run {run_id}"}, status_code=404)
        media = FILE_TYPES.get(path.suffix.lower(), "application/octet-stream")
        headers = {"Content-Security-Policy": "sandbox"}  # (whatever the code wrote in it)
        return FileResponse(path, media_type=media, filename=path.name, headers=headers)

    @app.post("/api/replay", responses={422: {"model": RunProblem}})
    def replay(request: ReplayRequest) -> Response:
        """A telemetry log from the workspace as a tape (``Replay``), drawn with a robot, or
        with none picked a stand-in (its plots, which need none, are the log's all the same)."""
        try:
            if request.robot:
                prepared = server.check(RunSpec(robot=request.robot, field=request.field))
                config, field = prepared.config, prepared.field
            else:
                config, field = None, _field(request.field)
            log = server.workspace.path(request.log)
            result = runs.replay_of(log, config, field or FieldConfig(), request.robot, request.log)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        return Response(dumps(result), media_type="application/json")

    def _field(path: str | None) -> FieldConfig | None:
        """A field config of the workspace's, checked (raises RunError on its issues)."""
        from vexsim.config.loader import validate_field

        if not path:
            return None
        report = validate_field(server.workspace.path(path))
        if not report.ok:
            raise RunError(f"{path}: invalid field config", report.issues, source=path)
        return report.config

    @app.get("/api/mcllog", responses={422: {"model": RunProblem}})
    def mcl_log(path: str) -> Response:
        """An MCL log from the workspace or a run's card, to play on the field
        (``MclLogTape``)."""
        from vexsim.mcllog import MclLogError

        try:
            tape = runs.mcl_tape(server.workspace.path(path, run_file=True), path)
        except (MclLogError, ValueError) as exc:
            return JSONResponse(RunProblem(error=f"{path}: {exc}", issues=[]).model_dump(), 422)
        return Response(dumps(tape), media_type="application/json")

    @app.get("/api/robotlog", responses={422: {"model": RunProblem}})
    def robot_log(path: str, robot: str | None = None) -> Response:
        """A robot log from the workspace or a run's files, to play on the field
        (``RobotLogTape``): its rays drawn from where ``robot`` (a robot config) mounts the
        distance sensors. A log with no path to play answers why (``NothingToPlay``): it isn't
        an error, but a log for a fit."""
        from vexsim.app.logtape import LogTapeError, NothingToPlay, robot_log_tape

        try:
            config = robot_config(server, robot) if robot else None
            tape = robot_log_tape(server.workspace.path(path, run_file=True), path, config)
        except RunError as exc:
            return run_problem(exc)
        except NothingToPlay as exc:
            return JSONResponse({"kind": "none", "path": path, "why": str(exc)})
        except (LogTapeError, ValueError) as exc:
            return JSONResponse(RunProblem(error=f"{path}: {exc}", issues=[]).model_dump(), 422)
        return Response(dumps(tape), media_type="application/json")

    @app.get("/api/logstart", responses={422: {"model": RunProblem}})
    def where_a_log_starts(path: str):
        """Where a log from the workspace or a run's files starts (``LogStart``), for a run that
        follows it: as ``vexsim run --follow LOG`` starts it without --start. A log a run can't
        follow (no pose of its code's, or not a log) answers why."""
        try:
            start = log_start(server.workspace.path(path, run_file=True), path)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return JSONResponse(RunProblem(error=f"{path}: {exc}", issues=[]).model_dump(), 422)
        return LogStart(path=path, start=start)

    @app.get("/api/mclstart")
    def when_an_mcl_log_started(log: str, truth: str) -> MclStart:
        """When the clock of an MCL log (the workspace's, or a run's) started on the telemetry
        ``truth`` of its run, to score the log against where the robot really was: as ``vexsim
        mcl-stats --truth`` finds it. Where that can't be told, the answer says why."""
        from vexsim.app.analyze import read_telemetry
        from vexsim.mcllog import MclLog, MclLogError
        from vexsim.mcltruth import find_start

        try:
            ours, theirs = server.log_file(log), server.log_file(truth)
            found = find_start(MclLog.read(ours), read_telemetry(theirs, truth))
        except (OSError, ValueError) as exc:  # (MclLogError is a ValueError)
            why = f"{log}: {exc}" if isinstance(exc, MclLogError) else str(exc)
            return MclStart(log=log, truth=truth, start_s=None, apart_in=None, why=why)
        return MclStart(log=log, truth=truth, start_s=found.seconds, apart_in=found.apart_in)
