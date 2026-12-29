"""Endpoints for calibration: a session (/api/calibration/...), vexsim's logger in a project
(/api/logger) and the quick fit (/api/calibrate/...)."""

from __future__ import annotations

from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse, JSONResponse, Response

from vexsim.app import configs
from vexsim.app.runspec import RunError, RunSpec
from vexsim.config.field import FieldConfig
from vexsim.ui.protocol import (
    CalibrationProgram,
    CalibrationSessionState,
    CalibrationSetup,
    CardImported,
    CardImportRequest,
    CardLogs,
    EndFound,
    EndRequest,
    HardwareState,
    LoggerRequest,
    PassMarks,
    ProjectLogger,
    RoutinePlan,
    RoutineRequest,
    RunProblem,
    SavePassMarks,
    SaveTapeSurvey,
    SessionApplied,
    SessionApplyRequest,
    SessionCollected,
    SessionCollectRequest,
    SessionUseRequest,
)
from vexsim.ui.server.checks import _checked
from vexsim.ui.server.common import FILE_TYPES, robot_config, run_problem
from vexsim.ui.server.state import UIServer

# The text files calibration writes beside its maps and plots, by their folder: a plan's (its
# program's plan/, or the plan's own) and a session's report's
TEXT_FILES = {
    ("plan", "plan.txt"),
    ("plan", "plan.yaml"),
    ("report", "report.md"),
    ("report", "changes.yaml"),
    ("report", "hardware.json"),
}


def add_session(app: FastAPI, server: UIServer) -> None:
    """Endpoints: a calibration session: program, runs, collecting, apply, pass marks."""

    # --- a calibration session (the Calibrate page, vexsim.app.calsession) -----------------

    def _detail(exc: Exception) -> JSONResponse:
        return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)

    def _session_folder(relative: str) -> Path:
        return server.workspace.session_folder(relative)

    def _session_state(relative: str, robot: str | None) -> CalibrationSessionState:
        from vexsim.app.calsession import session_state

        config = robot_config(server, robot) if robot else None
        folder = _session_folder(relative)
        return CalibrationSessionState.model_validate(
            session_state(server.workspace.root, folder, config)
        )

    @app.get("/api/calibration/program", responses={422: {"model": RunProblem}})
    def calibration_program(folder: str, robot: str | None = None):
        """A calibration program's folder: the program, whether it's right for ``robot`` as its
        config is now, the PROS project, the plan."""
        from vexsim.app.calsession import program_info

        try:
            path = _session_folder(folder)
        except ValueError as exc:
            return _detail(exc)
        try:
            config = robot_config(server, robot) if robot else None
        except RunError:  # (a config with a problem: the robot's own card says which)
            config = None
        return CalibrationProgram.model_validate(program_info(server.workspace.root, path, config))

    @app.get("/api/calibration/file", responses={404: {}})
    def calibration_file(path: str) -> Response:
        """A text file a plan or a session's fit wrote (``TEXT_FILES``), to download."""
        try:
            file = server.workspace.path(path)
        except ValueError:
            file = None
        if file is None or (file.parent.name, file.name) not in TEXT_FILES or not file.is_file():
            return JSONResponse({"detail": f"no plan or report file {path}"}, status_code=404)
        headers = {
            "Content-Disposition": f'attachment; filename="{file.name}"',
            "Cache-Control": "no-cache",
        }
        return FileResponse(file, media_type=FILE_TYPES[file.suffix.lower()], headers=headers)

    @app.get("/api/calibration/session", responses={422: {"model": RunProblem}})
    def calibration_session(path: str, robot: str | None = None):
        """A calibration session: its runs (each with what it measured, by ``robot``'s config)
        and its latest fit."""
        try:
            return _session_state(path, robot)
        except RunError as exc:
            return run_problem(exc)
        except ValueError as exc:
            return _detail(exc)

    @app.post("/api/calibration/collect", responses={422: {"model": RunProblem}})
    def calibration_collect(request: SessionCollectRequest, robot: str | None = None):
        """The calibration logs on the brain's card (or in a folder), into the session."""
        from vexsim.app.calsession import collect_logs

        try:
            folder = _session_folder(request.session)
            source = Path(request.folder).expanduser() if request.folder else None
            found = collect_logs(folder, source, again=request.again)
            for held in found["elsewhere"]:
                held["session"] = server.workspace.relative(held["session"])
            state = _session_state(request.session, robot)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return _detail(exc)
        return SessionCollected(**found, state=state)

    @app.get("/api/calibration/card")
    def calibration_card() -> CardLogs:
        """The brain's SD card in this computer, and vexsim's logs on it: a routine's for the
        autonomous check, the quick fit's routine's."""
        from vexsim.app.calsession import card_state

        return CardLogs.model_validate(card_state())

    @app.post("/api/calibration/card", responses={422: {"model": RunProblem}})
    def import_from_card(request: CardImportRequest):
        """The card's logs named, copied into a folder of the workspace (by name: the browser
        names no file outside it)."""
        from vexsim.app.calsession import import_card_logs

        try:
            folder = server.workspace.path(request.folder)
            if folder == server.workspace.root or folder.is_file():
                raise ValueError(f"{request.folder or '.'} isn't a folder of its own")
            found = import_card_logs(server.workspace.root, folder, request.names)
        except (OSError, ValueError) as exc:
            return _detail(exc)
        return CardImported.model_validate(found)

    @app.post("/api/calibration/use", responses={422: {"model": RunProblem}})
    def calibration_use(request: SessionUseRequest, robot: str | None = None):
        """Leave a run out of the fit, or put it back."""
        from vexsim.app.calsession import set_use

        try:
            set_use(_session_folder(request.session), request.file, request.use)
            return _session_state(request.session, robot)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return _detail(exc)

    @app.post("/api/calibration/apply", responses={422: {"model": RunProblem}})
    def calibration_apply(request: SessionApplyRequest):
        """A robot config's text with what the session's fit found written in (to look over in
        its editor, and save), or what its hardware tests did; or a field's, with the size its
        taped survey measured."""
        from vexsim.app.calhardware import apply_field_size, apply_hardware
        from vexsim.app.calsession import apply_session

        fits = {
            "session": (apply_session, "robot"),
            "hardware": (apply_hardware, "robot"),
            "field_size": (apply_field_size, "field"),
        }
        apply, kind = fits[request.fit]
        try:
            text, count = apply(_session_folder(request.session), request.text)
        except (OSError, ValueError) as exc:
            return _detail(exc)
        checked = configs.check_text(text, kind)
        return SessionApplied(text=text, check=_checked(checked), changes=count)

    # --- its hardware tests (vexsim.app.calhardware) ---------------------------------------

    def _hardware_state(relative: str, robot: str | None) -> HardwareState:
        from vexsim.app.calhardware import cpu_profiles, hardware_state, localization_logs

        folder = _session_folder(relative)
        config = robot_config(server, robot) if robot else None
        state = hardware_state(folder, server.workspace.relative(folder), config)
        # what the brain's speed (T9) is told by; a practice session has none to tell
        files = not state["practice"]
        state["profiles"] = cpu_profiles(server.workspace) if files else []
        state["localization_logs"] = localization_logs(server.workspace) if files else []
        return HardwareState.model_validate(state)

    @app.get("/api/calibration/hardware", responses={422: {"model": RunProblem}})
    def calibration_hardware(session: str, robot: str | None = None):
        """A session's hardware tests: whether they can be fitted, the taped survey, what the
        latest fit found."""
        try:
            return _hardware_state(session, robot)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return _detail(exc)

    @app.put("/api/calibration/tape", responses={422: {"model": RunProblem}})
    def save_tape_survey(request: SaveTapeSurvey, robot: str | None = None):
        """The taped survey, checked as the fit checks it, into the session's tape.yaml."""
        from vexsim.app.calhardware import save_survey

        try:
            save_survey(_session_folder(request.session), request.survey.model_dump())
            return _hardware_state(request.session, robot)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return _detail(exc)

    @app.get("/api/calibration/marks")
    def calibration_marks() -> PassMarks:
        """The autonomous check's pass marks: the team's, or vexsim's."""
        from vexsim.app.calsession import pass_marks

        return PassMarks.model_validate(pass_marks(server.workspace.root))

    @app.put("/api/calibration/marks", responses={422: {"model": RunProblem}})
    def save_calibration_marks(request: SavePassMarks):
        """Set the team's pass marks, in the workspace's .vexsim/calibration.yaml."""
        from vexsim.app.calsession import save_marks

        try:
            marks = save_marks(
                server.workspace.root, request.max_distance_in, request.max_heading_deg
            )
        except (OSError, ValueError) as exc:
            return _detail(exc)
        return PassMarks.model_validate(marks)

    @app.post("/api/calibration/end", responses={422: {"model": RunProblem}})
    def calibration_end(request: EndRequest):
        """Where two corners' tape marks put the robot, as the student types them."""
        from vexsim.app.calsession import end_found

        try:
            prepared = server.check(RunSpec(robot=request.robot, field=request.field))
            found = end_found(prepared.config, prepared.field or FieldConfig(), request.text)
        except RunError as exc:
            return run_problem(exc)
        except ValueError as exc:
            return _detail(exc)
        return EndFound.model_validate(found)

    # --- vexsim's logger in the competition code (the autonomous check's) ---------------------

    def _project(relative: str) -> Path:
        from vexsim.bridge.build import is_pros_project

        path = server.workspace.path(relative)
        if not is_pros_project(path):
            raise ValueError(f"{relative} isn't a PROS project")
        return path

    @app.get("/api/logger", responses={422: {"model": RunProblem}})
    def project_logger(project: str):
        """vexsim's logger in a PROS project (``ProjectLogger``): each of its files as
        ``vexsim logger add`` would find it, and whether the project's code starts a log."""
        from vexsim.app.calsession import logger_state

        try:
            found = logger_state(server.workspace.root, _project(project))
        except (OSError, ValueError) as exc:
            return _detail(exc)
        return ProjectLogger.model_validate(found)

    @app.post("/api/logger", responses={422: {"model": RunProblem}})
    def add_project_logger(request: LoggerRequest):
        """``vexsim logger add``: the logger's two files copied into the project."""
        from vexsim.app.calsession import add_project_logger

        try:
            found = add_project_logger(server.workspace.root, _project(request.project))
        except (OSError, ValueError) as exc:
            return _detail(exc)
        return ProjectLogger.model_validate(found)


def add_quick_fit(app: FastAPI, server: UIServer) -> None:
    """Endpoints: the quick fit: what it can fit, and its routine."""

    @app.get("/api/calibrate/parameters", responses={422: {"model": RunProblem}})
    def calibration_setup(robot: str):
        """The parameters a fit adjusts unless told otherwise, and every other one it can,
        with their values now."""
        from vexsim.app.calibrate import other_parameters, parameters

        try:
            config = robot_config(server, robot)
        except RunError as exc:
            return run_problem(exc)
        found = {"parameters": parameters(config), "others": other_parameters(config)}
        return CalibrationSetup.model_validate({"robot": robot, **found})

    @app.post("/api/calibrate/routine", responses={422: {"model": RunProblem}})
    def calibration_routine(request: RoutineRequest):
        """The calibration routine in a PROS project: what adding it does, or (``write``)
        adding it."""
        from vexsim.app.calibrate import routine_plan, write_routine

        try:
            config = robot_config(server, request.robot)
            project = server.workspace.path(request.project)
            if not (project / "project.pros").is_file() and not (project / "src").is_dir():
                raise ValueError(f"{request.project} isn't a PROS project")
            root = server.workspace.root
            plan = (write_routine if request.write else routine_plan)(config, project, root)
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        return RoutinePlan.model_validate(plan)
