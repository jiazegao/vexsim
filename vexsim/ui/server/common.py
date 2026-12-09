"""What the endpoints share: where the built page is, the kinds of the files served, how a run
that can't start is told, a config of the workspace found and loaded."""

from __future__ import annotations

from pathlib import Path

from fastapi.responses import JSONResponse

from vexsim.app.runspec import RunError, RunSpec
from vexsim.config.robot import RobotConfig
from vexsim.ui.protocol import RunProblem
from vexsim.ui.server.state import UIServer

STATIC = Path(__file__).parent.parent / "static"
JSON = "application/json"
FILE_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".png": "image/png",
    ".csv": "text/csv; charset=utf-8",
    ".yaml": "text/yaml; charset=utf-8",
    ".json": JSON,
    ".md": "text/markdown; charset=utf-8",
    ".txt": "text/plain; charset=utf-8",
}
DOWNLOADS = (".csv", ".yaml", ".md", ".txt")  # text files a browser saves, not shows


def run_problem(exc: RunError) -> JSONResponse:
    """Why a run can't start, as the page is told: 422 with a ``RunProblem``."""
    issues = [
        {"severity": i.severity, "location": i.location, "message": i.message} for i in exc.issues
    ]
    problem = RunProblem(error=exc.message, issues=issues)
    return JSONResponse(problem.model_dump(), status_code=422)


def config_file(server: UIServer, relative: str) -> Path:
    """A YAML file of the workspace, by its path there (raises ValueError for any other)."""
    path = server.workspace.path(relative)
    if path.suffix.lower() not in (".yaml", ".yml"):
        raise ValueError(f"{relative} isn't a YAML file")
    return path


def routine_file(server: UIServer, relative: str) -> Path:
    """A C++ source of a PROS project that holds FBLib, under its src/, by its path in the
    workspace: an auton file, whose routines the maker edits (raises ValueError for any
    other file)."""
    from vexsim.bridge.build import SOURCE_SUFFIXES
    from vexsim.bridge.runner import uses_fblib
    from vexsim.ui.server.checks import project_of_file

    path = server.workspace.path(relative)
    project = project_of_file(path)
    if path.suffix.lower() not in SOURCE_SUFFIXES or project is None:
        raise ValueError(f"{relative} isn't a source file of a PROS project")
    if not uses_fblib(project) or not path.is_relative_to(project / "src"):
        raise ValueError(f"{relative} isn't in the src/ of a project that holds FBLib")
    return path


def robot_config(server: UIServer, path: str) -> RobotConfig:
    """A robot config of the workspace, loaded and checked."""
    prepared = server.check(RunSpec(robot=path))  # raises RunError
    return prepared.config
