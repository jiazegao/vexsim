"""Endpoints for the Bench page beside its job: the benchmarks run at a terminal that the
workspace's folders hold (/api/bench/folders, /api/bench/folder, /api/bench/file,
/api/bench/replay), and two benchmarks compared (/api/bench/compare)."""

from __future__ import annotations

from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse, JSONResponse, Response

from vexsim.app import benchmarks, results, runs
from vexsim.app.jsonsafe import dumps
from vexsim.app.runspec import RunError, RunSpec
from vexsim.config.field import FieldConfig
from vexsim.ui.protocol import (
    BenchCompareRequest,
    BenchFolder,
    BenchReplayRequest,
    BenchSource,
    RunProblem,
)
from vexsim.ui.server.common import FILE_TYPES, JSON, run_problem
from vexsim.ui.server.state import UIServer


class _NoBench(ValueError):
    """A benchmark asked for that isn't there (404)."""


def add_bench(app: FastAPI, server: UIServer) -> None:
    """Endpoints: benchmarks in the workspace's folders, and two compared."""

    def _folder(relative: str) -> Path:
        """A folder of the workspace's that holds a benchmark (raises _NoBench)."""
        try:
            folder = server.workspace.path(relative)
        except ValueError as exc:
            raise _NoBench(str(exc)) from None
        if not benchmarks.is_bench_folder(folder):
            why = "it has no trials.csv and bench.json"
            raise _NoBench(f"{relative} isn't a benchmark's folder: {why}")
        return folder

    def _source(source: BenchSource) -> tuple[Path, str]:
        """A benchmark's folder and what to call it: a result the app keeps, or a folder of
        the workspace's (raises _NoBench)."""
        ws = server.workspace
        if source.folder is not None:
            folder = _folder(source.folder)
            return folder, ws.relative(folder)
        store = results.results_root(ws.root, "bench")
        try:
            folder = results.result_dir(store, source.result or "")
        except ValueError as exc:
            raise _NoBench(str(exc)) from None
        if not (folder / benchmarks.TRIALS_FILE).is_file():
            raise _NoBench(f"no bench result {source.result}")
        inside = ws.root in folder.resolve().parents
        return folder, ws.relative(folder) if inside else str(folder)

    @app.get("/api/bench/folders")
    def bench_folders() -> list[BenchFolder]:
        """The workspace's folders that hold a benchmark run at a terminal (``vexsim bench
        --out``), newest first."""
        found = benchmarks.bench_folders(server.workspace.root)
        return [BenchFolder.model_validate(f) for f in found]

    @app.get("/api/bench/folder", responses={404: {}, 422: {}})
    def bench_folder(path: str) -> Response:
        """A benchmark run at a terminal, as the page shows a saved one (``BenchResult``)."""
        try:
            data = benchmarks.read_bench_folder(_folder(path), server.workspace.root)
        except _NoBench as exc:
            return JSONResponse({"detail": str(exc)}, status_code=404)
        except (OSError, ValueError, KeyError, TypeError) as exc:  # (a trials.csv mangled)
            return JSONResponse({"detail": f"can't read {path}: {exc}"}, status_code=422)
        return Response(dumps(data), media_type=JSON)

    @app.get("/api/bench/file", responses={404: {}})
    def bench_file(path: str) -> Response:
        """A file of a benchmark's folder (its report.html, CSVs, bench.json), by its
        workspace path."""
        try:
            file = server.workspace.path(path)
            _folder(server.workspace.relative(file.parent))
        except ValueError:
            file = None
        if file is None or not file.is_file() or file.suffix.lower() not in FILE_TYPES:
            return JSONResponse({"detail": f"no benchmark file {path}"}, status_code=404)
        headers = {"Content-Security-Policy": "sandbox"}  # a report is a page of its own
        if file.suffix.lower() in (".csv", ".yaml"):
            headers["Content-Disposition"] = f'attachment; filename="{file.name}"'
        return FileResponse(file, media_type=FILE_TYPES[file.suffix.lower()], headers=headers)

    @app.post("/api/bench/replay", responses={404: {}, 422: {"model": RunProblem}})
    def bench_replay(request: BenchReplayRequest) -> Response:
        """A worst case of a benchmark run at a terminal on the field, drawn with its
        scenario's robot and field (``Replay``), as a kept result's is."""
        ws = server.workspace
        try:
            data = benchmarks.read_bench_folder(_folder(request.folder), ws.root)
        except _NoBench as exc:
            return JSONResponse({"detail": str(exc)}, status_code=404)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        worst = next((w for w in data["worst"] if w["file"] == request.file), None)
        if worst is None:
            detail = f"no worst case {request.file} in {request.folder}"
            return JSONResponse({"detail": detail}, status_code=404)
        scenario = data["scenario"]
        if not scenario["robot"]:
            why = f"its scenario isn't in this folder ({scenario['path'] or 'not named'})"
            problem = RunProblem(error=f"No robot to draw {request.file} with: {why}", issues=[])
            return JSONResponse(problem.model_dump(), 422)
        try:  # (its own file: a link to one outside is refused, and isn't listed anyway)
            log = ws.path(f"{request.folder}/{worst['file']}")
            prepared = server.check(RunSpec(robot=scenario["robot"], field=scenario["field"]))
            field, robot = prepared.field or FieldConfig(), scenario["robot"]
            result = runs.replay_of(log, prepared.config, field, robot, ws.relative(log))
        except RunError as exc:
            return run_problem(exc)
        except (OSError, ValueError) as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        result["name"] = (
            f"{scenario['name']}: the worst of {worst['localizer']} / {worst['controller']} "
            f"(seed {worst['seed']})"
        )
        return Response(dumps(result), media_type=JSON)

    @app.post("/api/bench/compare", responses={404: {}, 422: {}})
    def compare(request: BenchCompareRequest) -> Response:
        """``vexsim bench compare``: B's trials against A's, paired by seed, as a list of
        ``BenchComparison`` (one for each combination compared)."""
        try:
            a = _source(request.a)
            b = _source(request.b) if request.b else None
        except _NoBench as exc:
            return JSONResponse({"detail": str(exc)}, status_code=404)
        try:
            found = benchmarks.compare_benchmarks(
                a, b, request.a_combination, request.b_combination, request.trades_time
            )
        except (OSError, ValueError, KeyError, TypeError) as exc:  # (a trials.csv mangled)
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return Response(dumps(found), media_type=JSON)
