"""Endpoints for the autonomous maker (/api/route...), and a PROS project's routines."""

from __future__ import annotations

import os
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import JSONResponse, Response

from vexsim.app import configs, yamledit
from vexsim.app.runspec import RunError
from vexsim.ui.protocol import (
    ConvertedRoute,
    ConvertRouteRequest,
    ExportedFile,
    ExportedLibrary,
    ExportedRoutine,
    FblibRoutineMade,
    FblibRoutineRequest,
    FindSettings,
    FoundSettings,
    MirroredRoute,
    MirrorRouteRequest,
    NewRoute,
    NewRouteRequest,
    NotRoutineInfo,
    ProgramSettings,
    ProjectRoutines,
    RouteCheckRequest,
    RouteFile,
    RouteInfo,
    RoutePatched,
    RoutePatchRequest,
    RoutesExport,
    RoutesExportRequest,
    RoutineInfo,
    RunProblem,
)
from vexsim.ui.server.checks import _route_checked, _routine_checked, project_of_file
from vexsim.ui.server.common import config_file, routine_file
from vexsim.ui.server.state import UIServer


def add_routes(app: FastAPI, server: UIServer) -> None:
    """Endpoints: routes in the maker: opened, checked, patched, new, mirrored, exported, and
    one from before FBLib's routines were C++ converted into one. In a
    project that holds FBLib, a route is a routine in its C++ (app/cppread.py), addressed by
    its file and its name, and edited in place (app/cppedit.py)."""

    def _route_file(relative: str) -> Path:
        path = config_file(server, relative)
        from vexsim.app.routes import project_of

        if project_of(path) is None:
            raise ValueError(f"{relative} isn't in a PROS project's routes/ folder")
        return path

    @app.get("/api/route", responses={400: {}, 404: {}, 422: {}})
    def open_route(
        path: str, routine: str | None = None, robot: str | None = None, field: str | None = None
    ):
        """A route to edit (``RouteFile``), checked; an FBLib ``routine`` of the file ``path``
        (drawn with the run's ``robot`` and ``field``)."""
        try:
            file = _route_file(path) if routine is None else routine_file(server, path)
            read = configs.read_config(file)
        except FileNotFoundError:
            return JSONResponse({"detail": f"{path} doesn't exist"}, status_code=404)
        except UnicodeDecodeError:
            return JSONResponse({"detail": f"{path} isn't UTF-8 text"}, status_code=422)
        except (OSError, ValueError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        ws = server.workspace
        if routine is not None:
            check = _routine_checked(ws, file, routine, read.text, robot, field)
        else:
            check = _route_checked(ws, file, read.text)
        return RouteFile(
            path=ws.relative(file), text=read.text, version=read.version, check=check,
            routine=routine,
        )  # fmt: skip

    @app.post("/api/route/check", responses={400: {}})
    def check_route(request: RouteCheckRequest):
        """A route's text as it's being edited, checked."""
        try:
            if request.routine is not None:
                file = routine_file(server, request.path)
                return _routine_checked(
                    server.workspace, file, request.routine, request.text, request.robot,
                    request.field,
                )  # fmt: skip
            file = _route_file(request.path)
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        return _route_checked(server.workspace, file, request.text)

    @app.post("/api/route/patch", responses={400: {}, 422: {}})
    def patch_route(request: RoutePatchRequest):
        """A route's text changed in place (a value set, a step added, inserted, moved or
        removed), everything else in it, comments and all, as it was. An FBLib routine's
        C++ likewise (app/cppedit.py): a change of its name names it from then on."""
        try:
            file = (
                _route_file(request.path)
                if request.routine is None
                else routine_file(server, request.path)
            )
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        if request.routine is not None:
            from vexsim.app import cppedit

            project = project_of_file(file)
            changes = [cppedit.Change(e.op, e.location, e.value) for e in request.edits]
            name = request.routine
            for change in changes:  # (a new name: it's checked by that name)
                if change.location == "name" and change.op == "set":
                    name = str(change.value).strip()
            try:
                text, read = cppedit.applied(
                    request.text, changes, project=project, routine=request.routine,
                    file=file.relative_to(project).as_posix(),
                )  # fmt: skip
            except configs.PatchError as exc:
                return JSONResponse({"detail": str(exc)}, status_code=422)
            check = _routine_checked(
                server.workspace, file, name, text, request.robot, request.field, read=read
            )
            return RoutePatched(text=text, check=check)
        changes = [yamledit.Change(e.op, e.location, e.value) for e in request.edits]
        try:
            text = yamledit.apply(request.text, changes)
        except configs.PatchError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return RoutePatched(text=text, check=_route_checked(server.workspace, file, text))

    @app.post("/api/routes/new", responses={422: {}})
    def new_route(request: NewRouteRequest):
        """A new route in a PROS project's routes/ folder, with no steps (never over a
        file): its robot and field relative to it, its start as LemLib has it."""
        from vexsim.app import routes
        from vexsim.bridge.build import is_pros_project
        from vexsim.bridge.runner import project_libraries

        ws = server.workspace
        try:
            project = ws.path(request.project)
            if not is_pros_project(project):
                raise ValueError(f"{request.project} isn't a PROS project")
            if "fblib" in project_libraries(project) and request.library != "lemlib":
                return _new_routine(project, request)
            folder = project / routes.FOLDER
            name = request.name.strip() or "New route"
            file = folder / routes.route_file_name(name)
            stem, count = file.stem, 2
            while file.exists():
                file, count = folder / f"{stem}_{count}.yaml", count + 1
            relative = {
                key: Path(os.path.relpath(ws.path(value), folder)).as_posix() if value else None
                for key, value in (("robot", request.robot), ("field", request.field))
            }
            x, y, heading = request.start
            start = (x, y, (90.0 - heading) % 360.0)  # LemLib's theta
            # LemLib's motions (a project that holds FBLib made a routine, above)
            held = project_libraries(project)
            if request.library == "fblib":
                theirs = " and ".join(k.replace("lemlib", "LemLib") for k in held) or "neither"
                raise ValueError(f"{request.project} holds no FBLib (it has {theirs})")
            if "lemlib" not in held:
                theirs = " and ".join(k.replace("fblib", "FBLib") for k in held) or "neither"
                raise ValueError(f"{request.project} holds no LemLib (it has {theirs})")
            text = routes.new_route_text(name, relative["robot"], relative["field"], start)
            folder.mkdir(exist_ok=True)
            with open(file, "x", encoding="utf-8", newline="\n") as out:
                out.write(text)
        except (ValueError, OSError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return NewRoute(path=ws.relative(file))

    def _new_routine(project: Path, request: NewRouteRequest) -> NewRoute:
        """A new routine (an FBLib project's, in its auton file), starting where the run bar
        has the robot, registered under the name given (``cppedit.new_routine``)."""
        from vexsim.app import cppedit
        from vexsim.bridge.fbroutines import find_fblib_routines

        rel = find_fblib_routines(project).auton_file
        path = project / rel
        before = configs.read_config(path) if path.is_file() else None
        x, y, heading = request.start
        start = (x, y, (90.0 - heading) % 360.0)  # LemLib's theta
        name = request.name.strip() or "New routine"
        taken = {r.display for r in find_fblib_routines(project).routines}
        shown, count = name, 2
        while shown in taken:
            shown, count = f"{name} {count}", count + 1
        made = cppedit.new_routine(
            project, rel, before.text if before else None, shown, start=start
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        configs.write_config(path, made.text, before)
        return NewRoute(path=server.workspace.relative(path), routine=made.display, note=made.note)

    def _routine_text(path: str, text: str | None = None) -> tuple[Path, Path, str, object]:
        """An auton file, its project, its text as saved, and how it's written; refuses a
        ``text`` that isn't what's saved (a routine made from it goes into the file)."""
        file = routine_file(server, path)
        read = configs.read_config(file)
        if text is not None and text.replace("\r\n", "\n") != read.text:
            raise ValueError(f"save {path} first: the copy goes into the file as it's saved")
        return file, project_of_file(file), read.text, read

    @app.post("/api/routines/duplicate", responses={422: {}})
    def duplicate_routine(request: FblibRoutineRequest):
        """A copy of an FBLib routine after it in its file, registered as ``name`` (or its
        name with "(copy)")."""
        from vexsim.app import cppedit

        try:
            file, project, text, read = _routine_text(request.path)
            rel = file.relative_to(project).as_posix()
            made = cppedit.duplicate_routine(
                project, text, request.routine, request.name or f"{request.routine} (copy)", rel
            )
            configs.write_config(file, made.text, read)
        except (ValueError, OSError) as exc:  # (PatchError is a ValueError)
            return JSONResponse({"detail": str(exc)}, status_code=422)
        notes = [made.note] if made.note else []
        return FblibRoutineMade(path=request.path, routine=made.display, notes=notes)

    @app.post("/api/routines/delete", responses={422: {}})
    def delete_routine(request: FblibRoutineRequest):
        """An FBLib routine taken out of its file, with its FBLIB_AUTON line (one registered
        elsewhere is refused)."""
        from vexsim.app import cppedit

        try:
            file, project, text, read = _routine_text(request.path)
            rel = file.relative_to(project).as_posix()
            changed = cppedit.delete_routine(project, text, request.routine, rel)
            configs.write_config(file, changed, read)
        except (ValueError, OSError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return FblibRoutineMade(path=request.path, routine=request.routine)

    @app.post("/api/routes/mirror", responses={400: {}, 422: {}})
    def mirror_route(request: MirrorRouteRequest):
        """A copy of a route beside it, mirrored for the other side of the field (never over
        a file): its path, and what couldn't be mirrored. An FBLib routine's copy goes after
        it in its file (saved first)."""
        from vexsim.app import routes

        if request.routine is not None:
            from vexsim.app import cppedit

            try:
                file, project, text, read = _routine_text(request.path, request.text)
                rel = file.relative_to(project).as_posix()
                made, notes = cppedit.mirror_routine(
                    project, text, request.routine, request.axis, rel
                )
                configs.write_config(file, made.text, read)
            except (ValueError, OSError) as exc:
                return JSONResponse({"detail": str(exc)}, status_code=422)
            return MirroredRoute(path=request.path, notes=notes, routine=made.display)
        try:
            file = _route_file(request.path)
            text, notes = routes.mirror_text(request.text, file, request.axis)
            made, count = file.with_name(f"{file.stem}_mirrored.yaml"), 2
            while made.exists():
                made, count = file.with_name(f"{file.stem}_mirrored_{count}.yaml"), count + 1
            with open(made, "x", encoding="utf-8", newline="") as out:
                out.write(text)
        except (ValueError, OSError, configs.PatchError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return MirroredRoute(path=server.workspace.relative(made), notes=notes)

    def _routes_export(
        project: str, update_library: bool, write: bool
    ) -> RoutesExport | JSONResponse:
        from vexsim.app import autons

        ws = server.workspace
        try:
            folder = ws.path(project)
            done = (autons.export if write else autons.plan_export)(folder, update_library)
        except (ValueError, OSError) as exc:  # ExportError is a ValueError
            return JSONResponse({"detail": str(exc)}, status_code=422)
        library = done.library
        return RoutesExport(
            project=ws.relative(folder),
            routines=[
                ExportedRoutine(name=r.name, route=r.route, start=r.start) for r in done.routines
            ],
            files=[ExportedFile(path=f.path, state=f.state, diff=f.diff()) for f in done.files],
            left_out=done.left_out,
            notes=done.notes,
            library=None
            if library is None
            else ExportedLibrary(
                state=library.state, says=library.describe(), can_update=library.can_update,
                updated=done.updated,
            ),
        )  # fmt: skip

    @app.get("/api/routes/export", responses={422: {}})
    def plan_routes_export(project: str, update_library: bool = False):
        """What exporting a project's routes would write (``RoutesExport``), written nowhere."""
        return _routes_export(project, update_library, write=False)

    @app.post("/api/routes/export", responses={422: {}})
    def routes_export(request: RoutesExportRequest):
        """A project's routes written into it as routines: only the files that change."""
        return _routes_export(request.project, request.update_library, write=True)

    def _convert(path: str, write: bool) -> ConvertedRoute | JSONResponse:
        from vexsim.app.autons import convert

        ws = server.workspace
        file = None
        try:
            file = _route_file(path)
            done = convert(file, write=False)
            auton = ws.relative(done.project / done.file.path)
            ws.path(auton)  # (one a link leads out of the folder with isn't written)
            if write:
                done = convert(file)
        except (ValueError, OSError) as exc:  # ExportError is a ValueError
            # (the command names the route's file as it's given it: here, as the workspace does)
            detail = str(exc) if file is None else str(exc).replace(str(file), path)
            return JSONResponse({"detail": detail}, status_code=422)
        change = done.file

        def listed(config: Path | None) -> str | None:
            try:
                return None if config is None else ws.relative(ws.path(ws.relative(config)))
            except ValueError:  # (outside the folder: the run bar can't have it)
                return None

        return ConvertedRoute(
            path=auton, routine=done.display, function=done.name, notes=done.notes,
            file=ExportedFile(path=change.path, state=change.state, diff=change.diff()),
            robot=listed(done.robot), field=listed(done.field_config),
        )  # fmt: skip

    @app.get("/api/routes/convert", responses={422: {}})
    def plan_route_conversion(path: str):
        """What converting an FBLib route into a routine of its project's auton file would
        write (``ConvertedRoute``), written nowhere."""
        return _convert(path, write=False)

    @app.post("/api/routes/convert", responses={422: {}})
    def convert_route(request: ConvertRouteRequest):
        """An FBLib route written into its project's auton file as a routine, registered
        under the route's name. The route's file stays."""
        return _convert(request.path, write=True)


def add_routines(app: FastAPI, server: UIServer) -> None:
    """Endpoints: a PROS project's routines and routes, and a program's settings."""

    @app.get("/api/settings", responses={422: {"model": RunProblem}})
    def program_settings(program: str):
        """The settings a program said it reads from its run's environment, the last time it
        ran (``ProgramSettings``): what the run bar offers as a form."""
        from vexsim.runtime.settings import recall

        try:
            path = server.workspace.path(program)
        except ValueError as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        if path.name == "project.pros":  # a project, named by its file
            path = path.parent
        rows = recall(path)
        return ProgramSettings(program=program, known=rows is not None, settings=rows or [])

    @app.post("/api/settings/find")
    def find_settings(request: FindSettings):
        """The settings the program of the run ``request`` describes says it reads
        (``FoundSettings``), found by running it for a moment: for a program that hasn't
        run here yet, so that the run bar has its form before a first run. It answers once
        the program is built and its ``initialize()`` has returned. A program that can't be
        asked (it doesn't build, it stops before then) is an answer too, not an error: the
        page asked on its own, and says why beside the form's place (``problem``)."""
        program = request.spec.program or ""
        try:
            rows = server.find_settings(request.spec)
        except RunError as exc:
            return FoundSettings(program=program, known=False, settings=[], problem=exc.message)
        return FoundSettings(program=program, known=True, settings=rows)

    @app.get("/api/routines", responses={422: {"model": RunProblem}})
    def project_routines(project: str) -> Response:
        """A PROS project's autonomous routines (``ProjectRoutines``), to pick one to run."""
        from vexsim.bridge.build import is_pros_project
        from vexsim.bridge.routines import AUTON_HEADER, find_routines

        try:
            folder = server.workspace.path(project)
        except ValueError as exc:
            return JSONResponse(RunProblem(error=str(exc), issues=[]).model_dump(), 422)
        folder = folder.parent if folder.is_file() else folder  # project.pros, say
        if not is_pros_project(folder):
            problem = RunProblem(error=f"{project} isn't a PROS project", issues=[])
            return JSONResponse(problem.model_dump(), 422)
        found = find_routines(folder)
        header = AUTON_HEADER  # (an FBLib project's: the file its registered routines are in)
        if found is not None and found.fblib:
            header = found.header.relative_to(folder).as_posix()
        listed = ProjectRoutines(
            header=header,
            found=found is not None,
            routines=[
                RoutineInfo(
                    name=r.name,
                    line=r.line,
                    source=r.source,
                    start=r.start_pose(),
                    display=r.display,
                    registered=r.registered,
                )  # fmt: skip
                for r in (found.routines if found else [])
            ],
            others=[
                NotRoutineInfo(name=o.name, line=o.line, why=o.why)
                for o in (found.others if found else [])
            ],
            routes=_routes(folder),
        )
        unused = {"routes"} if not listed.routes else set()  # a project without routes: as before
        return Response(listed.model_dump_json(exclude=unused), media_type="application/json")

    def _routes(project: Path) -> list[RouteInfo]:
        """The project's routes, as a run takes them."""
        from vexsim.app.runspec import route_defaults

        ws = server.workspace
        listed = []
        for item in ws.scan_routes(project):
            if item.routine is not None:
                continue  # (an FBLib routine: listed among the routines)
            given = route_defaults(item.path, ws.root)
            listed.append(
                RouteInfo(
                    path=item.path,
                    name=item.name,
                    robot=given.get("robot"),
                    field=given.get("field"),
                    start=given.get("start"),
                    problem=item.problem or None,
                )  # fmt: skip
            )
        return listed
