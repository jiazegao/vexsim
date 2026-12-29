"""Endpoints for the config editors (/api/config...), and for what the app makes new: a robot,
a benchmark scenario, a first program, a drive from a preset."""

from __future__ import annotations

from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import JSONResponse

from vexsim.app import configs, newfield, newrobot, starter, yamledit
from vexsim.ui.protocol import (
    ConfigCheckRequest,
    ConfigDriveRequest,
    ConfigFile,
    ConfigOverridesRequest,
    ConfigPatched,
    ConfigPatchRequest,
    ConfigSave,
    ConfigSaved,
    FieldExample,
    NewFieldRequest,
    NewRobot,
    NewRobotRequest,
    NewScenarioRequest,
    OverrideParam,
    WorkspaceFile,
)
from vexsim.ui.server.checks import _checked
from vexsim.ui.server.common import config_file, routine_file
from vexsim.ui.server.state import UIServer


def add_configs(app: FastAPI, server: UIServer) -> None:
    """Endpoints: configs in their editors: opened, checked, patched, saved."""

    @app.get("/api/config", responses={400: {}, 404: {}, 422: {}})
    def open_config(path: str):
        """A robot or field config, or a benchmark scenario, to edit (``ConfigFile``),
        checked."""
        try:
            file = config_file(server, path)
            read = configs.read_config(file)
        except FileNotFoundError:
            return JSONResponse({"detail": f"{path} doesn't exist"}, status_code=404)
        except UnicodeDecodeError:
            return JSONResponse({"detail": f"{path} isn't UTF-8 text"}, status_code=422)
        except (OSError, ValueError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        kind = configs.kind_of(read.text)
        if kind is None:
            detail = f"{path} isn't a robot or field config, or a benchmark scenario"
            return JSONResponse({"detail": detail}, status_code=422)
        root = server.workspace.root
        return ConfigFile(
            path=server.workspace.relative(file),
            kind=kind,
            text=read.text,
            version=read.version,
            check=_checked(configs.check_text(read.text, kind, file.parent, root)),
        )

    @app.post("/api/config/check", responses={400: {}})
    def check_config(request: ConfigCheckRequest):
        """A config's text as it's being typed, checked (``ConfigCheck``): with its ``path``,
        a scenario's robot and field too, found from its folder."""
        try:
            folder = _folder(request.path)
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        root = server.workspace.root
        return _checked(configs.check_text(request.text, request.kind, folder, root))

    @app.post("/api/config/patch", responses={400: {}, 422: {}})
    def patch_config(request: ConfigPatchRequest):
        """A config's text changed in place: numbers a drag on the editor's diagram moved,
        and the Design view's changes (a value set, a list item added, moved or removed, a
        key renamed), everything else in it as it was; checked as a check with its ``path``
        is."""
        try:
            folder = _folder(request.path)
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=400)
        edits = [
            configs.Edit(e.location, e.value)
            if e.op is None
            else yamledit.Change(e.op, e.location, e.value)
            for e in request.edits
        ]
        try:
            text = yamledit.apply(request.text, edits)
        except configs.PatchError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        checked = configs.check_text(text, request.kind, folder, server.workspace.root)
        return ConfigPatched(text=text, check=_checked(checked))

    def _folder(path: str | None) -> Path | None:
        """The folder of a config of the workspace, by its path (raises ValueError)."""
        return None if path is None else config_file(server, path).parent

    @app.post("/api/config/overrides", responses={422: {}})
    def config_overrides(request: ConfigOverridesRequest):
        """Fitted values set under a robot config's ``overrides``, in its text."""
        try:
            text = configs.set_overrides(request.text, request.values)
        except configs.PatchError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return ConfigPatched(text=text, check=_checked(configs.check_text(text, "robot")))

    @app.put("/api/config", responses={400: {}, 404: {}, 409: {}})
    def save_config(request: ConfigSave):
        """Write a config, in its own line endings; refused (409, with the version on disk)
        if it changed since it was opened. An FBLib project's auton file too (its routines'
        maker saves it)."""
        try:
            file = config_file(server, request.path)
        except ValueError as exc:
            try:
                file = routine_file(server, request.path)
            except ValueError:
                return JSONResponse({"detail": str(exc)}, status_code=400)
        with server.saving:
            try:
                current = configs.read_config(file)
            except FileNotFoundError:
                detail = f"{request.path} doesn't exist any more"
                return JSONResponse({"detail": detail}, status_code=404)
            except (OSError, UnicodeDecodeError) as exc:
                return JSONResponse({"detail": str(exc)}, status_code=400)
            if request.version is not None and request.version != current.version:
                detail = f"{request.path} changed on disk since you opened it"
                return JSONResponse({"detail": detail, "version": current.version}, status_code=409)
            try:
                version = configs.write_config(file, request.text, current)
            except OSError as exc:
                return JSONResponse(
                    {"detail": f"can't save {request.path}: {exc}"}, status_code=500
                )
        return ConfigSaved(version=version)


def add_new(app: FastAPI, server: UIServer) -> None:
    """Endpoints: what the app makes: a robot, a field, a scenario, a first program, a drive from a
    preset."""

    @app.post("/api/config/new", responses={422: {}})
    def new_robot(request: NewRobotRequest):
        """A new robot config in the workspace (never over a file): to draw, on a drive
        preset, or a copy of a robot."""
        try:
            file = config_file(server, request.path)
            copy = None if request.source is None else config_file(server, request.source)
            newrobot.create(file, request.name.strip() or "New robot", request.preset, copy)
        except (configs.PatchError, ValueError, OSError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return NewRobot(path=server.workspace.relative(file))

    @app.get("/api/overrides")
    def override_params() -> list[OverrideParam]:
        """Every key a robot config's overrides takes, with its default and its words (the
        Design view's Overrides form)."""
        from vexsim.physics.params import override_catalog

        return [
            OverrideParam(
                key=p.key,
                group=p.group,
                name=p.name,
                default=p.default,
                choices=list(p.choices),
                about=p.about,
            )  # fmt: skip
            for p in override_catalog()
        ]

    @app.get("/api/fields/examples")
    def field_examples() -> list[FieldExample]:
        """vexsim's example fields, that a new field can start from (none, installed without
        them)."""
        found = newfield.examples()
        return [FieldExample(file=e.file, name=e.name, detail=e.detail) for e in found]

    @app.post("/api/fields/new", responses={422: {}})
    def new_field(request: NewFieldRequest):
        """A new field config in the workspace (never over a file): an empty field, or a copy
        of one of vexsim's example fields."""
        try:
            file = config_file(server, request.path)
            newfield.create(file, request.name.strip() or "New field", request.example)
        except (configs.PatchError, ValueError, OSError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return WorkspaceFile(path=server.workspace.relative(file))

    @app.post("/api/scenarios/new", responses={422: {}})
    def new_scenario(request: NewScenarioRequest):
        """A benchmark scenario to start from, in the workspace (never over a file): a task for
        a robot on a field, with the task's built-in controllers, and what else a scenario can
        hold written in it, to open in its editor."""
        ws = server.workspace
        try:
            file = config_file(server, request.path)
            robot = server.robot_file(request.robot)
            field = server.robot_file(request.field) if request.field else None
            name = request.name.strip() or "New scenario"
            configs.new_scenario(file, name, robot, field, request.task, ws.relative(file))
        except (configs.PatchError, ValueError, OSError) as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return WorkspaceFile(path=ws.relative(file))

    @app.post("/api/programs/starter", responses={422: {}})
    def starter_program():
        """A first program written into the workspace's programs/ folder (never over a
        file): a short autonomous routine and a tank drive, to run, read and change."""
        try:
            file = starter.write_starter(server.workspace.root)
        except OSError as exc:
            return JSONResponse({"detail": f"can't write the program: {exc}"}, status_code=422)
        return WorkspaceFile(path=server.workspace.relative(file))

    @app.post("/api/config/drive", responses={422: {}})
    def config_drive(request: ConfigDriveRequest):
        """A drivetrain preset put on a robot config's text, the rest of it as it was."""
        try:
            text = yamledit.apply(
                request.text, newrobot.preset_changes(request.text, request.preset)
            )
        except configs.PatchError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        return ConfigPatched(text=text, check=_checked(configs.check_text(text, "robot")))
