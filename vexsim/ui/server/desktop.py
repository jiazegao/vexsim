"""Endpoints for the app itself: the folders it can open (/api/folders), stopping it (/api/quit),
shortcuts to its folder (/api/shortcut), the VS Code extension's package
(/api/vscode/vexsim.vsix) and where it keeps its files (/api/about). And ``FolderCheck``: a
page loaded on another folder than the one open now does nothing to this one."""

from __future__ import annotations

import os
import platform
import sys
import tempfile
from pathlib import Path
from urllib.parse import quote, unquote

from fastapi import FastAPI
from fastapi.responses import JSONResponse, Response

from vexsim import __version__
from vexsim.app import folders, preferences, results, runs
from vexsim.ui.protocol import (
    About,
    FolderChoice,
    Folders,
    Kept,
    OpenFolder,
    ShortcutPlace,
    Shortcuts,
)
from vexsim.ui.server.state import FolderBusy, UIServer

# the folder a page's request is for: the full path its /api/info gave it, %-encoded
FOLDER_HEADER = "x-vexsim-folder"


class FolderCheck:
    """ASGI middleware: a page's requests say which folder they're for (``FOLDER_HEADER``), and
    those for another than the one open now are refused (409, the one open in the header):
    another was opened since the page was loaded, from another of its pages, and what this one
    shows, and would save, is the other folder's. A request that doesn't say is let through."""

    def __init__(self, app, *, server: UIServer):
        self.app = app
        self.server = server

    async def __call__(self, scope, receive, send):
        if scope["type"] == "http" and scope["path"].startswith("/api/"):
            said = dict(scope.get("headers") or ()).get(FOLDER_HEADER.encode())
            root = str(self.server.workspace.root)
            if said is not None and unquote(said.decode("latin-1")) != root:
                detail = (
                    f"vexsim has opened another folder since this page was loaded ({root}): "
                    "reload the page"
                )
                headers = {FOLDER_HEADER: quote(root)}
                response = JSONResponse({"detail": detail}, status_code=409, headers=headers)
                await response(scope, receive, send)
                return
        await self.app(scope, receive, send)


def add_desktop(app: FastAPI, server: UIServer) -> None:
    """Endpoints: the folders the app can open, stopping it, shortcuts to its folder, the VS
    Code extension's package, where it keeps its files."""

    @app.get("/api/folders")
    def list_folders() -> Folders:
        """The folders the page can open: those vexsim was started on, from outside the
        browser, and those inside the one open now that vexsim opens as folders of their own."""
        root = server.workspace.root
        recent = folders.recent()
        if server.started_on not in recent and server.started_on.is_dir():
            recent.insert(0, server.started_on)
        return Folders(
            folder=str(root),
            recent=[FolderChoice(path=str(f), name=f.name or str(f)) for f in recent],
            inside=[
                FolderChoice(path=str(i.path), name=i.relative, detail=i.detail)
                for i in folders.inside(root)
            ],
            busy=server.busy(),
        )

    @app.post("/api/folders/open", responses={409: {}, 422: {}})
    def open_folder(request: OpenFolder):
        """Open one of those folders in place of this one: the same server, its address and
        key, on another folder. Refused while a run or a job is going."""
        root = server.workspace.root
        try:
            folder = folders.openable(request.path, root, server.started_on)
        except ValueError as exc:
            return JSONResponse({"detail": str(exc)}, status_code=422)
        if folder != root:
            try:
                server.open_folder(folder)
            except FolderBusy as exc:
                detail = f"can't open another folder now: {exc}"
                return JSONResponse({"detail": detail}, status_code=409)
        return server.info()

    @app.post("/api/quit", status_code=204, responses={409: {}})
    def quit_app() -> Response:
        """Stop vexsim, as Ctrl+C in its terminal does: its runs and jobs too."""
        if server.quit is None:
            detail = "this vexsim can't be stopped from its page"
            return JSONResponse({"detail": detail}, status_code=409)
        server.quit()
        return Response(status_code=204)

    # --- shortcuts that open the folder in vexsim's window (vexsim shortcut) -----------------

    def started_with() -> dict[str, str]:
        """This environment, as vexsim was started with it: a toolchain setting that was set
        from what's saved (``Preferences``) isn't one, and a shortcut doesn't carry it (the app
        it starts reads what's saved, as this one did)."""
        environ = dict(os.environ)
        fixed = server.preferences.fixed
        for key, variable in preferences.VARIABLES.items():
            if key in fixed:
                environ[variable] = fixed[key]
            else:
                environ.pop(variable, None)
        return environ

    def shortcuts(changed=()) -> Shortcuts:
        from vexsim.ui import shortcut

        folder = server.workspace.root
        try:
            where = shortcut.places()
        except (shortcut.ShortcutError, OSError) as exc:
            return Shortcuts(folder=str(folder), places=[], problem=str(exc))
        one = shortcut.Shortcut(folder)
        places = []
        for label, place in where.items():
            path = shortcut.path_in(place, one)
            places.append(ShortcutPlace(label=label, path=str(path), made=path.exists()))
        return Shortcuts(folder=str(folder), places=places, changed=list(changed))

    @app.get("/api/shortcut")
    def read_shortcuts() -> Shortcuts:
        """Where this computer's shortcuts go, and whether the folder has one in each."""
        return shortcuts()

    @app.post("/api/shortcut", responses={422: {}})
    def make_shortcuts():
        """Make the shortcuts that open the folder in vexsim's own window (``vexsim
        shortcut``)."""
        from vexsim.ui import shortcut

        try:
            made = shortcut.make(server.workspace.root, environ=started_with())
        except (shortcut.ShortcutError, OSError) as exc:
            return JSONResponse({"detail": f"couldn't make them: {exc}"}, status_code=422)
        return shortcuts(made)

    @app.delete("/api/shortcut", responses={422: {}})
    def remove_shortcuts():
        """Remove the folder's shortcuts (``vexsim shortcut --remove``)."""
        from vexsim.ui import shortcut

        try:
            removed = shortcut.remove(server.workspace.root)
        except (shortcut.ShortcutError, OSError) as exc:
            return JSONResponse({"detail": f"couldn't remove them: {exc}"}, status_code=422)
        return shortcuts(removed)

    # --- the VS Code extension, and where vexsim keeps its files ------------------------------

    @app.get("/api/vscode/vexsim.vsix")
    def vscode_package() -> Response:
        """vexsim's VS Code extension as a .vsix (``vexsim vscode --no-install``), to install
        from the Extensions view."""
        from vexsim.ui import vsix

        with tempfile.TemporaryDirectory() as temporary:
            data = vsix.build(Path(temporary) / "vexsim.vsix").read_bytes()
        disposition = 'attachment; filename="vexsim.vsix"'
        headers = {"Content-Disposition": disposition}
        return Response(data, media_type="application/octet-stream", headers=headers)

    @app.get("/api/about")
    def about() -> About:
        """The folder open, where vexsim keeps its runs, results, builds and this computer's
        settings (each moved by its variable, when vexsim starts), and what it runs on."""
        from vexsim.bridge.build import cache_root

        root = server.workspace.root

        def kept(what: str, path: Path, variable: str) -> Kept:
            moved = bool(os.environ.get(variable))
            return Kept(what=what, path=str(path), variable=variable, moved=moved)

        return About(
            folder=str(root),
            kept=[
                kept("runs", runs.runs_root(root), "VEXSIM_RUNS_DIR"),
                kept("results", results.results_root(root, "bench").parent, "VEXSIM_RESULTS_DIR"),
                kept("builds", cache_root(), "VEXSIM_CACHE_DIR"),
                kept("settings", preferences.user_dir(), preferences.USER_DIR),
            ],
            version=__version__,
            python=platform.python_version(),
            executable=sys.executable,
            platform=sys.platform,
        )
