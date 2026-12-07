"""Endpoints for this computer's settings for builds and runs (/api/preferences): the compiler,
LemLib's source and version, the physics step and the PROS CLI (``vexsim.app.preferences``)."""

from __future__ import annotations

from fastapi import FastAPI

from vexsim.app import preferences
from vexsim.ui.protocol import Preferences, PreferencesInfo
from vexsim.ui.server.state import UIServer


def add_preferences(app: FastAPI, server: UIServer) -> None:
    """Endpoints: the settings, read and saved."""

    def info(problem: str | None = None) -> PreferencesInfo:
        held = server.preferences
        return PreferencesInfo(
            saved=Preferences(**held.saved),
            environment=dict(held.fixed),
            variables=dict(preferences.VARIABLES),
            file=str(preferences.path()),
            problem=problem,
        )

    @app.get("/api/preferences")
    def read_preferences():
        """The settings as saved (read again: another vexsim may have saved them since), and
        those the environment vexsim started with sets."""
        server.preferences.reload()
        return info()

    @app.put("/api/preferences")
    def save_preferences(request: Preferences):
        """Save the settings, each checked, and set them in this server's environment for the
        builds, jobs and runs it starts from now on (but for those the environment set). One
        that isn't right saves none, and the answer says why (``problem``)."""
        try:
            server.preferences.save(request.model_dump())
        except preferences.PreferenceError as exc:
            return info(str(exc))
        except OSError as exc:
            return info(f"couldn't save them: {exc}")
        return info()
