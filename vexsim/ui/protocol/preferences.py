"""A computer's settings for builds and runs (``vexsim.app.preferences``): the compiler, LemLib's
source and version, the physics step and the PROS CLI."""

from __future__ import annotations

from typing import Literal

from vexsim.ui.protocol.base import _Message


class Preferences(_Message):
    """The user's settings for builds and runs on this computer (``PUT /api/preferences``),
    each the value of an environment variable vexsim reads; "" leaves it to vexsim."""

    cxx: str = ""  # VEXSIM_CXX: the g++ that builds PROS projects, a name on PATH or its path
    lemlib_source: str = ""  # VEXSIM_LEMLIB_SOURCE: a LemLib checkout to build from (offline)
    lemlib_version: str = ""  # VEXSIM_LEMLIB_VERSION: for a project whose project.pros has none
    # VEXSIM_STEP: the physics step; "" automatic; check: both, compared at every step (slow)
    step: Literal["", "python", "compiled", "check"] = ""
    pros: str = ""  # VEXSIM_PROS: the PROS CLI collecting over USB runs; "" pros, on PATH


class PreferencesInfo(_Message):
    """The settings (``GET /api/preferences``, and the answer to a save): as saved, and those
    an environment variable set before vexsim started, which win over what's saved. A setting
    that isn't right (a compiler that isn't there, say) is an answer too, not an error: the
    save says why it saved nothing (``problem``)."""

    saved: Preferences
    environment: dict[str, str]  # setting -> its variable's value, where one was set at start
    variables: dict[str, str]  # setting -> its environment variable (VEXSIM_CXX...)
    file: str  # where they're kept
    problem: str | None = None  # why a save saved nothing
