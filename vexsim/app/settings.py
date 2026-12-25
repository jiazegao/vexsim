"""A program's settings, found without a run of one's own.

Robot code says which values it reads from its run's environment as it runs
(``vexsim::setting``, ``bot.setting``: runtime/settings.py), and vexsim keeps what it said. A
program that has never run here has said nothing yet, so the app's Settings form had nothing
to show until its first run. ``find_settings`` is that first run, made for it: the program on
the robot the form has, headless, until its ``initialize()`` has returned and a moment more (a
selector says which routines it has once they are registered), and nothing of it kept but
what the program said.
"""

from __future__ import annotations

import contextlib
import os
from typing import Any

AFTER_S = 0.2  # how long past initialize() it runs
GIVE_UP_S = 30.0  # simulated seconds initialize() gets (an IMU's calibration takes 2 or 3)


def asking(spec):
    """The run that asks ``spec``'s program: the program as it starts on that robot, in the
    environment the run gives it, and nothing else of the run. A route to run in the
    program's place, a routine to pick, a log to follow, sticks to play back, the mode and what
    its code's time costs change nothing of what ``initialize()`` says, and each can keep a run
    from starting."""
    return spec.model_copy(
        update=dict.fromkeys(("route", "routine", "follow", "input", "mode", "cpu"))
    )


def find_settings(
    spec, base: str | os.PathLike[str] | None = None, executable: str | None = None, log=None
) -> list[dict[str, Any]]:
    """The settings the program of the run ``spec`` says it reads (their rows), kept for the
    next time something asks (``runtime.settings.recall``). ``executable``: its project,
    built already (else it is built here). Raises RunError if the run can't start, and
    whatever stops the program before its ``initialize()`` is over (what stops it after
    that is its run's business: it has said its settings by then)."""
    from vexsim.app.runspec import build, check, program_factory, simulation_factory
    from vexsim.runtime.settings import remember

    prepared = check(asking(spec), base)
    program = prepared.project or prepared.program_file
    if program is None:
        return []
    if prepared.project is not None and executable is None:
        executable = build(prepared, log=log)
    make_program, mode = program_factory(prepared, executable)
    sim = simulation_factory(prepared, make_program, mode, echo=None, drawings=False)()
    try:
        started = lambda world: sim.phase not in ("disabled", "initialize")  # noqa: E731
        sim.world.run_until(started, timeout_s=GIVE_UP_S)
        if not sim.finished:
            with contextlib.suppress(Exception):
                sim.run_for(AFTER_S)
    finally:
        sim.close(at_stop=False)  # (nor a log its code started, saved on the run's card)
    rows = sim.settings.rows()
    remember(program, rows)  # (none at all is an answer too: it says it reads none)
    return rows


def settings_job(params: dict, report) -> dict:
    """A ``settings`` job: ``find_settings`` for ``params["spec"]`` (a RunSpec's data), its
    paths relative to ``params["root"]``."""
    from vexsim.app.runspec import RunSpec

    spec = RunSpec.model_validate(params["spec"])
    rows = find_settings(spec, params.get("root"), params.get("executable"), log=report)
    return {"settings": rows}
