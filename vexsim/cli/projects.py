"""PROS projects: ``vexsim build``, ``doctor``, ``routines`` and ``route``."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from vexsim.cli.common import (
    EXIT_INVALID,
    EXIT_OK,
    _parse_start,
    _print_issues,
    _print_run_error,
)
from vexsim.config.robot import NOISE_PRESETS


def cmd_build(args: argparse.Namespace) -> int:
    from vexsim.bridge.build import BuildError, build_project, find_toolchain

    try:
        toolchain = find_toolchain(args.cxx)
        result = build_project(
            args.project, toolchain=toolchain, workers=args.jobs, debug=args.debug, log=print
        )
    except BuildError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    if not result.linked:
        status = "up to date"
    else:
        status = f"built ({result.compiled} of {result.total} sources compiled)"
    print(f"{status} in {result.seconds:.1f} s")
    print(f"  {result.executable}")
    return EXIT_OK


def cmd_routines(args: argparse.Namespace) -> int:
    from vexsim.bridge.build import is_pros_project
    from vexsim.bridge.routines import AUTON_HEADER, find_routines

    if not is_pros_project(args.project):
        print(f"error: {args.project} is not a PROS project")
        return EXIT_INVALID
    found = find_routines(args.project)
    if found is None:
        print(f"{args.project} has no {AUTON_HEADER}, so no routines")
        return EXIT_OK
    if found.fblib:
        _print_fblib_routines(args.project, found)
        _print_fblib_note(args.project)
        return EXIT_OK
    print(f"Routines in {found.header} (vexsim run --routine NAME):")
    width = max((len(r.name) for r in found.routines), default=0) + 2
    for r in found.routines:
        if r.source is None:
            where = "vexsim can't tell which file defines it, so a run can't pick it"
        elif r.start is None:
            where = f"defined in {r.source}"
        else:
            x, y, heading = r.start_pose()
            theta = r.start[2]
            where = f"starts at --start={x:g},{y:g},{heading:g} (setPose {x:g}, {y:g}, {theta:g})"
        print(f"  {r.name:<{width}}{where}")
    if not found.routines:
        print("  (none)")
    for other in found.others:
        print(f"Not a routine: {other.name}() (line {other.line}) {other.why}")
    _print_fblib_note(args.project)
    return EXIT_OK


def _print_fblib_note(project: str) -> None:
    """For a project that holds an FBLib from before it could run a routine by its name:
    what it needs (its routines run through the switch, if it has an auton.hpp, and the
    autonomous maker can't run them)."""
    from vexsim.bridge.runner import library_missing, uses_fblib

    missing = library_missing(project, "fblib") if uses_fblib(project) else None
    if missing:
        print(f"note: {missing}")


def _print_fblib_routines(project: str, found) -> int:
    """An FBLib project's routines: each registered one under its name, then the auton
    file's other ``void name()`` functions."""
    print(f"Routines of {project}, registered with FBLib's selector (vexsim run --routine NAME):")
    width = max((len(r.display or r.name) for r in found.routines), default=0) + 2
    for r in found.routines:
        where = f"{r.name}() in {r.source}:{r.line}"
        if r.start is not None:
            x, y, heading = r.start_pose()
            where += f", starts at --start={x:g},{y:g},{heading:g}"
        if r.hidden:
            where += " (static or in an anonymous namespace: a run can't run it by name)"
        shown = r.display if r.registered else r.name
        k = found.routines.index(r)
        if not r.registered and (k == 0 or found.routines[k - 1].registered):
            auton = found.header.relative_to(Path(project)).as_posix()
            print(f"Other functions a routine can be, in {auton} (not registered):")
        print(f"  {shown:<{width}}{where}")
    if not found.routines:
        print("  (none)")
    return EXIT_OK


def cmd_route(args: argparse.Namespace) -> int:
    """``vexsim route check|run FILE``: a route read and checked, or run headless; ``vexsim
    route check|run PROJECT ROUTINE``: an FBLib project's routine likewise."""
    from vexsim.app.routes import (
        label,
        load_route,
        own_account,
        run_json,
        run_route,
        run_routine,
    )
    from vexsim.app.runspec import RunError
    from vexsim.runtime.motions import AS_ASKED, SAYS

    routine = getattr(args, "routine", None)
    if routine:
        from vexsim.app.cppread import check_routine

        checked = check_routine(args.file, routine)
        shown = f"Routine {routine} of {args.file}"
    else:
        checked = load_route(args.file)
        shown = f"Route  {args.file}"
    route = checked.route
    if route is None or checked.errors:
        print(shown)
        _print_issues(checked.issues)
        return EXIT_INVALID
    if args.action == "check":
        if checked.routine is not None:
            read = checked.routine
            print(f"{shown}: {read.routine.name}() in {read.file}")
            if route.start is not None:
                x, y, theta = route.start
                print(f"  starts at ({x:g}, {y:g}, {theta:g}), {len(route.steps)} step(s)")
            else:
                print(f"  no setPose of numbers starts it; {len(route.steps)} step(s)")
        else:
            x, y, theta = route.start
            print(f"{shown}: {route.name}")
            print(f"  starts at ({x:g}, {y:g}, {theta:g}), {len(route.steps)} step(s)")
        for number, step in enumerate(route.steps, 1):
            kind = (
                f"{step.kind}: "
                if checked.routine is not None and step.kind in ("code", "call")
                else ""
            )
            print(f"  {number:>3}  {kind}{label(step)}")
        drive = checked.drive
        if drive is not None:  # its arcs and paths drive with it
            given = (
                f"its drive: section gives {', '.join(route.drive)}"
                if route.drive
                else "vexsim's, from the robot"
            )
            print(
                f"Drive model ({given}): kS {drive.kS:g} V, "
                f"kV {drive.kV:g} V per in/s, kA {drive.kA:g} V per in/s², kT {drive.kT:g} V, "
                f"kP {drive.kP:g} V per in/s"
            )
            print(
                f"  plans within {drive.max_velocity:g} in/s, {drive.max_accel:g} in/s², and "
                f"{drive.max_lateral_accel:g} in/s² turning at speed"
            )
        functions = checked.functions
        if args.functions and functions is not None:
            print(f"Functions a step can call ({', '.join(route.functions) or 'no headers'}):")
            for fn in functions.functions:
                print(f"  {fn.declaration()}")
            for other in functions.others:
                print(f"  not callable: {other.name}() (line {other.line}) {other.why}")
        _print_issues(checked.issues)
        if not checked.issues:
            print("  no problems")
        return EXIT_OK

    def log(line: str) -> None:  # the build's: with --json, stdout is the JSON alone
        print(line, file=sys.stderr if args.json else sys.stdout)

    try:
        if routine:
            start = (args.start.x, args.start.y, args.start.heading) if args.start else None
            result = run_routine(
                args.file, routine, robot=args.robot, field=args.field, start=start,
                seed=args.seed, noise=args.noise, log=log,
            )  # fmt: skip
        else:
            result = run_route(args.file, seed=args.seed, noise=args.noise, log=log)
    except RunError as exc:
        _print_run_error(exc)
        return EXIT_INVALID
    if args.json:  # (as the app's maker copies or saves it)
        sys.stdout.write(run_json(result))
        return EXIT_OK if result["error"] is None else EXIT_INVALID
    if result["error"]:
        print(f"error: {result['error']}")
    ended = result["ended_s"]
    print(
        f"{route.name}: {len(route.steps)} step(s)"
        + (
            f", done {ended:.2f} s into the {result['period_s']:g} s autonomous period"
            if result["finished"]
            else ""
        )
    )
    # (an FBLib routine has FBLib's own plan of it too: its dry run of the steps)
    plan = result.get("plan")
    planned = {s["number"]: s for s in plan["steps"]} if plan else {}
    library = route.motions.title
    # (and one of vexsim's own motions, an arc or a smooth path, says how it went by itself)
    accounts = [own_account(s) for s in result["steps"]]
    says_so = "by its own account"
    wide = max(map(len, [says_so, *accounts])) if any(accounts) else 0
    row = "  {:>4}  {:>7}  {:>8}  {:<20}  {:<20}  " + ("{:<20}  " if plan else "{}")
    row += (f"{{:<{wide}}}  " if wide else "{}") + "{}"
    head = ["step", "ends at", "took (s)", "robot (x, y, θ)", f"{library} (x, y, θ)"]
    print(row.format(*head, f"{library}'s plan" if plan else "", says_so if wide else "", "what"))

    def spot(pose) -> str:
        return ", ".join(f"{v:.1f}" for v in pose) if pose else "-"

    for step, account in zip(result["steps"], accounts, strict=True):
        there = spot(planned.get(step["number"], {}).get("pose")) if plan else ""
        if step["ended_s"] is None:
            where = "didn't end" if step["started_s"] is not None else "didn't start"
            print(row.format(step["number"], where, "", "", "", there, account, step["label"]))
            continue
        flag = " (used up its timeout)" if step["timed_out"] else ""
        word = step.get("result")  # the motion's own word for how it ended
        if word and not step["timed_out"] and word.lower() not in AS_ASKED:
            says = SAYS.get(word)
            flag = f" ({word}{f': {says}' if says else ''})"
        ended, took = f"{step['ended_s']:.3f}", f"{step['duration_s']:.3f}"
        cells = [step["number"], ended, took, spot(step["pose"]), spot(step["lemlib"])]
        print(row.format(*cells, there, account, step["label"] + flag))
    if wide:
        print(
            f"  By its own account: how far {library}'s odometry left an arc or a path from its "
            "target, and how fast it still moved"
        )
    if plan and plan["error"]:
        print(f"  {library}'s plan: {plan['error']}")
    elif plan and plan["seconds"] is not None:
        print(
            f"  {library}'s plan is its own dry run of the steps, on an ideal drive: "
            f"{plan['seconds']:.2f} s of motion"
        )
    return EXIT_OK if result["error"] is None else EXIT_INVALID


def cmd_route_convert(args: argparse.Namespace) -> int:
    """``vexsim route convert ROUTE``: an FBLib route written into its project's auton file
    as a routine."""
    from vexsim.app.autons import ExportError, convert

    try:
        done = convert(args.file, write=not args.dry_run)
    except ExportError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    change = done.file
    print(
        f"{done.route} as the routine {done.name}(), registered as {done.display!r}: "
        f"{change.path} ({change.state})"
    )
    if args.diff:
        print("".join("    " + line for line in change.diff().splitlines(keepends=True)), end="")
    for note in done.notes:
        print(f"  note: {note}")
    print("Nothing written (--dry-run)." if args.dry_run else f"Wrote {change.path}.")
    return EXIT_OK


def cmd_route_export(args: argparse.Namespace) -> int:
    """``vexsim route export PROJECT``: the project's routes written into it as routines."""
    from vexsim.app.autons import ExportError, export, plan_export

    try:
        done = (plan_export if args.dry_run else export)(args.project, args.update_library)
    except ExportError as exc:
        print(f"error: {exc}")
        return EXIT_INVALID
    print(f"Routes of {args.project}, as routines:")
    for routine in done.routines:
        x, y, theta = routine.start
        print(f"  {routine.name}()  from {routine.route}, starts at ({x:g}, {y:g}, {theta:g})")
    for why in done.left_out:
        print(f"  left out: {why}")
    for change in done.files:
        print(f"  {change.path}: {change.state}")
        if args.diff and change.state != "unchanged":
            print(
                "".join("    " + line for line in change.diff().splitlines(keepends=True)), end=""
            )
    library = done.library
    if library is not None and library.state != "current" and not done.updated:
        print(f"  motion library: {library.describe()}")
        if library.can_update:
            print("    --update-library updates it (--dry-run --diff shows what changes)")
    elif args.update_library and not done.updated:
        print("  motion library: nothing to update")
    for note in done.notes:
        print(f"  note: {note}")
    if not done.routines:
        print("error: no route can be exported until the motion library is updated")
        return EXIT_INVALID
    if done.updated:
        print("  The motion library changes: simulate the routes that use it again.")
    if not done.changes:
        print("Up to date: nothing to write.")
    elif args.dry_run:
        print("Nothing written (--dry-run).")
    else:
        print(f"Wrote {sum(f.state != 'unchanged' for f in done.files)} file(s).")
    return EXIT_OK


def cmd_doctor(args: argparse.Namespace) -> int:
    from vexsim.bridge.doctor import run_doctor

    return EXIT_OK if run_doctor(args.cxx) else EXIT_INVALID


def add_projects(sub) -> None:
    """The parser's commands: routines, route, build, doctor."""
    p = sub.add_parser(
        "routines",
        help="list a PROS project's autonomous routines (for run --routine)",
        description=(
            "List the routines in a PROS project's include/custom/auton.hpp: the functions it "
            "declares that take no arguments. vexsim run --routine NAME runs one of them in "
            "place of the routine the project's autonomous() calls, without changing the "
            "project. Where a routine sets LemLib's pose (chassis.setPose), its start is shown."
        ),
    )
    p.add_argument("project", help="PROS project folder")
    p.set_defaults(func=cmd_routines)
    # (an FBLib project's routines: those registered with its selector, by the name each is
    # registered under, then its auton file's other void name() functions)

    p = sub.add_parser(
        "route",
        help="check an autonomous route, or run it and see where each step ended",
        description=(
            "A route is a YAML file in a PROS project's routes/ folder: a start pose and steps "
            "(LemLib motions, pauses and calls of the team's functions), run in the project's "
            "own autonomous() without changing the project. check reads and checks it; run "
            "runs it headless and prints where each step ended; export writes a LemLib "
            "project's routes into it as C++ routines. A project that holds FBLib has its "
            "routines in its C++: check and run take the project and a routine's name, and "
            "convert writes an FBLib route from before that (library: fblib) there as one."
        ),
    )
    actions = p.add_subparsers(dest="action", required=True)
    check = actions.add_parser(
        "check",
        help="read and check a route, or an FBLib project's routine",
        description=(
            "Read and check a route (FILE), or an FBLib project's routine (PROJECT ROUTINE: "
            "its C++ name or the name it's registered under), each of its top-level statements "
            "a step."
        ),
    )
    check.add_argument("file", help="the route's YAML file, or the FBLib project's folder")
    check.add_argument("routine", nargs="?", help="an FBLib project's routine")
    check.add_argument(
        "--functions", action="store_true", help="list the functions its headers declare"
    )
    check.set_defaults(func=cmd_route)
    run = actions.add_parser(
        "run",
        help="run a route (or an FBLib routine) headless; print where each step ended",
        description=(
            "Run a route (FILE), or an FBLib project's routine (PROJECT ROUTINE) by its name, "
            "headless, and print where each step ended, beside FBLib's own plan of it. A "
            "routine's robot, field and start, where not given, come from the project's run "
            "configurations (.vexsim/launch.yaml) and its setPose."
        ),
    )
    run.add_argument("file", help="the route's YAML file, or the FBLib project's folder")
    run.add_argument("routine", nargs="?", help="an FBLib project's routine")
    run.add_argument("--robot", help="a routine's robot config")
    run.add_argument("--field", help="a routine's field config")
    run.add_argument("--start", type=_parse_start, help="a routine's start: x,y,heading (in, deg)")
    run.add_argument("--seed", type=int, default=0)
    run.add_argument("--noise", choices=NOISE_PRESETS, help="sensor noise preset")
    run.add_argument("--json", action="store_true", help="print the endpoints as JSON")
    run.set_defaults(func=cmd_route)
    convert = actions.add_parser(
        "convert",
        help="write an FBLib route into its project's auton file as a routine",
        description=(
            "Write an FBLib route (library: fblib) into its project's auton file as a routine "
            "in C++, registered with the selector under the route's name (FBLIB_AUTON), each "
            "step as FBLib's own call. The route's file stays: delete it once the routine runs "
            "as the route did."
        ),
    )
    convert.add_argument("file", help="the route's YAML file")
    convert.add_argument("--dry-run", action="store_true", help="say what it would write")
    convert.add_argument("--diff", action="store_true", help="show the change as a diff")
    convert.set_defaults(func=cmd_route_convert)
    export = actions.add_parser(
        "export",
        help="write a LemLib project's routes into it as routines (src/vexsim_autons.cpp)",
        description=(
            "Write each of a PROS project's routes as a C++ routine into src/vexsim_autons.cpp "
            "(rewritten whole each time) and declare them in include/custom/auton.hpp, between "
            "the comments // vexsim routes: begin and // vexsim routes: end, so the routine "
            "list and the team's selector can call them. Only files that change are written. "
            "Routes with vexsim's own motions (move_arc, ramsete) bring its motion library "
            "along. The project's copy of it stays as it is, and a route that needs something "
            "that copy hasn't is left out, until --update-library updates it."
        ),
    )
    export.add_argument("project", help="PROS project folder (its routes are in routes/)")
    export.add_argument(
        "--dry-run", action="store_true", help="say what would change; write nothing"
    )
    export.add_argument("--diff", action="store_true", help="show each change as a diff")
    export.add_argument(
        "--update-library",
        action="store_true",
        help="update the project's copy of vexsim's motion library, if it's an older one that "
        "nobody has changed",
    )
    export.set_defaults(func=cmd_route_export)

    p = sub.add_parser(
        "build",
        help="compile a PROS 4 project to run in the simulator",
        description=(
            "Compile a PROS 4 project against vexsim's PROS shim with g++ (MSYS2 MinGW-w64 on "
            "Windows). The project is not modified; builds are incremental and cached."
        ),
    )
    p.add_argument("project", help="PROS project folder (the one with project.pros and src/)")
    p.add_argument("--debug", action="store_true", help="compile with -O0 -g for a debugger")
    p.add_argument("--jobs", type=int, help="parallel compiles (default: CPU cores)")
    p.add_argument("--cxx", help="g++ to use (default: $VEXSIM_CXX, then PATH)")
    p.set_defaults(func=cmd_build)

    p = sub.add_parser(
        "doctor",
        help="check the C++ toolchain by building and running a test program",
        description="Find g++, check its version and threads, and build and run a test program.",
    )
    p.add_argument("--cxx", help="g++ to check (default: $VEXSIM_CXX, then PATH)")
    p.set_defaults(func=cmd_doctor)
