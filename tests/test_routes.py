"""Autonomous routes (phase 13.1): route files read and checked (vexsim/app/routes.py), the
team's functions read from a project's headers (bridge/functions.py), and the runner a route
build adds to the project (bridge/runner.py), which runs a route in the project's own
autonomous() and says where each step ended. And the autonomous maker's side of the server
(13.2): the comments that say how the team's functions move the robot, mirrored routes, and
routes opened, checked and changed in place. The runs build PROS projects that use LemLib,
so they need g++ and LemLib's source."""

from __future__ import annotations

import json
import math
import shutil
from pathlib import Path

import pytest
import yaml

from tests.conftest import ROOT, practice_field
from tests.teamproject import team_workspace
from vexsim.app.autons import export
from vexsim.app.fblibroutes import READABLE
from vexsim.app.fblibroutes import ROUTES as FBLIB_ROUTES
from vexsim.app.routes import (
    CONVERT,
    KINDS,
    check_text,
    endpoints,
    label,
    load_route,
    mirror_text,
    new_route_text,
    read_route,
    run_route,
    runner_input,
)
from vexsim.app.runspec import RunError, RunSpec, check
from vexsim.app.workspace import Workspace
from vexsim.bridge.functions import Hint, find_functions
from vexsim.bridge.routines import find_routines
from vexsim.bridge.runner import (
    FBLIB_HEADER,
    Chassis,
    RouteRecord,
    find_chassis,
    library_missing,
    project_library,
    runner_source,
)
from vexsim.cli import build_parser, main

TEMPLATE = ROOT / "examples" / "pros_projects" / "lemlib_template"
# Team 1239E's own headers, as its six-bar program on FBLib has them
SIX_BAR = ROOT / "examples" / "pros_projects" / "1239e_six_bar_fblib"
HEADERS = ["include/custom/util_funcs.hpp", "include/custom/lift_control.hpp"]
# The team project's (tests/teamproject.py): the header its route's functions are in
ROUTE_HEADERS = ["include/custom/util_funcs.hpp"]
PROS = '{"py/state": {"templates": {"LemLib": {"version": "0.5.6"}}}}'

TEAM = r"""
#pragma once
#include "lemlib/api.hpp"
#include "modes.hpp"

extern lemlib::Chassis chassis;

namespace auton {
enum Speed { SLOW = 1, FAST = 2 };
void pick(Speed speed = Speed::FAST, Mode mode = Mode::B);
}
void drive(float inches, int timeout, float maxSpeed = 127, bool async = true);
void spin(std::uint8_t port, double rpm = -1.5e2, unsigned long ms = 0x10);
void lock(lemlib::DriveSide side = lemlib::DriveSide::LEFT);
void tuned(float kP = DEFAULT_KP, float kD = 2);
void startIntake();
inline void inlined(int x) {}
int returns();
static void hidden(int x);
void pointer(int* x);
void reference(const float& x);
void unnamed(int);
void templated(std::vector<int> v);
void variadic(int n, ...);
void over(int x);
void over(float x);
void twice(int x);
void twice(int x);
void text(const char* s);
void pose(lemlib::Pose p);
"""


def team_project(folder: Path) -> Path:
    """A PROS project that uses LemLib, with the team's functions in include/team.hpp, beside a
    robot and the practice field (whose barrier is at the field's center)."""
    project = folder / "project"
    (project / "include").mkdir(parents=True)
    (project / "src").mkdir()
    (project / "routes").mkdir()
    (project / "project.pros").write_text(PROS)
    (project / "include" / "team.hpp").write_text(TEAM)
    (project / "include" / "modes.hpp").write_text("#pragma once\nenum class Mode { A, B };\n")
    (project / "src" / "main.cpp").write_text(
        '#include "team.hpp"\nlemlib::Chassis chassis(a, b);\n'
    )
    shutil.copy(ROOT / "examples" / "robots" / "lemlib_example.yaml", folder / "robot.yaml")
    practice_field(folder / "field.yaml")
    return project


@pytest.fixture(scope="module")
def team(tmp_path_factory) -> Path:
    """A team's own project (tests/teamproject.py): its functions in
    include/custom/util_funcs.hpp, its routines, and routes/left_start.yaml, the start of its
    left40() as a route, on its robot and field (robots/ and fields/ beside pros_projects/)."""
    return team_workspace(tmp_path_factory.mktemp("team"))


@pytest.fixture(scope="module")
def left_start(team) -> Path:
    """The team's route: six steps from setPose(60, 0, 90)."""
    return team / "routes" / "left_start.yaml"


def route_file(project: Path, text: str, name: str = "test.yaml") -> Path:
    path = project / "routes" / name
    path.write_text(text)
    return path


HEAD = """\
version: 1
name: Test route
robot: ../../robot.yaml
field: ../../field.yaml
start: [-48, -24, 0]
functions: [include/team.hpp]
steps:
"""


# --- the team's functions -------------------------------------------------------------------------


def test_the_teams_functions_are_read_from_its_headers(tmp_path):
    project = team_project(tmp_path)
    found = find_functions(project, ["include/team.hpp", "include/missing.hpp"])
    assert found.missing == ["include/missing.hpp"]
    assert [f.name for f in found.functions] == [
        "auton::pick", "drive", "spin", "lock", "tuned", "startIntake", "inlined", "twice",
    ]  # fmt: skip
    drive = found.named("drive")
    assert drive.declaration() == (
        "void drive(float inches, int timeout, float maxSpeed = 127, bool async = true)"
    )
    assert drive.required == 2 and [p.kind for p in drive.params] == [
        "number", "integer", "number", "bool",
    ]  # fmt: skip
    pick = found.named("auton::pick")
    assert [(p.type, p.enum) for p in pick.params] == [("Speed", "auton::Speed"), ("Mode", "Mode")]
    assert [p.literal(found.enums[p.enum].values) for p in pick.params] == ["FAST", "B"]
    spin = found.named("spin")
    assert [p.type for p in spin.params] == ["std::uint8_t", "double", "unsigned long"]
    assert [p.literal() for p in spin.params[1:]] == [-150.0, 16]
    assert found.named("lock").params[0].enum == "lemlib::DriveSide"  # LemLib's own
    assert found.named("tuned").params[0].literal() is None  # an expression, not a value
    assert found.named("inlined").defined and not drive.defined
    pointer = "takes a pointer, a reference, an array, a template or a function"
    assert {o.name: o.why for o in found.others} == {
        "returns": "returns a value",
        "hidden": "is static: only its own file can call it",
        "pointer": pointer,
        "reference": pointer,
        "unnamed": "has a parameter without a name, which a route's arguments go by",
        "templated": pointer,
        "variadic": "takes any number of arguments",
        "over": "is overloaded",
        "text": pointer,
        "pose": "takes a lemlib::Pose, which a route can't pass (it passes numbers, bools and "
        "enums)",
    }


def test_1239es_own_functions_are_steps():
    found = find_functions(SIX_BAR, HEADERS)
    assert found.named("moveForward").declaration() == (
        "void moveForward(float inches, int timeout, float maxSpeed = 127, float minSpeed = 1, "
        "bool async = true)"
    )
    assert found.named("startFrontIntake").params[0].literal() == 127
    assert found.why_not("setLift") == "is overloaded"  # by LIFT_STAGES and float
    assert found.named("moveForward").hint == Hint("drive", ("inches",))  # its vexsim: comment
    assert found.named("moveBackward").hint is None
    assert found.enums["LIFT_STAGES"].values[:2] == ("IDLE_HEIGHT", "GRAB_HEIGHT")


def test_the_chassis_is_found_where_the_project_declares_it(tmp_path):
    # 1239E's, defined (inline) in its configs header: in its six-bar program, FBLib's chassis
    six_bar = Chassis("chassis", "include/custom/configs.hpp", 203, True)
    assert find_chassis(SIX_BAR, "fblib") == six_bar
    assert find_chassis(TEMPLATE) == Chassis("chassis", "src/main.cpp", 83, False)
    project = team_project(tmp_path)  # declared extern in a header, defined in a source
    assert find_chassis(project) == Chassis("chassis", "include/team.hpp", 6, True)

    (project / "src" / "other.cpp").write_text("namespace robot { lemlib::Chassis base(a, b); }\n")
    assert "more than one lemlib::Chassis (chassis, robot::base)" in find_chassis(project)
    (project / "include" / "team.hpp").write_text("#pragma once\n")
    (project / "src" / "main.cpp").write_text("static lemlib::Chassis chassis(a, b);\n")
    (project / "src" / "other.cpp").unlink()
    assert "(chassis in src/main.cpp) is static" in find_chassis(project)
    (project / "src" / "main.cpp").write_text("int not_a_chassis = 0;\n")
    assert "can't find the project's lemlib::Chassis" in find_chassis(project)


# --- reading and checking a route -----------------------------------------------------------------


def test_a_route_reads_with_each_problem_at_its_place(tmp_path):
    project = team_project(tmp_path)
    text = HEAD + (
        "  - {move_to_point: [0, 0]}\n"  # steps[0]: no timeout
        "  - {turn_to_heading: 90, timeout: 500, max_speed: 60.5}\n"  # a turn's speeds are ints
        "  - {move_to_pose: [1, 2], timeout: 500}\n"  # a pose is [x, y, theta]
        "  - {swing_to_heading: 90, timeout: 500, direction: up}\n"  # no locked_side; bad direction
        "  - {move_to_point: [0, 0], timeout: 500, min_speed: 90, max_speed: 60, lead: 1}\n"
        "  - {wait: -5}\n"
        "  - {pause: 100}\n"
        "  - {wait: 100, wait_until: 3}\n"
        "  - {call: drive, args: {inches: [1]}}\n"
    )
    route, issues = read_route(yaml.safe_load(text + "stpes: []\n"), "test")
    assert route is None
    assert [(i.location, i.message) for i in issues] == [
        ("stpes", "unknown key 'stpes' (did you mean 'steps'?)"),
        ("steps[0].timeout", "required key is missing: how long it may take (ms)"),
        ("steps[1].max_speed", "must be a whole number"),
        ("steps[2].move_to_pose", "must be [x, y, theta] (inches, degrees)"),
        ("steps[3].locked_side", "required key is missing: left or right"),
        ("steps[3].direction", "must be one of: cw, ccw, auto"),
        ("steps[4].lead", "unknown key 'lead' for move_to_point"),
        ("steps[4].min_speed", "must be at most max_speed"),
        ("steps[5].wait", "must be 0 or more (ms)"),
        ("steps[6]", "must say what it does: " + ", ".join(KINDS)),
        ("steps[7]", "has more than one of wait, wait_until"),
        ("steps[8].args.inches", "must be a number, true or false, or an enum's value"),
    ]

    # in the editor's text, each at its line
    checked, located = check_text(text, route_file(project, text))
    where = {i.location: i.span.line for i in located if i.span is not None}
    assert where["steps[0].timeout"] == 8 and where["steps[1].max_speed"] == 9


def test_a_route_is_checked_against_its_project_robot_and_field(tmp_path):
    project = team_project(tmp_path)
    text = HEAD.replace("start: [-48, -24, 0]", "start: [0, 0, 90]") + (
        "  - {call: drvie, args: {inches: 5, timeout: 500}}\n"  # 0: no such function
        "  - {call: over}\n"  # 1: overloaded
        "  - {call: drive, args: {inches: true, timeout: 2.5, speed: 3}}\n"  # 2
        "  - {call: drive, args: {inches: 5}}\n"  # 3: timeout missing
        "  - {call: tuned, args: {kD: 3}}\n"  # 4: kP's default isn't a value
        "  - {call: auton::pick, args: {mode: C}}\n"  # 5: not one of Mode's
        "  - {move_to_point: [100, 0], timeout: 500, async: false}\n"  # 6: off the field
        "  - {wait_until: 5}\n"  # 7: after a motion that isn't async
        "  - {call: spin, args: {port: 3, ms: 20}}\n"  # 8: fine (rpm's default is a value)
    )
    checked = load_route(route_file(project, text))
    assert [(i.severity, i.location, i.message) for i in checked.issues] == [
        ("error", "steps[0].call", "the route's headers don't declare drvie() (did you mean "
                                   "drive?) (headers: include/team.hpp)"),
        ("error", "steps[1].call", "over() is overloaded, so a route can't call it"),
        ("error", "steps[2].args.inches", "inches is a number (float)"),
        ("error", "steps[2].args.timeout", "timeout is a whole number (int)"),
        ("error", "steps[2].args.speed", "drive() has no parameter speed (its parameters: inches, "
                                         "timeout, maxSpeed, async)"),
        ("error", "steps[3].args", "drive() needs timeout"),
        ("error", "steps[4].args", "give kP too: its default (DEFAULT_KP) isn't a value vexsim "
                                   "can pass on, and a later argument is given"),
        ("error", "steps[5].args.mode", "mode is a Mode: one of A, B"),
        ("warning", "steps[6].move_to_point", "(100, 0) is off the field"),
        ("warning", "steps[7].wait_until", "the motion before it isn't async, so it has ended: "
                                           "wait_until goes on at once"),
        ("warning", "start", "the robot starts on top of barrier; move its start"),
    ]  # fmt: skip

    # what the robot and field are, and where a route may be
    broken = HEAD.replace("../../robot.yaml", "../../nothing.yaml") + "  - {wait: 1}\n"
    assert [i.message for i in load_route(route_file(project, broken)).errors] == [
        "there's no ../../nothing.yaml (the path is relative to this route's file)"
    ]
    outside = tmp_path / "loose.yaml"
    outside.write_text(HEAD + "  - {wait: 1}\n")
    assert [i.message for i in load_route(outside).errors][0] == (
        "a route is a file in a PROS project's routes/ folder"
    )
    (project / "project.pros").write_text('{"py/state": {"templates": {}}}')
    assert [i.message for i in load_route(route_file(project, HEAD)).errors][0] == (
        "a route runs LemLib's motions, and project doesn't use LemLib"
    )


def warned(project: Path, *steps: str, head: str = HEAD) -> dict[str, str]:
    """What the check of a route of ``steps`` warns of, by its place."""
    text = head + "".join(f"  - {step}\n" for step in steps)
    checked = load_route(route_file(project, text))
    assert not checked.errors, checked.errors
    return {i.location: i.message for i in checked.issues}


def test_a_timeout_that_ends_before_a_motion_has_settled_is_warned_about(tmp_path):
    """The maker gave vexsim's own motions their plan's time and half a second until December
    2026, from when they settle on their target for up to 0.75 s more: a route from before can
    say TIMEOUT though the robot got there. The check says what would do, and changes nothing."""
    from vexsim.app import routeplan

    project = team_project(tmp_path)
    checked = load_route(route_file(project, HEAD + "  - {move_arc: [18, 90], timeout: 9000}\n"))
    track = 2 * abs(checked.robot.drivetrain.wheels[0].pos_in[1])
    arc = checked.route.steps[0]
    seconds = routeplan.own_plan(arc, (0, 0, 0), routeplan.limits(arc, checked.drive, track)).t
    assert 1 < seconds < 4 and not checked.issues
    then = math.ceil((seconds + 0.5) * 10) * 100  # the timeout the maker gave it then
    now = math.ceil((seconds * 1250 + 750) / 100) * 100
    assert warned(project, f"{{move_arc: [18, 90], timeout: {then}}}") == {
        "steps[0].timeout": f"the plan takes {seconds:.2f} s, and settling up to 0.75 s more, so "
        f"the step can end as a TIMEOUT though the robot got there: {now} ms would do"
    }
    short = f"the plan takes {seconds:.2f} s, so this stops the robot before it's there: {now} ms"
    assert warned(project, "{move_arc: [18, 90], timeout: 900}") == {
        "steps[0].timeout": f"{short} would do"
    }
    # what it says would do does, and the least that covers both; and a motion that doesn't
    # settle can be cut short on purpose
    least = math.ceil((seconds + 0.75) * 1000)
    fine = [
        f"{{move_arc: [18, 90], timeout: {now}}}",
        f"{{move_arc: [18, -90], timeout: {least}}}",
        f"{{move_arc: [18, 90], timeout: {then}, settle: false}}",
        "{move_arc: [18, 90], timeout: 900, end_velocity: 10}",
        "{move_arc: [18, 90], timeout: 9000}",
    ]
    assert warned(project, *fine) == {}
    # a path's plan starts where the robot is, so it says nothing where that isn't known
    path = "{ramsete: [[-24, 12], [0, 24]], timeout: 900}"
    assert list(warned(project, path)) == ["steps[0].timeout"]
    assert list(warned(project, "{wait: 10}", path)) == ["steps[1].timeout"]
    assert warned(project, "{call: startIntake}", path) == {}


def test_a_paths_points_planned_as_one_are_said(tmp_path):
    from vexsim.app.routeplan import MERGE, MERGE_START, merged_points

    assert (MERGE, MERGE_START) == (0.5, 1.5)
    # one less than half an inch from the point before it goes; the path's last point stays,
    # and the one before it goes instead
    points = [(0, 10), (0, 10.3), (0, 20), (10, 20), (10, 20.4)]
    assert merged_points(points) == {
        1: "0.3 in from point 1 (less than 0.5), so point 1 stands for both",
        3: "0.4 in from point 5 (less than 0.5), so point 5 stands for both",
    }
    assert merged_points([(0, 10), (0, 10.5), (0, 11)]) == {}
    assert list(merged_points([(0, 10), (0, 10.2), (0, 10.4)])) == [0, 1]
    # where the robot already is, but for a path's only point left
    start = {0: "0.1 in from where the robot is then (less than 1.5), so it's left out"}
    assert merged_points([(0, 0.1), (0, 24)], (0, 0)) == start
    assert list(merged_points([(0, 0.1), (0, 1.4), (0, 1.5)], (0, 0))) == [0, 1]
    assert merged_points([(0, 0.1)], (0, 0)) == {} == merged_points([(0, 1.5), (0, 24)], (0, 0))
    assert list(merged_points([(0, 0.1), (0, 0.2)], (0, 0))) == [0]

    project = team_project(tmp_path)
    path = "{ramsete: [[-48.1, -24], [-24, 0], [-24, 0.2], [0, 24]], timeout: 9000}"
    found = warned(project, path)
    assert list(found) == ["steps[0].ramsete[0]", "steps[0].ramsete[2]"]
    assert found["steps[0].ramsete[0]"] == start[0]
    # its first point needs to know where the robot is: where the steps before it leave it
    here = "{ramsete: [[-24, 24.5], [0, 24]], timeout: 9000}"
    said = {"steps[1].ramsete[0]": start[0].replace("0.1", "0.5")}
    for before in (
        "{move_to_point: [-24, 24], timeout: 1000}",
        "{move_to_pose: [-24, 24, 90], timeout: 1000}",
        "{ramsete: [[-24, 24]], timeout: 9000}",
    ):
        assert warned(project, before, here) == said, before
        assert list(warned(project, before, "wait_until_done", here)) == ["steps[2].ramsete[0]"]
    for before in (
        "{move_to_point: [-24, 24], timeout: 1000, early_exit: 3}",  # only passes it
        "{swing_to_heading: 90, locked_side: left, timeout: 1000}",
        "{call: startIntake}",  # nothing says where it goes
    ):
        assert warned(project, before, here) == {}, before


def test_where_the_robot_is_before_each_step(tmp_path):
    """As the autonomous maker plans it (frontend/tests/route.test.ts), for what the check says
    about paths."""
    from vexsim.app.routeplan import poses_before

    project = team_project(tmp_path)
    (project / "include" / "moves.hpp").write_text(
        "// vexsim: drive(inches)\nvoid ahead(float inches);\n"
        "// vexsim: turn_by(-90)\nvoid left(int timeout = 5);\n"
        "// vexsim: arc(18, degrees)\nvoid sweep(float degrees = 90);\n"
        "// vexsim: point(x, 12)\nvoid go(float x);\n"
        "// vexsim: none\nvoid lift();\n"
    )
    head = HEAD.replace("start: [-48, -24, 0]", "start: [0, 0, 90]").replace("team", "moves")
    steps = [
        ("{call: ahead, args: {inches: 10}}", (10, 0, 90)),
        ("{call: left}", (10, 0, 0)),
        ("{call: sweep}", (28, 18, 90)),
        ("{call: lift}", (28, 18, 90)),
        ("{call: go, args: {x: 28}}", (28, 12, 180)),
        ("{turn_to_point: [38, 12], timeout: 500}", (28, 12, 90)),
        ("{move_to_point: [28, 0], timeout: 500, forwards: false}", (28, 0, 0)),
        ("{move_arc: [10, -90], timeout: 9000, forwards: false}", (38, -10, -90)),
        ("{ramsete: [[30, -10]], timeout: 9000, forwards: false}", (30, -10, 90)),
        ("{ramsete: [[0, 0]], timeout: 9000, end_heading: 45}", (0, 0, 45)),
        ("{swing_to_point: [5, 5], locked_side: left, timeout: 500}", (None, None, None)),
        ("{turn_to_heading: 30, timeout: 500}", (None, None, 30)),
        ("{move_to_pose: [1, 2, 3], timeout: 500}", (1, 2, 3)),
    ]
    text = head + "".join(f"  - {step}\n" for step, _ in steps) + "  - {wait: 1}\n"
    checked = load_route(route_file(project, text))
    assert not checked.errors
    places = poses_before(checked.route, checked.functions)
    assert places[0] == (0, 0, 90)
    for (step, want), at in zip(steps, places[1:], strict=True):
        assert at == pytest.approx(want, abs=1e-6), step


def test_a_voltage_that_leaves_nothing_to_drive_with_is_an_error(tmp_path):
    """And if one runs all the same (C++ written by hand), how the motion ended is said."""
    from vexsim.app.routes import endpoints, step_rows
    from vexsim.runtime.motions import motion_lines
    from vexsim.ui.protocol import MotionRow

    project = team_project(tmp_path)
    arc = "  - {move_arc: [18, 90], timeout: 9000, max_volts: VOLTS}\n"
    head = HEAD + "drive: {kS: 1.1, kT: 1.3}\n"
    head = head.replace(
        "steps:\ndrive: {kS: 1.1, kT: 1.3}\n", "drive: {kS: 1.1, kT: 1.3}\nsteps:\n"
    )

    def errors(volts: str) -> list[str]:
        path = route_file(project, head + arc.replace("VOLTS", volts))
        assert main(["route", "check", str(path)]) == (0 if volts == "9" else 1)
        found = load_route(path).errors
        assert all(i.location == "steps[0].max_volts" for i in found)
        return [i.message for i in found]

    assert errors("2.4") == [
        "2.4 V leaves nothing to drive with: getting the robot moving and turning takes 2.40 V "
        "(kS + kT) of it, so it must be more than that"
    ]
    assert errors("12.5") == ["must be at most 12 V, all a battery gives"] and errors("9") == []

    route = load_route(route_file(project, head + arc.replace("VOLTS", "9"))).route
    record = RouteRecord()
    here = (-48.0, -24.0, 0.0)
    for text, time_s in (
        ("starts", 0.0), ("step 1 starts 0", 0.0), ("step 1 called 1 -48 -24 0", 0.01),
        ("motion 0 starts", 0.01), ("step 1 motion ends IMPOSSIBLE 25.4 0 0 0", 0.01),
        ("motion 0 ends -48 -24 0", 0.01), ("ends", 0.02),
    ):  # fmt: skip
        assert record.read("vexsim: route " + text, time_s, here, (0.0, 0.0))
    rows = step_rows(route, record)
    assert (rows[0]["result"], rows[0]["end"]) == ("IMPOSSIBLE", "gave up")
    # with its own account of itself, for the Motions tab
    assert MotionRow.model_validate(rows[0]).motion_result.error_in == 25.4
    assert "its voltage limit leaves nothing to drive with" in motion_lines(rows)[1]
    assert endpoints(route, record)["steps"][0]["result"] == "IMPOSSIBLE"


def test_the_runner_reads_the_steps_as_written(tmp_path):
    project = team_project(tmp_path)
    text = HEAD + (
        "  - {move_to_point: [24, -24], timeout: 1000, max_speed: 60, forwards: false}\n"
        "  - {move_to_pose: [24, 0, 45], timeout: 2000, lead: 0.3, async: false}\n"
        "  - {turn_to_heading: 270, timeout: 800, direction: ccw}\n"
        "  - {turn_to_point: [0, 0], timeout: 600}\n"
        "  - {swing_to_heading: 90, locked_side: right, timeout: 900}\n"
        "  - {swing_to_point: [0, 0], locked_side: left, timeout: 900, early_exit: 2}\n"
        "  - {wait: 250}\n"
        "  - {wait_until: 12.5}\n"
        "  - wait_until_done\n"
        "  - {wait_until_done: true}\n"
        "  - {call: drive, args: {inches: -10, timeout: 800, async: false}}\n"  # maxSpeed filled in
        "  - {call: auton::pick, args: {mode: Mode::A}}\n"  # speed filled in, by name
        "  - {call: startIntake}\n"
    )
    checked = load_route(route_file(project, text))
    assert checked.ok, checked.issues
    assert runner_input(checked.route, checked.functions) == (
        "vexsim-route 1\n"
        "start -48 -24 0\n"
        "1 move_to_point 24 -24 1000 forwards=false max_speed=60\n"
        "2 move_to_pose 24 0 45 2000 lead=0.3 async=false\n"
        "3 turn_to_heading 270 800 direction=ccw\n"
        "4 turn_to_point 0 0 600\n"
        "5 swing_to_heading 90 right 900\n"
        "6 swing_to_point 0 0 left 900 early_exit=2\n"
        "7 wait 250\n"
        "8 wait_until 12.5\n"
        "9 wait_until_done\n"
        "10 wait_until_done\n"
        "11 call drive -10 800 127 false\n"
        "12 call auton::pick FAST A\n"
        "13 call startIntake\n"
    )
    labels = [label(step) for step in checked.route.steps]
    assert labels[0] == "move_to_point (24, -24) forwards false max_speed 60"
    assert labels[1] == "move_to_pose (24, 0, 45) lead 0.3 not async"
    assert labels[4] == "swing_to_heading 90 right side"
    assert labels[10] == "drive(inches=-10, timeout=800, async=false)"
    assert checked.route.start_pose() == (-48, -24, 90)  # vexsim's heading: counter-clockwise


def test_the_runner_is_generated_with_the_teams_functions(tmp_path):
    project = team_project(tmp_path)
    found = find_functions(project, ["include/team.hpp"])
    stage = tmp_path / "stage"
    source = runner_source(
        project,
        ["include/team.hpp"],
        found,
        find_chassis(project),
        stage,
        {"twice": "isn't defined"},
    )
    assert '#include "team.hpp"' in source
    assert "lemlib::Chassis& chassis() { return ::chassis; }" in source
    assert "const Named<::auton::Speed> enum_0[] = " in source
    assert '{"FAST", ::auton::Speed::FAST}' in source
    assert "\t\tcase 2: ::drive(p0, p1); return nullptr;" in source
    assert "\t\tcase 4: ::drive(p0, p1, p2, p3); return nullptr;" in source
    assert "\tfloat p0{}; int p1{}; float p2{}; bool p3{};" in source
    assert "\tstd::uint8_t p0{}; double p1{}; unsigned long p2{};" in source
    assert '\tif (name == "twice") return "isn\'t defined";' in source
    # a chassis that's only in a source file is declared for the runner
    template = runner_source(
        TEMPLATE, [], find_functions(TEMPLATE, []), find_chassis(TEMPLATE), stage
    )
    assert "extern lemlib::Chassis chassis;" in template and '#include "main.h"' in template


def test_the_runners_lines_say_where_each_step_ended():
    record = RouteRecord()
    true = (1.0, 2.0, 90.0)
    lines = [
        (0.0, "vexsim: route starts"),
        (0.0, "vexsim: route step 1 starts 0"),  # an async motion: motion 0
        (0.0, "vexsim: route motion 0 starts"),
        (0.01, "vexsim: route step 1 called 1 0 0 90"),
        (0.01, "vexsim: route step 2 starts 1"),  # a call that starts two more
        (0.5, "vexsim: route motion 0 ends 10 0 90"),
        (0.5, "vexsim: route motion 1 starts"),
        (0.9, "vexsim: route motion 1 ends 12 0 90"),
        (0.9, "vexsim: route motion 2 starts"),
        (0.91, "vexsim: route step 2 called 3 12 0 90"),
        (0.91, "vexsim: route step 3 starts 3"),  # a motion that isn't async: it waits its turn
        (1.4, "vexsim: route motion 2 ends 20 0 90"),
        (1.9, "vexsim: route step 3 called 3 20 5 0"),
        (1.9, "vexsim: route ends"),
    ]
    for time_s, text in lines:
        assert record.read(text, time_s, true)
    assert not record.read("vexsim: autonomous() called left40()", 2.0, true)
    assert record.done
    assert [record.step_end(n).time_s for n in (1, 2, 3)] == [0.5, 1.4, 1.9]
    assert record.step_end(3).lemlib == (20, 5, 0) and record.step_end(3).pose == true
    assert record.motion_time(1) == pytest.approx(0.5)  # its task's life
    assert record.motion_time(3) == pytest.approx(0.5)  # from when the motions before it ended
    cut = RouteRecord()
    for time_s, text in lines[:8]:
        cut.read(text, time_s, true)
    assert cut.step_end(2) is None and not cut.done  # its last motion hasn't ended
    cut.read("vexsim: route can't run: step 3 (call): takes 2 argument(s)", 1.0, true)
    assert cut.done and cut.error == "step 3 (call): takes 2 argument(s)"


# --- the autonomous maker (13.2) ------------------------------------------------------------------

MOVES = """\
#pragma once
// Turns in place, clockwise.
// vexsim: turn_by(degrees)
void turnBy(float degrees, int timeout = 800);
// vexsim: point(x, y)
void goPoint(float x, float y);
// vexsim: arc(18, degrees)
void sweep(float degrees);
// vexsim: drive(inches)
void ahead(float inches);
// vexsim: turn_by(90)
void quarter();
// vexsim: turn_to_heading(theta)
void faceTo(float theta, int timeout = 800);
// vexsim: turn_to_point(x, y)
void lookAt(float x, float y);
// vexsim: turn_to_heading(0)
void faceNorth();
// vexsim: none
void clamp(bool closed = true);
// vexsim: drive(timeout2)
void notAParameter(int timeout);
// vexsim: drive(closed)
void notANumber(bool closed);
// vexsim: fly(up)
void notAMotion(float up);
// vexsim: turn_by(a, b)
void tooMany(float a, float b);

void unsaid(float inches);
"""


def test_a_comment_above_a_function_says_how_it_moves_the_robot(tmp_path):
    project = team_project(tmp_path)
    (project / "include" / "moves.hpp").write_text(MOVES)
    found = {f.name: f for f in find_functions(project, ["include/moves.hpp"]).functions}
    assert {name: f.hint for name, f in found.items() if f.hint} == {
        "turnBy": Hint("turn_by", ("degrees",)),  # past the comment above it
        "goPoint": Hint("point", ("x", "y")),
        "sweep": Hint("arc", (18.0, "degrees")),  # a number, or a number parameter
        "ahead": Hint("drive", ("inches",)),
        "quarter": Hint("turn_by", (90.0,)),
        "faceTo": Hint("turn_to_heading", ("theta",)),
        "lookAt": Hint("turn_to_point", ("x", "y")),
        "faceNorth": Hint("turn_to_heading", (0.0,)),
        "clamp": Hint("none"),
    }
    numbers = "isn't a number, or one of {}()'s number parameters"
    assert {name: f.hint_problem for name, f in found.items() if f.hint_problem} == {
        "notAParameter": "vexsim: timeout2 " + numbers.format("notAParameter"),
        "notANumber": "vexsim: closed " + numbers.format("notANumber"),
        "notAMotion": "vexsim: fly(up) isn't one of drive(inches), turn_by(degrees), "
        "turn_to_heading(theta), turn_to_point(x, y), arc(radius, degrees), point(x, y), "
        "pose(x, y, theta), none, pause(ms)",
        "tooMany": "vexsim: turn_by takes 1 argument(s): degrees",
    }
    assert found["unsaid"].hint is None and found["unsaid"].hint_problem is None


def test_a_route_is_mirrored_for_the_other_side_of_the_field(tmp_path):
    project = team_project(tmp_path)
    (project / "include" / "moves.hpp").write_text(MOVES)
    text = (
        "# for the left side\n"
        "version: 1\nname: Left side\nrobot: ../../robot.yaml\n"
        "start: [-48, -24, 30]   # setPose\n"
        "functions: [include/moves.hpp, include/team.hpp]\n"
        "steps:\n"
        "  - {move_to_point: [-24, -24], timeout: 1000}   # the first\n"
        "  - {turn_to_heading: 90, timeout: 800, direction: cw}\n"
        "  - {swing_to_point: [0, 6], locked_side: left, timeout: 900}\n"
        "  - {move_to_pose: [-10, 20, 45], timeout: 2000}\n"
        "  - {call: turnBy, args: {degrees: 30}}\n"
        "  - {call: goPoint, args: {x: -5, y: 7}}\n"
        "  - {call: sweep, args: {degrees: -45}}\n"
        "  - {call: ahead, args: {inches: 12}}\n"
        "  - {call: startIntake}\n"
        "  - {call: quarter}\n"
        "  - {call: faceTo, args: {theta: 30}}\n"
        "  - {call: lookAt, args: {x: -5, y: 7}}\n"
        "  - {call: faceNorth}\n"
    )
    route = route_file(project, text)
    across_x, notes = mirror_text(text, route, "x")  # x becomes -x
    assert across_x == (
        "# for the left side\n"
        "version: 1\nname: Left side (mirrored)\nrobot: ../../robot.yaml\n"
        "start: [48, -24, 330]   # setPose\n"
        "functions: [include/moves.hpp, include/team.hpp]\n"
        "steps:\n"
        "  - {move_to_point: [24, -24], timeout: 1000}   # the first\n"
        "  - {turn_to_heading: 270, timeout: 800, direction: ccw}\n"  # the other way round
        "  - {swing_to_point: [0, 6], locked_side: right, timeout: 900}\n"
        "  - {move_to_pose: [10, 20, 315], timeout: 2000}\n"
        "  - {call: turnBy, args: {degrees: -30}}\n"  # as their vexsim: comments say
        "  - {call: goPoint, args: {x: 5, y: 7}}\n"
        "  - {call: sweep, args: {degrees: 45}}\n"
        "  - {call: ahead, args: {inches: 12}}\n"
        "  - {call: startIntake}\n"
        "  - {call: quarter}\n"
        "  - {call: faceTo, args: {theta: 330}}\n"
        "  - {call: lookAt, args: {x: 5, y: 7}}\n"
        "  - {call: faceNorth}\n"
    )
    assert notes == [
        "step 9: startIntake() is as it was: nothing says how it moves the robot (a // vexsim: "
        "comment above it would)",
        "step 10: quarter() turns by a fixed angle, so its mirror image is another function: "
        "change that step by hand",
        "step 13: faceNorth() turns to a fixed angle, so its mirror image is another function: "
        "change that step by hand",
    ]
    across_y, _ = mirror_text(text, route, "y")  # y becomes -y
    assert "start: [-48, 24, 150]   # setPose" in across_y
    assert "  - {move_to_pose: [-10, -20, 135], timeout: 2000}\n" in across_y
    assert "  - {call: goPoint, args: {x: -5, y: -7}}\n" in across_y
    assert "  - {call: faceTo, args: {theta: 150}}\n" in across_y
    with pytest.raises(ValueError, match="the route doesn't read"):
        mirror_text("steps: [", route, "x")


def test_the_server_opens_checks_and_changes_a_route_in_place(tmp_path):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN
    from vexsim.ui.server import create_app

    project = team_project(tmp_path)
    text = HEAD + "  - {move_to_point: [-24, -24], timeout: 1000}   # the first\n  - {wait: 100}\n"
    route_file(project, text)
    path = "project/routes/test.yaml"
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        opened = client.get("/api/route", params={"path": path}).json()
        assert opened["text"] == text and opened["version"]
        checked = opened["check"]
        assert checked["issues"] == [] and checked["route"]["start"] == [-48, -24, 0]
        assert [s["label"] for s in checked["route"]["steps"]] == [
            "move_to_point (-24, -24)", "wait 100 ms",
        ]  # fmt: skip
        assert checked["places"]["steps[1]"]["line"] == 9  # to show a step in the YAML
        assert "drive" not in checked["places"]  # none written; written, even empty, it's found
        for drive in ("drive: {kS: 1.2}\n", "drive: {}\n"):
            with_drive = text.replace("steps:\n", drive + "steps:\n")
            found = client.post("/api/route/check", json={"path": path, "text": with_drive})
            assert found.json()["places"]["drive"]["line"] == 7  # (after functions:)
        assert (checked["project"], checked["robot_path"], checked["field_path"]) == (
            "project", "robot.yaml", "field.yaml",
        )  # fmt: skip
        assert checked["headers"] == ["include/modes.hpp", "include/team.hpp"]
        assert "drive" in [f["name"] for f in checked["functions"]]
        assert checked["preview"]["field"]["size"] == [144, 144] and checked["track"] == 10
        # half typed: what reads is still there to draw, the rest is marked
        typing = text.replace("{wait: 100}", "{wait: }")
        partial = client.post("/api/route/check", json={"path": path, "text": typing}).json()
        assert [(i["location"], i["message"]) for i in partial["issues"]] == [
            ("steps[1].wait", "must be a whole number"),
        ]  # fmt: skip
        assert [s["kind"] for s in partial["route"]["steps"]] == ["move_to_point", "invalid"]

        # a step put in, one moved, a number set: in place, the comments kept
        edits = [
            {
                "op": "insert",
                "location": "steps[1]",
                "value": {"turn_to_heading": 90, "timeout": 800},
            },
            {"op": "move", "location": "steps[2]", "value": 0},
            {"op": "set", "location": "steps[1].move_to_point[1]", "value": -12},
        ]
        patched = client.post("/api/route/patch", json={"path": path, "text": text, "edits": edits})
        assert patched.json()["text"] == HEAD + (
            "  - {wait: 100}\n"
            "  - {move_to_point: [-24, -12], timeout: 1000}   # the first\n"
            "  - {turn_to_heading: 90, timeout: 800}\n"
        )
        assert [s["kind"] for s in patched.json()["check"]["route"]["steps"]] == [
            "wait", "move_to_point", "turn_to_heading",
        ]  # fmt: skip
        moved = [{"op": "move", "location": "steps[0]", "value": 5}]
        refused = client.post("/api/route/patch", json={"path": path, "text": text, "edits": moved})
        assert refused.status_code == 422
        assert refused.json()["detail"] == "steps[0] can only move to a place in its list (0 to 1)"
        robot = client.get("/api/route", params={"path": "robot.yaml"})
        assert robot.status_code == 400
        assert robot.json()["detail"] == "robot.yaml isn't in a PROS project's routes/ folder"

        # New route…: in the project's routes/, never over a file, its start as LemLib's
        new = {"project": "project", "name": "Test route", "robot": "robot.yaml",
               "field": "field.yaml", "start": [-48, -24, 0]}  # fmt: skip
        made = [client.post("/api/routes/new", json=new).json()["path"] for _ in range(2)]
        assert made == ["project/routes/test_route.yaml", "project/routes/test_route_2.yaml"]
        written = (tmp_path / made[0]).read_text()
        assert "robot: ../../robot.yaml   # relative to this file\n" in written
        assert "start: [-48, -24, 90]   # chassis.setPose(x, y, theta)\n" in written  # facing +x
        assert written.endswith("steps: []\n") and load_route(tmp_path / made[0]).ok
        nowhere = client.post("/api/routes/new", json={"project": "nowhere", "name": "x"})
        assert (
            nowhere.status_code == 422
            and nowhere.json()["detail"] == "nowhere isn't a PROS project"
        )
        # its library: one the project holds, said in the file; one it doesn't hold is refused
        assert checked["libraries"] == ["lemlib"]
        lemlib = {"project": "project", "name": "Lem", "library": "lemlib", "robot": "robot.yaml"}
        lem_path = client.post("/api/routes/new", json=lemlib).json()["path"]
        lem = (tmp_path / lem_path).read_text()
        assert "library:" not in lem  # (LemLib's: the default)
        fblib = client.post("/api/routes/new", json={**lemlib, "name": "FB", "library": "fblib"})
        assert fblib.status_code == 422
        assert fblib.json()["detail"] == "project holds no FBLib (it has LemLib)"
        (tmp_path / "project" / FBLIB_HEADER).parent.mkdir(parents=True)
        (tmp_path / "project" / FBLIB_HEADER).write_text("#pragma once\n")  # both, now
        # in a project that holds FBLib, a new route is a routine in its C++ (this one has no
        # FBLIB::Chassis to drive), unless LemLib's is asked for
        made = client.post("/api/routes/new", json={**lemlib, "name": "FB", "library": "fblib"})
        assert made.status_code == 422 and "FBLIB::Chassis" in made.json()["detail"]
        default = client.post("/api/routes/new", json={"project": "project", "name": "D"})
        assert default.status_code == 422 and "FBLIB::Chassis" in default.json()["detail"]
        again = client.post("/api/routes/new", json={**lemlib, "name": "Lem 2"})
        assert "library:" not in (tmp_path / again.json()["path"]).read_text()  # LemLib's
        both = client.get("/api/route", params={"path": lem_path}).json()["check"]
        assert both["libraries"] == ["lemlib", "fblib"] and both["route"]["library"] == "lemlib"
        listed = client.get("/api/workspace").json()["items"]
        found = next(i for i in listed if i["kind"] == "project")
        assert found["libraries"] == ["lemlib", "fblib"]
        assert found["detail"] == "PROS project with LemLib and FBLib"

        # mirrored: a copy beside it
        mirror = {"path": path, "text": text, "axis": "x"}
        mirrored = client.post("/api/routes/mirror", json=mirror).json()
        assert mirrored == {
            "path": "project/routes/test_mirrored.yaml",
            "notes": [],
            "routine": None,
        }
        copy = (tmp_path / mirrored["path"]).read_text()
        assert "name: Test route (mirrored)\n" in copy and "start: [48, -24, 0]\n" in copy
        again = client.post("/api/routes/mirror", json=mirror).json()
        assert again["path"] == "project/routes/test_mirrored_2.yaml"


def test_the_server_offers_the_functions_of_the_headers_a_route_doesnt_list(tmp_path):
    """For *Add a step* to find: picking one lists its header in the route's functions."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN
    from vexsim.ui.server import create_app

    project = team_project(tmp_path)
    moves = project / "include" / "moves.hpp"
    # team.hpp has startIntake too: the route's; a pause doesn't move the robot
    moves.write_text(MOVES + "void startIntake();\n// vexsim: pause(ms)\nvoid hold(int ms);\n")
    route_file(project, HEAD + "  - {wait: 100}\n")
    path = "project/routes/test.yaml"
    app = create_app(
        tmp_path, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        checked = client.get("/api/route", params={"path": path}).json()["check"]
        assert "startIntake" in [f["name"] for f in checked["functions"]]
        more = {f["name"]: f for f in checked["more_functions"]}
        assert list(more) == [
            "turnBy", "goPoint", "sweep", "ahead", "quarter", "faceTo", "lookAt", "faceNorth",
            "clamp", "notAParameter", "notANumber", "notAMotion", "tooMany", "unsaid", "hold",
        ]  # fmt: skip
        assert more["hold"]["hint"] == {"motion": "none", "args": []}
        assert {f["header"] for f in more.values()} == {"include/moves.hpp"}
        turn = more["turnBy"]
        assert turn["declaration"] == "void turnBy(float degrees, int timeout = 800)"
        assert [p["name"] for p in turn["params"]] == ["degrees", "timeout"]
        assert turn["hint"] == {"motion": "turn_by", "args": ["degrees"]}

        moves.write_text(MOVES.replace("void unsaid(float inches);", "void later();"))
        again = client.post("/api/route/check", json={"path": path, "text": HEAD}).json()
        assert [f["name"] for f in again["more_functions"]][-1] == "later"  # read again

        listing = HEAD.replace("[include/team.hpp]", "[include/team.hpp, include/moves.hpp]")
        both = client.post("/api/route/check", json={"path": path, "text": listing}).json()
        assert "later" in [f["name"] for f in both["functions"]]
        assert both["more_functions"] == []


# --- where routes show up -------------------------------------------------------------------------


def test_routes_are_listed_and_run_as_their_files_say(team, left_start):
    folder = team.parents[1]  # robots/, fields/ and pros_projects/
    listed = [i for i in Workspace(folder).scan() if i.kind == "route"]
    assert [i.path for i in listed] == ["pros_projects/team/routes/left_start.yaml"]
    assert listed[0].name == "Left start"
    assert listed[0].detail == "6 steps, from setPose(60, 0, 90)" and not listed[0].problem

    args = build_parser().parse_args(["run", "--route", str(left_start)])
    spec = RunSpec.from_args(args)
    assert Path(spec.robot) == folder / "robots" / "lemlib_example.yaml"
    assert Path(spec.program) == team and Path(spec.field).name == "v5rc_override.yaml"
    assert spec.start == (60, 0, 0) and spec.route == str(left_start)
    assert "--route" in spec.to_args()
    prepared = check(spec)
    assert prepared.project == team and prepared.route.ok
    for change, why in (
        ({"routine": "left40"}, "a run picks a routine or runs a route, not both"),
        ({"mode": "driver"}, "a route runs in the autonomous period"),
        ({"program": str(TEMPLATE)}, "so the run's program is that project"),
    ):
        with pytest.raises(RunError, match=why):
            check(spec.model_copy(update=change))


def test_the_cli_checks_a_route(left_start, capsys):
    assert main(["route", "check", str(left_start), "--functions"]) == 0
    out = capsys.readouterr().out
    assert "starts at (60, 0, 90), 6 step(s)" in out
    assert "    1  moveForward(inches=-10, timeout=800, minSpeed=1)" in out
    assert "  not callable: setEffector() (line 17) is overloaded" in out
    assert out.rstrip().endswith("no problems")


# --- running routes -------------------------------------------------------------------------------


@pytest.fixture(scope="module")
def route_build(team, lemlib_build, build):
    """The team's project, built for its routes (by lemlib_build first, which skips these where
    LemLib can't be downloaded)."""
    lemlib_build(team)
    return lambda: build(team, route=ROUTE_HEADERS)


def test_a_route_runs_in_the_teams_autonomous_and_says_where_each_step_ended(
    left_start, route_build, in_cache
):
    first = route_build()
    assert first.functions_left_out == {
        "rumble": "is declared, but no file vexsim's build compiles defines it"
    }
    with in_cache():
        result = run_route(left_start)
    assert result["error"] is None and result["finished"], result
    steps = result["steps"]
    assert [s["kind"] for s in steps] == [
        "call", "turn_to_heading", "move_to_point", "call", "wait", "move_to_point",
    ]  # fmt: skip
    back = steps[0]  # moveForward(-10, ...): 10 in back from (60, 0), facing +x
    assert back["pose"][0] == pytest.approx(50, abs=1) and back["pose"][1] == pytest.approx(
        0, abs=1
    )
    assert back["lemlib"][0] == pytest.approx(back["pose"][0], abs=1)
    turn = steps[1]  # queued behind it: it starts when moveForward's motion ends
    assert turn["ended_s"] > back["ended_s"] and turn["pose"][2] == pytest.approx(270, abs=10)
    assert steps[3]["duration_s"] == 0  # startFrontIntake() returns at once
    assert steps[4]["duration_s"] == pytest.approx(0.1)  # wait 100
    assert all(s["timed_out"] is None for s in steps if s["kind"] in ("call", "wait"))
    assert all(
        isinstance(s["timed_out"], bool) for s in steps if s["kind"].startswith(("move", "turn"))
    )
    assert result["ended_s"] == steps[-1]["ended_s"] and result["period_s"] == 15


def test_a_trial_of_a_route_judges_each_step_against_its_target(team, route_build, in_cache):
    """A sweep's trial of a route (phase 19.5): each step's result, its exit speed and the
    robot's true distance to the step's target, beside what LemLib thought."""
    from vexsim.app.runspec import build
    from vexsim.app.sweeps import run_trial

    route_build()
    folder = team.parents[1]
    spec = RunSpec(
        robot="robots/lemlib_example.yaml", program="pros_projects/team",
        route="pros_projects/team/routes/left_start.yaml",
        field="fields/v5rc_override.yaml", start=(60, 0, 0),
    )  # fmt: skip
    with in_cache():
        executable = build(check(spec, folder), log=None)
        trial = run_trial(0, spec.model_dump(), str(folder), str(executable), 30.0)
    assert trial["error"] is None and trial["finished"]
    steps = trial["steps"]
    assert [s["name"] for s in steps] == [
        "call", "turn_to_heading", "move_to_point", "call", "wait", "move_to_point",
    ]  # fmt: skip
    assert steps[1]["label"] == "turn_to_heading 270 max_speed 100"
    turn, drive, last = steps[1], steps[2], steps[5]
    # the turn's target is a heading, the drives' a point: each is measured against its own
    assert turn["target"]["theta"] == 270 and turn["error_in"] is None
    off = abs((turn["pose"][2] - 270 + 180) % 360 - 180)
    assert turn["error_deg"] == pytest.approx(off, abs=1e-3) and off < 15
    assert turn["believed_deg"] is not None and turn["exit_yaw_deg_s"] is not None
    assert drive["target"]["x"] == 14 and drive["error_deg"] is None
    there = math.hypot(drive["pose"][0] - 14, drive["pose"][1])
    assert drive["error_in"] == pytest.approx(there, abs=1e-3)
    thought = math.hypot(drive["estimate"][0] - 14, drive["estimate"][1])
    assert drive["believed_in"] == pytest.approx(thought, abs=1e-3)
    assert abs(drive["error_in"] - drive["believed_in"]) <= drive["localization_in"] + 1e-6
    # a LemLib motion that used up its timeout gave up; one with a minimum speed passes
    assert {s["result"] for s in steps} <= {"done", "timeout"}
    assert all((s["end"] == "gave up") == (s["result"] == "timeout") for s in (turn, drive, last))
    assert last["end"] in ("passed", "gave up") and steps[0]["end"] is None  # a call claims nothing
    assert steps[4]["duration_s"] == pytest.approx(0.1) and steps[4]["error_in"] is None
    period = trial["autonomous"]
    assert period["seconds"] < 15 and period["perimeter_clear"] and not period["overran"]


def test_a_changed_step_reruns_without_a_rebuild(left_start, route_build, in_cache):
    route_build()
    changed = left_start.parent / "_changed_by_a_test.yaml"
    text = left_start.read_text().replace("{inches: -10,", "{inches: -20,")
    try:
        changed.write_text(text)
        again = route_build()
        assert again.compiled == 0 and not again.linked  # the same build
        with in_cache():
            result = run_route(changed)
    finally:
        changed.unlink(missing_ok=True)
    assert result["steps"][0]["pose"][0] == pytest.approx(40, abs=1)  # 20 in back this time


def test_a_route_runs_in_place_of_autonomous_in_a_project_without_routines(
    lemlib_build, in_cache, tmp_path
):
    project = tmp_path / "template"
    shutil.copytree(TEMPLATE, project)
    (project / "routes").mkdir()
    shutil.copy(ROOT / "examples" / "robots" / "lemlib_example.yaml", tmp_path / "robot.yaml")
    route = route_file(
        project,
        "version: 1\nname: Square\nrobot: ../../robot.yaml\nstart: [0, 0, 0]\nsteps:\n"
        "  - {move_to_point: [0, 24], timeout: 2000}\n"
        "  - {turn_to_heading: 90, timeout: 1000}\n"
        "  - {swing_to_heading: 180, locked_side: right, timeout: 1500, async: false}\n"
        "  - {move_to_point: [0, 0], timeout: 3000, forwards: false}\n"
        "  - {wait_until: 4}\n"
        "  - wait_until_done\n",
    )
    lemlib_build(project)
    with in_cache():
        result = run_route(route)
    assert result["error"] is None and result["finished"], result
    up, turn, swing, back, until, done = result["steps"]
    assert up["pose"][1] == pytest.approx(24, abs=1.5)  # the template's own autonomous() didn't run
    assert turn["pose"][2] == pytest.approx(90, abs=5) and swing["pose"][2] == pytest.approx(
        180, abs=8
    )
    assert until["ended_s"] < back["ended_s"]
    assert done["ended_s"] == pytest.approx(back["ended_s"], abs=0.02)  # it looks every 10 ms
    assert back["lemlib"][1] == pytest.approx(back["pose"][1], abs=2)

    def runs_as_before() -> None:
        with in_cache():
            again = run_route(route)
        assert again["error"] is None and again["finished"], again
        assert [(s["ended_s"], s["pose"]) for s in again["steps"]] == [
            (s["ended_s"], s["pose"]) for s in result["steps"]
        ]

    # Exported, the project has routines, which its autonomous() doesn't call yet: vexsim waited
    # for it to, and no route ran any more. So it did where only something else calls one: a
    # button in opcontrol(), another routine, or a step of another route the export wrote
    main, header = project / "src" / "main.cpp", project / "include" / "custom" / "auton.hpp"
    text = main.read_text(encoding="utf-8").replace(
        "void autonomous() {", '#include "custom/auton.hpp"\nvoid autonomous() {'
    )
    export(project)
    assert find_routines(project).named("square").source == "src/vexsim_autons.cpp"
    runs_as_before()
    spin = "void spin() { chassis.turnToHeading(90, 1000); chassis.waitUntilDone(); }\n"
    skills = '#include "main.h"\n#include "custom/auton.hpp"\nvoid skills() { square(); }\n'
    (project / "src" / "skills.cpp").write_text(skills, encoding="utf-8")
    header.write_text(header.read_text(encoding="utf-8") + "void skills();\nvoid spin();\n")
    there = "// get joystick positions\n"  # (in opcontrol()'s loop)
    assert text.count(there) == 1
    button = "if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) square();\n"
    tried = text.replace(there, there + button) + spin
    main.write_text(tried, encoding="utf-8")
    combo = route_file(
        project,
        "version: 1\nname: Combo\nrobot: ../../robot.yaml\nstart: [0, 0, 0]\n"
        "functions: [include/custom/auton.hpp]\nsteps:\n"
        "  - {move_to_point: [0, 12], timeout: 1500}\n  - {call: spin}\n",
        "combo.yaml",
    )
    export(project)
    assert "spin();" in (project / "src" / "vexsim_autons.cpp").read_text(encoding="utf-8")
    runs_as_before()
    with in_cache():  # a routine of the team's own as a step
        turned = run_route(combo)
    assert turned["error"] is None and turned["finished"], turned
    assert turned["steps"][1]["pose"][2] == pytest.approx(90, abs=5)

    # Once it does call one, the route runs there, after what it does first
    calls = "void autonomous() { pros::delay(500); square(); return;"
    main.write_text(tried.replace("void autonomous() {", calls), encoding="utf-8")
    with in_cache():
        called = run_route(route)
    assert called["error"] is None and called["finished"], called
    first, before = called["steps"][0], result["steps"][0]
    assert first["ended_s"] - before["ended_s"] == pytest.approx(0.5, abs=0.05)


def test_the_cli_runs_a_route(left_start, route_build, in_cache, capsys):
    route_build()
    with in_cache():
        assert main(["route", "run", str(left_start), "--json"]) == 0
    result = json.loads(capsys.readouterr().out)  # the build's log goes to stderr
    assert result["name"] == "Left start" and len(result["steps"]) == 6
    with in_cache():
        assert main(["route", "run", str(left_start)]) == 0
    out = capsys.readouterr().out
    assert "Left start: 6 step(s), done " in out and "s into the 15 s autonomous period" in out
    assert "moveForward(inches=-10, timeout=800, minSpeed=1)" in out


def test_route_run_gives_a_motions_word_where_it_fell_short_and_vexsims_own_account(
    tmp_path, monkeypatch, capsys
):
    """What vexsim route run says of how each motion ended. One that ended as it was asked to
    needs no word (an arc said (SETTLED) every time); one that didn't keeps its own. And an arc's
    or a path's own account, which only the JSON had: how far its odometry left it from its
    target, how fast it still moved, and how far it fell behind its plan where that slowed it."""
    project = team_project(tmp_path)
    steps = "".join(
        f"  - {{{text}, async: false}}\n"
        for text in (
            "move_to_point: [-48, 0], timeout: 900",
            "move_arc: [18, 90], timeout: 4000",
            "ramsete: [[0, 24]], timeout: 4000, settle: false",
            "move_arc: [18, 90], timeout: 4000",
            "move_arc: [18, 90], timeout: 4001",
            "move_arc: [18, 90], timeout: 4002",
        )
    )
    path = route_file(project, HEAD + steps)
    ends = [  # each motion's word, its error, its exit speed, how long it took and its lag
        None, "SETTLED 0.312 0.151 1980 1.96", "PASSED 1.25 31.04 1500 2.04",
        "STALLED 9.61 0 4000 8.3", "TIMEOUT 0.62 4.4 4001 0.2", "IMPOSSIBLE 0 0 0 0",
    ]  # fmt: skip
    record, at = RouteRecord(), 0.0
    record.read("vexsim: route starts", at, (0, 0, 0))
    for n, said in enumerate(ends, 1):
        record.read(f"vexsim: route step {n} starts {n}", at, (0, 0, 0))
        if said:
            record.read(f"vexsim: route step {n} motion ends {said}", at + 0.5, (0, 0, 0))
        at += 0.5
        record.read(f"vexsim: route step {n} called {n} 0 0 0", at, (0, 0, 0))
    record.read("vexsim: route ends", at, (0, 0, 0))
    ran = {**endpoints(load_route(path).route, record, 15.0), "plan": None}
    monkeypatch.setattr("vexsim.app.routes.run_route", lambda *args, **options: ran)
    assert main(["route", "run", str(path)]) == 0
    lines = capsys.readouterr().out.splitlines()
    head, *rows = lines[1:8]
    at, what = head.index("by its own account"), head.index("what")
    assert [(row[at:what].strip(), row[what:].split(" not async")[1].strip()) for row in rows] == [
        ("", ""),  # LemLib says nothing of its own
        ("0.3 in off, 0.2 in/s", ""),
        ("1.2 in off, 31.0 in/s, 2.0 in behind", ""),  # as it was told to: settle: false
        ("9.6 in off, 0.0 in/s, 8.3 in behind", "(STALLED)"),
        ("0.6 in off, 4.4 in/s", "(used up its timeout)"),
        ("-", "(IMPOSSIBLE: its voltage limit leaves nothing to drive with)"),  # it never began
    ]
    assert lines[8].strip().startswith("By its own account: how far LemLib's odometry left")
    # a route of LemLib's motions alone has no such column
    ran = {**ran, "steps": ran["steps"][:1]}
    assert main(["route", "run", str(path)]) == 0
    assert "account" not in capsys.readouterr().out


def test_the_makers_json_of_a_run_is_what_the_cli_prints_to_the_byte(
    team, left_start, route_build, in_cache, capsys
):
    """The maker's Copy JSON and Save JSON… give the run as `vexsim route run --json` prints
    it: the route job's own text of it, as Python writes it (the page's JSON.stringify would
    write 15.0 as 15), so a team's diff of the two files finds nothing."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN, finished
    from vexsim.ui.server import create_app

    route_build()
    with in_cache():
        assert main(["route", "run", str(left_start), "--json"]) == 0
    printed = capsys.readouterr().out
    assert '\n  "period_s": 15.0,\n' in printed
    app = create_app(
        team.parents[1], token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with in_cache(), TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        route = "pros_projects/team/routes/left_start.yaml"
        job = finished(client, {"kind": "route", "route": route})
    assert job["state"] == "succeeded", job
    result = dict(job["result"])
    assert result.pop("json_text") == printed
    assert result == json.loads(printed)  # (the run the maker shows)


def test_the_server_lists_a_projects_routes_and_runs_one(team, left_start, route_build, in_cache):
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN, finished
    from vexsim.ui.protocol import RouteRun
    from vexsim.ui.server import create_app

    route_build()
    project = "pros_projects/team"
    app = create_app(
        team.parents[1], token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with in_cache(), TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        listed = client.get("/api/routines", params={"project": project}).json()
        assert listed["routes"] == [
            {
                "path": f"{project}/routes/left_start.yaml",
                "name": "Left start",
                "robot": "robots/lemlib_example.yaml",
                "field": "fields/v5rc_override.yaml",
                "start": [60, 0, 0],
                "problem": None,
            }
        ]
        job = finished(client, {"kind": "route", "route": f"{project}/routes/left_start.yaml"})
        assert job["state"] == "succeeded", job
        run = RouteRun.model_validate(job["result"])
        assert run.finished and run.steps[0].label.startswith("moveForward(")
        times = [t for t, _, _, _ in run.path]  # where it drove, every 20 ms
        assert 0 <= times[0] < 0.02 and times[1] - times[0] == pytest.approx(0.02)
        assert times[-1] == pytest.approx(run.ended_s, abs=0.02)  # until the last step ended
        # the editor's text, not saved: run as the file would be
        text = left_start.read_text().replace("{inches: -10,", "{inches: -20,")
        route = {"kind": "route", "route": f"{project}/routes/left_start.yaml", "text": text}
        edited = RouteRun.model_validate(finished(client, route)["result"])
        assert edited.steps[0].pose[0] == pytest.approx(40, abs=1)  # 20 in back this time
        missing = client.post("/api/jobs", json={"kind": "route", "route": "nowhere.yaml"})
        assert missing.status_code == 422


def test_a_route_is_tried_over_several_seeds(team, left_start, route_build, in_cache):
    """The maker's *Try N seeds*: each seed goes just as the maker's one run with it does, and
    the steps are summed up over them, as a sweep's are."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_pages import TOKEN, finished
    from vexsim.ui.protocol import RouteRun, RouteSeeds
    from vexsim.ui.server import create_app

    route_build()
    # the editor's text, not saved: its last motion hasn't the time it takes
    text = left_start.read_text().replace("[36, 0], timeout: 1000", "[36, 0], timeout: 200")
    assert text != left_start.read_text()
    asked = {"route": "pros_projects/team/routes/left_start.yaml", "text": text}
    app = create_app(
        team.parents[1], token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with in_cache(), TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        job = finished(client, {"kind": "route_seeds", "seeds": 3, "workers": 2, **asked})
        assert job["state"] == "succeeded", job
        assert job["progress"] == [3, 3] and job["title"] == "Route: left_start.yaml, 3 seeds"
        tried = RouteSeeds.model_validate(job["result"])
        one = finished(client, {"kind": "route", "seed": 2, **asked})
        none = client.post("/api/jobs", json={"kind": "route_seeds", "seeds": 0, **asked})
        assert none.status_code == 422
        # nothing's kept among the workspace's sweeps
        assert client.get("/api/results/sweeps").json() == []
    alone = RouteRun.model_validate(one["result"])
    assert [s.seed for s in tried.seeds] == [0, 1, 2] and tried.period_s == 15
    third = tried.seeds[2]
    assert third.finished and third.error is None and third.ended_s == alone.ended_s
    for step, same in zip(third.steps, alone.steps, strict=True):
        assert (step.label, step.started_s, step.ended_s) == (
            same.label, same.started_s, same.ended_s,
        )  # fmt: skip
        assert step.pose == pytest.approx(same.pose, abs=1e-3)
    last = tried.steps[-1]
    assert last.label.startswith("move_to_point (36, 0)") and last.results == {"timeout": 3}
    off = [s.steps[-1].error_in for s in tried.seeds]
    assert len(set(off)) == 3  # (the sensors' noise is each seed's own)
    assert last.error_in.max == max(off) and last.error_in.mean == pytest.approx(sum(off) / 3)
    assert last.error_in.min > 1  # it was stopped on its way there
    ends = [s.ended_s for s in tried.seeds]
    assert tried.ended_s.max == max(ends) and tried.ended_s.mean == pytest.approx(sum(ends) / 3)


def test_a_seed_whose_route_didnt_run_says_why(left_start, route_build, in_cache, monkeypatch):
    from vexsim.app.routes import route_spec
    from vexsim.app.sweeps import run_trial
    from vexsim.bridge.runner import RouteRecord

    executable = str(route_build().executable)
    monkeypatch.setattr(
        RouteRecord, "read", lambda self, *_: setattr(self, "error", "no routine to switch") or True
    )
    spec, texts = route_spec(left_start)
    with in_cache():
        row = run_trial(0, spec.model_dump(), str(left_start.parent), executable, 10, None, texts)
    assert row["error"] == "no routine to switch"
    assert [step["started_s"] for step in row["steps"]] == [None] * 6  # and its steps with it


# --- FBLib projects: routes from before their routines were C++ -----------------------------------
# (a project that holds FBLib as far as a check looks; tests/test_cpproutines.py reads its
# routines, and tests/test_fblib.py runs them in FBLib itself)

FB_CONFIG = """
#pragma once
#include "FBLib/FB_API.hpp"
namespace robot {
enum LiftHeight { DOWN, UP };
inline FBLIB::Chassis chassis(drivetrain, odomSensors, chassisConfig);
void liftTo(LiftHeight height, float maxSpeed = 127.0f);
void closeClaw(int velocity = 200);
}
"""

FB_HEAD = """\
version: 1
name: Test route
library: fblib
robot: ../../robot.yaml
field: ../../field.yaml
start: [-48, -24, 0]
functions: [include/robot/config.hpp]
steps:
"""


def fblib_project(folder: Path) -> Path:
    project = folder / "project"
    for part in ("include/FBLib", "include/robot", "src/FBLib", "routes"):
        (project / part).mkdir(parents=True)
    (project / "project.pros").write_text('{"py/state": {"templates": {}}}')
    library = (
        "#pragma once\n"
        "namespace FBLIB { class Chassis { void moveThrough(); int lastMotionId(); }; }\n"
    )
    (project / "include" / "FBLib" / "Chassis.hpp").write_text(library)
    simulator = "#pragma once\nnamespace FBLIB::simulator { bool runRoute(); }\n"
    (project / "include" / "FBLib" / "Simulator.hpp").write_text(simulator)
    # (the library's own files say Chassis too, and aren't where the project's is declared)
    (project / "src" / "FBLib" / "Chassis.cpp").write_text("FBLIB::Chassis previewed(a, b);\n")
    (project / "include" / "robot" / "config.hpp").write_text(FB_CONFIG)
    (project / "src" / "main.cpp").write_text('#include "robot/config.hpp"\n')
    shutil.copy(ROOT / "examples" / "robots" / "lemlib_example.yaml", folder / "robot.yaml")
    practice_field(folder / "field.yaml")
    return project


FB_STEPS = """\
  - {move_to_point: [-24, -24], timeout: 1500, max_speed: 80, tolerance: 2}
  - {turn_to_point: [-24, 0], timeout: 800, offset: 180, direction: cw}
  - {move_distance: -6, timeout: 800, early_exit: 2}
  - {swing_to_heading: 90, locked_side: left, timeout: 900, async: true}
  - {wait_until: 30}
  - {move_arc: [0, -12, 18], timeout: 2000, forwards: false}
  - {move_boomerang: [12, 12, 270], timeout: 2500, lead: 0.4, lead_decay: 0.1}
  - {turn_to_heading: 45, timeout: 700, min_speed: 20, heading_tolerance: 1}
  - {call: "robot::liftTo", args: {height: UP}}
  - {wait: 100}
  - wait_until_done
"""


def test_an_fblib_route_is_read_only_to_convert_it():
    """An FBLib routine is C++ now: a route that says library: fblib is one from before, and
    reading it says to convert it. vexsim route convert reads it with what such routes were
    (app/fblibroutes.py), each step's options by its params struct."""
    data = yaml.safe_load(FB_HEAD + FB_STEPS)
    route, issues = read_route(data, partial=True)
    assert route is None and [(i.location, i.message) for i in issues] == [("library", CONVERT)]
    route, issues = read_route(data, partial=True, libraries=READABLE)
    assert route.library == "fblib" and route.motions is FBLIB_ROUTES
    # heading_tolerance isn't a turn's option: each motion has its own params struct
    assert [(i.location, i.message.split(" (")[0]) for i in issues] == [
        ("steps[7].heading_tolerance", "unknown key 'heading_tolerance'")
    ]
    kinds = [step.kind for step in route.steps]
    assert kinds == [
        "move_to_point", "turn_to_point", "move_distance", "swing_to_heading", "wait_until",
        "move_arc", "move_boomerang", "invalid", "call", "wait", "wait_until_done",
    ]  # fmt: skip
    shapes = [step.motion.shape for step in route.steps if step.motion]
    assert shapes == ["point", "point", "distance", "heading", "arc_to", "pose"]
    # an FBLib call waits for its motion unless told to go on (LemLib's goes on unless told)
    assert [step.is_async for step in route.steps[:4]] == [False, False, False, True]
    lemlib, _ = read_route({**data, "library": "lemlib", "steps": data["steps"][:1]}, partial=True)
    assert lemlib.steps[0].kind == "invalid"  # (tolerance isn't one of LemLib's options)
    del data["library"]
    assert read_route({**data, "steps": []})[0].library == "lemlib"  # a route's, unsaid

    def problems(steps: str, library: str = "fblib") -> list[str]:
        data = yaml.safe_load(FB_HEAD + steps)
        data["library"] = library
        issues = read_route(data, partial=True, libraries=READABLE)[1]
        return [f"{i.location}: {i.message}" for i in issues]

    assert problems("  - {move_to_pose: [0, 0, 0], timeout: 900}\n") == [
        "steps[0]: move_to_pose is one of LemLib's motions, and this route's are FBLib's "
        "(move_to_point, move_distance, turn_to_heading, turn_to_point, swing_to_heading, "
        "move_arc, move_boomerang, move_through)"
    ]
    assert problems("  - {turn_to_heading: 90, timeout: 900, direction: auto}\n") == [
        "steps[0].direction: must be one of: cw, ccw, shortest"
    ]
    assert problems("  - {move_arc: [18, 90], timeout: 900}\n") == [
        "steps[0].move_arc: must be [x, y, radius] (inches; a positive radius bends "
        "counter-clockwise)"
    ]
    assert problems("  - {move_to_point: [0, 0], timeout: 900, max_speed: 128}\n") == [
        "steps[0].max_speed: must be 127 or less (FBLib's full speed)"
    ]
    assert problems("  - {move_through: [24, 24], timeout: 900}\n") == [
        "steps[0].move_through[0]: must be a point: [x, y] (inches)",
        "steps[0].move_through[1]: must be a point: [x, y] (inches)",
    ]
    assert problems("", "pid") == ["library: must be the motion library: lemlib or fblib"]


def test_an_fblib_route_is_refused_where_a_route_runs_or_changes(tmp_path):
    """Checking, running, mirroring or exporting an FBLib route: each says to convert it."""
    project = fblib_project(tmp_path)
    path = route_file(project, FB_HEAD + "  - {move_distance: 6, timeout: 900}\n")
    assert [(i.location, i.message) for i in load_route(path).errors] == [("library", CONVERT)]
    with pytest.raises(Exception, match="vexsim route convert"):
        mirror_text(path.read_text(), path, "x")
    # as convert reads it, it checks against its project
    assert load_route(path, libraries=READABLE).ok


def test_a_route_needs_a_project_with_its_library(tmp_path):
    project = fblib_project(tmp_path / "fb")
    assert project_library(project) == "fblib" and library_missing(project, "fblib") is None
    chassis = find_chassis(project, "fblib")
    assert chassis == Chassis("robot::chassis", "include/robot/config.hpp", 6, True)
    # a LemLib route in it says what's missing, and where its routines are
    lemlib_route = FB_HEAD.replace("library: fblib\n", "") + "  - {wait: 10}\n"
    assert [i.message for i in load_route(route_file(project, lemlib_route)).errors] == [
        "a route runs LemLib's motions, and project doesn't use LemLib (it holds FBLib: its "
        "routines are C++, in its auton file)"
    ]
    team = team_project(tmp_path / "lem")
    assert project_library(team) == "lemlib"
    assert library_missing(team, "fblib") == (
        "project doesn't hold FBLib (it has no include/FBLib/Chassis.hpp)"
    )
    # the library's own headers aren't the team's: a routine's functions are from the others
    from vexsim.app.routes import project_headers

    assert project_headers(project) == ["include/robot/config.hpp"]
    (project / "include" / "robot" / "config.hpp").write_text("#pragma once\n")
    assert "can't find the project's FBLIB::Chassis" in find_chassis(project, "fblib")
    # an FBLib from before it could run a routine says so, in place of a compiler's error
    (project / "include" / "FBLib" / "Simulator.hpp").write_text("#pragma once\n")
    assert library_missing(project, "fblib") == (
        "project's FBLib is from before it could run a routine by its name in the simulator "
        "(its include/FBLib/Simulator.hpp has no runRoute()): it needs a newer FBLib"
    )
    assert project_library(project) == "fblib"  # (it is still an FBLib project)


def test_a_new_route_is_lemlibs():
    text = new_route_text("Left 2", "../robot.yaml", None, (57, 6.75, 90))
    data = yaml.safe_load(text)
    assert "library" not in data and data["start"] == [57, 6.75, 90]
    route, issues = read_route(data)
    assert route.library == "lemlib" and not issues


def test_an_fblib_route_is_read_from_the_motions_its_library_reports():
    """FBLib numbers its motions itself and reports each to vexsim: the runner says which ids
    a step's call issued, and when the chassis settled. An id that never ran (a preview's,
    or one cancelled before its turn) is nothing to wait for, once it has."""
    record = RouteRecord(reported=True)
    here = (0.0, 0.0, 0.0)

    def say(text: str, time_s: float) -> None:
        assert record.read("vexsim: route " + text, time_s, here)

    say("starts", 0.0)
    say("step 1 starts 4", 0.0)  # (ids 1 to 3 were a preview's, before the route)
    say("step 1 called 5 23.6 0 90", 1.2)  # a call that waited: motion 4; FBLib's pose then
    say("step 2 starts 5", 1.2)
    say("step 2 called 7 1 2 3", 1.21)  # went on at once: 5, and 6, which never runs
    record.motion_event("start 4 0 24 0 nan 1 nan moveToPoint", 0.01, here)
    record.motion_event("end 4 0 settled", 1.2, (24.0, 0.5, 90.0), (23.6, 0.0, 90.0))
    record.motion_event("start 5 0 nan nan 0 nan 2 turnToHeading", 1.22, here)
    assert record.step_end(1).time_s == 1.2 and record.step_result(1) == "settled"
    assert record.step_end(1).lemlib == (23.6, 0.0, 90.0)  # where FBLib thought it was
    assert record.motion_time(1) == pytest.approx(1.19)
    assert record.step_end(2) is None and not record.done  # 5 is running, 6 may yet start
    say("ends", 1.21)
    record.motion_event("end 5 2 timeout", 2.0, (24.0, 0.5, 3.0), (23.6, 0.0, 3.0), (0.0, 30.0))
    assert record.step_end(2) is None and not record.done  # (6 was issued, and hasn't run)
    say("settled", 2.01)
    assert record.done and record.step_end(2).time_s == 2.0
    assert record.step_end(2).lemlib == (23.6, 0.0, 3.0)  # (its motion's own end: after the call)
    assert record.step_result(2) == "timeout" and len(record.step_motions(2)) == 1
    # its plan: FBLib's own dry run of the steps
    say("plan step 1 23.9 0.1 90.5 850 settled", 0.0)
    say("plan step 2 23.9 0.1 0.2 0 -", 0.0)
    say("plan path 0 0 6 0.02 12.5 0.05", 0.0)
    say("plan path 23.9 0.1", 0.0)
    assert not record.planned
    say("plan ends", 0.0)
    assert record.planned and record.plan_steps[1].seconds == 0.85
    assert record.plan_steps[2].result is None
    assert record.plan_path == [(0.0, 0.0), (6.0, 0.02), (12.5, 0.05), (23.9, 0.1)]


def test_the_apps_run_of_a_route_builds_with_its_library_and_is_checked_as_vexsim_runs_is(
    tmp_path, monkeypatch
):
    """A route run from the app (the run bar, the maker's Watch, Restart, a sweep trial's
    Watch) builds as ``vexsim run --route`` does, with the runner of the route's library,
    and once built it's refused as ``vexsim run`` refuses it (runspec.build_options and
    build_refusal): a step calls a function no file defines; the routine picked can't be
    switched to. Its build is a job: here one that has ended, with what a build says."""
    from vexsim.app.jobs import Job
    from vexsim.ui.protocol import StartSession
    from vexsim.ui.server.state import UIServer

    project = team_project(tmp_path)
    route_file(project, HEAD + "  - {call: startIntake}\n  - {wait: 9}\n")
    asked: list[tuple[dict, str]] = []
    built = {"executable": "robot_host", "routines": [], "functions_left_out": {}, "notes": []}

    def submit(kind: str, params: dict, *, title: str = "", key: str | None = None) -> Job:
        assert kind == "build"
        asked.append((params, key))
        return Job(f"job{len(asked)}", kind, title, params, key, state="succeeded", result=built)

    def started(server: UIServer, spec: RunSpec):
        session = server.start_session(StartSession(spec=spec))
        assert session.state == "error", "it was started"
        return session.message

    server = UIServer(Workspace(tmp_path))
    monkeypatch.setattr(server.jobs, "submit", submit)
    spec = RunSpec(robot="robot.yaml", route="project/routes/test.yaml", field="field.yaml")
    built["functions_left_out"] = {"startIntake": "is declared, but nothing defines it"}
    why = "step 1 calls startIntake(), which is declared, but nothing defines it"
    assert started(server, spec) == why
    [(params, key)] = asked
    assert params["route"] == ["include/team.hpp"] and params["route_library"] == "lemlib"
    assert key.endswith(":route:lemlib:include/team.hpp")  # (a routine's build is another)
    # an FBLib route from before its routines were C++: refused before any build
    fblib = fblib_project(tmp_path / "fb")
    route_file(fblib, FB_HEAD + "  - {wait: 9}\n")
    old = RunSpec(robot="robot.yaml", route="fb/project/routes/test.yaml", field="field.yaml")
    with pytest.raises(RunError) as refused:
        server.start_session(StartSession(spec=old))
    assert [i.message for i in refused.value.issues] == [CONVERT] and len(asked) == 1
    server.shutdown()

    server = UIServer(Workspace(ROOT))
    monkeypatch.setattr(server.jobs, "submit", submit)
    routine = RunSpec(
        robot="examples/robots/full_omni_6m.yaml", program="tests/cpp/routine_test", routine="beta"
    )
    built.update(functions_left_out={}, routines=["alpha"], notes=[])
    assert started(server, routine) == "the build has no routine beta() to pick"
    built["notes"] = ["beta() is defined in more than one place, so a run can't pick it"]
    assert started(server, routine) == built["notes"][0]
    assert "route" not in asked[-1][0]  # (a routine's build is the project's own)
    server.shutdown()
