"""FBLib routines in C++ (PLAN.md section 25): FBLib's API read from a project's headers, a
routine read into the route model, and edits that change only what they're about. These use
a small project that holds a stand-in for FBLib's headers, so they need no compiler and no
FBLib checkout; tests/test_fblib.py runs the real one."""

from __future__ import annotations

import os
import textwrap
from pathlib import Path

import pytest

from vexsim.app import cppedit
from vexsim.app.configs import PatchError
from vexsim.app.cppedit import Change
from vexsim.app.cppread import check_routine, functions_of, read_routine
from vexsim.app.routes import Code, label, step_target
from vexsim.bridge.fblib_api import read_api
from vexsim.bridge.fbroutines import find_fblib_routines
from vexsim.bridge.routines import find_routines
from vexsim.cli import main

CHASSIS = """\
#pragma once
#include <limits>
#include <vector>
#include "FBLib/Movement_Control/Motions.hpp"

namespace FBLIB {

struct Pose {
    float x, y, theta;
};
struct MotionResult {
    int exit;
};
float vexToStdRad(float deg);

class Chassis {
public:
    /// Drive to a point
    MotionResult moveToPoint(float x, float y, float timeout = 0,
                             const MoveToPointParams& params = {}, bool async = false);
    MotionResult turnToHeading(float thetaDeg, float timeout = 0,
                               const TurntoHeadingParams& params = {}, bool async = false);
    MotionResult swingToHeading(float thetaDeg, SwingSide side, float timeout = 0,
                                const TurntoHeadingParams& params = {}, bool async = false);
    MotionResult moveThrough(const std::vector<Pose>& points, float timeout = 0,
                             const RAMSETEParams& params = {}, const PathParams& path = {},
                             bool async = false);
    MotionResult lastResult() const;
    void setPose(const Pose& pose);
    void waitUntilSettled();
    void waitUntilDist(float dist);
    void setBrakeMode(int mode);
    unsigned lastMotionId() const;

private:
    MotionResult hidden(float timeout = 0);
};

}  // namespace FBLIB
"""

MOTIONS = """\
#pragma once
#include <limits>

namespace FBLIB {

enum class TurnDirection {
    CCW,      // counter-clockwise always
    CW,       // clockwise always
    SHORTEST  // the shortest way
};
enum class SwingSide { Left, Right };

struct MoveToPointParams {
    bool forwards{true};            // false approaches the point driving backwards
    float maxSpeed{127.0f};
    float minSpeed{0.0f};           // > 0: never slow below this; ends on reaching or passing
                                    // the target without stopping (chaining)
    float lead{0.0f};               // no effect: a point has no final heading
};

struct TurntoHeadingParams {
    TurnDirection direction{TurnDirection::SHORTEST};
    float maxSpeed{127.0f};
    float targetTolerance{2.0f};   // VEX degrees
};

struct RAMSETEParams {
    // How hard the robot steers back onto the path
    float bBar{2.0f};
    float b{0.0f};       // deprecated: the old gain
    float maxSpeed{127.0f};
};

struct PathParams {
    float endHeading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees: the heading the
                             // path ends at. NaN = the way its last stretch goes
    float spacing{0.5f};     // inches between the path's poses
};

}  // namespace FBLIB
"""

ROUTINES_HEADER = """\
#pragma once
#include <cstdint>
namespace FBLIB {
void wait(std::uint32_t ms);
}
#define FBLIB_AUTON(name, function) static int fblibAuton_##function = 0
"""

MECHANISMS = """\
#pragma once
namespace robot {
enum class Height { LOW, HIGH };
void lift(Height height);
/// Open the claw so far, so fast
void openClaw(float degrees, int velocity = 127);
// vexsim: pause(ms)
void hold(int ms);
}  // namespace robot
"""

CONFIG = """\
#pragma once
#include "FBLib/Chassis.hpp"
namespace robot {
extern FBLIB::Chassis chassis;
}
"""

MAIN = """\
#include "robot/autons.hpp"
void initialize() {
    selector.registerAuton("Left side", robot::leftSide);
}
"""

AUTONS = """\
#include "FBLib/Chassis.hpp"
#include "FBLib/Auton_Selector/Routines.hpp"
#include "robot/config.hpp"
#include "robot/mechanisms.hpp"

namespace robot {

using namespace FBLIB;

namespace {
void helper(float x) {}
}  // namespace

void leftSide() {
    chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});
    // Out to the first pin
    chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false});
    chassis.turnToHeading(240.0f, 800, {.direction = TurnDirection::CCW, .maxSpeed = 90.0f});
    lift(Height::HIGH);  // around
    wait(300);
    openClaw(150.0f);
    if (true) {
        helper(1.0f);
    }
    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500, {.bBar = 4.0f},
                        {.endHeading = 0.0f});
    chassis.swingToHeading(90.0f, SwingSide::Left, 1000);
    chassis.moveToPoint(BACK_X, 12.0f, 1000);
    hold(250);
    chassis.waitUntilSettled();
}

void spare() {
    pros::delay(10);
}

}  // namespace robot
"""


def write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode("utf-8"))


@pytest.fixture
def project(tmp_path) -> Path:
    """A PROS project that holds a stand-in for FBLib: its chassis, motions and params
    structs, its pause and its registration."""
    root = tmp_path / "proj"
    write(root / "project.pros", "{}")
    write(root / "include" / "FBLib" / "Chassis.hpp", CHASSIS)
    write(root / "include" / "FBLib" / "Movement_Control" / "Motions.hpp", MOTIONS)
    write(root / "include" / "FBLib" / "Auton_Selector" / "Routines.hpp", ROUTINES_HEADER)
    write(
        root / "include" / "FBLib" / "Simulator.hpp",
        "namespace FBLIB::simulator { bool runRoute(); }\n",
    )
    write(root / "include" / "robot" / "config.hpp", CONFIG)
    write(root / "include" / "robot" / "mechanisms.hpp", MECHANISMS)
    write(root / "src" / "main.cpp", MAIN)
    write(root / "src" / "robot" / "autons.cpp", AUTONS)
    return root


AUTON_FILE = "src/robot/autons.cpp"


def edit(project: Path, changes: list[Change], routine: str = "Left side", text: str | None = None):
    text = text if text is not None else saved(project)
    return cppedit.apply(text, changes, project=project, routine=routine, file=AUTON_FILE)


def saved(project: Path) -> str:
    """The auton file as it is, line endings and all."""
    return (project / AUTON_FILE).read_bytes().decode("utf-8")


def only_changed(before: str, after: str) -> str:
    """What changed: the text between the common start and end."""
    start = 0
    while start < min(len(before), len(after)) and before[start] == after[start]:
        start += 1
    end = 0
    while end < min(len(before), len(after)) - start and before[-1 - end] == after[-1 - end]:
        end += 1
    return after[start : len(after) - end]


# --- FBLib's API ---------------------------------------------------------------------------


def test_fblibs_motions_are_the_chassis_methods_that_return_a_motion_result(project):
    api = read_api(project)
    assert list(api.methods) == ["moveToPoint", "turnToHeading", "swingToHeading", "moveThrough"]
    move = api.methods["moveToPoint"]
    assert [(p.name, p.kind, p.default) for p in move.params] == [
        ("x", "number", None), ("y", "number", None), ("timeout", "number", "0"),
        ("params", "struct", "{}"), ("async", "bool", "false"),
    ]  # fmt: skip
    assert move.shape == "point" and move.motion_kind == "move"
    assert api.methods["turnToHeading"].shape == "heading"
    assert api.methods["turnToHeading"].motion_kind == "turn"
    swing = api.methods["swingToHeading"]
    assert swing.motion_kind == "swing" and swing.side.enum == "SwingSide"
    through = api.methods["moveThrough"]
    assert through.shape == "path" and [p.struct for p in through.structs] == [
        "RAMSETEParams", "PathParams",
    ]  # fmt: skip
    assert api.pause and api.registration
    assert api.enums["TurnDirection"].values == ("CCW", "CW", "SHORTEST")


def test_a_params_struct_is_its_fields_in_order_with_their_defaults_and_comments(project):
    api = read_api(project)
    fields = api.structs["MoveToPointParams"].fields
    assert [(f.name, f.type, f.kind, f.default) for f in fields] == [
        ("forwards", "bool", "bool", True), ("maxSpeed", "float", "number", 127.0),
        ("minSpeed", "float", "number", 0.0), ("lead", "float", "number", 0.0),
    ]  # fmt: skip
    assert fields[0].help == "false approaches the point driving backwards"
    assert fields[2].help.endswith("passing the target without stopping (chaining)")
    assert fields[3].hidden and not fields[2].hidden  # (its comment: no effect)
    assert api.structs["RAMSETEParams"].named("b").hidden  # deprecated
    assert (
        api.structs["RAMSETEParams"].named("bBar").help
        == "How hard the robot steers back onto the path"
    )
    path = api.structs["PathParams"].named("endHeading")
    assert path.default is None and path.help.endswith("NaN = the way its last stretch goes")
    turn = api.structs["TurntoHeadingParams"].named("direction")
    assert (turn.kind, turn.enum, turn.default) == ("enum", "TurnDirection", "SHORTEST")
    assert list(api.method_fields("moveThrough")) == [
        "bBar",
        "b",
        "maxSpeed",
        "endHeading",
        "spacing",
    ]


def test_a_field_added_to_fblib_appears_with_no_change_to_vexsim(project):
    header = project / "include" / "FBLib" / "Movement_Control" / "Motions.hpp"
    assert read_api(project).structs["TurntoHeadingParams"].named("minSpeed") is None
    text = header.read_text().replace(
        "    float targetTolerance{2.0f};   // VEX degrees",
        "    float targetTolerance{2.0f};   // VEX degrees\n    float minSpeed{5.5f};  // chaining",
    )
    write(header, text)
    stat = header.stat()
    os.utime(header, ns=(stat.st_atime_ns, stat.st_mtime_ns + 1_000_000_000))
    added = read_api(project).structs["TurntoHeadingParams"].named("minSpeed")
    assert added is not None and added.default == 5.5 and added.help == "chaining"


# --- the project's routines ----------------------------------------------------------------


def test_routines_are_those_registered_and_the_auton_files_others(project):
    found = find_fblib_routines(project)
    assert found.auton_file == AUTON_FILE
    assert [(r.name, r.display, r.registered) for r in found.routines] == [
        ("robot::leftSide", "Left side", True), ("robot::spare", "robot::spare", False),
    ]  # fmt: skip
    listed = find_routines(project)  # (what vexsim routines and --routine use)
    assert listed.fblib and listed.named("Left side").name == "robot::leftSide"
    assert listed.named("leftSide").start == (57.0, 6.75, 90.0)


TEAM_HEADER = """\
#pragma once
namespace robot {
void leftSide();
void spare();
}  // namespace robot
"""
ROBOT = Path(__file__).resolve().parent.parent / "examples" / "robots" / "traction_6m.yaml"
OLDER_FBLIB = (
    "proj's FBLib is from before it could run a routine by its name in the simulator (its "
    "include/FBLib/Simulator.hpp has no runRoute()): it needs a newer FBLib"
)


def with_team_header(project: Path, runs_by_name: bool = True) -> Path:
    """The project with 1239E's include/custom/auton.hpp beside FBLib, as the team's six-bar
    program on FBLib has it, and an FBLib that runs a routine by its name, or (False) one
    from before it could."""
    write(project / "include" / "custom" / "auton.hpp", TEAM_HEADER)
    if not runs_by_name:
        write(project / "include" / "FBLib" / "Simulator.hpp", "namespace FBLIB::simulator {}\n")
    return project


def test_fblibs_routines_win_over_the_teams_header_where_fblib_runs_them_by_name(project):
    """With an FBLib that can run a routine by its name, the routines it registers are the
    project's everywhere (the lists, --routine, the maker's runs), as the workspace lists
    them. With one from before, the header's are, run through the switch as a LemLib
    project's are, which is how such a project ran before."""
    from vexsim.app.runspec import RunSpec, check

    listed = find_routines(with_team_header(project))
    assert listed.fblib and listed.named("Left side").name == "robot::leftSide"
    prepared = check(RunSpec(robot=str(ROBOT), program=str(project), routine="Left side"))
    assert prepared.steps is not None and prepared.steps.name == "Left side"
    listed = find_routines(with_team_header(project, runs_by_name=False))
    assert not listed.fblib
    assert [r.name for r in listed.routines] == ["robot::leftSide", "robot::spare"]
    prepared = check(RunSpec(robot=str(ROBOT), program=str(project), routine="robot::leftSide"))
    assert prepared.steps is None  # (the switch runs it)


def test_a_routine_of_an_older_fblib_says_what_it_needs_to_run_by_name(project, monkeypatch):
    """The team's layout on an FBLib from before December 2026: running one of its routines
    as the maker does (vexsim route run PROJECT ROUTINE, the maker's runs) or checking it
    says what it needs. A run crashed there, on a routine with no steps."""
    from vexsim.app.routes import run_routine
    from vexsim.app.runspec import RunError
    from vexsim.cli.common import EXIT_INVALID

    with_team_header(project, runs_by_name=False)
    monkeypatch.setattr("vexsim.app.runspec.build", lambda prepared, log=None: Path("host"))
    with pytest.raises(RunError, match="from before it could run a routine by its name"):
        run_routine(project, "robot::leftSide", robot=str(ROBOT))
    assert [i.message for i in check_routine(project, "Left side").errors] == [OLDER_FBLIB]
    assert main(["route", "check", str(project), "Left side"]) == EXIT_INVALID
    # (and where it has no header, as the template has it, a run says so before it builds)
    (project / "include" / "custom" / "auton.hpp").unlink()
    with pytest.raises(RunError, match="from before it could run a routine by its name"):
        run_routine(project, "Left side", robot=str(ROBOT))


def test_the_autonomous_check_finds_a_routine_by_the_name_its_log_has(project):
    """A real run's log names its routine (vexsim's logger): an FBLib routine's may be the name
    its selector lists it under or its function's, either found without its namespace."""
    from vexsim.calibration.auton import AutonError, routine_for

    assert routine_for(project, "Left side") == "robot::leftSide"
    assert routine_for(project, "leftSide") == "robot::leftSide"
    with pytest.raises(AutonError, match="its routines: Left side, robot::spare"):
        routine_for(project, "Right side")


def test_the_routines_command_says_when_fblib_cant_run_them_by_name(project, capsys):
    with_team_header(project, runs_by_name=False)
    assert main(["routines", str(project)]) == 0
    out = capsys.readouterr().out
    assert "Routines in" in out and "robot::leftSide" in out  # (the header's, the switch's)
    assert f"note: {OLDER_FBLIB}" in out


def test_a_routine_registered_in_its_own_file_is_found_by_that_name(project):
    write(
        project / AUTON_FILE,
        AUTONS.replace(
            "}  // namespace robot", 'FBLIB_AUTON("Spare one", spare);\n\n}  // namespace robot'
        ),
    )
    found = find_fblib_routines(project)
    spare = found.named("Spare one")
    assert spare is not None and spare.name == "robot::spare" and spare.registration.own


# --- a routine read into the route model ---------------------------------------------------


def test_each_top_level_statement_is_a_step(project):
    read = read_routine(project, "Left side")
    route = read.route
    assert route.name == "Left side" and route.start == (57.0, 6.75, 90.0)
    kinds = [step.kind for step in route.steps]
    assert kinds == [
        "moveToPoint", "turnToHeading", "call", "wait", "call", "code", "moveThrough",
        "swingToHeading", "moveToPoint", "wait", "wait_until_done",
    ]  # fmt: skip
    move, turn, lift, pause, claw, block, through, swing, coded, hold, done = route.steps
    assert move.target == (35.0, 14.0) and move.timeout == 2000
    assert move.options == (("forwards", False),) and move.is_async is False
    assert move.comment == "Out to the first pin"
    assert turn.options == (("direction", "CCW"), ("maxSpeed", 90.0))
    assert lift.function == "lift" and lift.args == (("height", "HIGH"),)
    assert pause.target == (300,)
    assert claw.args == (("degrees", 150.0),)
    assert block.text == "if (true) {\n        helper(1.0f);\n    }"  # word for word
    assert through.target == (40.0, 29.0, 38.0, 38.0) and through.points == [(40, 29), (38, 38)]
    assert dict(through.options) == {"bBar": 4.0, "endHeading": 0.0}
    assert swing.side == "left" and swing.target == (90.0,)
    assert coded.target == (Code("BACK_X"), 12.0)  # an argument that's code: kept as text
    assert hold.kind == "wait" and hold.target == (250,)  # its // vexsim: pause(ms) says so
    assert label(move) == "moveToPoint (35, 14) timeout 2000 forwards false"
    assert step_target(move).x == 35 and step_target(coded).x is None  # (code: not drawn)


HELPER_START = """\
void startRight() {
    chassis.setBrakeMode(2);
    chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});
    chassis.moveToPoint(-50.0f, 6.75f, 500);
}

void rightSide() {
    startRight();
    chassis.moveToPoint(-35.0f, 14.0f, 2000);
}
FBLIB_AUTON("Right side", rightSide);

void lateStart() {
    chassis.moveToPoint(0.0f, 0.0f, 500);
    startRight();
}

void movedFirst() {
    moveFirst();
}

void moveFirst() {
    chassis.moveToPoint(0.0f, 0.0f, 500);
    chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});
}

}  // namespace robot
"""


def with_helper_start(project: Path) -> Path:
    """The project with routines that start in a function they call: the team's routines
    all call a shared opening first (leftGeneralStart()), whose setPose is their start."""
    write(project / AUTON_FILE, AUTONS.replace("}  // namespace robot\n", HELPER_START))
    return project


def test_a_start_set_by_a_function_it_calls_first_is_its_start_read_only(project):
    """The maker draws such a routine from that start, where vexsim routines and a run start
    it (one rule: bridge/routines.py's), and says where it's set; it doesn't write a start
    into the routine, where the function's setPose would override it when it runs."""
    read = read_routine(with_helper_start(project), "Right side")
    assert read.start is None and read.start_from == "startRight"
    assert read.route.start == (-57.0, 6.75, 270.0)
    assert [step.kind for step in read.route.steps] == ["call", "moveToPoint"]
    listed = find_routines(project)
    for name in ("Right side", "robot::lateStart", "robot::movedFirst"):  # each started by a call
        start = read_routine(project, name).route.start  # the maker's is the run's
        assert start == listed.named(name).start == (-57.0, 6.75, 270.0), name
    refused = (
        Change("set", "start[0]", -50),
        Change("set", "start", [-50, 6.75, 270]),
        Change("remove", "start"),
    )
    for change in refused:
        with pytest.raises(PatchError, match=r"set in startRight\(\), which it calls first"):
            edit(project, [change], routine="Right side")
    # a mirrored copy calls the same function: its start is left as it is, saying why
    made, notes = cppedit.mirror_routine(project, saved(project), "Right side", "x")
    copy = made.text[made.text.index("void rightSideMirrored()") :]
    assert "setPose" not in copy[: copy.index("\n}")]
    assert "its start is set in startRight(), which isn't mirrored: change it there" in notes


def test_a_routine_that_cant_be_run_by_name_says_so(project):
    write(project / AUTON_FILE, AUTONS.replace("void spare()", "static void spare()"))
    write(project / "src" / "main.cpp", MAIN.replace("robot::leftSide", "robot::spare"))
    checked = check_routine(project, "robot::spare")
    assert any("only its own file can call it" in i.message for i in checked.errors)


# --- edits ---------------------------------------------------------------------------------


def test_a_number_changes_alone_in_its_literals_style(project):
    before = saved(project)
    after = edit(project, [Change("set", "steps[0].moveToPoint[0]", 40)])
    assert only_changed(before, after) == "40"  # 35.0f -> 40.0f
    assert "chassis.moveToPoint(40.0f, 14.0f, 2000, {.forwards = false});" in after
    after = edit(project, [Change("set", "start", [60, 6.75, 270])])
    assert "chassis.setPose({60.0f, 6.75f, vexToStdRad(270.0f)});" in after
    after = edit(project, [Change("set", "steps[0].timeout", 1500.0)])
    assert "chassis.moveToPoint(35.0f, 14.0f, 1500, {.forwards = false});" in after


def test_a_crlf_file_keeps_every_other_byte(project):
    crlf = AUTONS.replace("\n", "\r\n")
    write(project / AUTON_FILE, crlf)
    after = edit(
        project, [Change("set", "steps[1].maxSpeed", 60), Change("add", "steps", {"wait": 100})]
    )
    assert "\r\n" in after and "\n" not in after.replace("\r\n", "")
    assert (
        after.replace(".maxSpeed = 60.0f", ".maxSpeed = 90.0f").replace(
            "    chassis.waitUntilSettled();\r\n    wait(100);\r\n",
            "    chassis.waitUntilSettled();\r\n",
        )
        == crlf
    )


def test_designated_initializers_keep_their_structs_order(project):
    after = edit(project, [Change("set", "steps[0].maxSpeed", 80)])
    assert "{.forwards = false, .maxSpeed = 80.0f}" in after
    after = edit(project, [Change("set", "steps[1].targetTolerance", 1)], text=after)
    assert "{.direction = TurnDirection::CCW, .maxSpeed = 90.0f, .targetTolerance = 1.0f}" in after
    after = edit(project, [Change("set", "steps[1].direction", "cw")], text=after)
    assert ".direction = TurnDirection::CW," in after
    # a field set to its default goes, and so do braces left empty with nothing after them
    after = edit(
        project,
        [Change("set", "steps[0].forwards", True), Change("set", "steps[0].maxSpeed", 127)],
        text=after,
    )
    assert "chassis.moveToPoint(35.0f, 14.0f, 2000);" in after
    # async needs the struct before it
    after = edit(project, [Change("set", "steps[0].async", True)], text=after)
    assert "chassis.moveToPoint(35.0f, 14.0f, 2000, {}, true);" in after
    after = edit(project, [Change("set", "steps[0].async", False)], text=after)
    assert "chassis.moveToPoint(35.0f, 14.0f, 2000);" in after
    # a later struct's field (moveThrough's PathParams)
    after = edit(project, [Change("set", "steps[6].spacing", 1)], text=after)
    assert (
        "{.bBar = 4.0f},\n                        {.endHeading = 0.0f, .spacing = 1.0f});" in after
    )


def test_comments_go_with_their_statement(project):
    after = edit(project, [Change("move", "steps[0]", 2)])
    body = after[after.index("void leftSide") :]
    assert (
        body.index("lift(Height::HIGH);")
        < body.index("// Out to the first pin")
        < body.index("chassis.moveToPoint(35.0f")
    )
    assert "// around" in body  # (a trailing comment stays on its line)
    after = edit(project, [Change("remove", "steps[0]")])
    assert "Out to the first pin" not in after and "chassis.moveToPoint(35.0f" not in after


def test_a_new_step_takes_its_neighbours_style_and_indentation(project):
    after = edit(
        project,
        [
            Change("insert", "steps[0]", {"moveToPoint": [24, 0], "timeout": 1500, "maxSpeed": 80}),
            Change("add", "steps", {"call": "openClaw", "args": {"degrees": 150, "velocity": 60}}),
            Change("add", "steps", {"swingToHeading": 45, "side": "right", "timeout": 700}),
            Change("add", "steps", {"wait_until": 12}),
            Change("add", "steps", {"wait": 50}),
            Change("add", "steps", {"code": "chassis.setBrakeMode(1);"}),
        ],
    )
    assert (
        "    chassis.moveToPoint(24.0f, 0.0f, 1500, {.maxSpeed = 80.0f});\n    // Out to" in after
    )
    tail = after[after.index("chassis.waitUntilSettled();") :]
    assert tail.startswith(
        "chassis.waitUntilSettled();\n"
        "    openClaw(150.0f, 60);\n"
        "    chassis.swingToHeading(45.0f, SwingSide::Right, 700);\n"
        "    chassis.waitUntilDist(12.0f);\n"
        "    wait(50);\n"  # (FBLib's: the file's own names have no wait)
        "    chassis.setBrakeMode(1);\n}"
    )


def test_a_call_needs_every_argument_before_the_last_one_given(project):
    with pytest.raises(PatchError, match="needs degrees"):
        edit(project, [Change("add", "steps", {"call": "openClaw", "args": {"velocity": 60}})])
    after = edit(project, [Change("set", "steps[4].args.velocity", 90)])
    assert "openClaw(150.0f, 90);" in after
    after = edit(project, [Change("remove", "steps[4].args.velocity")], text=after)
    assert "openClaw(150.0f);" in after
    after = edit(project, [Change("set", "steps[2].args.height", "LOW")])
    assert "lift(Height::LOW);" in after


def test_an_edit_that_doesnt_read_back_is_refused_with_why(project):
    with pytest.raises(PatchError, match="has no forwards"):
        edit(project, [Change("set", "steps[1].forwards", False)])
    with pytest.raises(PatchError, match="not one"):
        edit(project, [Change("set", "steps[5].code", "helper(1); helper(2);")])
    with pytest.raises(PatchError, match="isn't in the routine"):
        edit(project, [Change("remove", "steps[40]")])
    with pytest.raises(PatchError, match="can't call"):
        edit(project, [Change("add", "steps", {"call": "nowhere"})])


def test_a_new_routine_goes_beside_the_others_with_its_registration(project):
    text = saved(project)
    made = cppedit.new_routine(project, AUTON_FILE, text, "Right 2 pin", start=(-57, 6.75, 270))
    assert made.name == "right2Pin" and made.note is None
    assert (
        "\nvoid right2Pin() {\n    chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});\n}\n"
        'FBLIB_AUTON("Right 2 pin", right2Pin);\n' in made.text
    )
    assert made.text.index("void right2Pin") > made.text.index("void leftSide")
    assert made.text.index("void right2Pin") < made.text.index("}  // namespace robot")
    read = read_routine(project, "Right 2 pin", made.text, file=AUTON_FILE)
    assert read.route.start == (-57.0, 6.75, 270.0) and read.routine.registered
    renamed = edit(
        project, [Change("set", "name", "Right two")], routine="Right 2 pin", text=made.text
    )
    assert 'FBLIB_AUTON("Right two", rightTwo);' in renamed and "void rightTwo()" in renamed
    gone = cppedit.delete_routine(project, renamed, "Right two", file=AUTON_FILE)
    assert gone == text


def test_a_routine_registered_elsewhere_is_renamed_there(project):
    with pytest.raises(PatchError, match="src/main.cpp"):
        edit(project, [Change("set", "name", "Left one")])


# --- an FBLib that plans, pursues, settles and swings to a point -------------------------------


GAINED = """\
    MotionResult swingToPoint(float x, float y, SwingSide side, float timeout = 0,
                              const TurnToPointParams& params = {}, bool async = false);
    MotionResult movePlanned(const std::vector<Pose>& points, float timeout = 0,
                             const PlanParams& params = {}, const PathParams& path = {},
                             bool async = false);
    MotionResult movePlannedArc(float radius, float degrees, float timeout = 0,
                                const PlanParams& params = {}, bool async = false);
    MotionResult movePlannedDistance(float target, float timeout = 0,
                                     const PlanParams& params = {}, bool async = false);
    MotionResult settleAt(float x, float y, float timeout = 0, const SettleParams& params = {},
                          bool async = false);
    void waitUntilTurned(float degrees);
"""
GAINED_STRUCTS = """\
struct TurnToPointParams {
    TurnDirection direction{TurnDirection::SHORTEST};
    float offset{0.0f};            // clockwise offset in VEX degrees
    float earlyExitRange{0.0f};    // VEX degrees: end as soon as within this range
};

struct PlanParams {
    bool forwards{true};           // false drives it backwards
    float maxVelocity{0.0f};       // in/s (0 = the drive model's)
    float maxLateralAccel{0.0f};   // in/s\u00b2 sideways in a bend. 0 = the robot's
    bool settle{true};             // come to rest on the target
};

struct SettleParams {
    float targetTolerance{0.5f};   // inches
    float heading{std::numeric_limits<float>::quiet_NaN()};  // VEX degrees to end facing
};
"""
CHASSIS_CONFIG = """\
struct DriveModel {
    float kS{0.0f};
};

struct ChassisConfig {
    float stallTimeoutMs{1000.0f};
    // How hard the robot may go round a bend
    float maxLateralAccel{0.0f};
    DriveModel driveModel{};
};

class Chassis {
"""
GAINED_ROUTINE = """\
void gained() {
    chassis.setPose({-48.0f, -48.0f, vexToStdRad(0.0f)});
    chassis.swingToPoint(0.0f, 24.0f, SwingSide::Left, 1000, {.offset = 90.0f});
    chassis.movePlannedArc(18.0f, 90.0f, 2000, {.forwards = false});
    chassis.waitUntilTurned(45.0f);
    chassis.movePlanned({{-30.0f, 0.0f}, {-24.0f, 24.0f}, {-24.0f, 24.25f}}, 4000, {},
                        {.endHeading = 90.0f, .smooth = true});
    chassis.movePlannedDistance(-12.0f, 1500);
    chassis.settleAt(-24.0f, 12.0f, 900, {.heading = 90.0f});
}

}  // namespace robot
"""


def newer(project: Path) -> Path:
    """The project with an FBLib that has the motions it gained in December 2026, a wait for a
    turn and a drive model, and a routine of them."""
    chassis = CHASSIS.replace("    MotionResult lastResult", GAINED + "    MotionResult lastResult")
    write(
        project / "include" / "FBLib" / "Chassis.hpp",
        chassis.replace("class Chassis {\n", CHASSIS_CONFIG),
    )
    write(
        project / "include" / "FBLib" / "Movement_Control" / "Motions.hpp",
        MOTIONS.replace("struct PathParams {", GAINED_STRUCTS + "\nstruct PathParams {").replace(
            "between the path's poses\n",
            "between the path's poses\n    bool smooth{false};      // a rounder path\n",
        ),
    )
    write(project / AUTON_FILE, AUTONS.replace("}  // namespace robot\n", GAINED_ROUTINE))
    return project


def test_the_motions_fblib_gained_are_read_from_its_headers(project):
    older = read_api(project)
    assert not older.wait_turned and not older.drive_model and "settleAt" not in older.methods
    api = read_api(newer(project))
    drawn = {name: (m.shape, m.motion_kind) for name, m in api.methods.items()}
    assert drawn["swingToPoint"] == ("point", "swing") and drawn["settleAt"] == ("point", "settle")
    assert drawn["movePlannedArc"] == ("arc", "move") and drawn["movePlanned"] == ("path", "move")
    assert drawn["movePlannedDistance"] == ("distance", "move")
    assert api.wait_turned and api.drive_model
    assert api.data()["wait_turned"] and api.data()["drive_model"]


def test_a_routine_of_them_reads_and_changes_in_place(project):
    newer(project)
    read = read_routine(project, "robot::gained")
    swing, arc, turned, path, back, settle = read.route.steps
    assert (swing.kind, swing.target, swing.side) == ("swingToPoint", (0.0, 24.0), "left")
    assert arc.target == (18.0, 90.0)
    assert label(arc) == "movePlannedArc 90\u00b0, radius 18 in timeout 2000 forwards false"
    assert (turned.kind, turned.target, label(turned)) == (
        "wait_until_turned", (45.0,), "wait_until_turned 45\u00b0",
    )  # fmt: skip
    assert dict(path.options) == {"endHeading": 90.0, "smooth": True}
    # what each aims for: a swing faces its point (so far clockwise of it), settling has a heading
    aims = step_target(swing)
    assert aims.facing and (aims.x, aims.y, aims.theta) == (0, 24, 90)
    assert (step_target(settle).x, step_target(settle).theta) == (-24, 90)
    assert step_target(arc).x is None and step_target(back).x is None  # (from wherever it is)

    after = edit(
        project,
        [
            Change("set", "steps[0].swingToPoint[1]", 30),
            Change("set", "steps[0].side", "right"),
            Change("set", "steps[0].earlyExitRange", 10),
            Change("set", "steps[1].movePlannedArc", [24, -45]),
            Change("set", "steps[1].maxVelocity", 40),
            Change("set", "steps[2].wait_until_turned", 60),
            Change("set", "steps[3].movePlanned[1]", [-20, 20]),
            Change("set", "steps[3].settle", False),
            Change("set", "steps[4].movePlannedDistance", 8),
            Change("remove", "steps[5].heading"),
            Change("add", "steps", {"settleAt": [-24, 12], "timeout": 800, "heading": 180}),
            Change("add", "steps", {"movePlannedArc": [18, 90], "timeout": 2100}),
            Change("add", "steps", {"wait_until_turned": 45}),
        ],
        routine="robot::gained",
    )
    body = after[after.index("void gained") :]
    assert body.startswith(
        "void gained() {\n"
        "    chassis.setPose({-48.0f, -48.0f, vexToStdRad(0.0f)});\n"
        "    chassis.swingToPoint(0.0f, 30.0f, SwingSide::Right, 1000, "
        "{.offset = 90.0f, .earlyExitRange = 10.0f});\n"
        "    chassis.movePlannedArc(24.0f, -45.0f, 2000, {.forwards = false, "
        ".maxVelocity = 40.0f});\n"
        "    chassis.waitUntilTurned(60.0f);\n"
        "    chassis.movePlanned({{-30.0f, 0.0f}, {-20.0f, 20.0f}, {-24.0f, 24.25f}}, 4000, "
        "{.settle = false},\n"
        "                        {.endHeading = 90.0f, .smooth = true});\n"
        "    chassis.movePlannedDistance(8.0f, 1500);\n"
        "    chassis.settleAt(-24.0f, 12.0f, 900);\n"
        "    chassis.settleAt(-24.0f, 12.0f, 800, {.heading = 180.0f});\n"
        "    chassis.movePlannedArc(18.0f, 90.0f, 2100);\n"
        "    chassis.waitUntilTurned(45.0f);\n}\n"
    ), body


def test_a_routine_of_them_is_mirrored(project):
    newer(project)
    made, notes = cppedit.mirror_routine(project, saved(project), "robot::gained", "x")
    body = made.text[made.text.index("void robotGainedMirrored") :]
    assert notes == []
    for line in (
        "chassis.swingToPoint(0.0f, 24.0f, SwingSide::Right, 1000, {.offset = 270.0f});",
        "chassis.movePlannedArc(18.0f, -90.0f, 2000, {.forwards = false});",
        "chassis.waitUntilTurned(45.0f);",  # (either way)
        "chassis.movePlanned({{30.0f, 0.0f}, {24.0f, 24.0f}, {24.0f, 24.25f}}, 4000, {},",
        "{.endHeading = 270.0f, .smooth = true});",
        "chassis.movePlannedDistance(-12.0f, 1500);",
        "chassis.settleAt(24.0f, 12.0f, 900, {.heading = 270.0f});",
    ):
        assert line in body, line


LEFT_AS_CODE = """\
void gained() {
    chassis.setPose({-48.0f, -48.0f, vexToStdRad(0.0f)});
    chassis.settleAt(-24.0f, 12.0f, 900, {.heading = EAST});
    chassis.swingToPoint(FAR, 24.0f, SwingSide::Left, 1000,
                         {.direction = TurnDirection::CW, .offset = AWAY});
    chassis.movePlanned({{-30.0f, 0.0f}}, 4000, {.maxVelocity = SLOW}, SHAPE);
    chassis.movePlannedArc(18.0f, 90.0f, 2000, FAST);
    chassis.movePlannedDistance(FAR, 1500);
    if (chassis.lastResult().distanceError > 1) chassis.settleAt(-24.0f, 12.0f);
    if (scored) lift(Height::LOW);
}

}  // namespace robot
"""


def test_a_call_of_the_teams_turn_is_planned_and_mirrored_as_its_comment_says(project):
    """What one of FBLib's params structs, passed on in the call, says of it counts: its back to
    the point (``.offset``, or ``.forwards = false``); and which way round, a mirror leaves."""
    from vexsim.app.routeplan import poses_before

    text = saved(project)
    helpers = (
        "// vexsim: turn_to_point(x, y)\n"
        "void look(float x, float y, FBLIB::TurnToPointParams params = {}) {}\n"
        "// vexsim: turn_to_heading(theta)\nvoid face(float theta) {}\n"
        "// vexsim: point(x, y)\n"
        "void go(float x, float y, FBLIB::MoveToPointParams params = {}) {}\n"
        "void turned() {\n"
        "    chassis.setPose({0.0f, 0.0f, FBLIB::vexToStdRad(0.0f)});\n"
        "    look(10, 0);\n"
        "    look(10, 0, {.offset = 180.0f});\n"
        "    go(0, -10, {.forwards = false, .maxSpeed = 60});\n"
        "    face(45);\n"
        "    look(10, -10, {.direction = FBLIB::TurnDirection::CW, .offset = 30});\n"
        "    look(10, -10, {.offset = AWAY});\n"
        '}\nFBLIB_AUTON("Turned", turned);\n'
    )
    made = text + helpers
    read = read_routine(project, "Turned", made, file=AUTON_FILE)
    ends = poses_before(read.route, functions_of(read))[1:]
    assert ends[0] == pytest.approx((0, 0, 90)) and ends[1] == pytest.approx((0, 0, 270))
    assert ends[2] == pytest.approx((0, -10, 0)) and ends[3] == pytest.approx((0, -10, 45))
    assert ends[4] == pytest.approx((0, -10, 120))
    mirrored, notes = cppedit.mirror_routine(project, made, "Turned", "x", file=AUTON_FILE)
    assert "look(-10, 0, {.offset = 180.0f});" in mirrored.text and "face(315);" in mirrored.text
    assert "step 5: its direction and offset are written as code: change them by hand" in notes
    assert "step 6: its offset is written as code: change it by hand" in notes
    assert not any(note.startswith(("step 2", "step 3")) for note in notes)


def test_a_mirror_says_what_it_left_as_it_was(project):
    """What it would change but that's written as code: a heading, an offset, a direction, a side
    or a target, or a params struct with one of them in it. Not a distance, or speeds."""
    newer(project)
    text = saved(project).replace(GAINED_ROUTINE, LEFT_AS_CODE)
    made, notes = cppedit.mirror_routine(project, text, "robot::gained", "x", file=AUTON_FILE)
    assert notes == [
        "step 1: its heading is written as code: change it by hand",
        "step 2: its target and offset are written as code: change them by hand",
        "step 3: its path is written as code: change it by hand",
        "step 6: its code drives the chassis: change it by hand",
    ]
    body = made.text[made.text.index("void robotGainedMirrored") :]
    for line in (
        "chassis.settleAt(24.0f, 12.0f, 900, {.heading = EAST});",
        "chassis.swingToPoint(FAR, 24.0f, SwingSide::Right, 1000,",  # (all it could)
        "{.direction = TurnDirection::CCW, .offset = AWAY});",
        "chassis.movePlanned({{30.0f, 0.0f}}, 4000, {.maxVelocity = SLOW}, SHAPE);",
        "chassis.movePlannedArc(18.0f, -90.0f, 2000, FAST);",
    ):
        assert line in body, line


COMMAS = """\
void gained() {
    chassis.movePlanned(
        {
            {-30.0f, 0.0f},  // past the goal
            {-24.0f, 24.0f},
        },
        4000,
        {
            .forwards = false,
            .maxVelocity = 40.0f,
        },
        {.endHeading = 90.0f,});
}

}  // namespace robot
"""


def test_a_list_that_ends_in_a_comma_reads_changes_and_mirrors(project):
    """As one with a line to each of its fields often does. Its struct was code to the maker,
    which drew the step by FBLib's defaults and mirrored it facing the way it was."""
    newer(project)
    text = saved(project).replace(GAINED_ROUTINE, COMMAS)
    [step] = read_routine(project, "robot::gained", text, file=AUTON_FILE).route.steps
    assert step.points == [(-30, 0), (-24, 24)]
    assert dict(step.options) == {"forwards": False, "maxVelocity": 40.0, "endHeading": 90.0}
    changes = [
        Change("set", "steps[0].movePlanned[1][0]", -20),
        Change("set", "steps[0].settle", False),
        Change("remove", "steps[0].maxVelocity"),
        Change("set", "steps[0].smooth", True),
    ]
    after = edit(project, changes, routine="robot::gained", text=text)
    assert "            {-20.0f, 24.0f},\n        },\n        4000,\n" in after
    assert "            .forwards = false,\n            .settle = false,\n        },\n" in after
    assert "        {.endHeading = 90.0f, .smooth = true,});" in after
    with pytest.raises(PatchError, match="goes through 2 points"):
        edit(project, [Change("set", "steps[0].movePlanned[2]", [0, 0])], "robot::gained", text)
    # mirrored, each number is changed where it is: the lines and the comments are as they were
    made, notes = cppedit.mirror_routine(project, text, "robot::gained", "x", file=AUTON_FILE)
    assert notes == ["its start is as it was: no setPose of numbers starts it"]
    body = COMMAS[COMMAS.index("(\n") : COMMAS.index("}\n\n}")]
    for number, mirrored in (("{-30.0f", "{30.0f"), ("{-24.0f", "{24.0f"), ("= 90.0f", "= 270.0f")):
        body = body.replace(number, mirrored)
    assert f"void robotGainedMirrored() {{\n    chassis.movePlanned{body}" in made.text


def test_a_point_written_as_code_is_refused_with_why(project):
    newer(project)
    path = "chassis.movePlanned({Pose{-30.0f, 0.0f}, {-24.0f, 24.0f}}, 4000);"
    text = saved(project).replace("chassis.movePlannedDistance(-12.0f, 1500);", path)
    with pytest.raises(PatchError, match="that point is written as code: set them all"):
        edit(project, [Change("set", "steps[4].movePlanned[0]", [0, 0])], "robot::gained", text)


def test_the_points_of_a_path_that_fblib_leaves_out_are_said(project):
    newer(project)
    said = [(i.location, i.message) for i in check_routine(project, "robot::gained").issues]
    assert said == [
        (
            "steps[3].movePlanned[1]",
            "0.2 in from point 3 (less than 0.5), so point 3 stands for both",
        )
    ]


def test_an_older_fblib_has_none_of_it_offered(project):
    """Its headers don't have them, so a routine of its project can't be given them, and a
    call of one that's typed is code, for the compiler to refuse."""
    refused = {"wait_until_turned": 45}, {"movePlannedArc": [18, 90]}, {"settleAt": [0, 0]}
    for value in refused:
        with pytest.raises(PatchError, match="a step says what it does, one of") as said:
            edit(project, [Change("add", "steps", value)])
        assert "wait_until," in str(said.value) and "wait_until_turned" not in str(said.value)
    typed = saved(project).replace("wait(300);", "chassis.waitUntilTurned(45.0f);")
    read = read_routine(project, "Left side", typed, file=AUTON_FILE)
    assert read.route.steps[3].kind == "code"
    # its paths go through every point, so none is said to be left out
    near = saved(project).replace("{40.0f, 29.0f}", "{38.0f, 38.25f}")
    assert check_routine(project, "Left side", near, file=AUTON_FILE).issues == []


# --- the commands --------------------------------------------------------------------------


def test_the_commands_list_and_check_its_routines(project, capsys):
    assert main(["routines", str(project)]) == 0
    out = capsys.readouterr().out
    assert "Left side" in out and "robot::leftSide() in src/robot/autons.cpp" in out
    assert "robot::spare" in out
    assert main(["route", "check", str(project), "Left side"]) == 0
    out = capsys.readouterr().out
    assert "11 step(s)" in out and "code: if (true) { helper(1.0f); }" in out


def test_vexsim_route_convert_writes_a_route_as_a_routine(project, capsys):
    robot = Path(__file__).resolve().parent.parent / "examples" / "robots" / "traction_6m.yaml"
    write(project / "robot.yaml", robot.read_text(encoding="utf-8"))
    write(
        project / "routes" / "two.yaml",
        textwrap.dedent(
            """\
            version: 1
            name: Two pins
            library: fblib
            robot: ../robot.yaml
            start: [57, 6.75, 90]
            functions: [include/robot/mechanisms.hpp]
            steps:
              - {move_to_point: [35, 14], timeout: 2000, forwards: false, max_speed: 60}
              - {turn_to_heading: 240, timeout: 800, direction: ccw, tolerance: 3}
              - {call: robot::openClaw, args: {degrees: 150}}
              - {wait: 300}
              - {move_through: [[40, 29], [38, 38]], timeout: 2500, end_heading: 0}
              - wait_until_done
            """
        ),
    )
    assert main(["route", "convert", str(project / "routes" / "two.yaml")]) == 0, (
        capsys.readouterr().out
    )
    out = capsys.readouterr().out
    assert "as the routine twoPins(), registered as 'Two pins'" in out
    assert "is left as it was: delete it once the routine runs as the route did" in out
    assert (project / "routes" / "two.yaml").is_file()
    text = saved(project)
    body = text[text.index("void twoPins()") :]
    assert "chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});" in body
    assert (
        "chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false, .maxSpeed = 60.0f});" in body
    )
    assert "TurnDirection::CCW, .targetTolerance = 3.0f" in body
    assert "FBLIB::wait(300);" not in body and "wait(300);" in body
    assert 'FBLIB_AUTON("Two pins", twoPins);' in body


def test_a_mirrored_routine_is_a_copy_for_the_other_side(project):
    text = saved(project)
    made, notes = cppedit.mirror_routine(project, text, "Left side", "x", file=AUTON_FILE)
    assert made.display == "Left side (mirrored)" and made.name == "leftSideMirrored"
    body = made.text[made.text.index("void leftSideMirrored") :]
    assert "chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});" in body
    moved = "chassis.moveToPoint(-35.0f, 14.0f, 2000, {.forwards = false});"
    assert f"// Out to the first pin\n    {moved}" in body
    assert (
        "chassis.turnToHeading(120.0f, 800, {.direction = TurnDirection::CW, .maxSpeed = 90.0f});"
        in body
    )
    assert "{{-40.0f, 29.0f}, {-38.0f, 38.0f}}, 2500, {.bBar = 4.0f}," in body
    assert "{.endHeading = 0.0f});" in body
    assert "chassis.swingToHeading(270.0f, SwingSide::Right, 1000);" in body
    assert "chassis.moveToPoint(BACK_X, 12.0f, 1000);" in body  # (code: as it was)
    assert any("step 9: its target is written as code" in note for note in notes)
    assert made.text.startswith(text[: text.index("void spare")])  # the original as it was


def test_the_app_lists_an_fblib_projects_routines(project, monkeypatch, tmp_path):
    """The run bar's Routine list: the routines it registers, then its auton file's others,
    from the file that defines them."""
    pytest.importorskip("fastapi")
    from fastapi.testclient import TestClient

    from tests.test_ui import TOKEN
    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "runs"))
    app = create_app(
        project, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as client:
        client.headers["authorization"] = f"Bearer {TOKEN}"
        listed = client.get("/api/routines", params={"project": "."})
    assert listed.status_code == 200, listed.text
    data = listed.json()
    assert data["found"] and data["header"] == AUTON_FILE
    assert [r["name"] for r in data["routines"]] == ["robot::leftSide", "robot::spare"]
    assert data["routines"][0]["start"] == [57.0, 6.75, 0.0]


# --- moveRAMSETE's list of poses, and what's read again ----------------------------------------


def with_ramsete(project: Path) -> None:
    """The stand-in with FBLib's moveRAMSETE, which follows a list of poses (x, y and theta)."""
    header = project / "include" / "FBLib" / "Chassis.hpp"
    write(header, CHASSIS.replace(
        "    MotionResult lastResult() const;\n",
        "    MotionResult moveRAMSETE(const std::vector<Pose>& path, float timeout = 0,\n"
        "                             const RAMSETEParams& params = {}, bool async = false);\n"
        "    MotionResult lastResult() const;\n",
    ))  # fmt: skip


def test_a_list_of_poses_is_added_and_each_of_its_numbers_set(project):
    with_ramsete(project)
    line = {"moveRAMSETE": [[57, 6.8, 1.5708], [57, 30.8, 1.5708]], "timeout": 2900}
    text = edit(project, [Change("insert", "steps[0]", line)])
    poses = "chassis.moveRAMSETE({{57.0f, 6.8f, 1.5708f}, {57.0f, 30.8f, 1.5708f}}, 2900);"
    assert poses in text
    step = read_routine(project, "Left side", text, file=AUTON_FILE).route.steps[0]
    assert step.target == (57, 6.8, 1.5708, 57, 30.8, 1.5708)
    assert label(step) == "moveRAMSETE 2 poses, to (57, 30.8) timeout 2900"
    turned = edit(project, [Change("set", "steps[0].moveRAMSETE[1][2]", 0.5)], text=text)
    assert only_changed(text, turned) == "0.5"
    # a pose without its theta has the 0 that FBLib's Pose gives it, so the others stay in step
    short = text.replace("{57.0f, 6.8f, 1.5708f}", "{57.0f, 6.8f}")
    step = read_routine(project, "Left side", short, file=AUTON_FILE).route.steps[0]
    assert step.target == (57, 6.8, 0, 57, 30.8, 1.5708)
    set_ = edit(project, [Change("set", "steps[0].moveRAMSETE[0][2]", 1.5708)], text=short)
    assert set_ == text


def test_a_point_of_a_path_moves_with_the_comments_about_it(project):
    path = """\
    chassis.moveThrough({{40.0f, 29.0f},     // past the ladder
                         /* the turn */ {38.0f, 38.0f},
                         // and home
                         {24.0f, 48.0f}}, 2500, {.bBar = 4.0f},
"""
    one = "    chassis.moveThrough({{40.0f, 29.0f}, {38.0f, 38.0f}}, 2500, {.bBar = 4.0f},\n"
    text = saved(project).replace(one, path)
    assert text != saved(project)
    at = "steps[6].moveThrough"
    down = edit(project, [Change("move", f"{at}[0]", 1)], text=text)
    assert down == text.replace(
        path,
        """\
    chassis.moveThrough({/* the turn */ {38.0f, 38.0f},
                         {40.0f, 29.0f},     // past the ladder
                         // and home
                         {24.0f, 48.0f}}, 2500, {.bBar = 4.0f},
""",
    )
    assert edit(project, [Change("move", f"{at}[1]", 0)], text=down) == text  # and back
    last = edit(project, [Change("move", f"{at}[0]", 2)], text=text)
    assert last == text.replace(
        path,
        """\
    chassis.moveThrough({/* the turn */ {38.0f, 38.0f},
                         // and home
                         {24.0f, 48.0f},
                         {40.0f, 29.0f}     // past the ladder
                         }, 2500, {.bBar = 4.0f},
""",
    )
    # on one line, as any list of the page's own is
    swapped = edit(project, [Change("move", f"{at}[1]", 0)])
    assert swapped == saved(project).replace(
        "{{40.0f, 29.0f}, {38.0f, 38.0f}}", "{{38.0f, 38.0f}, {40.0f, 29.0f}}"
    )
    with pytest.raises(PatchError, match=r"can only move to a place in its path \(0 to 1\)"):
        edit(project, [Change("move", f"{at}[1]", 2)])
    code = saved(project).replace("{{40.0f, 29.0f}, {38.0f, 38.0f}}", "wayHome")
    with pytest.raises(PatchError, match="written as code"):
        edit(project, [Change("move", f"{at}[1]", 0)], text=code)


def test_a_pose_of_a_list_moves(project):
    with_ramsete(project)
    line = {"moveRAMSETE": [[57, 6.8, 1.5708], [57, 30.8, 1.5708], [40, 30, 3]], "timeout": 2900}
    text = edit(project, [Change("insert", "steps[0]", line)])
    moved = edit(project, [Change("move", "steps[0].moveRAMSETE[2]", 1)], text=text)
    step = read_routine(project, "Left side", moved, file=AUTON_FILE).route.steps[0]
    assert step.target == (57, 6.8, 1.5708, 40, 30, 3, 57, 30.8, 1.5708)


def test_a_routine_is_read_again_only_where_a_file_changed(project, monkeypatch):
    """The maker reads a routine after every edit of it: the project's other files are read
    once, and again as soon as one changes, comes or goes."""
    text = saved(project)
    read_routine(project, "Left side", text, file=AUTON_FILE)
    asked = []
    read_text = Path.read_text

    def noted(path: Path, *args, **kwargs) -> str:
        asked.append(path)
        return read_text(path, *args, **kwargs)

    monkeypatch.setattr(Path, "read_text", noted)
    assert edit(project, [Change("remove", "steps[0]")]) != text
    assert asked == []

    def named(text: str) -> set[str]:
        return {f.name for f in read_routine(project, "Left side", text, file=AUTON_FILE).functions}

    # a header with another function; then one that isn't there yet, once it is; then gone again
    mechanisms = project / "include" / "robot" / "mechanisms.hpp"
    write(mechanisms, MECHANISMS.replace("void hold(int ms);", "void hold(int ms);\nvoid spin();"))
    assert "robot::spin" in named(text)
    config = '#include "robot/config.hpp"\n'
    more = text.replace(config, config + '#include "robot/extra.hpp"\n')
    assert more != text and "robot::later" not in named(more)
    extra = project / "include" / "robot" / "extra.hpp"
    write(extra, "namespace robot { void later(int ms); }\n")
    assert "robot::later" in named(more)
    extra.unlink()
    assert "robot::later" not in named(more)

    # the chassis by another name, and a routine in a new file
    write(project / "include" / "robot" / "config.hpp", CONFIG.replace(" chassis;", " drive;"))
    write(project / "src" / "robot" / "more.cpp", 'void extra() {}\nFBLIB_AUTON("Extra", extra);\n')
    drive = text.replace("chassis.", "drive.")
    read = read_routine(project, "Left side", drive, file=AUTON_FILE)
    assert read.chassis == "drive" and read.route.steps[0].kind == "moveToPoint"
    assert find_fblib_routines(project).named("Extra").file == "src/robot/more.cpp"
    (project / "src" / "robot" / "more.cpp").unlink()
    assert find_fblib_routines(project).named("Extra") is None
