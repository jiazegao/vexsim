"""A small team's PROS project on LemLib, made for the tests that need one: a team's own
functions in its headers, its routines, a route, and vexsim's logger.

The repository's examples had one, team 1239E's 2026-27 code, until 12/10 (PLAN.md, 31.7). This
stands in for it, with its names: LemLib's example chassis (examples/pros_projects/lemlib_template,
on examples/robots/lemlib_example.yaml) and beside it

- ``include/custom/util_funcs.hpp``: the team's functions, as a route calls them. ``moveForward``
  has a ``// vexsim:`` comment (it drives along the heading), ``setEffector`` is overloaded, an
  enum's values are arguments, and ``rumble`` is declared and never defined;
- ``include/custom/auton.hpp`` and ``src/auton.cpp``: the routines, ``left40`` (which
  ``autonomous()`` runs, as a selector's first pick would) and ``right30``, each starting a log
  of itself with vexsim's logger, LemLib's pose in it;
- ``routes/left_start.yaml``: the start of ``left40`` as a route, on the game's field.

``team_workspace(folder)`` lays it out as the examples are (``robots/``, ``fields/`` and
``pros_projects/team``), so the route's ``../../../robots/...`` finds its robot and field;
``write_team_project(folder)`` writes the project alone, for a folder that has those already,
as the repository does. From the repository's top, for the browser tests::

    python -m tests.teamproject FOLDER             # FOLDER/robots, FOLDER/fields, FOLDER/pros_projects/team
    python -m tests.teamproject FOLDER --project   # the project alone, in FOLDER
"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / "examples" / "pros_projects" / "lemlib_template"
ROBOT = ROOT / "examples" / "robots" / "lemlib_example.yaml"
FIELD = ROOT / "examples" / "fields" / "v5rc_override.yaml"
NAME = "team"  # the project's folder in pros_projects/

MAIN = """\
// A small team's program, for vexsim's tests (tests/teamproject.py): LemLib's example chassis
// (examples/pros_projects/lemlib_template), with the team's functions and routines beside it.
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "custom/auton.hpp"
#include "custom/util_funcs.hpp"
#include "vexsim_log.hpp"

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup leftMotors({-5, 4, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({6, -9, 7}, pros::MotorGearset::blue);
pros::Imu imu(10);
pros::Rotation horizontalEnc(20);
pros::Rotation verticalEnc(-11);
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_275, -5.75);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_275, -2.5);

lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, 10, lemlib::Omniwheel::NEW_4, 360, 2);
lemlib::ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angularController(2, 0, 10, 3, 1, 100, 3, 500, 0);
lemlib::OdomSensors sensors(&vertical, nullptr, &horizontal, nullptr, &imu);
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors);

void initialize() {
    chassis.calibrate();
    // vexsim's logger logs every device; and LemLib's pose, which only the code knows
    vexsim_log::pose("lemlib", [] {
        lemlib::Pose p = chassis.getPose();
        return vexsim_log::Pose{p.x, p.y, p.theta};
    });
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    left40();  // the selector's pick on the robot: vexsim runs the routine a run picks instead
    vexsim_log::stop();  // saves the routine's log
}

void opcontrol() {
    while (true) {
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(leftY, rightX);
        pros::delay(10);
    }
}
"""

UTIL_FUNCS_HPP = """\
#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep

extern lemlib::Chassis chassis;

// Drives this far along the robot's heading (back if negative), as LemLib's move to a point.
// vexsim: drive(inches)
void moveForward(float inches, int timeout, float maxSpeed = 127, float minSpeed = 1, bool async = true);
void moveBackward(float inches, int timeout, float maxSpeed = 127, float minSpeed = 1, bool async = true);

// The intake (this robot has none: they keep the speed asked for)
void startFrontIntake(int velocity = 127);
void stopFrontIntake();

enum EFFECTOR_STAGES { IDLE_ANGLE, LOW_ANGLE, HIGH_ANGLE };
void setEffector(EFFECTOR_STAGES stage);
void setEffector(float angle);

void rumble();  // declared, never defined
"""

UTIL_FUNCS_CPP = """\
#include "main.h"
#include "custom/util_funcs.hpp"

#include <cmath>

static int frontIntakeVelocity = 0;
static float effectorAngle = 0;

void moveForward(float inches, int timeout, float maxSpeed, float minSpeed, bool async) {
    lemlib::Pose pose = chassis.getPose(true);  // theta in radians, clockwise from +y
    chassis.moveToPoint(pose.x + inches * std::sin(pose.theta), pose.y + inches * std::cos(pose.theta),
                        timeout, {.forwards = inches >= 0, .maxSpeed = maxSpeed, .minSpeed = minSpeed},
                        async);
}

void moveBackward(float inches, int timeout, float maxSpeed, float minSpeed, bool async) {
    moveForward(-inches, timeout, maxSpeed, minSpeed, async);
}

void startFrontIntake(int velocity) { frontIntakeVelocity = velocity; }
void stopFrontIntake() { frontIntakeVelocity = 0; }

void setEffector(EFFECTOR_STAGES stage) { effectorAngle = 45.0f * static_cast<int>(stage); }
void setEffector(float angle) { effectorAngle = angle; }
"""

AUTON_HPP = """\
#pragma once

// The team's routines: autonomous() runs one, as their selector picks it on the robot; vexsim
// lists these, and runs the one a run picks in its place.
void left40();
void right30();
"""

AUTON_CPP = """\
#include "main.h"
#include "custom/auton.hpp"
#include "custom/util_funcs.hpp"
#include "vexsim_log.hpp"

void left40() {
    vexsim_log::start("Left 40");  // the routine's log, named as the team names it
    chassis.setPose(60, 0, 90);
    moveForward(-10, 800, 127, 1);
    chassis.turnToHeading(270, 800, {.maxSpeed = 100});
    chassis.moveToPoint(14, 0, 1000, {.maxSpeed = 60});
    startFrontIntake();
    pros::delay(100);
    chassis.moveToPoint(36, 0, 1000, {.forwards = false, .minSpeed = 60, .earlyExitRange = 3}, false);
    stopFrontIntake();
}

void right30() {
    vexsim_log::start("Right 30");
    chassis.setPose(-60, 0, 270);
    moveForward(-10, 800, 127, 1);
    chassis.turnToHeading(90, 800, {.maxSpeed = 100});
    chassis.moveToPoint(-14, 0, 1000, {.maxSpeed = 60}, false);
}
"""

LEFT_START = """\
# The start of the team's left40() as a route (PLAN.md, phase 13): vexsim runs it in the
# project's own autonomous(), without changing the project. Numbers are LemLib's: inches,
# and theta in degrees clockwise from +y.
version: 1
name: Left start
robot: ../../../robots/lemlib_example.yaml   # relative to this file
field: ../../../fields/v5rc_override.yaml
start: [60, 0, 90]                           # chassis.setPose(60, 0, 90)
functions: [include/custom/util_funcs.hpp]
steps:
  - {call: moveForward, args: {inches: -10, timeout: 800, minSpeed: 1}}
  - {turn_to_heading: 270, timeout: 800, max_speed: 100}
  - {move_to_point: [14, 0], timeout: 1000, max_speed: 60}
  - {call: startFrontIntake}
  - {wait: 100}
  - {move_to_point: [36, 0], timeout: 1000, forwards: false, min_speed: 60, early_exit: 3, async: false}
"""

FILES = {
    "src/main.cpp": MAIN,
    "include/custom/util_funcs.hpp": UTIL_FUNCS_HPP,
    "src/custom/util_funcs.cpp": UTIL_FUNCS_CPP,
    "include/custom/auton.hpp": AUTON_HPP,
    "src/auton.cpp": AUTON_CPP,
    "routes/left_start.yaml": LEFT_START,
}


def write_team_project(project: Path) -> Path:
    """The team's project in ``project`` (a new or empty folder): LemLib's template, with the
    team's files and vexsim's logger. Its route looks for its robot and field three folders
    up, in robots/ and fields/."""
    from vexsim.bridge.logger import add_logger

    project = Path(project)
    if project.exists() and any(project.iterdir()):
        raise SystemExit(f"{project} isn't empty: give a new folder")
    shutil.copytree(TEMPLATE, project, dirs_exist_ok=True)
    pros = project / "project.pros"
    text = pros.read_text(encoding="utf-8").replace('"lemlib_template"', f'"{NAME}"')
    pros.write_text(text, encoding="utf-8", newline="\n")
    for path, text in FILES.items():
        (project / path).parent.mkdir(parents=True, exist_ok=True)
        (project / path).write_text(text, encoding="utf-8", newline="\n")
    add_logger(project)
    return project


def team_workspace(folder: Path) -> Path:
    """``folder`` laid out as the examples are: the robot and field the route names, in
    robots/ and fields/, and the project in pros_projects/team. Returns the project."""
    folder = Path(folder)
    for kind, source in (("robots", ROBOT), ("fields", FIELD)):
        (folder / kind).mkdir(parents=True, exist_ok=True)
        shutil.copy(source, folder / kind / source.name)
    return write_team_project(folder / "pros_projects" / NAME)


if __name__ == "__main__":
    given = [arg for arg in sys.argv[1:] if not arg.startswith("--")]
    if len(given) != 1:
        raise SystemExit("usage: python -m tests.teamproject FOLDER [--project]")
    made = write_team_project(given[0]) if "--project" in sys.argv else team_workspace(given[0])
    print(made)
