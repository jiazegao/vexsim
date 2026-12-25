import { spawnSync } from "node:child_process";
import { mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import type { Page, PlaywrightWorkerArgs } from "@playwright/test";
import { PORT, TOKEN } from "../playwright.config";

// What some tests make in the workspace (the repository, which the test server opened) and take
// away after: examples the repository no longer has. Each spec makes its own in a folder at the
// workspace's top named for it, in beforeAll, and removes it in afterAll; e2e/setup.ts removes
// them too before a run, in case one was cut short.

export const WORKSPACE = resolve(import.meta.dirname, "../..");
const PYTHON = process.env.VEXSIM_PYTHON ?? "python";

/** The folders the specs below make (setup.ts removes them before a run). */
export const MADE_FOLDERS = ["a11y-team-e2e", "app-team-e2e", "routes-team-e2e", "design-e2e", "fielddesign-e2e", "scenariodesign-e2e", "shapes-e2e", "keys-e2e", "lines-e2e", "hardware-e2e", "a11y-hardware-e2e", "runcpu-e2e", "analyze-e2e", "sweepcpu-e2e"];

/** A folder of the workspace's (its path from the top) taken away, with all in it. */
export function removeFolder(folder: string): void {
  rmSync(resolve(WORKSPACE, folder), { recursive: true, force: true, maxRetries: 10, retryDelay: 200 });
}

/** A file written in the workspace (its path from the top), its folders made. */
export function writeWorkspaceFile(path: string, text: string): void {
  const file = resolve(WORKSPACE, path);
  mkdirSync(dirname(file), { recursive: true });
  writeFileSync(file, text);
}

/** A small team's PROS project on LemLib, laid out as the examples are: what
 * tests/teamproject.py makes (`python -m tests.teamproject FOLDER`). LemLib's example chassis
 * (examples/robots/lemlib_example.yaml), the team's functions in include/custom/util_funcs.hpp
 * (moveForward with a `// vexsim: drive(inches)` comment, startFrontIntake and stopFrontIntake,
 * setEffector overloaded), its routines left40() and right30() (each logging itself with
 * vexsim's logger, LemLib's pose in it; autonomous() runs left40), and the route
 * routes/left_start.yaml, left40's start: 6 steps from setPose(60, 0, 90), on the game's field. */
export interface Team {
  folder: string; // at the workspace's top
  project: string; // FOLDER/pros_projects/team
  robot: string; // FOLDER/robots/lemlib_example.yaml
  field: string; // FOLDER/fields/v5rc_override.yaml
  route: string; // the project's routes/left_start.yaml
}

/** The test server's jobs that are still going stopped (a route's run builds its project, say),
 * before what they read is taken away: from an afterAll, which has no page. */
export async function stopJobs(playwright: PlaywrightWorkerArgs["playwright"]): Promise<void> {
  const api = await playwright.request.newContext({ baseURL: `http://127.0.0.1:${PORT}`, extraHTTPHeaders: { authorization: `Bearer ${TOKEN}` } });
  try {
    for (const job of (await (await api.get("/api/jobs")).json()) as { id: string; state: string }[]) {
      if (job.state === "queued" || job.state === "running") await api.delete(`/api/jobs/${job.id}`);
    }
  } finally {
    await api.dispose();
  }
}

/** A practice session of the hardware tests (docs/hardware.md), made in `folder`: every test but the
 * brain's speed and the taped field, on the mixed drive of its nominal.yaml; or (`tape`) the taped
 * field, the six-bar parked at 13 places, with its tape.yaml. */
export function makeHardwareSession(folder: string, tape = false): void {
  const made = spawnSync(PYTHON, ["examples/scripts/hardware_session.py", folder, ...(tape ? ["--tape"] : [])], { cwd: WORKSPACE, encoding: "utf-8" });
  if (made.status !== 0) throw new Error(`the practice session couldn't be made: ${made.error?.message ?? made.stderr}`);
}

/** The team's project made afresh in `folder` (at the workspace's top). */
export function makeTeam(folder: string): Team {
  removeFolder(folder);
  const made = spawnSync(PYTHON, ["-m", "tests.teamproject", folder], { cwd: WORKSPACE, encoding: "utf-8" });
  if (made.status !== 0) throw new Error(`python -m tests.teamproject ${folder} failed: ${made.error ?? ""}${made.stderr}${made.stdout}`);
  const project = `${folder}/pros_projects/team`;
  return { folder, project, robot: `${folder}/robots/lemlib_example.yaml`, field: `${folder}/fields/v5rc_override.yaml`, route: `${project}/routes/left_start.yaml` };
}

/** A project that holds a stand-in for FBLib's headers (as tests/test_cpproutines.py's does), an
 * FBLib from before it could run a routine by its name, so the maker reads its routines and never
 * builds them. Its routine starts where the function it calls first sets the pose, as the team's
 * routines start in their shared opening (leftGeneralStart()). */
export const FBLIB_STAND_IN: Record<string, string> = {
  "project.pros": "{}\n",
  "include/FBLib/Chassis.hpp": `#pragma once
#include "FBLib/Movement_Control/Motions.hpp"
namespace FBLIB {
struct Pose { float x, y, theta; };
struct MotionResult { int exit; };
float vexToStdRad(float deg);
class Chassis {
public:
    MotionResult moveToPoint(float x, float y, float timeout = 0, const MoveToPointParams& params = {}, bool async = false);
    void setPose(const Pose& pose);
    unsigned lastMotionId() const;
};
}  // namespace FBLIB
`,
  "include/FBLib/Movement_Control/Motions.hpp": "#pragma once\nnamespace FBLIB {\nstruct MoveToPointParams {\n    bool forwards{true};\n    float maxSpeed{127.0f};\n};\n}  // namespace FBLIB\n",
  "include/FBLib/Auton_Selector/Routines.hpp": "#pragma once\n#define FBLIB_AUTON(name, function) static int fblibAuton_##function = 0\n",
  "include/FBLib/Simulator.hpp": "#pragma once\nnamespace FBLIB::simulator {}\n", // (no runRoute(): an FBLib from before)
  "include/robot/config.hpp": '#pragma once\n#include "FBLib/Chassis.hpp"\nnamespace robot {\nextern FBLIB::Chassis chassis;\n}\n',
  "src/robot/autons.cpp": `#include "FBLib/Chassis.hpp"
#include "FBLib/Auton_Selector/Routines.hpp"
#include "robot/config.hpp"

namespace robot {
using namespace FBLIB;

void startRight() {
    chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});
}

void rightSide() {
    startRight();
    chassis.moveToPoint(-35.0f, 14.0f, 2000);
}
FBLIB_AUTON("Right side", rightSide);

}  // namespace robot
`,
};

/** That project made in `project` (in a pros_projects/ folder beside robots/, as the examples and a
 * Team are: its robot is LemLib's example there), its FBLib one that can run a routine by its name, with a route
 * from before FBLib's routines were C++ (library: fblib), which only converts into one. */
export function makeOldFblibRoute(project: string): { route: string; text: string } {
  const text = `version: 1
name: Two pins
library: fblib
robot: ../../../robots/lemlib_example.yaml
start: [57, 6.75, 90]
steps:
  - {move_to_point: [35, 14], timeout: 2000, forwards: false, max_speed: 60}
  - {wait: 300}
`;
  const files = { ...FBLIB_STAND_IN, "include/FBLib/Simulator.hpp": "#pragma once\nnamespace FBLIB::simulator { void runRoute(); }\n", "routes/two_pins.yaml": text };
  for (const [file, content] of Object.entries(files)) writeWorkspaceFile(`${project}/${file}`, content);
  return { route: `${project}/routes/two_pins.yaml`, text };
}

/** The practice field the examples had until 12/10 (examples/fields/practice_elements.yaml): a
 * barrier across the field's center, two goals and six balls, as it was. */
export const PRACTICE_FIELD = `# A practice field with generic game elements: two goals, a barrier, and balls.
# Not any season's real layout: describe your own game's elements the same way.
#
# Positions are inches from the field center (+x and +y as in docs/conventions.md),
# angles degrees counter-clockwise from +x.
version: 1
name: Practice field with game elements
size_in: [144, 144]
elements:
  # Fixed obstacles: rect (size_in = length x width, turned by heading_deg) or circle.
  - {type: obstacle, name: barrier, shape: rect, pos_in: [0, 0], size_in: [48, 3]}
  - {type: obstacle, name: red goal, shape: circle, pos_in: [-48, 48], diameter_in: 10, color: "#d33f49"}
  - {type: obstacle, name: blue goal, shape: circle, pos_in: [48, -48], diameter_in: 10, color: "#2a78d6"}
  # Game pieces: discs that slide on the tiles (mass, ground friction, bounce).
  - {type: piece, name: ball 1, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 2, pos_in: [24, -24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 3, pos_in: [24, 24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 4, pos_in: [-24, -24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 5, pos_in: [0, 36], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 6, pos_in: [0, -36], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
`;

/** Team 1239E's six-bar as its CAD has it (examples/robots/1239e_six_bar_cad.yaml), its text. */
export function sixBarCad(): string {
  return readFileSync(resolve(WORKSPACE, "examples/robots/1239e_six_bar_cad.yaml"), "utf-8");
}

/** The box the page is typing in is left just as the answer to its next request to `path` (an
 * API path: /api/config/patch) has been taken in, before the page is drawn again: as a click on
 * another box can be, as a write comes back. (The page's own steps with the answer each wait a
 * turn, a microtask; drawing it waits for a task of its own.) */
export async function leaveAsAnswered(page: Page, path: string): Promise<void> {
  await page.evaluate((path) => {
    const fetched = window.fetch;
    window.fetch = async (...args: Parameters<typeof fetch>) => {
      const response = await fetched(...args);
      if (!String(args[0]).endsWith(path)) return response;
      window.fetch = fetched; // (once)
      const read = response.json.bind(response);
      response.json = async () => {
        const body = await read();
        void (async () => {
          for (let turn = 0; turn < 1000; turn++) await null;
          (document.activeElement as HTMLElement | null)?.blur();
        })();
        return body;
      };
      return response;
    };
  }, path);
}
