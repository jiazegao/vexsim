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
export const MADE_FOLDERS = ["a11y-team-e2e", "app-team-e2e", "routes-team-e2e", "design-e2e", "fielddesign-e2e", "scenariodesign-e2e", "shapes-e2e", "keys-e2e", "lines-e2e"];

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

/** The team's project made afresh in `folder` (at the workspace's top). */
export function makeTeam(folder: string): Team {
  removeFolder(folder);
  const made = spawnSync(PYTHON, ["-m", "tests.teamproject", folder], { cwd: WORKSPACE, encoding: "utf-8" });
  if (made.status !== 0) throw new Error(`python -m tests.teamproject ${folder} failed: ${made.error ?? ""}${made.stderr}${made.stdout}`);
  const project = `${folder}/pros_projects/team`;
  return { folder, project, robot: `${folder}/robots/lemlib_example.yaml`, field: `${folder}/fields/v5rc_override.yaml`, route: `${project}/routes/left_start.yaml` };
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
