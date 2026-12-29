import { execSync } from "node:child_process";
import { readFileSync, writeFileSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Locator, test } from "@playwright/test";
import { FBLIB, FBLIB_URL, TOKEN } from "../playwright.config";

// FBLib (github.com/jiazegao/FBLib, a PROS library with its own motions, localization and
// selector: docs/fblib.md) in the app, on FBLib's own folder: the autonomous maker with
// FBLib's motions and a path through points, a run's motions and its program's settings, a sweep's
// ranking and steps. FBLib is another repository, so these run where VEXSIM_FBLIB_DIR names
// a checkout of it (examples/scripts/fetch_fblib.py gets the commit vexsim is kept in step
// with; CI's Browser app job does that), and are skipped elsewhere.
test.skip(!FBLIB, "VEXSIM_FBLIB_DIR isn't set (examples/scripts/fetch_fblib.py gets FBLib)");

const AUTONS = "src/robot/autons.cpp"; // FBLib's template's auton file: its routines
const BUILD = 420_000; // the first run builds FBLib's project here
const LEFT = "Left 5 pin AWP";

/** A point on the field (inches) as a point on the page, on the autonomous maker's field. */
async function onField(canvas: Locator, x: number, y: number): Promise<[number, number]> {
  const box = (await canvas.boundingBox())!;
  const [scale, cx, cy] = ((await canvas.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

/** A number box of the editor, set and entered. */
async function setBox(editor: Locator, id: string, value: string): Promise<void> {
  await editor.getByTestId(id).fill(value);
  await editor.getByTestId(id).press("Enter");
}

let problems: string[] = []; // the page's errors, which fail the test

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`${FBLIB_URL}/?token=${TOKEN}`);
});

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const session of await (await page.request.get(`${FBLIB_URL}/api/sessions`)).json()) {
    if (session.state !== "stopped") await page.request.delete(`${FBLIB_URL}/api/sessions/${session.id}`);
  }
});

test("opens a routine of FBLib's template from the workspace: each statement a step, code as code, FBLib's own plan", async ({ page }) => {
  test.setTimeout(BUILD + 240_000);
  const before = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
  // the run bar's robot and field are what a routine is drawn and simulated with
  await page.getByTestId("program").selectOption(".");
  await page.getByTestId("robot").selectOption("sim/robot.yaml");
  await page.getByTestId("field-select").selectOption("sim/field.yaml");
  // its project's routes are its routines, by the names its selector lists them under
  const item = page.getByTestId(`item-${AUTONS}#routine=${LEFT}`);
  await expect(item).toBeVisible();
  await page.getByTestId(`menu-${AUTONS}#routine=${LEFT}`).click();
  await page.getByTestId(`edit-${AUTONS}#routine=${LEFT}`).click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", `${AUTONS}#routine=${LEFT}`);
  await expect(editor.getByTestId("routine-function")).toContainText("robot::left5pinAWP()");
  const steps = editor.locator("[data-testid^='step-'][data-planned]");
  await expect(steps).toHaveCount(33);
  await expect(steps.nth(0).locator(".step-label")).toHaveText("leftGeneralStart()");
  await expect(steps.nth(14).locator(".step-label code")).toHaveText("timeline.finish();"); // code, as written
  await expect(editor.getByTestId("view-yaml")).toHaveText("C++");
  await expect(editor.getByTestId("export")).toHaveCount(0); // (a routine is the code: nothing to export)
  // simulated by its name, against FBLib's own dry run of it
  const sim = editor.getByTestId("route-sim");
  await expect(sim).toContainText("Simulated: done", { timeout: BUILD });
  await expect(sim).toContainText("FBLib's own plan (dotted)");
  // and over a few seeds, by its name too: each of its steps, in FBLib's words
  const seeds = editor.getByTestId("route-seeds");
  await seeds.locator("summary").click();
  await seeds.getByTestId("seeds-count").fill("2");
  await seeds.getByTestId("seeds-try").click();
  await expect(seeds.getByTestId("seeds-summary")).toContainText(/^2 seeds: .*into the 15 s autonomous period on average/, { timeout: 180_000 });
  await expect(seeds.getByTestId("seeds-steps").locator("tbody tr")).toHaveCount(33);
  await expect(seeds.getByTestId("seeds-each").locator("tbody tr")).toHaveCount(2);
  // its C++ view is the file; nothing was written
  await editor.getByTestId("view-yaml").click();
  await expect(editor.getByTestId("cpp-editor")).toContainText('#include "robot/autons.hpp"');
  expect(readFileSync(resolve(FBLIB, AUTONS), "utf-8")).toBe(before);
});

test("makes a routine in FBLib's auton file, draws and drags its motions, and saves only that file", async ({ page }) => {
  test.setTimeout(BUILD + 240_000);
  const original = readFileSync(resolve(FBLIB, AUTONS));
  try {
    await page.getByTestId("program").selectOption(".");
    await page.getByTestId("robot").selectOption("sim/robot.yaml");
    await page.getByTestId("field-select").selectOption("sim/field.yaml");
    // New route…: in a project that holds FBLib, a routine in its C++, registered in its file
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E routine");
    await dialog.getByTestId("new-route-project").selectOption(".");
    await expect(dialog.getByTestId("new-route-path")).toContainText("A routine in the project's auton file");
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", `${AUTONS}#routine=E2E routine`);
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    await expect(steps).toHaveCount(0);
    let text = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    expect(text).toContain('FBLIB_AUTON("E2E routine", e2eRoutine);');
    for (const [box, value] of [["x", "48"], ["y", "-40"], ["theta", "270"]]) await setBox(editor, `route-start-${box}`, value);
    await expect(editor.getByTestId("route-start-theta")).toHaveValue("270");

    // the field's tools are FBLib's motions, by FBLib's own names
    await expect(editor.locator("[data-testid^='tool-']")).toHaveText(["Select", "Move to point", "Move boomerang", "Move arc", "Move through", "Move pure pursuit", "Move planned", "Turn to point", "Swing to point", "Settle at"]);
    await editor.getByTestId("tool-moveToPoint").click();
    const canvas = editor.getByTestId("route-canvas");
    await page.mouse.click(...(await onField(canvas, 24, -40)));
    await expect(steps).toHaveCount(1);
    await editor.getByTestId("tool-select").click();
    await expect(steps.locator(".step-label")).toHaveText([/^moveToPoint \(24, -40\)/]);
    // its target dragged (the step added is the one selected): only that number changes in the file
    await expect(steps.nth(0)).toHaveClass(/ on/);
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    const dragged = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    await page.mouse.move(...(await onField(canvas, 24, -40)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, 24, -36)), { steps: 6 });
    await expect(editor.getByTestId("route-drag-readout")).toHaveText("step 1: (24, -36)");
    await page.mouse.up();
    await expect(steps.locator(".step-label")).toHaveText([/^moveToPoint \(24, -36\)/]);
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    const after = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    expect(changedPart(dragged, after)).toMatch(/^3[06]$/); // (-40.0f to -36.0f: the digits alone)
    // an option of its params struct, by FBLib's own name, and a step of another kind by search
    await setBox(editor, "step-option-maxSpeed", "90");
    await expect(steps.locator(".step-label")).toHaveText([/maxSpeed 90/]);
    await editor.getByTestId("add-step").fill("turn to heading");
    await editor.getByTestId("add-step-option-turnToHeading").click();
    await expect(steps).toHaveCount(2);

    // simulated by its name, against FBLib's own plan
    const sim = editor.getByTestId("route-sim");
    await expect(sim).toContainText("Simulated: done", { timeout: BUILD });

    // saved: the routine in C++, and the auton file the only file changed
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    text = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    expect(text).toMatch(/void e2eRoutine\(\) \{\n {4}chassis\.setPose\(\{48\.0f, -40\.0f, vexToStdRad\(270\.0f\)\}\);\n {4}chassis\.moveToPoint\(24\.0f, -36\.0f, \d+, \{\.maxSpeed = 90\.0f\}\);\n {4}chassis\.turnToHeading\(/);
    const status = execSync("git status --porcelain", { cwd: FBLIB, encoding: "utf-8" }).trimEnd();
    expect(status).toBe(` M ${AUTONS}`);
  } finally {
    writeFileSync(resolve(FBLIB, AUTONS), original);
  }
});

test("draws, drags and edits FBLib's planned motions, its paths and its swings to a point, and runs them", async ({ page }) => {
  test.setTimeout(BUILD + 240_000);
  const original = readFileSync(resolve(FBLIB, AUTONS));
  try {
    await page.getByTestId("program").selectOption(".");
    await page.getByTestId("robot").selectOption("sim/robot.yaml");
    await page.getByTestId("field-select").selectOption(""); // (walls alone: nothing in the way)
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E planned");
    await dialog.getByTestId("new-route-project").selectOption(".");
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    const canvas = editor.getByTestId("route-canvas");
    for (const [box, value] of [["x", "-48"], ["y", "-48"], ["theta", "0"]]) await setBox(editor, `route-start-${box}`, value);
    await expect(editor.getByTestId("route-start-theta")).toHaveValue("0");
    // its planned motions drive with numbers its ChassisConfig has to give: the robot's, in C++
    const drive = editor.getByTestId("routine-drive");
    await drive.locator("summary").click();
    await expect(drive.getByTestId("routine-drive-cpp")).toHaveText(/^\.maxLateralAccel = [\d.]+f, \.driveModel = \{\.kS = [\d.]+f, \.kV = [\d.]+f, \.kA = [\d.]+f, \.kT = [\d.]+f, \.maxVelocity = [\d.]+f, \.maxAccel = [\d.]+f\},$/);

    // an arc by its radius and degrees, from where the robot is: the other way round, driven backwards
    const add = async (typed: string, kind: string) => {
      const count = await steps.count();
      await editor.getByTestId("add-step").fill(typed);
      await editor.getByTestId(`add-step-option-${kind}`).click();
      await expect(steps).toHaveCount(count + 1); // (the notice that says so moves the field: a click on it waits)
    };
    await add("planned arc", "movePlannedArc");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "-30.00,-30.00,90.00");
    await setBox(editor, "step-target-1", "-90");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "-66.00,-30.00,270.00");
    await editor.getByTestId("step-option-forwards").selectOption("false");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "-30.00,-66.00,270.00");
    await setBox(editor, "step-target-1", "90");
    await editor.getByTestId("step-option-forwards").selectOption("");
    await setBox(editor, "step-option-maxLateralAccel", "30");
    await expect(steps.nth(0).locator(".step-label")).toHaveText("movePlannedArc 90°, radius 18 in timeout 2600 maxLateralAccel 30");
    // (it goes on at once, and the next line waits for its turn)
    await editor.getByTestId("step-async").click();
    await expect(editor.getByTestId("step-async")).toBeChecked();
    await add("turned", "wait_until_turned");
    await expect(steps.nth(1).locator(".step-label")).toHaveText("wait_until_turned 45°");
    await setBox(editor, "step-wait", "60");
    await add("until the motion is done", "wait_until_done");

    // a path to where the field's clicked: its points drag, and it ends facing the robot's heading
    await editor.getByTestId("tool-movePlanned").click();
    await expect(editor.locator(".route-field .hint")).toHaveText("Click the field to add a path to there (Esc: done)");
    await page.mouse.click(...(await onField(canvas, 6, -18)));
    await expect(steps).toHaveCount(4);
    await editor.getByTestId("tool-select").click();
    await expect(steps.nth(3).locator(".step-label")).toHaveText(/^movePlanned \(-12, -24\) \(6, -18\)/);
    // each field of its two structs by its whole name
    const cut = await editor.locator(".route-step-form .design-label").evaluateAll((all) => all.filter((e) => e.scrollWidth > e.clientWidth).map((e) => e.textContent));
    expect(cut).toEqual([]);
    const drawn = await steps.nth(3).getAttribute("data-planned");
    await editor.getByTestId("step-option-smooth").selectOption("true");
    await expect(steps.nth(3)).not.toHaveAttribute("data-planned", drawn!); // (rounder, so it ends another way)
    await setBox(editor, "step-option-endHeading", "0");
    await expect(steps.nth(3)).toHaveAttribute("data-planned", "6.00,-18.00,0.00");
    await page.mouse.move(...(await onField(canvas, 6, -18)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, 6, -12)), { steps: 6 });
    await expect(editor.getByTestId("route-drag-readout")).toHaveText("step 4, point 2: (6, -12)");
    await page.mouse.up();
    await expect(steps.nth(3)).toHaveAttribute("data-planned", "6.00,-12.00,0.00");
    // two points all but in one place are one to FBLib, which the step says
    await editor.getByLabel("Point 1 x (in)").fill("6.1");
    await editor.getByLabel("Point 1 x (in)").press("Enter");
    await editor.getByLabel("Point 1 y (in)").fill("-12.2");
    await editor.getByLabel("Point 1 y (in)").press("Enter");
    await expect(editor.getByTestId("step-form-3")).toContainText("0.2 in from point 2 (less than 0.5), so point 2 stands for both");
    await editor.getByLabel("Point 1 x (in)").fill("-12");
    await editor.getByLabel("Point 1 x (in)").press("Enter");
    await editor.getByLabel("Point 1 y (in)").fill("-24");
    await editor.getByLabel("Point 1 y (in)").press("Enter");
    await expect(editor.getByTestId("step-form-3")).not.toContainText("stands for both");

    // what it left put right, where it ends, and dragged; then a swing to face a point, at a click
    await add("settle", "settleAt");
    await expect(steps).toHaveCount(5);
    await expect(steps.nth(4)).toHaveAttribute("data-planned", "6.00,-12.00,0.00");
    await page.mouse.move(...(await onField(canvas, 6, -12)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, 6, -11)), { steps: 4 });
    await page.mouse.up();
    await expect(steps.nth(4)).toHaveAttribute("data-planned", "6.00,-11.00,0.00");
    await editor.getByTestId("tool-swingToPoint").click();
    await page.mouse.click(...(await onField(canvas, 40, 10)));
    await expect(steps).toHaveCount(6);
    await editor.getByTestId("tool-select").click();
    await editor.getByTestId("step-side").selectOption("right");
    await expect(steps.nth(5).locator(".step-label")).toHaveText(/^swingToPoint \(40, 10\) right side/);
    const [x, y, theta] = (await steps.nth(5).getAttribute("data-planned"))!.split(",").map(Number);
    expect(theta).toBeCloseTo((Math.atan2(40 - x, 10 - y) * 180) / Math.PI, 1); // it faces the point from where it swung to

    // simulated by its name, against FBLib's own dry run of it: each step ends where it was drawn
    await expect(editor.getByTestId("route-sim")).toContainText("FBLib's own plan (dotted)", { timeout: BUILD });
    await expect(editor.getByTestId("route-sim")).toContainText("Simulated: done");
    for (const [k, ends] of [[0, [-30, -30, 90]], [3, [6, -12, 0]], [4, [6, -11, 0]]] as const) {
      const [px, py, turned] = (await steps.nth(k).getAttribute("data-planned"))!.split(",").map(Number);
      expect(Math.hypot(px - ends[0], py - ends[1]), `step ${k + 1}`).toBeLessThan(1.05);
      expect(Math.abs(((turned - ends[2] + 540) % 360) - 180), `step ${k + 1}`).toBeLessThan(3.05);
    }

    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    const text = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    const body = text.slice(text.indexOf("void e2ePlanned() {")).split("\n}")[0].split("\n").slice(1);
    expect(body).toEqual([
      "    chassis.setPose({-48.0f, -48.0f, vexToStdRad(0.0f)});",
      "    chassis.movePlannedArc(18.0f, 90.0f, 2600, {.maxLateralAccel = 30.0f}, true);",
      "    chassis.waitUntilTurned(60.0f);",
      "    chassis.waitUntilSettled();",
      expect.stringMatching(/^ {4}chassis\.movePlanned\(\{\{-12\.0f, -24\.0f\}, \{6\.0f, -12\.0f\}\}, \d+, \{\}, \{\.endHeading = 0\.0f, \.smooth = true\}\);$/),
      expect.stringMatching(/^ {4}chassis\.settleAt\(6\.0f, -11\.0f, \d+\);$/),
      expect.stringMatching(/^ {4}chassis\.swingToPoint\(40\.0f, 10\.0f, SwingSide::Right, \d+\);$/),
    ]);
  } finally {
    writeFileSync(resolve(FBLIB, AUTONS), original);
  }
});

test("draws a list of poses before anything has run, drags each and the way it drives there, and moves a path's points", async ({ page }) => {
  const original = readFileSync(resolve(FBLIB, AUTONS));
  try {
    await page.getByTestId("program").selectOption(".");
    await page.getByTestId("robot").selectOption("sim/robot.yaml");
    await page.getByTestId("field-select").selectOption("");
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E poses");
    await dialog.getByTestId("new-route-project").selectOption(".");
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await editor.getByTestId("auto-simulate").uncheck(); // (nothing runs in this test: what's drawn is the page's own)
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    const canvas = editor.getByTestId("route-canvas");
    const readout = editor.getByTestId("route-drag-readout");
    for (const [box, value] of [["x", "-48"], ["y", "-24"], ["theta", "90"]]) await setBox(editor, `route-start-${box}`, value);
    await expect(editor.getByTestId("route-start-y")).toHaveValue("-24");
    await editor.getByTestId("add-step").fill("moveRAMSETE");
    await editor.getByTestId("add-step-option-moveRAMSETE").click();
    await expect(steps).toHaveCount(1);
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "-24.00,-24.00,90.00");
    await expect(editor.getByTestId("route-sim")).toHaveText("Not simulated yet.");

    // its last pose dragged, then turned by the handle on the line the way it drives there: the plan follows
    const drag = async (from: [number, number], to: [number, number], said: string) => {
      await page.mouse.move(...from);
      await page.mouse.down();
      await page.mouse.move(...to, { steps: 5 });
      await expect(readout).toHaveText(said);
      await page.mouse.up();
    };
    await drag(await onField(canvas, -24, -24), await onField(canvas, 0, 0), "step 1, pose 2: (0, 0)");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "0.00,0.00,90.00");
    const [x, y] = await onField(canvas, 0, 0);
    await drag([x + 26, y], [x, y + 40], "step 1, pose 2: θ 180°"); // (it drove along +x: now down the page)
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "0.00,0.00,180.00");
    await expect(editor.getByTestId("step-pose-1-theta")).toHaveValue("-1.5708");
    // its poses change places by the keyboard too, and each has a name for a screen reader
    await editor.getByRole("button", { name: "Move pose 2 up" }).press("Enter");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "-48.00,-24.00,90.00");
    await expect(editor.getByRole("button", { name: "Move pose 1 up" })).toBeDisabled();
    await editor.getByTestId("undo").click();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "0.00,0.00,180.00");
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    let text = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    expect(text).toMatch(/\n {4}chassis\.moveRAMSETE\(\{\{-48\.0f, -24\.0f, 0\.0f\}, \{0\.0f, 0\.0f, -1\.5708f\}\}, \d+\);\n/);

    // a path written over several lines: a point goes with the comment on its line
    await editor.getByTestId("step-text").fill("chassis.moveThrough({{-24.0f, -12.0f},  // past the ladder\n                         {0.0f, 0.0f}}, 3000);");
    await editor.getByTestId("route-name").focus();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^0\.00,0\.00,/);
    await editor.getByRole("button", { name: "Move point 1 down" }).click();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^-24\.00,-12\.00,/);
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    text = readFileSync(resolve(FBLIB, AUTONS), "utf-8");
    expect(text).toContain("    chassis.moveThrough({{0.0f, 0.0f},\n                         {-24.0f, -12.0f}  // past the ladder\n                         }, 3000);\n");
  } finally {
    writeFileSync(resolve(FBLIB, AUTONS), original);
  }
});

/** What changed from one text to another: the part between what they share at each end. */
function changedPart(before: string, after: string): string {
  let start = 0;
  while (start < Math.min(before.length, after.length) && before[start] === after[start]) start++;
  let end = 0;
  while (end < Math.min(before.length, after.length) - start && before[before.length - 1 - end] === after[after.length - 1 - end]) end++;
  return after.slice(start, after.length - end);
}

test("lists a run's motions as it makes them, offers the program's settings as a form, and a sweep ranks a setting's values", async ({ page }) => {
  test.setTimeout(BUILD + 420_000);
  // the template's left route, from its saved run
  await page.getByTestId("config").selectOption(LEFT);
  // its settings are a form before anything has run here: vexsim asks the program itself (it
  // builds the project and runs it until initialize() is over; the run below shares the build)
  const settings = page.getByTestId("settings");
  await expect(settings.locator("summary")).toContainText("Settings", { timeout: BUILD });
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: BUILD });

  // Motions: each motion FBLib reports, against where the robot really was, as the run goes
  await page.getByTestId("motions-tab").click();
  const rows = page.getByTestId("motions-table").locator("tbody tr");
  await expect(rows.first()).toContainText("moveToPoint (35, 14)", { timeout: 60_000 });
  await expect(page.getByTestId("period-autonomous")).toContainText("autonomous took", { timeout: 120_000 });
  await expect(rows).toHaveCount(18);
  await expect(page.getByTestId("motions-tab")).toContainText("18");
  await expect(rows.first().locator("td").nth(5)).toHaveText(/^\d+\.\d\d in$/); // really off
  // its last motion goes on after autonomous() returns: the run waits for it, as vexsim run does
  await expect(page.getByTestId("motion-18")).not.toHaveAttribute("data-result", "still going", { timeout: 60_000 });

  // Settings: what FBLib says it reads from the run, as a form, each with the code's own value
  await settings.locator("summary").click();
  const form = settings.getByTestId("settings-form");
  await expect(form.locator("legend")).toHaveText(["Routine", "Lateral PID", "Angular PID", "Exits", "Bends and the drive", "MCL"]);
  const routine = form.locator('select[data-testid="setting-FBLIB_AUTON"]'); // (the selector's routines)
  await expect(routine).toHaveValue(LEFT);
  await expect(routine.locator("option")).toContainText(["as the code has it (nothing)", LEFT, "Right 5 pin AWP"]);
  const kp = form.getByTestId("setting-FBLIB_LATERAL_KP");
  await expect(kp).toHaveAttribute("placeholder", "10");
  await expect(kp).toHaveValue("");
  await kp.fill("12");
  await form.getByTestId("setting-FBLIB_MCL").selectOption("off");
  await expect(settings.locator("summary")).toHaveText("Settings · 3 set");
  // the same environment, as More has it; a box emptied gives the run nothing again
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("env")).toHaveValue(`FBLIB_AUTON=${LEFT}\nFBLIB_LATERAL_KP=12\nFBLIB_MCL=off`);
  await kp.fill("");
  await form.getByTestId("setting-FBLIB_MCL").selectOption("");
  await expect(page.getByTestId("env")).toHaveValue(`FBLIB_AUTON=${LEFT}`);

  // the recorded run: a motion's number takes the playhead to the moment it ended
  await page.getByTestId("motion-5-seek").click({ timeout: 60_000 });
  await expect(page.getByTestId("motion-5")).toHaveClass(/chosen/);

  // a sweep of one setting on that run: its box offers the program's settings; the result
  // ranks the values, and sums each motion up over the trials
  await page.getByTestId("page-sweeps").click();
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-pick").selectOption("");
  await sweeps.getByTestId("sweep-name").fill("E2E: MCL on and off");
  await sweeps.getByLabel(LEFT, { exact: true }).check();
  await sweeps.getByTestId("vary-add").click();
  await expect(sweeps.getByTestId("vary-names").locator('option[value="FBLIB_MCL"]')).toHaveCount(1);
  await sweeps.getByTestId("vary-key").fill("FBLIB_MCL");
  await expect(sweeps.getByTestId("vary-values")).toHaveAttribute("placeholder", "on, off (the code's: on)");
  await sweeps.getByTestId("vary-values").fill("on, off");
  await sweeps.getByTestId("sweep-seeds").fill("1");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 2 variations × 1 seed = 2 trials");
  await sweeps.getByTestId("sweep-run").click();
  const ranking = sweeps.getByTestId("sweep-ranking");
  await expect(ranking.locator("tbody tr")).toHaveCount(2, { timeout: 300_000 });
  await expect(ranking.locator("thead th").nth(1)).toHaveText("FBLIB_MCL");
  await expect(ranking.locator("tbody tr").first().locator("td").nth(1)).toHaveText("on"); // MCL earns its place
  await expect(sweeps.getByTestId("sweep-periods").locator("tbody tr")).toHaveCount(2);
  const summed = sweeps.getByTestId("sweep-steps");
  await expect(summed.locator("thead th")).toHaveText(["#", "Step", "on", "off"]);
  await expect(summed.locator("tbody tr")).toHaveCount(18);
  await expect(summed.locator("tbody tr").first()).toContainText("moveToPoint (35, 14)");
  await sweeps.getByTestId("sweep-step-details").locator("summary").click();
  await expect(sweeps.getByTestId("sweep-steps-full").locator("tbody tr")).toHaveCount(18);
});

test("runs FBLib's sample routine live from the run bar by its name, each step to its end", async ({ page }) => {
  test.setTimeout(BUILD + 180_000);
  // the run bar: FBLib's project, then its routine by the name it's registered under (the
  // template has no routes/ now: its sample is robot::left2Pin, in its auton file)
  await page.getByTestId("program").selectOption(".");
  await expect(page.getByTestId("routine").locator("optgroup")).toHaveCount(0);
  await page.getByTestId("routine").selectOption({ label: "Left 2 pin" });
  await page.getByTestId("robot").selectOption("sim/robot.yaml");
  await page.getByTestId("field-select").selectOption("sim/field.yaml");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: BUILD });
  // each step as it ends: FBLib's motions in its own words, the team's functions done
  await page.getByTestId("motions-tab").click();
  const rows = page.getByTestId("motions-table").locator("tbody tr");
  await expect(rows).toHaveCount(12, { timeout: 60_000 });
  await expect(rows.first()).toContainText("robot::startLocalizationHere");
  await expect(page.getByTestId("motion-12")).toHaveAttribute("data-result", /^(settled|stopped|passed|timeout|stalled)$/, { timeout: 120_000 });
  for (const step of [1, 4, 6, 7, 8, 11]) await expect(page.getByTestId(`motion-${step}`)).toHaveAttribute("data-result", "done");
});
