import { existsSync, readFileSync, rmSync } from "node:fs";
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

const ROUTE = "routes/e2e_path.yaml"; // made, then deleted, by the test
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

test("draws a route of FBLib's motions with a path through points, runs it against FBLib's own plan, and says what its export writes", async ({ page }) => {
  test.setTimeout(BUILD + 240_000);
  try {
    // New route…: in FBLib's project (the folder itself), where a route's motions are FBLib's
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E path");
    await dialog.getByTestId("new-route-project").selectOption(".");
    await dialog.getByTestId("new-route-robot").selectOption("sim/robot.yaml");
    await dialog.getByTestId("new-route-field").selectOption("sim/field.yaml");
    await expect(dialog.getByTestId("new-route-path")).toHaveText(ROUTE);
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", ROUTE);
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    await expect(steps).toHaveCount(0);
    for (const [box, value] of [["x", "48"], ["y", "-40"], ["theta", "270"]]) await setBox(editor, `route-start-${box}`, value);
    await expect(editor.getByTestId("route-start-theta")).toHaveValue("270");

    // the field's tools are FBLib's: a path where the field is clicked, from where the robot is
    await expect(editor.locator("[data-testid^='tool-']")).toHaveText(["Select", "Move to a point", "Boomerang to a pose", "Arc to a point", "Path through points", "Turn to face a point"]);
    await editor.getByTestId("tool-move_through").click();
    const canvas = editor.getByTestId("route-canvas");
    await page.mouse.click(...(await onField(canvas, 24, -28)));
    await expect(steps).toHaveCount(1);
    await editor.getByTestId("tool-select").click();
    await expect(steps.locator(".step-label")).toHaveText(["Path through (24, -28)"]);
    // another point, and where it goes; then the first one dragged
    await editor.getByTestId("step-0-add-point").click();
    await setBox(editor, "step-0-point-1-x", "0");
    await setBox(editor, "step-0-point-1-y", "-44");
    await expect(steps.locator(".step-label")).toHaveText(["Path through (24, -28), (0, -44)"]);
    await page.mouse.move(...(await onField(canvas, 24, -28)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, 24, -30)), { steps: 6 });
    await expect(editor.getByTestId("route-drag-readout")).toHaveText("step 1, point 1: (24, -30)");
    await page.mouse.up();
    await expect(steps.locator(".step-label")).toHaveText(["Path through (24, -30), (0, -44)"]);
    // its plan ends where the path does, the way its last stretch goes
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^0\.00,-44\.00,239\.7/);

    // FBLib's options for it, and a step of another kind after it, by search
    await setBox(editor, "step-0-max_speed", "90");
    await setBox(editor, "step-0-max_accel", "50");
    await setBox(editor, "step-0-b_bar", "4");
    await setBox(editor, "step-0-tolerance", "2");
    await setBox(editor, "step-0-heading_tolerance", "5");
    await editor.getByTestId("add-step").fill("turn to heading");
    await editor.getByTestId("add-step-option-turn_to_heading").click();
    await expect(steps).toHaveCount(2);
    await expect(steps.locator(".step-label").nth(1)).toHaveText(/^Turn to /);

    // simulated: the route runs where FBLib's selector runs a routine, against FBLib's own
    // dry run of it (the plan, dotted), and each motion ends in FBLib's own words
    const sim = editor.getByTestId("route-sim");
    await expect(sim).toContainText("Simulated: done", { timeout: BUILD });
    await expect(sim).toContainText("FBLib's own plan (dotted)");
    const pose = ((await editor.getByTestId("step-end-0").getAttribute("data-pose")) || "NaN,NaN").split(",").map(Number);
    expect(Math.hypot(pose[0] - 0, pose[1] + 44)).toBeLessThan(6); // by the path's end

    // saved: a route of FBLib's motions, the path as its points
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    const text = readFileSync(resolve(FBLIB, ROUTE), "utf-8");
    expect(text).toContain("library: fblib");
    expect(text).toContain("  - {move_through: [[24, -30], [0, -44]], timeout: ");
    expect(text).toContain("max_speed: 90, max_accel: 50, b_bar: 4, tolerance: 2, heading_tolerance: 5}"); // in the order set

    // Export…: what it would write (and nothing written): the routine, its path as FBLib's
    // call through its points (FBLib makes the path where the robot is when it gets there)
    await editor.getByTestId("export").click();
    const exported = page.getByTestId("export-dialog");
    await expect(exported.getByTestId("export-routines")).toContainText("e2e_path()");
    const source = exported.getByTestId("export-file-src/vexsim_autons.cpp");
    await expect(source).toHaveAttribute("data-state", "changed");
    await source.locator("summary").click();
    await expect(source).toContainText("::robot::chassis.moveThrough({{24, -30}, {0, -44}}, ");
    await expect(source).toContainText("{.bBar = 4, .maxSpeed = 90, .targetTolerance = 2, .headingTolerance = 5, .maxAccel = 50});");
    await expect(source).toContainText('selector.registerAuton("E2E path", e2e_path);');
    await expect(exported.getByTestId("export-file-include/vexsim_autons.hpp")).toHaveAttribute("data-state", "changed");
    await exported.getByRole("button", { name: "Cancel" }).click();
    await expect(exported).toHaveCount(0);
  } finally {
    const file = resolve(FBLIB, ROUTE);
    if (existsSync(file)) rmSync(file);
  }
});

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
  await expect(form.locator("legend")).toHaveText(["Routine", "Lateral PID", "Angular PID", "Exits", "MCL"]);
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

test("runs FBLib's sample route live from the run bar's routes: built with FBLib's runner, each step to its end", async ({ page }) => {
  test.setTimeout(BUILD + 180_000);
  // the run bar: FBLib's project, then its route from the Routine list's routes
  await page.getByTestId("program").selectOption(".");
  await page.getByTestId("routine").selectOption("route:routes/left_2_pin.yaml");
  await expect(page.getByTestId("robot")).toHaveValue("sim/robot.yaml");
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
