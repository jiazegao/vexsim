import { cpSync, existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Locator, type Page, type Route, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { FBLIB_STAND_IN as STAND_IN, makeOldFblibRoute, makeTeam, removeFolder, stopJobs } from "./fixtures";

const WORKSPACE = resolve(import.meta.dirname, "../..");
// A small team's project on LemLib (e2e/fixtures.ts), made for these tests and taken away after:
// its functions in include/custom/util_funcs.hpp, its routines, and its route routes/left_start.yaml,
// laid out as the examples are, with its robot (LemLib's example) and the game's field
const TEAM = "routes-team-e2e";
const PROJECT = `${TEAM}/pros_projects/team`;
const ROBOT = `${TEAM}/robots/lemlib_example.yaml`;
const FIELD = `${TEAM}/fields/v5rc_override.yaml`;
const ROUTE = `${PROJECT}/routes/e2e_route.yaml`; // made, then deleted, by the test
const MIRRORED = `${PROJECT}/routes/e2e_route_mirrored.yaml`;
const BUILD = 300_000; // the first run of a route builds the team's project (and LemLib) here

test.beforeAll(() => {
  makeTeam(TEAM);
});
test.afterAll(async ({ playwright }) => {
  await stopJobs(playwright); // (a route's run, building the project)
  removeFolder(TEAM);
});

/** A point on the field (inches) as a point on the page, on the autonomous maker's field. */
async function onField(canvas: Locator, x: number, y: number): Promise<[number, number]> {
  const box = (await canvas.boundingBox())!;
  const [scale, cx, cy] = ((await canvas.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

/** "Add a step": `query` typed in its box, then the option `id` (a kind, or call:name) picked from
 * the steps it finds. */
async function addStep(editor: Locator, query: string, id: string): Promise<void> {
  await editor.getByTestId("add-step").fill(query);
  await editor.getByTestId(`add-step-option-${id}`).click();
}

/** How far the simulated end of a step is from (x, y), in inches (NaN while it's simulated). */
async function simulatedFrom(editor: Locator, step: number, x: number, y: number): Promise<number> {
  const pose = ((await editor.getByTestId(`step-end-${step}`).getAttribute("data-pose")) || "NaN,NaN").split(",").map(Number);
  return Math.hypot(pose[0] - x, pose[1] - y);
}

/** The maker's read of the route `path`, as its editor opens, held until the test answers it: let
 * through, or refused as the server refuses a file it can't open. */
async function holdRead(page: Page, path: string): Promise<{ release: () => void; refuse: (detail: string) => void }> {
  let answer: (how: (route: Route) => Promise<void>) => void = () => {};
  const answered = new Promise<(route: Route) => Promise<void>>((resolve) => (answer = resolve));
  await page.route((url) => url.pathname === "/api/route" && url.searchParams.get("path") === path, async (route) => (await answered)(route));
  return {
    release: () => answer((route) => route.continue()),
    refuse: (detail) => answer((route) => route.fulfill({ status: 404, contentType: "application/json", body: JSON.stringify({ detail }) })),
  };
}

let problems: string[] = []; // the page's errors, which fail the test

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
});

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

test("builds a route from scratch: a dragged end is planned at once and simulated soon after, and the comments stay", async ({ page }) => {
  test.setTimeout(BUILD + 180_000);
  try {
    // New route…: in the team's project, with its robot and field
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E route");
    await dialog.getByTestId("new-route-project").selectOption(PROJECT);
    await dialog.getByTestId("new-route-robot").selectOption(ROBOT);
    await dialog.getByTestId("new-route-field").selectOption(FIELD);
    await expect(dialog.getByTestId("new-route-path")).toHaveText(ROUTE);
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", ROUTE);
    await expect(page.getByTestId(`item-${ROUTE}`)).toContainText("E2E route");
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    await expect(steps).toHaveCount(0);

    // where it starts: (-48, 0), between two of the game field's goals, facing +x (LemLib's 90)
    for (const [box, value] of [["x", "-48"], ["y", "0"], ["theta", "90"]]) {
      await editor.getByTestId(`route-start-${box}`).fill(value);
      await editor.getByTestId(`route-start-${box}`).press("Enter");
    }
    await expect(editor.getByTestId("route-start-x")).toHaveValue("-48"); // written in (y was 0 already)

    // LemLib's motions, a pause and one of the team's functions, each after the one before
    await addStep(editor, "move to point", "move_to_point"); // 24 in ahead
    await expect(steps).toHaveCount(1);
    await addStep(editor, "turn to heading", "turn_to_heading"); // a quarter turn on
    await expect(steps).toHaveCount(2);
    await addStep(editor, "wait", "wait");
    await expect(steps).toHaveCount(3);
    await editor.getByTestId("header-include/custom/util_funcs.hpp").click(); // its functions
    await expect(editor.getByTestId("header-include/custom/util_funcs.hpp")).toBeChecked();
    await addStep(editor, "moveForward", "call:moveForward");
    await expect(steps).toHaveCount(4);
    await editor.getByTestId("step-3-arg-inches").fill("12");
    await editor.getByTestId("step-3-arg-inches").press("Enter");
    // its "// vexsim: drive(inches)" comment says where it goes: 12 in along the heading
    await expect(steps.nth(3)).toHaveAttribute("data-planned", "-24.00,-12.00,180.00");
    // a motion tool: a step where the field is clicked
    await editor.getByTestId("tool-move_to_point").click();
    const canvas = editor.getByTestId("route-canvas");
    await page.mouse.click(...(await onField(canvas, 0, -47)));
    await expect(steps).toHaveCount(5);
    await editor.getByTestId("tool-select").click();
    await expect(steps.locator(".step-label")).toHaveText([
      "Move to (-24, 0) · waits",
      "Turn to 180° · waits",
      "Wait 250 ms",
      "moveForward(inches 12, timeout 1000)",
      "Move to (0, -47) · waits",
    ]);

    // a comment, typed in its YAML
    await editor.getByTestId("view-yaml").click();
    await editor.locator(".cm-line", { hasText: "turn_to_heading: 180" }).click();
    await page.keyboard.press("End");
    await page.keyboard.type("   # face the far wall");
    await editor.getByTestId("view-steps").click();

    // simulated: where each step really ended, beside where it was planned to
    await expect(editor.getByTestId("route-sim")).toContainText("Simulated: done", { timeout: BUILD });
    for (let i = 0; i < 4; i++) {
      const [x, y] = ((await steps.nth(i).getAttribute("data-planned")) ?? "").split(",").map(Number);
      expect(await simulatedFrom(editor, i, x, y)).toBeLessThan(3);
    }

    // drag the first step's target: its plan follows at once, its simulated end soon after
    await steps.nth(0).locator(".design-item-head").click();
    await page.mouse.move(...(await onField(canvas, -24, 0)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, -24.6, 6.3)), { steps: 8 });
    await expect(editor.getByTestId("route-drag-readout")).toHaveText("step 1: (-24.6, 6.3)");
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^-24\.60,6\.30,/);
    await page.mouse.up();
    await expect.poll(() => simulatedFrom(editor, 0, -24.6, 6.3), { timeout: 20_000 }).toBeLessThan(3);

    // Undo and Redo take the drag back and put it again, plan and all
    await editor.getByTestId("undo").click();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^-24\.00,0\.00,/);
    await editor.getByTestId("redo").click();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^-24\.60,6\.30,/);

    // saved: every change written in place, the comments kept
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    expect(readFileSync(resolve(WORKSPACE, ROUTE), "utf-8")).toBe(
      [
        "# An autonomous route, for vexsim (its README: Autonomous routes). Numbers are",
        "# LemLib's: inches, and theta in degrees clockwise from +y.",
        "version: 1",
        "name: E2E route",
        "robot: ../../../robots/lemlib_example.yaml   # relative to this file",
        "field: ../../../fields/v5rc_override.yaml",
        "start: [-48, 0, 90]   # chassis.setPose(x, y, theta)",
        "functions: [include/custom/util_funcs.hpp]   # headers whose functions steps can call",
        "steps:",
        "  - {move_to_point: [-24.6, 6.3], timeout: 1600, async: false}",
        "  - {turn_to_heading: 180, timeout: 1000, async: false}   # face the far wall",
        "  - {wait: 250}",
        "  - {call: moveForward, args: {inches: 12, timeout: 1000}}",
        "  - {move_to_point: [0, -47], timeout: 2400, async: false}",
        "",
      ].join("\n"),
    );

    // mirrored for the other side of the field: a copy beside it, open in its own tab
    await editor.getByTestId("mirror-x").click();
    await expect(editor).toHaveAttribute("data-path", MIRRORED);
    await expect(steps.nth(0)).toHaveAttribute("data-planned", /^24\.60,6\.30,/);
    await expect(page.getByTestId(`item-${MIRRORED}`)).toContainText("E2E route (mirrored)");

    // Watch: the route runs on the Simulate page, in the project's own autonomous()
    await page.getByTestId(`page-${ROUTE}`).click();
    await editor.getByTestId("watch").click();
    await expect(page.getByTestId("page-simulate")).toHaveAttribute("aria-selected", "true");
    await expect(page.getByTestId("routine")).toHaveValue(`route:${ROUTE}`);
    await expect(page.getByTestId("console")).toContainText("running the route instead", { timeout: 60_000 });
  } finally {
    for (const path of [ROUTE, MIRRORED]) {
      const file = resolve(WORKSPACE, path);
      if (existsSync(file)) rmSync(file);
    }
  }
});

test("plans a smooth path and an arc whole, shaded by speed: a point dragged, limits set, simulated close", async ({ page }) => {
  test.setTimeout(BUILD + 180_000);
  const route = `${PROJECT}/routes/e2e_motions.yaml`; // made, then deleted
  try {
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E motions");
    await dialog.getByTestId("new-route-project").selectOption(PROJECT);
    await dialog.getByTestId("new-route-robot").selectOption(ROBOT);
    await dialog.getByTestId("new-route-field").selectOption(FIELD);
    await expect(dialog.getByTestId("new-route-path")).toHaveText(route);
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    for (const [box, value] of [["x", "-48"], ["y", "0"], ["theta", "90"]]) {
      await editor.getByTestId(`route-start-${box}`).fill(value);
      await editor.getByTestId(`route-start-${box}`).press("Enter");
    }
    await expect(editor.getByTestId("route-start-theta")).toHaveValue("90");
    await expect(editor.getByTestId("route-start-x")).toHaveValue("-48"); // written in
    const steps = editor.locator("[data-testid^='step-'][data-planned]");

    // vexsim's own motions: a smooth path curving off to the right, then an arc
    await addStep(editor, "ramsete", "ramsete");
    await expect(steps).toHaveCount(1);
    await expect(editor.getByTestId("step-0-time_scaling")).toBeChecked();
    await expect(editor.getByTestId("step-0-c2")).not.toBeChecked();
    // LTV follows it; RAMSETE has two gains to set, and going back to LTV takes them out
    const tracker = editor.getByTestId("step-0-ltv");
    await expect(tracker).toHaveValue("ltv");
    await expect(editor.getByTestId("step-0-b_bar")).toHaveCount(0);
    await tracker.selectOption("ramsete");
    await expect(editor.getByTestId("step-0-b_bar")).toHaveAttribute("placeholder", "2");
    await expect(editor.getByTestId("step-0-zeta")).toHaveAttribute("placeholder", "0.7");
    await editor.getByTestId("step-0-b_bar").fill("4");
    await editor.getByTestId("step-0-b_bar").press("Enter");
    await expect(steps.nth(0).locator(".step-label")).toContainText("RAMSETE · b̄ 4");
    await tracker.selectOption("ltv");
    await expect(editor.getByTestId("step-0-b_bar")).toHaveCount(0);
    await expect(steps.nth(0).locator(".step-label")).not.toContainText("RAMSETE");
    await expect(editor.getByTestId("step-0-max_volts")).toHaveAttribute("placeholder", "10.5");
    await expect(editor.getByTestId("step-0-start_velocity")).toHaveAttribute("placeholder", "auto");
    await expect(editor.getByTestId("step-0-end_velocity")).toHaveAttribute("placeholder", "0");
    await expect(editor.getByTestId("step-0-settle")).toBeChecked();
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "0.00,-24.00,116.57"); // the way its last stretch goes
    await addStep(editor, "arc", "move_arc");
    await expect(steps).toHaveCount(2);
    await editor.getByTestId("step-1-degrees").fill("-90"); // counter-clockwise
    await editor.getByTestId("step-1-degrees").press("Enter");
    await expect(steps.nth(1)).toHaveAttribute("data-planned", "24.15,-15.95,26.57"); // a quarter turn on, 18 in round
    const canvas = editor.getByTestId("route-canvas");
    await expect(canvas).toHaveAttribute("data-trajectories", /^1:\d+\.\d\ds 2:\d+\.\d\ds$/); // each drawn whole, with its speeds
    await expect(editor.getByTestId("step-1-plan")).toContainText("Its plan takes");

    // the drive model they drive with: vexsim's, worked out from the robot
    const drive = editor.getByTestId("route-drive");
    await expect(drive).toContainText("vexsim's, from the robot");
    await expect(drive.getByTestId("route-drive-kV")).toHaveAttribute("placeholder", /^0\.1\d+$/);

    // the path's first point dragged on the field: its plan follows at once
    await steps.nth(0).locator(".design-item-head").click();
    const before = await canvas.getAttribute("data-trajectories");
    await page.mouse.move(...(await onField(canvas, -24, -12)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, -24, -6)), { steps: 4 });
    // the line under the field grows meanwhile (it can wrap as the route is simulated again):
    // the field keeps its size under the drag, so the point stays under the pointer
    const target = await onField(canvas, -24, 0);
    const bar = editor.locator(".route-sim-bar");
    await bar.evaluate((element) => ((element as HTMLElement).style.paddingBottom = "40px"));
    await page.mouse.move(...target, { steps: 4 });
    await expect(editor.getByTestId("route-drag-readout")).toHaveText("step 1, point 1: (-24, 0)");
    await page.mouse.up();
    await bar.evaluate((element) => ((element as HTMLElement).style.paddingBottom = ""));
    await expect(editor.getByTestId("step-0-point-0-y")).toHaveValue("0");
    await expect(canvas).not.toHaveAttribute("data-trajectories", before!);
    await expect(steps.nth(0)).toHaveAttribute("data-planned", "0.00,-24.00,135.00");
    await expect(steps.nth(1)).toHaveAttribute("data-planned", "25.46,-24.00,45.00"); // the arc goes on from there

    // its own top speed and timeout, and a gentler limit on turning for both
    await drive.locator("summary").click();
    for (const [box, value] of [["step-0-max_velocity", "40"], ["step-0-timeout", "5000"], ["route-drive-max_lateral_accel", "10"]]) {
      await editor.getByTestId(box).fill(value);
      await editor.getByTestId(box).press("Enter");
    }
    await expect(steps.locator(".step-label")).toHaveText(["Smooth path through (-24, 0), (0, -24) · max 40 in/s · waits", "Arc 90° counter-clockwise, radius 18 in · waits"]);
    await expect(drive).toContainText("its own numbers, and vexsim's for the rest");

    // simulated: each ends close to where it's planned to
    await expect(editor.getByTestId("route-sim")).toContainText("Simulated: done", { timeout: BUILD });
    for (let i = 0; i < 2; i++) {
      const [x, y] = ((await steps.nth(i).getAttribute("data-planned")) ?? "").split(",").map(Number);
      expect(await simulatedFrom(editor, i, x, y)).toBeLessThan(3);
      await expect(editor.getByTestId(`step-word-${i}`)).toHaveCount(0); // (it ended as it should: no word for that)
    }
    // step by step, each says how it went by its own account, beside where the robot really was
    await editor.getByTestId("route-run").locator("summary").click();
    const table = editor.getByTestId("route-run-table");
    await expect(table.locator("thead th").nth(7)).toHaveText("By its own account");
    for (const row of [1, 2]) await expect(editor.getByTestId(`route-run-${row}`).locator("td").nth(7)).toHaveText(/^\d+\.\d in off, \d+\.\d in\/s(, \d+\.\d in behind)?$/);
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toHaveText("Saved.");
    const saved = readFileSync(resolve(WORKSPACE, route), "utf-8");
    expect(saved).toMatch(/\n {2}- \{ramsete: \[\[-24, 0\], \[0, -24\]\], timeout: 5000, async: false, max_velocity: 40\}\n {2}- \{move_arc: \[18, -90\], timeout: \d+, async: false\}\n/);
    expect(saved).toContain("\ndrive: {max_lateral_accel: 10}\n");
  } finally {
    const file = resolve(WORKSPACE, route);
    if (existsSync(file)) rmSync(file);
  }
});

test("a route's drive model is offered before its first arc, and a drive: written is shown and taken out", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_drive.yaml`; // made, then deleted
  const file = resolve(WORKSPACE, route);
  writeFileSync(
    file,
    [
      "version: 1",
      "name: E2E drive",
      "robot: ../../../robots/lemlib_example.yaml",
      "field: e2e_no_field.yaml   # (none: an error, so it isn't simulated here)",
      "start: [-48, -24, 90]",
      "functions: []",
      "drive: {kS: 1.2}   # no arc or smooth path uses it",
      "steps:",
      "  - {move_to_point: [-24, -24], timeout: 2000}",
      "",
    ].join("\n"),
  );
  try {
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    const panel = editor.getByTestId("route-drive");
    await expect(panel.locator("summary")).toHaveText("Drive model for its arcs and smooth paths: its own numbers, and vexsim's for the rest");
    await expect(editor.getByTestId("route-drive-kS")).toHaveValue("1.2");
    await editor.getByTestId("route-drive-remove").click(); // the drive: line goes
    await expect(panel.locator("summary")).toHaveText("Drive model for its arcs and smooth paths: vexsim's, from the robot (for an arc or a smooth path, when it has one)");
    await expect(editor.getByTestId("route-drive-remove")).toHaveCount(0);
    await expect(editor.getByTestId("route-drive-kS")).toHaveValue("");
    // a number before any arc: the section is written, ready for one
    await panel.locator("summary").click();
    await editor.getByTestId("route-drive-kS").fill("1.5");
    await editor.getByTestId("route-drive-kS").press("Enter");
    await expect(editor.getByTestId("route-drive-remove")).toBeVisible();
    await editor.getByTestId("view-yaml").click();
    await expect(editor.locator(".cm-line", { hasText: "drive:" })).toHaveCount(1);
    await expect(editor.locator(".cm-line", { hasText: "kS: 1.5" })).toHaveCount(1);
  } finally {
    rmSync(file, { force: true });
  }
});

test("draws a turn of the team's own as its comment says, and drags the point it faces and its heading", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_turns.yaml`; // made, then deleted, and the header its calls' functions are in
  const header = resolve(WORKSPACE, PROJECT, "include/custom/turns.hpp");
  writeFileSync(header, "#pragma once\n// vexsim: turn_to_point(x, y)\nvoid lookAt(float x, float y, int timeout = 800);\n// vexsim: turn_to_heading(theta)\nvoid face(float theta, int timeout = 800);\n");
  const steps = ["  - {call: lookAt, args: {x: -48, y: 24}}   # up", "  - {call: face, args: {theta: 90}}"];
  writeFileSync(resolve(WORKSPACE, route), ["version: 1", "name: E2E turns", "robot: ../../../robots/lemlib_example.yaml", "start: [-48, -24, 90]", "functions: [include/custom/turns.hpp]", "steps:", ...steps, ""].join("\n"));
  try {
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.getByTestId("auto-simulate").uncheck(); // (nothing here is run: the functions are only declared)
    const rows = editor.locator("[data-testid^='step-'][data-planned]");
    await expect(rows.nth(0)).toHaveAttribute("data-planned", "-48.00,-24.00,0.00"); // it faces the point, where it is
    await expect(rows.nth(1)).toHaveAttribute("data-planned", "-48.00,-24.00,90.00");
    const canvas = editor.getByTestId("route-canvas");
    const readout = editor.getByTestId("route-drag-readout");
    const drag = async (from: [number, number], to: [number, number], says: string) => {
      await page.mouse.move(...from);
      await page.mouse.down();
      await page.mouse.move(...to, { steps: 6 });
      await expect(readout).toHaveText(says);
      await page.mouse.up();
      await expect(readout).toBeHidden();
    };
    await rows.nth(0).click();
    await drag(await onField(canvas, -48, 24), await onField(canvas, -24, -24), "step 1: (-24, -24)");
    await expect(rows.nth(0)).toHaveAttribute("data-planned", "-48.00,-24.00,90.00");
    // the heading's handle is past the robot's front: turned to face up the field
    await rows.nth(1).click();
    const [cx, cy] = await onField(canvas, -48, -24);
    const [scale] = ((await canvas.getAttribute("data-view")) ?? "1").split(",").map(Number);
    await drag([cx + 7.5 * scale + 18, cy], [cx, cy - 60], "step 2: θ 0°");
    await expect(rows.nth(1)).toHaveAttribute("data-planned", "-48.00,-24.00,0.00");
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
    expect(readFileSync(resolve(WORKSPACE, route), "utf-8")).toContain("  - {call: lookAt, args: {x: -24, y: -24}}   # up\n  - {call: face, args: {theta: 0}}\n");
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
    rmSync(header, { force: true });
  }
});

/** What e2e/keys/route.json says of each thing a route's file can say (a key each: `route.name`,
 * `drive.kS`, `step.move_arc` and `step.move_arc.max_volts`): the control that sets it, by its
 * accessible name, what's done to it, and what its YAML has after. In order: a step's rows
 * follow the one that adds it. tests/test_app_covers.py holds the table to every key there is. */
interface KeyRow {
  key: string;
  control: string;
  do: "fill" | "select" | "check" | "uncheck";
  value?: string;
  writes?: string;
  takes_out?: string; // (the control's way to a key's default: it's left out)
}
const ROUTE_KEYS: KeyRow[] = JSON.parse(readFileSync(resolve(import.meta.dirname, "keys/route.json"), "utf-8"));

test("every key a route can have is set by its control, and written in its place", async ({ page }) => {
  test.setTimeout(180_000);
  const route = `${PROJECT}/routes/e2e_keys.yaml`; // made, then deleted, and the header its call's function is in
  const header = resolve(WORKSPACE, PROJECT, "include/custom/keys.hpp");
  writeFileSync(header, "#pragma once\nenum class Claw { OPEN, SHUT };\nvoid hold(Claw claw, float inches, int timeout = 500, bool firmly = true);\n");
  writeFileSync(
    resolve(WORKSPACE, route),
    [
      "version: 1",
      "name: E2E keys",
      "robot: ../../../robots/lemlib_example.yaml",
      "field: e2e_no_field.yaml   # (none: an error, so it isn't simulated here)",
      "start: [-48, 0, 90]",
      "functions: []",
      "steps: []",
      "",
    ].join("\n"),
  );
  try {
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.locator(".route-headers > summary").scrollIntoViewIfNeeded(); // (open: it has no functions yet)
    await editor.getByTestId("route-drive").locator("summary").click();
    let text = readFileSync(resolve(WORKSPACE, route), "utf-8");
    /** The text where a key is written: the last step's own lines, or all of the file but its steps. */
    const STEP = /^ {2}- .*(\n {4}.*)*/gm;
    const place = (key: string) => (key.startsWith("step.") ? (text.match(STEP)?.at(-1) ?? "") : text.replace(STEP, ""));
    for (const row of ROUTE_KEYS) {
      const adds = row.control === "Add a step";
      const within = adds ? editor.getByTestId("route-panel") : row.key.startsWith("step.") ? editor.locator('[data-testid^="step-form-"]') : row.key.startsWith("drive.") ? editor.getByTestId("route-drive") : editor.getByTestId("route-panel").locator("section").first();
      const control = within.getByLabel(row.control);
      if (row.writes && !adds) expect(place(row.key), `${row.key}, before ${row.control}`).not.toContain(row.writes);
      const written = page.waitForResponse((response) => response.url().endsWith("/api/route/patch"));
      if (row.do === "fill") {
        await control.fill(row.value!);
        await control.press("Enter");
      } else if (row.do === "select") await control.selectOption(row.value!);
      else await control.click(); // (a box: ticked once the server has written it)
      const steps = text.match(/^ {2}- /gm)?.length ?? 0;
      text = ((await (await written).json()) as { text: string }).text;
      if (row.writes) expect(place(row.key), `${row.key}, by ${row.control}`).toContain(row.writes);
      if (row.takes_out) expect(place(row.key), `${row.key}, by ${row.control}`).not.toContain(row.takes_out);
      if (adds) await expect(editor.getByTestId(`step-form-${steps}`)).toBeVisible(); // the step added, its form open
    }
    // all of it saved, and its line there to compare: every option of a smooth path at once
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
    const saved = readFileSync(resolve(WORKSPACE, route), "utf-8");
    expect(saved).toBe(text);
    expect(saved).toContain("version: 1\nname: Every key\nrobot: ../../../../examples/robots/full_omni_6m.yaml\nfield: ../../../../examples/fields/v5rc_override.yaml   # (none: an error, so it isn't simulated here)\nstart: [-50, -12, 45]\n");
    expect(saved.match(/^ {2}- /gm)).toHaveLength(ROUTE_KEYS.filter((row) => row.control === "Add a step").length);
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
    rmSync(header, { force: true });
  }
});

test("puts a point between two of a path's, and moves a point sooner or later", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_points.yaml`; // made, then deleted
  const file = resolve(WORKSPACE, route);
  writeFileSync(
    file,
    [
      "version: 1",
      "name: E2E points",
      "robot: ../../../robots/lemlib_example.yaml",
      "field: e2e_no_field.yaml   # (none: an error, so it isn't simulated here)",
      "start: [-48, -24, 90]",
      "functions: []",
      "steps:",
      "  - {ramsete: [[-24, -24], [0, -24]], timeout: 3000}",
      "",
    ].join("\n"),
  );
  const point = (editor: Locator, k: number) => Promise.all([editor.getByTestId(`step-0-point-${k}-x`).inputValue(), editor.getByTestId(`step-0-point-${k}-y`).inputValue()]);
  try {
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.getByTestId("step-0").click(); // its form
    await editor.getByTestId("step-0-point-1-insert").click(); // halfway between the two
    await expect(editor.getByTestId("step-0-point-2-x")).toHaveValue("0");
    expect(await point(editor, 1)).toEqual(["-12", "-24"]);
    await editor.getByTestId("step-0-point-0-insert").click(); // halfway from where it starts
    await expect(editor.getByTestId("step-0-point-3-x")).toHaveValue("0");
    expect(await point(editor, 0)).toEqual(["-36", "-24"]);
    await expect(editor.getByTestId("step-0-point-0-up")).toBeDisabled();
    await editor.getByTestId("step-0-point-0-down").click(); // one later
    await expect(editor.getByTestId("step-0-point-1-x")).toHaveValue("-36");
    expect(await point(editor, 0)).toEqual(["-24", "-24"]);
    await expect(editor.getByTestId("step-0-point-3-down")).toBeDisabled();
    await editor.getByTestId("view-yaml").click();
    await expect(editor.locator(".cm-line", { hasText: "{ramsete: [[-24, -24], [-36, -24], [-12, -24], [0, -24]], timeout: 3000}" })).toHaveCount(1);
  } finally {
    rmSync(file, { force: true });
  }
});

test("lists a header the route names that isn't one the project offers, to untick; and adds any header by its path", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_headers.yaml`; // made, then deleted
  const file = resolve(WORKSPACE, route);
  writeFileSync(
    file,
    [
      "version: 1",
      "name: E2E headers",
      "robot: ../../../robots/lemlib_example.yaml",
      "field: e2e_no_field.yaml   # (none: an error, so it isn't simulated here)",
      "start: [-48, -24, 90]",
      "functions: [include/main.h, include/custom/util_funcs.hpp]   # main.h: not offered",
      "steps: []",
      "",
    ].join("\n"),
  );
  try {
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.locator(".route-headers summary").click();
    const main = editor.getByTestId("header-include/main.h");
    await expect(main).toBeChecked();
    await main.click(); // taken out of functions (once the server has written it)
    await expect(main).toHaveCount(0); // (not offered: gone from the list with it)
    await expect(editor.getByTestId("header-include/custom/util_funcs.hpp")).toBeChecked();
    await editor.getByTestId("route-header-other").fill("include/main.h");
    await editor.getByTestId("route-header-add").click();
    await expect(main).toBeChecked();
    await editor.getByTestId("view-yaml").click();
    await expect(editor.locator(".cm-line", { hasText: "functions: [include/custom/util_funcs.hpp, include/main.h]" })).toHaveCount(1);
  } finally {
    rmSync(file, { force: true });
  }
});

test("asks a project with both libraries whose motions a new route's are: FBLib's a routine, LemLib's a route", async ({ page }) => {
  // a copy of LemLib's template that holds FBLib too (its header): made, then deleted
  const project = "examples/pros_projects/e2e_both_libraries";
  const folder = resolve(WORKSPACE, project);
  cpSync(resolve(WORKSPACE, "examples/pros_projects/lemlib_template"), folder, { recursive: true });
  mkdirSync(resolve(folder, "include/FBLib"), { recursive: true });
  writeFileSync(resolve(folder, "include/FBLib/Chassis.hpp"), "#pragma once\n");
  const route = `${project}/routes/e2e_both.yaml`;
  try {
    await expect(page.getByTestId(`item-${project}`)).toHaveCount(1, { timeout: 15_000 }); // listed
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E both");
    await dialog.getByTestId("new-route-project").selectOption(PROJECT); // LemLib's alone: not asked
    await expect(dialog.getByTestId("new-route-library")).toHaveCount(0);
    await dialog.getByTestId("new-route-project").selectOption(project);
    await dialog.getByTestId("new-route-robot").selectOption(ROBOT);
    // FBLib's: a routine in its C++, unless LemLib's route is asked for
    await expect(dialog.getByTestId("new-route-library")).toHaveValue("fblib");
    await expect(dialog.getByTestId("new-route-path")).toContainText("A routine in the project's auton file");
    await dialog.getByTestId("new-route-library").selectOption("lemlib");
    await expect(dialog.getByTestId("new-route-path")).toHaveText(route);
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    expect(readFileSync(resolve(WORKSPACE, route), "utf-8")).not.toContain("library:");
    // a route's motions are LemLib's: no Library to switch (an FBLib routine is C++)
    await expect(editor.getByTestId("route-library")).toHaveCount(0);
    await addStep(editor, "move to pose", "move_to_pose");
    await expect(editor.locator("[data-testid^='step-'][data-planned]")).toHaveCount(1);
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("opens a routine whose start the function it calls first sets: drawn there, read-only, and an FBLib that can't run it says so", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_start"; // made, then deleted
  const folder = resolve(WORKSPACE, project);
  for (const [file, text] of Object.entries(STAND_IN)) {
    mkdirSync(resolve(folder, file, ".."), { recursive: true });
    writeFileSync(resolve(folder, file), text);
  }
  const autons = `${project}/src/robot/autons.cpp`;
  const item = `${autons}#routine=Right side`;
  try {
    await expect(page.getByTestId(`item-${item}`)).toContainText("from before it could run a routine by its name", { timeout: 15_000 });
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", item);
    // its FBLib can't run it by name: an error, so it isn't run (nor built)
    await expect(editor.getByTestId("route-state")).toHaveText("1 error, 0 warnings");
    await expect(editor.getByTestId("watch")).toBeDisabled();
    // its start is startRight()'s setPose: shown, not the routine's own to change
    await expect(editor.getByTestId("routine-start-from")).toContainText("startRight()");
    for (const [box, value] of [["x", "-57"], ["y", "6.75"], ["theta", "270"]]) {
      await expect(editor.getByTestId(`route-start-${box}`)).toHaveValue(value);
      await expect(editor.getByTestId(`route-start-${box}`)).toHaveAttribute("readonly", "");
    }
    await expect(editor.getByTestId("routine-no-start")).toHaveCount(0);
    await expect(editor.getByTestId("routine-start-here")).toHaveCount(0);
    // on the field it doesn't drag: a press there grabs nothing
    const canvas = editor.getByTestId("route-canvas");
    await page.mouse.move(...(await onField(canvas, -57, 6.75)));
    await page.mouse.down();
    await page.mouse.move(...(await onField(canvas, -50, 6.75)), { steps: 6 });
    await expect(editor.getByTestId("route-drag-readout")).toBeHidden();
    await page.mouse.up();
    expect(readFileSync(resolve(WORKSPACE, autons), "utf-8")).toBe(STAND_IN["src/robot/autons.cpp"]);
    // its C++, in color: what reads it loads with the first routine opened
    await editor.getByTestId("view-yaml").click();
    await expect(editor.getByTestId("cpp-editor").locator(".cm-line", { hasText: "void rightSide() {" }).locator("span").first()).toHaveText("void");
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("shows what a routine's target is where it's written as code, and changes it there", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_coded"; // made, then deleted
  const files: Record<string, string> = {
    ...STAND_IN,
    "include/FBLib/Chassis.hpp": STAND_IN["include/FBLib/Chassis.hpp"].replace(
      "    void setPose(",
      `    MotionResult moveThrough(const std::vector<Pose>& points, float timeout = 0, const MoveToPointParams& params = {}, bool async = false);
    MotionResult movePlannedArc(float radius, float degrees, float timeout = 0, const MoveToPointParams& params = {}, bool async = false);
    void waitUntilTurned(float degrees);
    void setPose(`,
    ),
    "src/robot/autons.cpp": STAND_IN["src/robot/autons.cpp"].replace(
      "    chassis.moveToPoint(-35.0f, 14.0f, 2000);\n",
      `    chassis.movePlannedArc(18.0f, AROUND, 2000);
    chassis.waitUntilTurned(AROUND / 2);
    chassis.moveThrough(CORNER, 2500);
    chassis.moveToPoint(-35.0f, 14.0f, 2000, FAST);
`,
    ),
  };
  for (const [file, text] of Object.entries(files)) {
    mkdirSync(resolve(WORKSPACE, project, file, ".."), { recursive: true });
    writeFileSync(resolve(WORKSPACE, project, file), text);
  }
  const item = `${project}/src/robot/autons.cpp#routine=Right side`;
  try {
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    const label = (k: number) => steps.nth(k).locator(".step-label");
    /** The selected step's box `id` has `was`, and takes \`value\`. */
    const change = async (id: string, was: string, value: string) => {
      const box = editor.getByTestId(`step-code-${id}`);
      await expect(box).toHaveValue(was);
      await box.fill(value);
      await box.press("Enter");
    };
    await label(1).click(); // (step 1 calls startRight())
    await expect(editor.getByTestId("step-code-target[0]")).toHaveValue("18");
    await change("target[1]", "AROUND", "AROUND * 2");
    await expect(label(1)).toHaveText("movePlannedArc AROUND * 2°, radius 18 in timeout 2000");
    await change("target[1]", "AROUND * 2", "90"); // a number, so they both are
    await expect(editor.getByTestId("step-target-0")).toHaveValue("18");
    await expect(editor.getByTestId("step-target-1")).toHaveValue("90");
    await label(2).click();
    await change("target[0]", "AROUND / 2", "45");
    await expect(editor.getByTestId("step-wait")).toHaveValue("45");
    await label(3).click();
    await change("target", "CORNER", "{{-24, 24}, {-12, 48}}");
    await expect(editor.getByLabel("Point 2 y (in)")).toHaveValue("48");
    // backwards or not, it ends on its point: drawn there, with a ? for how it faces then
    await expect(steps.nth(4)).toHaveAttribute("data-planned", /^-35\.00,14\.00,/);
    await expect(editor.getByTestId("step-end-4").locator("span").first()).toHaveAttribute("title", /^How it goes, or ends facing, is written as code/);
  } finally {
    rmSync(resolve(WORKSPACE, project), { recursive: true, force: true });
  }
});

test("renames a routine in the maker: its tab, the address and opening it again follow the new name", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_rename"; // made, then deleted
  const folder = resolve(WORKSPACE, project);
  for (const [file, text] of Object.entries(STAND_IN)) {
    mkdirSync(resolve(folder, file, ".."), { recursive: true });
    writeFileSync(resolve(folder, file), text);
  }
  const autons = `${project}/src/robot/autons.cpp`;
  const before = `${autons}#routine=Right side`;
  const after = `${autons}#routine=Right far`;
  try {
    await expect(page.getByTestId(`item-${before}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${before}`).click();
    await page.getByTestId(`edit-${before}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", before);
    await editor.getByTestId("route-name").fill("Right far");
    await editor.getByTestId("route-name").press("Enter");
    // the tab and the address take the new name, unsaved as it is
    await expect(page.getByTestId(`page-${after}`)).toHaveText(/^Right far/);
    await expect(page.getByTestId(`page-${before}`)).toHaveCount(0);
    await expect(editor).toHaveAttribute("data-path", after);
    await expect(page).toHaveURL(/routine=Right%20far$/);
    await expect(editor.getByTestId("route-name")).toHaveValue("Right far");
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
    expect(readFileSync(resolve(WORKSPACE, autons), "utf-8")).toContain('FBLIB_AUTON("Right far", rightFar);');
    // away and back by its tab, and from the workspace: the one editor, under its new name
    await page.getByTestId("page-simulate").click();
    await page.getByTestId(`page-${after}`).click();
    await expect(editor).toHaveAttribute("data-path", after);
    await expect(page.getByTestId(`item-${after}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${after}`).click();
    await page.getByTestId(`edit-${after}`).click();
    await expect(page.locator(`[data-testid^="page-${autons}"]`)).toHaveCount(1);
    // the address shows it again after a reload
    await page.reload();
    await expect(page.locator('[data-testid="route-editor"]:not([hidden])')).toHaveAttribute("data-path", after);
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("a routine renamed in the maker keeps its place in the run bar: by its new name once it's saved, not before; another project's stays", async ({ page }) => {
  const projects = ["e2e_routine_picked", "e2e_routine_other"].map((name) => `examples/pros_projects/${name}`); // made, then deleted
  for (const project of projects) {
    for (const [file, text] of Object.entries(STAND_IN)) {
      mkdirSync(resolve(WORKSPACE, project, file, ".."), { recursive: true });
      writeFileSync(resolve(WORKSPACE, project, file), text);
    }
  }
  const [project, other] = projects;
  const autons = `${project}/src/robot/autons.cpp`;
  const tab = (name: string) => page.getByTestId(`page-${autons}#routine=${name}`);
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  const routine = page.getByTestId("routine");
  /** The Routine the run bar has picked: its value, and its option as it reads. */
  const picked = () => routine.evaluate((list: HTMLSelectElement) => [list.value, list.selectedOptions[0]?.textContent ?? ""]);
  const rename = async (name: string) => {
    await editor.getByTestId("route-name").fill(name);
    await editor.getByTestId("route-name").press("Enter");
    await expect(tab(name)).toBeVisible();
  };
  const save = async () => {
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
  };
  const OLD = ["robot::rightSide", "Right side"];
  const NEW = ["robot::rightFar", "Right far"];
  try {
    const item = `${autons}#routine=Right side`;
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId("program").selectOption(project);
    await routine.selectOption({ label: "Right side" });
    expect(await picked()).toEqual(OLD);
    // the same routine by its selector's name, as a saved run's environment gives it
    await page.locator("details.more:not(.settings) summary").click();
    await page.getByTestId("env").fill("FBLIB_MCL=off\nFBLIB_AUTON=Right side");
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    await expect(editor).toHaveAttribute("data-path", item);

    // not saved: the file has the old name still, and so has the run bar
    await rename("Right far");
    expect(await picked()).toEqual(OLD);
    // undone: the routine reads by the name it has again, in its tab too; and Revert does the same
    await editor.getByTestId("undo").click();
    await expect(tab("Right side")).toBeVisible();
    await expect(editor.getByTestId("route-name")).toHaveValue("Right side");
    await editor.getByTestId("redo").click();
    await expect(tab("Right far")).toBeVisible();
    await editor.getByRole("button", { name: "Revert" }).click();
    await expect(tab("Right side")).toBeVisible();
    expect(await picked()).toEqual(OLD);

    // saved: the run bar has its new name, in the environment too, and the start it had
    await rename("Right far");
    await save();
    await expect.poll(picked).toEqual(NEW);
    await expect(page.getByTestId("env")).toHaveValue("FBLIB_MCL=off\nFBLIB_AUTON=Right far");
    // undone after the save, and saved: back to the old one, once it's saved
    await editor.getByTestId("undo").click();
    await expect(tab("Right side")).toBeVisible();
    expect(await picked()).toEqual(NEW);
    await save();
    await expect.poll(picked).toEqual(OLD);

    // renamed, and the file changed on disk meanwhile: the file's own is taken, by the name it has
    await rename("Right far");
    writeFileSync(resolve(WORKSPACE, autons), readFileSync(resolve(WORKSPACE, autons), "utf-8").replace("2000", "2100"));
    await editor.getByTestId("save-route").click();
    await editor.getByRole("button", { name: "Load the file's" }).click();
    await expect(tab("Right side")).toBeVisible();
    await expect(editor.locator(".step-label").nth(1)).toContainText("2100");
    problems = problems.filter((problem) => !/^Failed to load resource: .* 409 /.test(problem)); // (the save refused, as the page logs it)
    expect(await picked()).toEqual(OLD);

    // another project's routine of the same name, picked: a rename in this one isn't its own
    await page.getByTestId("page-simulate").click();
    await page.getByTestId("program").selectOption(other);
    await routine.selectOption({ label: "Right side" });
    await tab("Right side").click();
    await rename("Right far");
    await save();
    await expect(page.getByTestId(`item-${autons}#routine=Right far`)).toHaveCount(1, { timeout: 15_000 }); // (listed again)
    expect(await picked()).toEqual(OLD);
    await expect(page.getByTestId("env")).toHaveValue("FBLIB_MCL=off\nFBLIB_AUTON=Right side");
  } finally {
    for (const project of projects) rmSync(resolve(WORKSPACE, project), { recursive: true, force: true });
  }
});

test("a rename, saved, says which saved runs and sweeps have the old name, and writes the new one there when asked", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_picked"; // made, then deleted
  for (const [file, content] of Object.entries(STAND_IN)) {
    mkdirSync(resolve(WORKSPACE, project, file, ".."), { recursive: true });
    writeFileSync(resolve(WORKSPACE, project, file), content);
  }
  const saved = resolve(WORKSPACE, ".vexsim", "launch.yaml"); // the repository's: put back as it was after
  const before = readFileSync(saved, "utf-8");
  const mine = `
  # the team's, with words of its own
  - name: 'E2E: right'
    robot: examples/robots/lemlib_example.yaml
    program: ${project}
    env: {FBLIB_AUTON: Right side}  # as the selector lists it
  - {name: 'E2E: by function', robot: examples/robots/lemlib_example.yaml, program: ${project}, routine: 'robot::rightSide'}
  - {name: 'E2E: another', robot: examples/robots/lemlib_example.yaml, program: examples/pros_projects/minimal_pros4, env: {FBLIB_AUTON: Right side}}
`;
  writeFileSync(saved, before + mine);
  const swept = resolve(WORKSPACE, ".vexsim", "sweeps.yaml");
  const sweepsBefore = readFileSync(swept, "utf-8");
  const sweeps = `
  - name: 'E2E: sides'
    runs: ['E2E: right']
    vary:
      FBLIB_AUTON: [Right side, Left side]  # ours, each night
  - {name: 'E2E: theirs', runs: ['E2E: another'], vary: {FBLIB_AUTON: [Right side]}}
`;
  writeFileSync(swept, sweepsBefore + sweeps);
  const item = `${project}/src/robot/autons.cpp#routine=Right side`;
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  const [ask, notice] = [editor.getByTestId("old-name-saved"), editor.getByTestId("route-notice")];
  const values = page.getByTestId("vary-values");
  const rename = async (name: string) => {
    await editor.getByTestId("route-name").fill(name);
    await editor.getByTestId("route-name").press("Enter");
    await expect(page.getByTestId(`page-${project}/src/robot/autons.cpp#routine=${name}`)).toBeVisible();
    await editor.getByTestId("save-route").click();
    await expect(notice).toContainText("Saved");
  };
  try {
    await page.reload();
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId("page-sweeps").click(); // (open already, with the file as it was)
    await page.getByTestId("sweep-pick").selectOption("E2E: sides");
    await expect(values).toHaveValue("Right side, Left side");
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    await expect(editor.getByTestId("route-name")).toHaveValue("Right side");
    await rename("Right far");
    await expect(ask).toContainText("2 saved runs and a saved sweep still have its old name: E2E: right, E2E: by function; E2E: sides.");
    expect([readFileSync(saved, "utf-8"), readFileSync(swept, "utf-8")]).toEqual([before + mine, sweepsBefore + sweeps]); // the team's files: nothing's written unasked
    await ask.getByRole("button", { name: "Change them to Right far" }).click();
    await expect(notice).toHaveText("Wrote Right far into .vexsim/launch.yaml, in E2E: right, E2E: by function, and into .vexsim/sweeps.yaml, in E2E: sides.");
    await expect(notice).toBeFocused(); // (the button has gone: the keyboard hasn't)
    await expect(ask).toHaveCount(0);
    const written = mine.replace("{FBLIB_AUTON: Right side}  #", "{FBLIB_AUTON: Right far}  #").replace("robot::rightSide", "robot::rightFar");
    expect(readFileSync(saved, "utf-8")).toBe(before + written);
    expect(readFileSync(swept, "utf-8")).toBe(sweepsBefore + sweeps.replace("[Right side, Left side]", "[Right far, Left side]"));
    // the Sweeps page has it too, so a save there doesn't put the old one back
    await page.getByTestId("page-sweeps").click();
    await expect(values).toHaveValue("Right far, Left side");
    await page.getByTestId(`page-${project}/src/robot/autons.cpp#routine=Right far`).click();

    // renamed again, and let be: the run bar has them as the file does
    await rename("Right further");
    await expect(ask).toContainText("2 saved runs and a saved sweep still have its old name");
    await page.getByTestId("page-simulate").click();
    await page.getByTestId("config").selectOption("E2E: right");
    await page.locator("details.more:not(.settings) summary").click();
    await expect(page.getByTestId("env")).toHaveValue("FBLIB_AUTON=Right far");
  } finally {
    writeFileSync(saved, before);
    writeFileSync(swept, sweepsBefore);
    rmSync(resolve(WORKSPACE, project), { recursive: true, force: true });
  }
});

test("a routine renamed to make room for a new one of its old name stays the one its tab has", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_replaced"; // made, then deleted
  for (const [file, text] of Object.entries(STAND_IN)) {
    mkdirSync(resolve(WORKSPACE, project, file, ".."), { recursive: true });
    writeFileSync(resolve(WORKSPACE, project, file), text);
  }
  const autons = `${project}/src/robot/autons.cpp`;
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  const at = (name: string) => expect(editor).toHaveAttribute("data-path", `${autons}#routine=${name}`);
  const save = async () => {
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
  };
  const FRESH = 'void rightSide() {\n    startRight();\n    chassis.moveToPoint(-10.0f, 10.0f, 1000);\n}\nFBLIB_AUTON("Right side", rightSide);\n\n';
  try {
    const item = `${autons}#routine=Right side`;
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId("program").selectOption(project);
    await page.getByTestId("routine").selectOption({ label: "Right side" });
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    await at("Right side");
    await editor.getByTestId("route-name").fill("Right old");
    await editor.getByTestId("route-name").press("Enter");
    await at("Right old");
    await save();

    // a new "Right side" typed above it in the C++ view, then the name Right old is listed by
    await editor.getByTestId("view-yaml").click();
    await editor.locator(".cm-line", { hasText: "void rightOld()" }).click();
    await page.keyboard.press("Home");
    await page.keyboard.insertText(FRESH);
    await expect(editor.locator(".cm-line", { hasText: 'FBLIB_AUTON("Right side"' })).toHaveCount(1);
    await editor.locator(".cm-line", { hasText: 'FBLIB_AUTON("Right old"' }).click();
    await page.keyboard.press("Home");
    for (let k = 0; k < 'FBLIB_AUTON("Right old'.length; k++) await page.keyboard.press("ArrowRight");
    await page.keyboard.type("er");
    await at("Right older"); // (by its function: rightOld)
    await save();
    await expect.poll(() => page.getByTestId("routine").evaluate((list: HTMLSelectElement) => [list.value, list.selectedOptions[0]?.textContent ?? ""])).toEqual(["robot::rightOld", "Right older"]);

    // renamed here and not saved, with the file changed on disk: the file's own is the one it was
    // saved as, not the one that has its first name now
    await editor.getByTestId("view-steps").click();
    await editor.getByTestId("route-name").fill("Right oldest");
    await editor.getByTestId("route-name").press("Enter");
    await at("Right oldest");
    writeFileSync(resolve(WORKSPACE, autons), readFileSync(resolve(WORKSPACE, autons), "utf-8").replace("2000", "2100"));
    await editor.getByTestId("save-route").click();
    await editor.getByRole("button", { name: "Load the file's" }).click();
    await at("Right older");
    await expect(editor.locator(".step-label").nth(1)).toContainText("2100");
    problems = problems.filter((problem) => !/^Failed to load resource: .* 409 /.test(problem)); // (the save refused, as the page logs it)
    // a slip as it's typed (a brace too many) doesn't turn the tab into the other one either
    await editor.getByTestId("view-yaml").click();
    await editor.locator(".cm-line", { hasText: "chassis.moveToPoint(-35.0f, 14.0f, 2100);" }).click();
    await page.keyboard.press("End");
    const checked = page.waitForResponse((response) => response.url().endsWith("/api/route/check"));
    await page.keyboard.type(" {");
    await checked;
    await page.keyboard.press("Backspace");
    await expect(editor.getByTestId("route-notice")).toBeVisible();
    await at("Right older");
  } finally {
    rmSync(resolve(WORKSPACE, project), { recursive: true, force: true });
  }
});

test("converts an FBLib route from before FBLib's routines were C++: the change shown first, then written, and the routine opened", async ({ page }) => {
  const project = "examples/pros_projects/e2e_route_convert"; // made, then deleted
  const autons = `${project}/src/robot/autons.cpp`;
  const { route, text } = makeOldFblibRoute(project);
  try {
    await page.getByTestId("robot").selectOption("examples/robots/full_omni_6m.yaml");
    await page.getByTestId("field-select").selectOption("examples/fields/v5rc_empty.yaml");
    await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${route}`).click();
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await expect(editor.getByTestId("route-panel")).toContainText("Convert… (above) writes it there as a routine");
    await expect(editor.getByTestId("export")).toHaveCount(0); // (nothing to export it as)
    await editor.getByTestId("convert").click();
    const dialog = page.getByTestId("convert-dialog");
    await expect(dialog.getByTestId("convert-routine")).toHaveText('twoPins(), registered as "Two pins"');
    await expect(dialog.getByTestId("convert-file-src/robot/autons.cpp")).toHaveAttribute("data-state", "changed");
    const call = "chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false, .maxSpeed = 60.0f});";
    await expect(dialog.locator(".export-diff .added", { hasText: call })).toBeVisible(); // the change, open to read
    await expect(dialog.getByTestId("convert-note")).toContainText("routes/two_pins.yaml is left as it was: delete it once the routine runs as the route did");
    // Escape puts it away, the keyboard back on what opened it, and nothing's written
    await page.keyboard.press("Escape");
    await expect(dialog).toHaveCount(0);
    await expect(editor.getByTestId("convert")).toBeFocused();
    expect(readFileSync(resolve(WORKSPACE, autons), "utf-8")).toBe(STAND_IN["src/robot/autons.cpp"]);
    await editor.getByTestId("convert").click();
    // once it's being written it's too late to put away: the dialog stays until it's done
    let go = () => {};
    const held = new Promise<void>((resolve) => (go = resolve));
    await page.route("**/api/routes/convert", async (request) => {
      if (request.request().method() === "POST") await held;
      await request.continue();
    });
    await dialog.getByTestId("convert-write").click();
    await expect(dialog.getByTestId("convert-write")).toHaveText("Converting…");
    await expect(dialog.getByTestId("convert-close")).toBeDisabled();
    await page.keyboard.press("Escape");
    await expect(dialog).toBeVisible();
    go();
    // written, listed, and open in the maker
    await expect(editor).toHaveAttribute("data-path", `${autons}#routine=Two pins`);
    await expect(editor.locator(".step-label")).toHaveText([/^moveToPoint \(35, 14\)/, "wait 300 ms"]);
    await expect(page.getByTestId(`item-${autons}#routine=Two pins`)).toHaveCount(1);
    expect(readFileSync(resolve(WORKSPACE, autons), "utf-8")).toContain(`    ${call}\n`);
    // the run bar has it, where the route started, with the route's robot and field (it had others)
    await expect(page.getByTestId("program")).toHaveValue(project);
    await expect(page.getByTestId("routine")).toHaveValue("robot::twoPins");
    await expect(page.getByTestId("robot")).toHaveValue("examples/robots/lemlib_example.yaml");
    await expect(page.getByTestId("field-select")).toHaveValue("");
    await expect(page.getByLabel("Start x (in)", { exact: true }).first()).toHaveValue("57");
    // the route's own tab says so; its file is as it was
    await page.getByTestId(`page-${route}`).click();
    await expect(editor.getByTestId("route-notice")).toContainText(`Converted into the routine Two pins, in ${autons}.`);
    expect(readFileSync(resolve(WORKSPACE, route), "utf-8")).toBe(text);
  } finally {
    for (const job of await (await page.request.get("/api/jobs")).json()) await page.request.delete(`/api/jobs/${job.id}`); // (its run, which can't build)
    removeFolder(project);
  }
});

/** STAND_IN with a path motion of FBLib's (moveThrough, through its `points`), and its routine
 * with no start of its own (no setPose of numbers, nor a function it calls first that sets one),
 * going through two points. */
const THROUGH: Record<string, string> = {
  ...STAND_IN,
  "include/FBLib/Chassis.hpp": STAND_IN["include/FBLib/Chassis.hpp"]
    .replace("#pragma once\n", "#pragma once\n#include <vector>\n")
    .replace("    void setPose(", "    MotionResult moveThrough(const std::vector<Pose>& points, float timeout = 0, const RAMSETEParams& params = {}, bool async = false);\n    void setPose("),
  "include/FBLib/Movement_Control/Motions.hpp": STAND_IN["include/FBLib/Movement_Control/Motions.hpp"].replace("}  // namespace FBLIB", "struct RAMSETEParams {\n    float bBar{2.0f};\n};\n}  // namespace FBLIB"),
  "src/robot/autons.cpp": STAND_IN["src/robot/autons.cpp"].replace("    startRight();\n    chassis.moveToPoint(-35.0f, 14.0f, 2000);\n", "    chassis.moveThrough({{-40.0f, 10.0f}, {-30.0f, 20.0f}}, 2000);\n"),
};

test("a routine's start and a path's point, one number written just after the other: both are kept", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_numbers"; // made, then deleted
  const folder = resolve(WORKSPACE, project);
  for (const [file, text] of Object.entries(THROUGH)) {
    mkdirSync(resolve(folder, file, ".."), { recursive: true });
    writeFileSync(resolve(folder, file), text);
  }
  const autons = `${project}/src/robot/autons.cpp`;
  const item = `${autons}#routine=Right side`;
  try {
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", item);
    // no start of its own: x, then y before x's setPose is written, make one setPose with both
    await expect(editor.getByTestId("routine-no-start")).toBeVisible();
    for (const [box, value] of [["x", "-57"], ["y", "6.75"]]) {
      await editor.getByTestId(`route-start-${box}`).fill(value);
      await editor.getByTestId(`route-start-${box}`).press("Enter");
    }
    await expect(editor.getByTestId("route-start-y")).toHaveValue("6.75"); // (written last)
    await expect(editor.getByTestId("route-start-x")).toHaveValue("-57");
    // its path's first point: x, then y before x is written
    await editor.getByTestId("step-0").locator(".design-item-head").click();
    const point = (axis: string) => editor.getByTestId("step-form-0").getByLabel(`Point 1 ${axis} (in)`, { exact: true });
    for (const [axis, value] of [["x", "-41"], ["y", "12"]]) {
      await point(axis).fill(value);
      await point(axis).press("Enter");
    }
    await expect(point("y")).toHaveValue("12");
    await expect(point("x")).toHaveValue("-41");
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
    const saved = readFileSync(resolve(WORKSPACE, autons), "utf-8");
    expect(saved).toContain("    chassis.setPose({-57.0f, 6.75f, vexToStdRad(0.0f)});\n");
    expect(saved).toContain("    chassis.moveThrough({{-41.0f, 12.0f}, {-30.0f, 20.0f}}, 2000);\n");
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("finds a step by typing: a function from a header the route doesn't list adds the header too", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_search.yaml`; // made, then deleted
  try {
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill("E2E search");
    await dialog.getByTestId("new-route-project").selectOption(PROJECT);
    await dialog.getByTestId("new-route-robot").selectOption(ROBOT);
    await expect(dialog.getByTestId("new-route-path")).toHaveText(route);
    await dialog.getByTestId("new-route-create").click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    const steps = editor.locator("[data-testid^='step-'][data-planned]");
    const box = editor.getByTestId("add-step");
    const list = editor.getByTestId("add-step-list");

    // empty, it lists every step there is: LemLib's motions first
    await box.click();
    await expect(list.getByRole("option").first()).toHaveAttribute("data-testid", "add-step-option-move_to_point");
    // typed, the ones that match, best first: here, the team's intake functions in a header the route doesn't list
    await box.fill("front intake");
    await expect(list.getByRole("option")).toHaveText([/^startFrontIntake\(\)util_funcs\.hpp \(adds it\)/, /^stopFrontIntake\(\)/]);
    await page.keyboard.press("ArrowDown");
    await expect(list.getByRole("option").nth(1)).toHaveAttribute("aria-selected", "true");
    await page.keyboard.press("Enter"); // picks it: the step, and its header in the route's functions
    await expect(steps).toHaveCount(1);
    await expect(steps.locator(".step-label")).toHaveText(["stopFrontIntake()"]);
    await expect(editor.getByTestId("header-include/custom/util_funcs.hpp")).toBeChecked();
    await expect(box).toHaveValue("");
    await expect(list).toHaveCount(0);
    // a motion by its C++ name; Esc closes the list, then empties the box
    await box.fill("moveToPose");
    await expect(list.getByRole("option")).toHaveText([/^Move to a poseLemLib/]);
    await page.keyboard.press("Escape");
    await expect(list).toHaveCount(0);
    await page.keyboard.press("Escape");
    await expect(box).toHaveValue("");
    await box.fill("no such step");
    await expect(list).toHaveText(/Nothing matches/);
  } finally {
    const file = resolve(WORKSPACE, route);
    if (existsSync(file)) rmSync(file);
  }
});

test("a step pasted while a route opens is pasted once it's open, after its steps; one that can't open says it wasn't", async ({ page }) => {
  const from = `${PROJECT}/routes/left_start.yaml`;
  const made = `${PROJECT}/routes/e2e_paste.yaml`; // made, then deleted
  const lost = `${PROJECT}/routes/e2e_lost.yaml`; // made, then deleted: its file isn't let through
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  const steps = editor.locator("[data-testid^='step-'][data-planned]");
  /** New route…, in the team's project: it opens in the maker. */
  const newRoute = async (name: string, path: string) => {
    await page.getByTestId("new-route").click();
    const dialog = page.getByTestId("new-route-dialog");
    await dialog.getByTestId("new-route-name").fill(name);
    await dialog.getByTestId("new-route-project").selectOption(PROJECT);
    await dialog.getByTestId("new-route-robot").selectOption(ROBOT);
    await expect(dialog.getByTestId("new-route-path")).toHaveText(path);
    await dialog.getByTestId("new-route-create").click();
  };
  /** Ctrl+V in the maker, its route opening still. */
  const pasteWhileOpening = async (path: string) => {
    const opening = page.getByLabel(`Editing ${path}`, { exact: true });
    await expect(opening.getByText("opening…", { exact: true })).toBeVisible();
    await opening.getByTestId("view-steps").focus();
    await page.keyboard.press("Control+v");
  };
  try {
    // the team's route's third step copied (a move to (14, 0)), and its tab closed
    await page.getByTestId(`item-${from}`).click({ button: "right" });
    await page.getByTestId(`edit-${from}`).click();
    await expect(editor).toHaveAttribute("data-path", from);
    await editor.getByTestId("step-2").locator(".design-item-head").click();
    await editor.getByTestId("view-steps").focus();
    await page.keyboard.press("Control+c");
    await expect(editor.getByTestId("route-notice")).toHaveText(/^Copied step 3:/);
    await page.getByRole("button", { name: `Close ${from}`, exact: true }).click();
    await expect(page.getByLabel(`Editing ${from}`, { exact: true })).toHaveCount(0);

    // a new route, pasted into before its file is read: pasted once it is
    let read = await holdRead(page, made);
    await newRoute("E2E paste", made);
    await pasteWhileOpening(made);
    read.release();
    await expect(editor).toHaveAttribute("data-path", made);
    await expect(steps.locator(".step-label")).toHaveText([/^Move to \(14, 0\)/]);
    await expect(editor.getByTestId("route-notice")).toHaveText("Pasted it as step 1.");

    // the team's route opened again, pasted into the same way: after its six steps (none selected)
    read = await holdRead(page, from);
    await page.getByTestId(`item-${from}`).click({ button: "right" });
    await page.getByTestId(`edit-${from}`).click();
    await pasteWhileOpening(from);
    read.release();
    await expect(editor).toHaveAttribute("data-path", from);
    await expect(steps).toHaveCount(7);
    await expect(steps.nth(6).locator(".step-label")).toHaveText(/^Move to \(14, 0\)/);
    await expect(editor.getByTestId("route-notice")).toHaveText("Pasted it as step 7.");

    // one whose file can't be read: the paste made while it was opening says it wasn't made
    read = await holdRead(page, lost);
    await newRoute("E2E lost", lost);
    await pasteWhileOpening(lost);
    read.refuse("it's gone");
    const failed = page.getByLabel(`Editing ${lost}`, { exact: true });
    await expect(failed.getByRole("alert")).toContainText(`Can't open ${lost}: it's gone`);
    await expect(failed.getByTestId("route-notice")).toHaveText(`${lost} didn't open, so the change made while it was opening wasn't made.`);
    problems = problems.filter((problem) => !/^Failed to load resource: .* 404 /.test(problem)); // (the read refused, as the page logs it)
  } finally {
    for (const path of [made, lost]) {
      const file = resolve(WORKSPACE, path);
      if (existsSync(file)) rmSync(file);
    }
  }
});

// A change asked for while the one before it is still being written: made on the step (or header)
// it was aimed at, wherever the one before moved it. Each test holds the first change on its way
// to the server (holdChange) while it asks for the second, so the second is asked for on the route
// as it's still shown.

/** The steps of the team's left_start.yaml, for a route of the tests' own, and how the maker
 * lists them. */
const AIM_STEPS = [
  "  - {call: moveForward, args: {inches: -10, timeout: 800, minSpeed: 1}}",
  "  - {turn_to_heading: 270, timeout: 800, max_speed: 100}",
  "  - {move_to_point: [14, 0], timeout: 1000, max_speed: 60}",
  "  - {call: startFrontIntake}",
  "  - {wait: 100}",
  "  - {move_to_point: [36, 0], timeout: 1000, forwards: false, min_speed: 60, early_exit: 3, async: false}",
];
const [FORWARD, TURN, TO_14, INTAKE, WAIT, TO_36] = [/^moveForward\(/, /^Turn to 270°/, /^Move to \(14, 0\)/, /^startFrontIntake\(\)$/, /^Wait 100 ms$/, /^Move to \(36, 0\)/];
const AIM_LABELS = [FORWARD, TURN, TO_14, INTAKE, WAIT, TO_36];

/** A route of the team's project (`route`, written here: the test deletes it) with the steps
 * above and the headers `functions`, opened in the maker: its editor. Its field isn't there, so
 * it isn't simulated. */
async function openAimRoute(page: Page, route: string, functions = ["include/custom/util_funcs.hpp"], steps = AIM_STEPS): Promise<Locator> {
  const text = ["version: 1", "name: E2E aim", "robot: ../../../robots/lemlib_example.yaml", "field: e2e_no_field.yaml   # (none: an error, so it isn't simulated here)", "start: [60, 0, 90]", `functions: [${functions.join(", ")}]`, steps.length ? "steps:" : "steps: []", ...steps, ""];
  writeFileSync(resolve(WORKSPACE, route), text.join("\n"));
  await expect(page.getByTestId(`item-${route}`)).toHaveCount(1, { timeout: 15_000 });
  await page.getByTestId(`item-${route}`).click({ button: "right" });
  await page.getByTestId(`edit-${route}`).click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", route);
  return editor;
}

/** The maker's next change, held on its way to the server until the test lets it through; a
 * change asked for meanwhile waits behind it, in the maker's queue. `sent`: once it's on its way. */
async function holdChange(page: Page): Promise<{ sent: Promise<void>; release: () => void }> {
  let release = () => {};
  const released = new Promise<void>((resolve) => (release = resolve));
  let sending = () => {};
  const sent = new Promise<void>((resolve) => (sending = resolve));
  await page.route(
    "**/api/route/patch",
    async (route) => {
      sending();
      await released;
      await route.continue();
    },
    { times: 1 },
  );
  return { sent, release };
}

/** The maker's checks of its text held until the test lets them through: the steps it shows stay
 * as they were before the text last changed. */
async function holdChecks(page: Page): Promise<() => void> {
  let release = () => {};
  const released = new Promise<void>((resolve) => (release = resolve));
  await page.route("**/api/route/check", async (route) => {
    await released;
    await route.continue();
  });
  return release;
}

/** Step `index` selected in the maker's list, as it shows it, and the list given the keys. */
async function select(editor: Locator, index: number): Promise<void> {
  const item = editor.getByTestId(`step-${index}`);
  if (!/\bon\b/.test((await item.getAttribute("class")) ?? "")) await item.locator(".design-item-head").click();
  await expect(item).toHaveClass(/\bon\b/);
  await editor.getByTestId("view-steps").focus();
}

test("two steps deleted one just after the other: each the one it was aimed at; Delete again on a step just taken out says so", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_delete.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route);
    const labels = editor.getByTestId("steps").locator(".step-label");
    const notice = editor.getByTestId("route-notice");
    await expect(labels).toHaveText(AIM_LABELS);
    // Delete on step 2, then on step 5 while the first is on its way: the turn and the wait go
    let held = await holdChange(page);
    await select(editor, 1);
    await page.keyboard.press("Delete");
    await held.sent;
    await select(editor, 4);
    await page.keyboard.press("Delete");
    held.release();
    await expect(labels).toHaveText([FORWARD, TO_14, INTAKE, TO_36]);
    await expect(notice).toHaveText("Took step 4 out (Undo brings it back).");
    // Delete twice on step 2: the second, aimed at the step the first takes out, isn't made on the next
    held = await holdChange(page);
    await select(editor, 1);
    await page.keyboard.press("Delete");
    await held.sent;
    await page.keyboard.press("Delete");
    held.release();
    await expect(notice).toHaveText("Step 2 was taken out by a change made just before, so the change to it wasn't made.");
    await expect(labels).toHaveText([FORWARD, INTAKE, TO_36]);
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("a step moved twice with Alt+arrow, the second before the first is written: two places, and back", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_move.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route);
    const labels = editor.getByTestId("steps").locator(".step-label");
    await expect(labels).toHaveText(AIM_LABELS);
    // Alt+↓ twice on step 2: the turn goes down two places, and stays selected
    let held = await holdChange(page);
    await select(editor, 1);
    await page.keyboard.press("Alt+ArrowDown");
    await held.sent;
    await page.keyboard.press("Alt+ArrowDown");
    held.release();
    await expect(labels).toHaveText([FORWARD, TO_14, INTAKE, TURN, WAIT, TO_36]);
    await expect(editor.getByTestId("route-notice")).toHaveText("Moved step 3 to 4.");
    await expect(editor.getByTestId("step-3")).toHaveClass(/\bon\b/);
    // Alt+↑ twice: back where it was
    held = await holdChange(page);
    await page.keyboard.press("Alt+ArrowUp");
    await held.sent;
    await page.keyboard.press("Alt+ArrowUp");
    held.release();
    await expect(labels).toHaveText(AIM_LABELS);
    await expect(editor.getByTestId("step-1")).toHaveClass(/\bon\b/);
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("a step's number set and the step duplicated while a step ahead of it is being deleted: both made on it", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_set.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route);
    const labels = editor.getByTestId("steps").locator(".step-label");
    await expect(labels).toHaveText(AIM_LABELS);
    const held = await holdChange(page);
    await select(editor, 1);
    await page.keyboard.press("Delete");
    await held.sent;
    // the wait (step 5 as shown) made 150 ms, then duplicated: it's step 4 by then, and copied as it is
    await select(editor, 4);
    await editor.getByTestId("step-4-value").fill("150");
    await editor.getByTestId("step-4-value").press("Enter");
    await editor.getByTestId("duplicate-step-4").click();
    held.release();
    await expect(labels).toHaveText([FORWARD, TO_14, INTAKE, "Wait 150 ms", "Wait 150 ms", TO_36]);
    await expect(editor.getByTestId("route-notice")).toHaveText("Step 5 is a copy of step 4.");
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("two steps added after the selected one, the second before the first is written: in the order they were added", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_add.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route);
    const labels = editor.getByTestId("steps").locator(".step-label");
    await expect(labels).toHaveText(AIM_LABELS);
    await select(editor, 2);
    const held = await holdChange(page);
    await addStep(editor, "stop front intake", "call:stopFrontIntake");
    await held.sent;
    await addStep(editor, "wait", "wait");
    held.release();
    await expect(labels).toHaveText([FORWARD, TURN, TO_14, "stopFrontIntake()", /^Wait 250 ms$/, INTAKE, WAIT, TO_36]);
    await expect(editor.getByTestId("route-notice")).toHaveText("Added step 5: Wait 250 ms.");
    await expect(editor.getByTestId("step-4")).toHaveClass(/\bon\b/);
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("two headers unticked, the second before the first is written: each the one unticked; one ticked twice is listed once", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_headers.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route, ["include/custom/util_funcs.hpp", "include/custom/auton.hpp", "include/main.h"], []);
    await editor.locator(".route-headers summary").click();
    const header = (path: string) => editor.getByTestId(`header-${path}`);
    for (const path of ["include/custom/util_funcs.hpp", "include/custom/auton.hpp", "include/main.h"]) await expect(header(path)).toBeChecked();
    let held = await holdChange(page);
    await header("include/custom/util_funcs.hpp").click();
    await held.sent;
    await header("include/custom/auton.hpp").click();
    held.release();
    await expect(header("include/custom/auton.hpp")).not.toBeChecked();
    await expect(header("include/custom/util_funcs.hpp")).not.toBeChecked();
    await expect(header("include/main.h")).toBeChecked();
    await editor.getByTestId("view-yaml").click();
    await expect(editor.locator(".cm-line", { hasText: "functions: [include/main.h]" })).toHaveCount(1);
    // one ticked twice, the second before the first is written
    await editor.getByTestId("view-steps").click();
    await editor.locator(".route-headers summary").click(); // (drawn again, closed)
    held = await holdChange(page);
    await header("include/custom/auton.hpp").click();
    await held.sent;
    await header("include/custom/auton.hpp").click();
    held.release();
    await expect(header("include/custom/auton.hpp")).toBeChecked();
    await editor.getByTestId("view-yaml").click();
    await expect(editor.locator(".cm-line", { hasText: "functions: [include/main.h, include/custom/auton.hpp]" })).toHaveCount(1);
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("a step deleted just after an undo the steps don't show yet: found as it's written, and not deleted where the undo changed it", async ({ page }) => {
  const route = `${PROJECT}/routes/e2e_aim_undo.yaml`; // made, then deleted
  try {
    const editor = await openAimRoute(page, route);
    const labels = editor.getByTestId("steps").locator(".step-label");
    const notice = editor.getByTestId("route-notice");
    await expect(labels).toHaveText(AIM_LABELS);
    // the wait made 150 ms, and that undone: Delete on it as the steps still show it isn't made on it as it is
    await select(editor, 4);
    await editor.getByTestId("step-4-value").fill("150");
    await editor.getByTestId("step-4-value").press("Enter");
    await expect(labels.nth(4)).toHaveText("Wait 150 ms");
    let release = await holdChecks(page);
    await editor.getByTestId("undo").click();
    await select(editor, 4);
    await page.keyboard.press("Delete");
    release();
    await expect(notice).toHaveText("Step 5 has changed or gone since it was shown, so the change to it wasn't made: make it again if you still mean to.");
    await expect(labels).toHaveText(AIM_LABELS);
    // step 2 deleted, and that undone: Delete on the wait as the steps still show it (step 4) deletes the wait (step 5 again)
    await select(editor, 1);
    await page.keyboard.press("Delete");
    await expect(labels).toHaveText([FORWARD, TO_14, INTAKE, WAIT, TO_36]);
    release = await holdChecks(page);
    await editor.getByTestId("undo").click();
    await select(editor, 3);
    await page.keyboard.press("Delete");
    release();
    await expect(labels).toHaveText([FORWARD, TURN, TO_14, INTAKE, TO_36]);
    await expect(notice).toHaveText("Took step 5 out (Undo brings it back).");
  } finally {
    rmSync(resolve(WORKSPACE, route), { force: true });
  }
});

test("an FBLib routine's steps deleted and moved one just after another: each the one it was aimed at, in its C++", async ({ page }) => {
  const project = "examples/pros_projects/e2e_routine_aim"; // made, then deleted
  const folder = resolve(WORKSPACE, project);
  const moves = (...xs: number[]) => xs.map((x) => `    chassis.moveToPoint(${x}.0f, 10.0f, 1000);\n`).join("");
  const files = { ...STAND_IN, "src/robot/autons.cpp": STAND_IN["src/robot/autons.cpp"].replace("    startRight();\n    chassis.moveToPoint(-35.0f, 14.0f, 2000);\n", moves(-50, -40, -30, -20, -10)) };
  for (const [file, text] of Object.entries(files)) {
    mkdirSync(resolve(folder, file, ".."), { recursive: true });
    writeFileSync(resolve(folder, file), text);
  }
  const autons = `${project}/src/robot/autons.cpp`;
  const item = `${autons}#routine=Right side`;
  try {
    await expect(page.getByTestId(`item-${item}`)).toHaveCount(1, { timeout: 15_000 });
    await page.getByTestId(`menu-${item}`).click();
    await page.getByTestId(`edit-${item}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", item);
    const labels = editor.getByTestId("steps").locator(".step-label");
    await expect(labels).toHaveText([/-50/, /-40/, /-30/, /-20/, /-10/]);
    // Delete on step 1, then on step 3 while the first is on its way
    let held = await holdChange(page);
    await select(editor, 0);
    await page.keyboard.press("Delete");
    await held.sent;
    await select(editor, 2);
    await page.keyboard.press("Delete");
    held.release();
    await expect(labels).toHaveText([/-40/, /-20/, /-10/]);
    // Alt+↓ twice on step 1
    held = await holdChange(page);
    await select(editor, 0);
    await page.keyboard.press("Alt+ArrowDown");
    await held.sent;
    await page.keyboard.press("Alt+ArrowDown");
    held.release();
    await expect(labels).toHaveText([/-20/, /-10/, /-40/]);
    await editor.getByTestId("save-route").click();
    await expect(editor.getByTestId("route-notice")).toContainText("Saved");
    expect(readFileSync(resolve(WORKSPACE, autons), "utf-8")).toContain(`void rightSide() {\n${moves(-20, -10, -40)}}\n`);
  } finally {
    rmSync(folder, { recursive: true, force: true });
  }
});

test("exports the project's routes: the files it changes, shown first; then the routine list has them", async ({ page }) => {
  const route = `${PROJECT}/routes/left_start.yaml`;
  const header = resolve(WORKSPACE, PROJECT, "include/custom/auton.hpp");
  const generated = resolve(WORKSPACE, PROJECT, "src/vexsim_autons.cpp");
  const original = readFileSync(header, "utf-8");
  try {
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.getByTestId("export").click();
    const dialog = page.getByTestId("export-dialog");
    await expect(dialog.getByTestId("export-routines")).toHaveText("left_start() from routes/left_start.yaml, starts at (60, 0, 90)");
    await expect(dialog.getByTestId("export-file-src/vexsim_autons.cpp")).toHaveAttribute("data-state", "new");
    await expect(dialog.getByTestId("export-file-include/custom/auton.hpp")).toHaveAttribute("data-state", "changed");
    expect(existsSync(generated)).toBe(false); // nothing's written yet
    await dialog.getByTestId("export-write").click();
    await expect(dialog).toHaveCount(0);
    await expect(editor.getByTestId("route-notice")).toHaveText(`Exported left_start() into ${PROJECT}: wrote src/vexsim_autons.cpp and include/custom/auton.hpp.`);
    expect(readFileSync(generated, "utf-8")).toContain("void left_start() {\n    chassis.setPose(60, 0, 90);\n    moveForward(-10, 800, 127, 1);\n");
    expect(readFileSync(header, "utf-8")).toBe(
      original.replace(/\n*$/, "\n\n// vexsim routes: begin (vexsim writes these from routes/ when it exports the routes)\nvoid left_start();  // routes/left_start.yaml\n// vexsim routes: end\n"),
    );
    // again: nothing changes
    await editor.getByTestId("export").click();
    await expect(page.getByTestId("export-write")).toHaveText("Up to date");
    await expect(page.getByTestId("export-write")).toBeDisabled();
    await page.keyboard.press("Escape");
    await expect(page.getByTestId("export-dialog")).toHaveCount(0);
    // the run bar lists it with the project's routines
    await page.getByTestId("page-simulate").click();
    await page.getByTestId("program").selectOption(PROJECT);
    await expect(page.getByTestId("routine").locator("option", { hasText: /^left_start$/ })).toHaveCount(1);
  } finally {
    writeFileSync(header, original);
    if (existsSync(generated)) rmSync(generated);
  }
});

/** The next job the page starts: what it asked for. */
async function nextJob(page: Page): Promise<Record<string, unknown>> {
  const request = await page.waitForRequest((r) => r.url().endsWith("/api/jobs") && r.method() === "POST");
  return request.postDataJSON() as Record<string, unknown>;
}

test("simulates a route with another seed and noise, and again on demand; shows the run step by step and as JSON, and what can't be a step", async ({ page, context }) => {
  test.setTimeout(BUILD + 180_000);
  await context.grantPermissions(["clipboard-read", "clipboard-write"]);
  const route = `${PROJECT}/routes/left_start.yaml`;
  await page.getByTestId(`item-${route}`).click({ button: "right" });
  await page.getByTestId(`edit-${route}`).click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", route);
  const sim = editor.getByTestId("route-sim");
  await expect(sim).toContainText("Simulated: done", { timeout: BUILD });

  // step by step, as vexsim route run prints it
  await editor.getByTestId("route-run").locator("summary").click();
  const table = editor.getByTestId("route-run-table");
  await expect(table.locator("thead th")).toHaveText(["#", "Step", "Started (s)", "Ended (s)", "Took (s)", "Robot (x, y, θ)", "LemLib (x, y, θ)", "How it ended"]);
  const rows = table.locator("tbody tr");
  await expect(rows).toHaveCount(6);
  await expect(rows.first().locator("td").nth(1)).toHaveText("moveForward(inches=-10, timeout=800, minSpeed=1)");
  await expect(rows.first().locator("td").nth(5)).toHaveText(/^-?\d+\.\d, -?\d+\.\d, \d+\.\d$/); // where it really was
  await expect(rows.first().locator("td").nth(6)).toHaveText(/^-?\d+\.\d, -?\d+\.\d, \d+\.\d$/); // where LemLib put it
  await expect(rows.nth(4).locator("td").nth(4)).toHaveText("0.100"); // the 100 ms wait

  // as JSON, as vexsim route run --json prints it (15.0 and all): copied, and saved as a file
  await editor.getByTestId("route-run-copy").click();
  await expect(editor.getByTestId("route-notice")).toHaveText("Copied the simulated run as JSON.");
  // Windows can convert LF to CRLF when writing the system clipboard.
  const printed = (await page.evaluate(() => navigator.clipboard.readText())).replace(/\r\n/g, "\n");
  expect(printed).toContain('\n  "period_s": 15.0,\n');
  const copied = JSON.parse(printed);
  expect(copied.name).toBe("Left start");
  expect(copied.steps).toHaveLength(6);
  const download = page.waitForEvent("download");
  await editor.getByTestId("route-run-save").click();
  const saved = await download;
  expect(saved.suggestedFilename()).toBe("left_start-run.json");
  expect(readFileSync(await saved.path(), "utf-8")).toBe(printed);

  // another seed, then ideal sensors: each simulated at once, with them
  let asked = nextJob(page);
  await editor.getByTestId("route-seed").fill("3");
  await editor.getByTestId("route-seed").press("Enter");
  expect(await asked).toMatchObject({ kind: "route", route, seed: 3, noise: null });
  await expect(sim).toContainText("Simulated: done", { timeout: 60_000 });
  asked = nextJob(page);
  await editor.getByTestId("route-noise").selectOption("ideal");
  expect(await asked).toMatchObject({ kind: "route", route, seed: 3, noise: "ideal" });
  await expect(sim).toContainText("Simulated: done", { timeout: 60_000 });
  await expect(rows).toHaveCount(6);

  // Simulate again: the route as it is, run afresh (after a change to the project's code, say)
  asked = nextJob(page);
  await editor.getByTestId("simulate-again").click();
  expect(await asked).toMatchObject({ kind: "route", route, seed: 3, noise: "ideal" });
  await expect(sim).toContainText("Simulated: done", { timeout: 60_000 });

  // told not to simulate by itself, it runs only when asked, as the route is then
  const started: unknown[] = [];
  page.on("request", (request) => {
    if (request.method() === "POST" && new URL(request.url()).pathname === "/api/jobs") started.push(request.postDataJSON());
  });
  await editor.getByTestId("auto-simulate").uncheck();
  await expect(sim).toContainText("Simulated: done"); // (nothing has changed: its run still stands)
  await editor.getByTestId("route-seed").fill("4");
  await editor.getByTestId("route-seed").press("Enter");
  await expect(sim).toHaveText("Changed since it was simulated.");
  await expect(rows).toHaveCount(0);
  await page.waitForTimeout(1500); // (longer than a change waits before its run starts)
  expect(started).toEqual([]);
  await expect(editor.getByTestId("simulate-again")).toHaveText("Simulate");
  await editor.getByTestId("simulate-again").click();
  await expect(sim).toContainText("Simulated: done", { timeout: 60_000 });
  await expect(rows).toHaveCount(6);
  expect(started).toMatchObject([{ kind: "route", route, seed: 4, noise: "ideal" }]);
  await expect(editor.getByTestId("simulate-again")).toHaveText("Simulate again");
  // ticked again, what isn't simulated yet is
  await editor.getByTestId("route-seed").fill("5");
  await editor.getByTestId("route-seed").press("Enter");
  await expect(sim).toHaveText("Changed since it was simulated.");
  await editor.getByTestId("auto-simulate").check();
  await expect(sim).toContainText("Simulated: done", { timeout: 60_000 });
  expect(started).toHaveLength(2);
  // asked for, then changed before it's done, then changed back: that isn't asking again
  await editor.getByTestId("auto-simulate").uncheck();
  await editor.getByTestId("simulate-again").click();
  await expect.poll(() => started.length).toBe(3);
  for (const seed of ["6", "5"]) {
    await editor.getByTestId("route-seed").fill(seed);
    await editor.getByTestId("route-seed").press("Enter");
    await page.waitForTimeout(1000);
  }
  expect(started).toHaveLength(3);

  // what the route's headers declare that a step can't call, and why
  await editor.locator("details.route-headers > summary").click();
  await expect(editor.getByTestId("route-others")).toContainText("setEffector() is overloaded (util_funcs.hpp, line 17)");
});

test("tries a route over several seeds side by side: each step over them, each seed to look at, stopped by an edit or by leaving", async ({ page }) => {
  test.setTimeout(BUILD + 180_000);
  const route = `${PROJECT}/routes/left_start.yaml`;
  await page.getByTestId(`item-${route}`).click({ button: "right" });
  await page.getByTestId(`edit-${route}`).click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", route);
  const sim = editor.getByTestId("route-sim");
  await expect(sim).toContainText("Simulated: done", { timeout: BUILD });
  const seeds = editor.getByTestId("route-seeds");
  const state = seeds.getByTestId("seeds-state");
  await seeds.locator("summary").press("Enter");
  await expect(seeds.getByTestId("seeds-try")).toHaveText("Try 5 seeds");
  await seeds.getByTestId("seeds-count").fill("0");
  await expect(seeds.getByTestId("seeds-try")).toBeDisabled();
  await expect(state).toHaveText("1 to 100 seeds");
  await seeds.getByTestId("seeds-count").fill("3");
  let asked = nextJob(page);
  await seeds.getByTestId("seeds-try").click();
  expect(await asked).toMatchObject({ kind: "route_seeds", route, seeds: 3, noise: null });
  await expect(seeds.getByTestId("seeds-summary")).toHaveText(/^3 seeds: .*Done \d+\.\d\d s into the 15 s autonomous period on average, \d+\.\d\d s at the latest\.$/, { timeout: 120_000 });

  // each step over the seeds, from its own target, or where a function's comment says it ends
  const steps = seeds.getByTestId("seeds-steps").locator("tbody tr");
  await expect(steps).toHaveCount(6);
  await expect(steps.last().locator("td").nth(1)).toContainText("move_to_point (36, 0)");
  const [mean, worst] = await Promise.all([2, 3].map(async (k) => Number.parseFloat((await steps.last().locator("td").nth(k).textContent())!)));
  expect(mean).toBeGreaterThan(0);
  expect(worst).toBeGreaterThanOrEqual(mean);

  // one seed looked at by itself: it goes into Seed, and its run ends when the table says it did
  const each = seeds.getByTestId("seeds-each").locator("tbody tr");
  await expect(each).toHaveCount(3);
  await expect(seeds.getByTestId("seeds-show-0")).toHaveAttribute("aria-pressed", "true"); // (the one that's shown)
  const done = await seeds.getByTestId("seeds-seed-2").locator("td").nth(1).textContent();
  asked = nextJob(page);
  await seeds.getByRole("button", { name: "Show seed 2" }).click();
  expect(await asked).toMatchObject({ kind: "route", route, seed: 2 });
  await expect(editor.getByTestId("route-seed")).toHaveValue("2");
  await expect(sim).toContainText(`Simulated: done ${done} s into the 15`, { timeout: 60_000 });
  await expect(seeds.getByTestId("seeds-show-2")).toHaveAttribute("aria-pressed", "true");
  await expect(each).toHaveCount(3); // (still of the route as it is)

  // a change to the route stops one that's going, and the last one's numbers aren't the route's now
  const states = async () => ((await (await page.request.get("/api/jobs")).json()) as { kind: string; state: string }[]).filter((job) => job.kind === "route_seeds").map((job) => job.state);
  await seeds.getByTestId("seeds-count").fill("100");
  await seeds.getByTestId("seeds-try").click();
  await expect(seeds.getByTestId("seeds-stop")).toBeVisible();
  await editor.getByTestId("route-start-x").fill("59");
  await editor.getByTestId("route-start-x").press("Enter");
  await expect(state).toHaveText("Stopped: something changed.");
  await expect(seeds.getByTestId("seeds-steps")).toHaveCount(0);
  await expect.poll(states).toEqual(["succeeded", "cancelled"]);
  // and so does leaving its tab
  await expect(seeds.getByTestId("seeds-try")).toBeEnabled();
  await seeds.getByTestId("seeds-try").click();
  await expect(seeds.getByTestId("seeds-stop")).toBeVisible();
  await page.getByTestId("page-sweeps").click();
  await expect.poll(states).toEqual(["succeeded", "cancelled", "cancelled"]);
  await page.goBack();
  await expect(state).toHaveText("Stopped as this tab was left.");
});

test("adds a moveRAMSETE to an FBLib routine, its poses to set, and takes it out again, simulating nothing by itself", async ({ page }) => {
  const auton = "examples/pros_projects/1239e_six_bar_fblib/src/auton.cpp";
  const before = readFileSync(resolve(WORKSPACE, auton), "utf-8");
  await page.getByTestId("robot").selectOption("examples/robots/1239e_six_bar_cad_match.yaml");
  const jobs: string[] = [];
  page.on("request", (request) => {
    if (request.method() === "POST" && new URL(request.url()).pathname === "/api/jobs") jobs.push(request.url());
  });
  await page.evaluate(() => localStorage.setItem("vexsim.autoSimulate", "off"));
  await page.reload();
  await page.getByTestId(`menu-${auton}#routine=L_5P`).click();
  await page.getByTestId(`edit-${auton}#routine=L_5P`).click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", `${auton}#routine=L_5P`);
  await expect(editor.getByTestId("auto-simulate")).not.toBeChecked(); // (remembered)
  await expect(editor.getByTestId("route-sim")).toHaveText("Not simulated yet.");
  const steps = editor.locator("[data-testid^='step-'][data-planned]");
  await expect(steps).toHaveCount(33);

  await addStep(editor, "ramsete", "moveRAMSETE");
  await expect(steps).toHaveCount(34);
  await expect(editor.getByTestId("route-notice")).toHaveText("Added step 34: move ramsete.");
  await expect(steps.nth(33).locator(".step-label")).toHaveText(/^moveRAMSETE 2 poses, to \(/);
  const form = editor.getByTestId("step-form-33");
  await form.getByTestId("step-pose-1-x").fill("30");
  await form.getByTestId("step-pose-1-x").press("Enter");
  await form.getByTestId("step-pose-1-y").fill("12.5");
  await form.getByTestId("step-pose-1-y").press("Enter");
  await form.getByTestId("step-pose-1-theta").fill("3.1416");
  await form.getByTestId("step-pose-1-theta").press("Enter");
  await expect(steps.nth(33).locator(".step-label")).toHaveText(/^moveRAMSETE 2 poses, to \(30, 12\.5\)/);
  await expect(steps.nth(33)).toHaveAttribute("data-planned", /^30\.00,12\.50,270\.00$/); // (its end: the last pose, facing its way)
  await expect(form.getByTestId("step-text")).toHaveValue(/^chassis\.moveRAMSETE\(\{\{.*\}, \{30, 12\.5, 3\.1416\}\}, \d+\);$/); // (numbers as this file writes them)

  await form.getByTestId("step-remove").click();
  await expect(steps).toHaveCount(33);
  await editor.getByTestId("undo").click();
  await expect(steps).toHaveCount(34);
  await page.waitForTimeout(1500); // (longer than a change waits before its run starts)
  expect(jobs).toEqual([]);
  expect(readFileSync(resolve(WORKSPACE, auton), "utf-8")).toBe(before); // nothing was saved
});

test("lists a project's routines on the Build page: where each is defined and starts, what isn't one, and a project with none", async ({ page }) => {
  const project = "tests/cpp/routine_test";
  await page.getByTestId("page-build").click();
  const build = page.getByTestId("build-page");
  const toggle = build.getByTestId(`routines-${project}`);
  await toggle.click();
  await expect(toggle).toHaveAttribute("aria-expanded", "true");
  const listed = build.getByTestId(`routines-list-${project}`);
  await expect(listed.getByTestId("routine-alpha").locator("td")).toHaveText(["alpha()", "src/auton.cpp", "(-60, 24.5) facing 0° (LemLib θ 90°)"]);
  await expect(listed.getByTestId("routine-beta").locator("td").nth(2)).toHaveText("(12, -36) facing -90° (LemLib θ 180°)");
  await expect(listed.getByTestId("routine-delta").locator("td")).toHaveText(["delta()", "src/main.cpp", "its code doesn't say"]);
  await expect(listed.getByTestId("routine-ghost").locator("td").nth(1)).toHaveText("vexsim can't tell which file defines it, so a run can't pick it");
  await expect(listed.getByTestId("routines-others").locator("li")).toHaveText(["drive_for() (line 13) takes arguments", "score() (line 14) returns a value"]);
  // a project with no include/custom/auton.hpp has none
  await build.getByTestId("routines-examples/pros_projects/minimal_pros4").click();
  await expect(build.getByTestId("routines-list-examples/pros_projects/minimal_pros4")).toContainText("It has no include/custom/auton.hpp, so no routines to pick");
  await toggle.click();
  await expect(listed).toHaveCount(0);
  // the run bar's list says where each starts before it's picked
  await page.getByTestId("page-simulate").click();
  await page.getByTestId("program").selectOption(project);
  await expect(page.getByTestId("routine").locator('option[value="alpha"]')).toHaveAttribute("title", "src/auton.cpp: starts at (-60, 24.5) facing 0° (LemLib θ 90°)");
});

test("exports a project's routes from its row on the Build page and from its menu in the list", async ({ page }) => {
  const header = resolve(WORKSPACE, PROJECT, "include/custom/auton.hpp");
  const generated = resolve(WORKSPACE, PROJECT, "src/vexsim_autons.cpp");
  const original = readFileSync(header, "utf-8");
  try {
    // its row on the Build page (a project with no routes has none to export)
    await page.getByTestId("page-build").click();
    const build = page.getByTestId("build-page");
    await expect(build.getByTestId("build-export-examples/pros_projects/minimal_pros4")).toBeDisabled();
    await build.getByTestId(`build-export-${PROJECT}`).click();
    const dialog = page.getByTestId("export-dialog");
    await expect(dialog.getByTestId("export-routines")).toHaveText("left_start() from routes/left_start.yaml, starts at (60, 0, 90)");
    await dialog.getByTestId("export-close").click();
    await expect(dialog).toHaveCount(0);
    expect(existsSync(generated)).toBe(false); // nothing's written

    // its menu in the list: written, and the dialog says what it wrote
    await page.getByTestId(`menu-${PROJECT}`).click();
    await page.getByTestId(`export-routes-${PROJECT}`).click();
    await expect(dialog.getByTestId("export-file-src/vexsim_autons.cpp")).toHaveAttribute("data-state", "new");
    await dialog.getByTestId("export-write").click();
    await expect(dialog.getByTestId("export-done")).toHaveText(`Exported left_start() into ${PROJECT}: wrote src/vexsim_autons.cpp and include/custom/auton.hpp.`);
    await expect(dialog.getByTestId("export-write")).toBeDisabled();
    expect(readFileSync(generated, "utf-8")).toContain("void left_start() {");
    await dialog.getByTestId("export-close").click();
    await expect(dialog).toHaveCount(0);
    // the project's routines have it now, starting where the route does
    await build.getByTestId(`routines-${PROJECT}`).click();
    await expect(build.getByTestId(`routines-list-${PROJECT}`).getByTestId("routine-left_start").locator("td").nth(2)).toHaveText("(60, 0) facing 0° (LemLib θ 90°)");
  } finally {
    writeFileSync(header, original);
    if (existsSync(generated)) rmSync(generated);
  }
});

test("an old copy of vexsim's motion library: the maker says what it hasn't, and the export updates it when that's ticked", async ({ page, playwright }) => {
  test.setTimeout(120_000);
  // the library as exports wrote it until December 2026, whose motions have no settle or max_volts
  const files = ["include/vexsim/motions.hpp", "include/vexsim/trajectory.hpp", "src/vexsim/motions.cpp"];
  const old = resolve(import.meta.dirname, "../../tests/cpp/motions_13_4");
  const at = (file: string) => resolve(WORKSPACE, PROJECT, file);
  const theirs = () => files.map((file) => readFileSync(at(file), "utf-8").replaceAll("\r\n", "\n"));
  const route = `${PROJECT}/routes/e2e_old_library.yaml`;
  const generated = at("src/vexsim_autons.cpp");
  const header = readFileSync(at("include/custom/auton.hpp"), "utf-8");
  try {
    for (const file of files) cpSync(resolve(old, file), at(file));
    const before = theirs();
    writeFileSync(
      resolve(WORKSPACE, route),
      "version: 1\nname: Old library\nrobot: ../../../robots/lemlib_example.yaml\nstart: [-48, 0, 90]\nsteps:\n  - {move_arc: [18, 90], timeout: 4000, settle: false, async: false}\n",
    );
    await page.reload(); // (the list has the new route)
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    // the maker: the simulation runs the project's copy too, so it can't run the route
    await expect(editor.getByTestId("route-problems")).toContainText("the project's copy of vexsim's motion library has no settle: update it as you export the routes");
    await expect(editor.getByTestId("route-sim")).toHaveText("It runs once its errors are fixed.");

    // the export: the route is left out, and the copy stays as it is
    await editor.getByTestId("export").click();
    const dialog = page.getByTestId("export-dialog");
    await expect(dialog.getByTestId("export-left-out")).toHaveText("routes/e2e_old_library.yaml: the project's copy of vexsim's motion library has no settle (step 1)");
    await expect(dialog.getByTestId("export-library")).toHaveText("The project's copy of vexsim's motion library is from an older vexsim. Nobody has changed it, so an export can update it.");
    await expect(dialog.getByTestId("export-update-library")).not.toBeChecked();
    await expect(dialog.getByTestId("export-routines").locator("li")).toHaveCount(1); // left_start, which doesn't use it
    await expect(dialog.getByTestId(`export-file-${files[0]}`)).toHaveCount(0);

    // ticked: the route goes too, and the library's files are among the changes, to look over
    await dialog.getByTestId("export-update-library").check();
    await expect(dialog.getByTestId("export-left-out")).toHaveCount(0);
    await expect(dialog.getByTestId("export-routines")).toContainText("old_library() from routes/e2e_old_library.yaml");
    for (const file of files) await expect(dialog.getByTestId(`export-file-${file}`)).toHaveAttribute("data-state", "changed");
    await dialog.getByTestId(`export-file-${files[0]}`).locator("summary").click();
    await expect(dialog.getByTestId(`export-file-${files[0]}`).locator(".added", { hasText: "bool settle = true;" }).first()).toBeVisible();
    expect(theirs()).toEqual(before); // nothing's written yet
    await dialog.getByTestId("export-write").click();
    await expect(dialog).toHaveCount(0);
    expect(readFileSync(at(files[0]), "utf-8")).toContain("bool settle = true;");
    expect(readFileSync(generated, "utf-8")).toContain("{.settle = false}");
    // the maker checks the route again: it runs now
    await expect(editor.getByTestId("route-state")).toHaveText("no problems");

    // a copy the team changed isn't offered: the dialog says why, and what to do
    writeFileSync(at(files[0]), `${readFileSync(resolve(old, files[0]), "utf-8")}// ours\n`);
    await editor.getByTestId("export").click();
    await expect(dialog.getByTestId("export-library")).toContainText(`${files[0]} is changed from vexsim's, so the export leaves the project's motion library as it is`);
    await expect(dialog.getByTestId("export-update-library")).toHaveCount(0);
    await dialog.getByTestId("export-close").click();
  } finally {
    await stopJobs(playwright);
    writeFileSync(at("include/custom/auton.hpp"), header);
    for (const file of [...files.map(at), generated, resolve(WORKSPACE, route)]) if (existsSync(file)) rmSync(file);
  }
});

test("says when a timeout doesn't cover the settling, and which points of a path are taken as one", async ({ page, playwright }) => {
  test.setTimeout(120_000);
  const route = `${PROJECT}/routes/e2e_advice.yaml`;
  try {
    writeFileSync(
      resolve(WORKSPACE, route),
      "version: 1\nname: Advice\nrobot: ../../../robots/lemlib_example.yaml\nstart: [-48, 0, 90]\nsteps:\n" +
        "  - {ramsete: [[-47.9, 0], [-24, 12], [-24, 12.2], [0, 12]], timeout: 9000, async: false}\n" +
        "  - {move_arc: [18, 90], timeout: 2400, async: false}\n  - {move_arc: [18, -90], timeout: 1000, settle: false, async: false}\n",
    );
    await page.reload(); // (the list has the new route)
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    const problems = editor.getByTestId("route-problems");
    await expect(problems.locator("li")).toHaveCount(3);
    await expect(problems).toContainText("0.1 in from where the robot is then (less than 1.5), so it's left out");
    await expect(problems).toContainText("0.2 in from point 2 (less than 0.5), so point 2 stands for both");
    // on its step: said once, with a timeout that would do, which is the maker's own for a new one
    const arc = editor.getByTestId("step-1");
    await expect(arc).toHaveClass(/warning/);
    await arc.locator(".design-item-head").click();
    await expect(editor.getByTestId("step-1-plan")).toHaveText(/^Its plan takes \d\.\d\d s, then it settles on its target, for up to 0\.75 s\.$/);
    const said = editor.getByTestId("step-form-1").getByText("settling up to 0.75 s more, so the step can end as a TIMEOUT");
    await expect(said).toHaveCount(1);
    const enough = /: (\d+) ms would do$/.exec((await said.textContent())!)![1];
    await editor.getByTestId("step-1-timeout").fill(enough);
    await editor.getByTestId("step-1-timeout").press("Enter");
    await expect(said).toHaveCount(0);
    await expect(arc).not.toHaveClass(/warning/);
    // one that doesn't settle may be cut short on purpose: its form says so, and nothing warns
    await expect(editor.getByTestId("step-2")).not.toHaveClass(/warning/);
    await editor.getByTestId("step-2").locator(".design-item-head").click();
    await expect(editor.getByTestId("step-2-plan")).toHaveText(/: more than its timeout, which stops it short \(\d+ ms would do\)\.$/);
    // a voltage that leaves nothing to drive with is caught before it runs
    await editor.getByTestId("step-2-max_volts").fill("1");
    await editor.getByTestId("step-2-max_volts").press("Enter");
    await expect(editor.getByTestId("step-form-2")).toContainText("1 V leaves nothing to drive with");
    await expect(editor.getByTestId("route-sim")).toHaveText("It runs once its errors are fixed.");
  } finally {
    await stopJobs(playwright);
    if (existsSync(resolve(WORKSPACE, route))) rmSync(resolve(WORKSPACE, route));
  }
});

test("says which routes an export takes as last saved: those with changes not saved in the maker", async ({ page }) => {
  const route = `${PROJECT}/routes/left_start.yaml`;
  const file = resolve(WORKSPACE, route);
  const original = readFileSync(file, "utf-8");
  const note = "routes/left_start.yaml has changes not saved: it's exported as it was last saved. Save it first to export them.";
  try {
    // a change in the maker, not saved
    await page.getByTestId(`item-${route}`).click({ button: "right" });
    await page.getByTestId(`edit-${route}`).click();
    const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
    await expect(editor).toHaveAttribute("data-path", route);
    await editor.getByTestId("route-name").fill("Left start, changed");
    await editor.getByTestId("route-name").press("Enter");
    await expect(editor.getByTestId("route-state")).toContainText("unsaved changes");

    // the project's Export routes…, from its menu in the list and from its row on the Build page
    const dialog = page.getByTestId("export-dialog");
    await page.getByTestId(`menu-${PROJECT}`).click();
    await page.getByTestId(`export-routes-${PROJECT}`).click();
    await expect(dialog.getByTestId("export-unsaved")).toHaveText(note);
    await dialog.getByTestId("export-close").click();
    await page.getByTestId("page-build").click();
    await page.getByTestId("build-page").getByTestId(`build-export-${PROJECT}`).click();
    await expect(dialog.getByTestId("export-unsaved")).toHaveText(note);
    await dialog.getByTestId("export-close").click();
    expect(readFileSync(file, "utf-8")).toBe(original); // (nothing saved)

    // the maker's own Export… saves it first: nothing to say
    await page.getByTestId(`page-${route}`).click();
    await editor.getByTestId("export").click();
    await expect(dialog.getByTestId("export-routines")).toBeVisible();
    await expect(dialog.getByTestId("export-unsaved")).toHaveCount(0);
    expect(readFileSync(file, "utf-8")).toContain("Left start, changed");
    await dialog.getByTestId("export-close").click();
  } finally {
    writeFileSync(file, original);
  }
});

test("keeps this computer's toolchain: a compiler checked before it's saved, the physics step, LemLib and the PROS CLI", async ({ page }) => {
  test.setTimeout(300_000);
  // a variable set where the tests run sets its setting: the card shows it, and can't change it
  const preferences = await (await page.request.get("/api/preferences")).json();
  const set: string[] = Object.keys(preferences.environment).map((key) => preferences.variables[key]);
  test.skip(set.length > 0, `${set.join(", ")} set where the tests run, so the card can't change ${set.length === 1 ? "its setting" : "their settings"}`);
  await page.getByTestId("page-build").click();
  const card = page.getByTestId("toolchain");
  try {
    // nothing set: vexsim as it is, each box saying what it does left empty, and its variable
    await expect(card.getByTestId("pref-cxx")).toHaveValue("");
    await expect(card.getByTestId("pref-cxx")).toHaveAttribute("placeholder", "g++ on PATH (on Windows, MSYS2's)");
    await expect(card.getByTestId("pref-cxx-by")).toHaveText("VEXSIM_CXX");
    await expect(card.getByTestId("pref-save")).toBeDisabled();

    // a compiler that isn't there: the check says so before it's saved, and it isn't saved
    await card.getByTestId("pref-cxx").fill("no-such-g++");
    await expect(page.getByTestId("doctor-which")).toHaveText("no-such-g++, as Toolchain below has it (saved or not)");
    await page.getByTestId("doctor").click();
    await expect(page.getByTestId("doctor-lines")).toContainText("compiler not found: no-such-g++", { timeout: 60_000 });
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toContainText("Not saved: Compiler: no-such-g++ isn't a program on PATH or a file");

    // g++ itself, and the Python step: saved for the builds and runs from now on, and kept
    await card.getByTestId("pref-cxx").fill("g++");
    await card.getByTestId("pref-step").selectOption("python");
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toHaveText("Saved: the builds, runs and jobs started from now on use them.");
    await expect(card.getByTestId("pref-save")).toBeDisabled();
    expect((await (await page.request.get("/api/preferences")).json()).saved).toMatchObject({ cxx: "g++", step: "python" });
    await page.reload();
    await page.getByTestId("page-build").click();
    await expect(card.getByTestId("pref-cxx")).toHaveValue("g++");
    await expect(card.getByTestId("pref-step")).toHaveValue("python");
    await page.getByTestId("doctor").click(); // the check checks it, and finds it
    await expect(page.getByTestId("doctor-lines").locator("li.ok").first()).toContainText("compiler", { timeout: 120_000 });

    // LemLib's source must be a LemLib checkout, the PROS CLI a program that's there
    await card.getByTestId("pref-lemlib_source").fill(WORKSPACE);
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toContainText("isn't a LemLib checkout");
    await card.getByTestId("pref-lemlib_source").fill("");
    await card.getByTestId("pref-pros").fill("no-such-pros");
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toContainText("Not saved: PROS CLI: no-such-pros isn't a program on PATH or a file");
    await card.getByRole("button", { name: "Revert" }).click(); // back to what's saved
    await expect(card.getByTestId("pref-pros")).toHaveValue("");
    await card.getByTestId("pref-lemlib_version").fill("0.5.6");
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toHaveText("Saved: the builds, runs and jobs started from now on use them.");
    expect((await (await page.request.get("/api/preferences")).json()).saved).toMatchObject({ cxx: "g++", step: "python", lemlib_version: "0.5.6", pros: "" });

    // both steps, compared at every step: offered, and said to be slow (VEXSIM_STEP=check)
    await card.getByTestId("pref-step").selectOption("check");
    await expect(card.getByTestId("pref-step").locator("option:checked")).toHaveText("check: both, compared at every step (slow; to find where they differ)");
    await expect(card.getByTestId("pref-notice")).toHaveCount(0); // the last save's "Saved" went with this change
    await card.getByTestId("pref-save").click();
    await expect(card.getByTestId("pref-notice")).toHaveText("Saved: the builds, runs and jobs started from now on use them.");
    expect((await (await page.request.get("/api/preferences")).json()).saved).toMatchObject({ step: "check" });
  } finally {
    await page.request.put("/api/preferences", { data: {} });
  }
});

test("builds with parallel compiles, and says when the number isn't one", async ({ page }) => {
  test.setTimeout(180_000);
  await page.getByTestId("page-build").click();
  const build = page.getByTestId("build-page");
  // a build with two parallel compiles (vexsim build --jobs 2); a number that isn't one says so
  await build.getByTestId("build-jobs").fill("2");
  const asked = nextJob(page);
  await build.getByTestId("build-examples/pros_projects/minimal_pros4").click();
  expect(await asked).toMatchObject({ kind: "build", project: "examples/pros_projects/minimal_pros4", workers: 2 });
  await expect(build.getByTestId("build-result")).toBeVisible({ timeout: 120_000 });
  await build.getByTestId("build-jobs").fill("0");
  await build.getByTestId("build-examples/pros_projects/minimal_pros4").click();
  await expect(build.getByRole("alert")).toContainText("Parallel compiles is a whole number from 1 to 64");
});
