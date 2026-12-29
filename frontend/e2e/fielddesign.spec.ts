import { readFileSync, rmSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { NEW, NEW_URL, TOKEN } from "../playwright.config";
import { PRACTICE_FIELD, removeFolder, writeWorkspaceFile } from "./fixtures";

// A field config's Design view: forms beside the field, written into its YAML in place, with
// Undo shared with the YAML view.

const WORKSPACE = resolve(import.meta.dirname, "../..");
// the practice field the examples had (e2e/fixtures.ts), three obstacles and six balls: made, then
// taken away
const HERE = "fielddesign-e2e";
const PRACTICE = `${HERE}/practice_elements.yaml`;

/** A point on the field (inches) as a point on the page, on the editor's diagram. */
async function onDiagram(page: Page, x: number, y: number): Promise<[number, number]> {
  const diagram = page.getByTestId("diagram");
  const box = (await diagram.boundingBox())!;
  const [scale, cx, cy] = ((await diagram.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

/** A field config opened in its editor's Design view. */
async function design(page: Page, path: string) {
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  await expect(page.getByTestId("field-design")).toBeVisible();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
}

/** A number typed in a box and written (Enter). */
async function type(page: Page, label: string, value: string) {
  const box = page.getByLabel(label, { exact: true });
  await box.fill(value);
  await box.press("Enter");
}

/** The YAML view's line that has `text` (CodeMirror draws the lines in view: the end of the
 * file is brought into view first, where `end`). */
async function yamlLine(page: Page, text: string, end = false) {
  await page.getByTestId("view-yaml").click();
  if (end) {
    await page.locator(".cm-content").click();
    await page.keyboard.press("Control+End");
  }
  return page.locator(".cm-line", { hasText: text });
}

// a loader's trapezoid on the wall, another robot, and the autonomous line
const MOVING = `${HERE}/moving.yaml`;
const MOVING_FIELD = `version: 1
name: Moving
size_in: [144, 144]
elements:
  - {type: obstacle, name: loader, shape: polygon, pos_in: [66, 50], points_in: [[1.87, 2.12], [1.87, -2.12], [-1.23, -1.35], [-1.23, 1.35]]}
  - {type: obstacle, name: blue robot, shape: rect, pos_in: [36, -36], size_in: [15, 15]}
  - {type: autonomous_line, pos_in: [0, 0]}
`;

// obstacles with no names of their own beside one the robot code puts there, named "obstacle 1"
const NUMBERED = `${HERE}/numbered.yaml`;
const NUMBERED_FIELD = `version: 1
name: Numbered
size_in: [144, 144]
elements:
  - {type: obstacle, name: barrier, shape: rect, pos_in: [0, 0], size_in: [48, 3]}
  - {type: obstacle, name: obstacle 1, shape: circle, pos_in: [24, 24], diameter_in: 10, changes: true, present: false}  # the stack
  - {type: obstacle, shape: circle, pos_in: [48, 48], diameter_in: 4}
`;

let problems: string[] = []; // the page's errors, which fail the test

test.beforeAll(() => {
  writeWorkspaceFile(PRACTICE, PRACTICE_FIELD);
  writeWorkspaceFile(MOVING, MOVING_FIELD);
  writeWorkspaceFile(NUMBERED, NUMBERED_FIELD);
});
test.afterAll(() => removeFolder(HERE));

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
});

test.afterEach(() => {
  expect(problems).toEqual([]);
});

test("the GPS strip can follow Skills or be set explicitly", async ({ page }) => {
  await design(page, PRACTICE);
  const strip = page.getByLabel("GPS strip");
  await expect(strip).toHaveValue("auto");
  for (const value of ["true", "false"]) {
    await strip.selectOption(value);
    await expect(strip).toHaveValue(value);
    await expect(await yamlLine(page, `gps_strip: ${value}`, true)).toHaveCount(1);
    await page.getByTestId("view-design").click();
  }
  await strip.selectOption("auto");
  await expect(strip).toHaveValue("auto");
  await expect(await yamlLine(page, "gps_strip:", true)).toHaveCount(0);
});

test("a field's Design view writes its forms into the YAML, which Undo takes back", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, PRACTICE), "utf-8");
  await design(page, PRACTICE);

  // the elements are one stop for Tab; the arrow keys go along them, each picked as it's reached
  await page.getByLabel("Field width (y) (in)").focus();
  await page.keyboard.press("Tab");
  await expect(page.getByLabel("GPS strip")).toBeFocused();
  await page.keyboard.press("Tab");
  await expect(page.getByLabel("Placement tolerance (in)")).toBeFocused();
  await page.keyboard.press("Tab");
  await expect(page.getByTestId("element-0-pick")).toBeFocused();
  await expect(page.getByTestId("element-0-form")).toBeVisible();
  await page.keyboard.press("ArrowDown");
  await expect(page.getByTestId("element-1-pick")).toBeFocused();
  await expect(page.getByTestId("element-1-form")).toBeVisible();
  await expect(page.getByTestId("element-0-form")).toHaveCount(0);
  await page.keyboard.press("Tab"); // on into its form, not along the list
  await expect(page.getByLabel("red goal name", { exact: true })).toBeFocused();

  // an element picked on the diagram is picked here, its form open and in view
  await page.mouse.click(...(await onDiagram(page, 0, -36))); // ball 6, at the end of the list
  await expect(page.getByTestId("element-8-pick")).toHaveAttribute("aria-pressed", "true");
  await expect(page.getByTestId("element-8-form")).toBeInViewport();
  // and one whose form has the keyboard is the one picked on the diagram: the arrow keys move it
  await page.getByTestId("element-1-pick").focus();
  await expect(page.getByTestId("element-1-form")).toBeVisible();
  await expect(page.getByTestId("element-8-form")).toHaveCount(0);
  await page.getByTestId("diagram").focus();
  await page.keyboard.press("ArrowUp");
  await expect(page.getByLabel("red goal y (in)")).toHaveValue("48.5");

  // the goal: a rectangle now, turned, low, and one the robot code puts there later
  const goal = page.getByTestId("element-1-form");
  await goal.getByLabel("red goal shape").selectOption("rect");
  await expect(goal.getByLabel("red goal length (in)")).toHaveValue("10"); // the circle's size
  await expect(goal.getByLabel("red goal diameter (in)")).toHaveCount(0);
  await type(page, "red goal heading (degrees)", "30");
  await type(page, "red goal height (in)", "6");
  await goal.getByLabel("red goal solid").click();
  await expect(goal.getByLabel("red goal solid")).not.toBeChecked();
  await goal.getByLabel("red goal color", { exact: true }).fill("#00aa55");
  await expect(goal.getByText("#00aa55")).toBeVisible();
  await type(page, "red goal seen within (in)", "18");
  // away at the start only once the robot code may change it, and changing while it's away
  await goal.getByLabel("red goal there at the start").click();
  await expect(page.getByTestId("config-notice")).toHaveText("red goal can be away at the start only if the robot code puts it there: tick Changes first.");
  await expect(goal.getByLabel("red goal there at the start")).toBeChecked();
  await goal.getByLabel("red goal changes").click();
  await expect(goal.getByLabel("red goal changes")).toBeChecked();
  await goal.getByLabel("red goal there at the start").click();
  await expect(goal.getByLabel("red goal there at the start")).not.toBeChecked();
  await goal.getByLabel("red goal changes").click();
  await expect(page.getByTestId("config-notice")).toHaveText('red goal isn\'t there at the start, so the robot code must put it there: tick "At start" before unticking Changes.');
  await expect(goal.getByLabel("red goal changes")).toBeChecked();
  await type(page, "red goal reflectivity", "0.5");
  await expect(page.getByTestId("element-1-pick")).toContainText("rectangle 10 × 10 in at -48, 48.5, turned 30°, away at the start");

  // a ball: its size, mass, friction and bounce, and its color taken away
  await page.getByTestId("element-3-pick").click();
  const ball = page.getByTestId("element-3-form");
  await type(page, "ball 1 diameter (in)", "6");
  await type(page, "ball 1 mass (kg)", "0.3");
  await type(page, "ball 1 friction", "0.5");
  await type(page, "ball 1 restitution", "1.5"); // more than it can be: said, not written
  await expect(page.getByTestId("config-notice")).toHaveText("ball 1's restitution is 1 or less.");
  await type(page, "ball 1 restitution", "0.6");
  await ball.getByRole("button", { name: "Clear ball 1 color" }).click();
  await expect(ball.getByText("none")).toBeVisible();

  // the field: its name and its walls
  await type(page, "Field name", "Home practice field");
  await type(page, "Field width (y) (in)", "140");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");

  // all of it in the YAML, in place, every comment as it was
  await expect(await yamlLine(page, "name: Home practice field")).toHaveCount(1);
  await expect(page.locator(".cm-line", { hasText: "size_in: [144, 140]" })).toHaveCount(1);
  await expect(page.locator(".cm-line", { hasText: "# Fixed obstacles: rect (size_in = length x width" })).toHaveCount(1);
  await expect(
    page.locator(".cm-line", {
      hasText:
        '- {type: obstacle, name: red goal, shape: rect, pos_in: [-48, 48.5], size_in: [10, 10], color: "#00aa55", heading_deg: 30, height_in: 6, solid: false, seen_within_in: 18, changes: true, present: false, reflectivity: 0.5}',
    }),
  ).toHaveCount(1);
  await expect(page.locator(".cm-line", { hasText: "- {type: piece, name: ball 1, pos_in: [-24, 24], diameter_in: 6, mass_kg: 0.3, friction: 0.5, restitution: 0.6}" })).toHaveCount(1);

  // Undo, a change at a time (the YAML view's history): back to the file as it was
  await page.getByTestId("view-design").click();
  await page.getByTestId("undo").click(); // the walls
  await expect(page.getByLabel("Field width (y) (in)")).toHaveValue("144");
  await expect(page.getByTestId("element-3-form")).toBeVisible(); // the ball still picked: the text's cursor is on it
  for (let i = 0; i < 16; i++) await page.getByTestId("undo").click(); // the name, the ball's 5, the goal's 9 and its move
  await expect(page.getByTestId("config-state")).toHaveText("no problems"); // the text it was saved as
  await expect(page.getByLabel("Field name")).toHaveValue("Practice field with game elements");
  await page.getByTestId("redo").click(); // the first change again: the goal moved
  await expect(page.getByTestId("element-1-pick")).toContainText("circle ⌀ 10 in at -48, 48.5");
  expect(readFileSync(resolve(WORKSPACE, PRACTICE), "utf-8")).toBe(original); // never saved
});

test("a pick stays through an Undo that moves the lines, and a double click on x takes one element away", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, PRACTICE), "utf-8");
  await design(page, PRACTICE);
  await page.getByTestId("element-3-pick").click(); // ball 1
  await expect(page.getByTestId("element-3-form")).toBeVisible();
  const name = page.getByTestId("field-name");
  await name.fill(""); // the field's name taken out: a line less above the balls
  await name.press("Enter");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await page.getByTestId("undo").click();
  await expect(name).toHaveValue("Practice field with game elements");
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.waitForTimeout(500); // (as long as a pick from the cursor would take)
  await expect(page.getByTestId("element-3-form")).toBeVisible(); // ball 1's still, not ball 2's
  await expect(page.getByTestId("element-4-form")).toHaveCount(0);

  // two clicks at once on x: ball 1 taken away; the second, made on the field before it, isn't
  await page.getByRole("button", { name: "Remove ball 1" }).dblclick();
  await expect(page.getByTestId("config-notice")).toContainText("so nothing was taken away");
  await expect(page.locator('[data-testid$="-pick"][data-testid^="element-"]')).toHaveCount(8);
  await expect(page.getByTestId("element-3-pick")).toContainText("ball 2"); // the next one, still there
  expect(readFileSync(resolve(WORKSPACE, PRACTICE), "utf-8")).toBe(original); // never saved
});

test("elements are copied, pasted, duplicated and put in another order, by their buttons and by keys, one Undo each", async ({ page }) => {
  await design(page, PRACTICE);
  const picks = page.locator('[data-testid$="-pick"][data-testid^="element-"] strong');
  const names = ["barrier", "red goal", "blue goal", "ball 1", "ball 2", "ball 3", "ball 4", "ball 5", "ball 6"];
  const notice = page.getByTestId("config-notice");
  await expect(picks).toHaveText(names);

  // by the buttons under the open form: the keyboard stays on the button, with the element
  await page.getByTestId("element-1-pick").click();
  await page.getByTestId("element-down").click();
  await expect(notice).toHaveText("Moved red goal to place 3 of 9.");
  await expect(picks).toHaveText(["barrier", "blue goal", "red goal", ...names.slice(3)]);
  await expect(page.getByTestId("element-2-form")).toBeVisible();
  await expect(page.getByTestId("element-down")).toBeFocused();
  await page.getByTestId("element-duplicate").click();
  await expect(notice).toHaveText("red goal 2 is a copy of red goal.");
  await expect(page.getByTestId("element-3-pick")).toHaveText("red goal 2 circle ⌀ 10 in at -36, 48");
  await expect(page.getByTestId("element-3-form")).toBeVisible();
  await page.getByTestId("undo").click();
  await page.getByTestId("undo").click();
  await expect(picks).toHaveText(names);
  await expect(page.getByTestId("config-state")).toHaveText("no problems");

  // by keys in the list, two presses at once moving it two places; and at its end it stays
  await page.getByTestId("element-7-pick").focus();
  await page.keyboard.press("Alt+ArrowDown");
  await expect(notice).toHaveText("Moved ball 5 to place 9 of 9.");
  await expect(page.getByTestId("element-8-pick")).toBeFocused();
  await expect(page.getByTestId("element-down")).toBeDisabled();
  await page.keyboard.press("Alt+ArrowDown");
  await page.keyboard.press("Alt+ArrowUp");
  await page.keyboard.press("Alt+ArrowUp");
  await expect(picks).toHaveText([...names.slice(0, 6), "ball 5", "ball 4", "ball 6"]);
  await expect(page.getByTestId("element-6-pick")).toBeFocused();
  await page.keyboard.press("Control+c");
  await expect(notice).toHaveText("Copied ball 5: Ctrl+V pastes a copy, into this field or another.");
  await page.keyboard.press("Control+v");
  await expect(notice).toHaveText("Pasted a copy of ball 5: ball 7.");
  await expect(page.getByTestId("element-7-pick")).toBeFocused();
  await expect(page.getByTestId("element-7-pick")).toHaveAttribute("aria-pressed", "true");

  // on the diagram, the same keys; a line of the list dragged to another's place
  await page.getByTestId("element-0-pick").click();
  await page.getByTestId("diagram").focus();
  await page.keyboard.press("Control+d");
  await expect(notice).toHaveText("barrier 2 is a copy of barrier.");
  await page.keyboard.press("Alt+ArrowDown");
  await expect(picks).toHaveText(["barrier", "red goal", "barrier 2", ...names.slice(2, 6), "ball 5", "ball 7", "ball 4", "ball 6"]);
  await page.getByTestId("element-2-pick").dragTo(page.getByTestId("element-0-pick"));
  await expect(notice).toHaveText("Moved barrier 2 to place 1 of 11.");
  await expect(picks.first()).toHaveText("barrier 2");

  // pasted into another field open beside it, in its place there
  await page.getByTestId(`item-${MOVING}`).click({ button: "right" });
  await page.getByTestId(`edit-${MOVING}`).click();
  const other = page.getByLabel(`Editing ${MOVING}`);
  await other.getByTestId("view-design").click();
  await other.getByTestId("element-paste").click();
  await expect(other.getByTestId("config-notice")).toHaveText("Pasted a copy of ball 5: ball 5.");
  await expect(other.getByTestId("element-3-pick")).toHaveText("ball 5 piece ⌀ 7 in, 0.25 kg at 0, 36");
  await expect(other.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
});

test("an obstacle keeps from getting the name of one the robot code changes, and one that's away at the start is drawn apart", async ({ page }) => {
  await design(page, NUMBERED);
  const diagram = page.getByTestId("diagram");
  await expect(diagram).toHaveAttribute("data-away", "obstacle 1");
  const key = page.getByTestId("diagram-key");
  await expect(key.locator("li")).toHaveText(["On the field at the start", "Away at the start"]);
  await expect(page.getByTestId("element-2-pick")).toHaveText("obstacle 2 circle ⌀ 4 in at 48, 48");
  // with the barrier gone it would be obstacle 1, which the robot code puts there: it keeps its name
  await page.getByRole("button", { name: "Remove barrier" }).click();
  await expect(page.getByTestId("config-notice")).toHaveText('Took barrier away (Undo brings it back). The one at 48, 48 is named "obstacle 2", as it was called (with no name it would be "obstacle 1", which the robot code changes).');
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await expect(page.getByTestId("element-1-pick")).toHaveText("obstacle 2 circle ⌀ 4 in at 48, 48");
  // one Undo for it all; and with none away, no key
  await page.getByTestId("undo").click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.getByTestId("element-1-pick").click();
  await page.getByLabel("obstacle 1 there at the start").click();
  await expect(diagram).toHaveAttribute("data-away", "");
  await expect(key).toHaveCount(0);
});

test("New field opens in the Design view: elements and pushes added and taken away", async ({ page }) => {
  const made = "examples/fields/shoving_field.yaml"; // beside the other fields; taken away after
  const file = resolve(WORKSPACE, made);
  try {
    await page.getByTestId("new-field").click();
    await page.getByTestId("new-field-name").fill("Shoving field");
    await expect(page.getByTestId("new-field-path")).toHaveValue(made);
    await page.getByTestId("new-field-create").click();
    await expect(page.getByTestId("field-design")).toBeVisible();
    await expect(page.getByTestId("yaml-editor")).toBeHidden();
    await expect(page.getByTestId("elements")).toContainText("None yet.");

    // a square in the middle, a circle and a piece beside it, each where there's room
    await page.getByTestId("add-rect").click();
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 rectangle 6 × 6 in at 0, 0");
    await expect(page.getByTestId("element-0-form")).toBeVisible(); // picked as it lands
    await page.getByTestId("add-circle").click();
    await expect(page.getByTestId("element-1-pick")).toHaveText("obstacle 2 circle ⌀ 4 in at 6, 0");
    await page.getByTestId("add-piece").click();
    await expect(page.getByTestId("element-2-pick")).toHaveText("piece 1 piece ⌀ 4 in, 0.1 kg at 0, 6");
    await expect(page.getByTestId("element-2-form")).toBeVisible();
    await expect(page.getByTestId("element-1-form")).toHaveCount(0);
    // and the square taken away
    await page.getByRole("button", { name: "Remove obstacle 1" }).click();
    await expect(page.getByTestId("elements").locator("li")).toHaveCount(2);
    await expect(page.getByTestId("element-0-pick")).toContainText("obstacle 2");

    // other robots' pushes: three, sooner and in a shorter window; a distance back to its default
    await expect(page.getByTestId("pushes")).toContainText("None: nothing shoves the robot");
    await page.getByTestId("add-pushes").click();
    await expect(page.getByTestId("pushes-count")).toHaveValue("1");
    // nothing picked since the square went, and a change doesn't pick what's on the line the
    // text's cursor was left on
    await expect(page.getByTestId("elements").locator(".element-form")).toHaveCount(0);
    await expect(page.getByTestId("pushes-distance")).toHaveValue("4"); // the defaults, not written
    await type(page, "Pushes count", "3");
    await type(page, "Pushes distance (in)", "6");
    await type(page, "Pushes after (s)", "2");
    await type(page, "Pushes within (s)", "10");
    await expect(page.getByTestId("pushes-summary")).toContainText("3 shoves of 6 in, at random from 2 s to 12 s into the run");
    await type(page, "Pushes distance (in)", ""); // blank: its default
    await expect(page.getByTestId("pushes-summary")).toContainText("3 shoves of 4 in");
    await expect(page.getByTestId("pushes-distance")).toHaveValue("4");
    await type(page, "Pushes count", "0");
    await expect(page.getByTestId("config-notice")).toHaveText("The pushes' count is 1 or more.");
    await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
    await page.getByTestId("save-config").click();
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");
    let saved = readFileSync(file, "utf-8");
    expect(saved).toContain(
      [
        "#   - {type: piece, name: ball, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25}", // the template's comments stay
        "elements:",
        "  - {type: obstacle, name: obstacle 2, shape: circle, pos_in: [6, 0], diameter_in: 4}",
        "  - {type: piece, name: piece 1, pos_in: [0, 6], diameter_in: 4, mass_kg: 0.1}",
        "pushes: {count: 3, after_s: 2, within_s: 10}\n",
      ].join("\n"),
    );

    // the pushes and the elements taken away: an empty list, as it began
    await page.getByTestId("remove-pushes").click();
    await expect(page.getByTestId("add-pushes")).toBeVisible();
    await page.getByRole("button", { name: "Remove piece 1" }).click();
    // (taken away before the next is: one clicked while the last is still being written is
    // refused, the list's places being about to move, and the server may be busy listing the
    // folder the save changed)
    await expect(page.getByTestId("elements").locator("li")).toHaveCount(1);
    await page.getByRole("button", { name: "Remove obstacle 2" }).click();
    await expect(page.getByTestId("elements")).toContainText("None yet.");
    await page.getByTestId("save-config").click();
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");
    saved = readFileSync(file, "utf-8");
    expect(saved).toContain("#   - {type: piece, name: ball, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25}\nelements: []\n");
    expect(saved).not.toContain("pushes:");
  } finally {
    rmSync(file, { force: true });
  }
});

test("A polygon is added, moved, turned and raised like any obstacle, its corners in its form, and its shape changed", async ({ page }) => {
  const made = "examples/fields/polygon_field.yaml"; // beside the other fields; taken away after
  const file = resolve(WORKSPACE, made);
  try {
    await page.getByTestId("new-field").click();
    await page.getByTestId("new-field-name").fill("Polygon field");
    await expect(page.getByTestId("new-field-path")).toHaveValue(made);
    await page.getByTestId("new-field-create").click();
    await expect(page.getByTestId("field-design")).toBeVisible();

    // a hexagon in the middle, with its corners
    await page.getByTestId("add-polygon").click();
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 polygon of 6 corners, 6 in across at 0, 0");
    await expect(page.getByTestId("element-0-corners").locator("tbody tr")).toHaveCount(6);
    await expect(page.getByLabel("obstacle 1 corner 2 y (in)")).toHaveValue("2.598");
    await type(page, "obstacle 1 x (in)", "24");
    await type(page, "obstacle 1 heading (degrees)", "30");
    await type(page, "obstacle 1 bottom (in)", "3.4");
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 polygon of 6 corners, 6 in across at 24, 0, turned 30°, 3.4 in up");
    // dragged on the diagram: its center moves, and its corners with it
    const [x0, y0] = await onDiagram(page, 24, 0);
    const [x1, y1] = await onDiagram(page, 24, 12);
    await page.mouse.move(x0, y0);
    await page.mouse.down();
    await page.mouse.move(x1, y1, { steps: 5 });
    await page.mouse.up();
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 polygon of 6 corners, 6 in across at 24, 12, turned 30°, 3.4 in up");

    // a rectangle around it, then a polygon of the rectangle's corners
    await page.getByLabel("obstacle 1 shape").selectOption("rect");
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 rectangle 6 × 5.196 in at 24, 12, turned 30°, 3.4 in up");
    await page.getByLabel("obstacle 1 shape").selectOption("polygon");
    await expect(page.getByTestId("element-0-pick")).toHaveText("obstacle 1 polygon of 4 corners, 7.94 in across at 24, 12, turned 30°, 3.4 in up");
    await page.getByTestId("save-config").click();
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");
    expect(readFileSync(file, "utf-8")).toContain(
      "  - {type: obstacle, name: obstacle 1, shape: polygon, pos_in: [24, 12], points_in: [[3, 2.598], [-3, 2.598], [-3, -2.598], [3, -2.598]], heading_deg: 30, bottom_in: 3.4}\n",
    );
  } finally {
    rmSync(file, { force: true });
  }
});

test("what the field's YAML can't take isn't written: an anchor's values, and a change that wouldn't read", async ({ page }) => {
  // a field of the team's own, in a folder of its own: a goal written once and used twice
  const path = "anchored_goals.yaml";
  writeFileSync(
    join(NEW, path),
    [
      "version: 1",
      "name: Anchored goals",
      "size_in: [144, 144]",
      "elements:",
      '  - &goal {type: obstacle, name: red goal, shape: circle, pos_in: [-48, 48], diameter_in: 10, color: "#d33f49"}',
      '  - {<<: *goal, name: blue goal, pos_in: [48, -48], color: "#2a78d6"}',
      "  - {type: piece, name: ball, pos_in: [0, 24], diameter_in: 7, mass_kg: 0.25}",
      "",
    ].join("\n"),
  );
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    await design(page, path);

    // its size comes from the anchor: changed in the text, where it's written, as the notice says
    await page.getByTestId("element-1-pick").click();
    await type(page, "blue goal diameter (in)", "12");
    await expect(page.getByTestId("config-notice")).toHaveText("elements[1].diameter_in comes from an anchor, an alias or a merge (<<): change it in the text, where it's written");
    await expect(page.getByLabel("blue goal diameter (in)")).toHaveValue("10");
    problems = problems.filter((problem) => !problem.includes("status of 422")); // (the refusal, as the browser notes it)
    // what's its own is changed
    await type(page, "blue goal name", "far goal");
    await expect(page.getByTestId("element-1-pick")).toContainText("far goal");

    // a change that would leave the YAML unreadable isn't made, whatever sends it (here the
    // request is changed on its way, as a form that let it through would send it)
    await page.route("**/api/config/patch", async (route) => {
      const body = route.request().postDataJSON();
      body.edits = body.edits.map((edit: { location: string }) => (edit.location.endsWith(".restitution") ? { ...edit, value: 1.5 } : edit));
      await route.continue({ postData: JSON.stringify(body) });
    });
    await page.getByTestId("element-2-pick").click();
    await type(page, "ball restitution", "0.5");
    await expect(page.getByTestId("config-notice")).toHaveText(
      "That would leave the field's YAML unreadable (elements[2].restitution: Input should be less than or equal to 1), so it wasn't made.",
    );
    await expect(page.getByLabel("ball restitution")).toHaveValue("0.3");
    await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes"); // the rename, and nothing else
    await expect(page.getByTestId("field-design").getByRole("status")).toHaveCount(0); // it reads: the forms aren't stale
  } finally {
    rmSync(join(NEW, path), { force: true });
  }
});

test("a polygon's corners, an obstacle's path, what a benchmark moves and the lines on the floor are set in their forms", async ({ page }) => {
  await design(page, MOVING);
  const notice = page.getByTestId("config-notice");

  // the loader's corners: one that would put a notch in it isn't written
  await page.getByTestId("element-0-pick").click();
  const corners = page.getByTestId("element-0-corners").locator("tbody tr");
  await expect(corners).toHaveCount(4);
  await type(page, "loader corner 3 x (in)", "5");
  await expect(notice).toContainText("loader's corners can't be that: it would turn inward at corner");
  await expect(page.getByLabel("loader corner 3 x (in)")).toHaveValue("-1.23");
  await type(page, "loader corner 3 x (in)", "-2");
  await expect(page.getByTestId("element-0-pick")).toContainText("polygon of 4 corners");
  await page.getByTestId("element-0-add-corner").click(); // halfway from the last back to the first
  await expect(corners).toHaveCount(5);
  await expect(page.getByLabel("loader corner 5 x (in)")).toHaveValue("0.32");
  await page.getByRole("button", { name: "Remove corner 5 of loader" }).click();
  await expect(corners).toHaveCount(4);
  await page.getByRole("button", { name: "Remove corner 1 of loader" }).click();
  await expect(corners).toHaveCount(3);
  await expect(page.getByRole("button", { name: "Remove corner 1 of loader" })).toBeDisabled();
  await page.getByTestId("undo").click();
  await expect(corners).toHaveCount(4);
  // what it's on, for a benchmark that moves things
  await page.getByTestId("element-0-placement").locator("summary").click();
  await page.getByLabel("loader wall").selectOption("right");
  await expect(page.getByLabel("loader wall")).toHaveValue("right");
  await type(page, "Placement tolerance (in)", "-1");
  await expect(notice).toHaveText("The placement tolerance is 0 or more.");
  await type(page, "Placement tolerance (in)", "1");
  await expect(page.getByLabel("Placement tolerance (in)")).toHaveValue("1");

  // the other robot's path: only one that isn't solid has one, its times go up, and a point past
  // the walls is written but wrong, said under its form
  await page.getByTestId("element-1-pick").click();
  await page.getByTestId("element-1-path").locator("summary").click();
  await page.getByTestId("element-1-add-way").click();
  await expect(notice).toHaveText("blue robot is solid, and only the sensors can meet one on a path: untick Solid first.");
  await page.getByLabel("blue robot solid").click();
  await expect(page.getByLabel("blue robot solid")).not.toBeChecked();
  await page.getByTestId("element-1-add-way").click();
  await expect(page.getByLabel("blue robot path point 1 time (s)")).toHaveValue("1");
  await type(page, "blue robot path point 1 time (s)", "3");
  await expect(page.getByLabel("blue robot path point 1 time (s)")).toHaveValue("3");
  await page.getByTestId("element-1-add-way").click();
  await expect(page.getByLabel("blue robot path point 2 time (s)")).toHaveValue("4");
  await type(page, "blue robot path point 2 time (s)", "2");
  await expect(notice).toHaveText("Point 2's time is after 3 s: a path's times go up.");
  await type(page, "blue robot path point 2 y (in)", "80");
  await expect(page.getByTestId("element-1-issues")).toContainText("is outside the walls");
  await type(page, "blue robot path point 2 y (in)", "36");
  await expect(page.getByTestId("element-1-issues")).toHaveCount(0);
  await page.getByLabel("blue robot solid").click();
  await expect(notice).toHaveText("blue robot is on a path, and only the sensors can meet one that is: take its path away first.");
  await expect(page.getByLabel("blue robot solid")).not.toBeChecked();

  // the line: across the field, then a length of the game's other tape, drawn as it's changed
  await page.getByTestId("element-2-pick").click();
  await expect(page.getByTestId("element-2-pick")).toHaveText("line 0 divider across the field, at 0, 0, 90°");
  await expect(page.getByTestId("diagram")).toHaveAttribute("data-lines", "line 0:divider");
  await page.getByLabel("line 0 role").selectOption("load_zone");
  await type(page, "line 0 length (in)", "30");
  await type(page, "line 0 name", "red zone");
  await expect(page.getByTestId("element-2-pick")).toHaveText("red zone load zone tape 30 in long, at 0, 0, 90°");
  await expect(page.getByTestId("diagram")).toHaveAttribute("data-lines", "red zone:load_zone");
  await type(page, "red zone width (in)", "0");
  await expect(notice).toHaveText("red zone's width is more than 0.");
  await type(page, "red zone length (in)", ""); // wall to wall again
  await expect(page.getByLabel("red zone length (in)")).toHaveAttribute("placeholder", "all");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");

  await expect(await yamlLine(page, "placement_tolerance_in: 1")).toHaveCount(1);
  for (const text of [
    "- {type: obstacle, name: loader, shape: polygon, pos_in: [66, 50], points_in: [[1.87, 2.12], [1.87, -2.12], [-2, -1.35], [-1.23, 1.35]], wall: right}",
    "- {type: obstacle, name: blue robot, shape: rect, pos_in: [36, -36], size_in: [15, 15], solid: false, trajectory: [[3, 27.515, -27.515], [4, 19.03, 36]]}",
    "- {type: autonomous_line, pos_in: [0, 0], role: load_zone, name: red zone}",
  ]) {
    await expect(page.locator(".cm-line", { hasText: text })).toHaveCount(1);
  }
  expect(readFileSync(resolve(WORKSPACE, MOVING), "utf-8")).toBe(MOVING_FIELD); // never saved
});
