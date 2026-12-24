import { existsSync, readFileSync, rmSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

const WORKSPACE = resolve(import.meta.dirname, "../..");
const ROBOT = "examples/robots/full_omni_6m.yaml";
const COPY = "examples/robots/full_omni_6m_copy.yaml"; // made, then deleted, by the tests
const OTHER = "examples/robots/1239e_six_bar_cad.yaml";
const PROGRAM = "examples/programs/tour.py";
const PROJECT = "examples/pros_projects/minimal_pros4";

/** A point on the robot (inches) as a point on the page, on the open editor's diagram. */
async function onDiagram(page: Page, x: number, y: number): Promise<[number, number]> {
  const diagram = page.locator('[data-testid="config-editor"]:not([hidden]) [data-testid="diagram"]');
  const box = (await diagram.boundingBox())!;
  const [scale, cx, cy] = ((await diagram.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

/** Open a config's editor from its menu, and wait for its file: a key pressed on a diagram
 * that has nothing drawn yet does nothing. */
async function edit(page: Page, path: string): Promise<void> {
  await page.getByTestId(`item-${path}`).click({ button: "right" });
  await page.getByTestId(`edit-${path}`).click();
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", path);
  await expect(editor.getByTestId("config-state")).not.toContainText("checking");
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

test.afterEach(() => {
  expect(problems).toEqual([]);
});

test("a workspace item's menu edits it, duplicates it and deletes it", async ({ page }) => {
  const copy = resolve(WORKSPACE, COPY);
  try {
    // a right-click opens it, Escape closes it
    await page.getByTestId(`item-${ROBOT}`).click({ button: "right" });
    const menu = page.getByTestId("item-menu");
    await expect(menu.getByRole("menuitem")).toHaveText(["Edit", "Duplicate", "Delete…"]);
    await page.keyboard.press("Escape");
    await expect(menu).toHaveCount(0);

    // Duplicate (from its ⋯ button): a copy beside it, named as one, with all the rest as it was
    await page.getByTestId(`menu-${ROBOT}`).click();
    await page.getByTestId(`duplicate-${ROBOT}`).click();
    const made = page.getByTestId(`item-${COPY}`);
    await expect(made).toContainText("Example 6-motor full omni (copy)");
    const original = readFileSync(resolve(WORKSPACE, ROBOT), "utf-8");
    expect(readFileSync(copy, "utf-8")).toBe(original.replace("name: Example 6-motor full omni", "name: Example 6-motor full omni (copy)"));

    // Edit opens it in its editor; Delete asks first, then takes it, and its editor, away
    await edit(page, COPY);
    await made.click({ button: "right" });
    await page.getByTestId(`delete-${COPY}`).click();
    await expect(menu).toContainText(`Delete ${COPY}? It can't be undone.`);
    await page.getByTestId(`delete-${COPY}-confirm`).click();
    await expect(made).toHaveCount(0);
    await expect(page.getByTestId("config-editor")).toHaveCount(0);
    expect(existsSync(copy)).toBe(false);
  } finally {
    rmSync(copy, { force: true });
  }
});

test("a program is edited in your editor; a project's folder isn't copied or deleted here", async ({ page }) => {
  await page.getByTestId(`item-${PROGRAM}`).click({ button: "right" });
  const edit = page.getByTestId(`edit-${PROGRAM}`);
  await expect(edit).toHaveText("Edit in VS Code");
  await expect(edit).toHaveAttribute("href", /^vscode:\/\/file\/.*\/examples\/programs\/tour\.py:1$/);
  await page.keyboard.press("Escape");
  await page.getByTestId(`menu-${PROJECT}`).click();
  await expect(page.getByTestId(`edit-${PROJECT}`)).toHaveAttribute("href", /\/minimal_pros4\/src\/main\.cpp:1$/);
  for (const action of ["duplicate", "delete"]) {
    await expect(page.getByTestId(`${action}-${PROJECT}`)).toHaveAttribute("aria-disabled", "true");
    await expect(page.getByTestId(`${action}-${PROJECT}`)).toHaveAttribute("title", /a folder/);
  }
});

test("a group of the list folds away by its heading, and the browser keeps it folded", async ({ page }) => {
  const heading = page.getByTestId("fold-program");
  const program = page.getByTestId(`item-${PROGRAM}`);
  await expect(heading).toHaveAttribute("aria-expanded", "true"); // every group starts open
  await expect(program).toBeVisible();
  const list = page.locator(`[id="${await heading.getAttribute("aria-controls")}"]`); // the list it folds
  await expect(list.getByTestId(`item-${PROGRAM}`)).toBeAttached();

  // a click folds it to its heading, which keeps its title and its count
  await heading.click();
  await expect(heading).toHaveAttribute("aria-expanded", "false");
  await expect(program).toBeHidden();
  await expect(heading).toContainText("Python programs");
  await expect(heading.locator(".count")).toHaveText(/^\d+$/);
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible(); // the other groups as they were

  // loaded again: still folded, its items listed under it
  await page.reload();
  await expect(heading).toHaveAttribute("aria-expanded", "false");
  await expect(program).toBeAttached();
  await expect(program).toBeHidden();
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();

  // and opened again, it stays open
  await heading.click();
  await expect(heading).toHaveAttribute("aria-expanded", "true");
  await expect(program).toBeVisible();
  await page.reload();
  await expect(heading).toHaveAttribute("aria-expanded", "true");
  await expect(program).toBeVisible();
});

test("a group's New… stays on its heading's line and can be clicked, however wide the letters are", async ({ page }) => {
  // Linux's letters are wider than Windows': after "Benchmark scenarios 15" there was no room for
  // New…, and it fell to the list below, under the first item. Here, spaced out as a reader can ask.
  const headings = page.locator("#sidebar .group h2");
  await expect(page.getByTestId("new-scenario")).toBeAttached(); // listed
  for (const letters of ["normal", "0.12em", "0.3em"]) {
    await headings.locator(".group-fold").evaluateAll((all, spacing) => all.forEach((title) => ((title as HTMLElement).style.letterSpacing = spacing)), letters);
    for (const kind of ["robot", "field", "scenario", "route"]) {
      const add = page.getByTestId(`new-${kind}`);
      await add.click({ trial: true, timeout: 5_000 }); // nothing covers it
      const at = (await add.boundingBox())!;
      const heading = (await headings.filter({ has: add }).boundingBox())!;
      const middle = at.y + at.height / 2;
      expect(middle, `${kind}, letters ${letters}`).toBeGreaterThan(heading.y);
      expect(middle, `${kind}, letters ${letters}`).toBeLessThan(heading.y + heading.height);
      const title = (await page.getByTestId(`fold-${kind}`).boundingBox())!;
      expect(title.x + title.width, `${kind}, letters ${letters}`).toBeLessThanOrEqual(at.x + 0.5); // beside its title
    }
  }
});

test("from the keyboard, a group's heading is on the list's way down: Enter folds it, and Down passes its items by", async ({ page }) => {
  const heading = page.getByTestId("fold-robot");
  const focused = () => page.evaluate(() => document.activeElement?.getAttribute("data-testid") ?? "");
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible(); // listed: else Tab passes the list by
  await page.getByTestId("tab-workspace").click();
  await page.keyboard.press("Tab"); // to the list, one stop
  expect(await focused()).toMatch(/^item-/); // the robot that's picked
  await page.keyboard.press("Home");
  await expect(heading).toBeFocused(); // the first group's heading
  await page.keyboard.press("Enter");
  await expect(heading).toHaveAttribute("aria-expanded", "false");
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeHidden();
  await expect(heading).toBeFocused(); // the keyboard stays where it was
  await page.keyboard.press("ArrowDown");
  await expect(page.getByTestId("new-robot")).toBeFocused(); // its New…, still there
  await page.keyboard.press("ArrowDown");
  await expect(page.getByTestId("fold-field")).toBeFocused(); // past the robots, folded away
  await page.keyboard.press("ArrowUp");
  await page.keyboard.press("ArrowUp");
  await page.keyboard.press("Enter");
  await expect(heading).toHaveAttribute("aria-expanded", "true");
  await page.keyboard.press("ArrowDown");
  await page.keyboard.press("ArrowDown");
  expect(await focused()).toMatch(/^item-examples\/robots\//); // its first robot
});

test("an item made in a folded group opens it, to show the item", async ({ page }) => {
  const made = "examples/fields/folded_away.yaml"; // beside the other fields; taken away after
  const heading = page.getByTestId("fold-field");
  try {
    await heading.click();
    await expect(page.getByTestId("item-examples/fields/v5rc_empty.yaml")).toBeHidden();
    await page.getByTestId("new-field").click(); // (its New… is still there)
    await page.getByTestId("new-field-name").fill("Folded away");
    await expect(page.getByTestId("new-field-path")).toHaveValue(made);
    await page.getByTestId("new-field-create").click();
    const item = page.getByTestId(`item-${made}`);
    await expect(item).toBeVisible();
    await expect(item).toHaveClass(/\bfresh\b/); // lit up a moment, as a copy is
    await expect(heading).toHaveAttribute("aria-expanded", "true");
    await expect(page.getByTestId("item-examples/fields/v5rc_empty.yaml")).toBeVisible();
    await page.reload();
    await expect(heading).toHaveAttribute("aria-expanded", "true"); // open for good
  } finally {
    rmSync(resolve(WORKSPACE, made), { force: true });
  }
});

test("Ctrl+C and Ctrl+V copy a robot's parts: into the robot, and into another", async ({ page }) => {
  const before = [ROBOT, OTHER].map((path) => readFileSync(resolve(WORKSPACE, path), "utf-8"));
  await edit(page, ROBOT);
  await page.getByTestId("view-design").click();
  const notice = page.getByTestId("config-notice");

  // a wheel: its copy is the next of its name, driven by its motor group
  await page.mouse.click(...(await onDiagram(page, 5.5, 6))); // lf
  await page.keyboard.press("Control+c");
  await expect(notice).toHaveText("Copied wheel lf: Ctrl+V pastes a copy, into this robot or another.");
  await page.keyboard.press("Control+v");
  await page.keyboard.press("Control+v");
  await expect(notice).toHaveText("Pasted wheel lf3.");
  await expect(page.getByTestId("wheels").locator("tbody tr")).toHaveCount(8);
  await expect(page.getByTestId("group-left").getByLabel("lf3")).toBeChecked();
  await expect(page.locator('[data-path="drivetrain.wheels[7]"]')).toHaveClass(/\bon\b/); // selected

  // a part of its shape (a footprint, until now)
  await page.mouse.click(...(await onDiagram(page, -4, -4)));
  await page.keyboard.press("Control+c");
  await page.keyboard.press("Control+v");
  await expect(notice).toHaveText("Pasted a copy of the rectangle.");
  await expect(page.getByTestId("shape-part-1")).toHaveText("Rectangle 15 × 15 in at 1, -1");

  // a sensor, on the first free port, into the 1239E robot
  await page.mouse.click(...(await onDiagram(page, 7, 0))); // the distance sensor, port 13
  await page.keyboard.press("Control+c");
  await expect(notice).toContainText("Copied the distance sensor on port 13");
  await edit(page, OTHER);
  await page.mouse.click(...(await onDiagram(page, 0, -3))); // its diagram has the keyboard
  await page.keyboard.press("Control+v");
  await expect(page.locator('[data-testid="config-editor"]:not([hidden]) [data-testid="config-notice"]')).toHaveText("Pasted a distance sensor on port 1."); // 13 is a drive motor's there: the first free port
  await expect(page.getByTestId(`page-${OTHER}`)).toContainText("●");
  expect([ROBOT, OTHER].map((path) => readFileSync(resolve(WORKSPACE, path), "utf-8"))).toEqual(before); // never saved
});
