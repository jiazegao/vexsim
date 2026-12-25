import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Locator, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { removeFolder, writeWorkspaceFile } from "./fixtures";

// Every key of a robot, a field and a benchmark scenario, set by its control in the Design view.
// keys/robot.json, field.json and scenario.json have an entry for each: the control, what's done
// with it, and what the YAML has after. They're also what tests/test_app_covers.py reads to say
// that no key is left to the YAML view.

/** `control`: its accessible name, or `testid:...`. `writes`: what the YAML gets more of. `open`:
 * what shows the control, clicked first (a folded part opened). `undo`: taken back after. */
interface Entry {
  key: string;
  control: string;
  do: "fill" | "select" | "check" | "uncheck" | "click" | "draw";
  value?: string;
  writes: string;
  open?: string;
  undo?: boolean;
}

const HERE = "keys-e2e";
const ROBOT = `version: 1
name: Keys
body:
  mass_kg: 6
  footprint_in: [15, 15]
  cg_in: [0, 0, 4]
drivetrain:
  type: differential
  wheels:
    - {name: lf, pos_in: [5, 6], type: omni, diameter_in: 3.25}
    - {name: lb, pos_in: [-5, 6], type: omni, diameter_in: 3.25}
    - {name: rf, pos_in: [5, -6], type: omni, diameter_in: 3.25}
    - {name: rb, pos_in: [-5, -6], type: omni, diameter_in: 3.25}
  gearing:
    left: {motors: [1, 2], cartridge: blue, wheels: [lf, lb]}
    right: {motors: [-3, -4], cartridge: blue, wheels: [rf, rb]}
mechanisms:
  lift: {motors: [5, 6], cartridge: green}
sensors:
  - {type: imu, port: 10}
  - {type: rotation, port: 11}
  - {type: distance, port: 12, pos_in: [7, 0]}
  - {type: gps, port: 13, pos_in: [0, 0]}
overrides:
  wheel.omni.lateral_mu: 0.2
`;
const FIELD = `version: 1
name: Keys
size_in: [144, 144]
elements:
  - {type: obstacle, name: box, shape: rect, pos_in: [0, 0], size_in: [10, 10]}
  - {type: obstacle, name: loader, shape: polygon, pos_in: [60, 50], points_in: [[1.87, -2.12], [1.87, 2.12], [-1.23, 1.35], [-1.23, -1.35]]}
  - {type: piece, name: ball, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25}
  - {type: autonomous_line, name: tape, pos_in: [0, 0]}
`;
const SCENARIO = `version: 1
name: Keys
robot: ../examples/robots/full_omni_6m.yaml
task: {type: move_to_point, x: 24, y: 24}
controllers:
  - {name: point, options: {max_volts: 9}}
`;

let problems: string[] = []; // the page's errors, which fail the test

test.beforeAll(() => {
  writeWorkspaceFile(`${HERE}/robot.yaml`, ROBOT);
  writeWorkspaceFile(`${HERE}/field.yaml`, FIELD);
  writeWorkspaceFile(`${HERE}/scenario.yaml`, SCENARIO);
});
test.afterAll(() => removeFolder(HERE));

test.beforeEach(({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
});

test.afterEach(() => {
  expect(problems).toEqual([]);
});

/** Whatever shows a control, opened: a folded part, or an element's form. */
async function open(editor: Locator, testid: string) {
  const at = editor.getByTestId(testid);
  if ((await at.evaluate((el) => el.tagName)) !== "DETAILS") await at.click();
  else if ((await at.getAttribute("open")) === null) await at.locator("summary").click();
}

/** A shape drawn on the robot's diagram: from the first point (inches) to the last, by dragging,
 * or by a click at each. */
async function draw(page: Page, editor: Locator, points: [number, number][]) {
  const diagram = editor.getByTestId("diagram");
  const box = (await diagram.boundingBox())!;
  const [scale, cx, cy] = ((await diagram.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  const at = points.map(([x, y]): [number, number] => [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale]);
  if (points.length > 2) {
    for (const point of at) await page.mouse.click(...point);
    return;
  }
  await page.mouse.move(...at[0]);
  await page.mouse.down();
  await page.mouse.move(...at[1], { steps: 4 });
  await page.mouse.up();
}

async function act(page: Page, editor: Locator, entry: Entry) {
  const control = entry.control.startsWith("testid:") ? editor.getByTestId(entry.control.slice("testid:".length)) : editor.getByLabel(entry.control, { exact: true });
  if (entry.do === "select") await control.selectOption(entry.value!);
  else if (entry.do === "fill") {
    await control.fill(entry.value!);
    const kind = await control.evaluate((el) => (el instanceof HTMLInputElement ? el.type : el.tagName));
    if (entry.key === "Scenario.localizers") await editor.getByTestId("add-localizer-file").click(); // (typed, then added)
    else if (kind !== "color") await control.press(kind === "TEXTAREA" ? "Tab" : "Enter"); // (a color is written as it's picked)
  } else if (entry.do === "draw") {
    await control.click(); // the tool
    await draw(page, editor, entry.value!.split(" ").map((point) => point.split(",").map(Number) as [number, number]));
  } else {
    if (entry.do !== "click") await expect(control).toBeChecked({ checked: entry.do === "uncheck" });
    await control.click();
  }
}

const times = (text: string, part: string) => text.split(part).length - 1;

for (const kind of ["robot", "field", "scenario"] as const) {
  test(`every key of a ${kind} is set by its control in the Design view`, async ({ page }) => {
    test.setTimeout(120_000);
    const entries = JSON.parse(readFileSync(resolve(import.meta.dirname, `keys/${kind}.json`), "utf-8")) as Entry[];
    const path = `${HERE}/${kind}.yaml`;
    await page.goto(`/?token=${TOKEN}`);
    await page.getByTestId(`item-${path}`).click({ button: "right" });
    await page.getByTestId(`edit-${path}`).click();
    const editor = page.locator(`[data-testid="config-editor"][data-path="${path}"]`);
    await editor.getByTestId("view-design").click();
    await expect(editor.getByTestId("config-state")).not.toHaveText("checking…");
    let text = { robot: ROBOT, field: FIELD, scenario: SCENARIO }[kind];
    for (const entry of entries) {
      await test.step(`${entry.key}: ${entry.do} ${entry.control}`, async () => {
        if (entry.open) await open(editor, entry.open);
        const written = page.waitForResponse((response) => response.url().endsWith("/api/config/patch"));
        await act(page, editor, entry);
        const answer = (await (await written).json()) as { text: string };
        expect(times(answer.text, entry.writes), `${entry.key}: "${entry.writes}" in\n${answer.text}`).toBeGreaterThan(times(text, entry.writes));
        await expect(editor.locator(".editor-notice.bad")).toHaveCount(0); // it was made
        if (entry.undo) await editor.getByTestId("undo").click();
        else text = answer.text;
      });
    }
    // what the editor holds is what was written, and is what it saves
    await editor.getByTestId("save-config").click();
    await expect(editor.getByTestId("config-state")).not.toContainText("unsaved");
    expect(readFileSync(resolve(import.meta.dirname, "../..", path), "utf-8")).toBe(text);
  });
}
