import { expect, type Locator, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { makeTeam, removeFolder, stopJobs, writeWorkspaceFile } from "./fixtures";

// The tape on a field's floor (a field config's autonomous_line), drawn wherever the field is: a
// run is judged by whether its robot crosses the divider, so it has to be there to be seen, in
// the light theme (whose floor is as white as the tape) and the dark one.

const HERE = "lines-e2e";
const FIELD = `${HERE}/taped.yaml`;
const TAPED = `version: 1
name: Taped
size_in: [140, 140]
elements:
  - {type: autonomous_line, name: middle, pos_in: [10, 0], width_in: 2.5}
  - {type: autonomous_line, name: red zone, pos_in: [-50, 40], heading_deg: 0, role: load_zone, length_in: 30, width_in: 2, color: "#d50032"}
  - {type: autonomous_line, pos_in: [40, 40], heading_deg: 0, role: midfield, length_in: 20, width_in: 2, color: "#ffffff"}
  - {type: obstacle, name: post, shape: circle, pos_in: [10, 50], diameter_in: 12, color: "#202020"}
`;
const LINES = "middle:divider|red zone:load_zone|line 2:midfield";

let problems: string[] = []; // the page's errors, which fail the test

test.beforeAll(() => {
  const team = makeTeam(HERE); // (a small team's project, with a route)
  writeWorkspaceFile(FIELD, TAPED);
  writeWorkspaceFile(team.field, TAPED); // the route's field
});
test.afterAll(async ({ playwright }) => {
  await stopJobs(playwright); // (the route's run, building its project)
  removeFolder(HERE);
});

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

/** The colors on a canvas along a line on its field (inches), a pixel at a time. */
async function along(canvas: Locator, from: [number, number], to: [number, number]): Promise<string[]> {
  return canvas.evaluate(
    (element, [a, b]) => {
      const canvas = element as HTMLCanvasElement;
      const [scale, cx, cy] = canvas.dataset.view!.split(",").map(Number);
      const dpr = canvas.width / canvas.clientWidth;
      const at = ([x, y]: number[]) => [(canvas.clientWidth / 2 + (x - cx) * scale) * dpr, (canvas.clientHeight / 2 - (y - cy) * scale) * dpr];
      const [[x0, y0], [x1, y1]] = [at(a), at(b)];
      const steps = Math.ceil(Math.hypot(x1 - x0, y1 - y0)) || 1;
      const ctx = canvas.getContext("2d")!;
      return Array.from({ length: steps + 1 }, (_, i) => {
        const [r, g, b] = ctx.getImageData(Math.floor(x0 + ((x1 - x0) * i) / steps), Math.floor(y0 + ((y1 - y0) * i) / steps), 1, 1).data;
        return `#${[r, g, b].map((v) => v.toString(16).padStart(2, "0")).join("")}`;
      });
    },
    [from, to],
  );
}

/** WCAG's contrast ratio of two "#rrggbb" colors. */
function contrast(a: string, b: string): number {
  const light = (hex: string) => {
    const [r, g, b] = [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16) / 255).map((v) => (v <= 0.03928 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4));
    return 0.2126 * r + 0.7152 * g + 0.0722 * b;
  };
  const [high, low] = [light(a), light(b)].sort((x, y) => y - x);
  return (high + 0.05) / (low + 0.05);
}

/** The tape on a canvas's field shows: its own colors, edges that stand out from the floor, and
 * the divider's dashes, with the post over it. */
async function shows(canvas: Locator) {
  await expect(canvas).toHaveAttribute("data-lines", LINES);
  const [floor] = await along(canvas, [-30, -30], [-30, -30]);
  const across = { middle: await along(canvas, [6, -40], [14, -40]), zone: await along(canvas, [-50, 44], [-50, 36]), midfield: await along(canvas, [40, 44], [40, 36]) };
  for (const [name, colors] of Object.entries(across)) expect(Math.max(...colors.map((color) => contrast(color, floor))), `${name}'s edges on ${floor}`).toBeGreaterThan(3);
  expect(across.zone).toContain("#d50032");
  expect(across.midfield).toContain("#ffffff");
  // the divider alone has dashes down its middle, from wall to wall, under what stands on it
  const dark = (colors: string[]) => colors.filter((color) => contrast(color, "#ffffff") > 7).length;
  const down = await along(canvas, [10, -66], [10, -30]);
  expect(dark(down)).toBeGreaterThan(down.length / 4);
  expect(down).toContain("#ffffff");
  expect(dark(await along(canvas, [32, 40], [48, 40]))).toBe(0); // the midfield tape: none
  expect(dark(await along(canvas, [10, 47], [10, 53]))).toBeGreaterThan(10); // the post covers it
}

/** ... in the light theme, then the dark one. */
async function showsInBoth(page: Page, canvas: Locator) {
  for (const scheme of ["light", "dark"] as const) {
    await page.emulateMedia({ colorScheme: scheme });
    // (the canvas is drawn again in the theme's colors a moment after)
    await expect.poll(async () => contrast((await along(canvas, [-30, -30], [-30, -30]))[0], "#ffffff") < 2).toBe(scheme === "light");
    await shows(canvas);
  }
  await page.emulateMedia({ colorScheme: "light" });
}

test("the field's tape is on it before a run, during it, in its recording and in a replay of its telemetry", async ({ page }) => {
  test.setTimeout(120_000);
  const canvas = page.getByTestId("field");
  await page.getByTestId("robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("field-select").selectOption("examples/fields/v5rc_empty.yaml");
  await expect(canvas).toHaveAttribute("data-lines", "");
  await page.getByTestId("key-toggle").click();
  const key = page.getByRole("group", { name: "Key" });
  await expect(key).toContainText("Where it went");
  await expect(key).not.toContainText("Autonomous line"); // nor in the key, on a field without any
  await expect(key).not.toContainText("tape");

  await page.getByTestId("field-select").selectOption(FIELD);
  await expect(canvas).toHaveAttribute("data-lines", LINES);
  await expect(key).toContainText("Autonomous line (not to be crossed)");
  await expect(key).toContainText("Other tape (load zones, midfield)");
  await page.getByTestId("key-toggle").click(); // (off the field)
  await page.getByLabel("Start x (in)").fill("-20");
  await page.getByLabel("Start y (in)").fill("0");
  await showsInBoth(page, canvas);

  await page.getByTestId("program").selectOption("examples/programs/tank_drive.py");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 60_000 });
  await expect(canvas).toHaveAttribute("data-frames", /[1-9]/);
  await expect(canvas).toHaveAttribute("data-lines", LINES);
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("stop").click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 }); // recorded
  await showsInBoth(page, canvas);

  const [run] = (await (await page.request.get("/api/runs")).json()) as { id: string }[];
  writeWorkspaceFile(`${HERE}/run.csv`, await (await page.request.get(`/api/runs/${run.id}/telemetry.csv`)).text());
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId(`item-${HERE}/run.csv`).click();
  await expect(page.getByTestId("shown-run")).toHaveText("run.csv (replay)");
  await expect(canvas).toHaveAttribute("data-lines", LINES);
});

test("the field's tape is in its editor, where it's dragged, and in the autonomous maker", async ({ page }) => {
  await page.getByTestId(`item-${FIELD}`).click({ button: "right" });
  await page.getByTestId(`edit-${FIELD}`).click();
  const editor = page.locator(`[data-testid="config-editor"][data-path="${FIELD}"]`);
  await editor.getByTestId("view-design").click();
  const diagram = editor.getByTestId("diagram");
  await showsInBoth(page, diagram);
  // its middle dragged 20 in left: drawn there, and written
  await diagram.scrollIntoViewIfNeeded();
  const box = (await diagram.boundingBox())!;
  const [scale, cx, cy] = (await diagram.getAttribute("data-view"))!.split(",").map(Number);
  const on = (x: number, y: number) => [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale] as const;
  await page.mouse.move(...on(10, 0));
  await page.mouse.down();
  await page.mouse.move(...on(-10, 0), { steps: 5 });
  await page.mouse.up();
  await expect(editor.getByLabel("middle x (in)")).toHaveValue("-10");
  // picked near its end too, by the far wall, and at the corner of a shorter one's
  await page.mouse.click(...on(-10, -64));
  await expect(editor.getByTestId("element-0-pick")).toHaveAttribute("aria-pressed", "true");
  await page.mouse.click(...on(-36, 40.8));
  await expect(editor.getByTestId("element-1-pick")).toHaveAttribute("aria-pressed", "true");
  await expect(editor.getByTestId("element-0-pick")).toHaveAttribute("aria-pressed", "false");
  await page.mouse.click(...on(-10, -50)); // and dragged by there, both ways
  await page.mouse.down();
  await page.mouse.move(...on(-12, -48), { steps: 5 });
  await page.mouse.up();
  await expect(editor.getByLabel("middle x (in)")).toHaveValue("-12");
  await expect(editor.getByLabel("middle y (in)")).toHaveValue("2");
  await editor.getByTestId("undo").click();
  await expect(editor.getByLabel("middle x (in)")).toHaveValue("-10");
  await expect.poll(async () => (await along(diagram, [-14, -40], [-6, -40])).includes("#ffffff") && !(await along(diagram, [6, -40], [14, -40])).includes("#ffffff")).toBe(true);

  const route = `${HERE}/pros_projects/team/routes/left_start.yaml`;
  await page.getByTestId(`item-${route}`).click({ button: "right" });
  await page.getByTestId(`edit-${route}`).click();
  await showsInBoth(page, page.getByTestId("route-canvas"));
});
