import { readFileSync, rmSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { leaveAsAnswered, removeFolder, sixBarCad, writeWorkspaceFile } from "./fixtures";

const WORKSPACE = resolve(import.meta.dirname, "../..");
const MADE = "examples/robots/designed_bot.yaml"; // beside the other robots; taken away after
// The six-bar as its CAD has it, its front distance sensor read as the team's logs showed theirs:
// its bias, glancing walls, occlusion, and the lift in front of it once it's up (an occluder that
// waits for the lift). Made in a folder of its own, then taken away.
const HERE = "design-e2e";
const OCCLUDED = `${HERE}/occluded_six_bar.yaml`;
const ONLY_ITS_WATTS = "0 errors, 1 warning · unsaved changes"; // (99 W of motors, with no `rules:`)
const FRONT = "  - {type: distance, port: 2,  pos_in: [ 2.754921,  6.510890], heading_deg: 0,    height_in: 5.327048}  # front\n";
const FRONT_AS_LOGGED = [
  "  - {type: distance, port: 2,  pos_in: [ 2.754921,  6.510890], heading_deg: 0,    height_in: 5.327048,  # front",
  "     occlusion: {share: 0.12}, glancing_short: [0.00, 0.23], size_gain: 1.15, scale: 0.026, offset_in: -0.65,",
  "     occluders: [{when: {lift: [30, 119]}, mm: 140, size: [10, 12], confidence: 11}]}",
  "",
].join("\n");

/** The CAD robot's text, its front sensor as logged and its name its own. */
function occludedSixBar(): string {
  const text = sixBarCad().replace(/\r\n/g, "\n");
  if (!text.includes(FRONT)) throw new Error("examples/robots/1239e_six_bar_cad.yaml's front sensor isn't as this test knows it");
  return text.replace(FRONT, FRONT_AS_LOGGED).replace("\nname: 1239E six-bar (CAD)\n", "\nname: 1239E six-bar (CAD), its front sensor as logged\n");
}

/** A point on the robot (inches) as a point on the page, on the editor's diagram. */
async function onDiagram(page: Page, x: number, y: number): Promise<[number, number]> {
  const diagram = page.getByTestId("diagram");
  const box = (await diagram.boundingBox())!;
  const [scale, cx, cy] = ((await diagram.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

async function drag(page: Page, from: [number, number], to: [number, number]): Promise<void> {
  await page.mouse.move(...(await onDiagram(page, ...from)));
  await page.mouse.down();
  const end = await onDiagram(page, ...to);
  await page.mouse.move(end[0], end[1], { steps: 8 });
  await page.mouse.up();
}

async function truePose(page: Page): Promise<[number, number, number]> {
  const pose = page.getByTestId("true-pose");
  const read = async (name: string) => Number(await pose.getAttribute(`data-${name}`));
  return [await read("x"), await read("y"), await read("heading")];
}

const comments = (text: string) => text.match(/#.*/g) ?? [];

let problems: string[] = []; // the page's errors, which fail the test

// A tank drive with motors on the books: 77 W, one of them unplugged; an IMU each of whose ways was
// measured, on a preset that's for distance sensors
const BOOKS = `${HERE}/on_the_books.yaml`;
const ON_THE_BOOKS = `version: 1
name: On the books
rules: override
unplugged_motors: [{power_w: 11}]
body: {mass_kg: 6, footprint_in: [15, 15], cg_in: [0, 0, 4]}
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
  - {type: imu, port: 10, noise: measured, scale_error_cw: -0.009, scale_error_ccw: -0.007}
  - {type: gps, port: 11, pos_in: [0, 0], noise: spec}
`;

test.beforeAll(() => {
  writeWorkspaceFile(OCCLUDED, occludedSixBar());
  writeWorkspaceFile(BOOKS, ON_THE_BOOKS);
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

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

test("draws a new robot, gives it a drive and sensors, saves it and drives it, the YAML unopened", async ({ page }) => {
  const file = resolve(WORKSPACE, MADE);
  try {
    await page.getByTestId("robot").selectOption({ label: "New robot…" });
    await page.getByTestId("new-robot-name").fill("Designed bot");
    await expect(page.getByTestId("new-robot-path")).toHaveValue(MADE);
    await page.getByTestId("new-robot-create").click();
    await expect(page.getByTestId("design-panel")).toBeVisible();
    await expect(page.getByTestId("yaml-editor")).toBeHidden();
    const template = readFileSync(file, "utf-8");

    // its shape: a round intake at the front, a tapered tail behind, bumpers at its sides
    await page.getByTestId("tool-circle").click();
    await drag(page, [7.5, 0], [9, 0]);
    await expect(page.getByTestId("shape-part-1")).toHaveText("Circle ⌀ 3 in at 7.5, 0");
    await page.getByTestId("tool-outline").click();
    for (const [x, y] of [[-7, 4], [-9, 2], [-9, -2], [-7, -4], [-7, 4]]) {
      await page.mouse.click(...(await onDiagram(page, x, y))); // the first point again closes it
    }
    await expect(page.getByTestId("shape-part-2")).toHaveText("Outline of 4 points");
    await page.getByTestId("mirror").check();
    await page.getByTestId("tool-rect").click();
    await drag(page, [-3, 7], [3, 9]);
    await expect(page.getByTestId("shape-part-3")).toHaveText("Rectangle 6 × 2 in at 0, 8");
    await expect(page.getByTestId("shape-part-4")).toHaveText("Rectangle 6 × 2 in at 0, -8"); // its mirror image
    // and an exact number: the base a little longer
    await page.getByTestId("shape-part-0").click();
    await page.getByLabel("Part 1 length (in)").fill("15.5");
    await page.getByLabel("Part 1 length (in)").press("Enter");
    await expect(page.getByTestId("shape-part-0")).toHaveText("Rectangle 15.5 × 15 in at 0, 0");

    // a six-motor drive on its base, an IMU and a distance sensor
    await page.getByTestId("drive-preset").selectOption("tank6");
    await expect(page.getByTestId("wheels").locator("tbody tr")).toHaveCount(6);
    await expect(page.getByTestId("drivetrain.gearing.left.motors")).toHaveValue("1, 2, 3");
    await page.getByTestId("add-imu").click();
    await expect(page.getByTestId("port-7")).toContainText("IMU");
    await page.getByTestId("add-distance").click();
    await expect(page.getByTestId("port-8")).toContainText("distance sensor");
    await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
    await page.getByTestId("save-config").click();
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");

    const saved = readFileSync(file, "utf-8");
    expect(comments(saved)).toEqual(comments(template)); // every comment the template had, in order
    expect(saved).toContain("    - {type: circle, pos_in: [7.5, 0], diameter_in: 3}\n");
    expect(saved).toContain("  - {type: imu, port: 7, pos_in: [-2, 2]}\n");
    expect(saved).toContain('    left: {motors: [1, 2, 3], cartridge: blue, ratio: "36:48", wheels: [lf, lm, lb]}\n');

    // it's the robot the next run uses: drive it
    await page.getByTestId("page-simulate").click();
    await expect(page.getByTestId("robot")).toHaveValue(MADE);
    await page.getByTestId("run").click();
    await expect(page.getByTestId("phase")).toContainText("opcontrol");
    const [x0] = await truePose(page);
    await page.keyboard.down("w"); // forward
    await expect.poll(async () => (await truePose(page))[0], { timeout: 10_000 }).toBeGreaterThan(x0 + 10);
    await page.keyboard.up("w");
  } finally {
    rmSync(file, { force: true });
  }
});

test("gives a robot 5.5 W motors from its Design view: one a side among the drive's, and a claw of its own", async ({ page }) => {
  await page.getByTestId("robot").selectOption({ label: "New robot…" });
  await page.getByTestId("new-robot-name").fill("Half watts");
  const made = await page.getByTestId("new-robot-path").inputValue();
  const file = resolve(WORKSPACE, made);
  try {
    await page.getByTestId("new-robot-create").click();
    await expect(page.getByTestId("design-panel")).toBeVisible();
    await page.getByTestId("drive-preset").selectOption("tank6");
    await expect(page.getByTestId("drivetrain.gearing.left.motors")).toHaveValue("1, 2, 3");
    for (const [side, port] of [["left", "3"], ["right", "6"]]) {
      const ports = page.getByTestId(`drivetrain.gearing.${side}.motors_5_5w`);
      await ports.fill(port);
      await ports.press("Enter");
      await expect(ports).toHaveValue(new RegExp(`^-?${port}$`));
    }
    // told from the 11 W ones by the wheels they turn, and in the port list, in words
    await expect(page.getByTestId("diagram")).toHaveAttribute("data-motors", "left: 2 × 11 W and 1 × 5.5 W; right: 2 × 11 W and 1 × 5.5 W");
    await expect(page.getByTestId("port-3")).toHaveText("3left drive5.5 W motor");
    await expect(page.getByTestId("port-2")).toHaveText("2left drive");
    await expect(page.getByTestId("port-6")).toHaveAttribute("title", "right drive motor, 5.5 W, reversed");
    await page.getByTestId("add-mechanism").click();
    const mechanism = page.locator('[data-testid^="mechanism-"]').first();
    const cartridge = mechanism.getByRole("combobox", { name: /cartridge/ });
    await cartridge.selectOption("5.5w");
    await expect(cartridge).toHaveValue("5.5w"); // as the YAML now says
    await expect(cartridge.locator("option:checked")).toHaveText("5.5 W motor (200 rpm)");
    const rules = page.getByRole("combobox", { name: "Motor rules", exact: true });
    await rules.selectOption("override");
    await expect(rules).toHaveValue("override");
    await expect(mechanism.getByTestId(/motors_5_5w$/)).toHaveCount(0); // a 5.5 W motor alone: no box
    await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
    await page.getByTestId("save-config").click();
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");
    const saved = readFileSync(file, "utf-8");
    expect(saved).toContain("rules: override");
    expect(saved).toMatch(/left: \{motors: \[1, 2, 3\], cartridge: blue, ratio: "36:48", wheels: \[lf, lm, lb\], motors_5_5w: \[3\]\}/);
    expect(saved).toMatch(/cartridge: 5\.5w/);

    // it drives, its 5.5 W motors with the rest
    await page.getByTestId("page-simulate").click();
    await expect(page.getByTestId("robot")).toHaveValue(made);
    await page.getByTestId("run").click();
    await expect(page.getByTestId("phase")).toContainText("opcontrol");
    const [x0] = await truePose(page);
    await page.keyboard.down("w");
    await expect.poll(async () => (await truePose(page))[0], { timeout: 10_000 }).toBeGreaterThan(x0 + 10);
    await page.keyboard.up("w");
  } finally {
    rmSync(file, { force: true });
  }
});

test("renaming a mechanism renames it in the occluders that wait for it; one they wait for isn't taken away", async ({ page }) => {
  const path = OCCLUDED; // its lift comes in front of the front sensor
  const original = readFileSync(resolve(WORKSPACE, path), "utf-8");
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  const name = page.getByTestId("mechanism-lift").getByLabel("Mechanism name");
  await name.fill("arm");
  await name.press("Enter");
  await expect(page.getByTestId("mechanism-arm")).toBeVisible();
  await expect(page.getByTestId("config-state")).toHaveText(ONLY_ITS_WATTS); // not "no mechanism named 'lift'"
  await page.getByTestId("mechanism-arm").getByRole("button", { name: "Remove mechanism arm" }).click();
  await expect(page.getByTestId("config-notice")).toHaveText(
    "Mechanism arm can't go yet: the distance sensor on port 2's occluder 1 is there while arm is in its range. Take that occluder out, or give it another mechanism, first.",
  );
  await expect(page.getByTestId("mechanism-arm")).toBeVisible();
  await page.getByTestId("view-yaml").click();
  await page.locator(".cm-content").click();
  await page.keyboard.press("Control+End"); // the sensors are near the end: drawn once in view
  await expect(page.locator(".cm-line", { hasText: "occluders: [{when: {arm: [30, 119]}" })).toHaveCount(1);
  expect(readFileSync(resolve(WORKSPACE, path), "utf-8")).toBe(original); // never saved
});

test("a distance sensor's readings besides the field: its bias, glancing walls, occlusion and occluders, each written in place", async ({ page }) => {
  const path = OCCLUDED;
  const original = readFileSync(resolve(WORKSPACE, path), "utf-8");
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  const front = page.getByTestId("sensor-2"); // port 2: the lift comes in front of it
  const model = front.getByTestId("distance-model");
  await expect(model).toHaveAttribute("open", "");
  // as the YAML has them
  await expect(model.getByLabel("Distance sensor scale")).toHaveValue("0.026");
  await expect(model.getByLabel("Distance sensor offset (in)")).toHaveValue("-0.65");
  await expect(model.getByLabel("Distance sensor size gain")).toHaveValue("1.15");
  await expect(model.getByLabel("Distance sensor glancing walls read short (two chances, 0 to 1)")).toHaveValue("0, 0.23");
  await expect(model.getByLabel("Distance sensor occlusion share")).toHaveValue("0.12");
  await expect(model.getByLabel("Occlusion episode length (samples)")).toHaveValue("30"); // the default, not written
  const occluder = model.getByTestId("occluder-0");
  await expect(occluder.getByLabel("Occluder 1 waits for (mechanism)")).toHaveValue("lift");
  await expect(occluder.getByLabel("Occluder 1 lift range (degrees, lowest, highest)")).toHaveValue("30, 119");
  await expect(occluder.getByLabel("Occluder 1 reads (mm)")).toHaveValue("140");
  await expect(occluder.getByLabel("Occluder 1 object size (smallest, largest)")).toHaveValue("10, 12");
  await expect(occluder.getByLabel("Occluder 1 confidence")).toHaveValue("11");

  const commit = async (label: string, text: string) => {
    const box = model.getByLabel(label, { exact: true });
    await box.fill(text);
    await box.press("Enter");
  };
  // what isn't right says why, and writes nothing
  await commit("Distance sensor scale", "0.6");
  await expect(page.getByTestId("config-notice")).toHaveText("A distance sensor's scale is between -0.5 and 0.5.");
  await commit("Occlusion reads this fraction of the distance (lowest, highest)", "0.9, 0.2");
  await expect(page.getByTestId("config-notice")).toHaveText("An occlusion's fractions: the lowest first.");
  await commit("Occluder 1 reads (mm)", "15, 130");
  await expect(occluder.getByLabel("Occluder 1 reads (mm)")).toHaveValue("15, 130");
  await commit("Occluder 1 reads (mm)", "140");
  await expect(occluder.getByLabel("Occluder 1 reads (mm)")).toHaveValue("140");
  // its offset gone (0: none), glancing walls never short (blank), a longer episode, the claw too
  await commit("Distance sensor offset (in)", "0");
  await expect(model.getByLabel("Distance sensor offset (in)")).toHaveValue("0");
  await commit("Distance sensor glancing walls read short (two chances, 0 to 1)", "");
  await expect(model.getByLabel("Distance sensor glancing walls read short (two chances, 0 to 1)")).toHaveValue("");
  await commit("Occlusion episode length (samples)", "40");
  await occluder.getByTestId("occluder-0-and").click(); // and while the next mechanism (the front intake) is in a range
  await expect(occluder.getByLabel("Occluder 1 front_intake range (degrees, lowest, highest)")).toHaveValue("0, 90");
  await commit("Occluder 1 confidence", "");
  await expect(occluder.getByLabel("Occluder 1 confidence")).toHaveValue("");
  // another occluder, then taken out
  await model.getByTestId("add-occluder").click();
  await expect(model.getByTestId("occluder-1")).toBeVisible();
  await model.getByRole("button", { name: "Remove occluder 2" }).click();
  await expect(model.getByTestId("occluder-1")).toHaveCount(0);
  await expect(page.getByTestId("config-state")).toHaveText(ONLY_ITS_WATTS);

  await page.getByTestId("view-yaml").click();
  await page.locator(".cm-content").click();
  await page.keyboard.press("Control+End"); // the sensors are near the end: drawn once in view
  await expect(page.locator(".cm-line", { hasText: "occlusion: {share: 0.12, samples: 40}, size_gain: 1.15, scale: 0.026," })).toHaveCount(1);
  await expect(page.locator(".cm-line", { hasText: "occluders: [{when: {lift: [30, 119], front_intake: [0, 90]}, mm: 140, size: [10, 12]}]}" })).toHaveCount(1);
  expect(readFileSync(resolve(WORKSPACE, path), "utf-8")).toBe(original); // never saved
});

test("a box left just as its write comes back is written once", async ({ page }) => {
  await page.getByTestId(`item-${OCCLUDED}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${OCCLUDED}`).click();
  await page.getByTestId("view-design").click();
  const model = page.getByTestId("sensor-2").getByTestId("distance-model");
  const offset = model.getByLabel("Distance sensor offset (in)", { exact: true });
  await expect(offset).toHaveValue("-0.65");
  const written: unknown[] = []; // each write's edits
  page.on("request", (r) => r.url().endsWith("/api/config/patch") && written.push(r.postDataJSON().edits));
  // its offset taken out (0: none) with Enter, and the box left as that write's answer comes in,
  // before the page is drawn with it
  await leaveAsAnswered(page, "/api/config/patch");
  await offset.fill("0");
  await offset.press("Enter");
  await expect(offset).not.toBeFocused();
  // then its scale: written after anything else the offset's box wrote
  const scale = model.getByLabel("Distance sensor scale", { exact: true });
  const scaled = page.waitForResponse((r) => r.url().endsWith("/api/config/patch") && JSON.stringify(r.request().postDataJSON().edits).includes(".scale"));
  await scale.fill("0.03");
  await scale.press("Enter");
  await scaled;
  expect(written).toEqual([[{ location: "sensors[2].offset_in", op: "remove" }], [{ location: "sensors[2].scale", op: "set", value: 0.03 }]]);
  await expect(offset).toHaveValue("0");
  await expect(page.getByTestId("config-state")).toHaveText(ONLY_ITS_WATTS);
});

test("overrides the model's numbers and words from the Design view, and says what doesn't make a motor", async ({ page }) => {
  const path = "examples/robots/full_omni_6m.yaml"; // no overrides yet
  const original = readFileSync(resolve(WORKSPACE, path), "utf-8");
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  const overrides = page.getByTestId("overrides");
  await expect(overrides).toContainText("None: every number is vexsim's.");
  // a word: what 0 V does
  await overrides.getByTestId("override-group").selectOption("motor");
  await overrides.getByTestId("override-param").selectOption("motor.zero_voltage");
  await expect(overrides.getByTestId("override-about")).toContainText("motor.zero_voltage: vexsim's is brake_mode");
  await overrides.getByTestId("override-value").selectOption("coast");
  // another parameter picked: the word picked for the first isn't its
  await overrides.getByTestId("override-param").selectOption("motor.hold_target");
  await expect(overrides.getByTestId("override-value")).toHaveValue("command");
  await overrides.getByTestId("override-param").selectOption("motor.zero_voltage");
  await overrides.getByTestId("override-value").selectOption("no_hold");
  await overrides.getByTestId("override-add").click();
  await expect(overrides.getByTestId("override-motor.zero_voltage").getByRole("combobox")).toHaveValue("no_hold");
  // a number, one that doesn't make a motor: the check says so here, and it can be taken out
  await overrides.getByTestId("override-param").selectOption("motor.free_current_a");
  await expect(overrides.getByTestId("override-value")).toHaveAttribute("placeholder", "0.15");
  await overrides.getByTestId("override-value").fill("9");
  await overrides.getByTestId("override-add").click();
  await expect(overrides.getByTestId("override-issues")).toHaveText("motor.*: motor.free_current_a must be below natural_stall_current_a");
  const current = overrides.getByLabel("motor.free_current_a (override)");
  await current.fill("0.2");
  await current.press("Enter");
  await expect(overrides.getByTestId("override-issues")).toHaveCount(0);
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await page.getByTestId("view-yaml").click();
  await page.locator(".cm-content").click();
  await page.keyboard.press("Control+End");
  // in the file's own style (its body and drive are flow mappings), before its comments
  await expect(page.locator(".cm-line", { hasText: /^overrides: \{motor\.zero_voltage: no_hold, motor\.free_current_a: 0\.2\}$/ })).toHaveCount(1);
  await page.getByTestId("view-design").click();
  await overrides.getByRole("button", { name: "Remove override motor.zero_voltage" }).click();
  await expect(overrides.getByTestId("override-motor.zero_voltage")).toHaveCount(0);
  expect(readFileSync(resolve(WORKSPACE, path), "utf-8")).toBe(original); // never saved
});

test("lowers a drop-center wheel from the wheels' table, and blank takes the key away", async ({ page }) => {
  const path = "examples/robots/full_omni_6m.yaml";
  const original = readFileSync(resolve(WORKSPACE, path), "utf-8");
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  const drop = page.getByLabel("rf drop (in)");
  await expect(drop).toHaveValue("0"); // not lowered: no drop_in
  await drop.fill("0.6");
  await drop.press("Enter");
  await expect(page.getByTestId("config-notice")).toHaveText("rf drop: a wheel is lowered 0 to 0.5 in.");
  await drop.fill("0.04");
  await drop.press("Enter");
  await expect(drop).toHaveValue("0.04");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await page.getByTestId("view-yaml").click();
  await expect(page.locator(".cm-line", { hasText: "{name: rf, pos_in: [ 5.5, -6.0], heading_deg: 0, type: omni, diameter_in: 3.25, drop_in: 0.04}" })).toHaveCount(1);
  await page.getByTestId("view-design").click();
  await drop.fill("");
  await drop.press("Enter");
  await expect(drop).toHaveValue("0");
  await expect(page.getByTestId("config-state")).toHaveText("no problems"); // the text as it was, drop_in gone
  expect(readFileSync(resolve(WORKSPACE, path), "utf-8")).toBe(original); // never saved
});

test("a robot's Design view writes its forms into the YAML, which an undo takes back", async ({ page }) => {
  const path = "examples/robots/full_omni_6m.yaml";
  const original = readFileSync(resolve(WORKSPACE, path), "utf-8");
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  await page.getByTestId("view-design").click();
  await page.getByLabel("Mass (kg)").fill("7.25");
  await page.getByLabel("Mass (kg)").press("Tab");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  // what doesn't read isn't written: the panel says why
  await page.getByTestId("drivetrain.gearing.left.motors").fill("1, 99");
  await page.getByTestId("drivetrain.gearing.left.motors").press("Enter");
  await expect(page.getByTestId("config-notice")).toContainText("motor ports are 1 to 21");
  await expect(page.getByTestId("drivetrain.gearing.left.motors")).toHaveValue("1, 2, 3");
  await page.getByTestId("view-yaml").click();
  await expect(page.locator(".cm-line", { hasText: "mass_kg: 7.25" })).toHaveCount(1);
  await page.getByTestId("view-design").click();
  await page.getByTestId("undo").click();
  await expect(page.getByLabel("Mass (kg)")).toHaveValue("6.5");
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  expect(readFileSync(resolve(WORKSPACE, path), "utf-8")).toBe(original); // never saved
});

test("counts the motors the rules count, and shows an IMU's scale and preset as they're written", async ({ page }) => {
  await page.getByTestId(`item-${BOOKS}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${BOOKS}`).click();
  await page.getByTestId("view-design").click();
  const state = page.getByTestId("config-state");
  const notice = page.getByTestId("config-notice");
  const commit = async (label: string, text: string) => {
    const box = page.getByLabel(label, { exact: true });
    await box.fill(text);
    await box.press("Enter");
  };
  await expect(state).toHaveText("no problems");

  // the motors: another unplugged one puts it over, said where it's added; the last goes with its key
  const power = page.getByTestId("robot-power");
  await expect(power.getByTestId("motor-power")).toHaveText("77 W of motors, 44 W on the drive");
  await power.getByTestId("add-unplugged").click();
  await power.getByLabel("Unplugged motor 2 power").selectOption("5.5");
  await power.getByLabel("Unplugged motor 2 is one of the drive's").click();
  await expect(power.getByTestId("motor-power")).toHaveText("82.5 W of motors, 49.5 W on the drive");
  await expect(power.getByTestId("power-issues")).toHaveCount(0);
  await power.getByLabel("Unplugged motor 2 power").selectOption("11");
  await power.getByTestId("add-unplugged").click();
  await expect(power.getByTestId("power-issues")).toHaveText("override robot total 99 W exceeds 88 W including mechanisms and unplugged motors");
  await power.getByLabel("Unplugged motor 3 is one of the drive's").click(); // and one more on the drive
  await expect(page.getByTestId("gearing-issues")).toHaveText("override R11a drive 66 W exceeds 55 W");
  for (const n of [3, 2, 1]) await power.getByRole("button", { name: `Remove unplugged motor ${n}` }).click();
  await expect(power.getByTestId("motor-power")).toHaveText("66 W of motors, 44 W on the drive");
  await expect(state).toHaveText("no problems · unsaved changes");

  // a lift the drive powers, which Override doesn't allow
  const lift = page.getByTestId("mechanism-lift");
  await lift.getByLabel("lift is powered by the drive").click();
  await expect(lift).toContainText("override R11b prohibits powering a mechanism from the drive");
  await lift.getByLabel("lift is powered by the drive").click();
  await expect(lift).not.toContainText("R11b");
  await expect(state).toHaveText("no problems · unsaved changes");

  // a footprint of another size is one still; how hard a path may turn, then its grip again
  await page.getByTestId("shape-part-0").click();
  await commit("Part 1 width (in)", "14.5");
  await expect(page.getByTestId("shape-part-0")).toHaveText("Rectangle 15 × 14.5 in at 0, 0");
  await expect(page.getByTestId("shape")).toContainText("body.footprint_in");
  await commit("Cornering limit (in/s²)", "0");
  await expect(notice).toHaveText("Cornering limit is more than 0.");
  await commit("Cornering limit (in/s²)", "80");
  await expect(page.getByLabel("Cornering limit (in/s²)")).toHaveValue("80");
  await commit("Cornering limit (in/s²)", "");
  await expect(page.getByLabel("Cornering limit (in/s²)")).toHaveAttribute("placeholder", "its grip");

  // the IMU's: each way has its own error, so the one for both isn't used (it said "random")
  const both = page.getByLabel("IMU scale error", { exact: true });
  await expect(both).toHaveValue("");
  await expect(both).toHaveAttribute("placeholder", "not used");
  await commit("IMU scale error, clockwise", "0.6");
  await expect(notice).toHaveText("An IMU's scale error is between -0.5 and 0.5.");
  await commit("IMU scale error, clockwise", "");
  await expect(both).toHaveAttribute("placeholder", "random");
  await commit("IMU scale error", "0.0025");
  await expect(page.getByLabel("IMU scale error, clockwise")).toHaveAttribute("placeholder", "0.0025"); // clockwise as both
  // and its preset, and the GPS's, are the ones written (the list showed its first), though the
  // list offers them only to distance sensors
  await expect(page.getByLabel("IMU noise")).toHaveValue("measured");
  await expect(page.getByLabel("GPS noise")).toHaveValue("spec");
  await page.getByLabel("IMU noise").selectOption("calibrated");
  await expect(page.getByLabel("IMU noise").locator("option", { hasText: "measured" })).toHaveCount(0);

  await page.getByTestId("view-yaml").click();
  for (const text of ["body: {mass_kg: 6, footprint_in: [15, 14.5], cg_in: [0, 0, 4]}", "  lift: {motors: [5, 6], cartridge: green}", "  - {type: imu, port: 10, noise: calibrated, scale_error_ccw: -0.007, scale_error: 0.0025}"]) {
    await expect(page.locator(".cm-line", { hasText: text })).toHaveCount(1);
  }
  await expect(page.locator(".cm-line", { hasText: /unplugged_motors|max_lateral_accel|powered_by_drive/ })).toHaveCount(0);
  expect(readFileSync(resolve(WORKSPACE, BOOKS), "utf-8")).toBe(ON_THE_BOOKS); // never saved
});
