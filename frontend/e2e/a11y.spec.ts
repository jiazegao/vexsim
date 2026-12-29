import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import type { Page } from "@playwright/test";
import { expect, test } from "@playwright/test";
import { NEW_URL, TOKEN } from "../playwright.config";
import { makeHardwareSession, makeOldFblibRoute, makeTeam, removeFolder, stopJobs, type Team, writeWorkspaceFile } from "./fixtures";
import { dropResults, keepResult, troubledResult } from "./sweepresult";

// Phase 15.5: an accessibility audit of every page (axe-core), in the light theme and the dark
// one: nothing serious or critical (text that's hard to read, a control with no name, a role
// used wrongly), and the outline a screen reader goes by as it should be (one heading for the
// page, none skipped after it, each landmark once). And the keyboard's way to Run: two presses with
// the skip link, a dozen without. And the field in words, for who can't see it.

const ROBOT = "examples/robots/full_omni_6m.yaml";
const FIELD = "examples/fields/v5rc_override.yaml"; // the game's field: goals, loaders, pins and cups
const SCENARIO = "examples/scenarios/s_curve.yaml";
// what axe calls moderate of the page's outline: its headings, in order, and its landmarks
const OUTLINE = new Set(["page-has-heading-one", "heading-order", "empty-heading", "landmark-one-main", "landmark-unique", "landmark-no-duplicate-banner", "landmark-no-duplicate-main"]);
const AXE = readFileSync(createRequire(import.meta.url).resolve("axe-core/axe.min.js"), "utf-8");

interface Violation {
  id: string;
  impact: string | null;
  help: string;
  nodes: { html: string; target: string[]; any: { message: string }[]; all: { message: string }[]; none: { message: string }[] }[];
}

/** What's seriously wrong with the page as it is now, or with its outline, a line each (none, if
 * all is well). */
async function findings(page: Page): Promise<string[]> {
  await page.evaluate(AXE); // defines window.axe (again, after a reload)
  const violations = (await page.evaluate(async () => {
    const axe = (window as unknown as { axe: { run: (context: Document, options: object) => Promise<{ violations: unknown[] }> } }).axe;
    return (await axe.run(document, { resultTypes: ["violations"] })).violations;
  })) as Violation[];
  return violations
    .filter((v) => v.impact === "serious" || v.impact === "critical" || OUTLINE.has(v.id))
    .map((v) => {
      const node = v.nodes[0];
      const why = (node.any[0] ?? node.all[0] ?? node.none[0])?.message ?? "";
      return `${v.id} (${v.impact}, ${v.nodes.length}): ${v.help}. ${node.target.join(" ")}: ${node.html.replace(/\s+/g, " ").slice(0, 140)} ${why.slice(0, 200)}`;
    });
}

/** The page audited as it is, in the light theme and then the dark one. */
async function audit(page: Page, scene: string) {
  for (const scheme of ["light", "dark"] as const) {
    await page.emulateMedia({ colorScheme: scheme });
    await page.waitForTimeout(150); // the theme's colors, settled
    expect.soft(await findings(page), `${scene}, ${scheme}`).toEqual([]);
  }
  await page.emulateMedia({ colorScheme: "light" });
}

let problems: string[] = [];

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeAttached(); // (folded away, in a narrow window)
});

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

async function edit(page: Page, path: string) {
  await page.getByTestId(`item-${path}`).click({ button: "right" });
  await page.getByTestId(`edit-${path}`).click();
}

test("the Simulate page: set up, with a run on show, its plots, its dialogs", async ({ page }) => {
  await audit(page, "Simulate, nothing run");
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 60_000 });
  await page.getByTestId("pause").click();
  await expect(page.getByTestId("status")).toHaveText("Paused");
  await audit(page, "Simulate, a run paused");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("pause").click();
  await expect(page.getByTestId("status")).toHaveText("Finished", { timeout: 60_000 });
  await expect(page.getByTestId("timeline")).toBeVisible();
  await page.getByTestId("key-toggle").click();
  await audit(page, "Simulate, a finished run, the key open");
  await page.getByTestId("plots-tab").click();
  await expect(page.getByTestId("plot-pose-error")).toBeVisible();
  await audit(page, "Simulate, plots");
  await page.getByTestId("tab-runs").click();
  await audit(page, "Simulate, the run history");
  await page.getByTestId("keys").click();
  await audit(page, "Keys");
  await page.keyboard.press("Escape");
  await page.getByTestId("tab-workspace").click();
  await page.getByTestId(`item-${ROBOT}`).click({ button: "right" });
  await audit(page, "an item's menu");
  await page.keyboard.press("Escape");
  await page.getByTestId("new-robot").click();
  await expect(page.getByTestId("new-robot-dialog")).toBeVisible();
  await audit(page, "New robot");
  await page.keyboard.press("Escape");
  await page.getByTestId("new-route").click();
  await expect(page.getByTestId("new-route-dialog")).toBeVisible();
  await audit(page, "New route");
  await page.keyboard.press("Escape");
  await page.getByTestId("new-field").click();
  await expect(page.getByTestId("new-field-dialog")).toBeVisible();
  await audit(page, "New field");
  await page.keyboard.press("Escape");
  await expect(page.getByTestId("new-field")).toBeFocused(); // (a dialog gives the keyboard back)
});

test("the Simulate page: all that More holds for a PROS project, and a measured run's files and its time with its motions", async ({ page }) => {
  test.setTimeout(150_000); // (its first build here compiles vexsim's runtime too)
  await page.getByTestId("program").selectOption("examples/pros_projects/minimal_pros4");
  await page.locator(".controls .speed select").selectOption("0");
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("cpu").selectOption("charge");
  await audit(page, "Simulate, More, CPU costs to charge");
  await page.getByTestId("cpu").selectOption("measure");
  await page.getByTestId("stop-at").fill("3");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 120_000 });
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("brain-cpu")).toBeVisible();
  await page.getByTestId("run-files").click();
  await expect(page.getByTestId("charge-cpu.json")).toBeVisible();
  await audit(page, "Simulate, a measured run, its files");
});

test("the other pages", async ({ page }) => {
  for (const id of ["sweeps", "bench", "analyze", "build"]) {
    await page.getByTestId(`page-${id}`).click();
    await page.waitForTimeout(400);
    await audit(page, id);
  }
  await page.getByTestId("page-analyze").click();
  for (const tool of ["drift", "odometry", "mcl"]) {
    await page.getByTestId(`tool-${tool}`).click();
    await page.waitForTimeout(300);
    await audit(page, `Analyze, ${tool}`);
  }
  await page.getByTestId("mcl-log-examples/logs/left40_simulated.1239e").check();
  await page.getByTestId("run-mcl").click();
  await expect(page.getByTestId("mcl-result")).toBeVisible();
  await audit(page, "Analyze, MCL logs scored");
  await page.getByTestId("mcl-truth").check();
  await expect(page.getByTestId("mcl-truth-log")).toBeVisible();
  await audit(page, "Analyze, an MCL log against its run's telemetry");
  await page.getByTestId("page-calibrate").click();
  for (const tab of ["session", "check", "quick"]) {
    await page.getByTestId(`calibrate-tab-${tab}`).click();
    await page.waitForTimeout(400);
    await audit(page, `Calibrate, ${tab}`);
  }
  await page.getByTestId("page-guide").click();
  await expect(page.getByTestId("guide-document").locator("h1").first()).toBeVisible();
  await audit(page, "Guide");
});

test("the Sweeps page: what's asked of its programs' CPU time, and a result with a trial that failed", async ({ page }) => {
  const id = "20261201-120006-eeee";
  keepResult(id, troubledResult("One went wrong"));
  try {
    await page.getByTestId("page-sweeps").click();
    await expect(page.getByTestId("sweep-pick")).not.toHaveValue(""); // (the folder's sweeps have come)
    await page.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
    for (const mode of ["measure", "charge"]) {
      await page.getByTestId("sweep-cpu").selectOption(mode);
      await expect(page.getByTestId(mode === "charge" ? "sweep-cpu-costs" : "sweep-cpu-session")).toBeVisible();
      await expect(page.getByTestId("sweep-cpu-note")).toBeVisible();
      await audit(page, `Sweeps, Brain CPU: ${mode}`);
    }
    await page.getByTestId("result").filter({ hasText: "One went wrong" }).click();
    for (const part of ["cpu-budget", "sweep-failed", "sweep-ranking", "sweep-end"]) await expect(page.getByTestId(part)).toBeVisible();
    await page.locator("details.trials summary").click();
    await audit(page, "Sweeps, a result");
  } finally {
    dropResults(id);
  }
});

test("the Bench page: a benchmark run here, what it assumed and how its trials ended, and two compared", async ({ page }) => {
  test.setTimeout(210_000); // a benchmark of two trials, on a slow machine
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption("examples/scenarios/s_curve.yaml");
  // every option of the form: the robot refused by motor rules, a grid typed, CPU time measured
  await page.getByTestId("bench-rules").selectOption("override");
  await expect(page.getByTestId("bench-page")).toContainText("exceeds 55 W");
  await audit(page, "Bench, a robot its motor rules don't allow");
  problems = problems.filter((problem) => !problem.includes("status of 422")); // (the refusal, as the browser notes it)
  await page.getByTestId("bench-rules").selectOption("");
  await page.getByTestId("bench-trials").selectOption("grid");
  await page.getByTestId("bench-robot-seeds").fill("none");
  await page.getByTestId("bench-cpu").selectOption("measure");
  await expect(page.getByTestId("bench-cpu-control")).toBeVisible();
  await audit(page, "Bench, its form with a grid and CPU time");
  await page.getByTestId("bench-cpu").selectOption("");
  await page.getByTestId("bench-trials").selectOption("");
  const scenario = page.getByTestId("scenario-info");
  await scenario.getByLabel("drive encoders + IMU").uncheck();
  for (const name of ["LTV", "LTV on drive encoders", "RAMSETE", "textbook RAMSETE (Python)"]) await scenario.getByLabel(name, { exact: true }).uncheck();
  await page.getByTestId("bench-seeds").fill("2");
  await scenario.getByLabel("Keep the worst cases").uncheck();
  await page.getByTestId("bench-run").click();
  await expect(page.getByTestId("bench-endings")).toBeVisible({ timeout: 150_000 });
  await expect(page.getByTestId("bench-assumes")).toBeVisible();
  for (const id of ["bench-settings", "bench-metrics"]) await page.getByTestId(id).locator("summary").click();
  // against the folder's benchmark, run at a terminal: the verdict, each metric, each rule
  await page.getByTestId("compare-b").selectOption("folder:docs/benchmarks/s_curve_100");
  await page.getByTestId("compare-run").click();
  await expect(page.getByTestId("compare-verdict")).toBeVisible();
  await expect(page.getByTestId("compare-rules").locator("li").first()).toBeVisible();
  await audit(page, "Bench, a benchmark run here and compared");
});

test.describe("the hardware tests", () => {
  const HARDWARE = "a11y-hardware-e2e";
  test.beforeAll(() => {
    removeFolder(HARDWARE);
    makeHardwareSession(`${HARDWARE}/parked`, true);
  });
  test.afterAll(() => removeFolder(HARDWARE));

  test("the Calibrate page's hardware tests: the taped survey, what was found and what's open", async ({ page }) => {
    await page.getByTestId("page-calibrate").click();
    await page.getByTestId("session-robot").selectOption("examples/robots/1239e_six_bar_cad.yaml");
    await page.getByTestId("session-field").selectOption("examples/fields/v5rc_empty.yaml");
    await page.getByTestId("session-path").fill(`${HARDWARE}/parked`);
    await expect(page.getByTestId("survey-spot")).toHaveCount(13);
    await page.getByLabel("park-01.csv: x (in)").fill("0.5"); // (changed: its buttons are on)
    await page.getByTestId("survey-save").click();
    await expect(page.getByTestId("survey-saved")).toBeVisible();
    await page.getByTestId("hardware-fit").click();
    await expect(page.getByTestId("hardware-survey")).toBeVisible({ timeout: 60_000 });
    await audit(page, "Calibrate, the hardware tests");
  });
});

test.describe("the editors", () => {
  // a small team's project on LemLib with a route (e2e/fixtures.ts), for the maker
  const FOLDER = "a11y-team-e2e";
  const GAINS = `${FOLDER}/gains.yaml`;
  let team: Team;
  let old: { route: string };
  test.beforeAll(() => {
    team = makeTeam(FOLDER);
    old = makeOldFblibRoute(`${FOLDER}/pros_projects/old`);
    writeWorkspaceFile(GAINS, "version: 1\nname: Gains\nrobot: ../examples/robots/full_omni_6m.yaml\ntask: {type: drive, distance_in: 48}\ncontrollers:\n  - {name: mine, kind: \"algos.py:make\", options: {speeds: [60, 40], gains: {kP: 10, limits: [-10, 10]}}}\n");
  });
  test.afterAll(async ({ playwright }) => {
    await stopJobs(playwright); // (the route's run, building its project)
    removeFolder(FOLDER);
  });

  test("the editors: a robot's YAML and its Design view, a field's, a scenario's Design view, a route in the maker", async ({ page }) => {
    await edit(page, ROBOT);
    await expect(page.getByTestId("config-state")).toContainText("no problems");
    await audit(page, "a robot's YAML");
    await page.getByTestId("view-design").click();
    await page.getByTestId("add-unplugged").click();
    await expect(page.getByLabel("Unplugged motor 1 power")).toBeVisible();
    await page.getByTestId("drivetrain.gearing.left.motors_5_5w").fill("1");
    await page.getByTestId("drivetrain.gearing.left.motors_5_5w").press("Enter");
    await expect(page.getByTestId("port-1")).toContainText("5.5 W motor");
    await page.waitForTimeout(300);
    await audit(page, "a robot's Design view");
    await edit(page, FIELD);
    const field = page.locator('[data-testid="config-editor"]:not([hidden])');
    await expect(field).toHaveAttribute("data-path", FIELD);
    await page.waitForTimeout(500);
    await audit(page, "a field's editor");
    await field.getByTestId("view-design").click();
    await page.getByTestId("element-1-pick").click(); // a goal's band, its form open
    await expect(page.getByTestId("element-1-form")).toBeVisible();
    for (const part of ["path", "placement"]) await page.getByTestId(`element-1-${part}`).locator("summary").click();
    await expect(page.getByTestId("diagram-key")).toContainText("Away at the start"); // (its pins in the goals)
    await page.getByTestId("element-copy").click();
    await expect(page.getByTestId("element-duplicate")).toBeVisible();
    await audit(page, "a field's Design view");
    await field.getByTestId("add-autonomous_line").click();
    await expect(field.getByLabel("line 0 role")).toBeVisible();
    await audit(page, "a line on a field's floor, in its Design view");
    await edit(page, SCENARIO);
    const scenario = page.locator('[data-testid="config-editor"]:not([hidden])');
    await expect(scenario).toHaveAttribute("data-path", SCENARIO);
    await scenario.getByTestId("view-design").click();
    await expect(scenario.getByTestId("scenario-panel")).toBeVisible();
    await page.waitForTimeout(300);
    await expect(scenario.getByTestId("scenario-diagram")).toBeVisible();
    await scenario.getByTestId("pick-waypoint-1").click();
    await audit(page, "a scenario's Design view");
    await edit(page, GAINS);
    const gains = page.getByLabel(`Editing ${GAINS}`);
    await gains.getByTestId("view-design").click();
    await gains.getByTestId("controller-0-option-gains-limits-0-value").scrollIntoViewIfNeeded();
    await audit(page, "a controller's options, a list and a mapping, in a scenario's Design view");
    await edit(page, team.route);
    await expect(page.getByTestId("route-state")).toBeVisible();
    await page.getByTestId("step-2").click();
    await page.waitForTimeout(500);
    await audit(page, "the autonomous maker");
    // tried over two seeds (answered here: a build would take a while), one of which went wrong
    await page.route("**/api/jobs", async (route) => {
      if (route.request().method() !== "POST" || route.request().postDataJSON().kind !== "route_seeds") return route.fallback();
      const steps = (result: string, end: string) => [{ number: 1, name: "move_to_point", label: "move_to_point (36, 0)", started_s: 0, ended_s: 1.2, result, end, missed: false, pose: [35, 0, 90], error_in: 1 }];
      const spread = { n: 2, mean: 1, p95: 1, min: 1, max: 1 };
      const result = {
        seeds: [{ seed: 0, error: null, finished: true, ended_s: 1.2, steps: steps("done", "settled") }, { seed: 1, error: null, finished: true, ended_s: 1.2, steps: steps("timeout", "gave up") }],
        steps: [{ number: 1, label: "move_to_point (36, 0)", results: { done: 1, timeout: 1 }, error_in: spread, ended_s: spread }],
        ended_s: spread, period_s: 15,
      };
      await route.fulfill({ json: { id: "tried", kind: "route_seeds", title: "", params: {}, state: "succeeded", log: [], log_size: 0, progress: [2, 2], items: [], items_size: 0, result, error: null, created: 0, started: 0, finished: 0 } });
    });
    await page.getByTestId("route-seeds").locator("summary").click();
    await page.getByTestId("seeds-try").click();
    await expect(page.getByTestId("seeds-seed-1")).toContainText("step 1: timeout");
    await audit(page, "the autonomous maker, a route over several seeds");
    // a route from before FBLib's routines were C++, and what converting it writes
    await edit(page, old.route);
    await page.getByTestId("convert").click();
    await expect(page.getByTestId("convert-routine")).toBeVisible();
    await audit(page, "Convert a route");
  });
});

/** The page's headings as a screen reader lists them: each one's level and words, in order. */
const headings = (page: Page) =>
  page.locator(".main :is(h1, h2, h3)").evaluateAll((all) => all.filter((h) => h.checkVisibility()).map((h) => `${h.tagName.slice(1)} ${(h.textContent ?? "").trim().replace(/\s+/g, " ")}`));

test("the Simulate page is read from setting a run up to the field, its readings and its output", async ({ page }) => {
  expect(await headings(page)).toEqual(["1 Simulate", "2 Set up a run", "2 The field", "2 Readings", "2 Output"]);
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });
  const read = await headings(page);
  expect(read.slice(0, 6)).toEqual(["1 Simulate", "2 Set up a run", "2 The field", "2 Readings", "3 Example 6-motor full omni", "3 Where its code thinks it is"]);
  expect(read.at(-1)).toBe("2 Output");
  // each part a landmark too, by its name; the run's state is said as it changes, not its clock
  for (const [role, name] of [["form", "Set up a run"], ["region", "The field"], ["complementary", "Readings"], ["region", "Output"], ["region", "Recorded run"]] as const) {
    await expect(page.getByRole(role, { name, exact: true })).toHaveCount(1);
  }
  await expect(page.getByRole("status", { name: "The run's state" })).toHaveText("Finished");
  expect(await page.locator("[aria-live], [role=status], [role=log]").evaluateAll((all) => all.filter((el) => el.querySelector('[data-testid="sim-time"], [data-testid="playhead-time"]')).length)).toBe(0);
  // each tool under its tab
  await page.getByTestId("page-calibrate").click();
  await expect(page.getByRole("tabpanel", { name: "Session" }).getByRole("heading").first()).toHaveText("1. The robot and the field");
  await page.getByTestId("page-analyze").click();
  await expect(page.getByRole("tabpanel", { name: "Motor curves" })).toBeVisible();
});

test("the field in words: read as it's come to, said when asked for, and again once it has settled", async ({ page }) => {
  const field = page.getByTestId("field");
  const said = page.getByRole("status", { name: "The field in words" });
  // before a run: the robot where it starts, once the preview is there
  await page.getByTestId("config").selectOption("Drive: full omni");
  await expect(field).toHaveAccessibleDescription(/^Before a run: the robot where it will start\. The robot starts at x -48\.0, y 0\.0 in, on the field's left side, facing right \(0°\)\. Near it: /);
  await expect(said).toHaveText("");

  // going: nothing is said by itself, and the description says how to ask
  await page.evaluate(() => {
    const box = document.querySelector('[data-testid="field-words"] [role="status"]')!;
    const seen = { changes: 0 };
    new MutationObserver((changes) => (seen.changes += changes.length)).observe(box, { childList: true, subtree: true, characterData: true });
    Object.assign(window, { seen });
  });
  const changes = () => page.evaluate(() => (window as unknown as { seen: { changes: number } }).seen.changes);
  await page.locator(".controls .speed select").selectOption("1");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("phase")).toHaveText("opcontrol", { timeout: 60_000 });
  await field.focus();
  await page.keyboard.down("ArrowUp"); // (both sticks: on toward the center goal)
  await page.keyboard.down("KeyW");
  await expect(field).toHaveAccessibleDescription(/^What it shows is changing\. The V key, or the In words button, /);
  await page.waitForTimeout(1200);
  expect(await changes()).toBe(0);
  await page.keyboard.press("v");
  await expect(said).toContainText(/^The run is going, at \d\.\d\d s, in driver control\.The robot is at x -?\d+\.\d, y -?\d+\.\d in, /);
  await expect(field).toHaveAccessibleDescription(/^The run is going, at /);
  const once = await said.textContent();
  await page.waitForTimeout(800);
  expect(await said.textContent()).toBe(once); // still driving: not said again
  await audit(page, "Simulate, the field in words");

  // paused: said again, as it is now; a step and a layer hidden too
  await page.getByTestId("pause").click();
  await page.keyboard.up("ArrowUp");
  await page.keyboard.up("KeyW");
  await expect(said).toContainText(/^The run is paused, at /);
  await field.focus();
  await page.keyboard.press("3");
  await expect(said).toContainText("Not drawn now, by the key's switches: the distance beams.");
  await page.keyboard.press("3");
  await page.getByTestId("field-words-close").click();
  await expect(said).toHaveText("");
  await expect(page.getByTestId("field-in-words")).toBeFocused();
  await expect(field).toHaveAccessibleDescription(/^The run is paused, at /); // still there to read

  // a recorded run, at the moment it's taken to, by the button
  await page.getByTestId("stop").click();
  await expect(page.getByTestId("timeline")).toBeVisible();
  await page.getByTestId("scrubber").fill("0");
  await page.keyboard.press("Enter"); // (nothing: the slider has the keyboard)
  await page.getByTestId("field-in-words").press("Enter");
  await expect(said).toContainText(/^The recorded run at 0\.00 s of \d+\.\d\d s.*The robot is at x -48\.0, y 0\.0 in, on the field's left side, facing right \(0°\), standing still\./);
});

/** What has the keyboard: its test id, or else what it is. */
const focused = (page: Page) =>
  page.evaluate(() => {
    const el = document.activeElement as HTMLElement | null;
    return el?.dataset.testid ?? el?.getAttribute("aria-label") ?? el?.tagName.toLowerCase() ?? "";
  });
/** Whether the keyboard is somewhere in the list at the side. */
const inSidebar = (page: Page) => page.evaluate(() => !!document.activeElement?.closest("#sidebar"));

test("the keyboard's way to Run: two presses with the skip link, a dozen without", async ({ page }) => {
  await page.keyboard.press("Tab");
  expect(await focused(page)).toBe("skip-to-run");
  await expect(page.getByTestId("skip-to-run")).toBeInViewport(); // on the page once it has the keyboard
  await page.keyboard.press("Enter");
  await expect(page.getByTestId("run")).toBeFocused();

  // from another page too: to the Simulate page's Run
  await page.getByTestId("page-build").click();
  await page.getByTestId("skip-to-run").focus();
  await page.keyboard.press("Enter");
  await expect(page.getByTestId("run")).toBeFocused();
  await expect(page.getByTestId("page-simulate")).toHaveAttribute("aria-selected", "true");

  // without it, each row of tabs, each toolbar and the list is one stop on the way
  await page.reload();
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();
  const stops: string[] = [];
  while (stops.at(-1) !== "run" && stops.length < 40) {
    await page.keyboard.press("Tab");
    stops.push(await focused(page));
  }
  expect(stops.map((stop) => (stop.startsWith("item-") ? "an item" : stop))).toEqual([
    "skip-to-run",
    "sidebar-toggle",
    "page-simulate", // the pages' tabs
    "keys", // Keys and the theme
    "tab-workspace", // the list's tabs and Refresh
    "an item", // the list: the robot that's picked
    "config",
    "robot",
    "field-select",
    "program",
    "mode",
    "run",
  ]);
});

/** Press Tab until the keyboard is on a control (by its test id): how a group is reached. */
async function tabTo(page: Page, testid: string | RegExp) {
  for (let i = 0; i < 60; i++) {
    await page.keyboard.press("Tab");
    const at = await focused(page);
    if (typeof testid === "string" ? at === testid : testid.test(at)) return;
  }
  throw new Error(`Tab never reached ${testid}`);
}

test("each row of tabs and each list is one stop: the arrow keys move within it", async ({ page }) => {
  // the pages' tabs: Left and Right move, Enter picks
  const tab = (id: string) => page.getByTestId(`page-${id}`);
  await tabTo(page, "page-simulate");
  await page.keyboard.press("ArrowRight");
  await expect(tab("sweeps")).toBeFocused();
  await expect(tab("simulate")).toHaveAttribute("aria-selected", "true"); // moving isn't picking
  await page.keyboard.press("End");
  await expect(tab("guide")).toBeFocused();
  await page.keyboard.press("Home");
  await expect(tab("simulate")).toBeFocused();
  await page.keyboard.press("ArrowRight");
  await page.keyboard.press("Enter");
  await expect(tab("sweeps")).toHaveAttribute("aria-selected", "true");
  await page.keyboard.press("ArrowRight"); // on to the next, and away without picking it
  await expect(tab("bench")).toBeFocused();
  await page.keyboard.press("Tab");
  await expect(page.getByTestId("keys")).toBeFocused();
  await page.keyboard.press("Shift+Tab"); // back: to the page that's on show
  await expect(tab("sweeps")).toBeFocused();
  await page.keyboard.press("Home");
  await page.keyboard.press("Enter");
  await expect(tab("simulate")).toHaveAttribute("aria-selected", "true");

  // the workspace's list: Up and Down between its items, Right to an item's menu button
  await tabTo(page, /^item-/);
  const picked = await focused(page); // the robot that's picked
  await page.keyboard.press("ArrowDown");
  const next = await focused(page);
  expect(next).toMatch(/^item-/);
  expect(next).not.toBe(picked);
  await page.keyboard.press("ArrowUp");
  expect(await focused(page)).toBe(picked);
  const path = picked.slice("item-".length);
  const item = page.getByTestId(picked);
  await page.keyboard.press("ArrowRight");
  await expect(page.getByTestId(`menu-${path}`)).toBeFocused();
  await page.keyboard.press("Enter");
  await expect(page.getByTestId(`edit-${path}`)).toBeFocused(); // the menu: its first action
  await page.keyboard.press("Escape");
  await expect(page.getByTestId("item-menu")).toHaveCount(0);
  await expect(page.getByTestId(`menu-${path}`)).toBeFocused(); // the keyboard is back where it was
  await page.keyboard.press("ArrowLeft");
  await expect(item).toBeFocused();
  await page.keyboard.press("Shift+F10"); // the Menu key, by its other name
  await expect(page.getByTestId(`edit-${path}`)).toBeFocused();
  await page.keyboard.press("ArrowDown");
  await expect(page.getByTestId(`duplicate-${path}`)).toBeFocused();
  await page.keyboard.press("Tab"); // out of the menu: it closes
  await expect(page.getByTestId("item-menu")).toHaveCount(0);
  await expect(item).toBeFocused();
  await page.keyboard.press("Home");
  await expect(page.getByTestId("fold-robot")).toBeFocused(); // the first group's heading, which folds it
  await page.keyboard.press("ArrowDown");
  await expect(page.getByTestId("new-robot")).toBeFocused(); // then its New…, then its items
  await page.keyboard.press("Tab"); // and Tab passes the rest of the list by
  expect(await inSidebar(page)).toBe(false);

  // the runs: Left and Right along one run's actions
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Finished", { timeout: 60_000 });
  await page.getByTestId("tab-runs").click();
  const run = page.getByTestId("open-run").first();
  await expect(run).toBeVisible();
  // (the run it made is opened a moment after it ends, which disables its Compare: wait for
  // that, so the keys below always meet the same row. The test after this one is about a
  // control that is disabled while the keyboard is on it.)
  await expect(run).toHaveClass(/selected/);
  await page.keyboard.press("Tab");
  await expect(run).toBeFocused();
  await page.keyboard.press("ArrowRight");
  expect(await page.evaluate(() => !!document.activeElement?.closest(".run-actions"))).toBe(true);
  await page.keyboard.press("ArrowLeft");
  await expect(run).toBeFocused();
  await page.keyboard.press("Tab"); // one stop, however many runs there are
  expect(await inSidebar(page)).toBe(false);
});

test("after a click, the arrow keys are still the run's: they move through it, and drive", async ({ page }) => {
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Finished", { timeout: 60_000 });
  await expect(page.getByTestId("timeline")).toBeVisible(); // its recording, loaded
  const time = page.getByTestId("playhead-time");
  await page.keyboard.press("Home");
  await expect(time).toHaveAttribute("data-t", "0.000");

  // a tab clicked: Right moves the recorded run on half a second, not the keyboard to the next tab
  await page.getByTestId("plots-tab").click();
  await page.keyboard.press("ArrowRight");
  await expect(time).toHaveAttribute("data-t", "0.500");
  await expect(page.getByTestId("plots-tab")).toBeFocused();
  await page.getByTestId(`item-${ROBOT}`).click({ button: "right" }); // the same in the list
  await page.keyboard.press("Escape");
  await page.keyboard.press("End");
  await expect(time).not.toHaveAttribute("data-t", "0.500"); // its end

  // the same tabs reached with Tab: the arrows are theirs, and the run stays where it is
  await page.keyboard.press("Home");
  await expect(time).toHaveAttribute("data-t", "0.000");
  await tabTo(page, "plots-tab");
  await page.keyboard.press("ArrowLeft");
  await expect(page.getByTestId("problems-tab")).toBeFocused();
  await page.keyboard.press("Home"); // the first tab, not the run's start: but neither moves the run
  await page.keyboard.press("ArrowRight");
  await expect(time).toHaveAttribute("data-t", "0.000");

  // a live run: after a click on a tab, Right is still the robot's left stick
  await page.getByTestId("config").selectOption("Drive: full omni");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("phase")).toContainText("opcontrol"); // driver control
  const stick = page.locator(".stick").first();
  await page.getByTestId("problems-tab").click();
  await page.keyboard.down("ArrowRight");
  await expect(stick).toHaveAttribute("title", /LEFT_X 127,/);
  await page.keyboard.up("ArrowRight");
  await expect(stick).toHaveAttribute("title", /LEFT_X 0,/);
  await expect(page.getByTestId("problems-tab")).toBeFocused();
  // reached with Tab, the same key moves along the tabs, and the stick stays at rest
  await page.keyboard.press("Shift+Tab");
  await page.keyboard.press("Tab");
  await expect(page.getByTestId("problems-tab")).toBeFocused();
  await page.keyboard.down("ArrowRight");
  await expect(page.getByTestId("plots-tab")).toBeFocused();
  await page.waitForTimeout(250);
  await expect(stick).toHaveAttribute("title", /LEFT_X 0,/);
  await page.keyboard.up("ArrowRight");
});

test("a folder with nothing in it: where to start", async ({ page }) => {
  await page.goto(`${NEW_URL}/?token=${TOKEN}`); // (start.spec.ts fills it, after this file's tests)
  await expect(page.getByTestId("field")).toBeVisible();
  await expect(page.getByTestId("first-run")).toBeVisible();
  await audit(page, "an empty folder");
});

test.describe("in a narrow window", () => {
  test.use({ viewport: { width: 1024, height: 700 } });
  test("the list over the page", async ({ page }) => {
    await page.getByTestId("sidebar-toggle").click();
    await expect(page.getByTestId("workspace")).toBeVisible();
    await audit(page, "narrow, the workspace list open");
  });
});

// A run's Compare is disabled the moment that run is the one on the field, and a control that
// is disabled under the keyboard leaves it nowhere: its keys reach nothing. (It made the test
// above fail now and then: the run it had just made was still being opened as it pressed its
// keys.) The list takes the keyboard back, to that run's own button.
test("a control disabled under the keyboard hands it to its row", async ({ page }) => {
  // two runs: the second is the one on the field once it ends, the first can be compared
  await page.getByTestId("tab-runs").click();
  await page.getByTestId("config").selectOption("Tour (Python)");
  const newest = async () => (await (await page.request.get("/api/runs")).json())[0]?.id ?? "";
  for (let i = 0; i < 2; i++) {
    const before = await newest();
    await page.locator(".controls .speed select").selectOption("0");
    await page.getByTestId("run").click();
    await expect.poll(newest, { timeout: 60_000 }).not.toBe(before); // this run's record, once it ends
    await expect(page.getByTestId("open-run").first()).toHaveClass(/selected/); // (it is on the field)
  }
  await page.getByTestId("tab-runs").click(); // (the keyboard starts from the tab)
  const older = page.getByTestId("recorded-run").nth(1);
  const run = older.getByTestId("open-run");
  const compare = older.getByTestId("compare-run");
  await expect(compare).toBeEnabled();
  await page.keyboard.press("Tab");
  await expect(page.getByTestId("open-run").first()).toBeFocused();
  await page.keyboard.press("ArrowDown");
  await expect(run).toBeFocused();
  await page.keyboard.press("ArrowRight");
  await expect(compare).toBeFocused();
  // that run is opened without the keyboard moving (as the app opens a run that has just ended)
  await run.evaluate((button: HTMLButtonElement) => button.click());
  await expect(run).toHaveClass(/selected/);
  await expect(compare).toBeDisabled();
  await expect(run).toBeFocused(); // not nowhere
  await page.keyboard.press("ArrowRight"); // and its keys work: on past Compare, to Keep
  expect(await page.evaluate(() => document.activeElement?.textContent)).toBe("Keep");
  await page.keyboard.press("ArrowLeft");
  await expect(run).toBeFocused();
});
