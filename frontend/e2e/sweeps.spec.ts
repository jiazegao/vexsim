import { copyFileSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { createRequire } from "node:module";
import { join } from "node:path";
import type { Page } from "@playwright/test";
import { expect, test } from "@playwright/test";
import { RUNS, TOKEN } from "../playwright.config";
import { dropResults, keepResult, oldResult, RUN, troubledResult } from "./sweepresult";

// Phase 27.7: sweeps over replays, a sweep's files, scenarios in the app. A sweep replays a real
// robot's logs (here two copies of the example MCL log) through a saved run that follows
// whichever log it's given, each run once per log, and keeps them; its result links every file
// it wrote. A benchmark scenario is made from a robot, a field and a task, changed in its YAML
// editor (its mistakes at their lines, its robot looked for as `vexsim bench` looks for it, a
// controller's options), and benched as it's saved; its editor stays in the address.

const HERE = "sweeps-27-e2e"; // in the repository, made by the tests and taken away after
const LOG = "examples/logs/left40_simulated.1239e";
const REPLAY = "Replay an MCL log (Python tank drive)"; // a saved run that follows whichever log it's given
const SWEEPS = join("..", ".vexsim", "sweeps.yaml"); // the repository's: put back as it was after
const SCENARIO = `${HERE}/turn.yaml`; // made by "New scenario…"
const JOB = 150_000; // ms: a sweep or a benchmark, on a slow machine
const AXE = readFileSync(createRequire(import.meta.url).resolve("axe-core/axe.min.js"), "utf-8");

let problems: string[] = []; // the page's errors, which fail the test
let sweepsFile: Buffer | null = null;

/** What axe finds seriously wrong with the page as it is, in the light theme and the dark one
 * (as e2e/a11y.spec.ts audits every page): a line each. */
async function audit(page: Page): Promise<string[]> {
  const found: string[] = [];
  for (const scheme of ["light", "dark"] as const) {
    await page.emulateMedia({ colorScheme: scheme });
    await page.waitForTimeout(150); // the theme's colors, settled
    await page.evaluate(AXE);
    const violations = (await page.evaluate(async () => {
      const axe = (window as unknown as { axe: { run: (context: Document, options: object) => Promise<{ violations: unknown[] }> } }).axe;
      return (await axe.run(document, { resultTypes: ["violations"] })).violations;
    })) as { id: string; impact: string | null; nodes: { target: string[] }[] }[];
    for (const v of violations) if (v.impact === "serious" || v.impact === "critical") found.push(`${scheme}: ${v.id} ${v.nodes[0]?.target.join(" ")}`);
  }
  await page.emulateMedia({ colorScheme: "light" });
  return found;
}

test.beforeAll(() => {
  rmSync(join("..", HERE), { recursive: true, force: true });
  mkdirSync(join("..", HERE, "logs"), { recursive: true });
  for (const name of ["first.1239e", "second.1239e"]) copyFileSync(join("..", LOG), join("..", HERE, "logs", name));
  sweepsFile = readFileSync(SWEEPS);
});
test.afterAll(() => {
  rmSync(join("..", HERE), { recursive: true, force: true });
  if (sweepsFile) writeFileSync(SWEEPS, sweepsFile);
});

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
});

/** The Sweeps page, its saved sweeps loaded (the first one picked), then "New sweep…". */
async function newSweep(page: Page) {
  await page.getByTestId("page-sweeps").click();
  const pick = page.getByTestId("sweep-pick");
  await expect(pick.locator("option", { hasText: "1239E six-bar on FBLib: RCL + MCL vs odometry" })).toHaveCount(1);
  await expect(pick).not.toHaveValue("");
  await pick.selectOption("");
  await expect(page.getByTestId("sweep-name")).toHaveValue("");
}

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const job of await (await page.request.get("/api/jobs")).json()) {
    if (job.state === "queued" || job.state === "running") await page.request.delete(`/api/jobs/${job.id}`);
  }
});

test("replays logs, each chosen run once per log and named for both, and links every file the result wrote", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-name").fill("E2E: replays");
  await sweeps.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
  await expect(sweeps.getByTestId("sweep-logs")).toHaveCount(0); // nothing chosen follows a log
  await sweeps.getByTestId("sweep-editor").getByLabel("Tour (Python)").uncheck();
  await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();

  // it replays whichever log it's given: with none picked, it says so, and doesn't run
  await expect(sweeps.getByTestId("sweep-count")).toHaveText(`${REPLAY} replays whichever log it's given: pick the logs to replay.`);
  await expect(sweeps.getByTestId("sweep-run")).toBeDisabled();
  const logs = sweeps.getByTestId("sweep-logs");
  await expect(logs).toContainText("A time limit shorter than the longest log is raised to cover it.");
  expect(await audit(page)).toEqual([]);
  await logs.getByLabel("first.1239e", { exact: true }).check();
  await logs.getByLabel("second.1239e", { exact: true }).check();
  await sweeps.getByTestId("vary-add").click();
  await sweeps.getByTestId("vary-key").fill("NOTHING");
  await sweeps.getByTestId("vary-values").fill("a, b");
  await sweeps.getByTestId("sweep-seeds").fill("1");
  await sweeps.getByTestId("sweep-seconds").fill("5"); // shorter than the logs: raised
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 2 logs × 2 variations × 1 seed = 4 trials");
  await sweeps.getByTestId("sweep-run").click();

  const result = sweeps.getByTestId("sweep-result");
  await expect(result.getByRole("link", { name: "result.json" })).toBeVisible({ timeout: JOB });
  await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td:first-child")).toHaveText([`${REPLAY}: first.1239e`, `${REPLAY}: second.1239e`]);
  await expect(sweeps.getByTestId("sweep-ranking").locator("tbody tr")).toHaveCount(2);
  await expect(result.locator(".result-head")).toContainText("2 runs x 2 variations x 1 seed: 4 trials");

  // every file it wrote, to download, each saying what it holds
  for (const name of ["trials.csv", "steps.csv", "result.json"]) await expect(result.getByRole("link", { name, exact: true })).toHaveAttribute("download", name);
  await expect(result.getByRole("link", { name: "steps.csv" })).toHaveAttribute("title", "A row per step of every trial");
  const json = await page.request.get((await result.getByRole("link", { name: "result.json" }).getAttribute("href"))!);
  const kept = await json.json();
  expect(kept.ranking.map((r: { variation: string }) => r.variation).sort()).toEqual(["a", "b"]);
  expect(kept.sweep.max_seconds).toBeGreaterThan(15); // the logs are 15 s long
  expect(new Set(kept.trials.map((t: { spec: { follow: { log: string } } }) => t.spec.follow.log))).toEqual(new Set([`${HERE}/logs/first.1239e`, `${HERE}/logs/second.1239e`]));
  const steps = await page.request.get((await result.getByRole("link", { name: "steps.csv" }).getAttribute("href"))!);
  expect(await steps.text()).toMatch(/^run,variation,seed,number,label/);
  expect(await audit(page)).toEqual([]);

  // a variation that didn't get through a trial the other did (as its result would say) has no place
  const places = sweeps.getByTestId("sweep-ranking").locator("tbody tr td:first-child");
  await expect(places).toHaveText(["1", "2"]);
  const [best, other] = kept.ranking;
  const failed = { ...kept, ranking: [best, { ...other, failed: 1, missed: 1 }] };
  await page.route("**/api/results/sweeps/*", (route) => route.fulfill({ json: failed }));
  await sweeps.getByTestId("result").filter({ hasText: "E2E: replays" }).first().click();
  await expect(places).toHaveText(["1", "–"]);
  await expect(sweeps).toContainText("One with no result in a trial that another has one in isn't ranked");
  await page.unroute("**/api/results/sweeps/*");
});

test("replays two logs of one file name, told apart by their folders in the list and the result", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  const match = (n: number) => join("..", HERE, "logs", `match${n}`);
  for (const [n, log] of [[1, "first"], [2, "second"]] as const) {
    mkdirSync(match(n), { recursive: true });
    copyFileSync(join("..", HERE, "logs", `${log}.1239e`), join(match(n), "mcl_log1.1239e"));
  }
  try {
    await page.reload(); // listed again, with them
    await newSweep(page);
    const sweeps = page.getByTestId("sweeps-page");
    await sweeps.getByTestId("sweep-name").fill("E2E: one name");
    await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();
    const logs = sweeps.getByTestId("sweep-logs");
    await logs.getByLabel(`mcl_log1.1239e in ${HERE}/logs/match1`).check();
    await logs.getByLabel(`mcl_log1.1239e in ${HERE}/logs/match2`).check();
    await sweeps.getByTestId("sweep-seeds").fill("1");
    await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 2 logs × 1 variation × 1 seed = 2 trials");
    await sweeps.getByTestId("sweep-run").click();
    const result = sweeps.getByTestId("sweep-result");
    await expect(result.getByRole("link", { name: "result.json" })).toBeVisible({ timeout: JOB });
    await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td:first-child")).toHaveText([`${REPLAY}: match1/mcl_log1.1239e`, `${REPLAY}: match2/mcl_log1.1239e`]);
  } finally {
    for (const n of [1, 2]) rmSync(match(n), { recursive: true, force: true });
  }
});

test("names a replay's trials for their run and log as they come", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-name").fill("E2E: replays, live");
  await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();
  const logs = sweeps.getByTestId("sweep-logs");
  await logs.getByLabel("first.1239e", { exact: true }).check();
  await logs.getByLabel("second.1239e", { exact: true }).check();
  await sweeps.getByTestId("sweep-seeds").fill("40");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 2 logs × 1 variation × 40 seeds = 80 trials");
  await sweeps.getByTestId("sweep-run").click();
  const result = sweeps.getByTestId("sweep-result");
  await expect(result.locator(".result-head")).toContainText(/running: \d+ of 80 trials done/, { timeout: JOB });
  await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td:first-child")).toHaveText([`${REPLAY}: first.1239e`, `${REPLAY}: second.1239e`]);
  await sweeps.getByRole("button", { name: "Cancel" }).first().click();
  await expect(sweeps.getByTestId("sweep-run")).toBeEnabled(); // what it got through stays on show
  await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td:first-child")).toHaveText([`${REPLAY}: first.1239e`, `${REPLAY}: second.1239e`]);
});

test("keeps a sweep's logs with it", async ({ page }) => {
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-name").fill("E2E: the second log");
  await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();
  const logs = sweeps.getByTestId("sweep-logs");
  await logs.getByLabel("second.1239e", { exact: true }).check();
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 1 variation × 3 seeds = 3 trials");
  await sweeps.getByTestId("sweep-save").click();
  await expect(sweeps.getByText("Saved in .vexsim/sweeps.yaml.")).toBeVisible();
  expect(readFileSync(SWEEPS, "utf-8")).toContain(`    follow:\n      - ${HERE}/logs/second.1239e\n`);

  await page.reload();
  await page.getByTestId("page-sweeps").click();
  await sweeps.getByTestId("sweep-pick").selectOption("E2E: the second log");
  await expect(logs.getByLabel("second.1239e", { exact: true })).toBeChecked();
  await expect(logs.getByLabel("first.1239e", { exact: true })).not.toBeChecked();
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 1 variation × 3 seeds = 3 trials");
  // with none, the run waits for logs again; All picks every log a run can follow
  await logs.getByRole("button", { name: "None" }).click();
  await expect(sweeps.getByTestId("sweep-count")).toContainText("replays whichever log it's given");
  await logs.getByRole("button", { name: "All" }).click();
  await expect(logs.getByLabel("first.1239e", { exact: true })).toBeChecked();
  await expect(sweeps.getByTestId("sweep-count")).toContainText(/^1 run × \d+ logs × 1 variation × 3 seeds/);
  await sweeps.getByRole("button", { name: "Revert" }).click();
  await expect(logs.getByLabel("first.1239e", { exact: true })).not.toBeChecked();
  await sweeps.getByRole("button", { name: "Delete", exact: true }).click();
  await sweeps.getByRole("button", { name: "Delete E2E: the second log" }).click();
  await expect(sweeps.getByText("Deleted from .vexsim/sweeps.yaml.")).toBeVisible();
});

test("writes every key a sweep has, as its boxes have it, and runs what's typed", async ({ page }) => {
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-name").fill("E2E: every key");
  await sweeps.getByTestId("sweep-description").fill("Two starts: near and far");
  await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();
  await sweeps.getByTestId("sweep-logs").getByLabel("first.1239e", { exact: true }).check();
  await sweeps.getByTestId("vary-add").click();
  await sweeps.getByTestId("vary-key").fill("START");
  await sweeps.getByTestId("vary-values").fill('"12,30", 5, off'); // a value with a comma of its own
  await sweeps.getByTestId("sweep-seeds").fill("2");
  await sweeps.getByTestId("sweep-first-seed").fill("7");
  for (const [axis, sd] of Object.entries({ x: "0.25", y: "0.75", heading: "2" })) await sweeps.getByTestId(`sweep-placement-${axis}`).fill(sd);
  await sweeps.getByTestId("sweep-seconds").fill("12.5");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 3 variations × 2 seeds = 6 trials");
  await sweeps.getByTestId("sweep-save").click();
  await expect(sweeps.getByText("Saved in .vexsim/sweeps.yaml.")).toBeVisible();
  expect(readFileSync(SWEEPS, "utf-8")).toContain(
    `  - name: 'E2E: every key'
    description: 'Two starts: near and far'
    runs:
      - ${REPLAY}
    follow:
      - ${HERE}/logs/first.1239e
    vary:
      START: ['12,30', '5', 'off']
    seeds: 2
    first_seed: 7
    placement_sd: [0.25, 0.75, 2]
    max_seconds: 12.5
`,
  );

  // read back, it's the same sweep: nothing to save, and Run sends it as it's saved
  await page.reload();
  await page.getByTestId("page-sweeps").click();
  await sweeps.getByTestId("sweep-pick").selectOption("E2E: every key");
  await expect(sweeps.getByTestId("vary-values")).toHaveValue('"12,30", 5, off');
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 3 variations × 2 seeds = 6 trials");
  await expect(sweeps.getByTestId("sweep-save")).toBeDisabled();
  await sweeps.getByTestId("sweep-workers").fill("1");
  const [asked] = await Promise.all([page.waitForRequest((r) => r.method() === "POST" && r.url().endsWith("/api/jobs")), sweeps.getByTestId("sweep-run").click()]);
  expect(asked.postDataJSON()).toMatchObject({ workers: 1, cpu: null, sweep: { vary: { START: ["12,30", "5", "off"] }, seeds: 2, first_seed: 7, placement_sd: [0.25, 0.75, 2] } });
  await sweeps.getByTestId("job-cancel").click();
  await expect(sweeps.getByTestId("sweep-run")).toBeEnabled();
});

test("shows the last result asked for, whichever answers first, and none that's gone", async ({ page }) => {
  test.setTimeout(JOB);
  const [older, newer] = ["20261201-120000-aaaa", "20261201-120001-bbbb"];
  keepResult(older, oldResult("The older sweep"));
  keepResult(newer, oldResult("The newer sweep"));
  try {
    // the older one's answer is held back until it's let go
    let letGo = () => {};
    await page.route(`**/api/results/sweeps/${older}`, async (route) => {
      if (route.request().method() !== "GET") return route.continue();
      const answer = await route.fetch();
      await new Promise<void>((resolve) => (letGo = resolve));
      await route.fulfill({ response: answer });
    });
    const answered = async (act: () => Promise<void> | void) => {
      const response = page.waitForResponse((r) => r.request().method() === "GET" && r.url().endsWith(older));
      await act();
      await (await response).finished();
    };
    const asking = () => page.waitForRequest((r) => r.method() === "GET" && r.url().endsWith(older));
    await newSweep(page);
    const sweeps = page.getByTestId("sweeps-page");
    const result = (title: string) => sweeps.getByTestId("result").filter({ hasText: title });
    const shown = sweeps.getByTestId("sweep-result").getByRole("heading", { level: 2 });

    // two opened quickly
    await Promise.all([asking(), result("The older sweep").click()]);
    await result("The newer sweep").click();
    await expect(shown).toHaveText("The newer sweep");
    await answered(() => letGo());
    await expect(result("The newer sweep")).toHaveAttribute("aria-pressed", "true");
    await expect(shown).toHaveText("The newer sweep");

    // a sweep started while one is on its way: its trials are what's shown
    await Promise.all([asking(), result("The older sweep").click()]);
    await sweeps.getByTestId("sweep-name").fill("E2E: started meanwhile");
    await sweeps.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
    await sweeps.getByTestId("sweep-seeds").fill("400");
    await sweeps.getByTestId("sweep-workers").fill("1");
    await sweeps.getByTestId("sweep-run").click();
    await answered(() => letGo());
    await expect(sweeps.getByTestId("sweep-result").locator(".result-head")).toContainText(/running: \d+ of 400 trials done/, { timeout: JOB / 2 });
    await expect(shown).toHaveText("E2E: started meanwhile");
    await sweeps.getByTestId("job-cancel").click();
    await expect(sweeps.getByTestId("sweep-run")).toBeEnabled();

    // one deleted while it's on its way
    await result("The newer sweep").click();
    await expect(shown).toHaveText("The newer sweep");
    await Promise.all([asking(), result("The older sweep").click()]);
    const row = sweeps.getByTestId("results").locator("li").filter({ hasText: "The older sweep" });
    await row.getByTitle("Delete this result").click();
    await row.getByRole("button", { name: "Delete", exact: true }).click();
    await expect(result("The older sweep")).toHaveCount(0);
    await answered(() => letGo());
    await expect(result("The newer sweep")).toHaveAttribute("aria-pressed", "true");
    await expect(shown).toHaveText("The newer sweep");
  } finally {
    dropResults(older, newer);
  }
});

test("says how often the code was lost where it was counted, and why each trial failed", async ({ page }) => {
  const ids = ["20261201-120002-aaaa", "20261201-120003-bbbb", "20261201-120004-cccc"];
  keepResult(ids[0], oldResult("Saved long ago"));
  keepResult(ids[1], troubledResult("One went wrong"));
  const uncounted = JSON.parse(JSON.stringify(troubledResult("Not counted"))) as ReturnType<typeof troubledResult>;
  for (const row of [...uncounted.summary!, ...uncounted.ranking!, ...uncounted.trials]) delete (row as { lost?: unknown }).lost;
  keepResult(ids[2], uncounted);
  try {
    await page.getByTestId("page-sweeps").click();
    const sweeps = page.getByTestId("sweeps-page");
    const result = sweeps.getByTestId("sweep-result");
    const open = (title: string) => sweeps.getByTestId("result").filter({ hasText: title }).click();
    // from before losses were counted: its trials, and not a word of losses
    await open("Saved long ago");
    await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td")).toHaveText([RUN, "4.0", "0.50 / 1.00 / 1.00", "1.50 / 3.00 / 3.00"]);
    await expect(result).not.toContainText(/lost/i);

    await open("One went wrong");
    await expect(sweeps.getByTestId("sweep-end").locator("tbody tr td")).toHaveText([RUN, "1.00 / 1.50 / 1.50; lost in 0 of 2", "2.50 / 2.50 / 2.50; lost in 1 of 1"]);
    await expect(sweeps.getByTestId("sweep-table").locator("tbody tr td").nth(3)).toHaveText("1.25 / 8.00 / 2.50 (1 unfinished, 1 failed)");
    const ranked = sweeps.getByTestId("sweep-ranking").locator("tbody tr");
    await expect(ranked.nth(0).locator("td")).toHaveText(["1", "plain", "0.50", "1.00", "1.50", "0 of 2", "0"]);
    await expect(ranked.nth(1).locator("td")).toHaveText(["–", "spicy no result in 1 trial others have", "1.25", "2.50", "8.00", "1 of 1", "1"]);
    await expect(sweeps.getByTestId("sweep-failed")).toContainText("1 trial failed");
    await expect(sweeps.getByTestId("sweep-failed").locator("li")).toHaveText(["Tour (Python), spicy, seed 1: the program stopped: tour.py, line 12: division by zero"]);

    // one that has the rest and not that (no version of vexsim left one so)
    await open("Not counted");
    await expect(sweeps.getByTestId("sweep-end").locator("tbody tr td").nth(1)).toHaveText("1.00 / 1.50 / 1.50; lost: not counted");
    await expect(ranked.nth(0).locator("td").nth(5)).toHaveText("not counted");
  } finally {
    dropResults(...ids);
  }
});

test("makes a scenario from a robot, a field and a task, changes it in its YAML editor, and benches it", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("new-scenario").click(); // the sidebar's Benchmark scenarios
  const dialog = page.getByTestId("new-scenario-dialog");
  await dialog.getByTestId("new-scenario-name").fill("E2E: a turn");
  await expect(dialog.getByTestId("new-scenario-path")).toHaveValue("examples/scenarios/e2e_a_turn.yaml"); // beside the others
  await dialog.getByTestId("new-scenario-robot").selectOption("examples/robots/full_omni_6m.yaml");
  await dialog.getByTestId("new-scenario-field").selectOption("examples/fields/v5rc_empty.yaml");
  await dialog.getByTestId("new-scenario-task").selectOption("turn_to_heading");
  await dialog.getByTestId("new-scenario-path").fill(SCENARIO); // the tests' own folder
  expect(await audit(page)).toEqual([]);
  await dialog.getByTestId("new-scenario-create").click();

  // it opens in its editor: its YAML alone, checked as `vexsim bench` loads it
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", SCENARIO);
  await expect(editor.locator(".editor-bar")).toContainText("benchmark scenario");
  await expect(editor.getByTestId("config-state")).toHaveText("no problems");
  await expect(editor.getByTestId("config-problems")).toContainText("No problems: vexsim bench would load it.");
  await expect(editor.getByTestId("diagram")).toHaveCount(0); // nothing to draw
  await expect(page.getByTestId(`item-${SCENARIO}`)).toBeVisible(); // listed
  const written = readFileSync(join("..", SCENARIO), "utf-8");
  expect(written).toContain("robot: ../examples/robots/full_omni_6m.yaml\nfield: ../examples/fields/v5rc_empty.yaml\n");
  expect(written).toContain("# what goes wrong, at a time in the trial"); // what else it can hold

  // the Bench page has it as it's made (two localizers left out there); Back is its editor again
  await page.getByTestId("page-bench").click();
  await expect(page.getByTestId("bench-scenario")).toHaveValue(SCENARIO);
  const info = page.getByTestId("scenario-info");
  await expect(info).toContainText("turn to 90°, tolerance 2°, within 6 s");
  await expect(info.getByLabel("turn PID", { exact: true })).toBeChecked();
  for (const name of ["drive encoders", "drive encoders + IMU"]) await info.getByLabel(name, { exact: true }).uncheck();
  await page.goBack();
  await expect(editor).toHaveAttribute("data-path", SCENARIO);

  // a mistake, at its line
  const replaceLine = async (has: string, text: string) => {
    await editor.locator(".cm-line", { hasText: has }).click();
    await page.keyboard.press("Home"); // (an indented line: from its indentation)
    await page.keyboard.press("Shift+End");
    await page.keyboard.type(text);
  };
  await replaceLine("task: {type: turn_to_heading", "task: {type: turn_to_heading, heading: ninety}");
  await expect(editor.getByTestId("config-state")).toHaveText("1 error, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("config-problems")).toContainText(/task\.heading \(line \d+\)/);
  await expect(editor.locator(".cm-lint-marker-error")).toHaveCount(1);
  // fixed, and a controller's options
  await replaceLine("task: {type: turn_to_heading", "task: {type: turn_to_heading, heading: 120}");
  await replaceLine("kind: turn_pid}", "- {name: turn PID at 9 V, kind: turn_pid, options: {max_volts: 9}}");
  await expect(editor.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await editor.locator("details.config-summary summary").click();
  await expect(editor.locator("details.config-summary")).toContainText("controllers: turn PID at 9 V (turn_pid)");
  expect(await audit(page)).toEqual([]);
  await editor.getByTestId("save-config").click();
  await expect(editor.getByTestId("config-state")).toHaveText("no problems");
  expect(readFileSync(join("..", SCENARIO), "utf-8")).toContain("  - {name: turn PID at 9 V, kind: turn_pid, options: {max_volts: 9}}\n");

  // the Bench page has it as it's saved, read again; what was left out there stays out
  await page.getByTestId("page-bench").click();
  await expect(info).toContainText("turn to 120°, tolerance 2°, within 6 s");
  await expect(info.getByLabel("turn PID at 9 V")).toBeChecked();
  await expect(info.getByLabel("turn PID", { exact: true })).toHaveCount(0);
  await expect(info.getByLabel("tracking wheels + IMU")).toBeChecked();
  await expect(info.getByLabel("drive encoders + IMU")).not.toBeChecked();

  // benched as it's saved (picked in the list, as it is)
  await page.getByTestId(`item-${SCENARIO}`).click();
  await expect(page.getByTestId("bench-scenario")).toHaveValue(SCENARIO);
  await expect(info).toContainText("turn to 120°");
  await expect(info.getByLabel("turn PID at 9 V")).toBeChecked();
  await page.getByTestId("bench-seeds").fill("2");
  await page.getByTestId("bench-run").click();
  await expect(page.getByTestId("bench-summary").locator("tbody tr")).toHaveText([/tracking wheels \+ IMU \/ turn PID at 9 V/], { timeout: JOB });

  // made again, it isn't written over the one there
  await page.getByTestId("new-scenario").click();
  await dialog.getByTestId("new-scenario-path").fill(SCENARIO);
  await dialog.getByTestId("new-scenario-create").click();
  await expect(dialog.getByTestId("new-scenario-error")).toHaveText("turn.yaml is already there: pick another name");
  problems = problems.filter((problem) => !problem.includes("422")); // (the server's no, asked for)
  await dialog.getByRole("button", { name: "Cancel" }).click();
  await expect(dialog).toHaveCount(0);
});

test("opens a scenario from the list in its YAML editor, its mistakes at their lines", async ({ page }) => {
  const path = "examples/scenarios/s_curve.yaml";
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await expect(page.getByTestId(`edit-${path}`)).toHaveAttribute("title", "Open it in its editor: its YAML, checked as you type");
  await page.getByTestId(`edit-${path}`).click();
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", path);
  await expect(editor.getByTestId("config-state")).toHaveText("no problems");
  await editor.locator(".cm-line", { hasText: "time_limit_s: 10" }).click();
  await page.keyboard.press("End");
  await page.keyboard.type("0"); // 100 s: fine
  await expect(editor.getByTestId("config-state")).toHaveText("no problems · unsaved changes");
  await page.keyboard.press("Home");
  await page.keyboard.press("Shift+End");
  await page.keyboard.type("time_limit_s: -1");
  await expect(editor.getByTestId("config-problems")).toContainText("time_limit_s (line 13)");
  // its robot, looked for as vexsim bench looks for it: from the scenario's folder
  await editor.locator(".cm-line", { hasText: "robot: ../robots/full_omni_6m.yaml" }).click();
  await page.keyboard.press("Home");
  await page.keyboard.press("Shift+End");
  await page.keyboard.type("robot: ../robots/gone.yaml");
  await expect(editor.getByTestId("config-state")).toHaveText("2 errors, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("config-problems")).toContainText("robot (line 10) ../robots/gone.yaml isn't there (paths are from the scenario's folder)");
  await editor.getByRole("button", { name: "Revert" }).click();
  await expect(editor.getByTestId("config-state")).toHaveText("no problems");
  await page.getByRole("button", { name: `Close ${path}` }).click();
  await expect(page.getByTestId("config-editor")).toHaveCount(0);
});

test("keeps a scenario's editor in the address: over a reload, and Back and Forward", async ({ page }) => {
  const path = "examples/scenarios/pose_approach.yaml";
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  const hash = () => new URL(page.url()).hash;
  await page.getByTestId(`item-${path}`).click({ button: "right" });
  await page.getByTestId(`edit-${path}`).click();
  await expect(editor).toHaveAttribute("data-path", path);
  await expect.poll(hash).toBe(`#/edit?file=${path}`);
  await page.reload();
  await expect(editor).toHaveAttribute("data-path", path); // open again, its tab on show
  await expect(page.getByTestId(`page-${path}`)).toHaveAttribute("aria-current", "page");
  expect(hash()).toBe(`#/edit?file=${path}`);
  await page.getByTestId("page-sweeps").click();
  await expect.poll(hash).toBe("#/sweeps");
  await page.goBack();
  await expect(editor).toHaveAttribute("data-path", path);
  expect(hash()).toBe(`#/edit?file=${path}`);
  await page.goForward();
  await expect(page.getByTestId("page-sweeps")).toHaveAttribute("aria-selected", "true");
  await page.goBack();
  await expect(editor).toHaveAttribute("data-path", path);
  await page.getByRole("button", { name: `Close ${path}` }).click();
  await expect(page.getByTestId("config-editor")).toHaveCount(0);
});

test("adds a log a recorded run's code wrote to its card, to replay, picked from the run it's from", async ({ page }) => {
  test.setTimeout(180_000);
  // a recorded run whose card has an MCL log on it (as robot code writes one under /usd/)
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("shown-run")).toHaveText("Tour (Python)", { timeout: 60_000 });
  const id = ((await (await page.request.get("/api/runs")).json()) as { id: string }[])[0].id;
  copyFileSync(join("..", LOG), join(RUNS, id, "sd", "mcl_log1.1239e"));
  const card = `.vexsim/runs/${id}/sd/mcl_log1.1239e`;

  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-editor").getByLabel(REPLAY).check();
  const picker = sweeps.getByTestId("sweep-run-logs");
  await picker.locator("summary").click();
  await picker.getByTestId("sweep-run-logs-run").selectOption(id);
  await expect(picker.getByTestId("sweep-run-logs-log")).toHaveValue(card); // the log a run can follow, not the others
  await picker.getByTestId("sweep-run-logs-use").click();
  const fromCard = sweeps.getByTestId("sweep-logs").locator("label", { hasText: /mcl_log1\.1239e \(the run at .+\)/ });
  await expect(fromCard.getByRole("checkbox")).toBeChecked();
  await sweeps.getByTestId("sweep-name").fill("E2E: a card's log");
  await sweeps.getByTestId("sweep-seeds").fill("1");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 1 variation × 1 seed = 1 trial");
  await picker.getByTestId("sweep-run-logs-use").click(); // once is enough
  await expect(fromCard).toHaveCount(1);
});

test("shows a saved sweep's logs that the list doesn't offer, and marks the runs that replay logs", async ({ page }) => {
  const card = ".vexsim/runs/20261207-101500-ab12/sd/mcl_log1.1239e"; // a recorded run's, from its card
  const gone = `${HERE}/logs/gone.1239e`;
  const unfollowed = "examples/logs/full_omni_routine.csv"; // a robot log whose code logged no pose
  const sweep = { name: "E2E: logs not on the list", runs: [REPLAY], follow: [card, gone, unfollowed], seeds: 1 };
  const saved = (await (await page.request.get("/api/sweeps")).json()).sweeps;
  expect((await page.request.put("/api/sweeps", { data: { sweeps: [...saved, sweep] } })).status()).toBe(200);
  await page.getByTestId("page-sweeps").click();
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-pick").selectOption(sweep.name);

  // the runs that replay a log are marked as such
  const runs = sweeps.getByTestId("sweep-editor").locator(".runs-choice").first();
  for (const name of [REPLAY, "1239E six-bar on FBLib: replay an MCL log"]) await expect(runs.locator("label", { hasText: name })).toContainText("replays logs");
  await expect(runs.locator("label", { hasText: "Tour (Python)" })).not.toContainText("replays logs");

  // its logs: a recorded run's by the run it's from; the others by their paths, with why the list
  // doesn't offer them
  const logs = sweeps.getByTestId("sweep-logs");
  const row = (text: string | RegExp) => logs.locator("label", { hasText: text });
  const fromCard = row(/mcl_log1\.1239e \(the run at .+\)/);
  await expect(fromCard).toHaveCount(1);
  await expect(fromCard.getByRole("checkbox")).toBeChecked();
  await expect(fromCard.locator(".badge")).toHaveCount(0);
  await expect(row(gone)).toHaveText(`${gone} not found`);
  await expect(row(unfollowed)).toHaveText(`${unfollowed} can't be followed`);
  await expect(logs.locator(".badge")).toHaveCount(2);
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 3 logs × 1 variation × 1 seed = 3 trials");
  expect(await audit(page)).toEqual([]);
  // taken out, they're gone from the list
  for (const path of [gone, unfollowed]) {
    await row(path).getByRole("checkbox").click();
    await expect(row(path)).toHaveCount(0);
  }
  await expect(logs.locator(".badge")).toHaveCount(0);
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 1 log × 1 variation × 1 seed = 1 trial");
  expect((await page.request.put("/api/sweeps", { data: { sweeps: saved } })).status()).toBe(200);
});
