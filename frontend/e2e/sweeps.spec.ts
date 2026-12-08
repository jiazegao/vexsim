import { copyFileSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { expect, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// Phase 27.7: sweeps over replays, a sweep's files, scenarios in the app. A sweep replays a real
// robot's logs (here two copies of the example MCL log) through a saved run that follows
// whichever log it's given, each run once per log, and keeps them; its result links every file
// it wrote.

const HERE = "sweeps-27-e2e"; // in the repository, made by the tests and taken away after
const LOG = "examples/logs/left40_simulated.1239e";
const REPLAY = "Replay an MCL log (Python tank drive)"; // a saved run that follows whichever log it's given
const SWEEPS = join("..", ".vexsim", "sweeps.yaml"); // the repository's: put back as it was after
const JOB = 150_000; // ms: a sweep, on a slow machine

let problems: string[] = []; // the page's errors, which fail the test
let sweepsFile: Buffer | null = null;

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

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const job of await (await page.request.get("/api/jobs")).json()) {
    if (job.state === "queued" || job.state === "running") await page.request.delete(`/api/jobs/${job.id}`);
  }
});

test("replays logs, each chosen run once per log and named for both, and links every file the result wrote", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-sweeps").click();
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-pick").selectOption("");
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
});

test("keeps a sweep's logs with it", async ({ page }) => {
  await page.getByTestId("page-sweeps").click();
  const sweeps = page.getByTestId("sweeps-page");
  await sweeps.getByTestId("sweep-pick").selectOption("");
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
