import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { removeFolder, writeWorkspaceFile } from "./fixtures";
import { dropResults, keepResult, troubledResult } from "./sweepresult";

// The time a sweep's programs take on a Brain (vexsim sweep --cpu), on the Sweeps page: a sweep
// measured with a session that timed the Brain, its table held to other limits; one charged with
// what a watched trial was measured at, and its trial watched on the field, charged the same; and
// what a saved run asks of it itself.

const HERE = "sweepcpu-e2e"; // in the repository, made by the tests and taken away after
const PLAIN = "minimal_pros4 (C++)"; // a saved run of a small PROS project, whose code keeps its pose
const OWN = "E2E: measured as saved";
const SESSION = `${HERE}/timed`; // a calibration session whose CPU test timed a V5 Brain
const LAUNCH = join("..", ".vexsim", "launch.yaml"); // the repository's: put back as it was after
const KERNELS = ["trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3"];
const JOB = 150_000; // ms: a sweep, on a slow machine

let problems: string[] = []; // the page's errors, which fail the test
let launch: Buffer | null = null;

test.beforeAll(() => {
  removeFolder(HERE);
  launch = readFileSync(LAUNCH);
  const log = "vexsim_0001_cpu.csv";
  const times = KERNELS.map((kernel, i) => `# cpu_${kernel}: ${50 + 10 * i}`);
  writeWorkspaceFile(`${SESSION}/runs/${log}`, ["# vexsim-log: 2", "# program: vexsim calibration", "# test: cpu", "# run: 1", "# ended: finished", "# cpu_source: v5", ...times, "time_ms,m1_deg", "0,0", "10,0", ""].join("\n"));
  writeWorkspaceFile(`${SESSION}/session.yaml`, `robot: Omni\nfield: V5RC field (empty)\nruns:\n- {file: ${log}, test: cpu, run: 1, name: cpu, started_ms: 0, ended: finished, quality: good, use: true}\n`);
});
test.afterAll(() => {
  removeFolder(HERE);
  if (launch) writeFileSync(LAUNCH, launch);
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
  for (const kind of ["sessions", "jobs"]) {
    for (const one of await (await page.request.get(`/api/${kind}`)).json()) {
      if (["queued", "running", "starting"].includes(one.state)) await page.request.delete(`/api/${kind}/${one.id}`);
    }
  }
});

interface Kept {
  id: string;
  command: string;
  duration: number;
  cpu_costs: boolean;
  pose_error: { mean_in: number; final_in: number } | null;
}
const newestRun = async (page: Page): Promise<Kept | undefined> => (await (await page.request.get("/api/runs")).json())[0];

/** "New sweep…", once the folder's own have come (the first of them is picked). */
async function newSweep(page: Page): Promise<void> {
  await page.getByTestId("page-sweeps").click();
  await expect(page.getByTestId("sweep-pick")).not.toHaveValue("");
  await page.getByTestId("sweep-pick").selectOption("");
  await expect(page.getByTestId("sweep-name")).toHaveValue("");
}

/** Press Run: what the server was asked for, and the finished sweep's result.json. */
async function runIt(page: Page) {
  const result = page.getByTestId("sweep-result");
  const [asked] = await Promise.all([page.waitForRequest((r) => r.method() === "POST" && r.url().endsWith("/api/jobs")), page.getByTestId("sweep-run").click()]);
  const link = result.getByRole("link", { name: "result.json" });
  await expect(link).toBeVisible({ timeout: JOB });
  return { asked: asked.postDataJSON(), kept: await (await page.request.get((await link.getAttribute("href"))!)).json() };
}

/** Watch the sweep's first trial on the field, to its end: the run's record. */
async function watchFirst(page: Page): Promise<Kept> {
  const before = (await newestRun(page))?.id;
  const trials = page.locator("details.trials");
  if ((await trials.getAttribute("open")) === null) await trials.locator("summary").click();
  await page.getByTestId("watch-trial").first().click();
  await expect(page.getByTestId("page-simulate")).toHaveAttribute("aria-selected", "true");
  await expect.poll(async () => (await newestRun(page))?.id !== before, { timeout: 120_000 }).toBe(true);
  return (await newestRun(page))!;
}

test("measures a sweep's CPU time against a timed Brain, and charges it to another, whose trial is charged the same on the field", async ({ page }) => {
  test.setTimeout(2 * JOB + 60_000); // the first PROS build here compiles vexsim's runtime too
  await page.locator(".controls .speed select").selectOption("0"); // (what's watched runs as fast as it can)
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  const cpu = sweeps.getByTestId("sweep-cpu");
  const workers = sweeps.getByTestId("sweep-workers");
  await expect(cpu).toHaveCount(0); // no chosen run has code to time
  await sweeps.getByTestId("sweep-name").fill("E2E: measured");
  await sweeps.getByTestId("sweep-editor").getByLabel(PLAIN, { exact: true }).check();
  await sweeps.getByTestId("vary-add").click();
  await sweeps.getByTestId("vary-key").fill("NOTHING");
  await sweeps.getByTestId("vary-values").fill("a, b");
  await sweeps.getByTestId("sweep-seeds").fill("1");
  await sweeps.getByTestId("sweep-seconds").fill("15");
  const usual = Number(await workers.getAttribute("placeholder"));
  await expect(cpu).toHaveValue("");
  await expect(sweeps.getByTestId("sweep-cpu-budget")).toHaveCount(0); // nothing's time is counted

  // measured, on half the processors, with the Brain as a session timed it, and limits of its own
  await cpu.selectOption("measure");
  await expect(workers).toHaveAttribute("placeholder", String(Math.max(1, Math.floor((usual + 1) / 2))));
  await expect(sweeps.getByTestId("sweep-cpu-factor")).toHaveAttribute("placeholder", "25");
  await sweeps.getByTestId("sweep-cpu-session").selectOption(SESSION);
  await expect(sweeps.getByTestId("sweep-cpu-factor")).toBeDisabled(); // (the session says)
  await sweeps.getByTestId("sweep-cpu-budget").fill("lots");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("The CPU budget must be a number, 0 or more.");
  await expect(sweeps.getByTestId("sweep-run")).toBeDisabled();
  await sweeps.getByTestId("sweep-cpu-budget").fill("55");
  await sweeps.getByTestId("sweep-cpu-epsilon").fill("0.2");
  await sweeps.getByTestId("sweep-cpu-control").fill("30");
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("1 run × 2 variations × 1 seed = 2 trials");
  await workers.fill("2");
  const measured = await runIt(page);
  expect(measured.asked).toMatchObject({ workers: 2, cpu: { mode: "measure", session: SESSION }, cpu_limits: { budget: 55, epsilon: 0.2, control_ms: 30 } });
  expect(measured.kept.cpu).toMatchObject({ mode: "measure", source: "V5 session", budget: 55, epsilon: 0.2, control_ms: 30 });

  // its table, as vexsim sweep prints it: each variation's Brain time, share, response and error
  const table = sweeps.getByTestId("cpu-budget");
  await expect(table).toContainText("Brain CPU · V5 session");
  await expect(table).toContainText("55% total budget · control response under 30 ms · within 0.2 in of the lowest p95.");
  const number = /^\d+\.\d+( \[\d+\.\d+,\s(\d+\.\d+|–)\])?$/;
  for (const [i, setting] of ["a", "b"].entries()) {
    await expect(table.locator("tbody tr").nth(i).locator("td")).toHaveText([`${PLAIN} / ${setting}`, number, number, number, /^\d+\.\d{3} in$/, /./]);
  }
  for (const pick of ["Pareto front", "cheapest near best", "best in budget"]) await expect(table.locator("tbody")).toContainText(pick);
  await expect(table).toContainText("Use spare CPU for localization particles"); // the advice
  for (const name of ["cpu_trials.csv", "cpu.json"]) await expect(sweeps.getByTestId("sweep-result").getByRole("link", { name, exact: true })).toHaveAttribute("download", name);

  // a trial watched is measured again: its costs are there to charge
  await expect(sweeps.locator("details.trials summary")).toContainText("it runs again exactly, with its seed and placement, its CPU time measured again");
  const first = await watchFirst(page);
  expect(first.command).toContain(` --cpu measure --cpu-session ${SESSION}`);
  expect(first.cpu_costs).toBe(true);

  // charged with them, as if a Brain were slower still
  await page.getByTestId("page-sweeps").click();
  await cpu.selectOption("charge");
  await expect(workers).toHaveAttribute("placeholder", String(usual)); // (nothing is timed)
  await expect(sweeps.getByTestId("sweep-count")).toHaveText("Pick the CPU costs to charge: a run that was measured, or a file of them.");
  const costs = `.vexsim/runs/${first.id}/cpu.json`;
  await sweeps.getByTestId("sweep-cpu-costs").selectOption(costs);
  await sweeps.getByTestId("sweep-cpu-factor").fill("100");
  await sweeps.getByTestId("sweep-name").fill("E2E: charged");
  await sweeps.getByTestId("vary-values").fill("a");
  const charged = await runIt(page);
  expect(charged.asked.cpu).toEqual({ mode: "charge", costs, factor: 100 });
  const [trial] = charged.kept.trials;
  expect(charged.kept.cpu).toMatchObject({ mode: "charge", factor: 100 });
  await expect(table).toContainText("Brain CPU · recorded • V5 session");
  expect(trial.mean_in).not.toBe(measured.kept.trials[0].mean_in); // (its loops came late: it went a little differently)

  // the trial on the field goes as it went: charged
  await expect(sweeps.locator("details.trials summary")).toContainText("it runs again exactly, with its seed and placement, charged the same CPU time");
  const again = await watchFirst(page);
  expect(again.command).toContain(` --cpu charge --cpu-costs ${costs} --cpu-factor 100`);
  expect(again.pose_error?.mean_in).toBeCloseTo(trial.mean_in, 2); // (a run's record has three decimals)
  expect(again.pose_error?.final_in).toBeCloseTo(trial.final_in, 2);
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("brain-cpu")).toContainText("Recorded costs were replayed at 100.00× host CPU");

  // another program's run in place of theirs: the costs picked are no use to it, and that's said
  await page.getByTestId("page-sweeps").click();
  await expect(sweeps.getByTestId("sweep-cpu-theirs")).toHaveCount(0);
  await sweeps.getByTestId("sweep-editor").getByLabel(PLAIN, { exact: true }).uncheck();
  await sweeps.getByTestId("sweep-editor").getByLabel("1239E six-bar on FBLib: Skills", { exact: true }).check();
  await expect(sweeps.getByTestId("sweep-cpu-theirs")).toHaveText("These are minimal_pros4's: no other program can be charged with them.");
});

test("says what a saved run asks of its CPU time itself, and whose code has none to count", async ({ page }) => {
  const saved = (await (await page.request.get("/api/configurations")).json()).configurations;
  const own = { ...saved.find((run: { name: string }) => run.name === PLAIN), name: OWN, cpu: { mode: "measure" } };
  expect((await page.request.put("/api/configurations", { data: { configurations: [...saved, own] } })).ok()).toBe(true);
  await page.reload();
  await newSweep(page);
  const sweeps = page.getByTestId("sweeps-page");
  const runs = sweeps.getByTestId("sweep-editor");
  const note = sweeps.getByTestId("sweep-cpu-note");
  const workers = sweeps.getByTestId("sweep-workers");
  const usual = Number(await workers.getAttribute("placeholder"));
  const half = String(Math.max(1, Math.floor((usual + 1) / 2)));
  await sweeps.getByTestId("sweep-name").fill("E2E: its own");
  await sweeps.getByTestId("sweep-seeds").fill("1");
  await runs.getByLabel(PLAIN, { exact: true }).check();
  await expect(note).toHaveCount(0);
  await runs.getByLabel(OWN, { exact: true }).check();
  await expect(sweeps.getByTestId("sweep-cpu")).toHaveValue("");
  await expect(sweeps.getByTestId("sweep-cpu").locator("option:checked")).toHaveText("As each saved run asks");
  await expect(note).toHaveText(`${OWN} is measured, as saved.`);
  await expect(workers).toHaveAttribute("placeholder", half);
  await expect(sweeps.getByTestId("sweep-cpu-budget")).toHaveValue("60"); // its time is counted, so the limits hold
  await runs.getByLabel("Tour (Python)").check();
  await expect(note).toHaveText(`${OWN} is measured, as saved. Only PROS programs' code is timed: Tour (Python) has none.`);
  // the sweep's own choice goes before it
  await sweeps.getByTestId("sweep-cpu").selectOption("charge");
  await expect(note).toHaveText(`This goes for every chosen run, in place of what ${OWN} was saved with. Only PROS programs' code is timed: Tour (Python) has none.`);
  await expect(workers).toHaveAttribute("placeholder", String(usual));
  // and so does counting nothing: no limits to hold, and no table
  await runs.getByLabel("Tour (Python)").uncheck();
  await sweeps.getByTestId("sweep-cpu").selectOption({ label: "Not counted: code takes no time" });
  await expect(note).toHaveText(`This goes for every chosen run, in place of what ${OWN} was saved with.`);
  await expect(sweeps.getByTestId("sweep-cpu-budget")).toHaveCount(0);
  await sweeps.getByTestId("sweep-seconds").fill("2");
  await sweeps.getByTestId("sweep-workers").fill("1");
  const { asked, kept } = await runIt(page);
  expect(asked).toMatchObject({ cpu: "off", cpu_limits: null });
  expect(kept.trials.map((trial: { run: string; spec: { cpu?: unknown } }) => [trial.run, trial.spec.cpu ?? null])).toEqual([[PLAIN, null], [OWN, null]]); // prettier-ignore
  expect(kept.cpu).toBeUndefined();
  await expect(page.getByTestId("cpu-budget")).toHaveCount(0);
});

test("gives saved runs whose time was counted in different ways a table each", async ({ page }) => {
  const id = "20261201-120006-eeee";
  const result = troubledResult("Two ways");
  const measured = result.cpu!;
  const charged = { ...measured, mode: "charge", source: "recorded • uncalibrated estimate (PLAN.md)", factor: 50, band: [50, 50], points: [{ ...measured.points[0], run: "Charged", brain_low_ms: 0.31, brain_high_ms: 0.31 }] };
  keepResult(id, { ...result, cpu: { ...measured, others: [charged] } });
  try {
    await page.getByTestId("page-sweeps").click();
    await page.getByTestId("result").filter({ hasText: "Two ways" }).click();
    const budget = page.getByTestId("cpu-budget");
    await expect(budget.getByRole("heading")).toHaveText(["Brain CPU · uncalibrated estimate (PLAN.md)", "Brain CPU · recorded • uncalibrated estimate (PLAN.md)"]);
    await expect(budget.locator("table")).toHaveCount(2);
    await expect(budget).toContainText("In brackets: for a Brain 15 and 35 times slower than this computer, in place of 25.");
    await expect(budget).toContainText("Times are for a Brain 50 times slower than this computer.");
    await expect(budget.locator("table").nth(1).locator("tbody tr")).toContainText(["Charged / plain0.310"]);
    await expect(budget.getByText(measured.advice)).toHaveCount(1);
  } finally {
    dropResults(id);
  }
});

test("says what a trial of an older charged sweep doesn't have on the field", async ({ page }) => {
  const id = "20261201-120005-dddd";
  const result = troubledResult("Charged long ago");
  keepResult(id, { ...result, cpu: { ...result.cpu!, mode: "charge", source: "recorded • uncalibrated estimate (PLAN.md)" } });
  try {
    await page.getByTestId("page-sweeps").click();
    await page.getByTestId("result").filter({ hasText: "Charged long ago" }).click();
    await expect(page.locator("details.trials summary")).toContainText("it runs again with its seed and placement, but not the CPU time it was charged: this result is from before its trials kept that");
    // a variation with a seed that gave no result isn't compared with the others
    await expect(page.getByTestId("cpu-budget").locator("tbody tr").nth(1)).toContainText("not compared: 1 of its 2 seeds gave a result");
  } finally {
    dropResults(id);
  }
});
