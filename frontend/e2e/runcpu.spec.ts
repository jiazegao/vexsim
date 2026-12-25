import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { removeFolder, writeWorkspaceFile } from "./fixtures";

// The time a program's code takes on a Brain, and how hot its motors start (vexsim run --cpu and
// --motor-temp), in the run bar: a run measured, its costs charged to another from its Files or
// from the bar, a file of costs from the folder; what the run then says of its heat; and what the
// Motions tab says the robot touched.

const HERE = "runcpu-e2e";
const ROBOT = "examples/robots/full_omni_6m.yaml";
const PROJECT = "examples/pros_projects/minimal_pros4";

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

test.beforeAll(() => removeFolder(HERE));
test.afterAll(() => removeFolder(HERE));

interface Kept {
  id: string;
  command: string;
  cpu_costs: boolean;
}
const newestRun = async (page: Page): Promise<Kept | undefined> => (await (await page.request.get("/api/runs")).json())[0];

/** Run what the bar has, to its end and its recording on the field: the run's record. */
async function runIt(page: Page): Promise<Kept> {
  const before = (await newestRun(page))?.id;
  await page.getByTestId("run").click();
  await expect.poll(async () => (await newestRun(page))?.id !== before, { timeout: 120_000 }).toBe(true);
  await expect(page.getByTestId("timeline")).toBeVisible();
  return (await newestRun(page))!;
}

test("measures a run's CPU time, and charges it to another; its motors start as hot as asked", async ({ page }) => {
  test.setTimeout(180_000); // the first PROS build here compiles vexsim's runtime too
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("field-select").selectOption("examples/fields/v5rc_override.yaml");
  await page.getByTestId("program").selectOption(PROJECT);
  await page.locator(".controls .speed select").selectOption("0");
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("motor-temp").fill("60");
  const cpu = page.getByTestId("cpu");
  await expect(cpu).toHaveValue("");
  await cpu.selectOption("measure");
  await expect(page.getByTestId("cpu-session")).toHaveValue(""); // no session timed the Brain: it's assumed
  await expect(page.getByTestId("cpu-factor")).toHaveAttribute("placeholder", "25");
  await page.getByTestId("cpu-factor").fill("none");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("How many times slower a Brain is must be a number more than 0");
  await page.getByTestId("cpu-factor").fill("30");
  const measured = await runIt(page);
  expect(measured.command).toContain(" --motor-temp 60 --cpu measure --cpu-factor 30");
  expect(measured.cpu_costs).toBe(true);
  const facts = page.getByTestId("run-facts");
  await expect(facts).toContainText(/Its motors' heat held one or more back for \d+\.\d s\./);
  await expect(facts).toContainText("Sensor preset: default (legacy); motors at the start: 60 °C.");
  await expect(facts).toContainText(/Assuming motor\.zero_voltage: [^;]* \(not measured on a robot\)\./);
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("brain-cpu")).toContainText("Estimated Brain times use 30.00× host CPU.");
  // the autonomous period: how it ended, and what the robot touched
  await expect(page.getByTestId("period-autonomous")).toContainText(/^autonomous took .* the nearest wall .*; it touched center goal(, .+)?$/);

  // what it leaves to save, as the command's options write them: its telemetry (--record), the
  // field as it is (--screenshot), and its costs (--cpu-out), among its files
  await expect(page.getByTestId("run-csv")).toHaveAttribute("download", "telemetry.csv");
  const saves = async (testid: string): Promise<string> => {
    const downloading = page.waitForEvent("download");
    await page.getByTestId(testid).click();
    return (await downloading).suggestedFilename();
  };
  expect(await saves("save-picture")).toMatch(/\.png$/);
  await page.getByTestId("run-files").click();
  const menu = page.getByRole("menu", { name: /^The files of/ });
  await expect(menu).toContainText("CPU costs of minimal_pros4");
  expect(await saves("download-cpu.json")).toBe("cpu.json");
  await page.getByTestId("run-files").click();

  // the same run again, charged with them
  await menu.getByTestId("charge-cpu.json").click();
  await expect(cpu).toHaveValue("charge");
  const costs = `.vexsim/runs/${measured.id}/cpu.json`;
  await expect(page.getByTestId("cpu-costs")).toHaveValue(costs);
  await expect(page.getByTestId("motor-temp")).toHaveValue("60");
  await page.getByTestId("cpu-factor").fill("50");
  const charged = await runIt(page);
  expect(charged.command).toContain(` --motor-temp 60 --cpu charge --cpu-costs ${costs} --cpu-factor 50`);
  expect(charged.cpu_costs).toBe(false); // (its costs are the other's)
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("brain-cpu")).toContainText("Recorded costs were replayed at 50.00× host CPU");
  // played back as fast as asked: four times
  const at = async () => Number(await page.getByTestId("playhead-time").getAttribute("data-t"));
  await page.getByTestId("playback-speed").selectOption("4");
  await page.getByRole("button", { name: "To start" }).click();
  const began = Date.now();
  await page.getByRole("button", { name: "Play", exact: true }).click();
  await expect.poll(at).toBeGreaterThan(12);
  expect(Date.now() - began).toBeLessThan(10_000); // (12 s of it takes 3 s, and 12 at the usual speed)

  // measured runs of this program are picked from the list; with none picked, the bar says what to do
  await page.getByTestId("cpu-costs").selectOption("");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("Pick the CPU costs to charge");
  await expect(page.getByTestId("cpu-costs").locator("optgroup[label='Measured runs'] option").first()).toHaveAttribute("value", costs);
  // another project's code is charged with none of them; a Python program's isn't timed at all
  await page.getByTestId("cpu-costs").selectOption(costs);
  await page.getByTestId("program").selectOption("examples/pros_projects/1239e_six_bar_fblib");
  await expect(cpu).toHaveValue("");
  await page.getByTestId("program").selectOption("examples/programs/tour.py");
  await expect(cpu).toHaveCount(0);
});

test("charges the run with a file of costs from the folder", async ({ page }) => {
  const profile = {
    mode: "measure", source: "uncalibrated estimate (PLAN.md)", factor: 25, band: [15, 35], ratios: {}, host_kernels_us: { trig: 1 }, duration_s: 1, tasks: [], total_pct: 1,
    made_from: { program: "minimal_pros4", build: "0", robot: "r", mode: "autonomous", settings: {} }, costs: [{ name: "control", loop: 1, slices: [[100]] }],
  }; // prettier-ignore
  writeWorkspaceFile(`${HERE}/cpu.json`, JSON.stringify(profile, null, 1));
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption(PROJECT);
  const item = page.getByTestId(`item-${HERE}/cpu.json`);
  await expect(item).toContainText("CPU costs of minimal_pros4");
  await item.click();
  await expect(item).toHaveClass(/\bselected\b/);
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("cpu")).toHaveValue("charge");
  await expect(page.getByTestId("cpu-costs")).toHaveValue(`${HERE}/cpu.json`);
  await expect(page.getByTestId("cpu-costs").locator("option:checked")).toHaveText(`${HERE}/cpu.json (CPU costs of minimal_pros4)`);
  await page.getByTestId("cpu").selectOption(""); // and not, after all
  await expect(item).not.toHaveClass(/\bselected\b/);
});
