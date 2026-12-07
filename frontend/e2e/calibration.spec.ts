import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// Phase 27.4: calibration all in the app. vexsim's logger added to the competition code from
// the Autonomous check tab, as `vexsim logger add` adds it; the check's routine, environment and
// workers; any parameter in the quick fit; the session's plan alone, its files, and the program
// written over another's main.cpp when asked.

const HERE = "calibration-27-e2e"; // in the repository, made by the tests and taken away after
const AUTON = `${HERE}/auton`; // a PROS project with no logger yet
const ROBOT = "examples/robots/1239e_2026-27.yaml";
const FIELD = "examples/fields/1239e_2026-27.yaml";
const MINUTE = 60_000;

let problems: string[] = []; // the page's errors, which fail the test

function write(path: string, text: string): void {
  const file = join("..", path);
  mkdirSync(join(file, ".."), { recursive: true });
  writeFileSync(file, text);
}

test.beforeAll(() => {
  rmSync(join("..", HERE), { recursive: true, force: true });
  write(`${AUTON}/project.pros`, "{}\n");
  write(`${AUTON}/src/main.cpp`, '#include "main.h"\n\nvoid autonomous() {}\n');
  write(`${HERE}/team/src/main.cpp`, "void opcontrol() { drive(); }\n"); // another program's
  // a session with a run (its log isn't there: enough to start a fit)
  const run = "{file: vexsim_0001_device_check.csv, test: device_check, run: 1, name: device check, started_ms: 0, ended: finished, quality: good, use: true}";
  write(`${HERE}/session/session.yaml`, `robot: 1239E\nfield: null\nruns:\n- ${run}\n`);
});
test.afterAll(() => rmSync(join("..", HERE), { recursive: true, force: true }));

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

/** The newest job of a kind the server has, as `GET /api/jobs` lists it. */
async function newest(page: Page, kind: string): Promise<{ params: Record<string, unknown>; state: string }> {
  const jobs = (await (await page.request.get("/api/jobs")).json()) as { kind: string; params: Record<string, unknown>; state: string }[];
  return jobs.filter((j) => j.kind === kind).at(-1)!;
}

async function autonCheck(page: Page): Promise<void> {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-check").click();
}

test("adds vexsim's logger to the competition code, and says what its main.cpp adds", async ({ page }) => {
  await autonCheck(page);
  await page.getByTestId("check-program").selectOption(AUTON);
  const logger = page.getByTestId("logger");
  await expect(logger.getByTestId("logger-says")).toHaveText("⚠ vexsim's logger isn't in auton yet: add it, then log from src/main.cpp as below.");
  await expect(logger.getByTestId("logger-files").locator("li")).toHaveText([`${AUTON}/include/vexsim_log.hpp new`, `${AUTON}/src/vexsim_log.cpp new`]);
  await expect(logger.getByTestId("logger-main")).toContainText('vexsim_log::start("my routine");');

  await logger.getByTestId("logger-add").click();
  await expect(logger.getByTestId("logger-wrote")).toHaveText("Added: include/vexsim_log.hpp (new), src/vexsim_log.cpp (new).");
  await expect(logger.getByTestId("logger-files").locator(".badge")).toHaveText(["already there", "already there"]);
  await expect(logger.getByTestId("logger-add")).toBeDisabled();
  expect(readFileSync(join("..", AUTON, "src", "vexsim_log.cpp"), "utf-8")).toBe(readFileSync("../vexsim/bridge/cpp/logger/src/vexsim_log.cpp", "utf-8"));
  // the code doesn't start a log yet: it says so, until it does
  await expect(logger.getByTestId("logger-says")).toContainText("its code never starts a log");
  write(`${AUTON}/src/main.cpp`, '#include "vexsim_log.hpp"\n\nvoid autonomous() { vexsim_log::start("Left 40"); }\n');
  await page.getByTestId("check-program").selectOption(`examples/pros_projects/1239e_2026-27`);
  await expect(logger.getByTestId("logger-says")).toHaveText("vexsim's logger is in 1239e_2026-27, and its code starts a log.");
  await expect(logger.getByTestId("logger-main")).toContainText("lemlib::Pose p = chassis.getPose();"); // a LemLib project's
  await page.getByTestId("check-program").selectOption(AUTON);
  await expect(logger.getByTestId("logger-says")).toHaveText("vexsim's logger is in auton, and its code starts a log.");
  expect(existsSync(join("..", AUTON, "include", "vexsim_log.hpp"))).toBe(true);
});

test("checks the routine picked, with the program's environment", async ({ page }) => {
  await autonCheck(page);
  await page.getByTestId("check-robot").selectOption("examples/robots/1239e_2026-27.yaml");
  await page.getByTestId("check-field").selectOption("examples/fields/1239e_2026-27.yaml");
  await page.getByTestId("check-program").selectOption("examples/pros_projects/1239e_2026-27");
  const routine = page.getByTestId("check-routine");
  await expect(routine.locator("option").first()).toHaveText("As the logs name it");
  await expect(routine.locator("option", { hasText: "left40()" })).toHaveCount(1);
  await routine.selectOption("left40");
  const env = page.getByTestId("check-env");
  await env.fill("VEXSIM_TRACKING");
  await page.getByTestId("check-runs").getByText("examples/logs/full_omni_routine.csv").click();
  await page.getByTestId("check-end").fill("front-left: 27 from +x, 56.75 from +y; back-right: 19.5 from +x, 39.5 from +y");
  await page.getByTestId("check-run").click();
  const runs = page.getByTestId("check-runs");
  await expect(runs.getByTestId("page-problem")).toContainText('environment lines are KEY=VALUE, not "VEXSIM_TRACKING"');
  await env.fill("VEXSIM_TRACKING=odom");
  await page.getByTestId("check-workers").fill("1");
  await page.getByTestId("check-run").click();
  await expect(runs.getByTestId("job")).toBeVisible();
  await expect(runs.getByTestId("page-problem")).toHaveCount(0);
  const jobs = await (await page.request.get("/api/jobs")).json();
  const check = jobs.filter((j: { kind: string }) => j.kind === "calibration_check").at(-1);
  expect(check.params.routine).toBe("left40");
  expect(check.params.env).toEqual({ VEXSIM_TRACKING: "odom" });
  expect(check.params.workers).toBe(1);
  // a project with no routines says so: the check runs one of them
  await page.getByTestId("check-program").selectOption("examples/pros_projects/calibration");
  await expect(page.getByTestId("check-no-routines")).toContainText("calibration has no include/custom/auton.hpp");
  await expect(routine).toHaveValue("");
});

test("fits any of the simulator's parameters in the quick fit, not only the wheels'", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-quick").click();
  await page.getByTestId("calibrate-robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("calibrate-log").selectOption("examples/logs/full_omni_routine.csv");
  const other = page.getByTestId("fit-other");
  await expect(other.locator("optgroup")).not.toHaveCount(0);
  await expect(other.locator('optgroup[label="motor"] option').first()).toHaveText("motor.reference_voltage_v (12.8)");
  await other.selectOption("motor.free_current_a");
  await expect(other).toHaveValue(""); // ready for another
  const added = page.getByTestId("fit-added");
  await expect(added).toHaveText(["motor.free_current_a 0.15"]);
  await expect(other.locator('option[value="motor.free_current_a"]')).toHaveCount(0); // (added already)
  await other.selectOption("wheel.traction.mu");
  await added.filter({ hasText: "wheel.traction.mu" }).getByRole("checkbox").uncheck(); // not fitted after all
  await expect(added).toHaveCount(2);
  const fit = page.getByTestId("fit");
  await fit.getByLabel(/longitudinal_mu/).uncheck();
  await fit.getByLabel(/rolling_resistance/).uncheck();
  await page.getByTestId("calibrate-workers").fill("3");
  await page.getByTestId("calibrate-run").click();
  await expect(fit.getByTestId("job")).toBeVisible();
  const job = await newest(page, "calibrate");
  expect(job.params.fit).toEqual(["wheel.omni.lateral_mu", "motor.free_current_a"]);
  expect(job.params.workers).toBe(3);
});

test("plans the session alone, then writes its program over another's main.cpp when asked", async ({ page }) => {
  test.setTimeout(8 * MINUTE);
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-field").selectOption(FIELD);
  await page.getByTestId("program-folder").fill(`${HERE}/team`);
  await page.getByTestId("program-workers").fill("2");

  // the plan alone: each test's spot, with its room to spare, and the plan's files
  await page.getByTestId("program-plan").click();
  const rows = page.getByTestId("plan-tests").locator("tbody tr");
  await expect(rows).toHaveCount(10, { timeout: 3 * MINUTE });
  expect((await newest(page, "calibration_plan")).params.workers).toBe(2);
  await expect(page.getByTestId("plan-tests").locator("thead")).toContainText("Room to spare");
  await expect(rows.filter({ hasText: "Straight" })).toContainText(/\d+\.\d in/);
  const downloading = page.waitForEvent("download");
  await page.getByTestId("plan-files").getByRole("link", { name: "plan.txt" }).click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("plan.txt");
  expect(readFileSync((await download.path())!, "utf-8")).toContain("Room to spare: ");
  await expect(page.getByTestId("plan-files").getByRole("link")).toHaveText(["plan.txt", "plan.yaml"]);
  await expect(page.getByTestId("program-wrote")).toContainText("What it wrote");
  expect(existsSync(join("..", HERE, "team", "plan", "plan.yaml"))).toBe(true);

  // the program: not over another program's main.cpp, unless asked, and asked again
  await page.getByTestId("program-write").click();
  const card = page.getByTestId("session-program");
  await expect(card.getByTestId("job-error")).toContainText(`${HERE}/team/src/main.cpp isn't the calibration program's`, { timeout: MINUTE });
  await expect(card.getByTestId("job-error")).toContainText("or tick Write over its src/main.cpp to write over it");
  await page.getByTestId("program-force").getByRole("checkbox").check();
  await page.getByTestId("program-write").click();
  await expect(page.getByTestId("program-confirm")).toContainText(`Write the calibration program over ${HERE}/team/src/main.cpp? The code in it now is lost.`);
  await page.getByTestId("program-confirm-write").click();
  await expect(page.getByTestId("program-steps")).toBeVisible({ timeout: 3 * MINUTE });
  const wrote = page.getByTestId("program-wrote");
  await wrote.locator("summary").click();
  await expect(wrote.locator("li", { hasText: "src/main.cpp" })).toHaveText(`${HERE}/team/src/main.cpp updated`);
  await expect(page.getByTestId("program-plan")).toBeDisabled(); // its plan is the program's now
  expect(readFileSync(join("..", HERE, "team", "src", "main.cpp"), "utf-8")).toContain("vexsim's calibration program");
});

test("fits a session with the workers asked for", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/session`);
  await expect(page.getByTestId("session-run")).toHaveCount(1);
  await page.getByTestId("session-fit-workers").fill("2");
  await page.getByTestId("session-fit-run").click();
  await expect.poll(async () => (await newest(page, "calibration_fit"))?.params.workers).toBe(2);
});
