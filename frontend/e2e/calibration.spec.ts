import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// Phase 27.4: calibration all in the app. vexsim's logger added to the competition code from
// the Autonomous check tab, as `vexsim logger add` adds it.

const HERE = "calibration-27-e2e"; // in the repository, made by the tests and taken away after
const AUTON = `${HERE}/auton`; // a PROS project with no logger yet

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
  await page.getByTestId("check-run").click();
  await expect(runs.getByTestId("job")).toBeVisible();
  await expect(runs.getByTestId("page-problem")).toHaveCount(0);
  const jobs = await (await page.request.get("/api/jobs")).json();
  const check = jobs.filter((j: { kind: string }) => j.kind === "calibration_check").at(-1);
  expect(check.params.routine).toBe("left40");
  expect(check.params.env).toEqual({ VEXSIM_TRACKING: "odom" });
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
  await page.getByTestId("calibrate-run").click();
  await expect(fit.getByTestId("job")).toBeVisible();
  const jobs = await (await page.request.get("/api/jobs")).json();
  const job = jobs.filter((j: { kind: string }) => j.kind === "calibrate").at(-1);
  expect(job.params.fit).toEqual(["wheel.omni.lateral_mu", "motor.free_current_a"]);
});
