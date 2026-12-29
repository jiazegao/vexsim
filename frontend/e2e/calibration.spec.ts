import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, type Request, type Route, test } from "@playwright/test";
import { RESULTS, TOKEN } from "../playwright.config";
import { makeTeam, stopJobs, type Team } from "./fixtures";

// Phase 27.4: calibration all in the app. vexsim's logger added to the competition code from
// the Autonomous check tab, as `vexsim logger add` adds it; the check's routine, environment and
// workers; any parameter in the quick fit; the session's plan alone, its files, and the program
// written over another's main.cpp when asked; logs from the card and from a recorded run; the
// check's and the session's reports.

const HERE = "calibration-27-e2e"; // in the repository, made by the tests and taken away after
const AUTON = `${HERE}/auton`; // a PROS project with no logger yet
const ROBOT = "examples/robots/1239e_six_bar_cad.yaml"; // team 1239E's six-bar, as its CAD has it
// the field cleared, as a session wants it (on the game's, its goals leave no room for the push)
const FIELD = "examples/fields/v5rc_empty.yaml";
// where the team's Left 40 leaves its robot (e2e/fixtures.ts), about (33.3, 1.1) facing -x: tape marks
// at two corners of its 15 x 14 in
const LEFT_40_END = "front-left: 44.75 from +x, 75.75 from +y; back-right: 29.25 from +x, 62.5 from +y";
const MINUTE = 60_000;

let problems: string[] = []; // the page's errors, which fail the test
// A team's competition code on LemLib with vexsim's logger (e2e/fixtures.ts): its robot, its
// field, its routines left40() and right30(), and its route, in HERE/lemlib
let team: Team;

function write(path: string, text: string): void {
  const file = join("..", path);
  mkdirSync(join(file, ".."), { recursive: true });
  writeFileSync(file, text);
}

test.beforeAll(() => {
  rmSync(join("..", HERE), { recursive: true, force: true });
  team = makeTeam(`${HERE}/lemlib`);
  write(`${AUTON}/project.pros`, "{}\n");
  write(`${AUTON}/src/main.cpp`, '#include "main.h"\n\nvoid autonomous() {}\n');
  write(`${HERE}/team/src/main.cpp`, "void opcontrol() { drive(); }\n"); // another program's
  write(`${HERE}/competition/src/main.cpp`, "void opcontrol() { drive(); }\n"); // ...with code of its own
  write(`${HERE}/competition/src/autons.cpp`, "void left40() {}\n");
  write(`${HERE}/written/src/main.cpp`, "// vexsim's calibration program\n"); // ...and one with the program already
  // a session with a run (its log isn't there: enough to start a fit)
  const run = "{file: vexsim_0001_device_check.csv, test: device_check, run: 1, name: device check, started_ms: 0, ended: finished, quality: good, use: true}";
  write(`${HERE}/session/session.yaml`, `robot: 1239E\nfield: null\nruns:\n- ${run}\n`);
  // ...fitted at a terminal (vexsim calibrate ROBOT SESSION): its report, as the command writes it
  const report = { robot: "1239E", robot_file: ROBOT, config_digest: "", fitted: "2026-11-07", session: "session", steps: [], held_out: null, drive: null, drive_section: null };
  write(`${HERE}/session/report/report.json`, JSON.stringify({ ...report, changes: [], warnings: [], plots: [] }));
  write(`${HERE}/session/report/report.md`, "# Calibration of 1239E\n");
  write(`${HERE}/session/report/changes.yaml`, "changes: {}\n");
  // ...and one whose fit found the drive's model (a two-sided drive): the line a route takes
  const straight = "{file: vexsim_0002_straight.csv, test: straight, run: 1, name: straight, started_ms: 0, ended: finished, quality: good, use: true}";
  write(`${HERE}/drive_session/session.yaml`, `robot: 1239E\nfield: null\nruns:\n- ${run}\n- ${straight}\n`);
  const drive = {
    drive: "kS 1.200 V, kV 0.1100 V per in/s, kA 0.0200 V per in/s^2, kT 0.000 V (fits 1548 samples, R² 0.998); top speed 63.6 in/s. Held-out one-step velocity RMSE 0.412 in/s. Standard errors kS 0.031, kV 0.0006",
    drive_section: "drive: {kS: 1.2, kV: 0.11, kA: 0.02}",
    drive_cpp: ".maxLateralAccel = 12.9f, .driveModel = {.kS = 1.2f},",
  };
  const value = { before: 0.1, after: 0.16, uncertainty: 0.008, tolerance: 0.0128, pinned: true, why_not: "" };
  const step = { name: "Free spin: the motors", runs: ["vexsim_0001_free_spin.csv"], skipped: "", values: [{ key: "battery.internal_resistance_ohm", ...value, note: "voltage vs current" }], rms: [], notes: [], warnings: [] };
  write(`${HERE}/drive_session/report/report.json`, JSON.stringify({ ...report, session: "drive_session", steps: [step], ...drive, changes: [], warnings: [], plots: [] }));
  // its driving run's log, for a quick fit to take
  write(`${HERE}/drive_session/runs/vexsim_0002_straight.csv`, "# vexsim-log: 2\n# program: vexsim calibration\n# test: straight\n# ended: finished\ntime_ms,m7_rpm\n0,0\n10,0\n");
  // a plan with no room for the stop comparison's lane, nor for a distance sweep
  const missing = [{ key: "stops", title: "Stop comparison (6 runs)", blocked_by: ["center_goal"] }]; // (as plans were written before they said why)
  const sweeps = { key: "sweep_1", title: "Distance sweeps, a slow turn each way", why: "No room to turn in place.", blocked_by: ["center_goal"], without: "Without one the session can't calibrate the distance sensors." };
  write(`${HERE}/no-lane/plan/plan.json`, JSON.stringify({ robot: "1239E", field: "V5RC field", margin_in: 6, session: [{ number: 1, key: "device_check", title: "Device check", kind: "on_hand" }], optional: [], missing: [sweeps], optional_missing: missing }));
  write(`${HERE}/drive_session/report/report.md`, "# Calibration of 1239E\n");
  write(`${HERE}/drive_session/report/changes.yaml`, "changes: {}\n");
});
test.afterAll(async ({ playwright }) => {
  await stopJobs(playwright); // (a check still running, say)
  rmSync(join("..", HERE), { recursive: true, force: true, maxRetries: 10, retryDelay: 200 });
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

  // (read again as the window gets the focus back, just before it's added: that answer, coming
  // after, says it isn't there)
  let release = () => {};
  const held = new Promise<void>((resolve) => (release = resolve));
  const looked = new Promise<void>((resolve) => {
    page.route("**/api/logger?*", async (route) => {
      const answer = await route.fetch();
      resolve();
      await held;
      await route.fulfill({ response: answer });
    });
  });
  await expect(async () => {
    await page.evaluate(() => window.dispatchEvent(new Event("focus")));
    await Promise.race([looked, new Promise((_, reject) => setTimeout(() => reject(new Error("not read again yet")), 1500))]);
  }).toPass({ timeout: 30_000 });
  await logger.getByTestId("logger-add").click();
  await expect(logger.getByTestId("logger-wrote")).toHaveText("Added: include/vexsim_log.hpp (new), src/vexsim_log.cpp (new).");
  const late = page.waitForResponse("**/api/logger?*");
  release();
  await late;
  await page.waitForTimeout(300); // as long as the page takes to show it
  await page.unroute("**/api/logger?*");
  await expect(logger.getByTestId("logger-files").locator(".badge")).toHaveText(["already there", "already there"]);
  await expect(logger.getByTestId("logger-add")).toBeDisabled();
  // A Windows checkout can have CRLF while the logger writer emits LF.
  const source = (path: string) => readFileSync(path, "utf-8").replace(/\r\n/g, "\n");
  expect(source(join("..", AUTON, "src", "vexsim_log.cpp"))).toBe(source("../vexsim/bridge/cpp/logger/src/vexsim_log.cpp"));
  // the code doesn't start a log yet: it says so, until it does (read again when the window gets
  // the focus back from the editor it was changed in)
  await expect(logger.getByTestId("logger-says")).toContainText("its code never starts a log");
  write(`${AUTON}/src/main.cpp`, '#include "vexsim_log.hpp"\n\nvoid autonomous() { vexsim_log::start("Left 40"); }\n');
  await expect(async () => {
    await page.evaluate(() => window.dispatchEvent(new Event("focus")));
    await expect(logger.getByTestId("logger-says")).toHaveText("vexsim's logger is in auton, and its code starts a log.", { timeout: 2000 });
  }).toPass({ timeout: 30_000 });
  await expect(logger.getByTestId("logger-wrote")).toBeVisible(); // (what adding it wrote, still)
  await page.getByTestId("check-program").selectOption(team.project);
  await expect(logger.getByTestId("logger-says")).toHaveText("vexsim's logger is in team, and its code starts a log.");
  await expect(logger.getByTestId("logger-main")).toContainText("lemlib::Pose p = chassis.getPose();"); // a LemLib project's
  expect(existsSync(join("..", AUTON, "include", "vexsim_log.hpp"))).toBe(true);
});

test("checks the routine picked, with the program's environment", async ({ page }) => {
  await autonCheck(page);
  await page.getByTestId("check-robot").selectOption(team.robot);
  await page.getByTestId("check-field").selectOption(team.field);
  await page.getByTestId("check-program").selectOption(team.project);
  const routine = page.getByTestId("check-routine");
  await expect(routine.locator("option").first()).toHaveText("As the logs name it");
  await expect(routine.locator("option", { hasText: "left40()" })).toHaveCount(1);
  await routine.selectOption("left40");
  const env = page.getByTestId("check-env");
  await env.fill("VEXSIM_TRACKING");
  await page.getByTestId("check-runs").getByText("examples/logs/full_omni_routine.csv").click();
  await page.getByTestId("check-end").fill(LEFT_40_END);
  await page.getByTestId("check-run").click();
  const runs = page.getByTestId("check-runs");
  await expect(runs.getByTestId("page-problem")).toContainText('environment lines are KEY=VALUE, not "VEXSIM_TRACKING"');
  await env.fill("VEXSIM_TRACKING=odom");
  await page.getByTestId("check-workers").fill("1");
  // more seeds than a check takes are refused, not swapped for the usual three
  await page.getByTestId("check-seeds").fill("15");
  await page.getByTestId("check-run").click();
  await expect(runs.getByTestId("page-problem")).toContainText("less than or equal to 10");
  problems = problems.filter((problem) => !/^Failed to load resource: .* 422 /.test(problem)); // (as the page logs the refusal)
  await page.getByTestId("check-seeds").fill("1");
  await page.getByTestId("mark-distance").fill("5.5"); // (this check's: not saved as the team's)
  await page.getByTestId("mark-heading").fill("7");
  await page.getByTestId("check-run").click();
  await expect(runs.getByTestId("job")).toBeVisible();
  await expect(runs.getByTestId("page-problem")).toHaveCount(0);
  const jobs = await (await page.request.get("/api/jobs")).json();
  const check = jobs.filter((j: { kind: string }) => j.kind === "calibration_check").at(-1);
  expect(check.params.routine).toBe("left40");
  expect(check.params.env).toEqual({ VEXSIM_TRACKING: "odom" });
  expect(check.params).toMatchObject({ workers: 1, seeds: 1, max_distance_in: 5.5, max_heading_deg: 7 });
  // a project with no routines says so: the check runs one of them
  await page.getByTestId("check-program").selectOption("examples/pros_projects/calibration");
  await expect(page.getByTestId("check-no-routines")).toContainText("calibration has no include/custom/auton.hpp");
  await expect(routine).toHaveValue("");
  // a routine declared in the editor meanwhile is there once the folder is read again
  const read = page.waitForResponse((r) => r.url().includes(`/api/routines?project=${encodeURIComponent(AUTON)}`));
  await page.getByTestId("check-program").selectOption(AUTON);
  await read; // (none yet)
  await expect(page.getByTestId("check-no-routines")).toContainText("auton has no include/custom/auton.hpp");
  write(`${AUTON}/include/custom/auton.hpp`, "void right20();\n");
  await expect(async () => {
    await page.evaluate(() => window.dispatchEvent(new Event("focus")));
    await expect(routine.locator("option", { hasText: "right20()" })).toHaveCount(1, { timeout: 2000 });
  }).toPass({ timeout: 30_000 });
  await expect(page.getByTestId("check-no-routines")).toHaveCount(0);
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
  await expect(other.locator('option[value="wheel.traction.mu"]')).toHaveCount(0); // (no traction wheels: it changes nothing)
  await other.selectOption("chassis.wheel_stiffness_n_per_m");
  await added.filter({ hasText: "chassis.wheel_stiffness_n_per_m" }).getByRole("checkbox").uncheck(); // not fitted after all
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

  // the plan alone: each test's spot, with its room to spare, and the plan's files. More room than
  // there can be is refused, not taken for less
  await page.getByTestId("program-margin").fill("30");
  await page.getByTestId("program-plan").click();
  await expect(page.getByTestId("session-program").getByTestId("page-problem")).toContainText("less than or equal to 24");
  problems = problems.filter((problem) => !/^Failed to load resource: .* 422 /.test(problem)); // (as the page logs the refusal)
  await page.getByTestId("program-margin").fill("5");
  await page.getByTestId("program-plan").click();
  const rows = page.getByTestId("plan-tests").locator("tbody tr");
  await expect(rows).toHaveCount(12, { timeout: 3 * MINUTE }); // its tracking wheel's slow spin among them
  // the stop comparison has a spot too, on its number in the menu, and isn't one to practice
  await expect(rows.last()).toContainText(/^15Stop comparison \(6 runs\) \(optional\)6/);
  await expect(rows.last()).toContainText(/\d+\.\d in/);
  expect((await newest(page, "calibration_plan")).params).toMatchObject({ workers: 2, margin: 5 });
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

test("doesn't offer to write over a project with code of its own", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-field").selectOption(FIELD);
  await page.getByTestId("program-folder").fill(`${HERE}/competition`);
  await page.getByTestId("program-write").click();
  const card = page.getByTestId("session-program");
  await expect(card.getByTestId("job-error")).toContainText(`${HERE}/competition has code of its own (src/autons.cpp)`, { timeout: MINUTE });
  await expect(page.getByTestId("program-force")).toHaveCount(0); // (writing over main.cpp wouldn't do)
});

test("fits a session with the workers asked for, and its report downloads", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/session`);
  await expect(page.getByTestId("session-run")).toHaveCount(1);
  // its report: report.md and changes.yaml, to keep
  const files = page.getByTestId("session-report-files");
  await expect(files.getByRole("link")).toHaveText(["report.md", "changes.yaml"]);
  const downloading = page.waitForEvent("download");
  await files.getByRole("link", { name: "report.md" }).click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("report.md");
  expect(readFileSync((await download.path())!, "utf-8")).toBe("# Calibration of 1239E\n");

  await page.getByTestId("session-fit-workers").fill("2");
  await page.getByTestId("session-fit-run").click();
  await expect.poll(async () => (await newest(page, "calibration_fit"))?.params.workers).toBe(2);
});

test("New session names one of its own where today has a session, and puts its name in hand", async ({ page }) => {
  const [y, m, d] = [new Date().getFullYear(), new Date().getMonth() + 1, new Date().getDate()].map((n) => String(n).padStart(2, "0"));
  const today = `calibration/${y}-${m}-${d}`;
  let there: string[] = []; // the sessions the folder has, as the page is told (nothing is written there)
  await page.route("**/api/workspace*", async (route) => {
    const response = await route.fetch();
    const found = (await response.json()) as { items?: { kind: string; path: string }[] };
    if (!found.items) return route.fulfill({ response });
    const items = found.items.filter((item) => !item.path.startsWith(today));
    const made = there.map((path) => ({ kind: "calsession", path, name: path, detail: "1 run", problem: "" }));
    await route.fulfill({ response, json: { ...found, items: [...items, ...made] } });
  });
  const named = async (sessions: string[], name: string) => {
    there = sessions;
    await page.goto(`/?token=${TOKEN}`);
    await page.getByTestId("page-calibrate").click();
    const folder = page.getByTestId("session-path");
    await expect(folder).toHaveValue(today); // the page begins on today's
    if (sessions.length) await expect(page.getByTestId("session").filter({ hasText: today })).toHaveCount(sessions.length);
    await page.getByRole("button", { name: "New session" }).click();
    await expect(folder).toHaveValue(name);
    await expect(folder).toBeFocused();
  };
  await named([], today);
  await named([today], `${today}-2`); // it stayed on today's, and nothing happened
  await named([today, `${today}-2`], `${today}-3`);
});

test("New session isn't the one that logs are coming into over USB", async ({ page }) => {
  const now = new Date();
  const today = `calibration/${now.getFullYear()}-${String(now.getMonth() + 1).padStart(2, "0")}-${String(now.getDate()).padStart(2, "0")}`;
  const job = { id: "usb-e2e", kind: "calibration_usb", title: "Collect over USB", params: { session: `C:\\robot\\${today.replaceAll("/", "\\")}` }, state: "running", log: ["listening"], items: [], created: 1, started: 1 };
  await page.route("**/api/jobs", (route) => (route.request().method() === "GET" ? route.fulfill({ json: [job] }) : route.fallback()));
  await page.route("**/api/jobs/usb-e2e*", (route) => route.fulfill({ json: job }));
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId("page-calibrate").click();
  await expect(page.getByTestId("usb-stop")).toBeVisible(); // picked up: it was listening before the page was loaded
  await expect(page.getByTestId("session-path")).toHaveValue(today);
  await page.getByTestId("session-new").click(); // (no log has come yet, so the list hasn't got today's)
  await expect(page.getByTestId("session-path")).toHaveValue(`${today}-2`);
  await page.unroute("**/api/jobs");
  await page.unroute("**/api/jobs/usb-e2e*");
});

test("leaves out the logs an earlier session has, until they're asked for", async ({ page }) => {
  const log = (test: string, n: number) => ["# vexsim-log: 2", "# program: vexsim calibration", `# test: ${test}`, "# run: 1", `# started_ms: ${n}`, "# ended: finished", "time_ms,battery_mv,m1_rpm", "0,12800,0", "10,12800,0"].join("\n") + "\n";
  const card = `${HERE}/old-card`;
  write(`${card}/vexsim_0001_push.csv`, log("push", 1));
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  const [folder, runs, elsewhere] = [page.getByTestId("session-path"), page.getByTestId("session-run"), page.getByTestId("collect-elsewhere")];
  const collect = async (session: string) => {
    await folder.fill(`${HERE}/visits/${session}`);
    await page.getByTestId("collect-from").fill(resolve("..", card));
    await page.getByTestId("collect-folder").click();
    await expect(page.getByTestId("collected")).toBeVisible();
  };
  await collect("first");
  await expect(runs).toHaveCount(1);
  await expect(elsewhere).toHaveCount(0);
  await expect(page.getByTestId("session").filter({ hasText: "visits/first" })).toHaveCount(1); // in the list with its first log
  write(`${card}/vexsim_0002_straight.csv`, log("straight", 2));
  await collect("second");
  await expect(runs).toHaveCount(1);
  await expect(elsewhere).toContainText(`Left out, as an earlier session has them already: 1 log in ${HERE}/visits/first.`);
  await page.getByTestId("collect-again").click();
  await expect(runs).toHaveCount(2);
  await expect(elsewhere).toHaveCount(0);
});

test("says when the program is an old one, and when a fit would refuse a session's logs", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  const [folder, again] = [page.getByTestId("program-folder"), page.getByTestId("program-again")];
  await folder.fill(`${HERE}/written`); // (a main.cpp that never tells the brain a cartridge)
  await expect(again).toContainText("Write this program again before you run a session.");
  await expect(again).toContainText("reads blue motors at a third of their speed");
  await expect(page.getByTestId("program-write")).toHaveText("Plan and write it again");
  await folder.fill(AUTON);
  await expect(again).toHaveCount(0);

  const why = "the session's logs are from an older calibration program: motors 7 and 14 read 0.33 times the speed they had. Write the program again, put it on the robot, and run the session again";
  await page.route("**/api/calibration/session?*", async (route) => {
    const response = await route.fetch();
    await route.fulfill({ response, json: { ...(await response.json()), refused: why } });
  });
  await page.getByTestId("session-path").fill(`${HERE}/drive_session`);
  await expect(page.getByTestId("session-refused")).toHaveText(`These logs can't be fitted. ${why.replace("the session's", "The session's")}.`);
  await expect(page.getByTestId("session-steps")).toContainText("The fit would refuse these logs");
  await page.unroute("**/api/calibration/session?*");
});

test("listens over USB on the serial port named, and says what isn't one", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/session`);
  const port = page.getByTestId("usb-port");
  await port.fill("COM5 && id"); // never a command: a port's name or nothing
  await expect(page.getByTestId("usb-port-problem")).toHaveText("a port is named COM5, /dev/ttyACM0 or /dev/cu.usbmodem1101");
  await expect(page.getByTestId("usb-start")).toBeDisabled();
  await port.fill("/dev/ttyACM1");
  await expect(page.getByTestId("usb-port-problem")).toHaveCount(0);
  await page.getByTestId("usb-start").click(); // pros terminal /dev/ttyACM1 (no PROS here: it stops at once)
  await expect.poll(async () => (await newest(page, "calibration_usb"))?.params.port).toBe("/dev/ttyACM1");
});

test("an answer about the session, folder or project picked before isn't shown over the one picked since", async ({ page }) => {
  type Which = (url: URL, request: Request) => boolean;
  const answered = (which: Which) => page.waitForResponse((response) => which(new URL(response.url()), response.request()));
  /** Ask, then ask for another: the first answer is held back until the second has come, as a
   * busy computer can send them, and given as long as the page takes to show it. */
  const late = async (first: Which, ask: () => Promise<unknown>, second: Which, another: () => Promise<unknown>) => {
    let release = () => {};
    const held = new Promise<void>((resolve) => (release = resolve));
    const hold = async (route: Route) => {
      if (!first(new URL(route.request().url()), route.request())) return route.fallback();
      const answer = await route.fetch();
      await held;
      await route.fulfill({ response: answer });
    };
    await page.route("**/api/calibrat*/**", hold);
    await ask();
    const next = answered(second);
    await another();
    await next;
    const came = answered(first);
    release();
    await came;
    await page.waitForTimeout(300);
    await page.unroute("**/api/calibrat*/**", hold);
  };
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  const session = page.getByTestId("session-path");
  const runs = page.getByTestId("session-run");
  const about = (name: string, value: string): Which => (url) => url.searchParams.get(name) === `${HERE}/${value}`;
  const driveSession = async () => {
    await session.fill(`${HERE}/drive_session`);
    await expect(runs).toHaveCount(2);
  };

  // a session: it stayed on the first one's run, under the second one's name
  await late(about("path", "session"), () => session.fill(`${HERE}/session`), about("path", "drive_session"), driveSession);
  await expect(runs).toHaveCount(2);
  await expect(page.getByTestId("drive-write")).toBeVisible(); // its fit's report

  // logs collected into a session, another picked while they're copied: its runs aren't theirs
  const push = ["# vexsim-log: 2", "# program: vexsim calibration", "# test: push", "# run: 1", "time_ms,battery_mv,m1_velocity_rpm", "0,12800,0", "10,12800,0"];
  write(`${HERE}/card-copy/vexsim_0001_push.csv`, push.join("\n") + "\n");
  await session.fill(`${HERE}/collecting`);
  await expect(runs).toHaveCount(0);
  await page.getByTestId("collect-from").fill(resolve("..", HERE, "card-copy"));
  const collect: Which = (url) => url.pathname === "/api/calibration/collect";
  await late(collect, () => page.getByTestId("collect-folder").click(), about("path", "drive_session"), driveSession);
  await expect(runs).toHaveCount(2);
  await expect(page.getByTestId("collected")).toHaveCount(0);
  await session.fill(`${HERE}/collecting`);
  await expect(runs).toHaveCount(1); // where they went

  // a program's folder: one that has the program, then one that hasn't
  const folder = page.getByTestId("program-folder");
  await late(about("folder", "written"), () => folder.fill(`${HERE}/written`), about("folder", "competition"), () => folder.fill(`${HERE}/competition`));
  await expect(page.getByTestId("program-plan")).toBeEnabled(); // (not where the program is already)
  await expect(page.getByTestId("program-steps")).toHaveCount(0);

  // the quick fit's routine, for a project
  await page.getByTestId("calibrate-tab-quick").click();
  const project = page.getByTestId("calibrate-project");
  const add = page.getByTestId("write-routine");
  const routine = (of: string): Which => (url, request) => url.pathname === "/api/calibrate/routine" && (request.postDataJSON() as { project: string }).project === of;
  await project.selectOption(team.project);
  await expect(add).toHaveText(`Add the routine to ${team.project}`);
  await late(routine(AUTON), () => project.selectOption(AUTON), routine(team.project), () => project.selectOption(team.project));
  await expect(add).toHaveText(`Add the routine to ${team.project}`);
});

/** Two results kept with the page's others, the newest first in its list: an older and a newer. */
function keepTwo(kind: "calibrations" | "checks", titles: [string, string], result: (n: number) => object): [string, string] {
  const ids: [string, string] = ["20261207-101500-aa11", "20261207-111500-bb22"];
  for (const [n, id] of ids.entries()) {
    mkdirSync(join(RESULTS, kind, id), { recursive: true });
    const about = { id, kind, title: titles[n], created: Date.now() / 1000 - 100 + n, summary: "kept" };
    writeFileSync(join(RESULTS, kind, id, "result.json"), JSON.stringify({ about, ...result(n) }));
  }
  return ids;
}

test("a kept result opened last is the one shown, whichever answer comes last, and one deleted stays gone", async ({ page }) => {
  /** The answer about a result held back once the server has given it (`given`), until it's let go. */
  const hold = async (url: string) => {
    let release = () => {};
    let got = () => {};
    const held = new Promise<void>((resolve) => (release = resolve));
    const given = new Promise<void>((resolve) => (got = resolve));
    await page.route(url, async (route) => {
      if (route.request().method() !== "GET") return route.fallback();
      const answer = await route.fetch();
      got();
      await held;
      await route.fulfill({ response: answer });
    });
    const letGo = async () => {
      const came = page.waitForResponse((response) => response.request().method() === "GET" && response.url().endsWith(url.slice(2)));
      release();
      await came;
      await page.waitForTimeout(300); // as long as the page takes to show it
      await page.unroute(url);
    };
    return { given, letGo };
  };
  const drive = { kS: 1.21, kV: 0.112, kA: 0.021, kT: 0.9, kP: 0.05, max_velocity: 55, max_accel: 120, max_lateral_accel: 60, top_speed: 63.6, samples: 1548, r2: 0.998, turned: true, section: "drive: {kS: 1.21, kV: 0.112, kA: 0.021, kT: 0.9}" };
  const log = { robot: ROBOT, log: "examples/logs/full_omni_routine.csv", log_facts: { rows: 10, seconds: 1, found: "4 motors", skipped_lines: 0, ignored_motors: [] } };
  const [older] = keepTwo("calibrations", ["the older fit", "the newer fit"], (n) => ({
    ...log, compare_only: false, parameters: [], direct: [], rms: [], overrides: {}, replays: 1, panels: [], files: [],
    drive: n ? { ...drive, velocity_rmse: null, standard_errors: {} } : { ...drive, velocity_rmse: 0.4123, standard_errors: { kS: 0.0312, kV: 0.000612 } },
  }));
  const marks = { max_distance_in: 2, max_heading_deg: 2, source: "vexsim's defaults" };
  const [olderCheck] = keepTwo("checks", ["the older check", "the newer check"], () => ({
    routine: "left40", env: {}, robot: null, field: null, program: null, start: null, marks, passed: true, failures: [], warnings: [], runs: [], sims: [], sim_end: null, end_off: null, run_rms_in: null, sim_spread: null, real_spread: null, plots: [],
  }));

  await page.getByTestId("page-calibrate").click();
  for (const [tab, kind, panel, id, what] of [
    ["quick", "calibrations", "calibration-result", older, "fit"],
    ["check", "checks", "check-result", olderCheck, "check"],
  ] as const) {
    await page.getByTestId(`calibrate-tab-${tab}`).click();
    const part = page.getByTestId(tab === "quick" ? "quick-fit" : "auton-check");
    const title = part.getByTestId(panel).locator("h2");
    const pick = (name: string) => part.getByTestId("result").filter({ hasText: name }).click();
    const url = `**/api/results/${kind}/${id}`;
    // the older one, then the newer before it has answered: it stayed on show under the newer's name
    let answer = await hold(url);
    await pick(`the older ${what}`);
    await pick(`the newer ${what}`);
    await expect(title).toHaveText(`the newer ${what}`);
    await answer.letGo();
    await expect(title).toHaveText(`the newer ${what}`);
    // one deleted while it's being opened doesn't come up after
    answer = await hold(url);
    await pick(`the older ${what}`);
    await answer.given;
    const row = part.getByTestId("results").locator("li").filter({ hasText: `the older ${what}` });
    await row.getByTitle("Delete this result").click();
    await row.getByRole("button", { name: "Delete", exact: true }).click();
    await expect(row).toHaveCount(0);
    await answer.letGo();
    await expect(title).toHaveText(`the newer ${what}`);
  }
  // nor one asked for before a fit was started: the fit's own result is what's to come
  await page.getByTestId("calibrate-tab-quick").click();
  const part = page.getByTestId("quick-fit");
  const newer = `**/api/results/calibrations/20261207-111500-bb22`;
  const answer = await hold(newer);
  await part.getByTestId("result").filter({ hasText: "the newer fit" }).click();
  await part.getByTestId("calibrate-robot").selectOption("examples/robots/full_omni_6m.yaml");
  await part.getByTestId("calibrate-log").selectOption("examples/logs/full_omni_routine.csv");
  await part.getByTestId("calibrate-run").click();
  await expect(part.getByTestId("job")).toBeVisible();
  await answer.letGo();
  await expect(part.getByTestId("calibration-result")).toHaveCount(0);
});

test("says how well a fitted drive model is known, under a quick fit's and a session's", async ({ page }) => {
  keepTwo("calibrations", ["with its figures", "without them"], (n) => ({
    robot: ROBOT, log: "examples/logs/full_omni_routine.csv", log_facts: { rows: 10, seconds: 1, found: "4 motors", skipped_lines: 0, ignored_motors: [] },
    compare_only: false, parameters: [], direct: [], rms: [], overrides: {}, replays: 1, panels: [], files: [],
    drive: {
      kS: 1.21, kV: 0.112, kA: 0.021, kT: 0.9, kP: 0.05, max_velocity: 55, max_accel: 120, max_lateral_accel: 60, top_speed: 63.6, samples: 1548, r2: 0.99812, turned: true,
      section: "drive: {kS: 1.21, kV: 0.112, kA: 0.021, kT: 0.9}",
      ...(n ? {} : { velocity_rmse: 0.4123, standard_errors: { kS: 0.0312, kV: 0.000612 }, cpp: ".maxLateralAccel = 60.0f, .driveModel = {.kS = 1.21f},", cpp_note: "its maxLateralAccel is the config's, not measured on the robot" }),
    },
  }));
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-quick").click();
  const part = page.getByTestId("quick-fit");
  await part.getByTestId("result").filter({ hasText: "with its figures" }).click();
  const model = part.getByTestId("drive-fit");
  await expect(model.getByTestId("drive-diagnostics")).toHaveText("Held-out one-step velocity RMSE 0.412 in/s. Coefficient standard errors kS 0.0312, kV 0.000612.");
  await expect(model).toContainText("1548 samples, R² 0.998");
  await expect(model.getByTestId("drive-section")).toHaveText("drive: {kS: 1.21, kV: 0.112, kA: 0.021, kT: 0.9}");
  // and for a project on FBLib, what its ChassisConfig takes
  await expect(model).toContainText("put this in its ChassisConfig after any stallTimeoutMs, in place of its own (its maxLateralAccel is the config's, not measured on the robot):");
  await expect(model.getByTestId("drive-cpp")).toHaveText(".maxLateralAccel = 60.0f, .driveModel = {.kS = 1.21f},");
  await part.getByTestId("result").filter({ hasText: "without them" }).click(); // (one fitted before they were kept)
  await expect(model.getByTestId("drive-diagnostics")).toHaveText("Held-out one-step velocity RMSE unavailable. Coefficient standard errors unavailable.");
  await expect(model.getByTestId("drive-cpp")).toHaveCount(0);

  // a session's, in its report's words; and what each value rests on, as report.md has it
  await page.getByTestId("calibrate-tab-session").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/drive_session`);
  const report = page.getByTestId("session-report");
  await expect(report.locator(".drive-fit")).toContainText("Held-out one-step velocity RMSE 0.412 in/s. Standard errors kS 0.031, kV 0.0006");
  await expect(report.getByTestId("session-drive-section")).toHaveText("drive: {kS: 1.2, kV: 0.11, kA: 0.02}");
  await expect(report.locator(".drive-fit")).toContainText("in its ChassisConfig after any stallTimeoutMs, in place of its own:"); // (all of it the robot's)
  await expect(report.getByTestId("session-drive-cpp")).toHaveText(".maxLateralAccel = 12.9f, .driveModel = {.kS = 1.2f},");
  await expect(report.locator("details.step tbody tr")).toHaveText("battery.internal_resistance_ohm0.10.16±0.008written; voltage vs current");
  // a plan without the stop comparison's lane says it's left out, as its plan.txt does
  await page.getByTestId("program-folder").fill(`${HERE}/no-lane`);
  await expect(page.getByTestId("plan-optional-missing")).toHaveText("An optional test left out on this field:Stop comparison (6 runs): No room for it on this field. In the way: center_goal.");
  // and one without a distance sweep, what the session lacks for it
  await expect(page.getByTestId("plan-missing")).toContainText("Distance sweeps, a slow turn each way: No room to turn in place. In the way: center_goal. Without one the session can't calibrate the distance sensors.");
});

test("quick-fits a session's driving run, its log picked on the Quick fit tab", async ({ page }) => {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/drive_session`);
  await expect(page.getByTestId("session-run")).toHaveCount(2);
  await expect(page.getByTestId("session-run-fit")).toHaveCount(1); // the drive's, not the device check's
  await page.getByTestId("session-run-fit").click();
  await expect(page.getByTestId("calibrate-tab-quick")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId("calibrate-log")).toHaveValue(`${HERE}/drive_session/runs/vexsim_0002_straight.csv`);
});

test("writes a session's fitted drive model into a route, in the maker, to look over and save", async ({ page }) => {
  const route = team.route;
  const original = readFileSync(join("..", route), "utf-8");
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(`${HERE}/drive_session`);
  await expect(page.getByTestId("session-report")).toBeVisible();
  await page.getByTestId("drive-route").selectOption(route);
  await page.getByTestId("drive-write").click();
  const editor = page.locator('[data-testid="route-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", route);
  await expect(editor.getByTestId("route-notice")).toHaveText("Wrote the fitted drive model into its drive: section (kS, kV, kA): look it over, then save (Undo takes it out).");
  await expect(editor.getByTestId("route-drive-kS")).toHaveValue("1.2");
  await expect(editor.getByTestId("route-drive-kA")).toHaveValue("0.02");
  expect(readFileSync(join("..", route), "utf-8")).toBe(original); // written in the maker, not saved
  // closed without saving and opened again: as its file is, the fit not written in again
  await page.getByRole("button", { name: `Close ${route}` }).click();
  await page.getByRole("button", { name: "Don't save" }).click();
  await expect(page.getByTestId(`page-${route}`)).toHaveCount(0);
  await page.getByTestId(`item-${route}`).click({ button: "right" });
  await page.getByTestId(`edit-${route}`).click();
  await expect(editor).toHaveAttribute("data-path", route);
  await expect(editor.getByTestId("route-drive")).toBeVisible(); // read and checked: a request would be written in now
  await page.waitForTimeout(1500); // (as long as one takes to be written)
  await expect(editor.getByTestId("route-state")).not.toContainText("unsaved");
  await expect(editor.getByTestId("route-drive-kS")).toHaveValue("");
  await expect(editor.getByTestId("route-notice")).toHaveCount(0);
});

test("shows a check's seeds, where they started and how far they spread, and its report.md", async ({ page }) => {
  // a check's result, as the check keeps it (with the logs of a terminal's, its report.md)
  const id = "20261207-101500-ab12";
  const folder = join(RESULTS, "checks", id);
  mkdirSync(folder, { recursive: true });
  writeFileSync(join(folder, "report.md"), "# Autonomous check: left40\n");
  const about = { id, kind: "checks", title: "left40 against 2 real runs", created: Date.now() / 1000, summary: "passes at 2 in, 2 degrees" };
  const run = (log: string, end: number[]) => ({ log, end: "", measured: end, end_off: [0.4, 0.3], run_rms_in: 0.8, parted_s: null });
  writeFileSync(
    join(folder, "result.json"),
    JSON.stringify({
      about,
      routine: "left40",
      env: { VEXSIM_TRACKING: "odom" },
      robot: team.robot,
      field: team.field,
      program: team.project,
      start: [60, 0, 0],
      marks: { max_distance_in: 2, max_heading_deg: 2, source: "vexsim's defaults" },
      passed: true,
      failures: [],
      warnings: [],
      // (the second as a check made at a terminal names a log outside the workspace: on the card)
      runs: [run("vexsim_0001_left_40.csv", [46.5, 21.9, 204.5]), run("/media/team/VEX/vexsim_0002_left_40.csv", [46.9, 21.2, 205.1])],
      sims: [
        { seed: 0, end: [46.86, 21.52, 204.8] },
        { seed: 1, end: [46.58, 21.66, 204.9] },
      ],
      sim_end: [46.72, 21.59, 204.85],
      end_off: [0.12, -0.05],
      run_rms_in: 0.8,
      sim_spread: [0.16, 0.05],
      real_spread: [0.41, 0.3],
      plots: [],
    }),
  );
  await autonCheck(page);
  await page.getByTestId("results").getByRole("button", { name: /left40 against 2 real runs/ }).click();
  const shown = page.getByTestId("check-result");
  await expect(shown.locator(".result-head")).toContainText("VEXSIM_TRACKING=odom");
  await expect(shown.getByTestId("check-table").locator("tbody td:first-child")).toHaveText(["vexsim_0001_left_40.csv", "vexsim_0002_left_40.csv"]);
  await expect(shown.getByTestId("check-play").first()).toBeEnabled();
  const away = shown.getByTestId("check-play").nth(1); // outside this folder: nothing to play
  await expect(away).toBeDisabled();
  await expect(away).toHaveAttribute("title", "/media/team/VEX/vexsim_0002_left_40.csv is outside this folder: copy it in to play it");
  const sims = shown.getByTestId("check-sims").locator("tbody tr");
  await expect(sims.locator("td:first-child")).toHaveText(["seed 0", "seed 1", "the seeds' mean"]);
  await expect(sims.locator("td.num")).toHaveText(["46.86, 21.52 in, 204.8°", "46.58, 21.66 in, 204.9°", "46.72, 21.59 in, 204.8°"]);
  await expect(shown.getByTestId("check-line")).toHaveText([
    "Simulated from 60.00, 0.00 in, 0.0° (the routine's setPose), 2 times, each until the robot was still after the period ended.",
    "The real end (the runs' mean) is 0.12 in and -0.1° from the simulated one.",
    "The simulated runs end within 0.16 in and 0.1° of their mean; the real ones within 0.41 in and 0.3° of theirs.",
  ]);
  const downloading = page.waitForEvent("download");
  await shown.getByTestId("check-report").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("report.md");
  expect(readFileSync((await download.path())!, "utf-8")).toBe("# Autonomous check: left40\n");
});

test("fits a recorded run's robot log, and looks for the brain's card", async ({ page }) => {
  test.setTimeout(3 * MINUTE);
  // the quick fit's recorded runs, open before the run is made: it's there after
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-quick").click();
  const picker = page.getByTestId("run-logs");
  await picker.locator("summary").click();
  await expect(picker.getByTestId("run-logs-run").locator("option").first()).toHaveText(/^(No recorded runs yet|Pick a run…)$/);
  await page.getByTestId("page-simulate").click();
  // a run of the tour that logs its robot's sensors, as a real robot's logger does
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("robot-log").check();
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("shown-run")).toHaveText("Tour (Python)", { timeout: 2 * MINUTE });
  const id = ((await (await page.request.get("/api/runs")).json()) as { id: string }[])[0].id;

  // the quick fit picks it from the runs (the list it had open, not read again)
  await page.getByTestId("page-calibrate").click();
  await expect(picker).toHaveAttribute("open", "");
  await picker.getByTestId("run-logs-run").selectOption(id);
  await expect(picker.getByTestId("run-logs-log")).toHaveValue(`.vexsim/runs/${id}/robot_log.csv`);
  await picker.getByTestId("run-logs-use").click();
  await expect(page.getByTestId("calibrate-log")).toHaveValue(`.vexsim/runs/${id}/robot_log.csv`);

  // the card, from the quick fit and the check: none in this computer, or one with vexsim's logs
  for (const [tab, testid] of [
    ["quick", "fit-card"],
    ["check", "check-card"],
  ]) {
    await page.getByTestId(`calibrate-tab-${tab}`).click();
    const card = page.getByTestId(testid);
    await card.locator("summary").click();
    await expect(card.getByTestId("card-says")).toHaveText(/^(No SD card with vexsim's logs found: put the brain's card in this computer|The card at )/);
  }
  // and a session's logs from it: the card the server finds, no folder named (none is written here)
  await page.route("**/api/calibration/collect*", async (route) => {
    expect(route.request().postDataJSON()).toEqual({ session: `${HERE}/from-the-card`, folder: null, again: false });
    await route.fulfill({ status: 422, json: { error: "no card here", issues: [] } });
  });
  await page.getByTestId("calibrate-tab-session").click();
  await page.getByTestId("session-path").fill(`${HERE}/from-the-card`);
  await page.getByTestId("collect-card").click();
  await expect(page.getByTestId("session-panel").getByTestId("page-problem")).toContainText("no card here");
  problems = problems.filter((problem) => !/^Failed to load resource: .* 422 /.test(problem));
});

/** The brain's card, as the server would find one: its logs listed, and those asked for copied
 * into the workspace (written as each is, from `logs`), with the answer the server gives. No card
 * in a test's computer: tests/test_calibration_in_app.py checks the server's own, from a folder
 * standing in for the card. */
async function standInCard(page: Page, folder: string, logs: Record<string, { detail: string; lines: string[] }>): Promise<string> {
  const card = "/media/team/VEX";
  await page.route("**/api/calibration/card", async (route) => {
    if (route.request().method() === "GET") {
      const listed = Object.entries(logs).map(([name, log]) => ({ name, detail: log.detail, size: 2048, modified: Date.now() / 1000 }));
      await route.fulfill({ json: { card, logs: listed } });
      return;
    }
    const asked = route.request().postDataJSON() as { names: string[]; folder: string };
    expect(asked.folder).toBe(folder);
    for (const name of asked.names) write(`${folder}/${name}`, logs[name].lines.join("\n") + "\n");
    await route.fulfill({ json: { card, copied: asked.names.map((name) => `${folder}/${name}`), there: [] } });
  });
  return card;
}

const ROWS = Array.from({ length: 20 }, (_, i) => `${i * 10},12800,${-60 + i * 0.5},0,90`);
const ROUTINE_LOG = { detail: "robot log: Left 40", lines: ["# vexsim-log: 2", "# name: Left 40", "time_ms,battery_mv,pose_lemlib_x_in,pose_lemlib_y_in,pose_lemlib_theta_deg", ...ROWS] };

test("copies the logs picked on the card into the workspace, for the check", async ({ page }) => {
  const log = "vexsim_0001_left_40.csv";
  const push = "vexsim_0002_push.csv"; // a calibration program's test: not a routine's log
  const folder = `${HERE}/from-card`;
  const calibration = ["# vexsim-log: 2", "# program: vexsim calibration", "# test: push", "# run: 2", "time_ms,battery_mv,m1_velocity_rpm", ...ROWS.map((r) => r.split(",").slice(0, 3).join(","))];
  const card = await standInCard(page, folder, { [log]: ROUTINE_LOG, [push]: { detail: "calibration log: push, run 2", lines: calibration } });
  await autonCheck(page);
  const importer = page.getByTestId("check-card");
  await importer.locator("summary").click();
  await expect(importer.getByTestId("card-says")).toHaveText(`The card at ${card}: 2 of vexsim's logs.`);
  await expect(importer.getByTestId("card-copy")).toBeDisabled();
  await importer.getByLabel(log).check();
  await importer.getByLabel(push).check();
  await expect(importer.getByTestId("card-folder")).toHaveValue("calibration/auton");
  await importer.getByTestId("card-folder").fill(folder);
  await importer.getByTestId("card-copy").click();
  await expect(importer.getByTestId("card-copied")).toHaveText(`Copied 2 logs into ${folder}.`);
  // the routine's listed with the workspace's logs, picked for the check; the test's said not to be one
  const runs = page.getByTestId("check-runs");
  const picked = runs.locator(".check-log", { hasText: `${folder}/${log}` });
  await expect(picked.getByTestId("check-log")).toBeChecked();
  await expect(runs.getByTestId("check-not-routine")).toHaveText(`⚠ Not a routine's log, so not picked: ${push} (calibration log: push, run 2).`);
  await expect(runs.locator(".check-log", { hasText: push })).toHaveCount(0);
  // its end, and the check takes the routine's log alone
  await expect(page.getByTestId("check-run")).toBeDisabled();
  await picked.getByTestId("check-end").fill(LEFT_40_END);
  await expect(page.getByTestId("check-run")).toBeEnabled();
  await page.getByTestId("check-run").click();
  await expect(runs.getByTestId("job")).toBeVisible();
  expect((await newest(page, "calibration_check")).params.log_names).toEqual([`${folder}/${log}`]);
});

test("copies the quick fit's log from the card, and picks it", async ({ page }) => {
  const log = "vexsim_0003_calibration.csv";
  const folder = `${HERE}/quick`;
  await standInCard(page, folder, { [log]: { ...ROUTINE_LOG, detail: "robot log: calibration" } });
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-quick").click();
  const importer = page.getByTestId("fit-card");
  await importer.locator("summary").click();
  await importer.getByLabel(log).check();
  await expect(importer.getByTestId("card-folder")).toHaveValue("calibration/quick");
  await importer.getByTestId("card-folder").fill(folder);
  await importer.getByTestId("card-copy").click();
  await expect(importer.getByTestId("card-copied")).toHaveText(`Copied 1 log into ${folder}.`);
  await expect(page.getByTestId("calibrate-log")).toHaveValue(`${folder}/${log}`);
  await expect(page.getByTestId("calibrate-log").locator("option:checked")).toHaveText(`${log} (${folder}/${log})`); // (listed, once read again)
});
