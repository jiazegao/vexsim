import { appendFileSync, rmSync } from "node:fs";
import { join } from "node:path";
import { expect, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { makeTeam, stopJobs, type Team } from "./fixtures";

// Phase 14.7: a whole calibration session in the app (planned, practiced in vexsim, fitted,
// applied), and a routine's robot log played beside its routine, then checked against it.

const ROBOT = "examples/robots/1239e_six_bar_cad.yaml"; // team 1239E's six-bar, as its CAD has it
// the field cleared, as a session wants it (on the game's, its goals leave no room for the push)
const FIELD = "examples/fields/v5rc_empty.yaml";
const HERE = "calibration-e2e"; // in the repository, made by the tests and taken away after
const MINUTE = 60_000;

let problems: string[] = []; // the page's errors, which fail the test
// A team's competition code on LemLib (e2e/fixtures.ts), its routines logging with vexsim's logger:
// its robot, its field and its project, in HERE/lemlib. Its robot gets three distance sensors,
// which the logger logs with the rest: their rays, drawn where the log played.
let team: Team;
const SENSORS = [
  "  - {type: distance, port: 1, pos_in: [7.25, 0], heading_deg: 0}       # front",
  "  - {type: distance, port: 2, pos_in: [0, 6.75], heading_deg: 90}      # left",
  "  - {type: distance, port: 8, pos_in: [0, -6.75], heading_deg: -90}    # right",
  "",
].join("\n");

test.beforeAll(() => {
  rmSync(join("..", HERE), { recursive: true, force: true });
  team = makeTeam(`${HERE}/lemlib`);
  appendFileSync(join("..", team.robot), SENSORS); // (its sensors are the file's last list)
});
test.afterAll(async ({ playwright }) => {
  await stopJobs(playwright);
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
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

test("runs a whole calibration session in the app: planned, practiced, fitted and applied", async ({ page }) => {
  test.setTimeout(20 * MINUTE);
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-field").selectOption(FIELD);

  // the plan, and its program for the robot
  await page.getByTestId("program-folder").fill(`${HERE}/vexsim_calibration`);
  await page.getByTestId("program-write").click();
  const tests = page.getByTestId("plan-tests").locator("tbody tr");
  // its tracking wheel's slow spin among them, and the stop comparison's lane after them
  await expect(tests).toHaveCount(12, { timeout: 5 * MINUTE });
  await expect(page.getByTestId("plan-tests").locator("img.map-thumb")).toHaveCount(8);
  await expect(page.getByTestId("not-pros")).toContainText(`pros c n ${HERE}/vexsim_calibration`);
  await expect(page.getByTestId("program-steps")).toContainText("pros upload --slot 8");

  // practiced in vexsim: the simulated student runs six of the tests (the slow spin among them,
  // which places the tracking wheel: without it, the held-out spin doesn't match it)
  const practice = page.getByTestId("practice");
  await practice.locator("summary").click();
  for (const test of [/IMU, still/, /IMU, 10 turns/, /Arc/, /Distance sweep 1/, /Distance sweep 2/]) await practice.getByLabel(test).uncheck();
  await page.getByTestId("practice-path").fill(`${HERE}/practice`);
  await page.getByTestId("practice-run").click();
  const runs = page.getByTestId("session-run");
  await expect(runs).toHaveCount(11, { timeout: 8 * MINUTE });
  await expect(page.getByTestId("session-path")).toHaveValue(`${HERE}/practice`);
  await expect(page.getByTestId("session-runs")).toContainText("practice");
  await expect(runs.first()).toContainText("passed: every device answers");
  await expect(page.getByTestId(`item-${HERE}/practice`)).toBeVisible(); // a session, in the workspace

  // fitted: the held-out run matches, and what Apply writes
  await page.getByTestId("session-fit-run").click();
  await expect(page.getByTestId("held-out")).toContainText("matches within the sensors' noise", { timeout: 8 * MINUTE });
  await expect(page.getByTestId("session-changes")).toContainText("diameter_in");
  await expect(page.getByTestId("session-plots").locator("img")).not.toHaveCount(0);

  // applied: written into the robot's config, for you to look over and save
  await page.getByTestId("session-apply").click();
  await expect(page.getByTestId("config-notice")).toContainText(`Wrote what ${HERE}/practice found in`);
  await expect(page.getByTestId("config-state")).toContainText("unsaved changes");
  await page.getByRole("button", { name: `Close ${ROBOT}` }).click();
  await page.getByRole("button", { name: "Don't save" }).click();

  // a run of the session, played on the field from its spot, by odometry on the robot it ran on
  // (the run bar's robot is the one a log plays on)
  await page.getByTestId("page-simulate").click();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-runs").getByRole("button", { name: "Play" }).first().click();
  await expect(page.getByTestId("logbar")).toContainText("its pose by odometry, from its spot");
  await expect(page.getByTestId("log-field")).toBeVisible();
  await page.getByTestId("scrubber").fill("2");
  await expect.poll(async () => Number(await page.getByTestId("log-field").getAttribute("data-drawn"))).toBeGreaterThan(2); // its rays
});

test("plays a routine's robot log beside its routine, and checks the routine against it", async ({ page }) => {
  test.setTimeout(15 * MINUTE);
  // a log of Left 40, as the robot's card would have it: the routine run in vexsim, logging
  const started = await page.request.post("/api/sessions", {
    data: { spec: { robot: team.robot, program: team.project, routine: "left40", field: team.field, mode: "autonomous", start: [60, 0, 0], sd: `${HERE}/card` } },
  });
  expect(started.ok()).toBe(true);
  const { id } = await started.json();
  await expect.poll(async () => (await (await page.request.get(`/api/sessions/${id}`)).json()).state, { timeout: 8 * MINUTE }).toBe("finished");
  const log = `${HERE}/card/vexsim_0001_left_40.csv`;
  await page.getByTestId("refresh").click();

  // on the field, the code's pose and rays: and beside it, its routine run in vexsim
  await page.getByTestId("robot").selectOption(team.robot); // (where its sensors are, for their rays)
  await page.getByTestId("program").selectOption(team.project);
  await page.getByTestId(`item-${log}`).click();
  const bar = page.getByTestId("logbar");
  await expect(bar).toContainText("its code's lemlib pose");
  await expect(page.getByTestId("replay-log")).toBeVisible();
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run-log-routine").click();
  await expect(page.getByTestId("shown-run")).toContainText("left40", { timeout: 5 * MINUTE });
  await expect(page.getByTestId("log-field")).toBeVisible();
  await page.getByTestId("scrubber").fill("3.5"); // (the run is 4.65 s: 2 s of initialize(), then left40)
  await expect.poll(async () => Number(await page.getByTestId("log-field").getAttribute("data-drawn"))).toBeGreaterThan(4); // three sensors' rays

  // checked: its end measured with tape at two corners
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-check").click();
  await page.getByTestId("check-robot").selectOption(team.robot);
  await page.getByTestId("check-field").selectOption(team.field);
  await page.getByTestId("check-program").selectOption(team.project);
  const runs = page.getByTestId("check-runs");
  await runs.getByText(log).click();
  // (where left40 leaves the robot, about (33.3, 1.1) facing -x: its 15 x 14 in corners)
  await page.getByTestId("check-end").fill("front-left: 44.75 from +x, 75.75 from +y; back-right: 29.25 from +x, 62.5 from +y");
  await expect(page.getByTestId("check-end-found")).toContainText("It ended at");
  await page.getByTestId("check-run").click();
  await expect(page.getByTestId("check-verdict")).toContainText(/(Passed|Failed): the simulated left40/, { timeout: 5 * MINUTE });
  await expect(page.getByTestId("check-table").locator("tbody tr")).toHaveCount(1);
  await expect(page.getByTestId("check-result").locator(".report-plots img")).toHaveCount(3);
});

test("checks a recorded run's routine from its Files, with what the run ran picked", async ({ page }) => {
  test.setTimeout(15 * MINUTE);
  const spec = { robot: team.robot, program: team.project, routine: "left40", field: team.field, mode: "autonomous", start: [60, 0, 0], env: { SIDE: "left" } };
  const started = await page.request.post("/api/sessions", { data: { spec } });
  expect(started.ok()).toBe(true);
  const { id } = await started.json();
  await expect.poll(async () => (await (await page.request.get(`/api/sessions/${id}`)).json()).state, { timeout: 8 * MINUTE }).toBe("finished");
  await page.request.delete(`/api/sessions/${id}`);
  await page.reload();
  // other picks on the page first: the run's replace them
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("calibrate-tab-check").click();
  await page.getByTestId("check-robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("check-program").selectOption("examples/pros_projects/minimal_pros4");
  await page.getByTestId("page-simulate").click();

  const run = (await (await page.request.get("/api/runs")).json())[0].id as string;
  await page.getByTestId("tab-runs").click();
  await page.locator(`[data-testid="recorded-run"][data-run="${run}"]`).getByTestId("list-run-files").click();
  const log = page.getByTestId("item-menu").getByRole("group", { name: /^vexsim_0001_left_40\.csv/ });
  await expect(log.getByRole("menuitem")).toHaveText(["Play on the field", "Follow it", "Quick fit", "Autonomous check", "Download"]);
  await log.getByRole("menuitem", { name: "Autonomous check" }).press("Enter");
  await expect(page.getByTestId("calibrate-tab-check")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId("check-robot")).toHaveValue(team.robot);
  await expect(page.getByTestId("check-field")).toHaveValue(team.field);
  await expect(page.getByTestId("check-program")).toHaveValue(team.project);
  await expect(page.getByTestId("check-routine")).toHaveValue("left40");
  await expect(page.getByTestId("check-env")).toHaveValue("SIDE=left");
  const picked = page.locator(".check-log", { hasText: /^\s*vexsim_0001_left_40\.csv \(the run at / });
  await expect(picked.getByTestId("check-log")).toBeChecked();
  await expect(page.locator(".check-log input:checked")).toHaveCount(1);

  // and it checks, as a real robot's log does
  await picked.getByTestId("check-end").fill("front-left: 44.75 from +x, 75.75 from +y; back-right: 29.25 from +x, 62.5 from +y");
  await page.getByTestId("check-seeds").fill("1");
  await page.getByTestId("check-run").click();
  await expect(page.getByTestId("check-verdict")).toContainText(/(Passed|Failed): the simulated left40/, { timeout: 5 * MINUTE });
  await expect(page.getByTestId("check-result")).toContainText("SIDE=left");
  await expect(page.getByTestId("check-table").locator("tbody tr")).toContainText("vexsim_0001_left_40.csv");

  // another project picked: its routines aren't this one's
  await page.getByTestId("check-program").selectOption({ index: 0 });
  await expect(page.getByTestId("check-routine")).toHaveValue("");
});
