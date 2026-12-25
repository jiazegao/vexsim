import { expect, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// The pages beside Simulate (phase 11.5): every remaining command has one.

const ROBOT = "examples/robots/full_omni_6m.yaml";
const ROBOT_LOG = "examples/logs/full_omni_routine.csv";
const JOB = 150_000; // ms: a benchmark, a sweep or a fit, on a slow machine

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
  // leave nothing running for the next test to pick up
  for (const job of await (await page.request.get("/api/jobs")).json()) {
    if (job.state === "queued" || job.state === "running") await page.request.delete(`/api/jobs/${job.id}`);
  }
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

test("has a page for every command, a tab away", async ({ page }) => {
  for (const [id, heading] of [
    ["sweeps", "Sweeps"],
    ["bench", "Bench"],
    ["calibrate", "Calibrate"],
    ["analyze", "Analyze"],
    ["build", "Build"],
  ]) {
    await page.getByTestId(`page-${id}`).click();
    await expect(page.getByTestId(`${id}-page`).getByRole("heading", { level: 1 })).toHaveText(heading);
  }
  await page.getByTestId("page-simulate").click();
  await expect(page.getByTestId("field")).toBeVisible();
});

test("a sweep begun before the folder's sweeps arrive stays as it was begun", async ({ page }) => {
  // the folder's sweeps come late (a busy server: a project building, say)
  let release = () => {};
  const held = new Promise<void>((resolve) => (release = resolve));
  await page.route("**/api/sweeps", async (route) => {
    if (route.request().method() === "GET") await held;
    await route.continue();
  });
  await page.getByTestId("page-sweeps").click();
  await page.getByTestId("sweep-pick").selectOption("");
  await page.getByTestId("sweep-name").fill("Begun early");
  await page.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
  release();
  await expect(page.getByTestId("sweep-pick").locator("option")).not.toHaveCount(1);  // (they're here now)
  await expect(page.getByTestId("sweep-name")).toHaveValue("Begun early");
  await expect(page.getByTestId("sweep-count")).toContainText("1 run ×");
  await page.unroute("**/api/sweeps");
});

test("a pick made the instant a page's list shows stays: what the page starts with doesn't take its place", async ({ page }) => {
  const picks = { "session-robot": ROBOT, "calibrate-project": "examples/pros_projects/minimal_pros4", "bench-scenario": "examples/scenarios/s_curve.yaml" };
  await page.evaluate((wanted) => {
    const left = new Map(Object.entries(wanted));
    new MutationObserver(() => {
      for (const [id, value] of left) {
        const list = document.querySelector<HTMLSelectElement>(`select[data-testid="${id}"]`);
        if (!list || ![...list.options].some((option) => option.value === value)) continue;
        left.delete(id);
        list.value = value;
        list.dispatchEvent(new Event("change", { bubbles: true }));
      }
    }).observe(document, { childList: true, subtree: true });
  }, picks);
  await page.getByTestId("page-calibrate").click();
  await expect(page.getByTestId("session-robot")).toHaveValue(picks["session-robot"]);
  await page.getByTestId("calibrate-tab-quick").click();
  await expect(page.getByTestId("calibrate-project")).toHaveValue(picks["calibrate-project"]);
  await page.getByTestId("page-bench").click();
  await expect(page.getByTestId("bench-scenario")).toHaveValue(picks["bench-scenario"]);
});

test("keeps the six-bar program's evaluation as a sweep, and runs a sweep to watch one of its trials", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-sweeps").click();
  const pick = page.getByTestId("sweep-pick");
  await pick.selectOption("1239E six-bar on FBLib: RCL + MCL vs odometry");
  await expect(page.getByTestId("sweep-count")).toHaveText("4 runs × 2 variations × 6 seeds = 48 trials");
  await expect(page.getByTestId("vary-key")).toHaveValue("FBLIB_TRACKING");
  await expect(page.getByTestId("vary-values")).toHaveValue("rcl+mcl, odom");

  // a quick one, run without saving it
  await pick.selectOption("");
  await page.getByTestId("sweep-name").fill("Tour, twice");
  await page.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
  await page.getByTestId("vary-add").click();
  await page.getByTestId("vary-key").fill("TOUR_FLAVOR");
  await page.getByTestId("vary-values").fill("plain, spicy");
  await page.getByTestId("sweep-seeds").fill("1");
  await page.getByTestId("sweep-seconds").fill("4");
  await expect(page.getByTestId("sweep-count")).toHaveText("1 run × 2 variations × 1 seed = 2 trials");
  await page.getByTestId("sweep-run").click();

  const result = page.getByTestId("sweep-result");
  await expect(result.getByRole("link", { name: "trials.csv" })).toBeVisible({ timeout: JOB });
  const row = page.getByTestId("sweep-table").locator("tbody tr");
  await expect(row).toHaveCount(1);
  await expect(row.locator("td")).toHaveText([/^Tour \(Python\)$/, /\d/, /^\d+\.\d\d \/ \d+\.\d\d \/ \d+\.\d\d/, /^\d+\.\d\d \/ \d+\.\d\d \/ \d+\.\d\d/]);
  // where the code thought the robot was at the end, as vexsim sweep prints it: mean / p95 / max, and the trials it was lost in
  const end = /^\d+\.\d\d \/ \d+\.\d\d \/ \d+\.\d\d; lost in [01] of 1$/;
  await expect(page.getByTestId("sweep-end").locator("tbody tr td")).toHaveText([/^Tour \(Python\)$/, end, end]);
  await expect(page.getByTestId("sweep-charts").locator(".plot")).toHaveCount(1);
  await expect(page.getByTestId("results").getByTestId("result").first()).toContainText("Tour, twice");

  // a trial runs again on the field, exactly: its seed and where it was put down
  await result.locator("details.trials summary").click();
  const trials = page.getByTestId("sweep-trials").locator("tbody tr");
  await expect(trials).toHaveCount(2);
  await trials.nth(1).getByTestId("watch-trial").click();
  await expect(page.getByTestId("page-simulate")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId("status")).toContainText(/Running|Finished/i, { timeout: 30_000 });
  await expect(page.getByTestId("program")).toHaveValue("examples/programs/tour.py");
  expect(Number(await page.getByLabel("Start x (in)").inputValue())).not.toBe(0); // off its start
});

test("benchmarks a scenario, then plays its worst case back on the field", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("item-examples/scenarios/s_curve.yaml").click(); // from the sidebar
  await expect(page.getByTestId("bench-scenario")).toHaveValue("examples/scenarios/s_curve.yaml");
  const scenario = page.getByTestId("scenario-info");
  await expect(scenario).toContainText("push (0, 25) N for 0.3 s at 1.2 s");
  await scenario.getByLabel("drive encoders + IMU").uncheck();
  // vexsim's own motions are robot code, one combination each whatever the localizers: 3 more
  await page.getByTestId("bench-seeds").fill("2");
  await expect(scenario).toContainText("10 trials");
  for (const native of ["LTV", "LTV on drive encoders", "RAMSETE"]) await scenario.getByLabel(native, { exact: true }).uncheck();
  await expect(scenario).toContainText("4 trials");
  await page.getByTestId("bench-run").click();

  const result = page.getByTestId("bench-result");
  await expect(result).toBeVisible({ timeout: JOB });
  await expect(page.getByTestId("bench-summary").locator("tbody tr")).toHaveText([/tracking wheels \+ IMU \/ pure pursuit/, /tracking wheels \+ IMU \/ textbook RAMSETE \(Python\)/]);
  await expect(page.getByTestId("bench-charts").locator(".plot").first()).toBeVisible();
  await expect(result.locator(".command code")).toHaveText('vexsim bench examples/scenarios/s_curve.yaml --seeds 2 --localizers "tracking wheels + IMU" --controllers "pure pursuit,textbook RAMSETE (Python)"');

  await page.getByTestId("watch-worst").first().click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 30_000 });
  await expect(page.getByTestId("timeline")).toContainText("S-curve under a mid-path shove: the worst of tracking wheels + IMU / pure pursuit");
});

test("calibrates the simulated robot with a robot log, into its config", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId(`item-${ROBOT_LOG}`).click(); // a robot log: to the Calibrate page
  await expect(page.getByTestId("calibrate-log")).toHaveValue(ROBOT_LOG);
  await page.getByTestId("calibrate-robot").selectOption(ROBOT);
  await expect(page.getByTestId("routine-files").locator("li")).toHaveCount(4); // the routine and vexsim's logger
  const fit = page.getByTestId("fit");
  await fit.getByLabel(/longitudinal_mu/).uncheck();
  await fit.getByLabel(/rolling_resistance/).uncheck();
  await fit.getByLabel("Iterations, at most").fill("2");
  await page.getByTestId("calibrate-run").click();

  const result = page.getByTestId("calibration-result");
  await expect(result).toBeVisible({ timeout: JOB });
  await expect(page.getByTestId("fitted")).toContainText("wheel.omni.lateral_mu");
  await expect(page.getByTestId("rms").locator("tbody tr")).toHaveCount(4);
  await expect(page.getByTestId("calibration-charts").locator(".plot")).not.toHaveCount(0);

  // the fitted values go into the robot's config, for you to look over and save
  await page.getByTestId("apply-overrides").click();
  await expect(page.getByTestId("config-notice")).toContainText("Added 2 fitted values under overrides");
  await expect(page.getByTestId(`page-${ROBOT}`)).toContainText("●"); // unsaved
  await expect(page.getByTestId("config-state")).toContainText("unsaved changes");
  await page.getByRole("button", { name: `Close ${ROBOT}` }).click();
  await page.getByRole("button", { name: "Don't save" }).click();
  await expect(page.getByTestId(`page-${ROBOT}`)).toHaveCount(0);
  // opened again, it's as its file is: the fitted values aren't added a second time
  await page.getByTestId(`item-${ROBOT}`).click({ button: "right" });
  await page.getByTestId(`edit-${ROBOT}`).click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.waitForTimeout(1500); // (as long as a request takes to be written in)
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await expect(page.getByTestId("config-notice")).toHaveCount(0);
});

test("analyzes a motor, a robot's drift and its odometry", async ({ page }) => {
  // the last curves asked for were cancelled (the page left as it opened, say): it has nothing to show, so they're made
  const { id } = await (await page.request.post("/api/jobs", { data: { kind: "motor_curves" } })).json();
  await page.request.delete(`/api/jobs/${id}`);
  await expect.poll(async () => (await (await page.request.get(`/api/jobs/${id}`)).json()).state).toBe("cancelled");
  await page.getByTestId("page-analyze").click();
  await expect(page.getByTestId("motor-charts").locator(".plot")).toHaveCount(3); // shown on arrival
  await page.getByTestId("cartridge").selectOption("blue");
  await page.getByTestId("run-motors").click();
  await expect(page.getByTestId("analyze-page")).toContainText("A blue cartridge at 12.8 V");

  await page.getByTestId("tool-drift").click();
  await page.getByTestId("analyze-robot").first().selectOption(ROBOT);
  await page.getByTestId("run-drift").click();
  await expect(page.getByTestId("drift-table").locator("tbody tr")).toHaveCount(3);
  await expect(page.getByTestId("drift-chart")).toBeVisible();

  await page.getByTestId("tool-odometry").click();
  await page.getByTestId("run-odometry").click();
  await expect(page.getByTestId("odometry-table").locator("tbody tr")).toContainText(["tracking wheels + IMU"]);
  await expect(page.getByTestId("chart-position-error")).toBeVisible();
});

test("builds a PROS project and checks the compiler", async ({ page }) => {
  test.setTimeout(JOB);
  await page.getByTestId("page-build").click();
  await page.getByTestId("build-examples/pros_projects/minimal_pros4").click();
  await expect(page.getByTestId("build-result")).toBeVisible({ timeout: 120_000 });
  await page.getByTestId("doctor").click();
  // the compiler, a build, a run, and the physics step it compiles for itself (phase 16)
  await expect(page.getByTestId("doctor-lines").locator("li.ok")).toHaveCount(4, { timeout: 120_000 });
  // and for a debugger (asked for, then let go: it compiles all of vexsim's runtime again)
  await page.getByTestId("build-debug-examples/pros_projects/minimal_pros4").click();
  const debug = async () => ((await (await page.request.get("/api/jobs")).json()) as { id: string; kind: string; params: { debug?: boolean } }[]).filter((job) => job.kind === "build" && job.params.debug);
  await expect.poll(async () => (await debug()).length).toBe(1);
  await page.request.delete(`/api/jobs/${(await debug())[0].id}`);
});
