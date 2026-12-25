import { copyFileSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// Phase 27.5: the Bench page as vexsim bench and vexsim bench compare have it. A benchmark run at a
// terminal into the folder (docs/benchmarks/s_curve_100, `vexsim bench examples/scenarios/s_curve.yaml
// --seeds 100`) opens on the page; two combinations compare, paired by seed, with the command's
// verdict; a benchmark run here says what it assumed and how its trials ended, and is kept from
// pruning; a finished job's log stays to read.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
const S_CURVE = "docs/benchmarks/s_curve_100";
const PURE_PURSUIT = "tracking wheels + IMU / pure pursuit";
const RAMSETE = "robot code / RAMSETE";
const LTV = "robot code / LTV";
const ASSUMING = "Assuming motor.zero_voltage: brake_mode, motor.hold_target: command, motor.voltage_cap: none (not measured on a robot)";
const WORST = "worst_tracking_wheels_imu__pure_pursuit.csv"; // the docs benchmark's worst pure pursuit
const JOB = 150_000; // ms: a benchmark or a sweep, on a slow machine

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
  for (const job of await (await page.request.get("/api/jobs")).json()) {
    if (job.state === "queued" || job.state === "running") await page.request.delete(`/api/jobs/${job.id}`);
  }
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

/** The rules of the comparison on show, each as "holds name" or "FAILS name". */
async function rules(page: Page): Promise<string[]> {
  const items = page.getByTestId("comparison").getByTestId("compare-rules").locator("li");
  return (await items.allInnerTexts()).map((text) => text.split(":")[0].replace(/\s+/g, " ").trim());
}

test("opens a benchmark run at a terminal, and compares two of its combinations as vexsim bench compare does", async ({ page }) => {
  // the benchmarks the page reads whole: each once, when it's opened (or picked to compare)
  const reads: string[] = [];
  page.on("request", (request) => {
    const { pathname, search } = new URL(request.url());
    const whole = pathname === "/api/bench/folder" || /^\/api\/results\/bench\/[^/]+$/.test(pathname);
    if (whole && request.method() === "GET") reads.push(`${pathname}${search}`);
  });
  await page.getByTestId("page-bench").click();
  const folder = page.getByTestId("bench-folders").getByTestId("result").filter({ hasText: S_CURVE });
  await expect(folder).toContainText("S-curve under a mid-path shove");
  await expect(folder).toContainText(/7 combinations x 100 seeds in \d+ s/);
  await expect(page.getByTestId("compare-a")).toHaveValue(""); // nothing open: nothing picked, nothing read
  await expect(page.getByTestId("bench-compare")).toContainText("Pick a benchmark to compare.");
  await folder.click();
  await expect(folder).toHaveAttribute("aria-pressed", "true");

  // as a benchmark run here shows: its table, what it assumed, its files and report
  const result = page.getByTestId("bench-result");
  await expect(result.locator(".result-head")).toContainText(`${S_CURVE} · 2 localizers x 5 controllers x 100 seeds: 700 trials in `);
  await expect(page.getByTestId("bench-summary").locator("tbody tr")).toHaveCount(7);
  await expect(page.getByTestId("bench-summary").locator("tbody tr").first().locator("td").nth(1)).toHaveText("77%");
  await expect(page.getByTestId("bench-assumes")).toHaveText(ASSUMING);
  for (const name of ["bench.json", "summary.csv", "trials.csv"]) await expect(result.getByRole("link", { name, exact: true })).toBeVisible();
  const report = await page.getByTestId("bench-report").getAttribute("href");
  expect(report).toContain("/api/bench/file?path=docs%2Fbenchmarks%2Fs_curve_100%2Freport.html");
  expect(await (await page.request.get(report!)).text()).toContain("S-curve under a mid-path shove");
  await expect(result.locator(".command code")).toHaveText(`vexsim bench examples/scenarios/s_curve.yaml --seeds 100 --out ${S_CURVE}`);

  // two of its combinations: A is the one on show, B the same benchmark
  const compare = page.getByTestId("bench-compare");
  await expect(page.getByTestId("compare-a")).toHaveValue(`folder:${S_CURVE}`);
  await expect(page.getByTestId("compare-b")).toHaveValue("");
  await expect(page.getByTestId("compare-run")).toBeDisabled();
  await expect(compare).toContainText("Pick two of its combinations to compare.");
  await page.getByTestId("compare-a-combo").selectOption(RAMSETE);
  await page.getByTestId("compare-b-combo").selectOption(LTV);
  await expect(page.getByTestId("compare-b-combo").locator("option:checked")).toHaveText("LTV (its own localization)");
  await page.getByTestId("compare-run").click();

  // docs/benchmarking.md: LTV is sooner, and stops further from its target by its own account
  const compared = page.getByTestId("comparison");
  await expect(compared).toHaveCount(1);
  await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
  await expect(compared.locator("dd")).toHaveText([`${RAMSETE} (${S_CURVE})`, `${LTV} (${S_CURVE})`]);
  const first = compared.getByTestId("compare-metrics").locator("tbody tr").first();
  await expect(first.locator("td")).toHaveText(["final position error (in)", "1.46", "1.50", "+0.04 [+0.00, +0.07]", "3.19 to 3.12 (-0.07)"]);
  await expect(compared.getByTestId("compare-success")).toHaveText(
    "Success: A 77% [68%, 84%], B 76% [67%, 83%] (Wilson 95%); 1 gained, 2 lost, McNemar p = 1. Cut off, or gave up: A 0, B 0.",
  );
  expect((await rules(page)).filter((rule) => rule.startsWith("FAILS"))).toEqual(["FAILS control error up 0.15 in at most"]);
  expect(reads).toEqual([`/api/bench/folder?path=${encodeURIComponent(S_CURVE)}`]); // (Compare took its combinations from the page)

  // B trades time for accuracy: its time isn't judged, but the rest still is
  await page.getByTestId("compare-trades-time").check();
  await expect(compared).toHaveCount(0); // (what's shown was for the form as it was)
  await page.getByTestId("compare-run").click();
  await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
  expect(await rules(page)).toContain("holds completion time (B trades it for accuracy)");
  expect((await rules(page)).filter((rule) => rule.startsWith("FAILS"))).toEqual(["FAILS control error up 0.15 in at most"]);

  // the comparisons as vexsim bench compare --json writes them
  const downloading = page.waitForEvent("download");
  await page.getByTestId("compare-json").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("comparison.json");
  const [written] = JSON.parse(readFileSync((await download.path())!, "utf-8"));
  expect([written.verdict, written.trades_time, written.success.gained, written.b]).toEqual(["regression", true, 1, `${LTV} (${S_CURVE})`]);

  // an answer that comes once the form has changed is for the form as it was: it isn't shown
  let answer = () => {};
  const held = new Promise<void>((resolve) => {
    answer = () => resolve();
  });
  await page.route("**/api/bench/compare", async (route) => {
    await held;
    await route.continue();
  });
  await page.getByTestId("compare-run").click();
  await expect(page.getByTestId("compare-run")).toHaveText("Comparing…");
  await page.getByTestId("compare-trades-time").uncheck();
  answer();
  await expect(page.getByTestId("compare-run")).toHaveText("Compare");
  await expect(compared).toHaveCount(0);
  await expect(page.getByTestId("compare-json")).toHaveCount(0);
  await page.unroute("**/api/bench/compare");
  await page.getByTestId("compare-run").click(); // and the form's own, asked for, is
  await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
  expect(await rules(page)).toContain("holds completion time up 0.10 s at most");

  // its worst case plays on the field, with its scenario's robot
  await page.getByTestId("watch-worst").first().click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 30_000 });
  await expect(page.getByTestId("timeline")).toContainText(`S-curve under a mid-path shove: the worst of ${PURE_PURSUIT} (seed 96)`);
});

test("benchmarks a scenario: what it assumed, how its trials ended, its log; keeps it; compares it with a folder's", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption("examples/scenarios/s_curve.yaml");
  const scenario = page.getByTestId("scenario-info");
  await expect(page.getByTestId("controller-options").locator("div")).toHaveText(["LTV on drive encoders: odometry = drive", "RAMSETE: ltv = false"]); // (the others have none)
  await scenario.getByLabel("drive encoders + IMU").uncheck();
  for (const name of ["LTV", "LTV on drive encoders", "RAMSETE", "textbook RAMSETE (Python)"]) await scenario.getByLabel(name, { exact: true }).uncheck();
  await page.getByTestId("bench-seeds").fill("2");
  await scenario.getByLabel("Keep the worst cases").uncheck();
  await expect(scenario).toContainText("2 trials");
  await page.getByTestId("bench-run").click();

  const result = page.getByTestId("bench-result");
  await expect(result).toBeVisible({ timeout: JOB });
  await expect(page.getByTestId("bench-assumes")).toHaveText(ASSUMING);
  await expect(page.getByTestId("bench-endings")).toContainText("pure pursuit: SETTLED 2");
  await expect(result.getByRole("link", { name: "bench.json", exact: true })).toBeVisible();
  // the job's log, once it's done
  const log = page.getByTestId("job-log");
  await log.locator("summary").click();
  await expect(log).toContainText("2 trials in");

  // kept from pruning, and still kept when the page comes back
  const saved = page.getByTestId("results").locator("li").first();
  const keep = saved.getByTestId("keep-result");
  await expect(keep).toHaveAttribute("aria-pressed", "false");
  await keep.click();
  await expect(keep).toHaveAttribute("aria-pressed", "true");
  await expect(saved.locator(".tag")).toHaveText("kept");
  await page.reload();
  await page.getByTestId("page-bench").click();
  await expect(page.getByTestId("results").getByTestId("keep-result").first()).toHaveAttribute("aria-pressed", "true");

  // its × asks first: Delete, or Cancel (not a second Keep), which leaves it as it was
  const kept = page.getByTestId("results").locator("li").first();
  await kept.getByRole("button", { name: "×" }).click();
  await expect(kept.getByRole("button")).toHaveText([/^S-curve under a mid-path shove/, "Delete", "Cancel"]);
  await kept.getByRole("button", { name: "Cancel" }).click();
  await expect(kept.getByTestId("keep-result")).toHaveAttribute("aria-pressed", "true");

  // against the folder's benchmark: each combination the two share, paired by seed
  await page.getByTestId("results").getByTestId("result").first().click();
  await expect(page.getByTestId("compare-a")).toHaveValue(/^result:/);
  await page.getByTestId("compare-b").selectOption(`folder:${S_CURVE}`);
  await expect(page.getByTestId("compare-a-combo").locator("option").first()).toHaveText("Each one B has too");
  await page.getByTestId("compare-run").click();
  const compared = page.getByTestId("comparison");
  await expect(compared).toHaveCount(1);
  await expect(compared).toContainText("2 seeds paired (98 that only one side has, left out)");
  await expect(compared.getByTestId("compare-verdict")).toHaveText(/^(Regression|No regression|Improvement)$/);

  // the other way round: A the folder's, its combinations read for it, and B this one
  const here = await page.getByTestId("compare-a").inputValue();
  await page.getByTestId("compare-a").selectOption(`folder:${S_CURVE}`);
  await page.getByTestId("compare-b").selectOption(here);
  await expect(page.getByTestId("compare-a-combo").locator("option")).toHaveCount(8); // each one B has too, or one of its seven
  await page.getByTestId("compare-run").click();
  await expect(compared).toHaveCount(1);
  await expect(compared.locator("dd").first()).toHaveText(`${PURE_PURSUIT} (${S_CURVE})`);
  await expect(compared).toContainText("2 seeds paired (98 that only one side has, left out)");
});

test("a benchmark run at a terminal whose scenario isn't in the folder says why its worst cases can't be watched", async ({ page }) => {
  // in the repository, made by the test and taken away after: a copy of the docs benchmark whose
  // bench.json names a scenario the folder doesn't have
  const made = resolve(WORKSPACE, "bench-e2e");
  rmSync(made, { recursive: true, force: true });
  mkdirSync(made);
  try {
    for (const name of ["trials.csv", WORST]) copyFileSync(resolve(WORKSPACE, S_CURVE, name), join(made, name));
    const settings = JSON.parse(readFileSync(resolve(WORKSPACE, S_CURVE, "bench.json"), "utf-8"));
    writeFileSync(join(made, "bench.json"), JSON.stringify({ ...settings, scenario_path: "elsewhere/s_curve.yaml" }));
    await page.getByTestId("page-bench").click();
    await page.getByTestId("bench-folders").getByTestId("result").filter({ hasText: "bench-e2e" }).click();
    await expect(page.getByTestId("worst-cases").locator("li")).toHaveCount(1);
    await expect(page.getByTestId("worst-no-robot")).toHaveText("Its scenario (elsewhere/s_curve.yaml) isn't in this folder: there's no robot to watch them with.");
    await expect(page.getByTestId("watch-worst")).toBeDisabled();
  } finally {
    rmSync(made, { recursive: true, force: true });
  }
});

/** A benchmark run at a terminal, made up: ten trials of a drive, one of which may have crashed. */
function madeUp(folder: string, ran: { distance?: number; robot?: string; crashed?: number; notes?: string[]; ranking?: string }) {
  rmSync(folder, { recursive: true, force: true });
  mkdirSync(folder);
  const columns = "seed,localizer,controller,success,timed_out,final_error_in,completion_time_s,loc_error_final_in,loc_error_max_in,energy_j,peak_motor_temp_c,error";
  const trials = Array.from({ length: 10 }, (_, seed) =>
    seed === ran.crashed
      ? `${seed},robot code,mine,False,False,nan,nan,nan,nan,nan,nan,"robot code crashed in task 'autonomous': segmentation fault\nlast console lines:\n  | hello"`
      : `${seed},robot code,mine,True,False,0.${seed}5,1.${seed},0.${seed}2,0.${seed}4,3${seed}.5,26.${seed},`,
  );
  writeFileSync(join(folder, "trials.csv"), `${[columns, ...trials].join("\r\n")}\r\n`);
  const settings = {
    "vexsim-bench": 1,
    scenario: "Made up",
    task: { type: "drive", distance_in: ran.distance ?? 24, tolerance_in: 1 },
    seeds: trials.map((_, seed) => seed),
    combinations: [["robot code", "mine"]],
    robot: { path: `robots/${ran.robot ?? "clawbot"}.yaml`, digest: ran.robot ?? "clawbot" },
    field: null,
    rules: null,
    sensor_preset: "default (legacy)",
    disturbances: [],
    time_limit_s: 10,
    settle_window_s: 0.5,
    notes: ran.notes,
    cap_ranking: ran.ranking,
  };
  writeFileSync(join(folder, "bench.json"), JSON.stringify(settings));
}

test("says which trials crashed, what two benchmarks differ in, and why two don't pair", async ({ page }) => {
  // in the repository, made by the test and taken away after
  const folder = (name: string) => resolve(WORKSPACE, `bench-e2e-${name}`);
  try {
    madeUp(folder("a"), {});
    madeUp(folder("b"), { robot: "tank", crashed: 3, notes: ["the GPS on port 15 gets no fix"], ranking: "Ranking unchanged. none: A > B | rated: A > B" });
    madeUp(folder("c"), { distance: 48 });
    await page.getByTestId("page-bench").click();
    await page.getByTestId("bench-folders").getByTestId("result").filter({ hasText: "bench-e2e-b" }).click();
    const row = page.getByTestId("bench-summary").locator("tbody tr").first();
    await expect(row.locator("td").nth(1)).toHaveText("90% (1 crashed)");
    await expect(page.getByTestId("bench-result")).toContainText("10 trials (1 crashed)");
    await expect(page.getByTestId("bench-scenario-note")).toHaveText(["the GPS on port 15 gets no fix"]);
    await expect(page.getByTestId("bench-cap-ranking")).toHaveText("Ranking unchanged. none: A > B | rated: A > B");
    await expect(page.getByTestId("bench-endings").locator("li")).toHaveText([
      "Stopped with an error: mine (its own localization) in 1 of 10 trials (seed 3): robot code crashed in task 'autonomous': segmentation fault",
    ]);

    // against the same trials on another robot: compared, and both said
    await page.getByTestId("compare-a").selectOption("folder:bench-e2e-a");
    await page.getByTestId("compare-b").selectOption("folder:bench-e2e-b");
    await page.getByTestId("compare-run").click();
    const compared = page.getByTestId("comparison");
    await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
    await expect(compared.getByTestId("compare-differs")).toHaveText("The two differ in robot: A robots/clawbot.yaml, B robots/tank.yaml.");
    await expect(compared.getByTestId("compare-success")).toContainText("Stopped with an error: A 0, B 1.");
    expect(await rules(page)).toContain("FAILS no new timeouts or crashes");

    // against another task: not compared, and why
    await page.getByTestId("compare-b").selectOption("folder:bench-e2e-c");
    await page.getByTestId("compare-run").click();
    await expect(page.getByTestId("bench-compare")).toContainText(
      "Couldn't compare them: A and B ran different tasks: A to drive 24 in, tolerance 1 in; B to drive 48 in, tolerance 1 in",
    );
    await expect(compared).toHaveCount(0);
    problems = problems.filter((problem) => !problem.includes("status of 422")); // (the refusal, as the browser notes it)
  } finally {
    for (const name of ["a", "b", "c"]) rmSync(folder(name), { recursive: true, force: true });
  }
});

test("keeps a sweep's result from pruning, and its job's log once it's done", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-sweeps").click();
  const pick = page.getByTestId("sweep-pick");
  await expect(pick).toHaveValue("1239E six-bar on FBLib: RCL + MCL vs odometry"); // (the saved sweeps read: the first is picked)
  await pick.selectOption("");
  await page.getByTestId("sweep-name").fill("Tour, kept");
  await page.getByTestId("sweep-editor").getByLabel("Tour (Python)").check();
  await page.getByTestId("sweep-seeds").fill("1");
  await page.getByTestId("sweep-seconds").fill("4");
  await page.getByTestId("sweep-run").click();
  await expect(page.getByTestId("sweep-result").getByRole("link", { name: "trials.csv" })).toBeVisible({ timeout: JOB });

  const log = page.getByTestId("job-log");
  await expect(log.locator("summary")).toHaveText(/^Log \(\d+ lines\)$/);
  const saved = page.getByTestId("results").locator("li").filter({ hasText: "Tour, kept" }).first();
  await saved.getByTestId("keep-result").click();
  await expect(saved.getByTestId("keep-result")).toHaveAttribute("aria-pressed", "true");
  await expect(saved.locator(".tag")).toHaveText("kept");
  const listed = (await (await page.request.get("/api/results/sweeps")).json()) as { title: string; kept?: boolean }[];
  expect(listed.find((r) => r.title === "Tour, kept")?.kept).toBe(true);
});

test("a scenario grid measures the spread for each robot and the pooled trials", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption("examples/scenarios/robot_consistency.yaml");
  await expect(page.getByTestId("bench-seeds")).toHaveValue("100");
  await expect(page.getByTestId("bench-seeds")).toBeDisabled();
  await page.getByTestId("bench-run").click();
  const spread = page.getByTestId("robot-spread");
  await expect(spread).toBeVisible({ timeout: JOB });
  await expect(spread.locator("tbody tr")).toHaveCount(11);
  await expect(spread.locator("tbody tr").first()).toContainText("Pooled");
  await expect(page.getByTestId("bench-result").getByRole("link", { name: "robot_spread.csv" })).toBeVisible();
});

test("reports the measured CPU budget for PROS combinations", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption("examples/scenarios/1239e_six_bar_fblib_turn_90.yaml");
  await page.getByTestId("bench-seeds").fill("1");
  const workers = page.getByLabel("Workers");
  const usual = Number(await workers.getAttribute("placeholder"));
  await page.getByLabel("Measure Brain CPU for PROS runs").check();
  expect(Number(await workers.getAttribute("placeholder"))).toBeLessThanOrEqual(usual); // half the cores
  await page.getByLabel("Keep the worst cases").uncheck();
  await page.getByTestId("bench-run").click();
  const result = page.getByTestId("cpu-budget");
  await expect(result).toBeVisible({ timeout: JOB });
  await expect(result.locator("tbody tr")).toHaveCount(3);
  await expect(result).toContainText("cheapest near best");
  await expect(result).toContainText("In brackets: for a Brain 15 and 35 times slower than this computer, in place of 25.");
  await expect(result.locator("tbody tr").first().locator("td").nth(1)).toHaveText(/^[\d.]+ \[[\d.]+,\s[\d.]+\]$/);
  await expect(page.getByTestId("bench-result").getByRole("link", { name: "cpu_trials.csv" })).toBeVisible();
});
