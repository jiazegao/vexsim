import { copyFileSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { removeFolder, writeWorkspaceFile } from "./fixtures";

// Phase 27.5: the Bench page as vexsim bench and vexsim bench compare have it. A benchmark run at a
// terminal into the folder (docs/benchmarks/s_curve_100, `vexsim bench examples/scenarios/s_curve.yaml
// --seeds 100`) opens on the page; two combinations compare, paired by seed, with the command's
// verdict; a benchmark run here says what it assumed and how its trials ended, and is kept from
// pruning; a finished job's log stays to read. Its other options are asked for here too: motor
// rules, a grid of robots by runs, and its robot code's time on a Brain.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
const S_CURVE = "docs/benchmarks/s_curve_100";
const PURE_PURSUIT = "tracking wheels + IMU / pure pursuit";
const RAMSETE = "robot code / RAMSETE";
const LTV = "robot code / LTV";
const ASSUMING = "Assuming motor.zero_voltage: brake_mode, motor.hold_target: command, motor.voltage_cap: none (not measured on a robot)";
const WORST = "worst_tracking_wheels_imu__pure_pursuit.csv"; // the docs benchmark's worst pure pursuit
const JOB = 150_000; // ms: a benchmark or a sweep, on a slow machine
const SET = "bench-e2e-set"; // in the repository, made by a test and taken away after: its scenario, robot...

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

test.afterAll(() => removeFolder(SET));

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
  const ltv = page.getByTestId("bench-summary").getByRole("row", { name: "LTV (its own localization)" }).locator("td");
  await expect(ltv.nth(4)).toHaveText("3.38 / 3.46"); // its time, and in how long 95 of 100 had ended
  await expect(ltv.nth(7)).toHaveText("0.7%");
  await expect(page.getByTestId("bench-assumes")).toHaveText(ASSUMING);
  await expect(page.getByTestId("bench-ran")).toHaveText("Sensor preset: default (legacy) · 15 s check: off");
  // all it ran with, and all it measured
  await page.getByTestId("bench-settings").locator("summary").click();
  await expect(page.getByTestId("bench-settings")).toContainText("100 (0 to 99)");
  await expect(page.getByTestId("bench-settings")).toContainText("LTV on drive encoders (vexsim_motions): b_bar = 2, zeta = 0.7, brake = coast, odometry = drive");
  await page.getByTestId("bench-metrics").locator("summary").click();
  await expect(page.getByTestId("bench-metrics").getByRole("row", { name: /^Energy \(J\)/ }).locator("td").nth(1)).toHaveText("72.40 / 77.19");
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
  await page.getByTestId("compare-a-combo").selectOption(LTV);
  await page.getByTestId("compare-b-combo").selectOption(RAMSETE);
  await expect(page.getByTestId("compare-b-combo").locator("option:checked")).toHaveText("RAMSETE (its own localization)");
  await page.getByTestId("compare-run").click();

  // docs/benchmarking.md: RAMSETE takes longer, and more energy
  const compared = page.getByTestId("comparison");
  await expect(compared).toHaveCount(1);
  await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
  await expect(compared.locator("dd")).toHaveText([`${LTV} (${S_CURVE})`, `${RAMSETE} (${S_CURVE})`]);
  const first = compared.getByTestId("compare-metrics").locator("tbody tr").first();
  await expect(first.locator("td")).toHaveText(["final position error (in)", "1.45", "1.46", "+0.01 [-0.02, +0.04]", "3.22 to 3.09 (-0.13)"]);
  // a share of the run, in percent: in two decimals of a share it read 0.01, 0.05 and +0.05
  const saturated = compared.getByTestId("compare-metrics").getByRole("row", { name: /saturated/ });
  await expect(saturated.locator("td").first()).toHaveText("drive samples saturated (%)");
  await expect(saturated.locator("td").nth(2)).toHaveText("5.43");
  await expect(compared.getByTestId("compare-success")).toHaveText(
    "Success: A 76% [67%, 83%], B 76% [67%, 83%] (Wilson 95%); 0 gained, 0 lost, McNemar p = 1. Cut off, or gave up: A 0, B 0.",
  );
  expect((await rules(page)).filter((rule) => rule.startsWith("FAILS"))).toEqual(["FAILS completion time up 0.10 s at most", "FAILS energy 10% worse at most"]);
  expect(reads).toEqual([`/api/bench/folder?path=${encodeURIComponent(S_CURVE)}`]); // (Compare took its combinations from the page)

  // B trades time for accuracy: its time isn't judged, but the rest still is
  await page.getByTestId("compare-trades-time").check();
  await expect(compared).toHaveCount(0); // (what's shown was for the form as it was)
  await page.getByTestId("compare-run").click();
  await expect(compared.getByTestId("compare-verdict")).toHaveText("Regression");
  expect(await rules(page)).toContain("holds completion time (B trades it for accuracy)");
  expect((await rules(page)).filter((rule) => rule.startsWith("FAILS"))).toEqual(["FAILS energy 10% worse at most"]);

  // the comparisons as vexsim bench compare --json writes them
  const downloading = page.waitForEvent("download");
  await page.getByTestId("compare-json").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("comparison.json");
  const [written] = JSON.parse(readFileSync((await download.path())!, "utf-8"));
  expect([written.verdict, written.trades_time, written.success.gained, written.b]).toEqual(["regression", true, 0, `${RAMSETE} (${S_CURVE})`]);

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
  expect(await rules(page)).toContain("FAILS completion time up 0.10 s at most");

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
    // (what a benchmark run here may have had to say too)
    const said = { no_cpu: "No PROS controllers to profile.", rerun_notes: ["the worst trial of robot code / mine didn't run again: seed 4: stopped"] };
    await page.route("**/api/bench/folder?path=bench-e2e-b", async (route) => {
      const response = await route.fetch();
      await route.fulfill({ response, json: { ...(await response.json()), ...said } });
    });
    await page.getByTestId("page-bench").click();
    await page.getByTestId("bench-folders").getByTestId("result").filter({ hasText: "bench-e2e-b" }).click();
    await expect(page.getByTestId("bench-no-cpu")).toHaveText(said.no_cpu);
    await expect(page.getByTestId("worst-missing")).toHaveText("The worst trial of robot code / mine didn't run again: seed 4: stopped");
    const row = page.getByTestId("bench-summary").locator("tbody tr").first();
    await expect(row.locator("td").nth(1)).toHaveText("90% (1 crashed)");
    await expect(page.getByTestId("bench-result")).toContainText("10 trials (1 crashed)");
    await expect(page.getByTestId("bench-scenario-note")).toHaveText(["the GPS on port 15 gets no fix"]);
    await expect(page.getByTestId("bench-cap-ranking").locator("div")).toHaveText(["Ranking unchanged.", "none: A > B", "rated: A > B"]);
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

test("shows the last of two benchmarks opened, whichever answers first", async ({ page }) => {
  const folder = (name: string) => resolve(WORKSPACE, `bench-e2e-${name}`);
  let answer = () => {};
  const held = new Promise<void>((resolve) => {
    answer = () => resolve();
  });
  try {
    madeUp(folder("slow"), {});
    madeUp(folder("quick"), {});
    await page.route("**/api/bench/folder?path=bench-e2e-slow", async (route) => {
      await held;
      await route.continue();
    });
    await page.getByTestId("page-bench").click();
    const listed = page.getByTestId("bench-folders").getByTestId("result");
    await listed.filter({ hasText: "bench-e2e-slow" }).click();
    await listed.filter({ hasText: "bench-e2e-quick" }).click();
    const head = page.getByTestId("bench-result").locator(".result-head");
    await expect(head).toContainText("bench-e2e-quick");
    const late = page.waitForResponse("**/api/bench/folder?path=bench-e2e-slow");
    answer();
    await (await late).finished();
    await page.evaluate(() => new Promise((done) => setTimeout(done))); // (what it brings is drawn by then)
    await expect(head).toContainText("bench-e2e-quick");
    await expect(listed.filter({ hasText: "bench-e2e-quick" })).toHaveAttribute("aria-pressed", "true");
  } finally {
    answer();
    for (const name of ["slow", "quick"]) rmSync(folder(name), { recursive: true, force: true });
  }
});

test("runs a grid of its own under motor rules of its own, and says all vexsim bench prints of it", async ({ page }) => {
  test.setTimeout(JOB + 60_000);
  // a robot whose own rules its 66 W drive breaks, on a field that each seed lays out anew, under
  // both voltage caps; and a grid of 1,600, which the page couldn't run and didn't say why
  removeFolder(SET);
  writeWorkspaceFile(`${SET}/robot.yaml`, `${readFileSync(resolve(WORKSPACE, "examples/robots/full_omni_6m.yaml"), "utf-8")}\nrules: override\noverrides: {thermal.initial_c: 45}\n`);
  const seeds = JSON.stringify(Array.from({ length: 40 }, (_, seed) => seed));
  const scenario = `name: "Grid, made by a test"
robot: robot.yaml
field: ../examples/fields/override_2026-27.yaml
start: {x: -59, y: -36}
time_limit_s: 4
check_awp: true
task: {type: drive, distance_in: 20}
assume: {voltage_cap: [none, rated]}
randomize: {element_offset_in: 1, field_size_in: 141}
robot_seeds: ${seeds}
run_seeds: ${seeds}
localizers: [tracking wheels + IMU]
controllers: [{name: Trapezoid, kind: profiled_trapezoid}, {name: S-curve, kind: profiled_scurve}]
`;
  writeWorkspaceFile(`${SET}/grid.yaml`, scenario);
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption(`${SET}/grid.yaml`);
  const bench = page.getByTestId("bench-page");
  await expect(bench).toContainText("override R11a drive 66 W exceeds 55 W"); // as the command refuses it
  await expect(page.getByTestId("bench-run")).toHaveCount(0);
  await page.getByTestId("bench-rules").selectOption("pinnacle");
  await expect(page.getByTestId("scenario-rules")).toHaveText("pinnacle (66 W total, 66 W drive)");
  await expect(page.getByTestId("bench-rules").locator("option").first()).toHaveText("The scenario's own (override)");
  await expect(page.getByTestId("scenario-awp")).toHaveText("on: each trial is watched to 15 s, and checked there");
  await expect(bench).not.toContainText("R11a");

  // the scenario's own grid, which would run; and one of its own
  const [trials, count, why, run] = ["bench-trials", "bench-count", "bench-why", "bench-run"].map((id) => page.getByTestId(id));
  await expect(trials.locator("option:checked")).toHaveText("The scenario's grid: 40 robots × 40 runs");
  await expect(count).toHaveText("6,400 trials"); // (two controllers, under two caps)
  await expect(run).toBeEnabled();
  await trials.selectOption("grid");
  const [robots, runs] = [page.getByTestId("bench-robot-seeds"), page.getByTestId("bench-run-seeds")];
  await expect(robots).toHaveValue("0-39");
  await robots.fill("0-100");
  await runs.fill("0-99");
  await expect(why).toHaveText("10,100 trials of each combination: this page holds 10,000 trials at most (vexsim bench, at a terminal, as many as you like).");
  await expect(run).toBeDisabled();
  await robots.fill("1, two");
  await expect(why).toContainText('"two" isn\'t');
  await robots.fill("0, 1");
  await runs.fill("5-6");
  // left out, and still left out once the rules have been tried another way
  const controllers = page.getByTestId("bench-controllers");
  for (const name of ["S-curve [cap=none]", "S-curve [cap=rated]"]) await controllers.getByLabel(name, { exact: true }).uncheck();
  await page.getByTestId("bench-rules").selectOption("override");
  await expect(run).toHaveCount(0);
  await page.getByTestId("bench-rules").selectOption("pinnacle");
  await expect(controllers.getByLabel("S-curve [cap=none]", { exact: true })).not.toBeChecked();
  await expect(count).toHaveText("8 trials");
  await page.getByTestId("bench-workers").fill("2");
  await run.click();

  // what the command prints above its table
  const result = page.getByTestId("bench-result");
  await expect(result).toBeVisible({ timeout: JOB });
  await expect(page.getByTestId("bench-ran")).toHaveText("Motor rules: pinnacle (66 W total, 66 W drive) · Sensor preset: default (legacy) · 15 s check: on");
  await expect(page.getByTestId("bench-told")).toHaveText("Motors at the start: 45 °C");
  await expect(page.getByTestId("bench-cap-ranking").locator("div")).toHaveText([/^Ranking \w+ by success, mean final error and mean time\.$/, /^none: tracking wheels \+ IMU \/ Trapezoid$/, /^rated: tracking wheels \+ IMU \/ Trapezoid$/]);
  await expect(result.locator(".command code")).toHaveText(`vexsim bench ${SET}/grid.yaml --robot-seeds 0,1 --run-seeds 5,6 --rules pinnacle --controllers "Trapezoid [cap=none],Trapezoid [cap=rated]" --workers 2`);
  await page.getByTestId("bench-settings").locator("summary").click();
  await expect(page.getByTestId("bench-settings")).toContainText("2 robots × 2 runs (robots 0, 1; runs 5, 6)");
  // each robot's spread, and all of them pooled
  const spread = page.getByTestId("robot-spread").locator("tbody tr");
  await expect(spread).toHaveCount(6);
  await expect(spread.first()).toContainText("Pooled");
  await expect(result.getByRole("link", { name: "robot_spread.csv" })).toBeVisible();

  // its worst case, under the rules it ran with, on the field its trial had
  const trial = /robot \d run \d/.exec(await page.getByTestId("worst-cases").locator("li").first().innerText())![0];
  const replayed = page.waitForResponse("**/replay");
  await page.getByTestId("watch-worst").first().click();
  expect((await (await replayed).json()).tape.scene.field.size).toEqual([141, 141]);
  await expect(page.getByTestId("timeline")).toContainText(`the worst of tracking wheels + IMU / Trapezoid [cap=none] (${trial})`, { timeout: 30_000 });
  await expect(page.getByTestId("problem")).toHaveCount(0);
  await expect(page.locator(".more-body label").filter({ hasText: "Motor rules" }).locator("select")).toHaveValue("pinnacle"); // the run bar has them too
  await expect(page.getByTestId("console")).toHaveText("The program's output appears here.");
  // its robot changed since: it's drawn as it is now, and that's said
  const robot = resolve(WORKSPACE, SET, "robot.yaml");
  writeFileSync(robot, readFileSync(robot, "utf-8").replace("mass_kg: 6.5", "mass_kg: 6"));
  await page.getByTestId("page-bench").click();
  await page.getByTestId("watch-worst").first().click();
  await expect(page.getByTestId("console")).toHaveText("vexsim: the robot's file has changed since: it's drawn as it is now");
  problems = problems.filter((problem) => !problem.includes("status of 422")); // (the robot refused, as the browser notes it)
});

test("says what would stop a trial before the first: what no trial could have at once, a localizer its robot hasn't if it's to run", async ({ page }) => {
  test.setTimeout(JOB);
  removeFolder(SET);
  writeWorkspaceFile(`${SET}/robot.yaml`, readFileSync(resolve(WORKSPACE, "examples/robots/full_omni_6m.yaml"), "utf-8"));
  const scenario = (lifted: number) => `name: "Asking, made by a test"
robot: robot.yaml
time_limit_s: 1
task: {type: drive, distance_in: 6}
disturbances: [{type: tracking_wheel_liftoff, at_s: 0.1, duration_s: 0.2, port: ${lifted}}]
localizers: [tracking wheels + IMU, tracking wheels + IMU + GPS]
`;
  writeWorkspaceFile(`${SET}/asking.yaml`, scenario(13));
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption(`${SET}/asking.yaml`);
  const bench = page.getByTestId("bench-page");
  await expect(bench).toContainText("port 13 isn't one of the robot's rotation sensors (11, 12)");
  await expect(page.getByTestId("bench-run")).toHaveCount(0);

  // put right: a localizer the robot can't have stops it only if it's to run
  writeWorkspaceFile(`${SET}/asking.yaml`, scenario(11));
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("bench-seeds").fill("1");
  await page.getByTestId("bench-run").click();
  await expect(bench).toContainText("the robot has no 'tracking wheels + IMU + GPS' localizer (its baselines: ");
  await expect(bench).not.toContainText("Running Asking");
  await page.getByTestId("bench-localizers").getByLabel("tracking wheels + IMU + GPS", { exact: true }).uncheck();
  await page.getByTestId("bench-run").click();
  await expect(page.getByTestId("bench-result")).toBeVisible({ timeout: JOB });
  await expect(bench).not.toContainText("localizer (its baselines");
  problems = problems.filter((problem) => !problem.includes("status of 422")); // (refused, as the browser notes it)
});

test("measures its robot code's CPU time, or charges it, and holds each setting to its limits", async ({ page }) => {
  test.setTimeout(3 * JOB);
  const PROGRAM = "1239e_six_bar_fblib";
  const KERNELS = ["trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3"];
  removeFolder(SET);
  // a calibration session whose CPU test timed a V5 Brain, and what a run of the program was measured at
  const times = KERNELS.map((kernel, i) => `# cpu_${kernel}: ${50 + 10 * i}`);
  writeWorkspaceFile(`${SET}/timed/runs/cpu.csv`, ["# vexsim-log: 2", "# program: vexsim calibration", "# test: cpu", "# run: 1", "# ended: finished", "# cpu_source: v5", ...times, "time_ms,m1_deg", "0,0", "10,0", ""].join("\n"));
  writeWorkspaceFile(`${SET}/timed/session.yaml`, "robot: Omni\nfield: V5RC field (empty)\nruns:\n- {file: cpu.csv, test: cpu, run: 1, name: cpu, started_ms: 0, ended: finished, quality: good, use: true}\n");
  const costs = {
    mode: "measure", source: "uncalibrated estimate (PLAN.md)", factor: 25, band: [15, 35], ratios: {}, host_kernels_us: { trig: 1 }, duration_s: 1, tasks: [], total_pct: 1,
    made_from: { program: PROGRAM, build: "0", robot: "r", mode: "autonomous", settings: {} }, costs: [{ name: "control", loop: 1, slices: [[100]] }],
  }; // prettier-ignore
  writeWorkspaceFile(`${SET}/cpu.json`, JSON.stringify(costs, null, 1));
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("page-bench").click();
  await page.getByTestId("bench-scenario").selectOption("examples/scenarios/1239e_six_bar_fblib_turn_90.yaml");
  const [cpu, workers] = [page.getByTestId("bench-cpu"), page.getByTestId("bench-workers")];
  const controllers = page.getByTestId("bench-controllers");
  const [result, budget, command] = [page.getByTestId("bench-result"), page.getByTestId("cpu-budget"), page.getByTestId("bench-result").locator(".command code")];
  await expect(cpu).toHaveValue("");
  const usual = Number(await workers.getAttribute("placeholder"));
  await cpu.selectOption("measure");
  expect(Number(await workers.getAttribute("placeholder"))).toBeLessThanOrEqual(usual); // half the cores
  await page.getByTestId("bench-seeds").fill("1");
  await page.getByTestId("bench-first-seed").fill("3");
  await page.getByTestId("bench-worst").uncheck();
  // robot code localizes itself: only a controller in Python needs a localizer
  await page.getByTestId("bench-localizers").getByRole("checkbox").uncheck();
  await expect(page.getByTestId("bench-why")).toHaveText("Pick a localizer for the controllers to go by.");
  await controllers.getByLabel("vexsim's turn (Python)").uncheck();
  await expect(page.getByTestId("bench-count")).toHaveText("3 trials");
  await page.getByTestId("bench-cpu-factor").fill("0");
  await expect(page.getByTestId("bench-why")).toHaveText("How many times slower a Brain is must be a number more than 0.");
  await page.getByTestId("bench-cpu-factor").fill("");
  await page.getByTestId("bench-run").click();
  await expect(budget).toBeVisible({ timeout: JOB });
  await expect(budget.locator("tbody tr")).toHaveCount(3);
  await expect(budget).toContainText("cheapest near best");
  await expect(budget).toContainText("60% total budget · control response under 2 ms · within 0.1 in of the lowest p95.");
  await expect(budget).toContainText("In brackets: for a Brain 15 and 35 times slower than this computer, in place of 25.");
  await expect(budget.locator("tbody tr").first().locator("td").nth(1)).toHaveText(/^[\d.]+ \[[\d.]+,\s[\d.]+\]$/);
  await expect(result.getByRole("link", { name: "cpu_trials.csv" })).toBeVisible();
  const names = "FBLib as it is,FBLib kD 8,FBLib kP 240";
  const asked = "vexsim bench examples/scenarios/1239e_six_bar_fblib_turn_90.yaml --seeds 1 --first-seed 3";
  await expect(command).toHaveText(`${asked} --controllers "${names}" --cpu measure --no-worst`);

  // by a Brain that a session timed, each setting held to limits of its own
  for (const name of ["FBLib kD 8", "FBLib kP 240"]) await controllers.getByLabel(name).uncheck();
  await page.getByTestId("bench-cpu-session").selectOption(`${SET}/timed`);
  await expect(page.getByTestId("bench-cpu-factor")).toBeDisabled(); // (the session says)
  await page.getByTestId("bench-cpu-budget").fill("40");
  await page.getByTestId("bench-cpu-epsilon").fill("0.2");
  await page.getByTestId("bench-cpu-control").fill("3");
  await page.getByTestId("bench-run").click();
  await expect(command).toHaveText(`${asked} --controllers "FBLib as it is" --cpu measure --cpu-session ${SET}/timed --cpu-budget 40 --cpu-epsilon 0.2 --cpu-control-ms 3 --no-worst`, { timeout: JOB });
  await expect(budget.locator("h3")).toHaveText("Brain CPU · V5 session");
  await expect(budget).toContainText("40% total budget · control response under 3 ms · within 0.2 in of the lowest p95.");

  // charged with what one run was measured at, as if on another Brain: nothing to charge, nothing run
  await cpu.selectOption("charge");
  await expect(page.getByTestId("bench-why")).toHaveText("Pick the CPU costs to charge: a run that was measured, or a file of them.");
  await expect(page.getByTestId("bench-run")).toBeDisabled();
  await page.getByTestId("bench-cpu-costs").selectOption(`${SET}/cpu.json`);
  await page.getByTestId("bench-cpu-factor").fill("30");
  await page.getByTestId("bench-run").click();
  await expect(command).toHaveText(`${asked} --controllers "FBLib as it is" --cpu charge --cpu-costs ${SET}/cpu.json --cpu-factor 30 --cpu-budget 40 --cpu-epsilon 0.2 --cpu-control-ms 3 --no-worst`, { timeout: JOB });
  await expect(budget.locator("h3")).toHaveText("Brain CPU · recorded • uncalibrated estimate (PLAN.md)");
  // (the one task those costs have isn't the program's: what its tasks cost isn't known)
  await expect(budget).toContainText("no recorded cost for ");
  await expect(budget).toContainText("No setting with every seed's result, every task's cost and a known control response met both limits");

  // another program's: said before it's built; and refused, or gone, without what the last one said
  writeWorkspaceFile(`${SET}/theirs.json`, JSON.stringify({ ...costs, made_from: { ...costs.made_from, program: "somebody_else" } }, null, 1));
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("bench-cpu-costs").selectOption(`${SET}/theirs.json`);
  await expect(page.getByTestId("bench-cpu-theirs")).toHaveText("These are somebody_else's: no other program can be charged with them.");
  await page.getByTestId("bench-run").click();
  const bench = page.getByTestId("bench-page");
  await expect(bench).toContainText("theirs.json was recorded from somebody_else", { timeout: JOB });
  rmSync(resolve(WORKSPACE, SET, "theirs.json"));
  await page.getByRole("button", { name: "Refresh" }).click();
  await expect(page.getByTestId("bench-cpu-costs").locator("option:checked")).toHaveText(`${SET}/theirs.json (not found)`);
  await page.getByTestId("bench-run").click();
  await expect(bench).toContainText(`CPU costs not found: ${SET}/theirs.json`);
  await expect(bench).not.toContainText("was recorded from somebody_else");
  problems = problems.filter((problem) => !problem.includes("status of 422")); // (refused, as the browser notes it)

  // and none of it for controllers in Python alone
  await controllers.getByLabel("FBLib as it is").uncheck();
  await controllers.getByLabel("vexsim's turn (Python)").check();
  await expect(page.getByTestId("bench-cpu-none")).toContainText("None of the controllers picked is robot code");
});
