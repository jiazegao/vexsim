import { copyFileSync, mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { dirname, join, relative, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { RUNS, TOKEN } from "../playwright.config";

// Phase 27.2: a run's files. What a run's code wrote to its SD card, listed with what each file
// is (from the timeline and from the Runs list): each to download, a log to play on the field,
// follow and fit.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
const MCL_LOG = join(WORKSPACE, "examples/logs/left40_simulated.1239e"); // a simulated 1239E run's
const TOUR = "Tour (Python)";
const REPLAY = "Replay an MCL log (Python tank drive)";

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

/** Run a saved run as fast as it goes, to its end: the id of its recording. */
async function runToTheEnd(page: Page, saved: string): Promise<string> {
  await page.getByTestId("config").selectOption(saved);
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("shown-run")).toHaveText(saved, { timeout: 60_000 });
  const runs = (await (await page.request.get("/api/runs")).json()) as { id: string; name: string }[];
  expect(runs[0].name).toBe(saved);
  return runs[0].id;
}

test("lists what a run's code wrote to its card: each file downloads, and a log plays, is followed and replays", async ({ page }) => {
  test.setTimeout(180_000);
  const id = await runToTheEnd(page, TOUR);
  // as robot code writes them under /usd/ (1239E's MCL log, a file of its own)
  copyFileSync(MCL_LOG, join(RUNS, id, "sd", "mcl_log1.1239e"));
  copyFileSync(join(WORKSPACE, "examples/programs/tour.py"), join(RUNS, id, "sd", "notes.txt"));
  const log = `.vexsim/runs/${id}/sd/mcl_log1.1239e`;

  // the timeline's Files: each file, what it is, and what can be done with it
  const files = page.getByTestId("run-files");
  await files.click();
  const menu = page.getByTestId("item-menu");
  await expect(menu.getByRole("group")).toHaveCount(2);
  const mcl = menu.getByRole("group", { name: /^mcl_log1\.1239e/ });
  await expect(mcl).toContainText("MCL log: 5 sensors, starts at (59.9, 0.0)");
  await expect(mcl.getByRole("menuitem")).toHaveText(["Play on the field", "Follow it", "Download"]);
  await expect(menu.getByRole("group", { name: /^notes\.txt/ }).getByRole("menuitem")).toHaveText(["Download"]);
  const downloading = page.waitForEvent("download");
  await page.getByTestId("download-sd/mcl_log1.1239e").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("mcl_log1.1239e");
  expect(readFileSync((await download.path())!, "utf-8")).toBe(readFileSync(MCL_LOG, "utf-8"));
  await expect(menu).toHaveCount(0); // done: the menu goes

  // followed: the run set up to follow it, from where it starts
  await files.click();
  await page.getByTestId("follow-sd/mcl_log1.1239e").click();
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("follow")).toHaveValue(log);
  await expect(page.getByTestId("follow").locator("option:checked")).toHaveText(/^mcl_log1\.1239e \(the run at /);
  expect(Number(await page.getByLabel("Start x (in)").inputValue())).toBeCloseTo(59.87, 2);

  // played on the field, then replayed beside it: a run that follows it, from where it starts
  await files.click();
  await page.getByTestId("play-sd/mcl_log1.1239e").click();
  await expect(page.getByTestId("logbar")).toContainText("502 updates over 15.0 s");
  await page.getByTestId("replay-with").selectOption(REPLAY);
  await page.getByTestId("replay-log").click();
  await expect(page.getByTestId("shown-run")).toHaveText(`${REPLAY} · mcl_log1.1239e`, { timeout: 90_000 });
  const replay = (await (await page.request.get("/api/runs")).json())[0];
  expect(replay.spec.follow.log).toBe(log);
  expect(replay.follow_start).toBeGreaterThanOrEqual(0);

  // the same files from the Runs list; a run whose code wrote nothing says so
  await page.getByTestId("tab-runs").click();
  const row = (run: string) => page.locator(`[data-testid="recorded-run"][data-run="${run}"]`);
  await row(id).getByTestId("list-run-files").click();
  await expect(menu.getByRole("group")).toHaveCount(2);
  await page.keyboard.press("Escape");
  await expect(menu).toHaveCount(0);
  await row(replay.id).getByTestId("list-run-files").click();
  await expect(menu.getByTestId("run-files-none")).toHaveText("No files");
});

test("plays and follows a run's log with the run's robot, whichever the run bar has now", async ({ page }) => {
  test.setTimeout(120_000);
  const id = await runToTheEnd(page, TOUR); // on the full omni robot
  // as robot code writes it on its card: a routine's log, with the pose its code logged
  const rows = Array.from({ length: 50 }, (_, i) => `${i * 10},12800,-60,${(i * 0.5).toFixed(1)},90,${400 + i}`);
  const log = ["# vexsim-log: 2", "# name: Left 40", "time_ms,battery_mv,pose_odom_x_in,pose_odom_y_in,pose_odom_theta_deg,d13_mm", ...rows].join("\n");
  writeFileSync(join(RUNS, id, "sd", "vexsim_0001_left_40.csv"), `${log}\n`);
  await page.getByTestId("robot").selectOption("examples/robots/traction_6m.yaml"); // another robot since
  const robotOf = async (click: () => Promise<void>) => {
    const asked = page.waitForRequest((request) => request.url().includes("/api/robotlog?"));
    await click();
    return new URL((await asked).url()).searchParams.get("robot");
  };
  const files = async () => {
    await page.getByTestId("tab-runs").click();
    await page.locator(`[data-testid="recorded-run"][data-run="${id}"]`).getByTestId("list-run-files").click();
    await expect(page.getByTestId("item-menu").getByRole("group", { name: /^vexsim_0001_left_40\.csv: robot log: Left 40/ }).getByRole("menuitem")).toHaveText([
      "Play on the field",
      "Follow it",
      "Quick fit",
      "Download",
    ]);
  };
  await files();
  expect(await robotOf(() => page.getByTestId("play-sd/vexsim_0001_left_40.csv").click())).toBe("examples/robots/full_omni_6m.yaml");
  await expect(page.getByTestId("logbar")).toBeVisible();
  await files();
  expect(await robotOf(() => page.getByTestId("follow-sd/vexsim_0001_left_40.csv").click())).toBe("examples/robots/full_omni_6m.yaml");
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("follow")).toHaveValue(`.vexsim/runs/${id}/sd/vexsim_0001_left_40.csv`);
});

test("takes a folder of the workspace's for the run's card, in the run and its command", async ({ page }, testInfo) => {
  test.setTimeout(120_000);
  await page.getByTestId("config").selectOption(TOUR);
  await page.locator("details.more:not(.settings) summary").click();
  const sd = page.getByTestId("sd");
  await expect(sd).toHaveValue(""); // a fresh card each run, as the saved run has it
  const card = relative(WORKSPACE, testInfo.outputPath("card")).split("\\").join("/"); // inside the workspace, cleaned each run
  await sd.fill(card);
  await expect(page.locator(".changed")).toHaveCount(1); // no longer the saved run as it is
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("command")).toHaveAttribute("data-command", `vexsim run examples/robots/full_omni_6m.yaml --program examples/programs/tour.py --sd ${card}`);
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });
  const run = (await (await page.request.get("/api/runs")).json())[0];
  expect(run.spec.sd).toBe(card);
  await page.getByTestId("run-files").click(); // its card was the folder, not its own
  await expect(page.getByTestId("item-menu")).toContainText(`Its SD card was the folder ${card}`);
  await expect(page.getByTestId("run-files-none")).toHaveText("No files");
});

test("logs the robot's sensors when asked: the log is among the run's files, and quick-fits as a real robot's does", async ({ page }) => {
  test.setTimeout(300_000);
  await page.getByTestId("config").selectOption(TOUR);
  await page.locator("details.more:not(.settings) summary").click();
  const box = page.getByTestId("robot-log");
  await expect(box).not.toBeChecked();
  await box.check();
  const id = await runToTheEnd(page, TOUR);
  const log = page.getByTestId("item-menu").getByRole("group", { name: /^robot_log\.csv/ });
  await page.getByTestId("run-files").click();
  await expect(log).toContainText("robot log: tour in vexsim");
  // what a real robot's logger writes, and no more: no pose of its code's to play or follow
  await expect(log.getByRole("menuitem")).toHaveText(["Quick fit", "Download"]);

  // the quick fit, with it and the run's robot picked: one parameter, briefly
  await page.getByTestId("fit-robot_log.csv").click();
  await expect(page.getByTestId("page-calibrate")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId("calibrate-log")).toHaveValue(`.vexsim/runs/${id}/robot_log.csv`);
  await expect(page.getByTestId("calibrate-robot")).toHaveValue("examples/robots/full_omni_6m.yaml");
  const fit = page.getByTestId("fit");
  await fit.getByLabel(/longitudinal_mu/).uncheck();
  await fit.getByLabel(/rolling_resistance/).uncheck();
  await fit.getByLabel("Iterations, at most").fill("2");
  await page.getByTestId("calibrate-run").click();
  await expect(page.getByTestId("calibration-result")).toBeVisible({ timeout: 240_000 });
  await expect(page.getByTestId("fitted")).toContainText("wheel.omni.lateral_mu");

  // the switch stays as it was set, for the next run
  await page.reload();
  await page.getByTestId("page-simulate").click();
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("robot-log")).toBeChecked();
});

test("restarts with the robot-log switch as it is now: ticked since the run, the run again logs its robot's sensors", async ({ page }) => {
  test.setTimeout(180_000);
  const runs = async () => (await (await page.request.get("/api/runs")).json()) as { id: string }[];
  const filesOf = async (id: string) => {
    await page.getByTestId("tab-runs").click();
    await page.locator(`[data-testid="recorded-run"][data-run="${id}"]`).getByTestId("list-run-files").click();
    const menu = page.getByTestId("item-menu");
    await expect(menu).toBeVisible();
    const names = await menu.getByRole("group").evaluateAll((groups) => groups.map((g) => g.getAttribute("aria-label") ?? ""));
    await page.keyboard.press("Escape");
    return names;
  };
  const restarted = async (before: string) => {
    await page.getByTestId("restart").click();
    await expect.poll(async () => (await runs())[0].id, { timeout: 90_000 }).not.toBe(before);
    return (await runs())[0].id;
  };
  const first = await runToTheEnd(page, TOUR); // the switch off, as a new browser has it
  expect(await filesOf(first)).toEqual([]);
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("robot-log").check();
  const logged = await restarted(first);
  expect(await filesOf(logged)).toEqual([expect.stringMatching(/^robot_log\.csv: robot log: tour in vexsim/)]);
  await page.getByTestId("robot-log").uncheck(); // and unticked: not logged
  expect(await filesOf(await restarted(logged))).toEqual([]);
});

test("saves a run's console, its motions and its program's settings as the command writes them", async ({ page }, testInfo) => {
  test.setTimeout(120_000);
  const id = await runToTheEnd(page, TOUR);
  const saved = async (testid: string) => {
    const downloading = page.waitForEvent("download");
    await page.getByTestId(testid).click();
    const download = await downloading;
    return { name: download.suggestedFilename(), text: readFileSync((await download.path())!, "utf-8") };
  };
  // the console, as `vexsim run --headless > run.txt` saves it
  const console = await saved("save-console");
  expect(console.name).toBe(`${id}-console.txt`);
  expect(console.text).toContain("autonomous start");
  // the motions, as `vexsim run --motions` writes them
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("save-console")).toHaveCount(0); // (each tab its own)
  const motions = await saved("motions-json");
  expect(motions.name).toBe(`${id}-motions.json`);
  const report = JSON.parse(motions.text);
  expect(report.motions).toHaveLength(8);
  expect(report.periods.map((p: { name: string }) => p.name)).toEqual(["initialize", "autonomous"]);

  // a program's settings, as `vexsim run --settings` writes them: each with its code's value
  const program = testInfo.outputPath(`says-${Date.now()}.py`); // inside the workspace, cleaned each run
  mkdirSync(dirname(program), { recursive: true });
  writeFileSync(program, `from vexsim.api import delay\n\n\ndef initialize(bot):\n    bot.setting("SAID_KP", 2.5, group="Drive")\n    yield delay(10)\n\n\ndef autonomous(bot):\n    yield delay(50)\n`);
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("program").selectOption(relative(WORKSPACE, program).split("\\").join("/"));
  const settings = page.getByTestId("settings");
  await expect(settings.locator("summary")).toHaveText("Settings", { timeout: 60_000 });
  await settings.locator("summary").click();
  const file = await saved("settings-json");
  expect(file.name).toMatch(/^says-\d+-settings\.json$/);
  expect(JSON.parse(file.text)).toEqual({ settings: [{ name: "SAID_KP", kind: "number", value: "2.5", label: "", group: "Drive", about: "", choices: [] }] });
});
