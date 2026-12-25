import { copyFileSync, existsSync, readFileSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { NEW, NEW_URL, RUNS, TOKEN } from "../playwright.config";
import { removeFolder, writeWorkspaceFile } from "./fixtures";

// Phase 27.6: the Analyze page as the commands are. `vexsim mcl-stats` as the MCL logs tool,
// over the workspace's logs and those a recorded run's code wrote to its SD card; each analysis's
// picture and CSV, as its command's --out and --csv write them; motor curves' samples; each
// tool's last result, there again after a reload; New field, in a folder with none; and a robot
// whose drivetrain is misspelled, listed to fix.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
const LOG = "examples/logs/left40_simulated.1239e"; // a simulated 1239E run's MCL log
const TOUR = "Tour (Python)";
const AGAIN = "analyze-e2e"; // files a test makes in the workspace, and takes away
const ROBOT = "examples/robots/full_omni_6m.yaml";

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

/** What a button saves: the file's name and its bytes. */
async function saved(page: Page, testid: string): Promise<{ name: string; bytes: Buffer }> {
  const downloading = page.waitForEvent("download");
  await page.getByTestId(testid).click();
  const file = await downloading;
  return { name: file.suggestedFilename(), bytes: readFileSync((await file.path())!) };
}

/** A PNG picture's width and height (its header's), or null for what isn't one. */
function pngSize(bytes: Buffer): [number, number] | null {
  const signature = Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);
  return bytes.subarray(0, 8).equals(signature) ? [bytes.readUInt32BE(16), bytes.readUInt32BE(20)] : null;
}

/** A CSV's lines, its header first. */
const lines = (bytes: Buffer) => bytes.toString("utf-8").trimEnd().split("\n");

/** The server's MCL statistics jobs, and what each was asked. */
async function mclJobs(page: Page): Promise<{ id: string; params: Record<string, unknown> }[]> {
  const jobs = (await (await page.request.get("/api/jobs")).json()) as { id: string; kind: string; params: Record<string, unknown> }[];
  return jobs.filter((job) => job.kind === "mcl_stats");
}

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

test("scores MCL logs as vexsim mcl-stats does: the workspace's and a recorded run's, from the list and the log bar", async ({ page }) => {
  test.setTimeout(180_000);
  const id = await runToTheEnd(page, TOUR);
  copyFileSync(join(WORKSPACE, LOG), join(RUNS, id, "sd", "mcl_log1.1239e")); // as robot code writes it under /usd/
  const runLog = `.vexsim/runs/${id}/sd/mcl_log1.1239e`;

  // the log bar's Statistics: the log it plays, scored at once on the Analyze page
  await page.getByTestId(`item-${LOG}`).click();
  await expect(page.getByTestId("logbar")).toContainText("502 updates over 15.0 s");
  await page.getByTestId("log-statistics").click();
  await expect(page.getByTestId("tool-mcl")).toHaveAttribute("aria-selected", "true");
  const summary = page.getByTestId("mcl-summary");
  await expect(summary).toContainText("1 log, 502 updates over 15 s, 2510 readings, the wall stacks' face at 67.4 in.");
  await expect(page.getByTestId(`mcl-log-${LOG}`)).toBeChecked();
  const sensor = page.getByTestId("mcl-sensor");
  await expect(sensor.getByRole("row", { name: "Read nothing (%)" })).toContainText("36.81");
  await expect(sensor.getByRole("row", { name: "Nothing, with confidence 0 (%)" })).toContainText("-"); // not in a log this old
  await expect(page.getByTestId("mcl-filter").getByRole("row", { name: /^Loop period/ })).toContainText("30, 30, 30");
  await expect(page.getByTestId("mcl-confidence").locator("tbody tr")).toHaveCount(5);
  await expect(page.getByTestId("mcl-delay").locator("tbody tr")).toHaveCount(6); // its five sensors, and all of them
  await expect(page.getByTestId("mcl-each")).toHaveCount(0); // one log: nothing more to say of each

  // the run's log, listed beside the workspace's, scored with it: a row each
  await page.getByTestId(`mcl-log-${runLog}`).check();
  await page.getByTestId("run-mcl").click();
  await expect(summary).toContainText("2 logs, 1004 updates over 30.1 s, 5020 readings");
  const each = page.getByTestId("mcl-each").locator("tbody tr");
  await expect(each).toHaveCount(2);
  await expect(each.nth(0)).toContainText(LOG);
  await expect(each.nth(1)).toContainText(/^mcl_log1\.1239e \(the run at /);
  const [table, result] = [await page.getByTestId("mcl-each").boundingBox(), await page.getByTestId("mcl-result").boundingBox()];
  expect(table!.x + table!.width).toBeLessThanOrEqual(result!.x + result!.width); // its long names in the card

  // its numbers, as the command's --json writes them
  const downloading = page.waitForEvent("download");
  await page.getByTestId("mcl-json").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("mcl-stats.json");
  const saved = JSON.parse(readFileSync((await download.path())!, "utf-8"));
  expect([saved.logs, saved.pooled.updates, saved.each[1].log]).toEqual([2, 1004, "mcl_log1.1239e"]);

  // with Analyze on show, a click in the workspace list ticks a log, or leaves it out
  const item = page.getByTestId(`item-${LOG}`);
  await expect(item).toHaveAttribute("aria-pressed", "true");
  await item.click();
  await expect(page.getByTestId(`mcl-log-${LOG}`)).not.toBeChecked();
  await expect(item).toHaveAttribute("aria-pressed", "false");
  await page.getByTestId("mcl-none").click();
  await expect(page.getByTestId("run-mcl")).toBeDisabled();
  await page.getByTestId("tool-motors").click();
  await item.click();
  await expect(page.getByTestId("tool-mcl")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId(`mcl-log-${LOG}`)).toBeChecked();
  await page.getByTestId("mcl-all").click();
  await expect(page.getByTestId(`mcl-log-${runLog}`)).toBeChecked();

  // the wall stacks' face (--stack-face): where the map has them, 60 to 72 in from the middle;
  // Score takes what the browser's range takes
  const face = page.getByTestId("stack-face");
  for (const [inches, ok] of [["50", false], ["60", true], ["72", true], ["80", false]] as const) {
    await face.fill(inches);
    await expect(page.getByTestId("run-mcl")).toBeEnabled({ enabled: ok });
    expect(await face.evaluate((input: HTMLInputElement) => input.checkValidity()), inches).toBe(ok);
  }
  await face.fill("68");
  await page.getByTestId("mcl-log-" + runLog).uncheck();
  await page.getByTestId("run-mcl").click();
  await expect(summary).toContainText("1 log, 502 updates over 15 s, 2510 readings, the wall stacks' face at 68 in.");

  // after a reload, the last scoring is there again, with what it scored
  await page.reload();
  await page.getByTestId("page-analyze").click();
  await page.getByTestId("tool-mcl").click();
  await expect(summary).toContainText("the wall stacks' face at 68 in.");
  await expect(page.getByTestId(`mcl-log-${LOG}`)).toBeChecked();
  await expect(page.getByTestId(`mcl-log-${runLog}`)).not.toBeChecked();
  await expect(face).toHaveValue("68");

  // the log bar's Statistics before Analyze is shown after a reload: scored with that face too
  await page.getByTestId("page-simulate").click();
  await page.reload();
  const before = new Set((await mclJobs(page)).map((job) => job.id));
  await page.getByTestId(`item-${LOG}`).click();
  await page.getByTestId("log-statistics").click();
  await expect.poll(async () => (await mclJobs(page)).filter((job) => !before.has(job.id)).map((job) => job.params.stack_face)).toEqual([68]);
  await expect(summary).toContainText("1 log, 502 updates over 15 s, 2510 readings, the wall stacks' face at 68 in.");
  await expect(face).toHaveValue("68");
});

/** An MCL log as a robot's code would have written it on the run whose telemetry (its CSV) this
 * is: an update every 30 ms from soon after the code first has a pose, with that pose and one
 * sensor's reading, used, 40 in ahead of it. And when its clock started, in seconds of the run. */
function mclLogOf(csv: string): { text: string; started: number } {
  const rows = csv.trimEnd().split("\n").slice(1).map((line) => line.split(",")).filter((row) => Number.isFinite(parseFloat(row[5])));
  const started = Number((Number(rows[0][0]) + 0.23).toFixed(3));
  const lines: string[] = [];
  for (const row of rows.filter((row, k) => Number(row[0]) >= started && k % 3 === 0)) {
    const [t, x, y, heading] = [Number(row[0]) - started, Number(row[5]), Number(row[6]), Number(row[7])];
    const theta = (heading * Math.PI) / 180;
    lines.push(`1016,${x},${y},${theta},63,90,0,0`, "nan,nan", t.toFixed(3), `${x},${y},${theta}`);
    lines.push([1, 1, x, y, 90 - heading, 0, 0, 0, "nan", "nan", "nan", 0, 0, theta, 900, 0, 0, 2048, 0.3, 0, 0, "nan", 0, "nan"].join(","));
  }
  return { text: `${lines.join("\n")}\n`, started };
}

test("scores a run's MCL log against where its robot really was, its start found from the run's telemetry; a workspace's against one picked", async ({ page }) => {
  test.setTimeout(180_000);
  const id = await runToTheEnd(page, TOUR);
  const { text, started } = mclLogOf(await (await page.request.get(`/api/runs/${id}/telemetry.csv`)).text());
  const runLog = `.vexsim/runs/${id}/sd/mcl_log1.1239e`;
  writeFileSync(join(RUNS, id, "sd", "mcl_log1.1239e"), text);
  const jobs = page.waitForResponse((response) => response.url().endsWith("/api/jobs") && response.request().method() === "GET");
  await page.getByTestId("page-analyze").click();
  await page.getByTestId("tool-mcl").click();
  await jobs; // (its last scoring's logs are ticked with them)
  await expect(page.getByTestId(`mcl-log-${runLog}`)).toBeVisible();
  if (await page.getByTestId("mcl-none").isEnabled()) await page.getByTestId("mcl-none").click(); // (the server's last scoring, ticked again)
  await page.getByTestId(`mcl-log-${runLog}`).check();
  await page.getByTestId("run-mcl").click();
  await expect(page.getByTestId("mcl-summary")).toContainText(`1 log, ${text.trimEnd().split("\n").length / 5} updates`);
  await expect(page.getByTestId("mcl-against")).toHaveCount(0); // (not asked)

  // its run's telemetry is known, and says when the log's clock started
  const against = page.getByTestId("mcl-truth");
  await against.check();
  await expect(page.getByTestId("mcl-truth-own")).toBeVisible();
  await expect(page.getByTestId("mcl-truth-log")).toHaveCount(0); // nothing to pick
  const start = page.getByTestId("mcl-start");
  await expect(page.getByTestId("mcl-start-note")).toHaveText(/^Found: \d+\.\d{3} s, where the pose the log has and the one the code reported in the telemetry are nearest \(0\.0\d in apart, on average\)\.$/);
  await expect(start).toHaveValue(""); // (not typed: found, and found again as it's scored)
  const found = Number(await start.getAttribute("placeholder"));
  expect(Math.abs(found - started)).toBeLessThan(0.003);
  await page.getByTestId("run-mcl").click();
  await expect(page.getByTestId("mcl-summary")).toContainText(`against its run's telemetry from ${found} s`);
  const table = page.getByTestId("mcl-against");
  const last = async () => (await mclJobs(page)).at(-1)!.id;
  const truth = (await (await page.request.get(`/api/jobs/${await last()}`)).json()).result.truth;
  await expect(table.getByRole("row", { name: "Off the map from the log's poses" })).toContainText(truth.off_pct.toFixed(2));
  await expect(table.getByRole("row", { name: "Off the map from where the robot really was" })).toContainText(truth.truth_off_pct.toFixed(2));
  expect(truth.off_pct).not.toBe(truth.truth_off_pct); // (its odometry drifts)
  const saved = page.waitForEvent("download");
  await page.getByTestId("mcl-json").click();
  expect(JSON.parse(readFileSync((await (await saved).path())!, "utf-8")).truth).toEqual(truth); // as --json has it

  // a start typed is the one scored with, and kept over what's found
  const typed = String(Number((started - 0.1).toFixed(3)));
  await start.fill(typed);
  await page.getByTestId("run-mcl").click();
  await expect(page.getByTestId("mcl-summary")).toContainText(`against its run's telemetry from ${typed} s`);
  await page.reload();
  await page.getByTestId("page-analyze").click();
  await page.getByTestId("tool-mcl").click();
  await expect(table).toBeVisible(); // the last scoring, with what it was asked
  await expect(against).toBeChecked();
  await expect(page.getByTestId("mcl-start-note")).toContainText(`Found: ${found.toFixed(3)} s`);
  await expect(start).toHaveValue(typed);

  // one log at a time; and a workspace's own log needs its run's telemetry picked
  await page.getByTestId(`mcl-log-${LOG}`).check();
  await expect(start).toHaveCount(0);
  await expect(page.getByTestId("mcl-pane")).toContainText("One log at a time");
  await expect(page.getByTestId("run-mcl")).toBeDisabled();
  await page.getByTestId(`mcl-log-${runLog}`).uncheck();
  await expect(start).toBeDisabled();
  await page.getByTestId("mcl-truth-log").selectOption(`.vexsim/runs/${id}/telemetry.csv.gz`);
  await expect(page.getByTestId("mcl-start-note")).toHaveText(/^Not found: .*of one run.* Type it, if you know it\.$/);
  await expect(page.getByTestId("run-mcl")).toBeDisabled();
  await start.fill("0");
  await expect(page.getByTestId("run-mcl")).toBeEnabled();
});

test("finds a log's start again when its run is made again under the same names", async ({ page }) => {
  test.setTimeout(180_000);
  const id = await runToTheEnd(page, TOUR);
  const first = await (await page.request.get(`/api/runs/${id}/telemetry.csv`)).text();
  const { text, started } = mclLogOf(first);
  // the same run a second later: its telemetry has everything a second on, and its log's clock too
  const [header, ...rows] = first.trimEnd().split("\n");
  const wait = Array.from({ length: 100 }, (_, k) => [(k / 100).toFixed(3), ...rows[0].split(",").slice(1)].join(","));
  const later = [header, ...wait, ...rows.map((row) => [(Number(row.split(",")[0]) + 1).toFixed(3), ...row.split(",").slice(1)].join(","))].join("\n") + "\n";
  const [log, run] = [`${AGAIN}/log.1239e`, `${AGAIN}/run.csv`];
  writeWorkspaceFile(log, text);
  writeWorkspaceFile(run, first);
  try {
    await page.getByRole("button", { name: "Refresh" }).click();
    await page.getByTestId("page-analyze").click();
    await page.getByTestId("tool-mcl").click();
    await expect(page.getByTestId(`mcl-log-${log}`)).toBeVisible();
    if (await page.getByTestId("mcl-none").isEnabled()) await page.getByTestId("mcl-none").click();
    await page.getByTestId(`mcl-log-${log}`).check();
    await page.getByTestId("mcl-truth").check();
    await page.getByTestId("mcl-truth-log").selectOption(run);
    const note = page.getByTestId("mcl-start-note");
    await expect(note).toContainText(`Found: ${started.toFixed(2)}`);
    await page.getByTestId("run-mcl").click();
    const summary = page.getByTestId("mcl-summary");
    await expect(summary).toContainText(`against its run's telemetry from ${started.toFixed(2)}`);
    const off = page.getByTestId("mcl-against").getByRole("row", { name: "Off the map from where the robot really was" }).getByRole("cell");
    const right = (await off.textContent())!;

    writeWorkspaceFile(run, later); // (its log is the same: it counts from when its code opened it)
    await page.getByTestId("run-mcl").click();
    await expect(summary).toContainText(`against its run's telemetry from ${(started + 1).toFixed(2)}`);
    await expect(off).toHaveText(right); // the start before would say the robot was elsewhere
    await page.getByRole("button", { name: "Refresh" }).click();
    await expect(note).toContainText(`Found: ${(started + 1).toFixed(2)}`);
  } finally {
    removeFolder(AGAIN);
  }
});

test("holds the robot to the motor rules picked: one that breaks them isn't driven, and the tool says why", async ({ page }) => {
  await page.getByTestId("page-analyze").click();
  for (const [tool, rules] of [["drift", "drift-rules"], ["odometry", "odometry-rules"]]) {
    await page.getByTestId(`tool-${tool}`).click();
    const pane = page.getByTestId(`${tool}-pane`);
    await pane.getByTestId("analyze-robot").selectOption(ROBOT);
    await page.getByTestId(rules).selectOption("override");
    await page.getByTestId(`run-${tool}`).click();
    await expect(pane).toContainText("isn't a valid robot config under Override's motor rules: drivetrain.gearing: override R11a drive 66 W exceeds 55 W");
    await page.getByTestId(rules).selectOption("pinnacle"); // (99 W in all: it keeps to them)
    await page.getByTestId(`run-${tool}`).click();
    await expect(page.getByTestId(`${tool}-caption`)).toContainText("held to Pinnacle's motor rules");
  }
});

test("saves each analysis as its command does: a picture, and every sample as CSV; each tool's last result stays", async ({ page }) => {
  test.setTimeout(120_000);
  await page.getByTestId("page-analyze").click();

  // motor curves, at the speeds asked for (--points)
  const points = page.getByTestId("motor-points");
  await points.fill("3");
  await expect(page.getByTestId("run-motors")).toBeDisabled();
  await points.fill("11");
  await page.getByTestId("cartridge").selectOption("red");
  await page.getByTestId("supply-voltage").fill("12.5");
  await page.getByTestId("run-motors").click();
  await expect(page.getByTestId("motor-caption")).toContainText("A red cartridge at 12.5 V");
  await expect(page.getByTestId("motor-caption")).toContainText("at 11 speeds");
  let csv = await saved(page, "motor-csv");
  expect(csv.name).toBe("motor-curves-red-12.5V.csv");
  expect(lines(csv.bytes)[0]).toBe("command,speed_rpm,torque_nm,current_a,power_out_w");
  expect(lines(csv.bytes)).toHaveLength(1 + 2 * 11); // each command's 11 speeds
  expect(lines(csv.bytes)[1]).toMatch(/^velocity,0\.00,\d+\.\d{4},\d+\.\d{4},\d+\.\d{3}$/);
  let picture = await saved(page, "motor-picture");
  expect(picture.name).toBe("motor-curves-red-12.5V.png");
  const [width, height] = pngSize(picture.bytes) ?? [0, 0];
  expect(width).toBeGreaterThan(300);
  expect(height).toBeGreaterThan(3 * 170); // its three charts, one above the other

  // drift in an arc: each friction's path, a sample every 10 ms
  await page.getByTestId("tool-drift").click();
  await page.getByTestId("analyze-robot").first().selectOption(ROBOT);
  await page.getByTestId("run-drift").click();
  await expect(page.getByTestId("drift-table").locator("tbody tr")).toHaveCount(3);
  await expect(page.getByTestId("drift-caption")).toContainText("full_omni_6m.yaml: an arc at left 100% and right 40% of top speed for 1.5 s");
  csv = await saved(page, "drift-csv");
  expect(csv.name).toBe("drift-full_omni_6m.csv");
  expect(lines(csv.bytes)[0]).toBe("lateral_mu,sample,true_x_in,true_y_in,odom_x_in,odom_y_in");
  expect(lines(csv.bytes)).toHaveLength(1 + 3 * 150);
  expect(lines(csv.bytes).at(-1)).toMatch(/^0\.1,149,-?\d+\.\d\d,-?\d+\.\d\d,-?\d+\.\d\d,-?\d+\.\d\d$/);
  picture = await saved(page, "drift-picture");
  expect(picture.name).toBe("drift-full_omni_6m.png");
  expect(pngSize(picture.bytes)?.[1]).toBeGreaterThan(360);

  // odometry: the truth and each localizer, at every sample
  await page.getByTestId("tool-odometry").click();
  await page.getByTestId("odometry-noise").selectOption("ideal");
  await page.getByTestId("odometry-seed").fill("3");
  await page.getByTestId("run-odometry").click();
  await expect(page.getByTestId("odometry-caption")).toHaveText("full_omni_6m.yaml: the aggressive drive, ideal sensor noise, seed 3.");
  csv = await saved(page, "odometry-csv");
  expect(csv.name).toBe("odometry-full_omni_6m-aggressive-seed3.csv");
  expect(lines(csv.bytes)[0]).toBe("time_s,source,x_in,y_in,heading_deg");
  expect(lines(csv.bytes).slice(1, 5).map((line) => line.split(",")[1])).toEqual(["truth", "drive encoders", "drive encoders + IMU", "tracking wheels + IMU"]);
  expect(lines(csv.bytes)).toHaveLength(1 + 4 * 420);
  picture = await saved(page, "odometry-picture");
  expect(picture.name).toBe("odometry-full_omni_6m-aggressive-seed3.png");
  expect(pngSize(picture.bytes)?.[1]).toBeGreaterThan(360 + 2 * 150); // the path, and both errors

  // after a reload, each tool shows its last result again, saying what it was run with
  await page.reload();
  await page.getByTestId("page-analyze").click();
  await expect(page.getByTestId("motor-caption")).toContainText("A red cartridge at 12.5 V");
  await page.getByTestId("tool-drift").click();
  await expect(page.getByTestId("drift-caption")).toContainText("full_omni_6m.yaml: an arc");
  await page.getByTestId("tool-odometry").click();
  await expect(page.getByTestId("odometry-caption")).toContainText("the aggressive drive");
});

test("shows the drift and odometry tables' numbers as vexsim drift and odometry print them", async ({ page }) => {
  await page.getByTestId("page-analyze").click();

  // `vexsim drift full_omni_6m.yaml --left 0.44 --right -0.54 --seconds 3.8 --lateral-mu 0.4,0.2`:
  // "roller friction 0.4: ends at (0.4, 1.2) in, drive-encoder odometry off by 0.3 in", and 0.2's
  // at (0.5, 1.2), 0.4 in off (both ends' y is a little over 1.15: rounded to 0.01 first, it read 1.1)
  await page.getByTestId("tool-drift").click();
  await page.getByTestId("analyze-robot").first().selectOption(ROBOT);
  await page.getByLabel("Left (% of top speed)", { exact: true }).fill("44");
  await page.getByLabel("Right (% of top speed)", { exact: true }).fill("-54");
  await page.getByLabel("For (s)", { exact: true }).fill("3.8");
  await page.getByLabel("Roller friction", { exact: true }).fill("0.4, 0.2");
  await page.getByTestId("run-drift").click();
  const arcs = page.getByTestId("drift-table").locator("tbody tr");
  await expect(arcs.nth(0).locator("td")).toHaveText(["0.4", "0.4, 1.2", "0.3"]);
  await expect(arcs.nth(1).locator("td")).toHaveText(["0.2", "0.5, 1.2", "0.4"]);

  // `vexsim odometry full_omni_6m.yaml --script gentle`: "drive encoders  final error 4.15 in
  // 4.87 deg  worst 6.03 in" (the final error is 4.1455 in: rounded to 0.001 first, it read 4.14)
  await page.getByTestId("tool-odometry").click();
  await page.getByTestId("odometry-script").selectOption("gentle");
  await page.getByTestId("run-odometry").click();
  await expect(page.getByTestId("odometry-caption")).toContainText("the gentle drive");
  await expect(page.getByTestId("odometry-table").locator("tbody tr").first().locator("td")).toHaveText(["drive encoders", "4.15", "4.87", "6.03"]);
});

test("makes a field in a folder with none, from the workspace list and the run bar's fields", async ({ page }) => {
  const made = ["fields/home_field.yaml", "fields/game.yaml"];
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    await expect(page.getByTestId("workspace")).toContainText("No robot configs, programs or PROS projects in this folder yet.");

    // an empty one: its walls only, written beside where fields go, open in its editor
    await page.getByTestId("new-field").click();
    await expect(page.getByTestId("new-field-dialog")).toBeVisible();
    await page.getByTestId("new-field-name").fill("Home field");
    await expect(page.getByTestId("new-field-path")).toHaveValue(made[0]);
    await page.getByTestId("new-field-create").click();
    await expect(page.locator('[data-testid="config-editor"]:not([hidden])')).toHaveAttribute("data-path", made[0]);
    await expect(page.getByTestId("config-state")).toContainText("no problems");
    await expect(page.getByTestId(`item-${made[0]}`)).toContainText("144 x 144 in");
    expect(readFileSync(join(NEW, made[0]), "utf-8")).toContain("name: Home field\n");

    // picked for the run; from the run bar's fields, a copy of one of vexsim's examples
    await page.getByTestId("page-simulate").click();
    await expect(page.getByTestId("field-select")).toHaveValue(made[0]);
    await page.getByTestId("field-select").selectOption({ label: "New field…" });
    await page.getByTestId("new-field-name").fill("Game");
    await page.getByTestId("new-field-start").selectOption("v5rc_override.yaml");
    await expect(page.getByTestId("new-field-path")).toHaveValue(made[1]); // beside the other
    await page.getByTestId("new-field-create").click();
    await expect(page.getByTestId(`item-${made[1]}`)).toContainText("140.4 x 140.4 in, 356 elements");
    await page.getByTestId("page-simulate").click();
    await expect(page.getByTestId("field-select")).toHaveValue(made[1]);

    // never over a file: it says so, and writes nothing
    await page.getByTestId("new-field").click();
    await page.getByTestId("new-field-path").fill(made[0]);
    await page.getByTestId("new-field-create").click();
    await expect(page.getByTestId("new-field-error")).toContainText("home_field.yaml is already there: pick another name");
    problems = problems.filter((problem) => !problem.includes("status of 422")); // (the refusal, as the browser notes it)
    await page.getByTestId("new-field-dialog").getByRole("button", { name: "Cancel" }).click();
    await expect(page.getByTestId("new-field-dialog")).toHaveCount(0);
    expect(readFileSync(join(NEW, made[0]), "utf-8")).toContain("name: Home field\n");
  } finally {
    // the folder left with nothing in it, for start.spec.ts
    for (const path of made) {
      if (existsSync(join(NEW, path))) await page.request.delete(`${NEW_URL}/api/files?path=${encodeURIComponent(path)}`);
    }
  }
});

test("lists a robot whose drivetrain is misspelled under Unreadable configs, and opens it to fix", async ({ page }) => {
  const path = "misspelled.yaml";
  writeFileSync(join(NEW, path), readFileSync(join(WORKSPACE, ROBOT), "utf-8").replace("\ndrivetrain:", "\ndrivetrian:"));
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    const item = page.getByTestId(`item-${path}`);
    await expect(item).toContainText("drivetrain: required key is missing (+1 more)");
    await expect(page.getByTestId("workspace").locator("section", { has: item }).getByRole("heading")).toContainText("Unreadable configs");
    await item.click();
    await expect(page.locator('[data-testid="config-editor"]:not([hidden])')).toHaveAttribute("data-path", path);
    await expect(page.getByTestId("config-state")).toContainText("2 errors");
  } finally {
    await page.request.delete(`${NEW_URL}/api/files?path=${path}`);
  }
});

test("says when a robot's GPS has no code strip to read, and puts one up when asked", async ({ page }) => {
  const path = "with_gps.yaml";
  const gps = "\nsensors:\n  - {type: gps, port: 15, pos_in: [-6, 0], mount_yaw_deg: 180}";
  writeFileSync(join(NEW, path), readFileSync(join(WORKSPACE, ROBOT), "utf-8").replace("\nsensors:", gps));
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    await page.getByTestId("page-analyze").click();
    await page.getByTestId("tool-odometry").click();
    await expect(page.getByTestId("run-odometry")).toBeEnabled(); // (the folder's one robot is picked)
    const errors = async () => {
      await page.getByTestId("run-odometry").click();
      await expect(page.getByTestId("odometry-table")).toBeVisible();
      const rows = page.getByTestId("odometry-table").locator("tbody tr");
      const of = async (name: string) => rows.filter({ has: page.getByRole("cell", { name, exact: true }) }).locator("td").nth(1).textContent();
      return [await of("tracking wheels + IMU"), await of("tracking wheels + IMU + GPS")];
    };
    const [plain, blind] = await errors();
    expect(blind).toBe(plain);
    await expect(page.getByTestId("odometry-note")).toContainText("the GPS on port 15 gets no fix, with no code strip on the field's walls for it to read");
    await page.getByTestId("odometry-strip").check();
    await page.getByTestId("run-odometry").click();
    await expect(page.getByTestId("odometry-note")).toHaveCount(0);
    const [, seeing] = await errors();
    expect(seeing).not.toBe(plain);
  } finally {
    await page.request.delete(`${NEW_URL}/api/files?path=${path}`);
  }
});
