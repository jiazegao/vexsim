import { copyFileSync, mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { dirname, join, relative, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { NEW, NEW_URL, TOKEN } from "../playwright.config";

// Phase 27.3: a run on the page as `vexsim run --headless` prints it: a robot log followed from
// where it starts; the autonomous period's line and the perimeter for code that reports no
// motions; the full pose error; the assumptions; a run's length and its time limit; the
// elements the code takes off the field; the beams its localizer leaves out; the plots as a
// picture; a 1 ms step; the battery.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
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

/** A file in the workspace, for the test (in its output folder, cleaned each run): its path as
 * the workspace names it. */
function workspaceFile(path: string, text: string): string {
  mkdirSync(dirname(path), { recursive: true });
  writeFileSync(path, text);
  return relative(WORKSPACE, path).split("\\").join("/");
}

/** The newest recorded run. */
async function newestRun(page: Page) {
  return (await (await page.request.get("/api/runs")).json())[0];
}

/** A routine's robot log with the pose its code logged (vexsim_log::pose): 2 s up the field
 * from (-60, 0), facing +y (LemLib's theta 0). */
function posedLog(): string {
  const rows = ["# vexsim-log: 2", "# name: Up the field", "time_ms,battery_mv,pose_odom_x_in,pose_odom_y_in,pose_odom_theta_deg"];
  for (let ms = 0; ms <= 2000; ms += 10) rows.push(`${ms},12800,-60,${(ms / 100).toFixed(2)},0`);
  return `${rows.join("\n")}\n`;
}

test("follows a robot log picked in the run bar, from where the log starts", async ({ page }, testInfo) => {
  test.setTimeout(90_000);
  const log = workspaceFile(testInfo.outputPath("vexsim_0001_up_the_field.csv"), posedLog());
  const once = workspaceFile(testInfo.outputPath("vexsim_0002_once.csv"), `${posedLog().split("\n").slice(0, 4).join("\n")}\n`); // (a pose logged once)
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("config").selectOption(REPLAY);
  await page.locator("details.more:not(.settings) summary").click();
  const follow = page.getByTestId("follow");
  await expect(follow.locator('optgroup[label="Robot logs (vexsim\'s logger)"] option', { hasText: "vexsim_0001_up_the_field.csv" })).toHaveCount(1);
  // only robot logs with a pose of their code's: not the quick fit's routine's
  await expect(page.getByTestId("item-examples/logs/full_omni_routine.csv")).toHaveCount(1);
  await expect(follow.locator('option[value="examples/logs/full_omni_routine.csv"]')).toHaveCount(0);

  // one a run can't follow all the same (a pose logged once) says why
  await follow.selectOption(once);
  await expect(page.locator(".config-message")).toContainText("the robot log's pose has fewer than two readings to follow");
  await expect(follow).toHaveValue("*"); // (still the saved run's: any log it's given)
  problems = problems.filter((problem) => !problem.includes("422")); // (the server's no, asked for)

  // only the last pick counts: where a log picked before it starts, said after it, is let go
  const x = page.getByLabel("Start x (in)");
  const before = await x.inputValue();
  let answer = () => {};
  const held = new Promise<void>((resolve) => (answer = resolve));
  await page.route("**/api/logstart?*", async (route) => {
    await held;
    await route.continue();
  });
  const answered = page.waitForResponse((response) => response.url().includes("/api/logstart"));
  await follow.selectOption(log);
  await follow.selectOption(""); // None, before the server has said where the log starts
  answer();
  await answered;
  await page.waitForTimeout(300); // (time for the page to take the answer, were it to)
  await expect(follow).toHaveValue("");
  await expect(x).toHaveValue(before);
  await page.unroute("**/api/logstart?*");

  // one with a pose: followed, and the start moved to where the log starts, as the command does
  await follow.selectOption(log);
  await expect(follow).toHaveValue(log);
  await expect(page.locator(".config-message")).toHaveCount(0);
  await expect(page.getByLabel("Start x (in)")).toHaveValue("-60");
  await expect(page.getByLabel("Start y (in)")).toHaveValue("0");
  await expect(page.getByLabel("Start heading (degrees)")).toHaveValue("90");
  // kept when the folder is listed again
  await page.getByRole("button", { name: "Refresh" }).click();
  await expect(page.getByTestId("item-" + log)).toHaveCount(1);
  await expect(follow).toHaveValue(log);

  // run: a virtual driver drives the robot along it, and the run ends with it
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });
  const run = await newestRun(page);
  expect(run.spec.follow.log).toBe(log);
  expect(run.spec.start).toEqual([-60, 0, 90]);
  expect(run.ended).toBe("finished");
});

test("says what `vexsim run --headless` prints of a run: the autonomous period of code with no motions, the pose error, the assumptions", async ({ page }, testInfo) => {
  test.setTimeout(90_000);
  // code that reports no motions (as 1239E's LemLib routines): its autonomous takes 0.3 s
  const still = workspaceFile(testInfo.outputPath("still.py"), "from vexsim.api import delay\n\n\ndef autonomous(bot):\n    yield delay(300)\n");
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("program").selectOption(still);
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });

  // the Motions tab: how long autonomous() took, and how far the robot was from the walls
  await page.getByTestId("motions-tab").click();
  await expect(page.getByTestId("period-autonomous")).toHaveText(/^autonomous took 0\.30 s; when it ended the robot was \d+\.\d\d in from the nearest wall \(clear of the perimeter\)$/);
  await expect(page.getByTestId("motions-table")).toHaveCount(0); // (no motions to list)
  await expect(page.getByTestId("motions-json")).toBeVisible(); // as `vexsim run --motions` writes it

  // under the timeline: the robot code's pose against the truth, all told, and what it assumed
  const facts = page.getByTestId("run-facts");
  await expect(facts).toBeVisible();
  await expect(facts).toContainText(/Its code's pose was off by \d+\.\d\d in on average, \d+\.\d\d in at most \(at \d+\.\d s\), \d+\.\d\d in at the end; its heading by \d+\.\d\d° on average, \d+\.\d° at most\./);
  await expect(facts).toContainText(/Assuming motor\.zero_voltage: .*, motor\.hold_target: .* \(not measured on a robot\)\./);
  // it takes its room from the field, never the timeline's: with the run bar's More open (the
  // field at its least) the field still ends above the timeline, whose Files button is clicked
  await page.locator("details.more:not(.settings) summary").click();
  const field = (await page.locator(".fieldsingle .fieldview").boundingBox())!;
  expect(field.y + field.height).toBeLessThanOrEqual((await page.getByTestId("timeline").boundingBox())!.y);
  await page.getByTestId("run-files").click();
  await expect(page.getByTestId("item-menu")).toBeVisible();
  await page.keyboard.press("Escape");
  await page.locator("details.more:not(.settings) summary").click();
  const whole = page.getByTestId("readout-run");
  await expect(whole).toBeHidden(); // (said once: under the timeline)
  // a window too short for that line under the timeline: the Readings say it instead
  await page.setViewportSize({ width: 1280, height: 720 });
  await expect(facts).toBeHidden();
  await expect(whole).toBeVisible();
  const said = await facts.locator("span").allTextContents();
  expect(said.length).toBe(4); // the pose, the motors' heat, what it was told, what it assumed
  await expect(whole.locator("p")).toHaveText(said);
  await page.setViewportSize({ width: 1280, height: 860 });
  // and hovering over the run in the list says it too
  const run = await newestRun(page);
  await page.getByTestId("tab-runs").click();
  const title = await page.locator(`[data-testid="recorded-run"][data-run="${run.id}"] [data-testid="open-run"]`).getAttribute("title");
  expect(title).toContain("Its code's pose was off by");
});

test("a run lasts as long as asked, or gives up on a program still running", async ({ page }) => {
  test.setTimeout(90_000);
  await page.getByTestId("config").selectOption("Drive: full omni"); // driven by hand: it never ends by itself
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("stop-at").fill("1.5");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  const status = page.getByTestId("status");
  await expect(status).toHaveAttribute("title", "driver stopped at 1.50 s, as asked", { timeout: 60_000 });
  await expect(status).toHaveText("Finished");
  await expect(page.getByTestId("timeline")).toBeVisible();
  let run = await newestRun(page);
  expect([run.ended, run.duration]).toEqual(["finished", 1.5]);

  // given up on: its program was still going, and the run says so
  await page.getByTestId("stop-at").fill("");
  await page.getByTestId("give-up-after").fill("1");
  await page.getByTestId("run").click();
  await expect(status).toHaveAttribute("title", "stopped after 1 s (the program was still running)", { timeout: 60_000 });
  await expect(page.getByTestId("timeline")).toBeVisible();
  run = await newestRun(page);
  expect([run.ended, run.duration, run.message]).toEqual(["stopped", 1, "stopped after 1 s (the program was still running)"]);

  // what isn't a time after the start isn't run
  await page.getByTestId("give-up-after").fill("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("Give up after is a time after the start: more than 0 s");
});

test("a run started another way than Run lasts as long as the run bar says too: the first run's Drive it", async ({ page }) => {
  test.setTimeout(90_000);
  // a folder new to vexsim, with a robot in it: Start here offers to drive it
  const robot = join(NEW, "robot.yaml");
  copyFileSync(join(WORKSPACE, "examples/robots/full_omni_6m.yaml"), robot);
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    const drive = page.getByTestId("first-steps-driven-do");
    await expect(drive).toBeEnabled();
    await page.locator("details.more:not(.settings) summary").click();
    await page.getByTestId("stop-at").fill("1.5");
    await page.locator(".controls .speed select").selectOption("0");
    await drive.click(); // driven by hand: it never ends by itself
    const status = page.getByTestId("status");
    await expect(status).toHaveAttribute("title", "driver stopped at 1.50 s, as asked", { timeout: 60_000 });
    const run = (await (await page.request.get(`${NEW_URL}/api/runs`)).json())[0];
    expect([run.ended, run.duration]).toEqual(["finished", 1.5]);
  } finally {
    for (const session of await (await page.request.get(`${NEW_URL}/api/sessions`)).json()) {
      if (session.state !== "stopped") await page.request.delete(`${NEW_URL}/api/sessions/${session.id}`);
    }
    rmSync(robot, { force: true }); // (the folder stays empty for the first run's tests)
    rmSync(join(NEW, ".vexsim"), { recursive: true, force: true });
  }
});

test("saves the plots as one picture under a title, and plots a log with no robot to draw it", async ({ page }) => {
  test.setTimeout(120_000);
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.locator(".controls .speed select").selectOption("0");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("shown-run")).toHaveText("Tour (Python)", { timeout: 60_000 });
  await page.getByTestId("plots-tab").click();
  await expect(page.getByTestId("plot-speed")).toBeVisible();
  const title = page.getByTestId("plots-title");
  await expect(title).toHaveValue("Tour (Python)"); // the run's name, to start with
  await title.fill("Tour, 4 Dec");
  const saving = page.waitForEvent("download");
  await page.getByTestId("plots-picture").click();
  const download = await saving;
  expect(download.suggestedFilename()).toBe("vexsim-plots-Tour_ 4 Dec.png");
  const png = readFileSync((await download.path())!);
  expect(png.subarray(1, 4).toString("latin1")).toBe("PNG");
  const [width, height] = [png.readUInt32BE(16), png.readUInt32BE(20)];
  expect(width).toBeGreaterThan(600); // (the charts as the tab has them, two or more to a row)
  expect(height).toBeGreaterThan(width); // (every chart: a tall picture)

  // its telemetry, as a log in a folder that has no robot to draw it with
  const run = await newestRun(page);
  const csv = await (await page.request.get(`/api/runs/${run.id}/telemetry.csv`)).text();
  const log = join(NEW, "tour.csv");
  writeFileSync(log, csv);
  try {
    await page.goto(`${NEW_URL}/?token=${TOKEN}`);
    await page.getByTestId("item-tour.csv").click();
    await expect(page.getByTestId("shown-run")).toHaveText("tour.csv (replay)");
    await expect(page.getByTestId("problem")).toHaveCount(0);
    await page.getByTestId("plots-tab").click();
    await expect(page.getByTestId("plot-speed")).toBeVisible();
  } finally {
    rmSync(log, { force: true }); // (the folder stays empty for the first run's tests)
  }
});

test("draws only the field's elements on it, as the robot code takes them off or puts them on", async ({ page }, testInfo) => {
  test.setTimeout(90_000);
  // a pin the code picks up at 0.2 s into autonomous, and a base it scores at 1.7 s, its post put on it then
  const field = workspaceFile(
    testInfo.outputPath("changing.yaml"),
    [
      "version: 1",
      "name: changing",
      "elements:",
      "  - {type: obstacle, name: pin, shape: circle, pos_in: [24, 24], diameter_in: 4, solid: false, changes: true}",
      "  - {type: obstacle, name: base post, shape: circle, pos_in: [-24, 24], diameter_in: 1.5, solid: false, changes: true, present: false}",
      "  - {type: obstacle, name: stack, shape: rect, pos_in: [0, 60], size_in: [10, 3]}",
      "",
    ].join("\n"),
  );
  const program = workspaceFile(
    testInfo.outputPath("takes.py"),
    [
      "from vexsim.api import delay",
      "",
      "",
      "def autonomous(bot):",
      "    yield delay(200)",
      '    bot._sim.arena.set_present("pin", False)  # (as vexsim::set_element("pin", false) does)',
      "    yield delay(1500)",
      '    bot._sim.arena.set_present("base post", True)',
      "    yield delay(1500)",
      "",
    ].join("\n"),
  );
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("field-select").selectOption(field);
  await page.getByTestId("program").selectOption(program);
  await page.getByLabel("Start y (in)").fill("-36");
  const canvas = page.getByTestId("field");
  await expect(canvas).toHaveAttribute("data-elements", "pin|stack"); // before the run: as it starts
  await page.getByTestId("run").click();
  // live, at its own pace: the pin picked up, the post not yet on the field
  await expect(canvas).toHaveAttribute("data-elements", "stack", { timeout: 60_000 });
  await expect(page.getByTestId("status")).toHaveText("Running");
  await expect(page.getByTestId("timeline")).toHaveCount(0); // (the run's own frames, not its recording)
  await expect(canvas).toHaveAttribute("data-elements", "stack|base post");
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });
  await expect(canvas).toHaveAttribute("data-elements", "stack|base post"); // where it ended

  // scrubbed through the recording: each as it was then
  const run = await newestRun(page);
  const tape = await (await page.request.get(`/api/runs/${run.id}/tape`)).json();
  const began: number = tape.samples.find((sample: { phase: string }) => sample.phase === "autonomous").t;
  const scrubber = page.getByTestId("scrubber");
  for (const [at, drawn] of [
    [began + 0.1, "pin|stack"],
    [began + 1.0, "stack"],
    [began + 2.0, "stack|base post"],
  ] as const) {
    await scrubber.fill(at.toFixed(2));
    await expect(canvas).toHaveAttribute("data-elements", drawn);
  }
});

test("draws faint the beams of the distance sensors the code's localizer left out, and the readings say why", async ({ page }, testInfo) => {
  test.setTimeout(90_000);
  // the robot's distance sensor (port 13) left out at 0.2 s into autonomous, used from 1.7 s, and nothing said from 3.2 s
  const program = workspaceFile(
    testInfo.outputPath("uses.py"),
    [
      "from vexsim.api import delay",
      "",
      "",
      "def autonomous(bot):",
      "    yield delay(200)",
      '    bot.sensor_use({13: "obstacle"})  # (as vexsim::sensor_use({{13, "obstacle"}}) does)',
      "    yield delay(1500)",
      '    bot.sensor_use({13: "used"})',
      "    yield delay(1500)",
      "    bot.sensor_use({})  # its localizer stopped",
      "    yield delay(1500)",
      "",
    ].join("\n"),
  );
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption("examples/robots/full_omni_6m.yaml");
  await page.getByTestId("program").selectOption(program);
  const canvas = page.getByTestId("field");
  const use = page.getByTestId("sensor-use");
  await page.getByTestId("run").click();
  // live, at its own pace
  await expect(canvas).toHaveAttribute("data-faint-beams", "13", { timeout: 60_000 });
  await expect(use).toHaveText("left out: beam crosses an obstacle");
  await expect(canvas).toHaveAttribute("data-faint-beams", "");
  await expect(use).toHaveText("used by its localizer");
  await expect(use).toHaveCount(0);
  await expect(page.getByTestId("timeline")).toBeVisible({ timeout: 60_000 });

  // scrubbed through the recording: each as it was then
  const run = await newestRun(page);
  const tape = await (await page.request.get(`/api/runs/${run.id}/tape`)).json();
  const began: number = tape.samples.find((sample: { phase: string }) => sample.phase === "autonomous").t;
  const scrubber = page.getByTestId("scrubber");
  for (const [at, faint, said] of [
    [began + 0.1, "", null],
    [began + 1.0, "13", "left out: beam crosses an obstacle"],
    [began + 2.0, "", "used by its localizer"],
    [began + 4.0, "", null],
  ] as const) {
    await scrubber.fill(at.toFixed(2));
    await expect(canvas).toHaveAttribute("data-faint-beams", faint);
    if (said === null) await expect(use).toHaveCount(0);
    else await expect(use).toHaveText(said);
  }
});

test("steps a paused run by one 1 ms tick: Shift+. and the Step menu", async ({ page }) => {
  await page.getByTestId("config").selectOption("Drive: full omni");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 60_000 });
  await page.getByTestId("pause").click();
  await expect(page.getByTestId("status")).toHaveText("Paused");
  const time = page.getByTestId("sim-time");
  const now = async () => Number(await time.getAttribute("data-t"));
  let t = await now();
  const stepped = async (ms: number) => {
    await expect.poll(now).toBeCloseTo(t + ms / 1000, 4);
    t = await now();
  };
  await page.getByTestId("field").focus();
  await page.keyboard.press(">"); // Shift+.
  await stepped(1);
  // the same key on a French keyboard, where Shift+. types /, and a German one, where it types :
  for (const key of ["/", ":"]) {
    await page.getByTestId("field").dispatchEvent("keydown", { key, code: "Period", shiftKey: true });
    await stepped(1);
  }
  await page.keyboard.press(".");
  await stepped(10);
  // the Step menu: 10 ms, or one tick
  await page.getByTestId("step-by").click();
  await expect(page.getByTestId("item-menu").getByRole("menuitem")).toHaveText(["10 ms", "1 ms: one tick of the physics"]);
  await page.getByTestId("step-1").click();
  await stepped(1);
  await expect(page.getByTestId("item-menu")).toHaveCount(0);
  await page.getByTestId("step").click();
  await stepped(10);
  // the list of keys says so
  await page.getByTestId("keys").click();
  await expect(page.getByTestId("keys-help")).toContainText("Shift+. (>)one 1 ms step while paused: a tick of the physics");
});

test("starts a run on a battery as charged as asked", async ({ page }) => {
  await page.getByTestId("config").selectOption("Drive: full omni");
  await page.locator("details.more:not(.settings) summary").click();
  const battery = page.getByTestId("battery");
  await expect(battery).toHaveValue("100"); // full, unless it's said
  await battery.fill("60");
  await expect(page.getByTestId("config").locator("..")).toContainText("changed"); // (a saved run keeps it)
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 60_000 });
  await expect(page.getByTestId("command")).toHaveAttribute("data-command", /--battery 60$/);
  await expect(page.getByTestId("readout")).toContainText(/V · 60%/);
  await page.getByTestId("stop").click();
  // what isn't a charge isn't run
  await battery.fill("120");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("Battery charge is a percent: 0 to 100");
});
