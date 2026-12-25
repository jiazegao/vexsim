import { mkdirSync, readFileSync, writeFileSync } from "node:fs";
import { dirname, relative, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { makeTeam, removeFolder, type Team } from "./fixtures";

const ROBOT = "examples/robots/full_omni_6m.yaml";
const FIELD = "examples/fields/v5rc_override.yaml"; // the game's: a goal at its center
const PROGRAM = "examples/programs/tour.py";
const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened

/** The simulated time the page shows, in seconds. */
async function simTime(page: Page): Promise<number> {
  return Number((await page.getByTestId("sim-time").getAttribute("data-t")) ?? 0);
}

/** Where the robot really is: x, y (in), heading (deg). */
async function truePose(page: Page): Promise<[number, number, number]> {
  const pose = page.getByTestId("true-pose");
  const read = async (name: string) => Number(await pose.getAttribute(`data-${name}`));
  return [await read("x"), await read("y"), await read("heading")];
}

/** A point on the field (inches) as a point on the page; or on another canvas with the
 * same view (a config editor's diagram). */
async function onPage(page: Page, x: number, y: number, canvas = "field"): Promise<[number, number]> {
  const field = page.getByTestId(canvas);
  const box = (await field.boundingBox())!;
  const [scale, cx, cy] = ((await field.getAttribute("data-view")) ?? "1,0,0").split(",").map(Number);
  return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
}

async function drag(page: Page, from: [number, number], to: [number, number]): Promise<void> {
  await page.mouse.move(...(await onPage(page, ...from)));
  await page.mouse.down();
  const end = await onPage(page, ...to);
  await page.mouse.move(end[0], end[1], { steps: 8 });
  await page.mouse.up();
}

async function startValue(page: Page, which: "x" | "y" | "heading"): Promise<number> {
  const label = { x: "Start x (in)", y: "Start y (in)", heading: "Start heading (degrees)" }[which];
  return Number(await page.getByLabel(label).inputValue());
}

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
  // leave no run behind: the next page would reconnect to it
  for (const session of await (await page.request.get("/api/sessions")).json()) {
    if (session.state !== "stopped") await page.request.delete(`/api/sessions/${session.id}`);
  }
});

test("the token leaves the address bar once the server has set its cookie", async ({ page }) => {
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();
  expect(new URL(page.url()).searchParams.has("token")).toBe(false);
  await page.reload(); // the cookie is enough from now on
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();
});

test("runs a program from the workspace and controls the run", async ({ page }) => {
  const workspace = page.getByTestId("workspace");
  await expect(workspace.getByTestId(`item-${PROGRAM}`)).toBeVisible();
  await workspace.getByTestId(`item-${ROBOT}`).click();
  await workspace.getByTestId(`item-${PROGRAM}`).click();
  await expect(page.getByTestId("robot")).toHaveValue(ROBOT);
  await expect(page.getByTestId("program")).toHaveValue(PROGRAM);
  await page.getByTestId("run").click();

  await expect(page.getByTestId("status")).toHaveText("Running");
  await expect.poll(() => simTime(page)).toBeGreaterThan(1);
  const frames = Number(await page.getByTestId("field").getAttribute("data-frames"));
  expect(frames).toBeGreaterThan(30); // streamed, not just the last frame
  await expect(page.getByTestId("command")).toHaveAttribute("data-command", `vexsim run ${ROBOT} --program ${PROGRAM}`);
  await expect(page.getByTestId("console")).toContainText("autonomous start");

  // Run moved the focus to the field, so Space pauses instead of pressing Run again
  await page.keyboard.press("Space");
  await expect(page.getByTestId("status")).toHaveText("Paused");
  await page.waitForTimeout(300); // any frame already on its way
  const paused = await simTime(page);
  await page.waitForTimeout(500);
  expect(await simTime(page)).toBe(paused);
  await page.getByTestId("pause").click(); // the same button now resumes
  await expect(page.getByTestId("status")).toHaveText("Running");
  await expect.poll(() => simTime(page)).toBeGreaterThan(paused);

  await page.getByTestId("stop").click();
  await expect(page.getByTestId("status")).toHaveText("Stopped");
});

test("lists a Python program's chassis motions as the run makes them", async ({ page }) => {
  test.setTimeout(120_000);
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption(PROGRAM);
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running");

  // the tour's motions, each against where the robot really was, as bot.chassis reports them
  await page.getByTestId("motions-tab").click();
  const rows = page.getByTestId("motions-table").locator("tbody tr");
  await expect(rows.first()).toContainText("move_to_point (30, 0)");
  await expect(page.getByTestId("motion-1")).toHaveAttribute("data-result", "SETTLED");
  await expect(rows.nth(1)).toContainText("turn_to_heading 90°");
  await expect(page.getByTestId("period-autonomous")).toContainText("autonomous took", { timeout: 60_000 });
  await expect(rows).toHaveCount(8);
  await expect(rows).toContainText(["move_to_point (30, 0)", "turn_to_heading 90°", "drive 24 in", "move_to_pose (0, 40) at 180°", "follow (pure_pursuit) (-20, -20)", "turn_to_point to face (0, 0)", "follow (ramsete) (0, 0)", "turn_to_heading 0°"]);
  await expect(rows.first().locator("td").nth(5)).toHaveText(/^\d+\.\d\d in$/); // really off
  await expect(page.getByTestId("motions-tab")).toContainText("8");
});

test("says why a run can't start", async ({ page }) => {
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();
  await page.getByLabel("Start x (in)").fill("left");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("Start x must be a number");
});

test("starts a run with all that More has, and a run that follows a log with how it's driven", async ({ page }, testInfo) => {
  // what the bar asks the server for: held there, so nothing runs
  const asked: Record<string, unknown>[] = [];
  await page.route("**/api/sessions", async (route) => {
    if (route.request().method() !== "POST") return route.continue();
    asked.push(route.request().postDataJSON());
    await route.fulfill({ status: 422, json: { error: "held", issues: [] } });
  });
  const input = relative(WORKSPACE, testInfo.outputPath("sticks.csv")).split("\\").join("/");
  mkdirSync(dirname(resolve(WORKSPACE, input)), { recursive: true });
  writeFileSync(resolve(WORKSPACE, input), "time_s,LEFT_Y\n0,127\n1,0\n");
  await page.getByRole("button", { name: "Refresh" }).click();
  await expect(page.getByTestId(`item-${input}`)).toBeVisible();

  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("field-select").selectOption(FIELD);
  await page.getByTestId("program").selectOption(PROGRAM);
  await page.getByTestId("mode").selectOption("driver");
  await page.getByLabel("Start x (in)").fill("-12");
  await page.getByLabel("Seed", { exact: true }).fill("4");
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("rules").selectOption("pinnacle");
  await page.getByTestId("noise").selectOption("harsh");
  await page.getByTestId("input").selectOption(input);
  await page.getByTestId("battery").fill("80");
  await page.getByTestId("motor-temp").fill("45");
  await page.getByTestId("stop-at").fill("5");
  await page.getByTestId("give-up-after").fill("9");
  await page.getByTestId("busy").fill("7");
  await page.getByTestId("sd").fill("card");
  await page.getByTestId("env").fill("KP=2");
  await page.getByTestId("robot-log").check();
  await page.getByTestId("run").click();
  await expect(page.getByTestId("problem")).toContainText("held");
  expect(asked[0]).toMatchObject({
    robot_log: true, seconds: 5, max_seconds: 9,
    spec: { robot: ROBOT, field: FIELD, program: PROGRAM, mode: "driver", start: [-12, 0, 0], seed: 4, rules: "pinnacle", noise: "harsh", input, battery_soc: 0.8, motor_temp_c: 45, busy_timeout: 7, sd: "card", env: { KP: "2" }, follow: null },
  }); // prettier-ignore

  // a log to follow, in place of the recorded input: which sticks its program is driven by, and its curve
  await page.getByTestId("input").selectOption("");
  await page.getByTestId("follow").selectOption("examples/logs/left40_simulated.1239e");
  await page.getByTestId("sticks").selectOption("arcade");
  await page.getByTestId("curve").fill("15, 20, 1.05");
  await page.getByTestId("run").click();
  await expect.poll(() => asked.length).toBe(2);
  expect(asked[1].spec).toMatchObject({ input: null, follow: { log: "examples/logs/left40_simulated.1239e", sticks: "arcade", curve: [15, 20, 1.05] } });
  problems = problems.filter((problem) => !/^Failed to load resource: .* 422 /.test(problem)); // (as the page logs each refusal)
});

test("keeps a run as it's set up, picks it again as it was, and deletes it", async ({ page }) => {
  const launch = resolve(WORKSPACE, ".vexsim/launch.yaml"); // the repository's: put back as it was after
  const before = readFileSync(launch);
  const NAME = "E2E: late in the day";
  try {
    await page.getByTestId("robot").selectOption(ROBOT);
    await page.getByTestId("program").selectOption("examples/pros_projects/minimal_pros4");
    await page.locator("details.more:not(.settings) summary").click();
    await page.getByTestId("battery").fill("60");
    await page.getByTestId("motor-temp").fill("45");
    await page.getByTestId("cpu").selectOption("measure");
    await page.getByTestId("cpu-factor").fill("30");
    await page.getByTestId("config-new").click();
    await page.getByTestId("config-name").fill(NAME);
    await page.getByTestId("config-save-as").click();
    await expect(page.getByTestId("config")).toHaveValue(NAME);
    const kept = readFileSync(launch, "utf-8").split(`- name: "${NAME}"`)[1] ?? readFileSync(launch, "utf-8").split(`- name: '${NAME}'`)[1];
    expect(kept).toContain("battery_soc: 0.6\n");
    expect(kept).toContain("motor_temp_c: 45\n");
    expect(kept).toContain("cpu: {mode: measure, factor: 30}\n");

    // another picked, and this one again: as it was saved
    await page.getByTestId("config").selectOption("Tour (Python)");
    await expect(page.getByTestId("motor-temp")).toHaveValue("");
    await expect(page.getByTestId("cpu")).toHaveCount(0);
    await page.getByTestId("config").selectOption(NAME);
    await expect(page.getByTestId("battery")).toHaveValue("60");
    await expect(page.getByTestId("motor-temp")).toHaveValue("45");
    await expect(page.getByTestId("cpu")).toHaveValue("measure");
    await expect(page.getByTestId("cpu-factor")).toHaveValue("30");
    await expect(page.locator(".changed")).toHaveCount(0);
    await page.getByTestId("cpu").selectOption("");
    await expect(page.locator(".changed")).toHaveCount(1);

    const saved = page.locator(".configs");
    await saved.getByRole("button", { name: "Delete" }).click();
    await saved.getByRole("button", { name: "Delete" }).click(); // (asked first)
    await expect(page.getByTestId("config").locator("option", { hasText: NAME })).toHaveCount(0);
    expect(readFileSync(launch, "utf-8")).not.toContain(NAME);
  } finally {
    writeFileSync(launch, before);
  }
});

test("fills the run in from a saved run: start, routine and environment too", async ({ page }) => {
  await page.getByTestId("config").selectOption("1239E six-bar on FBLib: Skills");
  await expect(page.getByTestId("robot")).toHaveValue("examples/robots/1239e_six_bar_cad.yaml");
  await expect(page.getByTestId("program")).toHaveValue("examples/pros_projects/1239e_six_bar_fblib");
  await expect(page.getByTestId("routine")).toHaveValue("skills");
  expect(await startValue(page, "x")).toBe(62);
  await expect(page.locator(".changed")).toHaveCount(0);
  await page.getByLabel("Seed", { exact: true }).fill("3"); // (the run's: FBLib has an MCL seed setting too)
  await expect(page.locator(".changed")).toHaveCount(1); // no longer the saved run as it is
  await page.getByTestId("config").selectOption("1239E six-bar on FBLib: replay an MCL log");
  await page.locator("summary", { hasText: "More" }).click();
  await expect(page.getByPlaceholder("VEXSIM_AUTON=Left 40")).toHaveValue("FBLIB_LOCALIZE=on\nFBLIB_BRAKE=hold");
});

test("runs the routine picked inside the project's autonomous(), from where it starts", async ({ page }) => {
  test.setTimeout(150_000); // the first PROS build here compiles vexsim's runtime too
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption("tests/cpp/routine_test");
  const routine = page.getByTestId("routine");
  await expect(routine.locator("option")).toHaveText(["As the project picks", "alpha", "beta", "extra::gamma", "delta", "ghost (not found)"]);
  await expect(routine.locator("option", { hasText: "ghost" })).toHaveAttribute("disabled", "");
  await page.locator("details.more:not(.settings) summary").click();
  await page.getByTestId("cpu").selectOption("measure");
  await routine.selectOption("beta"); // its setPose(12, -36, 180): x, y and heading -90
  expect([await startValue(page, "x"), await startValue(page, "y"), await startValue(page, "heading")]).toEqual([12, -36, -90]);
  await page.getByTestId("run").click();
  const output = page.getByTestId("console");
  await expect(output).toContainText("vexsim: autonomous() called alpha(); running beta() instead", { timeout: 120_000 });
  await expect(output).toContainText("beta runs");
  await expect(output).toContainText("autonomous done");
  await page.getByTestId("motions-tab").click();
  const cpu = page.getByTestId("brain-cpu");
  await expect(cpu).toContainText("uncalibrated");
  await expect(cpu).toContainText("Estimated Brain times use 25.00× host CPU, with a 15.00–35.00× range.");
  await expect(cpu).toContainText("User Autonomous");
  await page.getByTestId("program").selectOption(PROGRAM); // a Python program: no routines
  await expect(routine).toHaveCount(0);
});

test.describe("a team's project with a route", () => {
  // a small team's project on LemLib (e2e/fixtures.ts): its routines and its route, routes/left_start.yaml
  const FOLDER = "app-team-e2e";
  let team: Team;
  test.beforeAll(() => {
    team = makeTeam(FOLDER);
  });
  test.afterAll(() => removeFolder(FOLDER));

  test("lists a project's routes; picking one sets its run up", async ({ page }) => {
    const project = team.project;
    const route = team.route;
    const item = page.getByTestId(`item-${route}`);
    await expect(item).toContainText("Left start");
    await expect(item).toContainText("6 steps, from setPose(60, 0, 90)");
    await item.click(); // its project, robot, field and start
    await expect(page.getByTestId("program")).toHaveValue(project);
    await expect(page.getByTestId("robot")).toHaveValue(team.robot);
    await expect(page.getByTestId("field-select")).toHaveValue(team.field);
    const routine = page.getByTestId("routine");
    await expect(routine).toHaveValue(`route:${route}`);
    expect([await startValue(page, "x"), await startValue(page, "y"), await startValue(page, "heading")]).toEqual([60, 0, 0]);
    await expect(item).toHaveClass(/\bselected\b/);
    // the run bar lists it with the project's routines: a routine instead, then the route again
    await expect(routine.locator("optgroup[label='Routes (routes/)'] option")).toHaveText(["Left start"]);
    await routine.selectOption("left40");
    await expect(item).not.toHaveClass(/\bselected\b/);
    await page.getByLabel("Start x (in)").fill("0");
    await routine.selectOption(`route:${route}`);
    expect(await startValue(page, "x")).toBe(60);
  });
});

test("drags the robot to where it starts, and turns it by its handle", async ({ page }) => {
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("field-select").selectOption(FIELD);
  // the default start, the field's center, is on the game field's center goal
  await expect(page.getByTestId("start-blocked")).toContainText("on top of center goal");
  await expect.poll(() => page.getByTestId("field").getAttribute("data-view")).not.toBe(null);
  await drag(page, [0, 0], [-48.2, 0.1]); // grab the robot's middle and move it clear, between two goals
  expect([await startValue(page, "x"), await startValue(page, "y")]).toEqual([-48, 0]);
  await expect(page.getByTestId("start-blocked")).toHaveCount(0);
  // the round handle sits just ahead of the front edge (the robot faces +x)
  const scale = Number((await page.getByTestId("field").getAttribute("data-view"))!.split(",")[0]);
  const handle: [number, number] = [-48 + 7.5 + 18 / scale, 0];
  await drag(page, handle, [-48, 24]); // pull it round to face +y
  expect(await startValue(page, "heading")).toBe(90);

  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running");
  const [x, y, heading] = await truePose(page);
  expect([Math.round(x), Math.round(y), Math.round(heading)]).toEqual([-48, 0, 90]);
});

test("drives the robot with the keyboard", async ({ page }) => {
  await page.getByTestId("config").selectOption("Drive: full omni");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("phase")).toContainText("opcontrol"); // driver control
  const [x0] = await truePose(page);
  await page.keyboard.down("w"); // left stick up: arcade forward
  await expect.poll(async () => (await truePose(page))[0], { timeout: 10_000 }).toBeGreaterThan(x0 + 10);
  await expect(page.locator(".stick").first()).toHaveAttribute("title", /LEFT_Y 127/);
  await page.keyboard.up("w");
  await page.keyboard.down("d"); // right stick right: turn clockwise
  await expect.poll(async () => (await truePose(page))[2], { timeout: 10_000 }).toBeLessThan(-20);
  await page.keyboard.up("d");
});

test("drives the robot with a gamepad", async ({ page }) => {
  await page.addInitScript(() => {
    const pad = {
      id: "Test gamepad (STANDARD GAMEPAD)",
      index: 0,
      connected: true,
      mapping: "standard",
      timestamp: 0,
      axes: [0, 0, 0, 0],
      buttons: Array.from({ length: 17 }, () => ({ pressed: false, touched: false, value: 0 })),
    };
    (window as unknown as { pad: typeof pad }).pad = pad;
    navigator.getGamepads = () => [pad as unknown as Gamepad];
  });
  await page.reload();
  await page.getByTestId("config").selectOption("Drive: full omni");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("phase")).toContainText("opcontrol");
  await expect(page.getByTestId("readout")).toContainText("so does Test gamepad");
  const [x0] = await truePose(page);
  await page.evaluate(() => {
    const pad = (window as unknown as { pad: { axes: number[]; buttons: { pressed: boolean }[] } }).pad;
    pad.axes[1] = -1; // the left stick pushed up
    pad.buttons[3].pressed = true; // the top face button: the V5's X
  });
  await expect.poll(async () => (await truePose(page))[0], { timeout: 10_000 }).toBeGreaterThan(x0 + 10);
  await expect(page.getByRole("button", { name: "X", exact: true })).toHaveAttribute("aria-pressed", "true");
});

test("lists where a program failed, as a link to the line", async ({ page }, testInfo) => {
  const program = testInfo.outputPath("fails.py"); // inside the workspace, cleaned each run
  mkdirSync(dirname(program), { recursive: true });
  writeFileSync(program, "def autonomous(bot):\n    yield\n    spin_the_wheels()\n");
  const path = relative(WORKSPACE, program).split("\\").join("/");
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption(path);
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Error");
  const link = page.getByTestId("problem-link");
  await expect(link).toHaveText(`${path}:3`);
  const href = (await link.getAttribute("href"))!;
  expect(href.startsWith("vscode://file/") && href.endsWith("/fails.py:3")).toBe(true);
  await expect(page.getByTestId("problems")).toContainText("NameError: name 'spin_the_wheels' is not defined");
});

test("offers a program's settings as a form before its first run", async ({ page }, testInfo) => {
  // a program nobody has run: a new file (what a program said is kept by its path)
  const program = testInfo.outputPath(`asked-${Date.now()}.py`);
  mkdirSync(dirname(program), { recursive: true });
  const says = '    bot.setting("ASKED_KP", 2.5, group="Drive", about="volts per inch")\n    bot.setting("ASKED_SIDE", "left", label="Side", choices=["left", "right"])\n';
  writeFileSync(program, `from vexsim.api import delay\n\n\ndef initialize(bot):\n${says}    yield delay(10)\n\n\ndef autonomous(bot):\n    yield delay(50)\n`);
  const path = relative(WORKSPACE, program).split("\\").join("/");
  const runs = async () => ((await (await page.request.get("/api/runs")).json()) as unknown[]).length;
  const before = await runs();
  await page.getByRole("button", { name: "Refresh" }).click();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption(path);

  // the server asks the program (it runs it until its initialize() is over), and the form is there
  const settings = page.getByTestId("settings");
  await expect(settings.locator("summary")).toHaveText("Settings");
  await expect(page.getByTestId("settings-asking")).toHaveCount(0);
  await settings.locator("summary").click();
  await expect(settings.locator("legend")).toHaveText(["Drive"]);
  const kp = settings.getByTestId("setting-ASKED_KP");
  await expect(kp).toHaveAttribute("placeholder", "2.5"); // the code's own value
  await expect(settings.getByTestId("setting-ASKED_SIDE").locator("option")).toContainText(["as the code has it (left)", "left", "right"]);
  await kp.fill("4");
  await expect(settings.locator("summary")).toHaveText("Settings · 1 set");
  // asking is no run: nobody pressed Run, nothing is live and nothing was recorded
  const live = ((await (await page.request.get("/api/sessions")).json()) as { state: string }[]).filter((session) => session.state !== "stopped");
  expect(live).toEqual([]);
  expect(await runs()).toBe(before);

  // a program that says none: no form, and the environment box says so
  await page.getByTestId("program").selectOption(PROGRAM);
  await expect(settings).toHaveCount(0);
  await page.locator("details.more:not(.settings) summary").click();
  await expect(page.getByTestId("settings-hint")).not.toContainText("asking");
});

test("lists every key", async ({ page }) => {
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeVisible();
  await page.keyboard.press("?");
  await expect(page.getByTestId("keys-help")).toContainText("I L K J");
  await page.keyboard.press("Escape");
  await expect(page.getByTestId("keys-help")).toHaveCount(0);
});

test("a speed picked before Run is the run's speed from its start", async ({ page }) => {
  test.setTimeout(150_000); // the first PROS build here compiles vexsim's runtime too
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("program").selectOption("tests/cpp/routine_test"); // a project: built first
  await page.getByTestId("mode").selectOption("driver"); // its opcontrol() goes on till it's stopped
  await page.locator(".controls .speed select").selectOption("8"); // before the run, which has no worker yet
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 120_000 });
  await expect.poll(() => simTime(page)).toBeGreaterThan(0.5);
  // 8 simulated seconds in 5 real ones or fewer: at 1× (the speed asked dropped) it takes 8
  const started = Date.now();
  await expect.poll(() => simTime(page), { timeout: 5_000, intervals: [100] }).toBeGreaterThan(8.5);
  expect(Date.now() - started).toBeLessThan(5_000);
  await expect(page.locator(".controls .speed select")).toHaveValue("8");
});

test("records every run: scrub one, reopen an older one, overlay two", async ({ page }) => {
  test.setTimeout(120_000);
  const runCount = async () => ((await (await page.request.get("/api/runs")).json()) as unknown[]).length;
  const before = await runCount();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("field-select").selectOption("examples/fields/v5rc_empty.yaml");
  await page.getByTestId("program").selectOption(PROGRAM);
  await page.locator(".controls .speed select").selectOption("0"); // as fast as it goes
  for (const [i, y] of ["0", "24"].entries()) {
    await page.getByLabel("Start y (in)").fill(y); // the second starts 24 in further up the field
    await page.getByTestId("run").click();
    await expect.poll(runCount, { timeout: 60_000 }).toBe(before + i + 1);
  }

  // The run that just ended is on the field to scrub, at its end; the field, its time
  // and the readings follow the scrubber
  const field = page.getByTestId("field");
  const scrubber = page.getByTestId("scrubber");
  await expect(page.getByTestId("timeline")).toBeVisible();
  const [start, end] = [Number(await scrubber.getAttribute("min")), Number(await scrubber.getAttribute("max"))];
  expect(end - start).toBeGreaterThan(5);
  await expect(field).toHaveAttribute("data-time", end.toFixed(3));
  const atEnd = await truePose(page);
  await scrubber.fill("2");
  await expect(field).toHaveAttribute("data-time", "2.000");
  await expect(page.getByTestId("playhead-time")).toHaveAttribute("data-t", "2.000");
  const atTwo = await truePose(page);
  expect(Math.hypot(atTwo[0] - atEnd[0], atTwo[1] - atEnd[1])).toBeGreaterThan(5);
  // Space plays it on from there and pauses it again; Home goes back to its start
  await field.focus();
  await page.keyboard.press("Space");
  await expect.poll(async () => Number(await field.getAttribute("data-time"))).toBeGreaterThan(2.3);
  await page.keyboard.press("Space");
  // the field draws a frame later, where it paused (the time it shows until then is older)
  await page.evaluate(() => new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(done))));
  const paused = await field.getAttribute("data-time");
  await page.waitForTimeout(300);
  await expect(field).toHaveAttribute("data-time", paused!);
  await page.keyboard.press("Home");
  await expect(field).toHaveAttribute("data-time", start.toFixed(3));

  // Reopen the older run (newest first in the list): the form, the field and the console
  // are that run's again
  await page.getByTestId("tab-runs").click();
  const runs = page.getByTestId("recorded-run");
  await expect(runs).toHaveCount(before + 2);
  const [newer, older] = [runs.nth(0), runs.nth(1)];
  await older.getByTestId("open-run").click();
  await expect(older).toHaveClass(/shown/);
  expect(await startValue(page, "y")).toBe(0);
  await expect(page.getByTestId("console")).toContainText("autonomous start");
  await expect(page.getByTestId("status")).toHaveCount(0); // the live run is put away
  const csv = await page.request.get((await page.getByRole("link", { name: "CSV" }).getAttribute("href"))!);
  expect((await csv.text()).split("\n")[0]).toContain("time_s,phase,x_in");

  // Overlay the newer run: drawn over it on the field, in the key and in the plots
  await newer.getByTestId("compare-run").click();
  await expect(page.getByTestId("compared-key")).toHaveCount(1);
  await expect(field).toHaveAttribute("data-ghosts", "1");
  await page.getByTestId("plots-tab").click();
  await expect(page.getByTestId("plot-pose-error").locator(".plot-key")).toHaveCount(2);
  await expect(page.getByTestId("plot-speed").locator(".plot-key")).toHaveCount(2);
  await expect(page.getByTestId("plot-x").locator(".plot-key")).toHaveText([/^True/, /^Its code's estimate/]);
  // a click on a plot goes to that moment
  const plot = page.getByTestId("plot-pose-error").locator(".u-over");
  const box = (await plot.boundingBox())!;
  await plot.click({ position: { x: box.width * 0.25, y: box.height / 2 } });
  await expect.poll(async () => Number(await field.getAttribute("data-time"))).toBeLessThan(start + (end - start) * 0.5);

  // Keep it, rename it, and delete the other: the overlay goes with it
  await older.getByRole("button", { name: "Keep" }).click();
  await expect(older.locator(".tag")).toHaveText("kept");
  await older.getByRole("button", { name: "Rename" }).click();
  await older.getByLabel("New name").fill("from the middle");
  await older.getByRole("button", { name: "Save" }).click();
  await expect(page.getByTestId("shown-run")).toHaveText("from the middle");
  await newer.getByRole("button", { name: "Delete" }).click();
  await newer.getByRole("button", { name: "Sure?" }).click();
  await expect(runs).toHaveCount(before + 1);
  await expect(page.getByTestId("compared-key")).toHaveCount(0);
});

test("drags a sensor of the 1239E robot: its number changes and the comments stay", async ({ page }) => {
  const path = "examples/robots/1239e_six_bar_cad.yaml";
  const file = resolve(WORKSPACE, path);
  const original = readFileSync(file, "utf-8");
  try {
    await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
    await page.getByTestId(`edit-${path}`).click();
    await expect(page.getByTestId("config-state")).toHaveText("0 errors, 1 warning"); // its 99 W of motors
    // front, the distance sensor on port 2: about an inch further forward, along x only
    const from = await onPage(page, 2.754921, 6.500079, "diagram");
    const to = await onPage(page, 3.75, 6.500079, "diagram");
    await page.mouse.move(...from);
    await page.mouse.down();
    await page.mouse.move(...to, { steps: 8 });
    await expect(page.getByTestId("drag-readout")).toHaveText(/^D2: x 3\.75\s+y 6\.500079 in$/);
    await page.mouse.up();
    await expect(page.getByTestId("config-state")).toHaveText("0 errors, 1 warning · unsaved changes");
    await expect(page.getByTestId(`page-${path}`)).toContainText("●");
    await page.keyboard.press("Control+s"); // the diagram has the focus
    await expect(page.getByTestId("config-notice")).toHaveText("Saved.");
    await expect(page.getByTestId(`page-${path}`)).not.toContainText("●");

    const before = original.split(/\r?\n/); // (a checkout on Windows can have CRLF)
    const after = readFileSync(file, "utf-8").split(/\r?\n/);
    expect(after.length).toBe(before.length);
    const changed = before.map((line, i) => [line, after[i]]).filter(([a, b]) => a !== b);
    expect(changed).toEqual([
      [
        "  - {type: distance, port: 2,  pos_in: [ 2.754921,  6.500079], heading_deg: 0,    height_in: 3.327301}  # front",
        "  - {type: distance, port: 2,  pos_in: [ 3.75,  6.500079], heading_deg: 0,    height_in: 3.327301}  # front",
      ],
    ]);
  } finally {
    writeFileSync(file, original);
  }
});

test("marks a config's mistakes at their lines as you type", async ({ page }) => {
  await page.getByTestId("item-examples/fields/v5rc_empty.yaml").click({ button: "right" }); // its menu
  await page.getByTestId("edit-examples/fields/v5rc_empty.yaml").click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.locator(".cm-line", { hasText: "size_in: [144, 144]" }).click();
  await page.keyboard.press("End");
  await page.keyboard.press("Backspace");
  await page.keyboard.type(", 12]"); // a third number
  await expect(page.getByTestId("config-state")).toHaveText("1 error, 0 warnings · unsaved changes");
  await expect(page.getByTestId("config-problems")).toContainText("size_in (line 6)");
  await expect(page.locator(".cm-lint-marker-error")).toHaveCount(1);
  await page.getByRole("button", { name: "Revert" }).click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.getByRole("button", { name: "Close examples/fields/v5rc_empty.yaml" }).click();
  await expect(page.getByTestId("config-editor")).toHaveCount(0);
});

test("a recorded run says which physics step made it, and what it assumed", async ({ page }) => {
  test.setTimeout(90_000);
  const runCount = async () => ((await (await page.request.get("/api/runs")).json()) as unknown[]).length;
  const before = await runCount();
  await page.getByTestId("robot").selectOption(ROBOT);
  await page.getByTestId("field-select").selectOption("examples/fields/v5rc_empty.yaml");
  await page.getByTestId("program").selectOption(PROGRAM);
  await page.locator(".controls .speed select").selectOption("0"); // as fast as it goes
  await page.getByTestId("run").click();
  await expect.poll(runCount, { timeout: 60_000 }).toBe(before + 1);
  // the test server's computer has a compiler (the Build page's check needs one), so the
  // run's worker took the compiled step; hovering over the run says so, with its command,
  // and what it assumed of what 0 V does and of the voltage cap (unmeasured: the defaults, as
  // nothing overrides them), with the sensors' preset
  const [newest] = (await (await page.request.get("/api/runs")).json()) as { physics: string; assumes: Record<string, string> }[];
  expect(newest.physics).toBe("compiled");
  expect(newest.assumes).toEqual({ "motor.zero_voltage": "brake_mode", "motor.hold_target": "command", "motor.voltage_cap": "none", "sensor.preset": "default (legacy)" });
  await page.getByTestId("tab-runs").click();
  const run = page.getByTestId("open-run").first();
  await expect(run).toHaveAttribute(
    "title",
    /^vexsim run .*\n\nNo motor was held back by its heat\n\nSimulated with the compiled physics step\n\nSensor preset: default \(legacy\)\n\nAssuming motor\.zero_voltage: brake_mode, motor\.hold_target: command, motor\.voltage_cap: none \(not measured on a robot\)\n\nOpen this run/s,
  );
});
