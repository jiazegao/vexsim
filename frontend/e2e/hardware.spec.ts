import { existsSync, readFileSync, rmSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { makeHardwareSession, removeFolder, stopJobs, WORKSPACE, writeWorkspaceFile } from "./fixtures";

// The hardware tests (vexsim calibration hardware) on the Calibrate page's Session tab: a practice
// session's fitted and applied, the taped survey filled in and fitted, the brain's speed; and the
// program's optional tests in the runs table, by their names, with what each measured.

const HERE = "hardware-e2e"; // in the repository, made by the tests and taken away after
const PRACTICE = `${HERE}/practice`; // every test but T9 and T10, on a mixed drive
const PARKED = `${HERE}/parked`; // the six-bar parked at 13 taped places
const REAL = `${HERE}/real`; // a robot's own: a few runs of the menu's, the brain's times among them
const FAILED = `${HERE}/failed`; // and one whose device check found what to fix
const ROBOT = "examples/robots/1239e_six_bar_cad.yaml";
const FIELD = "examples/fields/v5rc_empty.yaml";
const SIX_BAR = "1239E six-bar (CAD)";
const KERNELS = ["trig", "rays", "branch", "stream64", "stream1024", "mat2", "mat3"];
const MINUTE = 60_000;

let problems: string[] = []; // the page's errors, which fail the test

const file = (path: string) => readFileSync(resolve(WORKSPACE, path), "utf-8").replace(/\r\n/g, "\n");

/** A session of these runs, as collecting writes one: each a log of the calibration program's. */
function writeSession(folder: string, runs: { test: string; info?: Record<string, string | number>; columns: string[]; rows: number[][]; marks?: [number, string][] }[]): void {
  const listed = runs.map(({ test, info, columns, rows, marks }, i) => {
    const name = `vexsim_000${i + 1}_${test}.csv`;
    const said = { program: "vexsim calibration", robot: SIX_BAR, test, run: 1, ended: "finished", ...info };
    const lines = ["# vexsim-log: 2", ...Object.entries(said).map(([key, value]) => `# ${key}: ${value}`), ["time_ms", ...columns].join(",")];
    for (const row of rows) {
      for (const [at, text] of marks ?? []) if (at === row[0]) lines.push(`#mark,${at},${text}`);
      lines.push(row.join(","));
    }
    writeWorkspaceFile(`${folder}/runs/${name}`, `${lines.join("\n")}\n`);
    return `- {file: ${name}, test: ${test}, run: 1, name: ${test}, started_ms: ${i}, ended: finished, quality: good, use: true}`;
  });
  writeWorkspaceFile(`${folder}/session.yaml`, `robot: ${SIX_BAR}\nfield: V5RC field (empty)\nruns:\n${listed.join("\n")}\n`);
}

const every = (ms: number, step: number, row: (t: number) => number[]) => Array.from({ length: ms / step + 1 }, (_, i) => [i * step, ...row(i * step)]);

test.beforeAll(() => {
  removeFolder(HERE);
  makeHardwareSession(PRACTICE);
  makeHardwareSession(PARKED, true);
  const check = { test: "device_check", info: { check: "passed" }, columns: ["m7_deg"], rows: every(20, 10, () => [0]) };
  writeSession(REAL, [
    check,
    { test: "straight", info: { spot: "-20 0 0" }, columns: ["m7_deg", "m7_rpm", "imu6_deg"], rows: every(1000, 10, (t) => [t, 300, 0]) },
    // (a blue motor turns 5,400 degrees as its wheels roll 96 in)
    { test: "push", info: { spot: "-48 0 0", length_in: 96 }, columns: ["m7_deg", "m7_rpm"], rows: every(1000, 10, (t) => [5.4 * t, 0]) },
    { test: "cpu", info: { cpu_source: "v5", ...Object.fromEntries(KERNELS.map((k, i) => [`cpu_${k}`, 50 + 10 * i])) }, columns: ["m7_deg"], rows: every(20, 10, () => [0]) },
    { test: "heat", info: { port: 14 }, columns: ["m14_ma", "m14_temp"], rows: every(240_000, 10_000, (t) => [2400, 25 + 5 * Math.floor(t / 40_000)]) },
    { test: "tape", columns: ["d2_mm", "d3_mm"], rows: every(3000, 100, () => [1000, 400]) },
    {
      test: "stops",
      info: { stop_mode: "hold", action: "zero", spot: "0 0 0" },
      columns: ["m7_deg"],
      rows: every(2500, 10, (t) => [Math.min(t, 500)]),
      marks: [
        [0, "stop"],
        [1500, "push"],
      ],
    },
  ]);
  writeSession(FAILED, [{ ...check, info: { check: "failed" }, marks: [[10, "to fix: ports 3 and 5 are swapped"]] }]);
  const profile = { host_kernels_us: Object.fromEntries(KERNELS.map((k, i) => [k, 2 + 0.4 * i])), tasks: [{ name: "MCL", mean_ms: 0.2 }] };
  writeWorkspaceFile(`${HERE}/host_cpu.json`, JSON.stringify(profile));
  const routine = ["# vexsim-log: 2", "# name: Left 40", "# localization_source: v5", "# localization_us: 5100.0", "time_ms,battery_mv", ...every(100, 10, () => [12000]).map((r) => r.join(","))];
  writeWorkspaceFile(`${HERE}/left_40.csv`, `${routine.join("\n")}\n`);
});
test.afterAll(async ({ playwright }) => {
  await stopJobs(playwright);
  removeFolder(HERE);
});

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
});
test.afterEach(() => {
  expect(problems).toEqual([]);
});

/** The Session tab on a session, with its robot and the empty field. */
async function open(page: Page, session: string, robot = ROBOT): Promise<void> {
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(robot);
  await page.getByTestId("session-field").selectOption(FIELD);
  await page.getByTestId("session-path").fill(session);
  await expect(page.getByTestId("session-run").first()).toBeVisible();
}

/** The parameters of a session's hardware jobs the server has had, the last `n`, oldest first. */
async function jobs(page: Page, session: string, n: number): Promise<Record<string, unknown>[]> {
  const all = (await (await page.request.get("/api/jobs")).json()) as { kind: string; params: Record<string, unknown> }[];
  const its = all.filter((j) => j.kind === "calibration_hardware" && String(j.params.session).replaceAll("\\", "/").endsWith(session));
  return its.slice(-n).map((j) => j.params);
}

test("fits a session's hardware tests, says what each found, and applies it", async ({ page }) => {
  const robot = `${PRACTICE}/nominal.yaml`;
  const before = file(robot);
  await open(page, PRACTICE, robot);
  const card = page.getByTestId("session-hardware");
  await expect(card.getByTestId("hardware-field")).toHaveText("The distance sweeps are read on V5RC field (empty), the field picked in step 1.");
  await expect(card.getByTestId("hardware-practice")).toContainText("has no brain to time"); // (T9: no files to pick)
  await expect(card.getByTestId("hardware-profile")).toHaveCount(0);
  await expect(card.getByTestId("hardware-tape")).toBeDisabled(); // (no survey)

  // without the room's temperature the Heat log can't tell, and says why
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("hardware-note-T3")).toHaveText("Not found: give the room's temperature as the motors warmed", { timeout: MINUTE });
  await expect(card.getByTestId("hardware-verdict")).toHaveText("7 of the 10 tests tell something. Still open: T3, T9 and T10.");
  await card.getByTestId("hardware-room").fill("80");
  await expect(card.getByTestId("hardware-fit")).toBeDisabled();
  await card.getByTestId("hardware-room").fill("22");
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("hardware-verdict")).toHaveText("8 of the 10 tests tell something. Still open: T9 and T10.", { timeout: MINUTE });
  expect(await jobs(page, PRACTICE, 2)).toMatchObject([{ room_c: null, tape: false }, { room_c: 22, tape: false, field_name: FIELD, robot_name: robot, profile: null }]);

  // each test by its number and in words, beside what the config has
  await expect(card.getByTestId("hardware-T1")).toHaveText(/^T1 What 0 V doesTold 0 V, a motormotor\.zero_voltagecoasts, whatever its brake modestops as its brake mode saysyes$/);
  await expect(card.getByTestId("hardware-T4")).toContainText("12 ms");
  await expect(card.getByTestId("hardware-T5")).toContainText("its rated speed");
  await expect(card.getByTestId("hardware-T7")).toContainText("0.90% less than it turnednot set");
  await expect(card.getByTestId("hardware-note-T9")).toHaveText("Not found: a practice session has no brain to time");
  await expect(card.getByTestId("hardware-heat")).toContainText("× 0.60 (known to ±0.03), in a room at 22 °C. By the fit it began the logs at 27.3 and 42.6 °C");
  const imu = card.getByTestId("hardware-imu").locator("tbody tr");
  await expect(imu).toHaveText(["port 10cold0.90% less0.70% less", "port 10warm0.90% less0.70% less"]);

  // hardware.json, as the command writes it
  const downloading = page.waitForEvent("download");
  await card.getByTestId("hardware-json").click();
  const download = await downloading;
  expect(download.suggestedFilename()).toBe("hardware.json");
  const saved = JSON.parse(readFileSync((await download.path())!, "utf-8"));
  expect(saved.tests.T1["motor.zero_voltage"]).toBe("coast");
  expect(saved.missing).toEqual(["T9", "T10"]);

  // written into the robot's config, to look over and save there
  await card.getByTestId("hardware-apply").click();
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", robot);
  await expect(editor.getByTestId("config-notice")).toHaveText(`Wrote what ${PRACTICE}'s hardware tests found in (15 changes): look them over, then save (Ctrl+Z takes them out).`);
  await expect(editor.locator(".cm-content")).toContainText("motor.zero_voltage: coast");
  await expect(editor.getByTestId("config-state")).toContainText("unsaved changes");
  expect(file(robot)).toBe(before); // (not saved)
  await page.getByRole("button", { name: `Close ${robot}` }).click();
  await page.getByRole("button", { name: "Don't save" }).click();

  // the page opened again: the fit is there, and the room it was told
  await page.reload();
  await open(page, PRACTICE, robot);
  await expect(card.getByTestId("hardware-fitted")).toContainText(`to ${robot}, in a room at 22 °C.`);
  await expect(card.getByTestId("hardware-room")).toHaveValue("22");
});

test("fills in the taped survey, keeps it with the session, and fits it", async ({ page }) => {
  await open(page, PARKED);
  const card = page.getByTestId("session-hardware");
  const survey = card.getByTestId("survey");
  // the one written by hand, in the form
  await expect(survey.getByTestId("survey-state")).toHaveText(`13 places, kept in ${PARKED}/tape.yaml`);
  await expect(survey.getByLabel("Along x, in the middle (in)")).toHaveValue("143.7");
  await expect(survey.getByTestId("survey-spot")).toHaveCount(13);
  await expect(survey.getByLabel("park-00.csv: y (in)")).toHaveValue("6.5");
  await expect(survey.getByLabel("Hold out park-12.csv")).toBeChecked();
  await expect(survey.getByTestId("survey-spot").first()).toContainText("read 186 mm (port 2)"); // (to know it by)
  await expect(survey.getByTestId("survey-save")).toBeDisabled();
  await expect(card.getByTestId("hardware-tape")).toBeChecked();

  // made anew: the file taken away, five places and one held out typed in
  rmSync(resolve(WORKSPACE, PARKED, "tape.yaml"));
  await page.reload();
  await open(page, PARKED);
  await expect(survey.getByTestId("survey-state")).toHaveText("none yet");
  await expect(card.getByTestId("hardware-tape")).toBeDisabled();
  for (const [axis, spans] of [
    ["x", ["143.68", "143.70", "143.72"]],
    ["y", ["143.18", "143.20", ""]],
  ] as const) {
    for (const [i, span] of spans.entries()) await survey.getByTestId(`span-${axis}-${i}`).fill(span);
  }
  await expect(survey.getByTestId("survey-state")).toHaveText("not saved yet");
  await survey.getByTestId("survey-save").click();
  await expect(card.getByTestId("page-problem")).toContainText("The field along y: give its three spans");
  await survey.getByTestId("span-y-2").fill("143.22");
  const places: Record<string, [string, string, string]> = {
    "park-01.csv": ["0", "0", "0"],
    "park-05.csv": ["18", "0", "0"],
    "park-06.csv": ["38", "0", "0"],
    "park-07.csv": ["0", "18", "0"],
    "park-08.csv": ["0", "38", "0"],
    "park-12.csv": ["26", "-12", "0"],
  };
  for (const [log, [x, y, heading]] of Object.entries(places)) {
    await survey.getByLabel(`${log}: x (in)`).fill(x);
    await survey.getByLabel(`${log}: y (in)`).fill(y);
    if (log !== "park-12.csv") await survey.getByLabel(`${log}: heading (degrees)`).fill(heading);
  }
  await survey.getByLabel("Hold out park-12.csv").check();
  // fitting keeps it first, as it's typed: this one isn't whole
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("page-problem")).toContainText("park-12.csv: give its x, its y and its heading, or leave all three empty");
  expect(existsSync(resolve(WORKSPACE, PARKED, "tape.yaml"))).toBe(false);
  await survey.getByLabel("park-12.csv: heading (degrees)").fill("0");
  await survey.getByTestId("survey-save").click();
  await expect(survey.getByTestId("survey-saved")).toHaveText(`Saved in ${PARKED}/tape.yaml, as --tape takes it.`);
  await expect(survey.getByTestId("survey-state")).toHaveText(`6 places, kept in ${PARKED}/tape.yaml`);
  await expect(card.getByTestId("page-problem")).toHaveCount(0);
  const kept = file(`${PARKED}/tape.yaml`);
  expect(kept).toContain("x_in: [143.68, 143.7, 143.72]\ny_in: [143.18, 143.2, 143.22]\n");
  expect(kept).toContain("  - {log: park-05.csv, pose: [18, 0, 0]}\n");
  expect(kept).toContain("  - {log: park-12.csv, pose: [26, -12, 0], hold_out: true}\n");

  // fitted: the field's size, and the sensors its places tell
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("hardware-T10")).toContainText("143.7 × 143.2 in144 × 144 inyes, into the field's config", { timeout: MINUTE });
  const found = card.getByTestId("hardware-survey");
  await expect(found).toContainText("within 0.04 in of each other along x, and 0.04 in along y");
  await expect(found.locator("tbody tr").first()).toHaveText(/^port 21\.\d+% short0\.\d+ in long50\.\d mm0\.\d mmyes$/);
  await expect(found.getByTestId("survey-missing")).toContainText("Not enough for the sensors on ports");
  await expect(card.getByTestId("hardware-T2").or(card.getByTestId("hardware-note-T2")).first()).toContainText("the battery at 95% or more");

  // changed and undone; then left out of a fit
  await survey.getByLabel("park-01.csv: x (in)").fill("5");
  await expect(survey.getByTestId("survey-state")).toContainText("changed since");
  await survey.getByTestId("survey-undo").focus();
  await page.keyboard.press("Enter");
  await expect(survey.getByLabel("park-01.csv: x (in)")).toHaveValue("0");
  await expect(survey.getByTestId("survey-save")).toBeFocused(); // (Undo is gone: the keyboard isn't)
  await card.getByTestId("hardware-tape").uncheck();
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("hardware-verdict")).toHaveText("The session's logs tell none of the tests anything.", { timeout: MINUTE });
  // a log left out of the fits takes its place with it, and the rest are fitted
  const use = page.getByTestId("session-run").filter({ hasText: "park-05.csv" }).getByRole("checkbox");
  await use.click(); // (unticked once the server has it)
  await expect(use).not.toBeChecked();
  await expect(survey.getByTestId("survey-spot").filter({ hasText: "park-05.csv" })).toContainText("left out of the fits (Use, in the runs' table), and this place with it");
  await expect(survey.getByTestId("survey-problem")).toHaveCount(0);
  await expect(survey.getByLabel("park-05.csv: x (in)")).toHaveValue("18"); // (kept, for when it's used again)
  await card.getByTestId("hardware-tape").check();
  await card.getByTestId("hardware-fit").click();
  await expect(card.getByTestId("hardware-note-T10")).toContainText("without park-05.csv: left out of the session's fits", { timeout: MINUTE });
  await use.click();
  await expect(use).toBeChecked();
  await expect(survey.getByTestId("survey-spot").filter({ hasText: "park-05.csv" })).toContainText("read ");
  await expect(card.getByTestId("hardware-apply-field")).toBeVisible();

  // the size into the field's config, to look over and save there
  await card.getByTestId("hardware-apply-field").click();
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", FIELD);
  await expect(editor.getByTestId("config-notice")).toHaveText(`Wrote the size ${PARKED}'s taped survey measured in (1 change): look it over, then save (Ctrl+Z takes it out).`);
  await expect(editor.locator(".cm-content")).toContainText("size_in: [143.7, 143.2]");
  await page.getByRole("button", { name: `Close ${FIELD}` }).click();
  await page.getByRole("button", { name: "Don't save" }).click();
});

test("names the optional tests in the runs table, says what each measured, and offers only what each can do", async ({ page }) => {
  await open(page, REAL);
  await page.getByTestId("program-folder").fill(`${HERE}/no-program-here`); // (no plan to name them by)
  const table = page.getByTestId("runs-table");
  const run = (test: string) => page.getByTestId("session-run").filter({ hasText: `_${test}.csv` });
  await expect(run("cpu")).toContainText(/^CPU \(stationary, 5 seconds\) \(optional\)1 of 1 used/);
  await expect(run("cpu")).toContainText("the brain timed seven kernels: trig 50.0, rays 60.0,");
  await expect(run("stops")).toContainText(/^Stop comparison \(6 runs\) \(optional\)1 of 6 used/);
  await expect(run("stops")).toContainText(/hold, stopped with 0 V: rolled \d+\.\d in more, then moved 0\.0 when pushed/);
  await expect(run("tape")).toContainText("Tape survey (stationary)");
  await expect(run("tape")).toContainText("its distance sensors read 1000 mm (port 2), 400 mm (port 3)");
  await expect(run("heat")).toContainText("Heat log (by hand, fixed load)");
  await expect(run("heat")).toContainText("motor 14 went from 25 to 55 °C in 4.0 min, at 2.4 A");
  await expect(table.locator("tbody tr").last()).toContainText("heat"); // the optional ones after the session's, as the menu has them
  const offers = async (test: string) => [await run(test).getByTestId("session-run-play").count(), await run(test).getByTestId("session-run-fit").count()];
  expect(Object.fromEntries(await Promise.all(["device_check", "straight", "push", "cpu", "heat", "tape", "stops"].map(async (t) => [t, await offers(t)])))).toEqual({
    device_check: [0, 0],
    straight: [1, 1],
    push: [1, 0], // (pushed by hand: nothing the code told the motors to replay)
    cpu: [0, 0],
    heat: [0, 0],
    tape: [0, 0],
    stops: [1, 0],
  });
});

test("takes a survey before the first log, and says only of its own session why a fit can't start", async ({ page }) => {
  const today = `${HERE}/today`;
  await page.getByTestId("page-calibrate").click();
  await page.getByTestId("session-robot").selectOption(ROBOT);
  await page.getByTestId("session-path").fill(today);
  const card = page.getByTestId("session-hardware");
  const survey = card.getByTestId("survey");
  await survey.locator("summary").click();
  for (const axis of ["x", "y"]) for (const i of [0, 1, 2]) await survey.getByTestId(`span-${axis}-${i}`).fill("143.5");
  await survey.getByTestId("survey-save").click();
  await expect(survey.getByTestId("survey-saved")).toBeVisible();
  expect(file(`${today}/tape.yaml`)).toContain("x_in: [143.5, 143.5, 143.5]");

  // refused after another session is picked: that one's card has nothing to say of it
  await page.getByTestId("session-path").fill(PARKED);
  await expect(page.getByTestId("session-run").first()).toBeVisible();
  let answer = () => {};
  const held = new Promise<void>((resolve) => (answer = resolve));
  await page.route("**/api/jobs", async (route) => {
    if (route.request().method() !== "POST") return route.continue();
    await held;
    await route.fulfill({ status: 422, contentType: "application/json", body: JSON.stringify({ detail: "the parked one can't start" }) });
  });
  await card.getByTestId("hardware-fit").click();
  await page.getByTestId("session-path").fill(PRACTICE);
  await expect(card.getByTestId("hardware-practice")).toBeVisible();
  const refused = page.waitForResponse((response) => response.status() === 422);
  answer();
  await refused;
  await expect(card.getByTestId("hardware-fit")).toHaveText(/Fit/); // (drawn again since)
  await expect(card.getByTestId("page-problem")).toHaveCount(0);
  problems = problems.filter((problem) => !/^Failed to load resource: .* 422 /.test(problem)); // (as the page logs the refusal)
});

test("tells the brain's speed by a CPU profile and a log of the team's program", async ({ page }) => {
  await open(page, REAL);
  const card = page.getByTestId("session-hardware");
  // one made while the page is open is there once the folder is looked at again
  await expect(card.getByTestId("hardware-profile")).toContainText("host_cpu.json");
  await expect(card.getByTestId("hardware-profile")).not.toContainText("made_since.json");
  writeWorkspaceFile(`${HERE}/made_since.json`, file(`${HERE}/host_cpu.json`));
  await page.getByRole("button", { name: "Refresh" }).click();
  await expect(card.getByTestId("hardware-profile")).toContainText("made_since.json");
  await card.getByTestId("hardware-profile").selectOption(`${HERE}/host_cpu.json`);
  await expect(card.getByTestId("hardware-profile").locator("option:checked")).toHaveText(`${HERE}/host_cpu.json (times MCL)`);
  await card.getByTestId("hardware-localization").selectOption(`${HERE}/left_40.csv`);
  await card.getByTestId("hardware-fit").click();
  const brain = card.getByTestId("hardware-brain");
  await expect(brain).toContainText("The brain takes 25.0 times as long as this computer, from 25.0 to 25.0 by kernel", { timeout: MINUTE });
  await expect(brain).toContainText("about 5.00 ms on the brain. Your program timed it at 5.10 ms there");
  await expect(card.getByTestId("hardware-T9")).toContainText("25.0 times slower than this computer");
  expect(await jobs(page, REAL, 1)).toMatchObject([{ profile_name: `${HERE}/host_cpu.json`, localization_log_name: `${HERE}/left_40.csv` }]);

  // a survey written by hand that names a log the session hasn't got: said, taken out in the form,
  // and what else was written there stays
  const tape = `${REAL}/tape.yaml`;
  writeWorkspaceFile(tape, "# by the two of us\nx_in: [143.7, 143.7, 143.8]\ny_in: [143.2, 143.1, 143.2]\nspots:\n  - {log: gone.csv, pose: [1, 2, 0]}\n");
  await page.reload();
  await open(page, REAL);
  await expect(card.getByTestId("survey-problem")).toHaveText("⚠ no enabled, finished tape log named gone.csv");
  await expect(card.getByTestId("survey-spot").last()).toContainText("no finished Tape survey log of this name");
  await card.getByRole("button", { name: "Take gone.csv out of the survey" }).click();
  await expect(card.getByTestId("survey-save")).toBeFocused();
  await card.getByTestId("survey-save").click();
  await expect(card.getByTestId("survey-state")).toHaveText(`0 places, kept in ${tape}`);
  await expect(card.getByTestId("survey-problem")).toHaveCount(0);
  expect(file(tape)).toMatch(/^# by the two of us\nx_in: \[143\.7, 143\.7, 143\.8\]\ny_in: \[143\.2, 143\.1, 143\.2\]\nspots: \[\]\n$/);

  // how to run them: the guide's section
  await card.getByRole("link", { name: "how to" }).click();
  await expect(page.getByTestId("guide-document").getByRole("heading", { name: "5.9 The optional tests" })).toBeInViewport();
  await page.getByTestId("page-calibrate").click();

  // a session whose device check found what to fix isn't fitted, in the command's words
  await page.getByTestId("session-path").fill(FAILED);
  await expect(card.getByTestId("hardware-refused")).toContainText("found what to fix first");
  await expect(card.getByTestId("hardware-refused")).toContainText("ports 3 and 5 are swapped");
  await expect(card.getByTestId("hardware-fit")).toBeDisabled();
  await expect(card.getByTestId("hardware-report")).toHaveCount(0); // (the other session's)
});
