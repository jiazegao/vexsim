import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { expect, type Locator, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";
import { leaveAsAnswered, removeFolder, sixBarCad, writeWorkspaceFile } from "./fixtures";

// A benchmark scenario's Design view: forms beside its YAML, each change written into the text
// in place (its comments kept), Undo and Redo shared with the text. The examples are opened and
// changed, never saved.

const WORKSPACE = resolve(import.meta.dirname, "../..");
const S_CURVE = "examples/scenarios/s_curve.yaml";
const POSE = "examples/scenarios/pose_approach.yaml";
// A robot with no tracking wheel (the six-bar's CAD robot, its one taken off), for a scenario's
// localizers to be checked against: made in a folder of its own, then taken away.
const HERE = "scenariodesign-e2e";
const NO_WHEELS = `${HERE}/no_tracking_wheel.yaml`;

/** The CAD robot's text, its tracking wheel's rotation sensor taken out and its name its own. */
function withoutTrackingWheel(): string {
  const text = sixBarCad().replace(/\r\n/g, "\n");
  const rotation = /\n {2}- type: rotation\n(?: {4}.*\n)+/;
  if (!rotation.test(text)) throw new Error("examples/robots/1239e_six_bar_cad.yaml has no tracking wheel as this test knows it");
  return text.replace(rotation, "\n").replace("\nname: 1239E six-bar (CAD)\n", "\nname: 1239E six-bar (CAD), no tracking wheel\n");
}

// A scenario whose controller is a team's own, its options a list and a mapping with a list in it
const GAINS = `${HERE}/gains.yaml`;
const GAINS_SCENARIO = `version: 1
name: Gains
robot: ../examples/robots/full_omni_6m.yaml
task: {type: drive, distance_in: 48}
disturbances:
  - {type: push, at_s: 2.5, duration_s: 0.4, force_n: [0, 25]}  # the shove
controllers:
  - name: mine
    kind: "my_algos.py:make_drive"
    options:
      speeds: [60, 40]   # in/s
      gains:
        kP: 10
        kD: 0.5  # more shakes the arm
        limits: [-10, 10]
`;

let problems: string[] = []; // the page's errors, which fail the test

test.beforeAll(() => {
  writeWorkspaceFile(NO_WHEELS, withoutTrackingWheel());
  writeWorkspaceFile(GAINS, GAINS_SCENARIO);
});
test.afterAll(() => removeFolder(HERE));

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
  await page.goto(`/?token=${TOKEN}`);
});

test.afterEach(async () => {
  expect(problems).toEqual([]);
});

/** A scenario opened from the workspace list, in its Design view: the editor. */
async function design(page: Page, path: string): Promise<Locator> {
  await page.getByTestId(`item-${path}`).click({ button: "right" }); // its menu
  await page.getByTestId(`edit-${path}`).click();
  const editor = page.locator('[data-testid="config-editor"]:not([hidden])');
  await expect(editor).toHaveAttribute("data-path", path);
  await expect(editor.getByTestId("config-state")).toHaveText("no problems");
  await editor.getByTestId("view-design").click();
  await expect(editor.getByTestId("scenario-panel")).toBeVisible();
  await expect(editor.getByTestId("yaml-editor")).toBeVisible(); // its text, beside the forms
  return editor;
}

/** A line of the YAML, as the editor beside the forms shows it. */
const line = (editor: Locator, text: string | RegExp) => editor.locator(".cm-line", { hasText: text });

/** The end of the YAML in view (CodeMirror draws only the lines in view). */
const toEnd = (editor: Locator) => editor.locator(".cm-content").press("Control+End");

/** Typed into a box, and Enter: it's written. */
async function put(box: Locator, text: string) {
  await box.fill(text);
  await box.press("Enter");
}

/** Undo, until the text is the file's again. */
async function undoAll(editor: Locator) {
  const state = editor.getByTestId("config-state");
  for (let i = 0; i < 80 && /unsaved/.test((await state.textContent()) ?? ""); i++) await editor.getByTestId("undo").click();
  await expect(state).toHaveText("no problems");
}

test("a scenario's Design view writes its forms into the YAML beside them, which Undo takes back", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, S_CURVE), "utf-8");
  const editor = await design(page, S_CURVE);
  const state = editor.getByTestId("config-state");
  const notice = editor.getByTestId("config-notice");

  // what it is, and the robot and field it's for (from the scenario's folder)
  await put(editor.getByTestId("scenario-name"), "S-curve, shoved harder");
  await expect(line(editor, /^name: "S-curve, shoved harder"$/)).toHaveCount(1);
  await expect(state).toHaveText("no problems · unsaved changes");
  const about = editor.getByTestId("scenario-description");
  await about.fill("Follow an S while another robot shoves ours sideways.");
  await about.press("Tab");
  await expect(line(editor, /^description: >$/)).toHaveCount(1); // a paragraph, as it was
  await expect(line(editor, /^ {2}Follow an S while another robot shoves ours sideways\.$/)).toHaveCount(1);
  await expect(line(editor, "omni roller friction")).toHaveCount(0);
  await editor.getByTestId("scenario-robot").selectOption(NO_WHEELS);
  await expect(line(editor, /^robot: \.\.\/\.\.\/scenariodesign-e2e\/no_tracking_wheel\.yaml$/)).toHaveCount(1);
  // its localizers are checked against that robot's sensors at once
  await expect(state).toHaveText("1 error, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("localizers")).toContainText("the robot has no 'tracking wheels + IMU' localizer (its baselines: drive encoders, drive encoders + IMU)");
  await expect(editor.getByTestId("add-localizer").locator("option")).toHaveText(["Add the robot's…", "all: every one it has", "drive encoders"]);
  await editor.getByTestId("undo").click();
  await expect(line(editor, /^robot: \.\.\/robots\/full_omni_6m\.yaml$/)).toHaveCount(1);
  await expect(state).toHaveText("no problems · unsaved changes");
  await editor.getByTestId("redo").click();
  await expect(line(editor, /^robot: \.\.\/\.\.\/scenariodesign-e2e\/no_tracking_wheel\.yaml$/)).toHaveCount(1);
  await editor.getByTestId("scenario-robot").selectOption("examples/robots/full_omni_6m.yaml");
  await editor.getByTestId("scenario-field").selectOption("examples/fields/v5rc_empty.yaml");
  await toEnd(editor);
  await expect(line(editor, /^field: \.\.\/fields\/v5rc_empty\.yaml$/)).toHaveCount(1);
  await editor.getByTestId("scenario-field").selectOption(""); // none: an empty field
  await expect(line(editor, /^field:/)).toHaveCount(0);

  await editor.getByTestId("scenario-rules").selectOption("pinnacle");
  await toEnd(editor);
  await expect(line(editor, /^rules: pinnacle$/)).toHaveCount(1);
  await editor.getByTestId("scenario-rules").selectOption("");
  await expect(line(editor, /^rules:/)).toHaveCount(0);

  // each trial: the start, the sensors' noise, the battery, its time; a default is a blank
  await put(editor.getByTestId("start-x"), "-36");
  await expect(line(editor, /^start: \{x: -36, y: -20, heading: 0\}$/)).toHaveCount(1);
  await put(editor.getByTestId("start-heading"), "");
  await expect(line(editor, /^start: \{x: -36, y: -20\}$/)).toHaveCount(1);
  await put(editor.getByTestId("start-y"), "-24");
  await expect(line(editor, /^start: \{x: -36, y: -24\}$/)).toHaveCount(1);
  for (const preset of ["uncalibrated", "calibrated"]) {
    await editor.getByTestId("scenario-noise").selectOption(preset);
    await expect(line(editor, `noise: ${preset}`)).toHaveCount(1);
  }
  await editor.getByTestId("scenario-noise").selectOption("harsh");
  await expect(line(editor, /^noise: harsh$/)).toHaveCount(1);
  await editor.getByTestId("scenario-noise").selectOption(""); // each sensor's own
  await expect(line(editor, /^noise:/)).toHaveCount(0);
  await put(editor.getByTestId("scenario-time_limit_s"), "0"); // what can't be isn't written: it says why
  await expect(notice).toHaveText("Time limit is more than 0.");
  await expect(editor.getByTestId("scenario-time_limit_s")).toHaveValue("10");
  await expect(editor.getByTestId("scenario-time_limit_s")).toHaveAttribute("placeholder", "15"); // blank: the model's, not the file's 10
  await put(editor.getByTestId("scenario-time_limit_s"), "12");
  await expect(line(editor, /^time_limit_s: 12$/)).toHaveCount(1);
  await expect(editor.getByTestId("scenario-battery_soc")).toHaveAttribute("placeholder", "1"); // its default
  await put(editor.getByTestId("scenario-battery_soc"), "0.9");
  await put(editor.getByTestId("scenario-settle_window_s"), "1");
  await toEnd(editor);
  await expect(line(editor, /^battery_soc: 0\.9$/)).toHaveCount(1);
  await expect(line(editor, /^settle_window_s: 1$/)).toHaveCount(1);
  await put(editor.getByTestId("scenario-settle_window_s"), "");
  await expect(line(editor, /^settle_window_s:/)).toHaveCount(0);

  // the path: a point moved, one added at the end, the first taken away; its tolerance, the default
  await put(editor.getByLabel("Waypoint 2 x (in)"), "-5");
  await expect(line(editor, /^ {2}waypoints: \[\[-40, -20\], \[-5, -20\], \[10, 10\], \[40, 10\]\]$/)).toHaveCount(1);
  await editor.getByTestId("add-waypoint").click();
  await expect(line(editor, "waypoints: [[-40, -20], [-5, -20], [10, 10], [40, 10], [70, 10]]")).toHaveCount(1);
  await editor.getByRole("button", { name: "Remove waypoint 1" }).click();
  await expect(line(editor, "waypoints: [[-5, -20], [10, 10], [40, 10], [70, 10]]")).toHaveCount(1);
  await put(editor.getByTestId("task-tolerance_in"), "");
  await expect(line(editor, "tolerance_in")).toHaveCount(0);
  await expect(editor.getByTestId("task-tolerance_in")).toHaveAttribute("placeholder", "2");

  // a vexsim_motions controller's options are checked as vexsim bench checks them, at their line
  await put(editor.getByTestId("controller-2-option-odometry-value"), "tracking");
  await expect(line(editor, "{name: LTV on drive encoders, kind: vexsim_motions, options: {odometry: tracking}}")).toHaveCount(1);
  await expect(editor.getByTestId("controller-2")).toContainText("odometry must be one of tracking_wheels, drive, got 'tracking'");
  await expect(state).toHaveText("1 error, 0 warnings · unsaved changes");
  await put(editor.getByTestId("controller-2-option-odometry-value"), "tracking_wheels");
  await expect(state).toHaveText("no problems · unsaved changes");

  // another task: what it needs is written in, from where the path went; what it hasn't, taken out
  await editor.getByTestId("task-type").selectOption("move_to_pose");
  await expect(line(editor, /^ {2}type: move_to_pose$/)).toHaveCount(1);
  await expect(line(editor, "waypoints")).toHaveCount(0);
  await expect(line(editor, /^ {2}x: 70$/)).toHaveCount(1); // the path's end
  await expect(line(editor, /^ {2}y: 10$/)).toHaveCount(1);
  await expect(line(editor, /^ {2}heading: 17\.8$/)).toHaveCount(1); // facing the way there from the start
  await expect(notice).toHaveText("pure pursuit, LTV, LTV on drive encoders, RAMSETE and textbook RAMSETE (Python) can't do a move_to_pose task: give each a kind that can (boomerang), or your own.");
  await expect(state).toHaveText("5 errors, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("controller-1-kind").locator("option:checked")).toHaveText("vexsim_motions: not one a move_to_pose task has");
  await expect(editor.getByTestId("controller-1")).toContainText("'vexsim_motions' can't do a move_to_pose task");
  await put(editor.getByTestId("task-heading"), "90");
  await expect(line(editor, /^ {2}heading: 90$/)).toHaveCount(1);
  await put(editor.getByTestId("task-heading_tolerance_deg"), "4");
  await expect(line(editor, /^ {2}heading_tolerance_deg: 4$/)).toHaveCount(1);
  await editor.getByTestId("controller-0-kind").selectOption("boomerang");
  await expect(line(editor, "- {name: pure pursuit, kind: boomerang}")).toHaveCount(1);
  await expect(state).toHaveText("4 errors, 0 warnings · unsaved changes");
  await editor.getByTestId("task-type").selectOption("move_to_point");
  await expect(line(editor, /^ {2}heading/)).toHaveCount(0);
  const forwards = editor.getByTestId("task-forwards"); // (as the YAML says: it changes once that's written)
  await forwards.click();
  await expect(line(editor, /^ {2}forwards: false$/)).toHaveCount(1);
  await expect(forwards).not.toBeChecked();
  await forwards.click(); // forwards: its default, left out
  await expect(line(editor, "forwards")).toHaveCount(0);
  await expect(forwards).toBeChecked();
  await put(editor.getByTestId("task-x"), "60");
  await put(editor.getByTestId("task-y"), "12");
  await expect(line(editor, /^ {2}x: 60$/)).toHaveCount(1);
  await expect(line(editor, /^ {2}y: 12$/)).toHaveCount(1);
  await editor.getByTestId("task-type").selectOption("drive");
  await expect(line(editor, /^ {2}distance_in: 102\.5$/)).toHaveCount(1); // as far as the point was
  await put(editor.getByTestId("task-distance_in"), "-30");
  await expect(line(editor, /^ {2}distance_in: -30$/)).toHaveCount(1);
  await editor.getByTestId("task-type").selectOption("turn_to_heading");
  await expect(line(editor, /^ {2}heading: 90$/)).toHaveCount(1); // a quarter turn from the start
  await expect(line(editor, "distance_in")).toHaveCount(0);

  // what each seed varies
  for (const [key, value] of [["element_offset_in", "1"], ["piece_offset_in", "0.5"], ["field_size_in", "140.4"]]) {
    const box = editor.getByTestId("randomize-" + key);
    await put(box, value);
    await expect(line(editor, key + ": " + value)).toHaveCount(1);
    await put(box, "");
    await expect(line(editor, key + ":")).toHaveCount(0);
  }
  await put(editor.getByTestId("randomize-start_xy_in"), "1");
  await expect(line(editor, /^ {2}start_xy_in: 1$/)).toHaveCount(1);
  await put(editor.getByTestId("randomize-start_heading_deg"), "");
  await expect(line(editor, "start_heading_deg")).toHaveCount(0);
  await put(editor.getByTestId("randomize-battery_soc"), "1, 0.5");
  await expect(notice).toHaveText('The battery\'s range is low, then high: "1, 0.5" isn\'t.');
  await put(editor.getByTestId("randomize-battery_soc"), "0.5, 1");
  await expect(line(editor, /^ {2}battery_soc: \[0\.5, 1\]$/)).toHaveCount(1);
  await put(editor.getByTestId("param-wheel.omni.lateral_mu-low"), "0.1");
  await expect(line(editor, /^ {4}wheel\.omni\.lateral_mu: \[0\.1, 0\.25\]$/)).toHaveCount(1);
  await put(editor.getByTestId("param-wheel.omni.lateral_mu-high"), "0.05");
  await expect(notice).toHaveText("wheel.omni.lateral_mu's range is low, then high: high can't be under 0.1.");
  await editor.getByTestId("add-param").selectOption("motor.free_current_a");
  await expect(line(editor, /^ {4}motor\.free_current_a: \[0\.135, 0\.165\]$/)).toHaveCount(1); // the model's 0.15, give or take
  await editor.getByLabel("Parameter 2").selectOption("battery.internal_resistance_ohm");
  await expect(line(editor, /^ {4}battery\.internal_resistance_ohm: \[0\.135, 0\.165\]$/)).toHaveCount(1);
  await editor.getByRole("button", { name: "Stop varying battery.internal_resistance_ohm" }).click();
  await expect(line(editor, "battery.internal_resistance_ohm")).toHaveCount(0);

  // Undo takes it all back, change by change: the text is the file's again
  await undoAll(editor);
  await editor.getByTestId("view-yaml").click(); // the text alone, as it was
  await expect(editor.getByTestId("scenario-panel")).toHaveCount(0);
  await expect(line(editor, /^name: S-curve under a mid-path shove$/)).toHaveCount(1);
  expect(readFileSync(resolve(WORKSPACE, S_CURVE), "utf-8")).toBe(original); // never saved
});

test("a description left just as its write comes back is written once", async ({ page }) => {
  const editor = await design(page, S_CURVE);
  const written: unknown[] = []; // each write's edits
  page.on("request", (r) => r.url().endsWith("/api/config/patch") && written.push(r.postDataJSON().edits));
  // written with Ctrl+Enter, and the box left as that write's answer comes in, before the page is
  // drawn with it
  const about = editor.getByTestId("scenario-description");
  await leaveAsAnswered(page, "/api/config/patch");
  await about.fill("Follow an S while another robot shoves ours sideways.");
  await about.press("Control+Enter");
  await expect(about).not.toBeFocused();
  // then its name: written after anything else the description's box wrote
  const named = page.waitForResponse((r) => r.url().endsWith("/api/config/patch") && JSON.stringify(r.request().postDataJSON().edits).includes('"name"'));
  await put(editor.getByTestId("scenario-name"), "S-curve, shoved harder");
  await named;
  expect(written).toEqual([[{ location: "description", op: "set", value: "Follow an S while another robot shoves ours sideways." }], [{ location: "name", op: "set", value: "S-curve, shoved harder" }]]);
  await expect(line(editor, /^ {2}Follow an S while another robot shoves ours sideways\.$/)).toHaveCount(1);
});

test("adds and takes away a disturbance, a localizer, a controller and an option", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, POSE), "utf-8");
  const editor = await design(page, POSE);
  const state = editor.getByTestId("config-state");
  const notice = editor.getByTestId("config-notice");
  const items = (testid: string) => editor.getByTestId(testid).locator("[data-path]");

  // disturbances: a push beside the IMU's bias step, in its style; a liftoff on a tracking wheel
  await editor.getByTestId("add-push").click();
  await expect(line(editor, /^ {2}- \{type: push, at_s: 1, duration_s: 0\.3, force_n: \[0, 25\]\}$/)).toHaveCount(1);
  await put(editor.getByTestId("disturbance-1-force-x"), "-5");
  await put(editor.getByTestId("disturbance-1-force-y"), "40");
  await put(editor.getByTestId("disturbance-1-at_s"), "2.5");
  await put(editor.getByTestId("disturbance-1-duration_s"), "0.5");
  await expect(line(editor, "- {type: push, at_s: 2.5, duration_s: 0.5, force_n: [-5, 40]}")).toHaveCount(1);
  await editor.getByTestId("add-tracking_wheel_liftoff").click();
  await expect(line(editor, "- {type: tracking_wheel_liftoff, at_s: 1, duration_s: 0.2, port: 11}")).toHaveCount(1); // the robot's first
  await editor.getByTestId("disturbance-2-port").selectOption("12");
  await expect(line(editor, "- {type: tracking_wheel_liftoff, at_s: 1, duration_s: 0.2, port: 12}")).toHaveCount(1);
  await editor.getByTestId("disturbance-0-port").selectOption("10"); // the bias step: the IMU on 10, not every IMU
  await put(editor.getByTestId("disturbance-0-deg_per_s"), "-1");
  await expect(line(editor, "- {type: imu_bias_step, at_s: 1.0, deg_per_s: -1, port: 10}")).toHaveCount(1);
  await editor.getByTestId("disturbance-0-port").selectOption(""); // every IMU again
  await expect(line(editor, "- {type: imu_bias_step, at_s: 1.0, deg_per_s: -1}")).toHaveCount(1);
  await editor.getByTestId("add-imu_bias_step").click();
  await expect(items("disturbances")).toHaveCount(4);
  await editor.getByTestId("remove-disturbance-0").click();
  await expect(line(editor, "deg_per_s: -1")).toHaveCount(0);
  await expect(items("disturbances")).toHaveCount(3);
  await expect(state).toHaveText("no problems · unsaved changes");

  // localizers: one of the robot's, one of your own (file.py:factory), one taken away
  await editor.getByTestId("add-localizer").selectOption("drive encoders");
  await expect(line(editor, /^localizers: \[tracking wheels \+ IMU, drive encoders\]$/)).toHaveCount(1);
  const own = editor.getByTestId("add-localizer-file-text");
  await own.fill("make_ekf");
  await editor.getByTestId("add-localizer-file").click();
  await expect(notice).toContainText('One of your own is file.py:factory, a Python file (from the scenario\'s folder) and the function in it that makes it: "make_ekf" isn\'t.');
  await own.fill("my_algos.py:make_ekf");
  await own.press("Enter");
  await expect(line(editor, /^localizers: \[tracking wheels \+ IMU, drive encoders, "my_algos\.py:make_ekf"\]$/)).toHaveCount(1);
  await expect(own).toHaveValue("");
  await editor.getByTestId("remove-localizer-0").click();
  await expect(line(editor, /^localizers: \[drive encoders, "my_algos\.py:make_ekf"\]$/)).toHaveCount(1);
  await expect(editor.getByTestId("localizer-list").locator("li")).toHaveText(["drive encoders×", "my_algos.py:make_ekf×"]);

  // a controller added, named apart from the others (a name it has already isn't given)
  await editor.getByTestId("add-controller").click();
  await expect(line(editor, /^ {2}- \{name: boomerang, kind: boomerang\}$/)).toHaveCount(1);
  await put(editor.getByTestId("controller-2-name"), "boomerang 9V");
  await expect(notice).toHaveText("There's a controller named boomerang 9V already.");
  await put(editor.getByTestId("controller-2-name"), "boomerang 10V");
  await expect(line(editor, "- {name: boomerang 10V, kind: boomerang}")).toHaveCount(1);
  // an option added, one changed and renamed, one taken away (its options with it, the last)
  await editor.getByTestId("controller-2-new-option").fill("max_volts");
  await editor.getByTestId("controller-2-new-option-value").fill("10");
  await editor.getByTestId("controller-2-add-option").click();
  await expect(line(editor, "- {name: boomerang 10V, kind: boomerang, options: {max_volts: 10}}")).toHaveCount(1);
  await expect(editor.getByTestId("controller-2-new-option")).toHaveValue("");
  await put(editor.getByTestId("controller-2-option-max_volts-value"), "11");
  await expect(line(editor, "options: {max_volts: 11}}")).toHaveCount(1);
  await put(editor.getByLabel("boomerang 10V option max_volts: its name"), "lead_in");
  await expect(line(editor, "- {name: boomerang 10V, kind: boomerang, options: {lead_in: 11}}")).toHaveCount(1);
  // a name the controller doesn't take is said at once (every trial would fail on it)
  await expect(editor.getByTestId("controller-2")).toContainText("boomerang has no option 'lead_in' (its options: lead, max_volts, ");
  await put(editor.getByLabel("boomerang 10V option lead_in: its name"), "lead");
  await expect(line(editor, "- {name: boomerang 10V, kind: boomerang, options: {lead: 11}}")).toHaveCount(1);
  await expect(editor.getByTestId("controller-2")).not.toContainText("has no option");
  await editor.getByTestId("remove-controller-1-option-max_volts").click();
  await expect(line(editor, /^ {2}- \{name: boomerang 12V, kind: boomerang\}$/)).toHaveCount(1);
  // its kind: a PROS project's code (the workspace's projects, from the scenario's folder), your own, the task's default
  await editor.getByTestId("controller-0-kind").selectOption("pros");
  await expect(line(editor, "- {name: boomerang 9V, kind: pros, project: ../pros_projects/1239e_six_bar_fblib}")).toHaveCount(1);
  await editor.getByTestId("controller-0-project").selectOption("../pros_projects/lemlib_bench");
  await expect(line(editor, "- {name: boomerang 9V, kind: pros, project: ../pros_projects/lemlib_bench}")).toHaveCount(1);
  await editor.getByTestId("controller-0-kind").selectOption("factory");
  await put(editor.getByTestId("controller-0-factory"), "my_algos.py:make_boomerang");
  await expect(line(editor, /^ {2}- \{name: boomerang 9V, kind: "my_algos\.py:make_boomerang"\}$/)).toHaveCount(1); // only pros takes a project
  await editor.getByTestId("controller-0-kind").selectOption("");
  await expect(line(editor, /^ {2}- \{name: boomerang 9V\}$/)).toHaveCount(1);
  await expect(state).toHaveText("no problems · unsaved changes");
  // controllers taken away: the last leaves the task's default
  await editor.getByTestId("remove-controller-2").click();
  await expect(line(editor, "boomerang 10V")).toHaveCount(0);
  await editor.getByTestId("remove-controller-1").click();
  await editor.getByTestId("remove-controller-0").click();
  await expect(line(editor, /^controllers:/)).toHaveCount(0);
  await expect(editor.getByTestId("controllers")).toContainText("None written: it runs the task's default, boomerang.");

  // a robot that doesn't load: its sensors aren't known, so a port is typed, and a liftoff isn't put in
  await line(editor, "robot: ../robots/full_omni_6m.yaml").click(); // in the text beside the forms
  await page.keyboard.press("Home");
  await page.keyboard.press("Shift+End");
  await page.keyboard.type("robot: ../robots/gone.yaml");
  await expect(state).toHaveText("1 error, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("scenario-panel")).toContainText("../robots/gone.yaml isn't there (paths are from the scenario's folder)");
  await expect(editor.getByTestId("localizers")).toContainText("The robot's config doesn't load, so which localizers it has isn't known.");
  await editor.getByTestId("add-tracking_wheel_liftoff").click();
  await expect(notice).toHaveText("Which tracking wheel lifts off? The robot's config doesn't load, so its sensors aren't known: fix it first, or write the liftoff in the YAML.");
  const liftoff = editor.getByTestId("disturbance-1-port");
  await expect(liftoff).toHaveValue("12");
  await put(liftoff, "12.5");
  await expect(notice).toHaveText('Tracking wheel liftoff 2 rotation sensor port: a port is a whole number, "12.5" isn\'t.');
  await put(liftoff, "13");
  await expect(line(editor, "- {type: tracking_wheel_liftoff, at_s: 1, duration_s: 0.2, port: 13}")).toHaveCount(1);
  const imu = editor.getByTestId("disturbance-2-port"); // every IMU: blank
  await expect(imu).toHaveAttribute("placeholder", "every");
  await put(imu, "10");
  await expect(line(editor, "- {type: imu_bias_step, at_s: 1, deg_per_s: 0.5, port: 10}")).toHaveCount(1);
  await put(imu, "");
  await expect(line(editor, "- {type: imu_bias_step, at_s: 1, deg_per_s: 0.5}")).toHaveCount(1);

  await undoAll(editor);
  expect(readFileSync(resolve(WORKSPACE, POSE), "utf-8")).toBe(original); // never saved
});

test("a disturbance becomes another type in place, and an option that's a list or a mapping is changed part by part", async ({ page }) => {
  const editor = await design(page, GAINS);
  const state = editor.getByTestId("config-state");

  // the push becomes a liftoff at its own time, as long; then a bias step; each one Undo
  const type = editor.getByTestId("disturbance-0-type");
  await expect(type).toHaveValue("push");
  await type.selectOption("tracking_wheel_liftoff");
  await expect(line(editor, /^ {2}- \{type: tracking_wheel_liftoff, at_s: 2\.5, duration_s: 0\.4, port: 11\} {2}# the shove$/)).toHaveCount(1);
  await expect(editor.getByTestId("disturbance-0-at_s")).toHaveValue("2.5");
  await expect(state).toHaveText("no problems · unsaved changes");
  await type.selectOption("imu_bias_step");
  await expect(line(editor, /^ {2}- \{type: imu_bias_step, at_s: 2\.5, deg_per_s: 0\.5\} {2}# the shove$/)).toHaveCount(1);
  await editor.getByTestId("undo").click();
  await expect(type).toHaveValue("tracking_wheel_liftoff");
  await editor.getByTestId("undo").click();
  await expect(state).toHaveText("no problems");

  // an option's list, each item in a box: one changed, one added like the last, one taken away
  const controller = editor.getByTestId("controller-0");
  await put(controller.getByLabel("mine option speeds item 2", { exact: true }), "45");
  await expect(line(editor, /^ {6}speeds: \[60, 45\] {3}# in\/s$/)).toHaveCount(1);
  await controller.getByRole("button", { name: "Add an item to mine option speeds" }).click();
  await expect(line(editor, /^ {6}speeds: \[60, 45, 45\] {3}# in\/s$/)).toHaveCount(1);
  await controller.getByRole("button", { name: "Remove mine option speeds item 1" }).click();
  await expect(line(editor, /^ {6}speeds: \[45, 45\] {3}# in\/s$/)).toHaveCount(1);
  // a mapping's: a value, a name, a new one; and a list in it
  await put(controller.getByLabel("mine option gains kP", { exact: true }), "12");
  await put(controller.getByLabel("mine option gains kD: its name"), "damping");
  await controller.getByLabel("mine option gains: a new value's name").fill("kI");
  await controller.getByLabel("mine option gains: the new value").fill("0.1");
  await controller.getByLabel("mine option gains: the new value").press("Enter");
  await put(controller.getByLabel("mine option gains limits item 1", { exact: true }), "-9");
  await expect(line(editor, /^ {8}kP: 12$/)).toHaveCount(1);
  await expect(line(editor, /^ {8}damping: 0\.5 {2}# more shakes the arm$/)).toHaveCount(1);
  await expect(line(editor, /^ {8}limits: \[-9, 10\]$/)).toHaveCount(1);
  await expect(line(editor, /^ {8}kI: 0\.1$/)).toHaveCount(1);
  await put(controller.getByLabel("mine option gains kI: its name"), "kP");
  await expect(editor.getByTestId("config-notice")).toHaveText("There's a kP already.");
  await expect(state).toHaveText("no problems · unsaved changes");
  await undoAll(editor);
});

test("the start and the task's target are dragged on the field, or moved by keys", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, POSE), "utf-8");
  const editor = await design(page, POSE);
  const diagram = editor.getByTestId("scenario-diagram");
  await expect(diagram).toHaveAttribute("data-view", /,/);
  await diagram.scrollIntoViewIfNeeded();
  const at = async (x: number, y: number): Promise<[number, number]> => {
    const box = (await diagram.boundingBox())!;
    const [scale, cx, cy] = (await diagram.getAttribute("data-view"))!.split(",").map(Number);
    return [box.x + box.width / 2 + (x - cx) * scale, box.y + box.height / 2 - (y - cy) * scale];
  };
  const drag = async (from: [number, number], to: [number, number], said: string) => {
    await page.mouse.move(...from);
    await page.mouse.down();
    await page.mouse.move(...to, { steps: 5 });
    await expect(editor.getByTestId("scenario-readout")).toHaveText(said);
    await page.mouse.up();
  };

  // the target, to half an inch: its two numbers, where they're written
  await drag(await at(30, 30), await at(36, 24), "Target: (36, 24), 90°");
  await expect(line(editor, /^task: \{type: move_to_pose, x: 36, y: 24, heading: 90\}$/)).toHaveCount(1);
  await expect(editor.getByTestId("task-x")).toHaveValue("36");
  await expect(editor.getByTestId("pick-target")).toHaveAttribute("aria-pressed", "true");
  // then by the arrow keys, two presses at once being two steps, finer with Shift; [ and ] turn it
  await diagram.focus();
  await page.keyboard.press("ArrowLeft");
  await page.keyboard.press("ArrowLeft");
  await page.keyboard.press("Shift+ArrowUp");
  await page.keyboard.press("]");
  await expect(line(editor, /^task: \{type: move_to_pose, x: 35, y: 24\.1, heading: 105\}$/)).toHaveCount(1);
  await expect(editor.getByTestId("scenario-picked")).toHaveText("Target: (35, 24.1), 105°");
  // the start, which wasn't written: dragged by the robot, inside the walls
  await drag(await at(0, 0), await at(-100, -24), "Start: (-64.5, -24), 0°");
  await expect(line(editor, /^start:/)).toHaveCount(1);
  await expect(editor.getByTestId("start-x")).toHaveValue("-64.5");
  await expect(editor.getByTestId("start-y")).toHaveValue("-24");
  // picked by its button, its keys work from there; and one Undo a change
  await editor.getByTestId("pick-start").press("ArrowRight");
  await expect(editor.getByTestId("start-x")).toHaveValue("-64");
  await page.keyboard.press("Control+z");
  await expect(editor.getByTestId("start-x")).toHaveValue("-64.5");
  await expect(editor.getByTestId("config-state")).toHaveText("no problems · unsaved changes");

  // a path's points are each picked; a drive's end stays on the line it drives
  await editor.getByTestId("task-type").selectOption("follow");
  await expect(editor.getByRole("group", { name: "What the arrow keys move" }).getByRole("button")).toHaveText(["Start", "1", "2"]);
  await editor.getByRole("button", { name: "Waypoint 2", exact: true }).press("ArrowUp");
  await expect(editor.getByLabel("Waypoint 2 y (in)")).toHaveValue("24.5"); // (from 24.1, onto the half inch)
  await editor.getByTestId("task-type").selectOption("drive");
  await editor.getByTestId("pick-target").click();
  const before = Number(await editor.getByTestId("task-distance_in").inputValue());
  await editor.getByTestId("pick-target").press("ArrowUp");
  await expect(editor.getByTestId("task-distance_in")).toHaveValue(String(Math.round((before + 0.5) * 2) / 2));

  await undoAll(editor);
  expect(readFileSync(resolve(WORKSPACE, POSE), "utf-8")).toBe(original); // never saved
});

test("a change that would leave a scenario vexsim bench can't load isn't made, and the editor says why", async ({ page }) => {
  const editor = await design(page, POSE);
  // (the server's answer as it would be if the change broke it: nothing the forms send does)
  await page.route("**/api/config/patch", async (route) => {
    const response = await route.fetch();
    const answer = await response.json();
    answer.check.scenario = null;
    answer.check.issues = [{ severity: "error", location: "time_limit_s", message: "Input should be greater than 0", span: null }];
    await route.fulfill({ response, json: answer });
  });
  await put(editor.getByTestId("scenario-time_limit_s"), "7");
  await expect(editor.getByTestId("config-notice")).toHaveText("That would leave a scenario vexsim bench can't load (time_limit_s: Input should be greater than 0), so it wasn't made.");
  await expect(editor.getByTestId("scenario-time_limit_s")).toHaveValue("6");
  await expect(line(editor, /^time_limit_s: 6$/)).toHaveCount(1);
  await expect(editor.getByTestId("config-state")).toHaveText("no problems"); // nothing written
});

test("a scenario's seeds, its 15 s check, its voltage cap and how its field varies", async ({ page }) => {
  const original = readFileSync(resolve(WORKSPACE, POSE), "utf-8");
  const editor = await design(page, POSE);
  const notice = editor.getByTestId("config-notice");

  // the check 15 s in: by the time limit (6 s here), or as it's said
  const check = editor.getByTestId("scenario-check_awp");
  await expect(check.locator("option").first()).toHaveText("By the time limit: off (under 15 s)");
  await put(editor.getByTestId("scenario-time_limit_s"), "15");
  await expect(check.locator("option").first()).toHaveText("By the time limit: on");
  await check.selectOption("false");
  await toEnd(editor);
  await expect(line(editor, /^check_awp: false$/)).toHaveCount(1);
  await check.selectOption("");
  await expect(line(editor, /^check_awp:/)).toHaveCount(0);

  // the voltage cap: one assumed, both compared, or the robot's own
  const cap = editor.getByTestId("scenario-voltage_cap");
  await cap.selectOption("rated");
  await expect(line(editor, /^assume: \{voltage_cap: \[rated\]\}$/)).toHaveCount(1);
  await cap.selectOption("both");
  await expect(line(editor, /^assume: \{voltage_cap: \[none, rated\]\}$/)).toHaveCount(1);
  await expect(cap).toHaveValue("both");
  await cap.selectOption("");
  await expect(line(editor, /^assume:/)).toHaveCount(0);

  // a grid's seeds: a list of robots brings a run, and either one taken out takes both
  const seeds = editor.getByTestId("scenario-seeds");
  await expect(seeds.getByTestId("seeds-summary")).toHaveText("As many as each benchmark is run for, every seed a robot and a run of its own.");
  await put(editor.getByTestId("scenario-robot_seeds"), "0-3, 7");
  await expect(notice).toHaveText("A grid has both, so its runs' seeds are 0 to start with.");
  await expect(line(editor, /^robot_seeds: \[0, 1, 2, 3, 7\]$/)).toHaveCount(1);
  await expect(line(editor, /^run_seeds: \[0\]$/)).toHaveCount(1);
  await put(editor.getByTestId("scenario-run_seeds"), "10, 11, 11");
  await expect(notice).toHaveText("The runs' seeds: 11 is there twice.");
  await put(editor.getByTestId("scenario-run_seeds"), "10, 11, 12");
  await expect(editor.getByTestId("scenario-run_seeds")).toHaveValue("10-12");
  await expect(seeds.getByTestId("seeds-summary")).toHaveText("5 robots × 3 runs: 15 trials of each combination");
  await put(editor.getByTestId("scenario-robot_seeds"), "");
  await expect(notice).toHaveText("A grid needs both its robots' seeds and its runs', so both are taken out.");
  await expect(line(editor, /^(robot|run)_seeds:/)).toHaveCount(0);

  // places vary by an offset or by a spread, not both; one field for each robot
  await put(editor.getByTestId("randomize-field_xy_in"), "0.5");
  await expect(line(editor, /^ {2}field_xy_in: 0\.5$/)).toHaveCount(1);
  await put(editor.getByTestId("randomize-element_offset_in"), "1");
  await expect(notice).toHaveText("Places vary by Spread as it is: clear that first, to give an offset.");
  await expect(editor.getByTestId("randomize-element_offset_in")).toHaveValue("");
  await put(editor.getByTestId("randomize-field_xy_in"), "");
  await expect(line(editor, /field_xy_in/)).toHaveCount(0);
  await put(editor.getByTestId("randomize-element_offset_in"), "1");
  await editor.getByTestId("randomize-fix_field_offsets").click();
  await expect(line(editor, /^ {2}fix_field_offsets: true$/)).toHaveCount(1);
  await editor.getByTestId("randomize-fix_field_offsets").click();
  await expect(line(editor, /fix_field_offsets/)).toHaveCount(0);
  await expect(editor.getByTestId("config-state")).toHaveText("no problems · unsaved changes");

  // rules misspelled in the text are its own mistake, said once (the robot was blamed too)
  await editor.locator(".cm-content").press("Control+End");
  await page.keyboard.type("rules: overide");
  await expect(editor.getByTestId("config-state")).toHaveText("1 error, 0 warnings · unsaved changes");
  await expect(editor.getByTestId("config-problems")).toContainText("rules");
  await expect(editor.getByTestId("config-problems")).not.toContainText("isn't a robot config that loads");

  await undoAll(editor);
  expect(readFileSync(resolve(WORKSPACE, POSE), "utf-8")).toBe(original); // never saved
});
