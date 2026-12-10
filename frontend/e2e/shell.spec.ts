import { copyFileSync, mkdirSync, readFileSync, realpathSync, rmSync, writeFileSync } from "node:fs";
import { createRequire } from "node:module";
import { basename, join, resolve } from "node:path";
import type { Page, Route } from "@playwright/test";
import { expect, test } from "@playwright/test";
import { NEW, NEW_URL, PORT, RESULTS, RUNS, TOKEN, USER } from "../playwright.config";

// Phase 27.8: the app itself, from its menu (⋯, at the end of the top bar): Open folder…, a
// folder vexsim was started on or one inside this one, opened in place of this one; Shortcuts to
// this folder…; the VS Code extension; About this folder…; Stop vexsim. What would change this
// computer (a shortcut, an installed extension) or stop the tests' server is answered here by
// the test, not the server: its tests are pytest's (tests/test_desktop.py, tests/test_folders.py).

const REPO = resolve(import.meta.dirname, "../.."); // what the test server opened
const AXE = readFileSync(createRequire(import.meta.url).resolve("axe-core/axe.min.js"), "utf-8");
const PROJECT = join(NEW, "fblib"); // a PROS project inside the new folder, with its own saved runs
const AUTH = { headers: { authorization: `Bearer ${TOKEN}` } };
/** The page's title on a folder (its tab's): the folder it's open on, by its name. */
const titled = (folder: string) => `vexsim · ${folder}`;

let problems: string[] = [];

test.beforeEach(async ({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
});

test.afterEach(async ({ page }) => {
  expect(problems).toEqual([]);
  for (const base of [`http://127.0.0.1:${PORT}`, NEW_URL]) {
    for (const session of await (await page.request.get(`${base}/api/sessions`, AUTH)).json()) {
      if (session.state !== "stopped") await page.request.delete(`${base}/api/sessions/${session.id}`, AUTH);
    }
  }
  // the new folder's server back on its folder, as start.spec.ts has it, with nothing in it (by
  // its real path, as the server offers it)
  await page.request.post(`${NEW_URL}/api/folders/open`, { ...AUTH, data: { path: realpathSync.native(NEW) } });
  rmSync(PROJECT, { recursive: true, force: true });
});

/** What's seriously wrong with the page as it is (axe-core), in the light theme and the dark one. */
async function audit(page: Page, scene: string) {
  for (const scheme of ["light", "dark"] as const) {
    await page.emulateMedia({ colorScheme: scheme });
    await page.waitForTimeout(150);
    await page.evaluate(AXE);
    const found = (await page.evaluate(async () => {
      const axe = (window as unknown as { axe: { run: (context: Document, options: object) => Promise<{ violations: unknown[] }> } }).axe;
      return (await axe.run(document, { resultTypes: ["violations"] })).violations;
    })) as { id: string; impact: string | null; nodes: { html: string }[] }[];
    const serious = found.filter((v) => v.impact === "serious" || v.impact === "critical").map((v) => `${v.id}: ${v.nodes[0]?.html.slice(0, 160)}`);
    expect.soft(serious, `${scene}, ${scheme}`).toEqual([]);
  }
  await page.emulateMedia({ colorScheme: "light" });
}

/** One of the app menu's items, from its button. */
async function fromMenu(page: Page, item: string) {
  await page.getByTestId("app-menu").click();
  await page.getByTestId(item).click();
}

/** A PROS project inside the new folder, as an FBLib checkout is: its own robot and saved runs. */
function fblibInside() {
  mkdirSync(join(PROJECT, "src"), { recursive: true });
  mkdirSync(join(PROJECT, "include", "FBLib"), { recursive: true });
  writeFileSync(join(PROJECT, "project.pros"), "{}\n");
  writeFileSync(join(PROJECT, "include", "FBLib", "Chassis.hpp"), "// FBLib\n");
  mkdirSync(join(PROJECT, "sim", "robots"), { recursive: true });
  copyFileSync(join(REPO, "examples", "robots", "full_omni_6m.yaml"), join(PROJECT, "sim", "robots", "six_bar.yaml"));
  mkdirSync(join(PROJECT, ".vexsim"), { recursive: true });
  writeFileSync(join(PROJECT, ".vexsim", "launch.yaml"), "configurations:\n  - name: Left 2 pin\n    robot: sim/robots/six_bar.yaml\n");
}

test("Open folder: a project inside this folder, then the folder vexsim was started on", async ({ page, context }) => {
  fblibInside();
  const here = realpathSync.native(NEW);
  const project = realpathSync.native(PROJECT);
  await page.goto(`${NEW_URL}/?token=${TOKEN}`);
  await expect(page).toHaveTitle(titled(basename(NEW)));
  await expect(page.getByTestId("item-fblib")).toBeVisible(); // one item of the list here

  // "Start here" points at it
  await page.getByTestId("first-run-open-folder").click();
  const dialog = page.getByTestId("folders-dialog");
  await expect(dialog).toBeVisible();
  await expect(dialog.getByTestId(`folder-${here}`)).toBeDisabled(); // open now
  await expect(dialog.getByTestId(`folder-${here}`)).toContainText("open now");
  const inside = dialog.getByTestId(`folder-${project}`);
  await expect(inside).toContainText("PROS project with FBLib, with its own saved runs and robots");
  await audit(page, "Open folder");

  // another page on this folder: it's told when another is opened in its place
  const other = await context.newPage();
  other.on("pageerror", (error) => problems.push(String(error)));
  await other.goto(`${NEW_URL}/?token=${TOKEN}`);
  await expect(other).toHaveTitle(titled(basename(NEW)));

  await inside.click();
  await expect(page).toHaveTitle(titled("fblib")); // the page, loaded again on it
  await expect(page.getByTestId("item-sim/robots/six_bar.yaml")).toBeVisible();
  await expect(page.getByTestId("config").locator("option", { hasText: "Left 2 pin" })).toHaveCount(1);
  expect(new URL(page.url()).port).toBe(new URL(NEW_URL).port); // the same server

  await other.getByTestId("refresh").click(); // its next look at the folder
  await expect(other.getByTestId("folder-moved")).toContainText(`vexsim has opened another folder since this page was loaded: ${project}`);
  await other.getByRole("button", { name: "Load it" }).click();
  await expect(other).toHaveTitle(titled("fblib"));
  await other.close();

  // and back to the folder vexsim was started on: nothing inside this one to offer
  await fromMenu(page, "app-open-folder");
  await expect(dialog.getByTestId("folders-inside-none")).toBeVisible();
  await dialog.getByTestId(`folder-${here}`).click();
  await expect(page).toHaveTitle(titled(basename(NEW)));
});

test("a run going keeps the folder open, and Open folder says why", async ({ page }) => {
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId("config").selectOption("Tour (Python)");
  await page.getByTestId("run").click();
  await expect(page.getByTestId("status")).toHaveText("Running", { timeout: 60_000 });
  await fromMenu(page, "app-open-folder");
  const dialog = page.getByTestId("folders-dialog");
  await expect(dialog.getByTestId("folders-busy")).toHaveText("Not now: a run is going (Tour (Python)): stop it first.");
  await expect(dialog.getByTestId(`folder-${realpathSync.native(REPO)}`)).toBeDisabled();
  await page.keyboard.press("Escape");
  await expect(dialog).toHaveCount(0);
  await expect(page.getByTestId("app-menu")).toBeFocused(); // the keyboard back where it was
});

test("changes not saved in an editor: Open folder waits for them, and Stop vexsim says they're lost", async ({ page }) => {
  const path = "examples/fields/practice_elements.yaml";
  const asked: string[] = []; // (no folder is opened, and vexsim isn't stopped)
  page.on("request", (request) => {
    if (request.method() === "POST" && /\/api\/(folders\/open|quit)$/.test(request.url())) asked.push(request.url());
  });
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId(`item-${path}`).click({ button: "right" });
  await page.getByTestId(`edit-${path}`).click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await page.locator(".cm-line", { hasText: "size_in: [144, 144]" }).click();
  await page.keyboard.press("End");
  await page.keyboard.type("  # a note");
  await expect(page.getByTestId("config-state")).toHaveText("no problems · unsaved changes");

  // the page would load again on the folder opened, without them
  await fromMenu(page, "app-open-folder");
  const dialog = page.getByTestId("folders-dialog");
  await expect(dialog.getByTestId("folders-unsaved")).toHaveText(`Not now: ${path} has changes not saved: save it or close it first.`);
  const rows = dialog.locator('button[data-testid^="folder-"]');
  await expect(rows.first()).toBeVisible();
  for (const row of await rows.all()) await expect(row).toBeDisabled();
  await audit(page, "Open folder, with changes not saved");
  await page.keyboard.press("Escape");
  await expect(dialog).toHaveCount(0);

  await page.getByTestId("app-menu").click();
  await page.getByTestId("app-stop").click();
  await expect(page.getByTestId("item-menu")).toContainText(`Stop vexsim? A run or a job that's going stops too. ${path} has changes not saved: they're lost.`);
  await page.getByRole("menuitem", { name: "Cancel" }).click();
  await page.keyboard.press("Escape");
  expect(asked).toEqual([]);

  // put back as they were saved: nothing to wait for
  await page.getByRole("button", { name: "Revert" }).click();
  await expect(page.getByTestId("config-state")).toHaveText("no problems");
  await fromMenu(page, "app-open-folder");
  await expect(dialog.getByTestId("folders-recent")).toBeVisible();
  await expect(dialog.getByTestId("folders-unsaved")).toHaveCount(0);
});

test("Open folder, the browser keeping the page: the dialog closes, and the page says another folder is open", async ({ page }) => {
  fblibInside();
  const project = realpathSync.native(PROJECT);
  await page.goto(`${NEW_URL}/?token=${TOKEN}`);
  await expect(page).toHaveTitle(titled(basename(NEW)));
  // something on the page asks before it's left, and the browser is told to stay
  await page.evaluate(() => window.addEventListener("beforeunload", (event) => event.preventDefault()));
  const questions: string[] = [];
  page.on("dialog", (question) => {
    questions.push(question.type());
    void question.dismiss();
  });
  await fromMenu(page, "app-open-folder");
  const dialog = page.getByTestId("folders-dialog");
  await dialog.getByTestId(`folder-${project}`).click();
  await expect(page.getByTestId("folder-moved")).toContainText(`vexsim has opened another folder since this page was loaded: ${project}`);
  await expect(dialog).toHaveCount(0);
  expect(questions).toEqual(["beforeunload"]);
  await expect(page).toHaveTitle(titled(basename(NEW))); // the page of the folder left
  // (its request was refused, as the banner says: not a problem of the page's)
  problems = problems.filter((problem) => !problem.includes("409 (Conflict)"));
});

test("Stop vexsim: asked first, then the page says vexsim has stopped", async ({ page }) => {
  let asked = 0;
  await page.route("**/api/quit", (route: Route) => {
    asked += 1; // (the tests' server goes on)
    return route.fulfill({ status: 204 });
  });
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId("app-menu").click();
  await expect(page.getByTestId("item-menu")).toBeVisible();
  await audit(page, "the app's menu");
  await page.getByTestId("app-stop").click();
  await expect(page.getByTestId("item-menu")).toContainText("Stop vexsim? A run or a job that's going stops too.");
  expect(asked).toBe(0);
  await page.getByTestId("app-stop-confirm").click();
  await expect(page.getByTestId("stopped")).toContainText("vexsim has stopped");
  expect(asked).toBe(1);
  await audit(page, "vexsim stopped");
});

test("a vexsim that stops when its window closes has no Stop", async ({ page }) => {
  await page.route("**/api/info", async (route: Route) => {
    const response = await route.fetch();
    await route.fulfill({ response, json: { ...(await response.json()), stops_when_closed: true } });
  });
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId("app-menu").click();
  await expect(page.getByTestId("app-open-folder")).toBeVisible();
  await expect(page.getByTestId("app-about")).toBeVisible();
  await expect(page.getByTestId("app-stop")).toHaveCount(0);
});

test("Shortcuts to this folder: made, then removed, each place shown", async ({ page }) => {
  let made = false;
  const path = "/home/me/.local/share/applications/vexsim-vexsim-1a2b3c.desktop";
  const requests: string[] = [];
  await page.route("**/api/shortcut", (route: Route) => {
    const method = route.request().method(); // (nothing is made on this computer)
    requests.push(method);
    const changed = method === "GET" || (method === "DELETE" && !made) ? [] : ["applications menu"];
    if (method !== "GET") made = method === "POST";
    return route.fulfill({ json: { folder: REPO, places: [{ label: "applications menu", path, made }], changed, problem: null } });
  });
  await page.goto(`/?token=${TOKEN}`);
  await fromMenu(page, "app-shortcuts");
  const dialog = page.getByTestId("shortcuts-dialog");
  await expect(dialog.getByTestId("shortcut-places")).toContainText(`applications menu: none${path}`);
  await expect(dialog.getByTestId("shortcuts-remove")).toBeDisabled(); // none to remove
  await audit(page, "Shortcuts");
  await dialog.getByTestId("shortcuts-make").click();
  await expect(dialog.getByTestId("shortcuts-done")).toHaveText(`Made: applications menu, ${path}.`);
  await expect(dialog.getByTestId("shortcut-places")).toContainText("applications menu: made");
  await dialog.getByTestId("shortcuts-remove").click();
  await expect(dialog.getByTestId("shortcuts-done")).toHaveText("Removed from the applications menu.");
  await expect(dialog.getByTestId("shortcuts-make")).toHaveText("Make the shortcuts");
  expect(requests.filter((method) => method !== "GET")).toEqual(["POST", "DELETE"]);
  await dialog.getByTestId("shortcuts-dialog-close").click();
  await expect(dialog).toHaveCount(0);
});

test("a computer with nowhere for shortcuts isn't offered them", async ({ page }) => {
  await page.route("**/api/shortcut", (route: Route) =>
    route.fulfill({ json: { folder: REPO, places: [], changed: [], problem: "Windows didn't say where its Start menu and desktop are" } }),
  );
  await page.goto(`/?token=${TOKEN}`);
  await page.getByTestId("app-menu").click();
  await expect(page.getByTestId("app-about")).toBeVisible();
  await expect(page.getByTestId("app-shortcuts")).toHaveCount(0);
});

test("the VS Code extension: installed in the editor picked, its output shown; or its package downloaded", async ({ page }) => {
  const job = (state: string, log: string[]) => ({
    id: "job-vscode",
    kind: "vscode",
    title: "Install the VS Code extension in Cursor",
    params: { editor: "cursor", out: "/home/me/.cache/vexsim/vexsim.vsix" },
    state,
    log,
    log_size: log.length,
    progress: null,
    items: [],
    items_size: 0,
    result: state === "succeeded" ? { vsix: "/home/me/.cache/vexsim/vexsim.vsix", code: "/usr/bin/cursor" } : null,
    error: null,
    created: 1,
    started: 1,
    finished: state === "succeeded" ? 2 : null,
  });
  const asked: unknown[] = [];
  await page.route("**/api/jobs", (route: Route) => {
    if (route.request().method() !== "POST") return route.continue();
    asked.push(route.request().postDataJSON()); // (nothing is installed on this computer)
    return route.fulfill({ json: job("running", []) });
  });
  const said = ["Wrote the extension: /home/me/.cache/vexsim/vexsim.vsix", "Installing it with /usr/bin/cursor", "Extension 'vexsim.vsix' was successfully installed."];
  await page.route("**/api/jobs/job-vscode*", (route: Route) => route.fulfill({ json: job("succeeded", said) }));
  await page.goto(`/?token=${TOKEN}`);
  await fromMenu(page, "app-vscode");
  const dialog = page.getByTestId("vscode-dialog");
  await audit(page, "The VS Code extension");
  await dialog.getByTestId("vscode-editor").selectOption("cursor");
  await dialog.getByTestId("vscode-install").click();
  await expect(dialog.getByTestId("vscode-log")).toContainText("Extension 'vexsim.vsix' was successfully installed.");
  await expect(dialog.getByTestId("vscode-done")).toHaveText(
    "Installed. In Cursor: vexsim: Open the app, from the Command Palette (Ctrl+Shift+P), or Open in vexsim on a folder in the Explorer.",
  );
  expect(asked).toEqual([{ kind: "vscode", editor: "cursor" }]);
  // the package alone, from the server
  const download = page.waitForEvent("download");
  await dialog.getByTestId("vscode-vsix").click();
  const file = await download;
  expect(file.suggestedFilename()).toBe("vexsim.vsix");
  expect(readFileSync(await file.path()).subarray(0, 2).toString()).toBe("PK"); // a zip
});

test("About this folder: where vexsim keeps its files, and the Toolchain", async ({ page }) => {
  await page.goto(`/?token=${TOKEN}`);
  await fromMenu(page, "app-about");
  const dialog = page.getByTestId("about-dialog");
  await expect(dialog.getByTestId("about-kept")).toContainText(realpathSync.native(REPO));
  await expect(dialog.getByTestId("kept-runs")).toContainText(`${RUNS}set by VEXSIM_RUNS_DIR`);
  await expect(dialog.getByTestId("kept-results")).toContainText(`${RESULTS}set by VEXSIM_RESULTS_DIR`);
  await expect(dialog.getByTestId("kept-settings")).toContainText(`${USER}set by VEXSIM_USER_DIR`);
  await expect(dialog.getByTestId("kept-builds")).toContainText("VEXSIM_CACHE_DIR");
  await expect(dialog.getByTestId("about-version")).toHaveText(/^\d+\.\d+/);
  await audit(page, "About this folder");
  await dialog.getByTestId("about-toolchain").click();
  await expect(dialog).toHaveCount(0);
  await expect(page.getByTestId("page-build")).toHaveAttribute("aria-selected", "true");
  await expect(page.getByTestId("toolchain")).toBeVisible();
});

test("inside VS Code: no Open folder, no extension to install, no Stop", async ({ page }) => {
  // the app in a frame of another page, as the VS Code panel shows it
  await page.setContent(`<iframe src="http://127.0.0.1:${PORT}/?token=${TOKEN}&embed=vscode&theme=dark" style="width: 1200px; height: 800px; border: 0"></iframe>`);
  const app = page.frameLocator("iframe");
  await app.getByTestId("app-menu").click();
  await expect(app.getByTestId("app-about")).toBeVisible();
  for (const item of ["app-open-folder", "app-vscode", "app-stop"]) await expect(app.getByTestId(item)).toHaveCount(0);
});
