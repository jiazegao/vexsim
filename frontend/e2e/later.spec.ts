import { expect, type Page, test } from "@playwright/test";
import { TOKEN } from "../playwright.config";

// The parts of the page that load when they're first used (src/components/later.tsx): the first
// page opens without the editors, the plots, the other pages and the dialogs; a dialog takes the
// keyboard as it opens, however long it was in coming; and a part that can't load (vexsim has
// stopped, or has been updated since the page was opened) says so, the rest of the page as it was.

const ROBOT = "examples/robots/full_omni_6m.yaml";
let problems: string[] = []; // the page's errors, which fail the test

test.beforeEach(({ page }) => {
  problems = [];
  page.on("pageerror", (error) => problems.push(String(error)));
  page.on("console", (message) => {
    if (message.type() === "error") problems.push(message.text());
  });
});
test.afterEach(() => expect(problems).toEqual([]));

/** What has the keyboard: whether it's in `testid`. */
const holdsKeyboard = (page: Page, testid: string) => page.getByTestId(testid).evaluate((element) => element.contains(document.activeElement));

/** The page's own files as they come: each one's name without its hash, and its size. */
function files(page: Page): { name: string; size: number }[] {
  const seen: { name: string; size: number }[] = [];
  page.on("response", async (response) => {
    const name = /\/assets\/([A-Za-z]+)-[\w-]+\.js$/.exec(new URL(response.url()).pathname)?.[1];
    if (name) seen.push({ name, size: (await response.body()).length });
  });
  return seen;
}

test("the first page loads without the editors, the plots, the other pages and the dialogs; each comes when it's used", async ({ page }) => {
  const seen = files(page);
  await page.goto(`/?token=${TOKEN}`);
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeAttached();
  const names = () => seen.map((file) => file.name);
  await expect.poll(names).toContain("index");
  const first = names();
  expect(first.filter((name) => /Page|Dialog|Editor|Plots|Help|Chart/.test(name))).toEqual([]);
  // all of its code together: one file over 500 kB is what the build warns of
  expect(seen.reduce((sum, file) => sum + file.size, 0)).toBeLessThan(500_000);

  // the keyboard is in the dialog as it opens, and Escape closes it
  for (const [button, dialog, file] of [["keys", "keys-help", "KeysHelp"], ["new-robot", "new-robot-dialog", "NewRobotDialog"], ["new-route", "new-route-dialog", "NewRouteDialog"]]) {
    await page.getByTestId(button).focus();
    await page.keyboard.press("Enter");
    await expect(page.getByTestId(dialog)).toBeVisible();
    await expect.poll(() => holdsKeyboard(page, dialog)).toBe(true);
    await page.keyboard.press("Escape");
    await expect(page.getByTestId(dialog)).toHaveCount(0);
    await expect.poll(names).toContain(file);
  }
  // a robot's text needs CodeMirror and its YAML, not what reads C++ (an FBLib routine's file)
  await page.getByTestId(`item-${ROBOT}`).click({ button: "right" });
  await page.getByTestId(`edit-${ROBOT}`).click();
  await expect(page.getByTestId("yaml-editor").first()).toContainText("version: 1");
  await expect.poll(names).toContain("YamlEditor");
  expect(seen.filter((s) => s.name === "dist" || /cpp/.test(s.name))).toEqual([]);
});

test("a dialog that's long in coming: the page stays as it is, says it's opening, and gives it the keyboard once it's there", async ({ page }) => {
  await page.goto(`/?token=${TOKEN}`);
  let release = () => {};
  const held = new Promise<void>((resolve) => (release = resolve));
  await page.route(/\/assets\/NewRobotDialog-.*\.js$/, async (route) => {
    await held;
    await route.continue();
  });
  const button = page.getByTestId("new-robot");
  await button.focus();
  await page.keyboard.press("Enter");
  await expect(page.getByRole("status").filter({ hasText: "Opening…" })).toBeVisible();
  expect(await button.evaluate((element) => element === document.activeElement)).toBe(true); // (the keyboard where it was)
  release();
  await expect(page.getByTestId("new-robot-dialog")).toBeVisible();
  await expect.poll(() => holdsKeyboard(page, "new-robot-dialog")).toBe(true);
});

test("a part that can't load says so, and the rest of the page goes on", async ({ page }) => {
  await page.goto(`/?token=${TOKEN}`);
  await expect(page.getByTestId(`item-${ROBOT}`)).toBeAttached();
  await page.route(/\/assets\/(NewFieldDialog|BenchPage)-.*\.js$/, (route) => route.abort());
  await page.getByTestId("new-field").click();
  const lost = page.getByRole("alertdialog", { name: "It didn't load" });
  await expect(lost).toContainText("This part of the page didn't load: vexsim has stopped, or was updated since the page was opened.");
  await page.keyboard.press("Escape"); // (Close has the keyboard)
  await expect(lost).toHaveCount(0);
  await page.getByTestId("page-bench").click();
  await expect(page.getByTestId("not-loaded")).toBeVisible();
  // the other pages are there, and so is this one once the page is loaded again
  await page.getByTestId("page-analyze").click();
  await expect(page.getByTestId("analyze-page")).toBeVisible();
  await page.getByTestId("page-bench").click();
  await page.unroute(/\/assets\/(NewFieldDialog|BenchPage)-.*\.js$/);
  await page.getByTestId("not-loaded").getByRole("button", { name: "Load the page again" }).click();
  await expect(page.getByTestId("bench-page")).toBeVisible();
  problems = problems.filter((problem) => !/Failed to load resource|dynamically imported module/.test(problem)); // (as the browser logs a file it couldn't get)
});
