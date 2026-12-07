import { copyFileSync, readFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { expect, type Page, test } from "@playwright/test";
import { RUNS, TOKEN } from "../playwright.config";

// Phase 27.6: the Analyze page as the commands are. `vexsim mcl-stats` as the MCL logs tool,
// over the workspace's logs and those a recorded run's code wrote to its SD card.

const WORKSPACE = resolve(import.meta.dirname, "../.."); // what the test server opened
const LOG = "examples/logs/left40_simulated.1239e"; // a simulated 1239E run's MCL log
const TOUR = "Tour (Python)";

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

  // the wall stacks' face (--stack-face): where the map has them
  const face = page.getByTestId("stack-face");
  await face.fill("80");
  await expect(page.getByTestId("run-mcl")).toBeDisabled();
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
});
