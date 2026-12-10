import { readdirSync, rmSync } from "node:fs";
import { join } from "node:path";
import { FBLIB_RESULTS, FBLIB_RUNS, NEW, RESULTS, RUNS, USER } from "../playwright.config";
import { MADE_FOLDERS, removeFolder } from "./fixtures";

/** Every test run starts with no recorded runs, no results and no saved settings, and the new
 * folder empty (its server has it open, so the folder itself stays); and with none of what the
 * specs make in the workspace, should a run before have been cut short (e2e/fixtures.ts). */
export default function setup(): void {
  for (const folder of [RUNS, RESULTS, FBLIB_RUNS, FBLIB_RESULTS, USER]) rmSync(folder, { recursive: true, force: true });
  for (const name of readdirSync(NEW)) rmSync(join(NEW, name), { recursive: true, force: true });
  for (const folder of MADE_FOLDERS) removeFolder(folder);
}
