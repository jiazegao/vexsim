// A recorded run's files (GET /api/runs/{id}/files): what its code wrote to its SD card, and what
// the run was asked to keep. Each is offered to download; a log with a path also to play on the
// field beside the simulator and to follow (the run form's Follow), a robot log to fit
// (Calibrate's Quick fit) or, a routine's, to check (its Autonomous check), and the time its code
// took to charge (the run form's Brain CPU).

import { api } from "./api";
import { canCheck } from "./autoncheck";
import type { MenuAction, MenuSection } from "./components/ItemMenu";
import { saveServerFile } from "./host";
import type { RunFile, RunRecord } from "./protocol";
import { when } from "./recording";

/** Where a run's files are, as the workspace names them (wherever the runs are kept). */
export const RUNS_DIR = ".vexsim/runs/";

/** What the page does with a run's log, for the files' menu. A promise that fails says why,
 * in the menu. */
export interface RunFileActions {
  play: (file: RunFile, run: RunRecord) => unknown; // on the field, beside the simulator, its rays from the run's robot
  follow: (file: RunFile, run: RunRecord) => Promise<void>; // the run form follows it, from where it starts
  fit: (file: RunFile, run: RunRecord) => unknown; // Calibrate's Quick fit, with it and the run's robot picked
  check: (file: RunFile, run: RunRecord) => unknown; // Calibrate's Autonomous check, with it and what the run ran picked
  charge: (file: RunFile, run: RunRecord) => unknown; // the run set up again, its code taking the time it took
}

/** Whether a workspace path is one of a recorded run's files (its SD card's). */
export function isRunFile(path: string): boolean {
  return path.startsWith(RUNS_DIR);
}

/** When the run a run's file is of was made, from its id (20261207-101500-ab12); null for any
 * other path. */
function madeAt(path: string): number | null {
  const id = path.slice(RUNS_DIR.length).split("/")[0] ?? "";
  const found = /^(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})-[0-9a-f]{4}$/.exec(id);
  if (!isRunFile(path) || !found) return null;
  const [year, month, day, hour, minute, second] = found.slice(1).map(Number);
  return new Date(year, month - 1, day, hour, minute, second).getTime() / 1000;
}

/** A run's file as a list names it: its name, and the run it's from. Any other path as it is. */
export function runFileLabel(path: string, now = Date.now()): string {
  const created = madeAt(path);
  if (created === null) return path;
  return `${path.split("/").at(-1)} (the run at ${when(created, now)})`;
}

/** A file's size, as people say it. */
export function fileSize(bytes: number): string {
  if (bytes < 1000) return `${bytes} bytes`;
  if (bytes < 1_000_000) return `${+(bytes / 1000).toFixed(bytes < 10_000 ? 1 : 0)} KB`;
  return `${+(bytes / 1_000_000).toFixed(1)} MB`;
}

const KIND: Record<RunFile["kind"], string> = { robotlog: "robot log", mcllog: "MCL log", cpucosts: "CPU costs", other: "" };

/** What the menu says of a file under its name: what it is, and its size. */
export function fileAbout(file: RunFile): string {
  const what = file.kind === "other" ? "" : file.detail || KIND[file.kind];
  return [what, fileSize(file.size)].filter(Boolean).join(", ");
}

/** What can be done with one of a run's files: a log with a path plays and is followed (not the
 * robot's own sensors' log: it has no pose of its code's), a robot log is fitted, a routine's
 * checked against the simulator, any downloads. */
export function fileActions(run: RunRecord, file: RunFile, act: RunFileActions): MenuAction[] {
  const id = (what: string) => `${what}-${file.name}`;
  const actions: MenuAction[] = [];
  if (file.plays) {
    actions.push({ label: "Play on the field", testid: id("play"), title: "Play it on the field beside the simulator, as a real robot's log plays", run: () => act.play(file, run) });
  }
  if (file.followable) {
    actions.push({ label: "Follow it", testid: id("follow"), title: "Set the run up to follow it: a virtual driver drives the robot along its path, from where it starts", run: () => act.follow(file, run) });
  }
  if (file.kind === "robotlog") {
    actions.push({ label: "Quick fit", testid: id("fit"), title: "Fit the simulator's wheels to it on the Calibrate page, as a real robot's log is fitted", run: () => act.fit(file, run) });
  }
  if (canCheck(run, file)) {
    actions.push({ label: "Autonomous check", testid: id("check"), title: "Check the routine it's of against the simulator on the Calibrate page, as a real robot's run is checked: with this run's robot, field, program and routine", run: () => act.check(file, run) });
  }
  if (file.kind === "cpucosts") {
    actions.push({ label: "Charge a run with it", testid: id("charge"), title: "Set the run up again with its code taking the time it was measured at here, as vexsim run --cpu charge does", run: () => act.charge(file, run) });
  }
  const name = file.name.split("/").at(-1) ?? file.name;
  actions.push({ label: "Download", testid: id("download"), title: `Save ${name}`, run: () => saveServerFile(api.runFileUrl(run.id, file.name), name) });
  return actions;
}

/** The files' menu: a section a file, each with what can be done with it. */
export function fileSections(run: RunRecord, files: readonly RunFile[], act: RunFileActions): MenuSection[] {
  return files.map((file) => ({ heading: file.name.replace(/^sd\//, ""), detail: fileAbout(file), actions: fileActions(run, file, act) }));
}

/** What the files' menu says above them: where a run's card was, if it wasn't in its own folder. */
export function filesNote(run: RunRecord): string | null {
  return run.spec.sd ? `Its SD card was the folder ${run.spec.sd}: what its code wrote is there, in the workspace.` : null;
}
