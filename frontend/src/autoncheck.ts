// The autonomous check's page logic (Calibrate > Autonomous check): what the page says of
// vexsim's logger in the competition code, and of what adding it wrote; which logs are a
// routine's; and a check's lines, as its report.md says them.

import type { AutonCheckResult, ProjectLogger, RoutineFile, RunFile, RunRecord, WorkspaceItem, WrittenFile } from "./protocol";

/** Whether a file of the workspace (or of a recorded run's) is a routine's log, for the check: a
 * robot log the competition code saved, not one of the calibration program's tests. */
export function isRoutineLog(item: { kind: string; detail: string }): boolean {
  return item.kind === "robotlog" && !item.detail.startsWith("calibration log");
}

/** Whether the check can use a recorded run's log: a routine's, with the pose its code logged
 * (the check starts the routine where that does), of an autonomous of a PROS project's own. (The
 * check runs that project's routine again: not a Python program, nor a route.) */
export function canCheck(run: RunRecord, file: RunFile): boolean {
  const { program, route } = run.spec;
  return isRoutineLog(file) && file.followable && !!program && !program.endsWith(".py") && !route && run.mode !== "driver";
}

/** A recorded run's log to check (a run's Files), with what the run ran: the page picks them. */
export interface CheckRequest {
  id: number; // each request its own: the same log can be asked for again
  log: string;
  detail: string; // what the log is
  project: string;
  routine: string; // "": as the log names it
  field: string; // "": it ran with none
  env: string; // KEY=VALUE, a line each
}

export function checkRequest(run: RunRecord, file: RunFile, id: number): CheckRequest {
  const { program, routine, field, env } = run.spec;
  return {
    id,
    log: file.path,
    detail: file.detail,
    project: (program ?? "").replace(/(^|\/)project\.pros$/, "") || ".", // (a project can be named by its file)
    routine: routine ?? "",
    field: field ?? "",
    env: Object.entries(env ?? {})
      .map(([key, value]) => `${key}=${value}`)
      .join("\n"),
  };
}

/** Of the files copied in from the card, those the check can't use, each with what the
 * workspace's list makes of it: a calibration program's test, or nothing vexsim reads. */
export function notRoutineLogs(paths: readonly string[], items: readonly WorkspaceItem[]): string[] {
  return paths.flatMap((path) => {
    const item = items.find((i) => i.path === path);
    if (item && isRoutineLog(item)) return [];
    return [`${path.split("/").at(-1)} (${item ? item.detail || item.kind : "not a log vexsim reads"})`];
  });
}

/** What adding a file does, as its badge says it. */
export function fileBadge(state: RoutineFile["state"]): string {
  return state === "new" ? "new" : state === "same" ? "already there" : "replaces what's there";
}

/** A project as the page names it: its folder's name ("." is the workspace itself). */
function projectName(path: string): string {
  return path === "." || path === "" ? "this project" : (path.split("/").at(-1) ?? path);
}

/** Whether vexsim's logger is in the project, as vexsim has it, and its code starts a log:
 * `ok`, or what to do about it. */
export function loggerSays(logger: ProjectLogger): { ok: boolean; text: string } {
  const name = projectName(logger.project);
  const states = logger.files.map((f) => f.state);
  if (states.every((s) => s === "same")) {
    if (logger.starts) return { ok: true, text: `vexsim's logger is in ${name}, and its code starts a log.` };
    return {
      ok: false,
      text: `vexsim's logger is in ${name}, but its code never starts a log (vexsim_log::start, in src/): add it to autonomous() as below, or the robot logs nothing.`,
    };
  }
  if (states.every((s) => s === "new")) return { ok: false, text: `vexsim's logger isn't in ${name} yet: add it, then log from src/main.cpp as below.` };
  if (states.includes("different")) return { ok: false, text: `${name} has a copy of vexsim's logger that isn't vexsim's as it is now: adding it again writes vexsim's over it.` };
  return { ok: false, text: `Part of vexsim's logger is in ${name}: add it again for the rest.` };
}

/** What adding the logger wrote, in a line: each file, and whether it was new or updated. */
export function wroteSays(wrote: readonly WrittenFile[]): string {
  const changed = wrote.filter((f) => f.state !== "same");
  if (changed.length === 0) return "It was there already: nothing to write.";
  return `Added: ${changed.map((f) => `${f.path.split("/").slice(-2).join("/")} (${f.state})`).join(", ")}.`;
}

/** Whether a check names a log outside the workspace, by its full path (a check made at a
 * terminal, of a log on the card say): the app can't play it. */
export function outsideWorkspace(path: string): boolean {
  return /^([A-Za-z]:)?[\\/]/.test(path) || path.startsWith("../");
}

/** A pose as the check's report gives it: x, y in, heading in degrees. */
export function poseText(pose: readonly number[]): string {
  return `${pose[0].toFixed(2)}, ${pose[1].toFixed(2)} in, ${pose[2].toFixed(1)}°`;
}

/** What the check's report.md says beside its tables: where the simulated runs started, how far
 * the real end (their mean) is from theirs, and how far each set spread. */
export function checkLines(result: AutonCheckResult): string[] {
  const lines: string[] = [];
  const times = result.sims.length;
  if (result.start) {
    lines.push(`Simulated from ${poseText(result.start)} (the routine's setPose), ${times} time${times === 1 ? "" : "s"}, each until the robot was still after the period ended.`);
  }
  if (result.end_off) {
    const signed = `${result.end_off[1] >= 0 ? "+" : ""}${result.end_off[1].toFixed(1)}`;
    lines.push(`The real end${result.runs.length > 1 ? " (the runs' mean)" : ""} is ${result.end_off[0].toFixed(2)} in and ${signed}° from the simulated one.`);
  }
  if (result.sim_spread) {
    let spread = `The simulated runs end within ${result.sim_spread[0].toFixed(2)} in and ${result.sim_spread[1].toFixed(1)}° of their mean`;
    if (result.real_spread) spread += `; the real ones within ${result.real_spread[0].toFixed(2)} in and ${result.real_spread[1].toFixed(1)}° of theirs`;
    lines.push(`${spread}.`);
  }
  return lines;
}
