// The autonomous check's page logic (Calibrate > Autonomous check): what the page says of
// vexsim's logger in the competition code, and of what adding it wrote.

import type { ProjectLogger, RoutineFile, WrittenFile } from "./protocol";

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
