// A route's simulated run, as the autonomous maker shows it: each step's row (what `vexsim route
// run` prints), the line that sums it up, and the run as JSON (what `vexsim route run --json`
// prints), to copy or save.

import { AS_ASKED, GAVE_UP, resultText } from "./endings";
import type { RouteRun, RouteStepEnd } from "./protocol";
import type { Library } from "./route";
import { isOwn, LIBRARY_TITLE } from "./route";

export { GAVE_UP, resultText } from "./endings";

// How far behind its plan one of vexsim's own motions is once the plan slows for it (in):
// less isn't worth a word (vexsim/app/routes.py's LAG_IN)
const LAG_IN = 2;

/** The word the step list has for how a step's motion ended, and whose it is: none where it
 * ended as it was asked to, or used up its timeout (which has a mark of its own). An arc or a
 * smooth path is vexsim's motion, whichever library its route's others are. */
export function lastWord(step: RouteStepEnd, library: Library): { text: string; bad: boolean; from: string } | null {
  const { result } = step;
  if (!result || step.timed_out || AS_ASKED.includes(result.toLowerCase())) return null;
  return { text: resultText(result), bad: GAVE_UP.includes(result), from: isOwn(step.kind, library) ? "vexsim's own motion says it ended" : `${LIBRARY_TITLE[library]} says its motion ended` };
}

/** What one of vexsim's own motions said of itself as it ended: how far its odometry left it
 * from its target, how fast it still moved, and how far it fell behind its plan where that
 * slowed it. "" for a step that's none of them; "—" for one that never began. */
export function ownAccount(step: RouteStepEnd): string {
  const said = step.motion_result;
  if (!said) return "";
  if (said.duration_ms === 0) return "—";
  const behind = said.max_lag_in >= LAG_IN ? `, ${said.max_lag_in.toFixed(1)} in behind` : "";
  return `${said.error_in.toFixed(1)} in off, ${said.exit_speed_in_s.toFixed(1)} in/s${behind}`;
}

/** A step of the run, as its row shows it. */
export interface RunRow {
  number: number;
  label: string;
  started: string; // seconds into the autonomous period ("—": it didn't)
  ended: string;
  took: string;
  robot: string; // where the robot really was: x, y, θ
  library: string; // where its library's odometry put it
  account: string; // what one of vexsim's own motions says of itself (ownAccount); "" for others
  plan: string; // where the library's own plan ended it (an FBLib routine's); "" without a plan
  how: string; // the library's word for it, "used up its timeout", "done", "didn't end"...
  short: boolean; // it gave up, or the run ended before it did
}

const seconds = (value: number | null): string => (value === null ? "—" : value.toFixed(3));

/** A pose as the table shows it: x, y, θ to a tenth. */
export function poseText(pose: readonly number[] | null | undefined): string {
  return pose ? pose.map((v) => (Math.abs(v) < 0.05 ? 0 : v).toFixed(1)).join(", ") : "—";
}

/** How a step ended, in words: the library's own, or that it used up its timeout. */
function howItEnded(step: RouteStepEnd): string {
  if (step.ended_s === null) return step.started_s === null ? "didn't start" : "didn't end";
  if (step.timed_out) return "used up its timeout";
  return resultText(step.result || "done");
}

/** Each step of a route's run, as its row in the maker's table. */
export function runRows(run: RouteRun): RunRow[] {
  const planned = new Map((run.plan?.steps ?? []).map((s) => [s.number, s.pose]));
  return run.steps.map((step) => {
    const how = howItEnded(step);
    return {
      number: step.number,
      label: step.label,
      started: seconds(step.started_s),
      ended: seconds(step.ended_s),
      took: seconds(step.duration_s),
      robot: poseText(step.pose),
      library: poseText(step.lemlib),
      account: ownAccount(step),
      plan: run.plan ? poseText(planned.get(step.number)) : "",
      how,
      short: step.ended_s === null || !!step.timed_out || GAVE_UP.includes(step.result ?? ""),
    };
  });
}

/** The run in a line: when it was done, against the autonomous period; or what went wrong. */
export function runSummary(run: RouteRun): string {
  if (run.error) return `Simulated: ${run.error}`;
  const ends = run.ended_s;
  if (!run.finished || ends === null) {
    const short = run.steps.filter((s) => s.ended_s === null).length;
    return `Simulated: ${short} of ${run.steps.length} step${run.steps.length === 1 ? "" : "s"} didn't end`;
  }
  return `Simulated: done ${ends.toFixed(2)} s into the ${run.period_s} s autonomous period${ends > run.period_s ? " (too long!)" : ""}`;
}

/** What the library's own plan says, under the table (an FBLib routine's: its dry run). */
export function planText(run: RouteRun, library: Library): string {
  const plan = run.plan;
  if (!plan) return "";
  const title = LIBRARY_TITLE[library];
  if (plan.error) return `${title}'s plan: ${plan.error}`;
  return plan.seconds === null ? "" : `${title}'s plan is its own dry run of the steps, on an ideal drive: ${plan.seconds.toFixed(2)} s of motion.`;
}

/** The run as `vexsim route run --json` prints it, to the byte: the route job's own text of it
 * (Python's, where 15.0 stays 15.0; the page's JSON.stringify would write 15). */
export function runJson(run: RouteRun): string {
  if (run.json_text) return run.json_text;
  const { json_text: _, ...rest } = run; // (a run no job wrote: as the page has it)
  return `${JSON.stringify(rest, null, 2)}\n`;
}

/** A name for the run's JSON file: the route's file name, and the seed and noise it ran with. */
export function runFileName(path: string, seed: number, noise: string): string {
  const stem = (path.split("/").at(-1) ?? "route").replace(/\.ya?ml$/i, "");
  return `${stem}-run${seed ? `-seed${seed}` : ""}${noise ? `-${noise}` : ""}.json`;
}
