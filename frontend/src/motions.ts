// How a run's routine went, as the Simulate page's Motions tab says it: each step (a route's,
// or a motion the robot code reported: vexsim::motion_started and motion_ended) against where
// the robot really was, and each competition period. The words are `vexsim run --headless`'s
// (vexsim/runtime/motions.py).

import type { MotionRow, PeriodRow, RunMotions } from "./protocol";
import { resultText } from "./endings";

const AUTONOMOUS_S = 15; // the autonomous period, where field control doesn't say

/** A distance and an angle off, whichever a step has: `1.20 in, 3.5°`. */
function off(distance: number | null, turn: number | null): string {
  const parts: string[] = [];
  if (distance !== null) parts.push(`${distance.toFixed(2)} in`);
  if (turn !== null) parts.push(`${turn.toFixed(1)}°`);
  return parts.join(", ") || "–";
}

/** How far the robot really ended from the step's target. */
export function reallyOff(row: MotionRow): string {
  return off(row.error_in, row.error_deg);
}

/** How far its code thought it was: what its controller left. */
export function thoughtOff(row: MotionRow): string {
  return off(row.believed_in, row.believed_deg);
}

/** How fast the robot still moved when the step ended. */
export function stillMoving(row: MotionRow): string {
  return row.exit_speed_in_s === null ? "–" : `${row.exit_speed_in_s.toFixed(1)} in/s, ${(row.exit_yaw_deg_s ?? 0).toFixed(0)}°/s`;
}

/** How a step ended, in its code's own word; what it's doing, if it hasn't. */
export function howEnded(row: MotionRow): string {
  if (row.started_s === null) return "not reached";
  return resultText(row.result || (row.ended_s === null ? "still going" : "done"));
}

/** Whether a step ended short of what it was asked: it gave up (a timeout, a stall, stopped
 * short, cancelled), or the run got to its end first. */
export function fellShort(row: MotionRow): boolean {
  return row.end === "gave up" || (row.started_s !== null && row.ended_s === null) || row.started_s === null;
}

/** What to doubt of a step that says it ended well. */
export function doubts(row: MotionRow): string[] {
  const notes: string[] = [];
  if (row.moving) notes.push("called settled while moving");
  if (row.missed) notes.push("outside its tolerance");
  return notes;
}

/** How far the robot's outline was from the nearest wall. */
function fromTheWalls(gap: number, clear: boolean | null | undefined): string {
  return `${gap.toFixed(2)} in from the nearest wall (${clear ? "clear of" : "touching"} the perimeter)`;
}

/** A competition period as a line: how long its code took, and for autonomous where the robot
 * was when it counted (the autonomous win point wants it off the perimeter; and 15 s in, where
 * that's another moment), whether it crossed the autonomous line, and what it touched. `over`:
 * the run has ended (a recording), so a period that hadn't was still going when it stopped. */
export function periodText(period: PeriodRow, over = false): string {
  const limit = period.limit_s || AUTONOMOUS_S;
  // under field control the period lasts its time: the robot is judged when it is up
  const waited = !!period.held && period.at_s != null && period.at_s >= limit - 1e-3;
  let text: string;
  if (period.seconds === null) {
    text = over ? `${period.name} was still going when the run stopped` : `${period.name} is still going`;
  } else {
    text = `${period.name} took ${period.seconds.toFixed(2)} s`;
    if (period.cut) text += " (field control ended it)";
    else if (period.overran) text += `, ${(period.seconds - limit).toFixed(2)} s past its time`;
    else if (waited) text += ` of its ${limit} s`;
  }
  if (period.perimeter_gap_in !== null) {
    const timeUp = period.overran || period.cut || waited;
    text += `; when ${timeUp ? "its time was up" : "it ended"} the robot was ${fromTheWalls(period.perimeter_gap_in, period.perimeter_clear)}`;
  }
  const early = period.awp_perimeter_gap_in;
  if (early != null && (period.at_s == null || Math.abs(period.at_s - AUTONOMOUS_S) > 1e-3)) {
    text += `; ${AUTONOMOUS_S} s in it was ${fromTheWalls(early, period.awp_perimeter_clear)}`;
  }
  if (period.at_s == null && !over) return text; // (the rest is of the whole period: while it's going, it could change)
  if (period.line_crossed != null) text += `; it ${period.line_crossed ? "crossed" : "didn't cross"} the autonomous line`;
  if (period.contacts?.length) text += `; it touched ${period.contacts.join(", ")}`;
  return text;
}

/** The periods worth a line: the ones a routine runs in (not initialize, nor a disabled wait).
 * For code that reports no motions, autonomous once it has ended (or run out of time) with the
 * robot somewhere, as `vexsim run --headless` prints it. */
export function periodsToTell(motions: RunMotions): PeriodRow[] {
  const stepped = motions.steps.length > 0;
  return motions.periods.filter((p) => (p.name === "autonomous" ? stepped || p.perimeter_gap_in !== null : motions.steps.some((s) => s.phase === p.name)));
}

/** The step the run is at when its clock says `t`: the last one that ended by then (null
 * before the first ends). */
export function stepAt(motions: RunMotions, t: number): number | null {
  let found: number | null = null;
  for (const row of motions.steps) if (row.time_s != null && row.time_s <= t + 1e-6) found = row.number;
  return found;
}
