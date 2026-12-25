// The words a motion ends with, FBLib's and vexsim's own: which say it fell short, and what one
// means; and what vexsim's own motions say of themselves. (Apart from routerun.ts, so a run's
// Motions tab doesn't load the maker's plan with them.)

import type { RouteMotionResult } from "./protocol";

// How a motion's own word says it ended short of what it was asked (FBLib's, and vexsim's own)
export const GAVE_UP: readonly string[] = ["stopped", "stalled", "timeout", "cancelled", "STALLED", "TIMEOUT", "CANCELLED", "IMPOSSIBLE"];

// And that it ended as it was asked to: on its target, or past it where it's told to pass
// (vexsim/runtime/motions.py's AS_ASKED). It needs no word of its own beside the step
export const AS_ASKED: readonly string[] = ["settled", "passed", "early exit"];

// What a motion's own word doesn't say by itself (vexsim/runtime/motions.py's SAYS)
const SAYS: Record<string, string> = { IMPOSSIBLE: "its voltage limit leaves nothing to drive with" };

// How far behind its plan one of vexsim's own motions is once the plan slows for it (in):
// less isn't worth a word (vexsim/app/routes.py's LAG_IN)
const LAG_IN = 2;

/** What one of vexsim's own motions said of itself as it ended: how far its odometry left it
 * from its target, how fast it still moved, and how far it fell behind its plan where that
 * slowed it. "" for a step that's none of them; "—" for one that never began. */
export function ownAccount(step: { motion_result?: RouteMotionResult | null }): string {
  const said = step.motion_result;
  if (!said) return "";
  if (said.duration_ms === 0) return "—";
  const behind = said.max_lag_in >= LAG_IN ? `, ${said.max_lag_in.toFixed(1)} in behind` : "";
  return `${said.error_in.toFixed(1)} in off, ${said.exit_speed_in_s.toFixed(1)} in/s${behind}`;
}

/** A motion's own word for how it ended, with what it means where that isn't plain. */
export function resultText(result: string): string {
  return SAYS[result] ? `${result}: ${SAYS[result]}` : result;
}
