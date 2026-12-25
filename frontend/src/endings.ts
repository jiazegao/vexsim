// The words a motion ends with, FBLib's and vexsim's own: which say it fell short, and what one
// means. (Apart from routerun.ts, so a run's Motions tab doesn't load the maker's plan with them.)

// How a motion's own word says it ended short of what it was asked (FBLib's, and vexsim's own)
export const GAVE_UP: readonly string[] = ["stopped", "stalled", "timeout", "cancelled", "STALLED", "TIMEOUT", "CANCELLED", "IMPOSSIBLE"];

// And that it ended as it was asked to: on its target, or past it where it's told to pass
// (vexsim/runtime/motions.py's AS_ASKED). It needs no word of its own beside the step
export const AS_ASKED: readonly string[] = ["settled", "passed", "early exit"];

// What a motion's own word doesn't say by itself (vexsim/runtime/motions.py's SAYS)
const SAYS: Record<string, string> = { IMPOSSIBLE: "its voltage limit leaves nothing to drive with" };

/** A motion's own word for how it ended, with what it means where that isn't plain. */
export function resultText(result: string): string {
  return SAYS[result] ? `${result}: ${SAYS[result]}` : result;
}
