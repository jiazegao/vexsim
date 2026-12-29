// A route tried over several seeds, as the autonomous maker shows it (vexsim/app/sweeps.py's
// try_seeds): what went wrong with each seed, how far off each step ended over them, and what
// they come to in a line. The steps' numbers are summed up as a sweep's are (sweeps.ts).

import type { RouteSeed, RouteSeeds, StepSummary } from "./protocol";
import type { LemPose } from "./route";
import { numbersText } from "./route";
import { resultText } from "./endings";
import { stepOff } from "./sweeps";

export const MAX_SEEDS = 100;

/** The number of seeds typed, or null where it isn't one that can be tried. */
export function seedCount(text: string): number | null {
  const count = Number(text.trim());
  return /^\d+$/.test(text.trim()) && count >= 1 && count <= MAX_SEEDS ? count : null;
}

const counted = (n: number, what: string) => `${n} ${what}${n === 1 ? "" : "s"}`;
/** Seeds by name: "seed 1", "seeds 0 and 2", "seeds 0, 2 and 4". */
const named = (seeds: readonly number[]) => (seeds.length === 1 ? `seed ${seeds[0]}` : `seeds ${seeds.slice(0, -1).join(", ")} and ${seeds.at(-1)}`);

/** What went wrong with a seed, a few words each (none: every step ended as it was asked to,
 * inside the autonomous period): the same as the maker marks in the one run it shows. */
export function seedTrouble(seed: RouteSeed, period: number): string[] {
  const found: string[] = seed.error ? [seed.error] : [];
  const unreached = seed.steps.filter((step) => step.started_s === null).map((step) => step.number);
  for (const step of seed.steps) {
    if (step.started_s === null) continue;
    if (step.ended_s === null) found.push(`step ${step.number} didn't end`);
    else if (step.end === "gave up") found.push(`step ${step.number}: ${resultText(step.result ?? "gave up")}`);
    else if (step.missed) found.push(`step ${step.number} ended outside its tolerance`);
  }
  if (unreached.length) found.push(`step${unreached.length > 1 ? "s" : ""} ${numbersText(unreached)} not reached`);
  if (!seed.finished && !found.length) found.push("it didn't finish");
  if (seed.ended_s !== null && seed.ended_s > period) found.push(`past the ${period} s`);
  return found;
}

/** How far off a step ended over the seeds: from its own target (a turn's in degrees), or for one
 * with none (a function's), from where it's planned to end, if that's known (`end`). */
export function offText(step: StepSummary, seeds: readonly RouteSeed[], end: LemPose | null): { mean: string; worst: string } | null {
  const off = stepOff(step);
  if (off) {
    const text = (v: number) => (off.unit === "in" ? `${v.toFixed(2)} in` : `${v.toFixed(1)}°`);
    return { mean: text(off.spread.mean), worst: text(off.spread.max) };
  }
  if (!end) return null;
  const poses = seeds.flatMap((seed) => seed.steps.find((s) => s.number === step.number)?.pose ?? []);
  const far: number[] = [];
  for (let k = 0; k + 2 < poses.length; k += 3) far.push(Math.hypot(poses[k] - end[0], poses[k + 1] - end[1]));
  if (!far.length) return null;
  return { mean: `${(far.reduce((a, b) => a + b, 0) / far.length).toFixed(2)} in`, worst: `${Math.max(...far).toFixed(2)} in` };
}

/** The seeds in a line: how many went wrong, and how long the whole takes against autonomous's
 * time, on average and at the latest. */
export function seedsSummary(tried: RouteSeeds): string {
  const wrong = tried.seeds.filter((seed) => seedTrouble(seed, tried.period_s).length > 0).map((seed) => seed.seed);
  const all = counted(tried.seeds.length, "seed");
  const how = !wrong.length ? "nothing went wrong" : wrong.length === tried.seeds.length ? "something went wrong in each" : `something went wrong with ${named(wrong)}`;
  const spread = tried.ended_s;
  if (!spread) return `${all}: ${how}; none finished`;
  const which = spread.n < tried.seeds.length ? ` in the ${spread.n} that finished` : "";
  const late = spread.max > tried.period_s ? " (too long!)" : "";
  return `${all}: ${how}. Done ${spread.mean.toFixed(2)} s into the ${tried.period_s} s autonomous period on average, ${spread.max.toFixed(2)} s at the latest${late}${which}.`;
}
