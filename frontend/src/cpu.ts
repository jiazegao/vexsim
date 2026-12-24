// What the Brain CPU tables say (vexsim/bridge/cpu.py's `describe` and `summary_lines`, for the
// page): a Brain's speed is a guess until it's measured, so its numbers come with a range.
import { fixed } from "./pose";
import type { CpuFront, CpuPoint, CpuProfile } from "./protocol";

/** " [15.62, 36.44]", on one line: a number at the ends of the range; "" where it has none. A dash
 * for the most: more than the processor has, a response that never comes. */
export function range(low: number | null | undefined, high: number | null | undefined, digits: number): string {
  if (low == null || low === high) return "";
  return ` [${fixed(low, digits)},\u00a0${high == null ? "–" : fixed(high, digits)}]`;
}

const times = (k: number) => `${Number(k.toPrecision(4))}×`;

/** At which costs a setting is the best in budget; "" at none. */
export function inBudget(point: CpuPoint, front: CpuFront): string {
  const band = front.band;
  if (!band || front.factor == null || band[0] === band[1] || point.control_low_ms == null) {
    return point.best_in_budget ? "best in budget" : "";
  }
  const at: [number, boolean][] = [
    [band[0], !!point.best_in_budget_low],
    [front.factor, point.best_in_budget],
    [band[1], !!point.best_in_budget_high],
  ];
  if (at.every(([, best]) => best)) return "best in budget over the whole range";
  const found = at.filter(([, best]) => best).map(([k]) => times(k));
  return found.length ? `best in budget at ${found.join(" and ")}` : "";
}

/** What a setting is picked for, or why it isn't compared. */
export function picks(point: CpuPoint, front: CpuFront): string {
  if (point.complete === false) return `not compared: ${point.trials} of its ${point.asked} seeds gave a result`;
  const found = [point.front && "Pareto front", point.cheapest_near_best && "cheapest near best", inBudget(point, front)];
  return found.filter(Boolean).join(" · ") || "–";
}

/** Where a run's Brain times come from. */
export function timesText(cpu: CpuProfile): string {
  const [low, high] = cpu.band;
  const spread = low < high ? `, with a ${fixed(low, 2)}–${fixed(high, 2)}× range` : "";
  if (cpu.mode === "measure") return `Estimated Brain times use ${fixed(cpu.factor, 2)}× host CPU${spread}.`;
  return `Recorded costs were replayed at ${fixed(cpu.factor, 2)}× host CPU${spread}.`;
}

/** What a run's response times are. */
export function responseText(cpu: CpuProfile): string {
  return cpu.mode === "measure"
    ? "Response is how long a task's work can take from when it's due: higher priorities go first, and equals take turns of 1 ms."
    : "Response is how long a task's work took from when it was due (p95).";
}
