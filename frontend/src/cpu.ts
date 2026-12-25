// The time a PROS program's code takes on a Brain (vexsim/bridge/cpu.py): what a form asks of it
// (`--cpu`, for a run, a benchmark or a sweep), and what the Brain CPU tables say (its `describe`
// and `summary_lines`, for the page): a Brain's speed is a guess until it's measured, so its
// numbers come with a range.
import { fixed } from "./pose";
import type { Cpu, CpuFront, CpuLimits, CpuPoint, CpuProfile, RunRecord, WorkspaceItem } from "./protocol";
import { when } from "./recording";
import { RUNS_DIR } from "./runfiles";

/** What a form asks of its programs' CPU time, text as typed (components/CpuFields.tsx). */
export interface CpuForm {
  // "" = nothing: their code takes no simulated time; of a sweep, as each saved run asks, and "off"
  // = nothing whatever they ask
  mode: "" | "off" | Cpu["mode"];
  costs: string; // charge: the costs a run was measured at, its own file or one of the workspace's
  session: string; // measure: the calibration session whose CPU test timed the Brain; "" = none
  factor: string; // how many times slower than this computer a Brain is; "" = as recorded, or as vexsim assumes
}

export const NO_CPU: CpuForm = { mode: "", costs: "", session: "", factor: "" };

/** What the form asks, for a run's spec or a job (null: nothing). Throws, saying what to do, for
 * one that isn't whole. */
export function cpuOf(form: CpuForm): Cpu | null {
  if (form.mode === "" || form.mode === "off") return null;
  if (form.mode === "charge" && !form.costs) throw new Error("Pick the CPU costs to charge: a run that was measured, or a file of them");
  const session = form.mode === "measure" && form.session ? form.session : null;
  const typed = session ? "" : form.factor.trim(); // (a session says how slow the Brain is)
  const factor = typed === "" ? null : Number(typed);
  if (factor !== null && !(Number.isFinite(factor) && factor > 0)) throw new Error("How many times slower a Brain is must be a number more than 0");
  return { mode: form.mode, ...(form.mode === "charge" ? { costs: form.costs } : {}), ...(session ? { session } : {}), ...(factor !== null ? { factor } : {}) };
}

/** The form of what a run's spec has. */
export function cpuForm(cpu: Cpu | null | undefined): CpuForm {
  return cpu ? { mode: cpu.mode, costs: cpu.costs ?? "", session: cpu.session ?? "", factor: cpu.factor == null ? "" : String(cpu.factor) } : NO_CPU;
}

/** Costs a form can charge: a recorded run's, or a file's. */
export interface Costs {
  path: string;
  label: string;
}

/** The costs there are to charge: of the recorded runs, newest first, those that were measured,
 * and the workspace's files (`vexsim run --cpu-out`). `programs`: only the runs of these (one
 * program's costs are no other's); null: every program's, each run named with its own. */
export function costsToCharge(runs: readonly RunRecord[], items: readonly WorkspaceItem[], programs: readonly string[] | null): { runs: Costs[]; files: Costs[] } {
  const mine = runs.filter((run) => run.cpu_costs && (!programs || programs.includes(run.spec.program ?? "")));
  return {
    runs: mine.map((run) => ({ path: `${RUNS_DIR}${run.id}/cpu.json`, label: `${run.name} (${when(run.created)})${programs ? "" : ` · ${run.spec.program?.split("/").at(-1)}`}` })),
    files: items.filter((item) => item.kind === "cpucosts").map((item) => ({ path: item.path, label: `${item.path} (${item.detail})` })),
  };
}

/** Why the costs picked are likely no use to `programs` (what runs now): they're another's, as a
 * recorded run or a file of them says. Only the build tells for sure, and the server has it once
 * it's made: the same build in a folder of another name can be charged with them. */
export function othersCosts(costs: string, runs: readonly RunRecord[], items: readonly WorkspaceItem[], programs: readonly string[] | null): string | null {
  const run = runs.find((run) => costs === `${RUNS_DIR}${run.id}/cpu.json`)?.spec.program;
  const file = items.find((item) => item.kind === "cpucosts" && item.path === costs);
  const theirs = run ? named(run) : /^CPU costs of (.+)$/.exec(file?.detail ?? "")?.[1];
  if (!theirs || !programs?.length || (run ? programs.includes(run) : programs.map(named).includes(theirs))) return null;
  return `These are ${theirs}'s: no other program can be charged with them.`;
}

const named = (program: string) => program.split("/").at(-1) ?? program;

/** Whether the costs picked are still there: a recorded run's, or a file's. */
export function costsThere(costs: string, runs: readonly RunRecord[], items: readonly WorkspaceItem[]): boolean {
  return runs.some((run) => run.cpu_costs && costs === `${RUNS_DIR}${run.id}/cpu.json`) || items.some((item) => item.path === costs);
}

/** What a benchmark's or a sweep's settings are held to, text as typed: a share of a Brain (%),
 * how near the best localization is as good (in), a control loop's response (ms). */
export interface CpuLimitsForm {
  budget: string;
  epsilon: string;
  control: string;
}

/** As the commands have them, unless they're told. */
export const CPU_LIMITS: CpuLimitsForm = { budget: "60", epsilon: "0.1", control: "2" };

/** The limits typed (an empty box: the command's own). Throws for one that isn't a number. */
export function limitsOf(form: CpuLimitsForm): CpuLimits {
  const read = (key: keyof CpuLimitsForm, name: string) => {
    const value = Number(form[key].trim() || CPU_LIMITS[key]);
    if (!Number.isFinite(value) || value < 0) throw new Error(`${name} must be a number, 0 or more`);
    return value;
  };
  return { budget: read("budget", "The CPU budget"), epsilon: read("epsilon", "How near the best counts"), control_ms: read("control", "The control response limit") };
}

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

/** How fast a Brain a table's times are for ("" for a result from before it was kept). */
export function brainText(front: CpuFront): string {
  if (front.factor == null) return "";
  const [low, high] = front.band ?? [front.factor, front.factor];
  const slower = "times slower than this computer";
  if (low === high) return `Times are for a Brain ${times(front.factor).slice(0, -1)} ${slower}.`;
  return `In brackets: for a Brain ${fixed(low, 0)} and ${fixed(high, 0)} ${slower}, in place of ${fixed(front.factor, 0)}.`;
}

/** What a setting is picked for, or why it isn't compared. */
export function picks(point: CpuPoint, front: CpuFront): string {
  if (point.complete === false) return `not compared: ${point.trials} of its ${point.asked} seeds gave a result`;
  const uncosted = !!point.uncosted?.length && `no recorded cost for ${point.uncosted.join(", ")}, so in no budget`;
  const found = [point.front && "Pareto front", point.cheapest_near_best && "cheapest near best", inBudget(point, front), uncosted];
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
