// Sweeps on the Sweeps page: the form that edits one, its variations and trials, and what
// its results show: per saved run and variation, the pose error averaged over the seeds,
// and the error over time.

import type { ChartData } from "./analysis";
import type { CpuForm, CpuLimitsForm } from "./cpu";
import { cpuOf, limitsOf } from "./cpu";
import { MAX_SERIES } from "./plots";
import type { Cpu, CpuFront, CpuLimits, ProgramSetting, RunConfiguration, Spread, StepSummary, Sweep, SweepSummary, SweepTrial, SweepVariation, WorkspaceItem } from "./protocol";
import { isRunFile, runFileLabel } from "./runfiles";

export const MAX_TRIALS = 5000;
const ENV_NAME = /^[A-Za-z_][A-Za-z0-9_]*$/;

export interface SweepForm {
  name: string;
  description: string;
  runs: string[];
  follow: string[]; // logs to replay: each run once per log
  vary: { key: string; values: string }[]; // values separated by commas (`valuesText`)
  seeds: string;
  firstSeed: string;
  placement: [string, string, string]; // x, y (in), heading (deg): standard deviations
  maxSeconds: string;
}

export function emptyForm(): SweepForm {
  return { name: "", description: "", runs: [], follow: [], vary: [], seeds: "3", firstSeed: "0", placement: ["0.5", "0.5", "1"], maxSeconds: "60" };
}

/** A variable's values as its box has them: separated by commas, and in quotes where one has a
 * comma of its own (`"12,30"`), is empty, or would otherwise not read back as it is. */
export function valuesText(values: readonly string[]): string {
  return values.map((value) => (value === "" || value !== value.trim() || /,|^"/.test(value) ? `"${value.replaceAll('"', '""')}"` : value)).join(", ");
}

/** The values a variable's box has (`valuesText`); nothing between two commas is no value. */
export function valuesOf(text: string): string[] {
  const found: string[] = [];
  for (const [, quoted, plain] of text.matchAll(/\s*(?:"((?:[^"]|"")*)"\s*(?=,|$)|([^,]*))(?:,|$)/g)) {
    if (quoted !== undefined) found.push(quoted.replaceAll('""', '"'));
    else if (plain.trim()) found.push(plain.trim());
  }
  return found;
}

export function sweepToForm(sweep: Sweep): SweepForm {
  return {
    name: sweep.name,
    description: sweep.description ?? "",
    runs: [...sweep.runs],
    follow: [...(sweep.follow ?? [])],
    vary: Object.entries(sweep.vary ?? {}).map(([key, values]) => ({ key, values: valuesText(values) })),
    seeds: String(sweep.seeds ?? 3),
    firstSeed: String(sweep.first_seed ?? 0),
    placement: (sweep.placement_sd ?? [0, 0, 0]).map(String) as [string, string, string],
    maxSeconds: String(sweep.max_seconds ?? 60),
  };
}

function whole(text: string, low: number, high: number): number | null {
  const value = Number(text);
  return text.trim() !== "" && Number.isInteger(value) && value >= low && value <= high ? value : null;
}

/** The sweep a form describes, or what's wrong with it. */
export function formToSweep(form: SweepForm): { sweep: Sweep } | { error: string } {
  const name = form.name.trim();
  if (!name) return { error: "Give the sweep a name." };
  if (name.length > 80) return { error: "The name is too long (80 characters at most)." };
  if (form.runs.length === 0) return { error: "Pick at least one saved run." };
  const files = form.follow.map(logName);
  const twice = files.find((file, i) => files.indexOf(file) !== i);
  if (twice !== undefined) return { error: `Two logs to replay are called ${twice}: each replay is named for its log's file, so pick one of them.` };
  const vary: Record<string, string[]> = {};
  for (const row of form.vary) {
    const key = row.key.trim();
    const values = valuesOf(row.values);
    if (!key && values.length === 0) continue; // an empty row
    if (!ENV_NAME.test(key)) return { error: `"${key}" isn't an environment variable's name (letters, digits and _).` };
    if (key in vary) return { error: `${key} is varied twice.` };
    if (values.length === 0) return { error: `Give ${key} at least one value.` };
    vary[key] = values;
  }
  const seeds = whole(form.seeds, 1, 1000);
  if (seeds === null) return { error: "Seeds: a whole number from 1 to 1000." };
  const firstSeed = whole(form.firstSeed, 0, 2 ** 31);
  if (firstSeed === null) return { error: "The first seed is a whole number, 0 or more." };
  const placement = form.placement.map(Number);
  if (placement.some((v, i) => form.placement[i].trim() === "" || !Number.isFinite(v) || v < 0)) {
    return { error: "Placement errors are standard deviations: numbers, 0 or more." };
  }
  const maxSeconds = Number(form.maxSeconds);
  if (!(maxSeconds > 0 && maxSeconds <= 3600)) return { error: "The time limit is more than 0 and at most 3600 s." };
  const sweep: Sweep = {
    name,
    description: form.description.trim(),
    runs: [...form.runs],
    ...(form.follow.length ? { follow: [...form.follow] } : {}),
    vary,
    seeds,
    first_seed: firstSeed,
    placement_sd: placement as [number, number, number],
    max_seconds: maxSeconds,
  };
  const count = trialCount(sweep);
  if (count > MAX_TRIALS) return { error: `That's ${count} trials; a sweep runs at most ${MAX_TRIALS}.` };
  return { sweep };
}

/** What a variation is called, as vexsim names it: its value when one variable varies. */
export function variationLabel(env: Record<string, string>): string {
  const entries = Object.entries(env);
  if (entries.length === 0) return "as saved";
  if (entries.length === 1) return entries[0][1];
  return entries.map(([k, v]) => `${k}=${v}`).join(", ");
}

/** Every combination of the varied values, in vexsim's order. */
export function variationsOf(sweep: Sweep): SweepVariation[] {
  let combos: Record<string, string>[] = [{}];
  for (const [key, values] of Object.entries(sweep.vary ?? {})) {
    combos = combos.flatMap((env) => values.map((value) => ({ ...env, [key]: value })));
  }
  return combos.map((env) => ({ label: variationLabel(env), env }));
}

/** How many trials a sweep makes: each run (once per log, when it replays logs), each
 * variation, each seed. */
export function trialCount(sweep: Sweep): number {
  return sweep.runs.length * Math.max(1, sweep.follow?.length ?? 0) * variationsOf(sweep).length * (sweep.seeds ?? 3);
}

function plural(n: number, noun: string): string {
  return `${n} ${noun}${n === 1 ? "" : "s"}`;
}

/** How many trials a sweep makes, said: runs × logs (when it replays some) × variations × seeds. */
export function countText(sweep: Sweep): string {
  const variations = variationsOf(sweep).length;
  const logs = sweep.follow?.length ?? 0;
  const replays = logs ? ` × ${plural(logs, "log")}` : "";
  return `${plural(sweep.runs.length, "run")}${replays} × ${plural(variations, "variation")} × ${plural(sweep.seeds ?? 3, "seed")} = ${plural(trialCount(sweep), "trial")}`;
}

/** The saved runs a sweep names that aren't saved (any more). */
export function missingRuns(sweep: Sweep, configurations: RunConfiguration[]): string[] {
  const names = new Set(configurations.map((c) => c.name));
  return sweep.runs.filter((run) => !names.has(run));
}

/** A log's file name, which each replay of it is named for (`Replay: mcl_log1.1239e`). */
export function logName(path: string): string {
  return path.split("/").at(-1) ?? path;
}

/** A log a sweep replays that the list of logs to replay doesn't offer, as the list shows it: a
 * recorded run's (from its card) by the run it's from; any other by its path, with why it isn't
 * offered: the workspace has no such file, or a run can't follow it (`items`: the workspace's). */
export function otherLog(path: string, items: readonly WorkspaceItem[], now = Date.now()): { label: string; problem: string | null } {
  if (isRunFile(path)) return { label: runFileLabel(path, now), problem: null };
  const there = items.some((item) => item.path === path);
  return { label: path, problem: there ? "can't be followed" : "not found" };
}

/** The named saved runs that follow a log (their `follow`): a sweep of them can replay logs. */
export function followers(runs: readonly string[], configurations: readonly RunConfiguration[]): string[] {
  return runs.filter((name) => configurations.find((c) => c.name === name)?.follow);
}

/** The sweep's saved runs that replay whichever log they're given (their `follow` names none),
 * while the sweep has no logs to give them: they couldn't start (vexsim's `waiting_for_logs`). */
export function waitingForLogs(sweep: Sweep, configurations: readonly RunConfiguration[]): string[] {
  if (sweep.follow?.length) return [];
  return sweep.runs.filter((name) => {
    const follow = configurations.find((c) => c.name === name)?.follow;
    return !!follow && !follow.log;
  });
}

/** What the page says of those runs, in place of the trial count. */
export function waitingText(runs: readonly string[]): string {
  const what = runs.length === 1 ? "replays whichever log it's given" : "replay whichever log they're given";
  return `${runs.join(", ")} ${what}: pick the logs to replay.`;
}

/** The programs the named saved runs run, each once, in the runs' order, each with the robot
 * and field of the first of those runs that runs it: what the server needs to ask a program
 * that hasn't run yet which settings it reads. */
export function programRuns(runs: readonly string[], configurations: readonly RunConfiguration[]): { program: string; robot: string; field: string | null }[] {
  const found: { program: string; robot: string; field: string | null }[] = [];
  for (const name of runs) {
    const run = configurations.find((c) => c.name === name);
    if (run?.program && !found.some((f) => f.program === run.program)) found.push({ program: run.program, robot: run.robot, field: run.field ?? null });
  }
  return found;
}

/** What a variable's box of values says while it's empty: for a setting its program told of,
 * the value its code has, or the values it can take. */
export function valuesHint(setting: ProgramSetting | undefined): string {
  const plain = "values, separated by commas";
  if (!setting) return plain;
  if (setting.kind === "flag") return `on, off (the code's: ${setting.value})`;
  if (setting.kind === "choice" && setting.choices?.length) return `some of: ${setting.choices.join(", ")}`;
  return setting.value === "" ? plain : `${plain} (the code's: ${setting.value})`;
}

// --- the time the programs' code takes on a Brain (--cpu) ----------------------------------------

/** The chosen runs, by whether their code's time can be counted (a PROS program's can), and
 * what those saved with a choice of their own ask: a sweep's own choice goes before it. */
export interface PickedCpu {
  programs: string[]; // the PROS projects they run, each once: whose costs can be charged
  untimed: string[]; // the runs of anything else
  measured: string[]; // the runs saved to be measured
  charged: string[]; // ... or charged
}

/** `projects`: the workspace's PROS projects. */
export function pickedCpu(runs: readonly string[], configurations: readonly RunConfiguration[], projects: ReadonlySet<string>): PickedCpu {
  const found: PickedCpu = { programs: [], untimed: [], measured: [], charged: [] };
  for (const name of runs) {
    const run = configurations.find((c) => c.name === name);
    if (!run) continue;
    if (!run.program || !projects.has(run.program)) {
      found.untimed.push(name);
      continue;
    }
    if (!found.programs.includes(run.program)) found.programs.push(run.program);
    // (a run saved before its spec had `cpu` asks in its environment)
    const mode = run.cpu?.mode ?? (run.env?.VEXSIM_CPU === "measure" ? "measure" : null);
    if (mode) (mode === "charge" ? found.charged : found.measured).push(name);
  }
  return found;
}

/** What a sweep asks of its programs' CPU time ("off": nothing, whatever its saved runs ask; null:
 * what they ask), or what's wrong with what's typed. The limits go with it wherever some run's
 * time is counted; `measuring`: some of its trials are timed. */
export function cpuAsked(form: CpuForm, limits: CpuLimitsForm, picked: PickedCpu): { cpu: Cpu | "off" | null; cpu_limits: CpuLimits | null; measuring: boolean } | { error: string } {
  const own = !form.mode && picked.measured.length + picked.charged.length > 0;
  try {
    return {
      cpu: form.mode === "off" ? "off" : cpuOf(form),
      cpu_limits: (form.mode && form.mode !== "off") || own ? limitsOf(limits) : null,
      measuring: form.mode ? form.mode === "measure" && picked.programs.length > 0 : picked.measured.length > 0,
    };
  } catch (error) {
    return { error: `${(error as Error).message}.` };
  }
}

/** Names in a sentence, the first few of many. */
function named(names: readonly string[]): string {
  const shown = names.length > 4 ? [...names.slice(0, 3), `${names.length - 3} more`] : names;
  return shown.length < 2 ? shown.join("") : `${shown.slice(0, -1).join(", ")} and ${shown.at(-1)}`;
}

/** What to say beside a sweep's CPU choice: the runs with one of their own, and those whose code
 * isn't timed; "" with nothing to say. */
export function cpuNote(mode: CpuForm["mode"], picked: PickedCpu): string {
  const { measured, charged, untimed } = picked;
  const own = [...measured, ...charged];
  const asked = mode !== "";
  const are = (names: readonly string[]) => (names.length === 1 ? "is" : "are");
  const said: string[] = [];
  if (asked && own.length) said.push(`This goes for every chosen run, in place of what ${named(own)} ${own.length === 1 ? "was" : "were"} saved with.`);
  if (!asked && measured.length) said.push(`${named(measured)} ${are(measured)} measured, as saved.`);
  if (!asked && charged.length) said.push(`${named(charged)} ${are(charged)} charged, as saved.`);
  if (mode !== "off" && (asked || own.length) && untimed.length) said.push(`Only PROS programs' code is timed: ${named(untimed)} ${untimed.length === 1 ? "has" : "have"} none.`);
  return said.join(" ");
}

/** What watching one of a sweep's trials does. Its spec has the CPU time it was charged, or that
 * it was measured; a result from before that was kept has neither. */
export function watchText(trials: readonly SweepTrial[], cpu: CpuFront | null | undefined): string {
  const modes = new Set(trials.map((t) => t.spec.cpu?.mode));
  const charged = cpu?.mode ? cpu.mode === "charge" : cpu?.source.startsWith("recorded"); // (the first results said it in `source` alone)
  if (charged && !modes.has("charge")) return "it runs again with its seed and placement, but not the CPU time it was charged: this result is from before its trials kept that";
  const time = modes.size > 1 ? ", its CPU time counted as it was" : modes.has("charge") ? ", charged the same CPU time" : modes.has("measure") ? ", its CPU time measured again" : "";
  return `it runs again exactly, with its seed and placement${time}`;
}

// --- results ---------------------------------------------------------------------------

export interface Cell {
  trials: number; // done so far
  unfinished: number; // the program didn't finish in time (or failed)
  failed: number;
  mean: number | null; // averaged over the seeds: mean, max and final position error (in)
  max: number | null;
  final: number | null;
}

export interface TableRow {
  run: string;
  seconds: number | null; // how long the program ran, averaged
  cells: Cell[]; // one per variation, in order
  best: number | null; // the variation with the lowest mean error
}

function average(values: (number | null)[]): number | null {
  const present = values.filter((v): v is number => v !== null && Number.isFinite(v));
  return present.length ? present.reduce((a, b) => a + b, 0) / present.length : null;
}

/** Per saved run and variation: the errors averaged over the seeds so far. */
export function sweepTable(trials: SweepTrial[], runs: string[], variations: string[]): TableRow[] {
  return runs.map((run) => {
    const mine = trials.filter((t) => t.run === run);
    const cells = variations.map((variation): Cell => {
      const these = mine.filter((t) => t.variation === variation);
      return {
        trials: these.length,
        unfinished: these.filter((t) => !t.finished).length,
        failed: these.filter((t) => t.error).length,
        mean: average(these.map((t) => t.mean_in)),
        max: average(these.map((t) => t.max_in)),
        final: average(these.map((t) => t.final_in)),
      };
    });
    let best: number | null = null;
    cells.forEach((cell, i) => {
      if (cell.mean !== null && (best === null || cell.mean < (cells[best].mean ?? Infinity))) best = i;
    });
    return { run, seconds: average(mine.map((t) => t.seconds)), cells, best: variations.length > 1 ? best : null };
  });
}

/** For one seed: a chart per saved run of its position error over time, a line per
 * variation (the first MAX_SERIES), all on one error scale. */
export function traceCharts(trials: SweepTrial[], runs: string[], variations: string[], seed: number, step: number): { charts: ChartData[]; top: number } {
  const shown = variations.slice(0, MAX_SERIES);
  let top = 0;
  const charts = runs.map((run, r): ChartData => {
    const lines = shown.map((variation) => trials.find((t) => t.run === run && t.variation === variation && t.seed === seed)?.trace ?? []);
    const length = Math.max(0, ...lines.map((l) => l.length));
    for (const line of lines) for (const v of line) if (v !== null && v > top) top = v;
    return {
      id: `run-${r}`,
      title: run,
      unit: "in",
      digits: 2,
      x: Array.from({ length }, (_, k) => +(k * step).toFixed(3)),
      series: shown.map((variation, i) => ({ label: variation, values: lines[i], slot: i + 1 })),
    };
  });
  return { charts, top: top > 0 ? top * 1.05 : 1 };
}

/** The seeds the trials so far have. */
export function seedsOf(trials: SweepTrial[]): number[] {
  return [...new Set(trials.map((t) => t.seed))].sort((a, b) => a - b);
}

/** A trial's name: its saved run, variation and seed. */
export function trialName(trial: SweepTrial, varied: boolean): string {
  return `${trial.run}${varied ? `, ${trial.variation}` : ""}, seed ${trial.seed}`;
}

/** Why trials failed: each reason, and the trials it stopped. */
export function failures(trials: readonly SweepTrial[], varied: boolean): { error: string; trials: string[] }[] {
  const found = new Map<string, string[]>();
  for (const t of trials) if (t.error) found.set(t.error, [...(found.get(t.error) ?? []), trialName(t, varied)]);
  return [...found].map(([error, names]) => ({ error, trials: names }));
}

/** In how many trials the robot code's position was lost, of those it had one in. A result that
 * doesn't say (nobody counted) isn't 0. */
export function lostText(of: { lost?: number | null; estimated: number }): string {
  return of.lost == null ? "not counted" : `${of.lost} of ${of.estimated}`;
}

// --- how the routine went: each step over the trials, and the variations ranked ------------------

/** A step's error at its end, over the trials: its distance from its target (in), or for a
 * step with no place to reach (a turn) its angle from it. */
export function stepOff(step: StepSummary): { spread: Spread; unit: "in" | "°" } | null {
  if (step.error_in) return { spread: step.error_in, unit: "in" };
  return step.error_deg ? { spread: step.error_deg, unit: "°" } : null;
}

/** What the code believed it was off by, on average. */
export function stepBelieved(step: StepSummary): string {
  const spread = step.believed_in ?? step.believed_deg;
  return spread ? `${spread.mean.toFixed(2)}${step.believed_in ? " in" : "°"}` : "–";
}

/** How a step ended over its trials, in the code's own words: `settled 6, timeout 2`. */
export function resultsText(results: Record<string, number>): string {
  return Object.entries(results)
    .map(([word, count]) => `${word} ${count}`)
    .join(", ");
}

/** Whether every trial of a step ended the way a motion is meant to: none gave up (a timeout,
 * a stall, stopped short), was cut off, or wasn't reached. */
export function endedWell(step: StepSummary): boolean {
  const good = new Set(["settled", "passed", "done", "finished", "early exit", "earlyexit"]);
  return Object.keys(step.results).every((word) => good.has(word.toLowerCase()));
}

/** What to say of a step beside its numbers: where it was called settled while still moving,
 * or outside its own tolerance, or isn't the same step in every trial. */
export function stepNotes(step: StepSummary): string[] {
  const notes: string[] = [];
  if (step.moving) notes.push(`called settled while moving in ${step.moving}`);
  if (step.missed) notes.push(`outside its tolerance in ${step.missed}`);
  if (step.varies) notes.push("not the same step in every trial");
  return notes;
}

export interface StepRow {
  number: number;
  label: string;
  cells: (StepSummary | null)[]; // one per variation, in order (null: it has no such step)
  best: number | null; // the variation whose trials ended it nearest its target, on average
}

/** A saved run's steps, each across the variations. */
export function stepRows(summary: readonly SweepSummary[], run: string, variations: readonly string[]): StepRow[] {
  const groups = variations.map((variation) => summary.find((g) => g.run === run && g.variation === variation) ?? null);
  const numbers = [...new Set(groups.flatMap((g) => g?.steps.map((s) => s.number) ?? []))].sort((a, b) => a - b);
  return numbers.map((number) => {
    const cells = groups.map((g) => g?.steps.find((s) => s.number === number) ?? null);
    let best: number | null = null;
    cells.forEach((cell, i) => {
      const off = cell && stepOff(cell)?.spread.mean;
      if (off == null) return;
      const leader = best === null ? null : stepOff(cells[best]!)!.spread.mean;
      if (leader === null || off < leader) best = i;
    });
    const first = cells.find((c) => c !== null);
    return { number, label: first?.label ?? "", cells, best: variations.length > 1 ? best : null };
  });
}

/** The saved runs whose trials say how their routine went (their steps, or their autonomous
 * period), in the sweep's order. */
export function runsWithSteps(summary: readonly SweepSummary[], runs: readonly string[]): string[] {
  return runs.filter((run) => summary.some((g) => g.run === run && (g.steps.length > 0 || g.autonomous_s !== null)));
}

/** What a ranking's first column is called: the variable, when the sweep varies one. */
export function rankColumn(sweep: Sweep): string {
  const varied = Object.keys(sweep.vary ?? {});
  return varied.length === 1 ? varied[0] : "Variation";
}

/** Per saved run and variation, from a finished sweep's summary: where the robot code thought
 * the robot was at the end, against the truth (inches), mean / p95 / max over the trials, and
 * how many of them it was lost in, as `vexsim sweep` prints it. Rows with no estimate at all
 * (a program that keeps no pose) are left out. */
export function endRows(summary: readonly SweepSummary[], runs: readonly string[], variations: readonly string[]): { run: string; cells: string[] }[] {
  return runs.flatMap((run) => {
    const groups = variations.map((variation) => summary.find((g) => g.run === run && g.variation === variation) ?? null);
    if (!groups.some((g) => g && g.estimated > 0 && g.final_in)) return [];
    const cells = groups.map((g) => (g && g.estimated > 0 && g.final_in ? `${spreadText(g.final_in)}; lost${g.lost == null ? ":" : " in"} ${lostText(g)}` : "–"));
    return [{ run, cells }];
  });
}

/** A spread as `mean / p95 / max`. */
export function spreadText(spread: Spread | null | undefined, digits = 2): string {
  return spread ? `${spread.mean.toFixed(digits)} / ${spread.p95.toFixed(digits)} / ${spread.max.toFixed(digits)}` : "–";
}
