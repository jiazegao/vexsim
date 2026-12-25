// What the Bench page shows of a benchmark's result: a row per localizer and controller
// combination, the distribution of each metric across the seeds, and how the trials ended;
// and two benchmarks compared, as vexsim bench compare compares them.

import type { ChartData } from "./analysis";
import { ecdf } from "./charts";
import type { CpuForm, CpuLimitsForm } from "./cpu";
import { cpuOf, limitsOf } from "./cpu";
import { MAX_SERIES } from "./plots";
import { fixed } from "./pose";
import type { BenchCompareRequest, BenchComparison, BenchJob, BenchResult, BenchSource, BenchSummary, Combination, ComparedMetric, ComparedSuccess, ScenarioInfo, Stats } from "./protocol";
import type { MotorRules } from "./runform";
import { readSeeds, seedRanges } from "./seeds";

// --- what a benchmark is asked for --------------------------------------------------------

/** The form above *Run*, text as typed. */
export interface BenchForm {
  rules: "" | MotorRules; // the motor rules its robot is held to (--rules); "": its scenario's, or its own
  grid: boolean; // the grid typed here (--robot-seeds, --run-seeds), in place of seeds, or of the scenario's own
  seeds: string;
  first: string;
  robots: string;
  runs: string;
  workers: string; // "": as many as vexsim takes
  localizers: string[];
  controllers: string[];
  worst: boolean;
  cpu: CpuForm;
  limits: CpuLimitsForm;
}

/** The most trials of a combination the page runs (vexsim/app/benchmarks.py's MOST_SEEDS): it
 * holds every one. */
export const MOST_TRIALS = 10_000;

const many = (n: number, what: string) => `${n.toLocaleString("en-US")} ${what}${n === 1 ? "" : "s"}`;

/** A grid in words: "10 robots × 10 runs". */
export function gridWords(robots: readonly number[], runs: readonly number[]): string {
  return `${many(robots.length, "robot")} × ${many(runs.length, "run")}`;
}

function whole(text: string, what: string, least: number, most = Number.MAX_SAFE_INTEGER): number {
  const value = Number(text);
  if (text.trim() && Number.isInteger(value) && value >= least && value <= most) return value;
  const range = most === Number.MAX_SAFE_INTEGER ? `, ${least} or more` : ` from ${least} to ${most}`;
  throw new Error(`${what} must be a whole number${range}.`);
}

/** The grid the form asks for: its own, or else the scenario's; null: a list of seeds. Throws,
 * saying why, where what's typed isn't one. */
export function gridOf(form: BenchForm, info: ScenarioInfo): { robots: number[]; runs: number[] } | null {
  if (!form.grid) return info.robot_seeds && info.run_seeds ? { robots: info.robot_seeds, runs: info.run_seeds } : null;
  const read = (text: string, whose: string) => {
    if (!text.trim()) throw new Error(`Give ${whose[0].toLowerCase()}${whose.slice(1)}, like 0-9 or 0, 1, 2.`);
    return readSeeds(text, whose);
  };
  return { robots: read(form.robots, "The robots' seeds"), runs: read(form.runs, "The runs' seeds") };
}

/** Whether a controller picked is robot code, which has CPU time to measure. */
export function runsCode(form: BenchForm, info: ScenarioInfo): boolean {
  return info.controllers.some((c) => c.native && form.controllers.includes(c.name));
}

/** What *Run* asks for, and how many trials that is; or why it can't. */
export function benchJob(form: BenchForm, info: ScenarioInfo, scenario: string): { job: BenchJob; trials: number } | { why: string } {
  try {
    const picked = info.controllers.filter((c) => form.controllers.includes(c.name));
    const localizers = info.localizers.filter((name) => form.localizers.includes(name));
    // robot code (a PROS project, vexsim's own motions) localizes itself: one combination; the
    // others, one per localizer
    const code = picked.filter((c) => c.native).length;
    if (!picked.length) return { why: "Pick a controller to run." };
    if (picked.length > code && !localizers.length) return { why: "Pick a localizer for the controllers to go by." };
    const grid = gridOf(form, info);
    const seeds = grid ? null : whole(form.seeds, "Seeds", 1);
    const first = grid ? 0 : whole(form.first, "The first seed", 0);
    const each = grid ? grid.robots.length * grid.runs.length : seeds!;
    if (each > MOST_TRIALS) {
      return { why: `${many(each, "trial")} of each combination: this page holds ${many(MOST_TRIALS, "trial")} at most (vexsim bench, at a terminal, as many as you like).` };
    }
    const workers = form.workers.trim() ? whole(form.workers, "Workers", 1, 64) : null;
    const cpu = cpuOf(form.cpu);
    const some = (chosen: string[], every: number) => (chosen.length && chosen.length < every ? chosen : null);
    const job: BenchJob = {
      kind: "bench",
      scenario,
      rules: form.rules || null,
      ...(seeds !== null ? { seeds, first_seed: first } : {}),
      ...(form.grid && grid ? { robot_seeds: grid.robots, run_seeds: grid.runs } : {}),
      workers,
      localizers: some(localizers, info.localizers.length),
      controllers: some(picked.map((c) => c.name), info.controllers.length),
      worst_cases: form.worst,
      cpu,
      cpu_limits: cpu ? limitsOf(form.limits) : null,
    };
    return { job, trials: each * (code + (picked.length - code) * localizers.length) };
  } catch (error) {
    const why = (error as Error).message;
    return { why: why.endsWith(".") ? why : `${why}.` };
  }
}

/** The motor rules a robot is held to, and its motors in watts: "override (88 W total, 55 W
 * drive)", as the command prints them. */
export function rulesText(of: { rules?: string | null; total_w?: number | null; drive_w?: number | null }): string {
  const watts = of.total_w == null || of.drive_w == null ? "" : `${of.total_w} W total, ${of.drive_w} W drive`;
  if (!of.rules) return watts && `none (${watts})`;
  return watts ? `${of.rules} (${watts})` : of.rules;
}

// --- what one found ------------------------------------------------------------------------

export const ROBOT_CODE = "robot code"; // the localizer of a PROS project: its own

/** What a combination is called: its localizer and its controller. */
export function comboLabel(c: Combination): string {
  return c.localizer === ROBOT_CODE ? `${c.controller} (its own localization)` : `${c.localizer} / ${c.controller}`;
}

interface Metric {
  key: string;
  title: string;
  unit: string;
}

const POSITION: Metric = { key: "final_error_in", title: "Final position error", unit: "in" };
const HEADING: Metric = { key: "final_heading_error_deg", title: "Final heading error", unit: "°" };
export const ECDF_METRICS: Metric[] = [
  POSITION,
  { key: "loc_error_final_in", title: "Localization error at the end", unit: "in" },
  { key: "completion_time_s", title: "Completion time", unit: "s" },
  { key: "path_rms_in", title: "Path tracking error (RMS)", unit: "in" },
];

/** What a benchmark's final error is measured in: a turn on the spot has no position to
 * reach (its task has no position tolerance), so its heading error; else the position's. A
 * benchmark run at a terminal whose task isn't known (its scenario isn't in the folder, and
 * its bench.json doesn't say) shows the position's: a drive's or a pose's heading error isn't
 * its final error. */
export function finalError(result: BenchResult): Metric {
  const { task, tolerance_in } = result.scenario;
  const turn = task !== "" && tolerance_in === null && result.rows.some((r) => typeof r[HEADING.key] === "number");
  return turn ? HEADING : POSITION;
}

/** For each metric, the share of trials at or below each value, a line per combination: how often
 * a combination does at least this well. MAX_SERIES to a chart, on one scale: with more, a metric
 * has several, as the report's have. */
export function ecdfCharts(result: BenchResult): ChartData[] {
  const { combos } = result;
  const charts: ChartData[] = [];
  const final = finalError(result);
  for (const metric of ECDF_METRICS.map((m) => (m === POSITION ? final : m))) {
    const values = combos.map((c) =>
      result.rows.filter((r) => r.localizer === c.localizer && r.controller === c.controller).map((r) => r[metric.key] as number | null),
    );
    if (values.every((v) => v.every((x) => x === null || x === undefined))) continue;
    const { x, ys } = ecdf(
      values,
      values.map((v) => v.length),
    );
    const tolerance = result.scenario.tolerance_in;
    for (let at = 0; at < combos.length; at += MAX_SERIES) {
      const part = combos.slice(at, at + MAX_SERIES);
      const split = combos.length > MAX_SERIES;
      const which = part.length === 1 ? comboLabel(part[0]) : `combinations ${at + 1} to ${at + part.length}`; // (one line has no key)
      charts.push({
        id: split ? `${metric.key}-${at / MAX_SERIES + 1}` : metric.key,
        title: split ? `${metric.title}, ${which}` : metric.title,
        unit: "share of trials",
        digits: 2,
        x,
        series: part.map((c, k) => ({ label: comboLabel(c), values: ys[at + k], slot: k + 1 })),
        refs: metric.key === "final_error_in" && tolerance ? [{ axis: "x", value: tolerance, label: `tolerance ${tolerance} in` }] : undefined,
      });
    }
  }
  return charts;
}

export function xUnitOf(chart: ChartData): string {
  return [...ECDF_METRICS, HEADING].find((m) => m.key === chart.id.split("-")[0])?.unit ?? "";
}

/** A metric's mean and 95th percentile, as the table shows them. */
export function meanP95(stats: Stats | null | undefined, digits = 2): string {
  return stats ? `${fixed(stats.mean, digits)} / ${fixed(stats.p95, digits)}` : "—";
}

export function percent(share: number | null | undefined): string {
  return share === null || share === undefined || !Number.isFinite(share) ? "—" : `${Math.round(share * 100)}%`;
}

/** A share of a run, to a tenth of a percent: a drive is seldom at its limit for long. */
export function sharePercent(share: number | null | undefined): string {
  return share === null || share === undefined || !Number.isFinite(share) ? "—" : `${fixed(share * 100, 1)}%`;
}

/** A controller's options, as its scenario gives them: "angular_kp = 120, angular_kd = 8". */
export function optionsText(options: Record<string, unknown> | undefined): string {
  return Object.entries(options ?? {})
    .map(([key, value]) => `${key} = ${typeof value === "object" && value !== null ? JSON.stringify(value) : String(value)}`)
    .join(", ");
}

/** How a benchmark's trials were run, as its report's table of settings says it: what each is,
 * and what it was. Without what an older result doesn't say. */
export function settingsFacts(result: BenchResult): [string, string][] {
  const { scenario, robot_seeds: robots, run_seeds: runs } = result;
  const last = result.first_seed + result.seeds - 1;
  const awp = result.check_awp ?? null;
  const facts: [string, string][] = [
    ["Task", scenario.task && `${scenario.task}${scenario.time_limit_s ? `, within ${scenario.time_limit_s} s` : ""}`],
    ["Robot", scenario.robot && `${scenario.robot}${scenario.field ? ` on ${scenario.field}` : ""}`],
    ["Motor rules", rulesText(result)],
    ["Sensor preset", result.sensor_preset ?? ""],
    ["Seeds", robots && runs ? `${gridWords(robots, runs)} (robots ${seedRanges(robots)}; runs ${seedRanges(runs)})` : `${result.seeds} (${result.first_seed}${last > result.first_seed ? ` to ${last}` : ""})`],
    ["Trials", `${result.rows.length} on ${many(result.workers, "worker")} in ${fixed(result.wall_time_s, 0)} s`],
    ["Each seed varies", scenario.randomized.join("; ")],
    ["What goes wrong", scenario.disturbances.join("; ")],
    ["15 s check", awp === null ? "" : awpText(awp)],
  ];
  return facts.filter(([, what]) => what);
}

/** How a benchmark's controllers rank under each voltage cap (`cap_ranking`, a line of the
 * command's), whether that changes with the cap first, then a line for each cap. */
export function capLines(ranking: string): string[] {
  const found = /^(Ranking \w+ by success, mean final error and mean time\.) (.*)$/s.exec(ranking);
  return found ? [found[1], ...found[2].split(/ \| (?=none: |rated: )/)] : [ranking];
}

export function awpText(on: boolean): string {
  return on ? "on: each trial is watched to 15 s, and checked there" : "off";
}

/** A controller's settings as its trials ran with them (bench.json's), defaults included. */
export function controllerFacts(settings: Record<string, unknown>): { name: string; text: string } {
  const said = (values: unknown) => optionsText(Object.fromEntries(Object.entries(values ?? {}).map(([key, value]) => [key, typeof value === "number" ? Number(value.toPrecision(5)) : value])));
  const parts = [said(settings.options)];
  const limits = said(settings.default_limits);
  if (limits) parts.push(`limits: ${limits}`);
  return { name: `${settings.name} (${[settings.kind, settings.project].filter(Boolean).join(", ")})`, text: parts.filter(Boolean).join("; ") || "no options" };
}

/** Each metric a benchmark has, a row: its name, and for each combination what its trials came
 * to (null where none has a number). */
export function metricRows(result: BenchResult): { label: string; cells: ({ text: string; more: string } | null)[] }[] {
  return result.metrics
    .map(({ key, label }) => {
      const say = key === "sat_share" ? sharePercent : (value: number) => fixed(value, 2);
      const cells = result.combos.map((c) => {
        const stats = summaryOf(result, c)?.stats[key];
        return stats ? { text: `${say(stats.mean)} / ${say(stats.p95)}`, more: `median ${say(stats.median)}, most ${say(stats.max)}` } : null;
      });
      return { label: label[0].toUpperCase() + label.slice(1), cells };
    })
    .filter((row) => row.cells.some(Boolean));
}

/** The summary entry of a combination. */
export function summaryOf(result: BenchResult, c: Combination): BenchSummary | undefined {
  return result.summary.find((s) => s.localizer === c.localizer && s.controller === c.controller);
}

/** Beside a combination's success: how many of its trials the time limit cut off, in how many
 * the controller gave up by its own account, and how many stopped with an error ("" when none of
 * it happened). */
export function cutShort(s: BenchSummary | undefined): string {
  const parts = [s?.timeouts ? `${s.timeouts} timed out` : "", s?.gave_up ? `${s.gave_up} gave up` : "", s?.crashed ? `${s.crashed} crashed` : ""].filter(Boolean);
  return parts.length ? ` (${parts.join(", ")})` : "";
}

/** The trials that stopped with an error, as vexsim bench's notes say them: a line for each
 * combination and kind of error (the same but for its numbers), with how many, which ones, and
 * why (the first one's first line). */
export function crashNotes(rows: BenchResult["rows"]): string[] {
  const found = new Map<string, { combo: string; why: string; which: string[] }>();
  const trials = new Map<string, number>();
  for (const row of rows) {
    const combo = comboLabel({ localizer: String(row.localizer), controller: String(row.controller) });
    trials.set(combo, (trials.get(combo) ?? 0) + 1);
    if (!row.error) continue;
    const why = String(row.error).split("\n")[0];
    const kind = why.replace(/(line )?[-+]?\d[\d.]*/g, (number, line) => (line ? number : "#"));
    const key = JSON.stringify([combo, kind]);
    const crash = found.get(key) ?? { combo, why, which: [] };
    crash.which.push(trialName(row));
    found.set(key, crash);
  }
  return [...found.values()].map(({ combo, why, which }) => {
    const some = which.slice(0, 5).join(", ") + (which.length > 5 ? ` and ${which.length - 5} more` : "");
    return `Stopped with an error: ${combo} in ${which.length} of ${trials.get(combo)} trials (${some}): ${why}`;
  });
}

/** Which of its combination's trials a row is: its seed, or in a grid its robot's and run's. */
export function trialName(row: Record<string, unknown> | undefined): string {
  if (!row) return "";
  return typeof row.robot_seed === "number" ? `robot ${row.robot_seed} run ${row.run_seed}` : `seed ${row.seed}`;
}

/** What stands out in how a benchmark's trials ended, a line for each kind, as vexsim bench's
 * notes say it: the combinations whose controller reported done while the robot still moved,
 * whose estimate lost the robot, or that left it touching a wall; and, where the robot code
 * reports its motions (FBLib does), its own words for how they ended. */
export function endingNotes(summary: BenchSummary[]): string[] {
  const notes: string[] = [];
  for (const [key, what] of [
    ["moving", "Reported done while the robot still moved (over 2 in/s or 10°/s)"],
    ["lost", "The estimate was over 6 in off at some point"],
    ["touching", "Ended touching a wall"],
    ["toggle_contact", "Contacted a toggle"],
    ["loader_contact", "Contacted a loader"],
    ["line_crossed", "Crossed the autonomous line"],
  ] as const) {
    const found = summary.filter((e) => (e[key] ?? 0) > 0).map((e) => `${comboLabel(e)} in ${e[key]} of ${e.trials}`);
    if (found.length) notes.push(`${what}: ${found.join("; ")} trials`);
  }
  for (const e of summary) {
    if (e.awp_checked) notes.push(comboLabel(e) + " cleared the perimeter at 15 s in " + e.awp_perimeter_clear + " of " + e.awp_checked + " trials");
  }
  const said = summary
    .filter((e) => Object.keys(e.reported ?? {}).length > 0)
    .map((e) => `${comboLabel(e)}: ${Object.entries(e.reported ?? {}).map(([word, count]) => `${word} ${count}`).join(", ")}`);
  if (said.length) notes.push(`How each controller says its motion ended: ${said.join("; ")}`);
  return notes;
}

// --- two benchmarks compared (vexsim bench compare) ---------------------------------------

/** How the Compare panel names a benchmark it can pick: a result the app keeps, or a folder of
 * the workspace's that holds one. */
export function sourceKey(source: BenchSource): string {
  return source.folder ? `folder:${source.folder}` : `result:${source.result ?? ""}`;
}

export function sourceOf(key: string): BenchSource | null {
  if (key.startsWith("result:") && key.length > 7) return { result: key.slice(7) };
  if (key.startsWith("folder:") && key.length > 7) return { folder: key.slice(7) };
  return null;
}

/** The key of a benchmark the page shows. */
export function resultKey(result: BenchResult): string {
  return result.folder ? sourceKey({ folder: result.folder }) : sourceKey({ result: result.about.id });
}

/** A combination as vexsim bench compare names it (--a, --b). */
export function comboName(c: Combination): string {
  return `${c.localizer} / ${c.controller}`;
}

export const SAME = ""; // B: the same benchmark as A, two of its combinations

export interface CompareForm {
  a: string; // a benchmark's key
  aCombo: string; // its combination's name; "": each one B shares
  b: string; // SAME, or another benchmark's key
  bCombo: string;
  tradesTime: boolean;
}

/** What a compare form asks the server for, or why it can't ask yet. `combos`: a benchmark's
 * combinations, by its key, once the page has read it. As the command: B left the same as A
 * compares two of A's combinations, both picked; two benchmarks with neither picked compare
 * each combination the two share. */
export function compareRequest(form: CompareForm, combos: (key: string) => Combination[] | undefined): { request: BenchCompareRequest } | { why: string } {
  const a = sourceOf(form.a);
  if (!a) return { why: "Pick a benchmark to compare." };
  const base = { a, trades_time: form.tradesTime };
  if (form.b === SAME || form.b === form.a) {
    if (!form.aCombo || !form.bCombo) return { why: "Pick two of its combinations to compare." };
    if (form.aCombo === form.bCombo) return { why: "Pick two different combinations." };
    return { request: { ...base, b: null, a_combination: form.aCombo, b_combination: form.bCombo } };
  }
  const b = sourceOf(form.b);
  if (!b) return { why: "Pick B." };
  const [mine, theirs] = [combos(form.a), combos(form.b)];
  if (!form.aCombo && !form.bCombo) {
    if (mine && theirs && !mine.some((c) => theirs.some((t) => comboName(t) === comboName(c)))) {
      return { why: "These two share no combination: pick one of each." };
    }
  } else if (!form.aCombo && mine && mine.length !== 1) {
    return { why: "Pick A's combination too (or neither, for each one the two share)." };
  } else if (!form.bCombo && theirs && theirs.length !== 1) {
    return { why: "Pick B's combination too (or neither, for each one the two share)." };
  }
  return { request: { ...base, b, a_combination: form.aCombo || null, b_combination: form.bCombo || null } };
}

/** A difference, signed, as the command prints it (a small loss is -0.00). */
export function signed(value: number | null | undefined): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return "—";
  return `${value < 0 ? "" : "+"}${value.toFixed(2)}`;
}

/** A p-value to two significant figures, as the command prints it (Python's .2g). */
export function pText(p: number | null | undefined): string {
  if (p === null || p === undefined || !Number.isFinite(p)) return "—";
  const rounded = Number(p.toPrecision(2));
  if (rounded !== 0 && Math.floor(Math.log10(Math.abs(rounded))) < -4) {
    const [digits, exponent] = rounded.toExponential(1).split("e");
    const power = Number(exponent);
    return `${digits.replace(/\.0$/, "")}e${power < 0 ? "-" : "+"}${String(Math.abs(power)).padStart(2, "0")}`;
  }
  return String(rounded);
}

/** A metric as it's read: a share of the run in percent, as the command prints it, since in two
 * decimals most of one's changes are 0.00. */
export function readable(m: ComparedMetric): ComparedMetric {
  if (m.metric !== "sat_share") return m;
  const by = (value: number | null) => (value === null ? null : value * 100);
  return {
    ...m,
    label: "drive samples saturated",
    unit: "%",
    mean_a: by(m.mean_a),
    mean_b: by(m.mean_b),
    diff: by(m.diff),
    low: by(m.low),
    high: by(m.high),
    p95_a: by(m.p95_a),
    p95_b: by(m.p95_b),
    p95_change: by(m.p95_change),
  };
}

/** A metric's name, with its unit. */
export function metricName(m: ComparedMetric): string {
  return m.unit ? `${m.label} (${m.unit})` : m.label;
}

/** The pairs' mean difference with its 95% interval. */
export function intervalText(m: ComparedMetric): string {
  return `${signed(m.diff)} [${signed(m.low)}, ${signed(m.high)}]`;
}

/** The 95th percentile's change. */
export function p95Text(m: ComparedMetric): string {
  return `${fixed(m.p95_a, 2)} to ${fixed(m.p95_b, 2)} (${signed(m.p95_change)})`;
}

/** Success, B against A, as the command says it. */
export function successText(s: ComparedSuccess): string {
  const [aLow, aHigh] = s.interval_a;
  const [bLow, bHigh] = s.interval_b;
  return (
    `A ${percent(s.rate_a)} [${percent(aLow)}, ${percent(aHigh)}], B ${percent(s.rate_b)} [${percent(bLow)}, ${percent(bHigh)}] (Wilson 95%); ` +
    `${s.gained} gained, ${s.lost} lost, McNemar p = ${pText(s.mcnemar_p)}`
  );
}

/** What else the two ran under that isn't the same (the robot, its rules, the noise), and what an
 * older benchmark doesn't record, a line each, as the command's notes say it. */
export function differenceNotes(c: BenchComparison): string[] {
  const notes = c.differs.map((d) => `The two differ in ${d.what}: A ${d.a}, B ${d.b}.`);
  if (c.unrecorded.length) notes.push(`Not recorded, so not checked: ${c.unrecorded.join(", ")}.`);
  return notes;
}

// what every benchmark says it assumed; one that doesn't is from before it was recorded
const ALWAYS_ASSUMED = ["motor.zero_voltage", "motor.hold_target", "motor.voltage_cap"];

/** Whether the two sides assumed differently of what nobody has measured (bench.json), as far as
 * both say. */
export function assumedDifferently(c: BenchComparison): boolean {
  const [a, b] = [c.assumes.a, c.assumes.b];
  if (!Object.keys(a).length || !Object.keys(b).length) return false;
  const unknown = ALWAYS_ASSUMED.filter((key) => !(key in a && key in b));
  const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
  return [...keys].some((key) => a[key] !== b[key] && !unknown.includes(key));
}

/** The seeds compared, and those only one side has (left out); a grid's trials, by robot and run. */
export function seedsText(c: BenchComparison): string {
  const left = c.only_a.length + c.only_b.length;
  const what = c.grid ? `trials paired, ${c.grid.robots} robots × ${c.grid.runs} runs` : "seeds paired";
  return `${c.seeds.length} ${what}${left ? ` (${left} that only one side has, left out)` : ""}`;
}

/** The trials that ended early on each side: cut off or given up, and stopped with an error. */
export function endedEarlyText(c: BenchComparison): string {
  const crashes = c.crashes.a || c.crashes.b ? ` Stopped with an error: A ${c.crashes.a}, B ${c.crashes.b}.` : "";
  return `Cut off, or gave up: A ${c.timeouts.a}, B ${c.timeouts.b}.${crashes}`;
}

/** The comparisons as vexsim bench compare --json writes them. */
export function comparisonsJson(comparisons: BenchComparison[]): string {
  return `${JSON.stringify(comparisons, null, 2)}\n`;
}

/** What's picked of a scenario's localizers (or controllers) when it's read again (it, or its
 * robot, was changed): those picked before that it still has, and any it didn't have before,
 * as all of a scenario's are when it's first read. */
export function stillPicked(picked: readonly string[], before: readonly string[], now: readonly string[]): string[] {
  return now.filter((name) => picked.includes(name) || !before.includes(name));
}
