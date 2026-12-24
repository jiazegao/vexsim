// What the Bench page shows of a benchmark's result: a row per localizer and controller
// combination, the distribution of each metric across the seeds, and how the trials ended;
// and two benchmarks compared, as vexsim bench compare compares them.

import type { ChartData } from "./analysis";
import { ecdf } from "./charts";
import { MAX_SERIES } from "./plots";
import { fixed } from "./pose";
import type { BenchCompareRequest, BenchComparison, BenchResult, BenchSource, BenchSummary, Combination, ComparedMetric, ComparedSuccess, Stats } from "./protocol";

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

/** For each metric, the share of trials at or below each value, a line per combination
 * (the first MAX_SERIES of them): how often a combination does at least this well. */
export function ecdfCharts(result: BenchResult): ChartData[] {
  const combos = result.combos.slice(0, MAX_SERIES);
  const charts: ChartData[] = [];
  const final = finalError(result);
  for (const metric of ECDF_METRICS.map((m) => (m === POSITION ? final : m))) {
    const values = combos.map((c) =>
      result.rows.filter((r) => r.localizer === c.localizer && r.controller === c.controller).map((r) => r[metric.key] as number | null),
    );
    if (values.every((v) => v.every((x) => x === null || x === undefined))) continue;
    const { x, ys } = ecdf(values);
    const tolerance = result.scenario.tolerance_in;
    charts.push({
      id: metric.key,
      title: metric.title,
      unit: "share of trials",
      digits: 2,
      x,
      series: combos.map((c, i) => ({ label: comboLabel(c), values: ys[i], slot: i + 1 })),
      refs: metric.key === "final_error_in" && tolerance ? [{ axis: "x", value: tolerance, label: `tolerance ${tolerance} in` }] : undefined,
    });
  }
  return charts;
}

export function xUnitOf(chart: ChartData): string {
  return [...ECDF_METRICS, HEADING].find((m) => m.key === chart.id)?.unit ?? "";
}

/** A metric's mean and 95th percentile, as the table shows them. */
export function meanP95(stats: Stats | null | undefined, digits = 2): string {
  return stats ? `${fixed(stats.mean, digits)} / ${fixed(stats.p95, digits)}` : "—";
}

export function percent(share: number | null | undefined): string {
  return share === null || share === undefined || !Number.isFinite(share) ? "—" : `${Math.round(share * 100)}%`;
}

/** A controller's options, as its scenario gives them: "angular_kp = 120, angular_kd = 8". */
export function optionsText(options: Record<string, unknown> | undefined): string {
  return Object.entries(options ?? {})
    .map(([key, value]) => `${key} = ${typeof value === "object" && value !== null ? JSON.stringify(value) : String(value)}`)
    .join(", ");
}

/** The summary entry of a combination. */
export function summaryOf(result: BenchResult, c: Combination): BenchSummary | undefined {
  return result.summary.find((s) => s.localizer === c.localizer && s.controller === c.controller);
}

/** Beside a combination's success: how many of its trials the time limit cut off, and in how many
 * the controller gave up by its own account ("" when neither happened). */
export function cutShort(s: BenchSummary | undefined): string {
  const parts = [s?.timeouts ? `${s.timeouts} timed out` : "", s?.gave_up ? `${s.gave_up} gave up` : ""].filter(Boolean);
  return parts.length ? ` (${parts.join(", ")})` : "";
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

/** Whether the two sides assumed differently of what nobody has measured (bench.json). */
export function assumedDifferently(c: BenchComparison): boolean {
  const [a, b] = [c.assumes.a, c.assumes.b];
  const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
  return [...keys].some((key) => a[key] !== b[key]);
}

/** The seeds compared, and those only one side has (left out). */
export function seedsText(c: BenchComparison): string {
  const left = c.only_a.length + c.only_b.length;
  return `${c.seeds.length} seeds paired${left ? ` (${left} that only one side has, left out)` : ""}`;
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
