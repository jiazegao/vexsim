// What the Analyze page draws from its jobs' results: motor curves, drift paths, the
// odometry baselines against the truth, and what MCL logs say of the sensors and the filter.

import type { Values } from "./charts";
import { join } from "./charts";
import type { LineSeries, RefLine } from "./components/LineChart";
import type { PathSeries } from "./components/PathChart";
import type { Drift, MclStart, MclStats, MotorCurves, Odometry, WorkspaceItem } from "./protocol";
import { isRunFile, RUNS_DIR } from "./runfiles";

export interface ChartData {
  id: string;
  title: string;
  unit: string;
  digits: number;
  x: number[];
  series: LineSeries[];
  refs?: RefLine[];
}

/** Torque, current and output power against speed: a chart each, a series per command. */
export function motorCharts(result: MotorCurves): ChartData[] {
  const quantity = (key: "torque_nm" | "current_a" | "power_w") => {
    const joined = join(result.curves.map((c) => ({ x: c.speed_rpm, y: c[key] })));
    return { x: joined.x, series: result.curves.map((c, i): LineSeries => ({ label: c.label, values: joined.ys[i], slot: i + 1 })) };
  };
  const torque = quantity("torque_nm");
  const current = quantity("current_a");
  const power = quantity("power_w");
  return [
    { id: "torque", title: "Torque", unit: "N·m", digits: 3, ...torque },
    {
      id: "current",
      title: "Current",
      unit: "A",
      digits: 2,
      ...current,
      refs: [{ axis: "y", value: result.current_limit_a, label: `current limit ${result.current_limit_a} A` }],
    },
    { id: "power", title: "Output power", unit: "W", digits: 1, ...power },
  ];
}

/** Each roller friction's true path (solid) and what drive-encoder odometry believes
 * (dashed), in the same color. */
export function driftPaths(result: Drift): PathSeries[] {
  return result.runs.flatMap((run, i): PathSeries[] => [
    { label: `roller friction ${run.lateral_mu}`, points: run.true, slot: i + 1, end: true },
    { label: `odometry, roller friction ${run.lateral_mu}`, points: run.odometry, slot: i + 1, dash: [6, 4], end: true, key: false },
  ]);
}

/** The true path (in ink) and each localizer's estimate. */
export function odometryPaths(result: Odometry): PathSeries[] {
  return [
    { label: "true path", points: result.truth.map(([x, y]) => [x, y] as const), slot: null, width: 2.5, end: true },
    ...result.estimates.map((e, i): PathSeries => ({ label: e.name, points: e.path.map(([x, y]) => [x, y] as const), slot: i + 1, end: true })),
  ];
}

/** Each localizer's position and heading error over time. */
export function odometryCharts(result: Odometry): ChartData[] {
  const series = (key: "position_error_in" | "heading_error_deg") => result.estimates.map((e, i): LineSeries => ({ label: e.name, values: e[key] as Values, slot: i + 1 }));
  return [
    { id: "position-error", title: "Position error", unit: "in", digits: 2, x: result.time_s, series: series("position_error_in") },
    { id: "heading-error", title: "Heading error", unit: "°", digits: 2, x: result.time_s, series: series("heading_error_deg") },
  ];
}

/** Whether a robot item has a differential drivetrain (drift runs need one). */
export function isDifferential(item: WorkspaceItem): boolean {
  return item.detail.startsWith("differential");
}

/** Up to three roller frictions, from text like "0.4, 0.2, 0.1"; null if it isn't. */
export function parseFrictions(text: string): number[] | null {
  const parts = text
    .split(/[,\s]+/)
    .map((p) => p.trim())
    .filter(Boolean);
  if (parts.length === 0 || parts.length > 3) return null;
  const values = parts.map(Number);
  return values.every((v) => Number.isFinite(v) && v > 0 && v <= 2) ? values : null;
}

// --- what the commands write: their CSVs and their pictures' titles ----------------------------

/** A number as Python's f"{value:.Nf}" writes it (the commands' CSVs), from one the job already
 * rounded to that many digits: the same digits, and -0 as "-0.00". */
export function pyFixed(value: number, digits: number): string {
  return Object.is(value, -0) ? `-${(0).toFixed(digits)}` : value.toFixed(digits);
}

/** A float as Python's str() writes it (csv.writer does): "0.4", "1.0", "1e-05". */
export function pyFloat(value: number): string {
  if (Number.isNaN(value)) return "nan";
  if (!Number.isFinite(value)) return value > 0 ? "inf" : "-inf";
  if (value === 0) return Object.is(value, -0) ? "-0.0" : "0.0";
  const [digits, exponent] = value.toExponential().split("e"); // the fewest digits that read back
  const power = Number(exponent);
  if (power < -4 || power >= 16) return `${digits}e${power < 0 ? "-" : "+"}${String(Math.abs(power)).padStart(2, "0")}`;
  const text = String(value);
  return text.includes(".") ? text : `${text}.0`;
}

/** A number as Python's f"{value:g}" writes it, for the values titles have (fractions,
 * seconds, volts): six digits at most, no trailing zeros. */
export function pyG(value: number): string {
  return String(Number(value.toPrecision(6)));
}

/** Rows as Python's csv module writes them: a field quoted where it has a comma, a quote or a
 * line break; a line each, "\n" after each. */
export function csvText(rows: readonly (readonly string[])[]): string {
  const field = (value: string) => (/[",\r\n]/.test(value) ? `"${value.replaceAll('"', '""')}"` : value);
  return rows.map((row) => `${row.map(field).join(",")}\n`).join("");
}

/** `vexsim motor-curves --csv`: each command's samples, from stalled to free running. */
export function motorCsv(result: MotorCurves): string {
  const rows = result.curves.flatMap((c) =>
    c.speed_rpm.map((speed, k) => [c.command, pyFixed(speed, 2), pyFixed(c.torque_nm[k], 4), pyFixed(c.current_a[k], 4), pyFixed(c.power_w[k], 3)]),
  );
  return csvText([["command", "speed_rpm", "torque_nm", "current_a", "power_out_w"], ...rows]);
}

/** `vexsim drift --csv`: each roller friction's path, a sample every 10 ms, true and as
 * odometry has it. */
export function driftCsv(result: Drift): string {
  const rows = result.runs.flatMap((run) =>
    run.true.map(([x, y], k) => {
      const [ox, oy] = run.odometry[k];
      return [pyFloat(run.lateral_mu), String(k), pyFixed(x, 2), pyFixed(y, 2), pyFixed(ox, 2), pyFixed(oy, 2)];
    }),
  );
  return csvText([["lateral_mu", "sample", "true_x_in", "true_y_in", "odom_x_in", "odom_y_in"], ...rows]);
}

/** `vexsim odometry --csv`: at each sample, the truth and each localizer's estimate. */
export function odometryCsv(result: Odometry): string {
  const sources: [string, readonly (readonly number[])[]][] = [["truth", result.truth], ...result.estimates.map((e): [string, number[][]] => [e.name, e.path])];
  const rows = result.time_s.flatMap((t, k) => sources.map(([name, path]) => [pyFixed(t, 3), name, ...path[k].slice(0, 3).map((v) => pyFixed(v, 3))]));
  return csvText([["time_s", "source", "x_in", "y_in", "heading_deg"], ...rows]);
}

/** The title `vexsim motor-curves --out` gives its picture. */
export function motorTitle(result: MotorCurves): string {
  const motor = result.cartridge === "5.5w" ? "V5 5.5W motor" : `V5 11W motor, ${result.cartridge} cartridge`;
  return `${motor}, ${pyG(result.supply_voltage)} V supply (simulated dynamometer)`;
}

/** The title `vexsim drift --out` gives its picture. */
export function driftTitle(result: Drift): string {
  return `Arc at left ${pyG(result.left)} / right ${pyG(result.right)} of rated speed for ${pyG(result.seconds)} s: solid = true path, dashed = odometry`;
}

/** The title `vexsim odometry --out` gives its picture. */
export function odometryTitle(result: Odometry): string {
  return `Odometry baselines: ${result.script} drive, ${result.noise ?? "configured"} sensor noise, seed ${result.seed}`;
}

/** A file's name for an analysis's CSV or picture: its words joined, nothing a file name can't
 * have. */
export function analysisFile(parts: readonly (string | number)[], extension: string): string {
  const stem = parts
    .map((part) => String(part).replace(/\.(ya?ml)$/i, ""))
    .join("-")
    .replace(/[^A-Za-z0-9._-]+/g, "_");
  return `${stem}.${extension}`;
}

// --- MCL logs: `vexsim mcl-stats` -------------------------------------------------------------

/** What a number the logs don't have shows as, as `vexsim mcl-stats` prints it. */
export const NOT_IN_LOGS = "-";

/** A number as the command prints it, or "-" where the logs don't have it. */
export function shown(value: number | null | undefined): string {
  return value === null || value === undefined ? NOT_IN_LOGS : String(value);
}

/** A row of the sensors' or the filter's table: the number's name in the command's JSON, what
 * it is in words, and its value as the command prints it. */
export interface StatRow {
  key: string;
  label: string;
  value: string;
}

const SENSOR_ROWS: [keyof MclStats["pooled"]["sensor"], string][] = [
  ["nothing_pct", "Read nothing (%)"],
  ["nothing_confidence_0_pct", "Nothing, with confidence 0 (%)"],
  ["nothing_size_minus1_pct", "Nothing, with size -1 (%)"],
  ["nothing_velocity_0_pct", "Nothing, with velocity 0 (%)"],
  ["close_confidence_10_pct", "20 to 200 mm, confidence 10 (%)"],
  ["close_confidence_63_pct", "20 to 200 mm, confidence 63 (%)"],
  ["in_range_size_minus1_pct", "In range, with size -1 (%)"],
  ["max_mm", "Longest reading (mm)"],
  ["beyond_2000mm_pct", "Over 2000 mm (%)"],
  ["repeats_while_moving_pct", "Repeated while the robot moved (%)"],
  ["repeats_while_changing_pct", "Repeated while the view changed (%)"],
  ["sample_period_ms", "Sample period the repeats imply (ms)"],
];

/** The sensors' numbers: what nothing reads as, confidence close up, sizes, repeats, the
 * sample period. */
export function mclSensorRows(stats: MclStats): StatRow[] {
  const sensor = stats.pooled.sensor;
  return SENSOR_ROWS.map(([key, label]) => ({ key, label, value: shown(sensor[key]) }));
}

/** The filter's numbers: readings used, used readings off the team's map, lag, jitter and
 * jumps, the particles, compute time and the loop's period. */
export function mclFilterRows(stats: MclStats): StatRow[] {
  const f = stats.pooled.filter;
  const row = (key: string, label: string, value: string): StatRow => ({ key, label, value });
  const several = (...values: (number | null)[]) => (values.every((v) => v === null) ? NOT_IN_LOGS : values.map(shown).join(", "));
  const lag = f.lag_ms.median === null ? NOT_IN_LOGS : `${f.lag_ms.median} (${f.lag_ms.windows} window${f.lag_ms.windows === 1 ? "" : "s"})`;
  return [
    row("used_per_update", "Readings used each update", shown(f.used_per_update)),
    row("used_off_map_pct", "Used readings off the map, over 3 in (%)", shown(f.used_off_map_pct)),
    row("used_wall_short_pct", "Used wall readings 3 in short (%)", shown(f.used_wall_short_pct)),
    row("used_wall_long_pct", "Used wall readings 3 in long (%)", shown(f.used_wall_long_pct)),
    row("lag_ms", "Lag behind odometry (ms)", lag),
    row("jitter_rms_in", "Jitter, RMS (in)", shown(f.jitter_rms_in)),
    row("jumps_over_1in_pct", "Jumps over 1 in (%)", shown(f.jumps_over_1in_pct)),
    row("ess_median", "Effective sample size, median", shown(f.ess_median)),
    row("particles", "Particles", shown(f.particles)),
    row("resamples_per_s", "Resamples a second", shown(f.resamples_per_s)),
    row("collapses", "Collapses", shown(f.collapses)),
    row("compute_ms", "Compute time: median, longest (ms)", several(f.compute_ms.median, f.compute_ms.max)),
    row("period_ms", "Loop period: median, 90%, longest (ms)", several(f.period_ms.median, f.period_ms.p90, f.period_ms.max)),
  ];
}

/** Section 4.7's table: readings over 200 mm by confidence, how far off the map. */
export function mclConfidenceRows(stats: MclStats): { name: string; readings: string; median: string; within1: string; within2: string; over3: string }[] {
  return Object.entries(stats.pooled.confidence).map(([name, r]) => ({
    name,
    readings: String(r.readings),
    median: shown(r.median_in),
    within1: shown(r.within_1in_pct),
    within2: shown(r.within_2in_pct),
    over3: shown(r.over_3in_pct),
  }));
}

/** How far each sensor's readings trail the tracking wheel: "24.2 ± 3.0" ms, with its runs;
 * "all" is every sensor but the left and right. */
export function mclDelayRows(stats: MclStats): { name: string; delay: string; runs: string }[] {
  return Object.entries(stats.pooled.delay).map(([name, d]) => ({
    name: name === "all" ? "all but left and right" : name,
    delay: d.ms === null ? NOT_IN_LOGS : d.error_ms === null ? String(d.ms) : `${d.ms} ± ${d.error_ms}`,
    runs: String(d.runs),
  }));
}

/** One log's used readings against the truth (`--truth`): how many are off the team's map, from
 * the poses in the log and from where the robot really was. None where it wasn't asked. */
export function mclTruthRows(stats: MclStats): StatRow[] {
  const { truth } = stats;
  if (!truth) return [];
  const percent = (value: number | null) => (value === null ? NOT_IN_LOGS : value.toFixed(2));
  return [
    { key: "off_pct", label: "Off the map from the log's poses, over 3 in (%)", value: percent(truth.off_pct) },
    { key: "truth_off_pct", label: "Off the map from where the robot really was, over 3 in (%)", value: percent(truth.truth_off_pct) },
    { key: "counted", label: "Used readings counted, a parked robot's once", value: String(truth.counted) },
  ];
}

/** The telemetry of the run whose code wrote `log`, by the name the workspace gives a run's
 * files; null for a log of the workspace's own. */
export function runTelemetry(log: string): string | null {
  const id = isRunFile(log) ? log.slice(RUNS_DIR.length).split("/")[0] : "";
  return id ? telemetryOf(id) : null;
}

/** A recorded run's telemetry, by that name. */
export const telemetryOf = (run: string) => `${RUNS_DIR}${run}/telemetry.csv.gz`;

/** What the page says of when a log's clock started: how it was found, or why it wasn't. */
export function startNote(found: MclStart): string {
  if (found.start_s === null) return `Not found: ${found.why ?? "it can't be told"}. Type it, if you know it.`;
  return `Found: ${found.start_s.toFixed(3)} s, where the pose the log has and the one the code reported in the telemetry are nearest (${(found.apart_in ?? 0).toFixed(2)} in apart, on average).`;
}

/** The line over the tables: how much was scored. */
export function mclSummary(stats: MclStats): string {
  const { logs } = stats;
  const { updates, seconds, readings } = stats.pooled;
  return `${logs} log${logs === 1 ? "" : "s"}, ${updates} updates over ${seconds} s, ${readings} readings`;
}

/** Whether a log scored is from before 11/29 (its sensor lines without confidence, size or
 * status): what those don't have shows as "-". */
export function olderFormat(stats: MclStats): boolean {
  return stats.pooled.formats.some((width) => width < 8);
}

/** The numbers as `vexsim mcl-stats --json` writes them. */
export function mclJson(stats: MclStats): string {
  return `${JSON.stringify(stats, null, 1)}\n`;
}

/** What to call the JSON file: the log's name for one log, else the command's. */
export function mclJsonName(logs: readonly string[]): string {
  const only = logs.length === 1 ? (logs[0].split("/").at(-1) ?? "") : "";
  const stem = only.replace(/\.[^.]*$/, "");
  return stem ? `${stem}-mcl-stats.json` : "mcl-stats.json";
}
