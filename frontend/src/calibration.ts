// What the Calibrate page shows of a fit: each logged channel against the simulation's
// replay of it, and how sure the fit is of each value.

import type { ChartData } from "./analysis";
import type { CalibrationResult, FitParameter } from "./protocol";

const SERIES_STYLE: Record<string, { slot: number; dash?: number[] }> = {
  "robot log": { slot: 3 },
  "simulated, before the fit": { slot: 2, dash: [6, 4] },
  simulated: { slot: 1 },
};

/** The charts of a calibration: each logged channel against the simulation's replay of it. */
export function calibrationCharts(result: CalibrationResult): ChartData[] {
  return result.panels.map((panel, i) => {
    // "left motor (port 1) velocity, rpm": the title, then its unit
    const comma = panel.title.lastIndexOf(", ");
    return {
      id: `panel-${i}`,
      title: comma > 0 ? panel.title.slice(0, comma) : panel.title,
      unit: comma > 0 ? panel.title.slice(comma + 2) : panel.unit,
      digits: 1,
      x: panel.time_s,
      series: panel.series.map((s) => ({ label: s.name, values: s.values, ...(SERIES_STYLE[s.name] ?? { slot: i + 1 }) })),
    };
  });
}

/** How sure a fit is of a value: its standard deviation, or that the log hardly says. */
export function uncertainty(spread: number): string {
  return spread < 0.5 ? `±${Math.max(0.1, +(spread * 100).toPrecision(2))}%` : "poorly determined by this log";
}

/** The parameters a fit can adjust beyond the default ones, by group (motor, wheel.omni, ...),
 * in the server's order: for the quick fit's picker. */
export function parameterGroups(others: readonly FitParameter[]): [string, FitParameter[]][] {
  const groups = new Map<string, FitParameter[]>();
  for (const parameter of others) {
    const group = parameter.name.slice(0, parameter.name.lastIndexOf("."));
    groups.set(group, [...(groups.get(group) ?? []), parameter]);
  }
  return [...groups];
}

/** What the quick fit fits: the default parameters, then those added, but those unticked
 * (`skipped`); null when that's every default one and no other (the fit's own default). */
export function fitList(defaults: readonly FitParameter[], skipped: readonly string[], added: readonly string[]): string[] | null {
  const chosen = [...defaults.map((p) => p.name), ...added].filter((name) => !skipped.includes(name));
  if (chosen.length === defaults.length && chosen.every((name, i) => name === defaults[i].name)) return null;
  return [...new Set(chosen)];
}

/** A parameter's value now, as the quick fit lists it. */
export function parameterValue(parameter: FitParameter): string {
  return `${+parameter.value.toPrecision(4)}${parameter.overridden ? ", from the config" : ""}`;
}

/** How many simulations a calibration job runs at once, as typed (`--workers`); null: vexsim's
 * own number (this computer's cores, up to 8). */
export function workersOf(text: string): number | null {
  const value = Math.floor(Number(text));
  return text.trim() && Number.isFinite(value) && value >= 1 ? Math.min(64, value) : null;
}

/** The number vexsim takes when no number is typed: this computer's cores, up to 8. */
export function defaultWorkers(cores: number | undefined = typeof navigator === "undefined" ? undefined : navigator.hardwareConcurrency): number {
  return Math.min(8, Math.max(1, cores || 1));
}

/** A fitted drive model's numbers, from the line a route's drive: section takes
 * (`drive: {kS: 1.2, kV: 0.11, kA: 0.02}`, as a fit writes it): each to write into a route.
 * Null if it doesn't read as one. */
export function driveValues(section: string): Record<string, number> | null {
  const inside = /^\s*drive:\s*\{(.*)\}\s*$/.exec(section)?.[1];
  if (inside === undefined) return null;
  const values: Record<string, number> = {};
  for (const pair of inside.split(",")) {
    const found = /^\s*(k[SVAPT]|max_velocity|max_accel|max_lateral_accel)\s*:\s*(-?[\d.]+(?:e-?\d+)?)\s*$/.exec(pair);
    if (!found || !Number.isFinite(Number(found[2]))) return null;
    values[found[1]] = Number(found[2]);
  }
  return Object.keys(values).length ? values : null;
}

/** The folder a new session gets: `today`'s, or where there's a session in that already, the
 * next number after it (calibration/2026-11-07-2). `filling`: the folder that logs are coming
 * into over USB now, as the server has it (its whole path): it's taken before its first log. */
export function newSession(today: string, taken: readonly string[], filling = ""): string {
  const at = filling.replaceAll("\\", "/");
  let path = today;
  for (let n = 2; taken.includes(path) || at === path || at.endsWith(`/${path}`); n++) path = `${today}-${n}`;
  return path;
}

/** Whether `text` names a serial port as the PROS CLI takes one (`pros terminal PORT`), as the
 * server checks it: COM5 (Windows), /dev/ttyACM0 (Linux), /dev/cu.usbmodem1101 (macOS). */
export function isSerialPort(text: string): boolean {
  return /^(COM[0-9]{1,3}|\/dev\/(tty|cu)[A-Za-z0-9._-]{1,64})$/.test(text);
}
