// The Calibrate page's hardware tests (vexsim calibration hardware, T1 to T10): what each is in
// words, what a value it found says, and the taped survey's form: read, filled in, checked.

import type { HardwareReport, HardwareValue, TapeLog, TapeSpot, TapeSurvey } from "./protocol";

/** The tests by number (docs/hardware.md): what each is of, and what it settles. */
export const HARDWARE_TESTS: Record<string, { title: string; settles: string }> = {
  T1: { title: "What 0 V does", settles: "What move_voltage(0) does in each brake mode, and where HOLD holds: from the Stop comparison" },
  T2: { title: "The battery", settles: "How far its voltage drops under load: from a free spin and a straight run on a full battery, and again on a low one" },
  T3: { title: "How motors heat", settles: "How fast a drive motor warms: from the Heat log" },
  T4: { title: "The motors' delay", settles: "How long after a command a motor acts: from Latency" },
  T5: { title: "The speed limit", settles: "Whether 12 V drives a motor past its rated speed: from the free spin" },
  T6: { title: "The 5.5 W motors", settles: "Their free speed and stall current: from the free spin" },
  T7: { title: "The IMU's scale", settles: "How far off it reads, turning each way: from the ten turns by hand" },
  T8: { title: "The distance sensors", settles: "Whether each reads long or short, and how late: from the Distance sweeps" },
  T9: { title: "The brain's speed", settles: "How much slower than this computer it runs your code: from CPU, a CPU profile and a log of your program" },
  T10: { title: "The taped field", settles: "The field's size, and each distance sensor's scale and offset: from the Tape survey" },
};

const PARAMETERS: Record<string, { label: string; unit?: string }> = {
  "motor.zero_voltage": { label: "Told 0 V, a motor" },
  "motor.hold_target": { label: "HOLD holds it" },
  "battery.internal_resistance_ohm": { label: "Battery's internal resistance", unit: "Ω" },
  "thermal.winding_heat_capacity_j_per_k": { label: "Winding's heat capacity", unit: "J/K" },
  "thermal.housing_heat_capacity_j_per_k": { label: "Housing's heat capacity", unit: "J/K" },
  "thermal.winding_to_housing_k_per_w": { label: "Thermal resistance, winding to housing", unit: "K/W" },
  "thermal.housing_to_ambient_k_per_w": { label: "Thermal resistance, housing to the air", unit: "K/W" },
  "motor.command_latency_ms": { label: "A motor acts on a command after", unit: "ms" },
  "motor.voltage_cap": { label: "At 12 V a motor runs at up to" },
  "motor_5_5w.natural_stall_current_a": { label: "Stall current, not limited", unit: "A" },
  "motor_5_5w.natural_free_rpm": { label: "Free speed, not limited", unit: "rpm" },
};

const WORDS: Record<string, Record<string, string>> = {
  "motor.zero_voltage": {
    brake_mode: "stops as its brake mode says",
    no_hold: "stops as its brake mode says, but HOLD only brakes",
    short: "brakes, whatever its brake mode",
    coast: "coasts, whatever its brake mode",
  },
  "motor.hold_target": { command: "where it was when told to stop", rest: "where it comes to rest" },
};

const SENSOR: Record<string, string> = {
  scale_error: "Turning, port {} reads",
  scale_error_cw: "Turning clockwise, port {} reads",
  scale_error_ccw: "Turning counterclockwise, port {} reads",
  scale: "Port {} reads",
  offset_in: "At any distance, port {} reads",
  latency_ms: "Port {}'s readings are late by",
};

function number(value: number, digits = 4): string {
  return String(+value.toPrecision(digits));
}

/** A share off the truth, in words: "0.90% long". */
export function share(value: number, more = "long", less = "short"): string {
  const percent = Math.abs(value) * 100;
  if (percent < 0.005) return "true";
  return `${percent.toFixed(2)}% ${value > 0 ? more : less}`;
}

/** An offset in inches, in words: "0.30 in long". */
export function offset(value: number): string {
  if (Math.abs(value) < 0.005) return "true";
  return `${Math.abs(value).toFixed(2)} in ${value > 0 ? "long" : "short"}`;
}

/** What a value is, in words. */
export function valueLabel(value: Pick<HardwareValue, "key" | "port">): string {
  if (value.port !== null && SENSOR[value.key]) return SENSOR[value.key].replace("{}", String(value.port));
  return PARAMETERS[value.key]?.label ?? value.key;
}

/** A value of one, in words, its unit with it; "not set" for one the config leaves out. */
export function valueText(key: string, value: number | string | null | undefined): string {
  if (value === null || value === undefined) return "not set";
  if (typeof value === "string") return WORDS[key]?.[value] ?? value;
  if (key === "motor.voltage_cap") return value === 0 ? "any speed it can" : value === 1 ? "its rated speed" : `${number(value * 100, 3)}% of its rated speed`;
  if (key.startsWith("scale_error")) return share(value, "more than it turned", "less than it turned");
  if (key === "scale") return share(value);
  if (key === "offset_in") return offset(value);
  if (key === "latency_ms") return `${number(value, 3)} ms`;
  const unit = PARAMETERS[key]?.unit;
  return unit ? `${number(value)} ${unit}` : number(value);
}

/** Names in a row, as a sentence has them: "T2, T3 and T9". */
export function listed(names: readonly string[]): string {
  return names.length < 2 ? names.join("") : `${names.slice(0, -1).join(", ")} and ${names.at(-1)}`;
}

/** What a fit leaves open: the tests that found nothing, and what's missing from those that did. */
export function stillOpen(report: HardwareReport): string[] {
  const open = report.tests.filter((t) => !t.found).map((t) => t.test);
  const ports = report.survey?.missing_ports ?? [];
  if (ports.length) open.push(`T10's distance ${ports.length === 1 ? "sensor on port" : "sensors on ports"} ${listed(ports.map(String))}`);
  if (report.brain && report.brain.ratio === null) open.push("T9's check against your program's own timing");
  return open;
}

// --- the taped survey's form ----------------------------------------------------------------

/** A place as it's typed. */
export interface SpotDraft {
  x: string;
  y: string;
  heading: string;
  holdOut: boolean;
}

/** The survey as it's typed: each way's three spans, and each log's place. */
export interface SurveyDraft {
  x: string[];
  y: string[];
  spots: Record<string, SpotDraft>;
}

export const NO_SPOT: SpotDraft = { x: "", y: "", heading: "", holdOut: false };

const typed = (value: number | null) => (value === null ? "" : String(value));

/** A saved survey, to change in the form (null: none yet, an empty one). */
export function draftOf(survey: TapeSurvey | null): SurveyDraft {
  const spots: Record<string, SpotDraft> = {};
  for (const s of survey?.spots ?? []) spots[s.log] = { x: typed(s.x), y: typed(s.y), heading: typed(s.heading), holdOut: s.hold_out ?? false };
  return { x: (survey?.x_in ?? [null, null, null]).map(typed), y: (survey?.y_in ?? [null, null, null]).map(typed), spots };
}

/** The form's rows: every Tape survey log of the session, then what the survey names that isn't
 * one of those (`log` null): `unused`, a log left out of the session's fits, and its place with
 * it; or a file that's gone. */
export function surveyRows(draft: SurveyDraft, logs: readonly TapeLog[], unused: readonly string[] = []): { file: string; log: TapeLog | null; unused: boolean; spot: SpotDraft }[] {
  const known = new Set(logs.map((l) => l.file));
  return [
    ...logs.map((log) => ({ file: log.file, log, unused: false, spot: draft.spots[log.file] ?? NO_SPOT })),
    ...Object.keys(draft.spots)
      .filter((file) => !known.has(file))
      .map((file) => ({ file, log: null, unused: unused.includes(file), spot: draft.spots[file] })),
  ];
}

const blank = (spot: SpotDraft) => ![spot.x, spot.y, spot.heading].some((v) => v.trim());
const numberOf = (text: string) => (text.trim() && Number.isFinite(Number(text)) ? Number(text) : null);

/** The survey a form says, or what it still needs. A log with nothing typed isn't in it. */
export function surveyOf(draft: SurveyDraft): { survey: TapeSurvey } | { problem: string } {
  for (const [way, spans] of [
    ["x", draft.x],
    ["y", draft.y],
  ] as const) {
    if (!spans.every((v) => (numberOf(v) ?? 0) > 0)) return { problem: `The field along ${way}: give its three spans, in inches` };
  }
  const x_in = draft.x.map(Number);
  const y_in = draft.y.map(Number);
  const middle = (spans: number[]) => [...spans].sort((a, b) => a - b)[1];
  const spots: TapeSpot[] = [];
  for (const [log, spot] of Object.entries(draft.spots)) {
    if (blank(spot)) continue;
    const [x, y, heading] = [spot.x, spot.y, spot.heading].map(numberOf);
    if (x === null || y === null || heading === null) return { problem: `${log}: give its x, its y and its heading, or leave all three empty` };
    if (Math.abs(x) >= middle(x_in) / 2 || Math.abs(y) >= middle(y_in) / 2) return { problem: `${log}: ${x}, ${y} is outside the field (inches from its center)` };
    spots.push({ log, x, y, heading, hold_out: spot.holdOut });
  }
  return { survey: { x_in, y_in, spots } };
}

/** Whether two forms say the same, however it's typed (62 and 62.0). */
export function sameDraft(a: SurveyDraft, b: SurveyDraft): boolean {
  const said = (text: string) => numberOf(text) ?? text.trim();
  const plain = (draft: SurveyDraft) =>
    JSON.stringify([
      draft.x.map(said),
      draft.y.map(said),
      Object.entries(draft.spots)
        .filter(([, spot]) => !blank(spot))
        .map(([log, s]) => [log, said(s.x), said(s.y), said(s.heading), s.holdOut])
        .sort((p, q) => (String(p[0]) < String(q[0]) ? -1 : 1)),
    ]);
  return plain(a) === plain(b);
}
