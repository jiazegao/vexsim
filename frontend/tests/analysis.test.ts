import { describe, expect, it } from "vitest";
import {
  analysisFile,
  csvText,
  driftCsv,
  driftTitle,
  mclConfidenceRows,
  mclDelayRows,
  mclFilterRows,
  mclJson,
  mclJsonName,
  mclSensorRows,
  mclSummary,
  mclTruthRows,
  motorCsv,
  motorTitle,
  odometryCsv,
  odometryTitle,
  olderFormat,
  pyFixed,
  pyFloat,
  pyG,
  runTelemetry,
  shown,
  startNote,
} from "../src/analysis";
import type { Drift, MclStats, MotorCurves, Odometry } from "../src/protocol";
import driftCsvText from "./fixtures/drift.csv?raw";
import driftJson from "./fixtures/drift.json?raw";
import motorCsvText from "./fixtures/motor_curves.csv?raw";
import motorJson from "./fixtures/motor_curves.json?raw";
import odometryCsvText from "./fixtures/odometry.csv?raw";
import odometryJson from "./fixtures/odometry.json?raw";

// The analyses' fixtures (tests/test_analysis_app.py writes them): each job's result as the page
// gets it, and the command's CSV for the same run.
const FIXTURES: Record<string, [string, string]> = {
  motor_curves: [motorJson, motorCsvText],
  drift: [driftJson, driftCsvText],
  odometry: [odometryJson, odometryCsvText],
};

function fixture<T>(name: string): [T, string] {
  const [json, csv] = FIXTURES[name];
  return [JSON.parse(json) as T, csv];
}

describe("an analysis's CSV and picture, as its command writes them", () => {
  it("writes numbers as Python does", () => {
    expect([pyFixed(1.5, 2), pyFixed(-0.25, 2), pyFixed(-0, 2), pyFixed(0, 3), pyFixed(2087, 0)]).toEqual(["1.50", "-0.25", "-0.00", "0.000", "2087"]);
    expect([pyFloat(0.4), pyFloat(1), pyFloat(2), pyFloat(0.0001), pyFloat(0.00001), pyFloat(1.5e-7), pyFloat(1e16), pyFloat(-0)]).toEqual([
      "0.4",
      "1.0",
      "2.0",
      "0.0001",
      "1e-05",
      "1.5e-07",
      "1e+16",
      "-0.0",
    ]);
    expect([pyG(1), pyG(0.4), pyG(12.8), pyG(-0.35), pyG(1 / 3)]).toEqual(["1", "0.4", "12.8", "-0.35", "0.333333"]);
    expect(csvText([["a", "b, c", 'say "hi"'], ["1"]])).toBe('a,"b, c","say ""hi"""\n1\n');
  });

  it("builds each command's CSV from the result the page has: every sample, to the digit", () => {
    const [motor, motorText] = fixture<MotorCurves>("motor_curves");
    expect(motorCsv(motor)).toBe(motorText);
    const [drift, driftText] = fixture<Drift>("drift");
    expect(driftCsv(drift)).toBe(driftText);
    expect(driftText).toContain(",-0.00,"); // as Python writes a hair under nothing
    const [odometry, odometryText] = fixture<Odometry>("odometry");
    expect(odometryCsv(odometry)).toBe(odometryText);
  });

  it("titles each picture as its command does, and names its files", () => {
    const [motor] = fixture<MotorCurves>("motor_curves");
    expect(motorTitle(motor)).toBe("V5 11W motor, blue cartridge, 12.8 V supply (simulated dynamometer)");
    expect(motorTitle({ ...motor, cartridge: "5.5w", supply_voltage: 12 })).toBe("V5 5.5W motor, 12 V supply (simulated dynamometer)");
    const [drift] = fixture<Drift>("drift");
    expect(driftTitle(drift)).toBe("Arc at left 1 / right 0.4 of rated speed for 0.3 s: solid = true path, dashed = odometry");
    const [odometry] = fixture<Odometry>("odometry");
    expect(odometryTitle(odometry)).toBe("Odometry baselines: aggressive drive, default (legacy) sensor noise, seed 0");
    expect(odometryTitle({ ...odometry, noise: "harsh", seed: 3 })).toBe("Odometry baselines: aggressive drive, harsh sensor noise, seed 3");
    expect(analysisFile(["drift", "full_omni_6m.yaml"], "csv")).toBe("drift-full_omni_6m.csv");
    expect(analysisFile(["motor-curves", "5.5w", "12.8V"], "png")).toBe("motor-curves-5.5w-12.8V.png");
    expect(analysisFile(["odometry", "my robot.yml", "gentle", "seed0"], "png")).toBe("odometry-my_robot-gentle-seed0.png");
  });
});

// What `vexsim mcl-stats --json` writes for two logs: one from before 11/29 (sensor lines of
// four numbers: no confidence, sizes or filter stats) and one of the team's latest format.
const STATS: MclStats = {
  logs: 2,
  pooled: {
    formats: [4, 8],
    updates: 542,
    seconds: 16.2,
    readings: 2670,
    sensor: {
      nothing_pct: 36.81,
      nothing_confidence_0_pct: 100.0,
      nothing_size_minus1_pct: 100.0,
      nothing_velocity_0_pct: null,
      close_confidence_10_pct: 100.0,
      close_confidence_63_pct: 0.0,
      in_range_size_minus1_pct: 33.33,
      max_mm: 2087.0,
      beyond_2000mm_pct: 0.52,
      repeats_while_moving_pct: 10.03,
      repeats_while_changing_pct: 9.74,
      sample_period_ms: 33.2,
    },
    filter: {
      used_per_update: 2.0,
      used_off_map_pct: 50.0,
      used_wall_short_pct: 50.0,
      used_wall_long_pct: 0.0,
      lag_ms: { median: 9.5, windows: 3 },
      jitter_rms_in: 0.281,
      jumps_over_1in_pct: 0.4,
      ess_median: 731.0,
      particles: 2048,
      resamples_per_s: 3.42,
      collapses: 1,
      compute_ms: { median: 4.0, max: 4.0 },
      period_ms: { median: 30.0, p90: 30.0, max: 35.0 },
    },
    confidence: {
      "63": { readings: 24, median_in: 0.0, within_1in_pct: 100.0, within_2in_pct: 100.0, over_3in_pct: 0.0 },
      "63 bare wall": { readings: 24, median_in: 0.0, within_1in_pct: 100.0, within_2in_pct: 100.0, over_3in_pct: 0.0 },
      "40-62": { readings: 24, median_in: -5.0, within_1in_pct: 0.0, within_2in_pct: 0.0, over_3in_pct: 100.0 },
      "20-39": { readings: 0, median_in: null, within_1in_pct: null, within_2in_pct: null, over_3in_pct: null },
      "under 20": { readings: 0, median_in: null, within_1in_pct: null, within_2in_pct: null, over_3in_pct: null },
    },
    delay: {
      "sensor 0": { ms: 30.0, error_ms: 1.5, runs: 4 },
      "sensor 1": { ms: 25.0, error_ms: null, runs: 1 },
      "sensor 2": { ms: null, error_ms: null, runs: 0 },
      all: { ms: 28.5, error_ms: 1.2, runs: 5 },
    },
  },
  each: [
    { log: "left40_simulated.1239e", updates: 502, used_per_update: null, used_off_map_pct: null, lag_ms: null },
    { log: "mcl_log1.1239e", updates: 40, used_per_update: 2.0, used_off_map_pct: 50.0, lag_ms: 0.0 },
  ],
};

describe("the MCL logs tool", () => {
  it("shows the numbers as vexsim mcl-stats prints them, a dash where the logs have none", () => {
    expect(shown(36.81)).toBe("36.81");
    expect(shown(0)).toBe("0");
    expect(shown(null)).toBe("-");
    expect(mclSummary(STATS)).toBe("2 logs, 542 updates over 16.2 s, 2670 readings");
    expect(mclSummary({ ...STATS, logs: 1 })).toMatch(/^1 log, /);
    const sensor = mclSensorRows(STATS);
    expect(sensor.map((r) => r.key)).toEqual(Object.keys(STATS.pooled.sensor)); // every one, in the command's order
    expect(sensor.find((r) => r.key === "nothing_velocity_0_pct")?.value).toBe("-");
    expect(sensor.find((r) => r.key === "max_mm")).toEqual({ key: "max_mm", label: "Longest reading (mm)", value: "2087" });
    const filter = mclFilterRows(STATS);
    expect(filter.map((r) => r.key)).toEqual(Object.keys(STATS.pooled.filter));
    const value = (key: string) => filter.find((r) => r.key === key)?.value;
    expect(value("lag_ms")).toBe("9.5 (3 windows)");
    expect(value("compute_ms")).toBe("4, 4");
    expect(value("period_ms")).toBe("30, 30, 35");
    const older = { ...STATS.pooled.filter, lag_ms: { median: null, windows: 0 }, compute_ms: { median: null, max: null } };
    const unknown = mclFilterRows({ ...STATS, pooled: { ...STATS.pooled, filter: older } });
    expect(unknown.find((r) => r.key === "lag_ms")?.value).toBe("-");
    expect(unknown.find((r) => r.key === "compute_ms")?.value).toBe("-");
  });

  it("tables section 4.7's readings by confidence and each sensor's delay", () => {
    expect(mclConfidenceRows(STATS).map((r) => [r.name, r.readings, r.median, r.over3])).toEqual([
      ["63", "24", "0", "0"],
      ["63 bare wall", "24", "0", "0"],
      ["40-62", "24", "-5", "100"],
      ["20-39", "0", "-", "-"],
      ["under 20", "0", "-", "-"],
    ]);
    expect(mclDelayRows(STATS)).toEqual([
      { name: "sensor 0", delay: "30 ± 1.5", runs: "4" },
      { name: "sensor 1", delay: "25", runs: "1" },
      { name: "sensor 2", delay: "-", runs: "0" },
      { name: "all but left and right", delay: "28.5 ± 1.2", runs: "5" },
    ]);
  });

  it("says when a log is too old to have it all, and saves the JSON the command writes", () => {
    expect(olderFormat(STATS)).toBe(true);
    expect(olderFormat({ ...STATS, pooled: { ...STATS.pooled, formats: [8] } })).toBe(false);
    const text = mclJson(STATS);
    expect(text.endsWith("}\n")).toBe(true);
    expect(text.split("\n")[1]).toBe(' "logs": 2,'); // json.dumps(..., indent=1)
    expect(JSON.parse(text)).toEqual(STATS);
    expect(mclJsonName(["examples/logs/left40_simulated.1239e"])).toBe("left40_simulated-mcl-stats.json");
    expect(mclJsonName([".vexsim/runs/20261207-101500-ab12/sd/mcl_log1.1239e"])).toBe("mcl_log1-mcl-stats.json");
    expect(mclJsonName(["a.1239e", "b.1239e"])).toBe("mcl-stats.json");
  });
});

describe("an MCL log against where its robot really was", () => {
  const run = ".vexsim/runs/20261207-101500-ab12";

  it("knows the telemetry of a run's own log, and of no other", () => {
    expect(runTelemetry(`${run}/sd/mcl_log1.1239e`)).toBe(`${run}/telemetry.csv.gz`);
    expect(runTelemetry("logs/mcl_log99.1239e")).toBeNull();
  });

  it("says how a start was found, or why it wasn't", () => {
    expect(startNote({ log: "a", truth: "b", start_s: 2.09, apart_in: 0.0832, why: null })).toBe(
      "Found: 2.090 s, where the pose the log has and the one the code reported in the telemetry are nearest (0.08 in apart, on average).",
    );
    expect(startNote({ log: "a", truth: "b", start_s: null, apart_in: null, why: "the robot moves too little in the MCL log to tell when its clock started" })).toBe(
      "Not found: the robot moves too little in the MCL log to tell when its clock started. Type it, if you know it.",
    );
  });

  it("gives the command's two numbers, where they were asked for", () => {
    const pooled = { logs: 1, pooled: {} as MclStats["pooled"], each: [] };
    expect(mclTruthRows(pooled)).toEqual([]);
    const rows = mclTruthRows({ ...pooled, truth: { start_s: 2.09, updates: 552, counted: 1036, used_per_update: 3.027, off_pct: 15.154440154440154, truth_off_pct: null } });
    expect(rows.map((row) => [row.key, row.value])).toEqual([["off_pct", "15.15"], ["truth_off_pct", "-"], ["counted", "1036"]]);
  });
});
