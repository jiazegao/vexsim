import { describe, expect, it } from "vitest";
import type { CompareForm } from "../src/bench";
import {
  assumedDifferently,
  comboName,
  compareRequest,
  comparisonsJson,
  cutShort,
  endingNotes,
  finalError,
  intervalText,
  metricName,
  optionsText,
  p95Text,
  pText,
  resultKey,
  SAME,
  seedsText,
  signed,
  sourceKey,
  sourceOf,
  successText,
} from "../src/bench";
import type { BenchComparison, BenchResult, BenchSummary, Combination, ComparedMetric } from "../src/protocol";

function entry(localizer: string, controller: string, patch: Partial<BenchSummary> = {}): BenchSummary {
  return { localizer, controller, trials: 30, success_rate: 0.5, timeouts: 0, stats: {}, ...patch };
}

describe("how a benchmark's trials ended", () => {
  it("says what stands out, a line for each kind, as vexsim bench's notes do", () => {
    const summary = [
      entry("tracking wheels + IMU", "pure pursuit", { moving: 3, lost: 1 }),
      entry("drive encoders + IMU", "pure pursuit", { moving: 30, touching: 2 }),
      entry("robot code", "turn (FBLib)", { reported: { Settled: 28, Timeout: 2 } }),
    ];
    expect(endingNotes(summary)).toEqual([
      "Reported done while the robot still moved (over 2 in/s or 10°/s): tracking wheels + IMU / pure pursuit in 3 of 30; drive encoders + IMU / pure pursuit in 30 of 30 trials",
      "The estimate was over 6 in off at some point: tracking wheels + IMU / pure pursuit in 1 of 30 trials",
      "Ended touching a wall: drive encoders + IMU / pure pursuit in 2 of 30 trials",
      "How each controller says its motion ended: turn (FBLib) (its own localization): Settled 28, Timeout 2",
    ]);
  });

  it("says nothing when nothing stands out, or the result was kept before it was measured", () => {
    expect(endingNotes([entry("a", "b"), entry("a", "c", { moving: 0, reported: {} })])).toEqual([]);
  });
});

describe("the trials that were cut short", () => {
  it("tells the time limit's from the controller's own giving up", () => {
    expect(cutShort(entry("a", "b", { timeouts: 2, gave_up: 12 }))).toBe(" (2 timed out, 12 gave up)");
    expect(cutShort(entry("a", "b", { gave_up: 1 }))).toBe(" (1 gave up)");
    // none, or a result kept before they were told apart
    expect([entry("a", "b", { gave_up: 0 }), entry("a", "b"), undefined].map(cutShort)).toEqual(["", "", ""]);
  });
});

describe("a benchmark's final error", () => {
  // trials with a heading error, as a turn's, a drive's and a pose's have
  const result = (task: string, tolerance_in: number | null) =>
    ({ scenario: { task, tolerance_in }, rows: [{ final_error_in: 1.25, final_heading_error_deg: 2.08 }] }) as unknown as BenchResult;

  it("is a turn's heading error, and the position's of a task with a position to reach", () => {
    expect(finalError(result("turn to 90°, tolerance 2°", null)).key).toBe("final_heading_error_deg");
    expect(finalError(result("move to (30, 30) facing 90°, tolerance 2 in / 3°", 2)).key).toBe("final_error_in");
    expect(finalError(result("drive 24 in, tolerance 1 in", 1)).key).toBe("final_error_in");
  });

  it("is the position's where the task isn't known: a folder's benchmark, its scenario elsewhere", () => {
    expect(finalError(result("", null)).key).toBe("final_error_in");
  });
});

describe("a scenario's controllers", () => {
  it("say their options as the scenario gives them", () => {
    expect(optionsText({ angular_kp: 120, angular_kd: 8 })).toBe("angular_kp = 120, angular_kd = 8");
    expect(optionsText({ odometry: "drive", path: [1, 2] })).toBe('odometry = drive, path = [1,2]');
    expect(optionsText({})).toBe("");
    expect(optionsText(undefined)).toBe("");
  });
});

const COMBOS: Record<string, Combination[]> = {
  "result:1": [
    { localizer: "loc", controller: "pure pursuit" },
    { localizer: "loc", controller: "RAMSETE" },
  ],
  "folder:docs/benchmarks/s_curve_100": [{ localizer: "loc", controller: "RAMSETE" }],
  "result:2": [{ localizer: "other", controller: "boomerang" }],
};
const combos = (key: string) => COMBOS[key];

function form(patch: Partial<CompareForm>): CompareForm {
  return { a: "result:1", aCombo: "", b: SAME, bCombo: "", tradesTime: false, ...patch };
}

describe("two benchmarks compared", () => {
  it("names a benchmark by where it's kept", () => {
    expect(sourceKey({ result: "20261207-120000-abcd" })).toBe("result:20261207-120000-abcd");
    expect(sourceOf("folder:docs/benchmarks/s_curve_100")).toEqual({ folder: "docs/benchmarks/s_curve_100" });
    expect(sourceOf("result:7")).toEqual({ result: "7" });
    expect(sourceOf("")).toBeNull();
    expect(sourceOf("folder:")).toBeNull();
    const shown = { about: { id: "docs/x" }, folder: "docs/x" } as BenchResult;
    expect(resultKey(shown)).toBe("folder:docs/x");
    expect(resultKey({ ...shown, folder: null, about: { ...shown.about, id: "9" } })).toBe("result:9");
    expect(comboName({ localizer: "robot code", controller: "RAMSETE" })).toBe("robot code / RAMSETE");
  });

  it("compares two combinations of one benchmark, both picked", () => {
    expect(compareRequest(form({}), combos)).toEqual({ why: "Pick two of its combinations to compare." });
    expect(compareRequest(form({ aCombo: "loc / RAMSETE", bCombo: "loc / RAMSETE" }), combos)).toEqual({ why: "Pick two different combinations." });
    expect(compareRequest(form({ aCombo: "loc / pure pursuit", bCombo: "loc / RAMSETE", tradesTime: true }), combos)).toEqual({
      request: { a: { result: "1" }, b: null, a_combination: "loc / pure pursuit", b_combination: "loc / RAMSETE", trades_time: true },
    });
    // B picked as A's own is the same as A's benchmark
    expect(compareRequest(form({ b: "result:1" }), combos)).toEqual({ why: "Pick two of its combinations to compare." });
    expect(compareRequest(form({ a: "" }), combos)).toEqual({ why: "Pick a benchmark to compare." });
  });

  it("compares each combination two benchmarks share, or one of each", () => {
    const folder = "folder:docs/benchmarks/s_curve_100";
    expect(compareRequest(form({ b: folder }), combos)).toEqual({
      request: { a: { result: "1" }, b: { folder: "docs/benchmarks/s_curve_100" }, a_combination: null, b_combination: null, trades_time: false },
    });
    expect(compareRequest(form({ b: "result:2" }), combos)).toEqual({ why: "These two share no combination: pick one of each." });
    // one picked: the other side's own only one, else that one too
    expect(compareRequest(form({ b: folder, aCombo: "loc / pure pursuit" }), combos)).toMatchObject({ request: { a_combination: "loc / pure pursuit", b_combination: null } });
    expect(compareRequest(form({ b: folder, bCombo: "loc / RAMSETE" }), combos)).toEqual({ why: "Pick A's combination too (or neither, for each one the two share)." });
    // not read yet: the server says
    expect(compareRequest(form({ b: "result:3" }), combos)).toMatchObject({ request: { b: { result: "3" } } });
  });
});

const METRIC: ComparedMetric = {
  metric: "final_error_in",
  label: "final position error",
  unit: "in",
  n: 100,
  mean_a: 2.118,
  mean_b: 1.5857,
  diff: -0.533,
  low: -0.8053,
  high: -0.2608,
  p95_a: 3.7604,
  p95_b: 3.4722,
  p95_change: -0.2882,
};

const COMPARED: BenchComparison = {
  a: "tracking wheels + IMU / pure pursuit (docs/benchmarks/s_curve_100)",
  b: "robot code / RAMSETE (docs/benchmarks/s_curve_100)",
  seeds: [0, 1, 2],
  only_a: [],
  only_b: [3],
  metrics: [METRIC],
  success: { n: 100, a: 48, b: 73, gained: 43, lost: 18, rate_a: 0.48, rate_b: 0.73, interval_a: [0.3839, 0.5776], interval_b: [0.6357, 0.8073], mcnemar_p: 0.0019 },
  timeouts: { a: 0, b: 0, new: 0 },
  rules: [{ name: "no new timeouts", holds: true, detail: "0 new" }],
  trades_time: false,
  assumes: { a: { "motor.zero_voltage": "brake_mode" }, b: { "motor.zero_voltage": "brake_mode" } },
  verdict: "regression",
};

describe("a comparison, as the command says it", () => {
  it("signs differences and gives p two significant figures", () => {
    expect([signed(0.534), signed(-0.004), signed(0), signed(null)]).toEqual(["+0.53", "-0.00", "+0.00", "—"]);
    expect([pText(0.0019), pText(4.13e-5), pText(1), pText(0.03125), pText(0.5), pText(0.00009999)]).toEqual(["0.0019", "4.1e-05", "1", "0.031", "0.5", "0.0001"]);
  });

  it("puts each metric's change with its interval and its p95's", () => {
    expect(metricName(METRIC)).toBe("final position error (in)");
    expect(metricName({ ...METRIC, label: "wall contacts", unit: "" })).toBe("wall contacts");
    expect(intervalText(METRIC)).toBe("-0.53 [-0.81, -0.26]");
    expect(p95Text(METRIC)).toBe("3.76 to 3.47 (-0.29)");
    expect(intervalText({ ...METRIC, low: null, high: null })).toBe("-0.53 [—, —]");
  });

  it("says success with Wilson intervals and McNemar's p", () => {
    expect(successText(COMPARED.success)).toBe("A 48% [38%, 58%], B 73% [64%, 81%] (Wilson 95%); 43 gained, 18 lost, McNemar p = 0.0019");
    expect(seedsText(COMPARED)).toBe("3 seeds paired (1 that only one side has, left out)");
    expect(seedsText({ ...COMPARED, only_b: [] })).toBe("3 seeds paired");
  });

  it("tells when the two assumed differently", () => {
    expect(assumedDifferently(COMPARED)).toBe(false);
    expect(assumedDifferently({ ...COMPARED, assumes: { a: COMPARED.assumes.a, b: { "motor.zero_voltage": "no_hold" } } })).toBe(true);
    expect(assumedDifferently({ ...COMPARED, assumes: { a: {}, b: COMPARED.assumes.b } })).toBe(true);
  });

  it("writes the comparisons as vexsim bench compare --json does", () => {
    const written = comparisonsJson([COMPARED]);
    expect(written.endsWith("}\n]\n")).toBe(true);
    expect(JSON.parse(written)).toEqual([COMPARED]);
    expect(written).toContain('\n    "verdict": "regression"\n');
  });
});
