import { describe, expect, it } from "vitest";
import type { CompareForm } from "../src/bench";
import {
  assumedDifferently,
  comboName,
  compareRequest,
  comparisonsJson,
  crashNotes,
  cutShort,
  differenceNotes,
  ecdfCharts,
  endedEarlyText,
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
  xUnitOf,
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

describe("the trials that stopped with an error", () => {
  const why = "robot code crashed in task 'autonomous': segmentation fault";
  const row = (localizer: string, controller: string, seed: number, error = "") => ({ seed, localizer, controller, error, final_error_in: error ? null : seed });
  const code = [0, 1, 2, 3, 4, 5, 6, 7].map((seed) => row("robot code", "RAMSETE", seed, seed ? `${why}\nlast console lines:\n  | hello` : ""));

  it("are named with why, a line for each combination and error, as vexsim bench's notes do", () => {
    const python = [row("tracking wheels", "mine", 3, "ZeroDivisionError: division by zero (algos.py, line 9)"), row("tracking wheels", "mine", 4)];
    expect(crashNotes([...code, ...python])).toEqual([
      `Stopped with an error: RAMSETE (its own localization) in 7 of 8 trials (seed 1, seed 2, seed 3, seed 4, seed 5 and 2 more): ${why}`,
      "Stopped with an error: tracking wheels / mine in 1 of 2 trials (seed 3): ZeroDivisionError: division by zero (algos.py, line 9)",
    ]);
    expect(crashNotes([{ ...row("a", "b", -11, "E: no"), robot_seed: 2, run_seed: 3 }])).toEqual(["Stopped with an error: a / b in 1 of 1 trials (robot 2 run 3): E: no"]);
    // errors that differ only in their numbers are one
    const lost = [1, 2, 3].map((seed) => row("a", "b", seed, `no path from (0.${seed}5, ${2 - seed}) (algos.py, line 7)`));
    lost.push(row("a", "b", 4, "no path from (0.15, 1) (algos.py, line 9)")); // (from elsewhere: another)
    expect(crashNotes(lost)).toEqual([
      "Stopped with an error: a / b in 3 of 4 trials (seed 1, seed 2, seed 3): no path from (0.15, 1) (algos.py, line 7)",
      "Stopped with an error: a / b in 1 of 4 trials (seed 4): no path from (0.15, 1) (algos.py, line 9)",
    ]);
    expect(crashNotes([row("a", "b", 0), { seed: 1, localizer: "a", controller: "b" }])).toEqual([]); // (a result from before there was an error column)
  });

  it("are trials all the same in the charts' shares", () => {
    const result = { scenario: { task: "drive 24 in", tolerance_in: 1 }, combos: [{ localizer: "robot code", controller: "RAMSETE" }], rows: code } as unknown as BenchResult;
    const [final] = ecdfCharts(result);
    expect(final.series[0].values).toEqual([1 / 8]); // one trial in eight got as close
  });
});

describe("a benchmark's charts", () => {
  const combos = Array.from({ length: 11 }, (_, i) => ({ localizer: "loc", controller: `c${i}` }));
  const rows = combos.flatMap((c, i) => [0, 1].map((seed) => ({ ...c, seed, final_error_in: i + seed, completion_time_s: 4 })));
  const result = (n: number) => ({ scenario: { task: "drive 24 in", tolerance_in: 1 }, combos: combos.slice(0, n), rows: rows.slice(0, 2 * n) }) as unknown as BenchResult;

  it("draw every combination, eight to a chart, on one scale", () => {
    const charts = ecdfCharts(result(11));
    expect(charts.map((c) => [c.id, c.title, c.series.length, xUnitOf(c)])).toEqual([
      ["final_error_in-1", "Final position error, combinations 1 to 8", 8, "in"],
      ["final_error_in-2", "Final position error, combinations 9 to 11", 3, "in"],
      ["completion_time_s-1", "Completion time, combinations 1 to 8", 8, "s"],
      ["completion_time_s-2", "Completion time, combinations 9 to 11", 3, "s"],
    ]);
    expect(charts[1].series.map((s) => [s.label, s.slot])).toEqual([["loc / c8", 1], ["loc / c9", 2], ["loc / c10", 3]]);
    expect(charts[1].x).toEqual(charts[0].x); // (0 to 11, though its own begin at 8)
    expect(charts[1].series[0].values).toEqual([0, 0, 0, 0, 0, 0, 0, 0, 0.5, 1, 1, 1]);
    expect(charts[1].refs).toEqual(charts[0].refs);
    expect(ecdfCharts(result(9))[1].title).toBe("Final position error, loc / c8");
  });

  it("are one to a metric for as many as there are colors", () => {
    expect(ecdfCharts(result(8)).map((c) => [c.id, c.title])).toEqual([
      ["final_error_in", "Final position error"],
      ["completion_time_s", "Completion time"],
    ]);
  });
});

describe("the trials that were cut short", () => {
  it("tells the time limit's from the controller's own giving up", () => {
    expect(cutShort(entry("a", "b", { timeouts: 2, crashed: 3 }))).toBe(" (2 timed out, 3 crashed)");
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
  grid: null,
  timeouts: { a: 0, b: 0, new: 0 },
  crashes: { a: 0, b: 0, new: 0 },
  rules: [{ name: "no new timeouts or crashes", holds: true, detail: "0 new" }],
  trades_time: false,
  differs: [],
  unrecorded: [],
  improved: [],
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
    expect(seedsText({ ...COMPARED, only_b: [], seeds: [-1, -2, -3, -4], grid: { robots: 2, runs: 2 } })).toBe("4 trials paired, 2 robots × 2 runs");
  });

  it("says what else the two differ in, and what an older one doesn't record", () => {
    expect(differenceNotes(COMPARED)).toEqual([]);
    const differs = [{ what: "robot", a: "robots/a.yaml", b: "robots/b.yaml" }];
    expect(differenceNotes({ ...COMPARED, differs, unrecorded: ["field", "time limit"] })).toEqual([
      "The two differ in robot: A robots/a.yaml, B robots/b.yaml.",
      "Not recorded, so not checked: field, time limit.",
    ]);
  });

  it("counts the trials that ended early, and those that crashed where any did", () => {
    expect(endedEarlyText({ ...COMPARED, timeouts: { a: 1, b: 2, new: 1 } })).toBe("Cut off, or gave up: A 1, B 2.");
    expect(endedEarlyText({ ...COMPARED, crashes: { a: 0, b: 3, new: 3 } })).toBe("Cut off, or gave up: A 0, B 0. Stopped with an error: A 0, B 3.");
  });

  it("tells when the two assumed differently", () => {
    expect(assumedDifferently(COMPARED)).toBe(false);
    expect(assumedDifferently({ ...COMPARED, assumes: { a: COMPARED.assumes.a, b: { "motor.zero_voltage": "no_hold" } } })).toBe(true);
    const latency = { ...COMPARED.assumes.b, "motor.command_latency_ms": "12" }; // (said where there is one)
    expect(assumedDifferently({ ...COMPARED, assumes: { a: COMPARED.assumes.a, b: latency } })).toBe(true);
    // one saved before an assumption was recorded doesn't say: that isn't a difference
    expect(assumedDifferently({ ...COMPARED, assumes: { a: COMPARED.assumes.a, b: { ...COMPARED.assumes.b, "motor.voltage_cap": "none" } } })).toBe(false);
    expect(assumedDifferently({ ...COMPARED, assumes: { a: {}, b: COMPARED.assumes.b } })).toBe(false);
  });

  it("writes the comparisons as vexsim bench compare --json does", () => {
    const written = comparisonsJson([COMPARED]);
    expect(written.endsWith("}\n]\n")).toBe(true);
    expect(JSON.parse(written)).toEqual([COMPARED]);
    expect(written).toContain('\n    "verdict": "regression"\n');
  });
});
