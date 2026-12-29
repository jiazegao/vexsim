import { describe, expect, it } from "vitest";
import type { MotionRow, RouteSeed, RouteSeeds, Spread, StepSummary } from "../src/protocol";
import { offText, seedCount, seedsSummary, seedTrouble } from "../src/routeseeds";

function step(number: number, extra: Partial<MotionRow> = {}): MotionRow {
  return {
    number, name: "move_to_point", label: `move_to_point (${24 * number}, 0)`, phase: "autonomous",
    target: { x: 24 * number, y: 0 } as MotionRow["target"],
    started_s: number - 1, ended_s: number, duration_s: 1, result: "done", end: "settled",
    pose: [24 * number, 1, 90], estimate: null, error_in: 1, error_deg: null, believed_in: null, believed_deg: null,
    localization_in: null, exit_speed_in_s: 0, exit_yaw_deg_s: 0, moving: false, missed: false, ...extra,
  };
}
const seed = (n: number, steps: MotionRow[], extra: Partial<RouteSeed> = {}): RouteSeed => ({ seed: n, error: null, finished: true, ended_s: 2, steps, ...extra });
const spread = (values: number[]): Spread => ({ n: values.length, mean: values.reduce((a, b) => a + b, 0) / values.length, p95: Math.max(...values), min: Math.min(...values), max: Math.max(...values) });
const summary = (number: number, extra: Partial<StepSummary>): StepSummary => ({ number, label: "", varies: false, trials: 2, ended: 2, results: { done: 2 }, moving: 0, missed: 0, ended_s: null, duration_s: null, error_in: null, error_deg: null, believed_in: null, believed_deg: null, localization_in: null, exit_speed_in_s: null, exit_yaw_deg_s: null, ...extra });

describe("a route over several seeds", () => {
  it("takes a whole number of seeds, 1 to 100", () => {
    expect(["5", " 12 ", "100"].map(seedCount)).toEqual([5, 12, 100]);
    expect(["", "0", "101", "2.5", "-3", "five", "1e2"].map(seedCount)).toEqual(Array(7).fill(null));
  });

  it("says what went wrong with a seed: what the maker marks in a run", () => {
    expect(seedTrouble(seed(0, [step(1), step(2)]), 15)).toEqual([]);
    expect(seedTrouble(seed(1, [step(1, { result: "timeout", end: "gave up" }), step(2)]), 15)).toEqual(["step 1: timeout"]);
    expect(seedTrouble(seed(2, [step(1), step(2)], { ended_s: 15.4 }), 15)).toEqual(["past the 15 s"]);
    const cut = [step(1), step(2, { ended_s: null, result: null, end: null }), ...[3, 4, 5].map((n) => step(n, { started_s: null, ended_s: null, result: null, end: null }))];
    expect(seedTrouble(seed(3, cut, { finished: false, ended_s: 1 }), 15)).toEqual(["step 2 didn't end", "steps 3–5 not reached"]);
    expect(seedTrouble(seed(4, [], { finished: false, ended_s: null, error: "the robot code stopped" }), 15)).toEqual(["the robot code stopped"]);
    expect(seedTrouble(seed(5, [step(1)], { finished: false }), 15)).toEqual(["it didn't finish"]);
  });

  it("says how far off a step ended, on average and at worst: from its target, or where it's planned to end", () => {
    const seeds = [seed(0, [step(1, { pose: [24, 0, 90] })]), seed(1, [step(1, { pose: [21, 4, 90] })])];
    expect(offText(summary(1, { error_in: spread([1, 3]) }), seeds, null)).toEqual({ mean: "2.00 in", worst: "3.00 in" });
    expect(offText(summary(1, { error_deg: spread([1, 3]) }), seeds, [0, 0, 0])).toEqual({ mean: "2.0°", worst: "3.0°" }); // a turn
    expect(offText(summary(1, {}), seeds, [24, 0, 90])).toEqual({ mean: "2.50 in", worst: "5.00 in" }); // a function of the team's
    expect(offText(summary(1, {}), seeds, null)).toBeNull(); // (one that doesn't say how it moves)
  });

  it("sums them up in a line", () => {
    const tried = (seeds: RouteSeed[], ended: number[]): RouteSeeds => ({ seeds, steps: [], ended_s: ended.length ? spread(ended) : null, period_s: 15 });
    const wrong = [step(1, { result: "timeout", end: "gave up" })];
    expect(seedsSummary(tried([seed(0, [step(1)]), seed(1, [step(1)])], [2, 3]))).toBe("2 seeds: nothing went wrong. Done 2.50 s into the 15 s autonomous period on average, 3.00 s at the latest.");
    expect(seedsSummary(tried([seed(0, wrong), seed(1, [step(1)]), seed(2, [step(1)], { ended_s: 16 })], [2, 3, 16]))).toBe("3 seeds: something went wrong with seeds 0 and 2. Done 7.00 s into the 15 s autonomous period on average, 16.00 s at the latest (too long!).");
    const failed = seed(1, [], { finished: false, ended_s: null, error: "it stopped" });
    expect(seedsSummary(tried([seed(0, [step(1)]), failed], [2]))).toBe("2 seeds: something went wrong with seed 1. Done 2.00 s into the 15 s autonomous period on average, 2.00 s at the latest in the 1 that finished.");
    expect(seedsSummary(tried([failed], []))).toBe("1 seed: something went wrong in each; none finished");
  });
});
