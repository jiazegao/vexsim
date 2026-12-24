import { describe, expect, it } from "vitest";
import { inBudget, picks, range, responseText, timesText } from "../src/cpu";
import { poolWorkers } from "../src/jobs";
import type { CpuFront, CpuPoint, CpuProfile } from "../src/protocol";

const point = (patch: Partial<CpuPoint> = {}): CpuPoint => ({
  run: "Skills", setting: "512", trials: 5, asked: 5, complete: true, utilization_pct: 20, p95_in: 2, control_ms: 1.5,
  brain_ms: 3, within_budget: true, front: true, cheapest_near_best: false, best_in_budget: true,
  control_low_ms: 0.9, control_high_ms: 2.1, best_in_budget_low: true, best_in_budget_high: false, ...patch,
});
const front = (patch: Partial<CpuFront> = {}): CpuFront => ({
  source: "uncalibrated estimate", factor: 25, band: [15, 35], points: [], advice: "", budget: 60, epsilon: 0.1, control_ms: 2, ...patch,
});
const profile = (patch: Partial<CpuProfile>): CpuProfile => ({
  mode: "measure", source: "", factor: 25, band: [15, 35], ratios: {}, host_kernels_us: {}, duration_s: 1, tasks: [], total_pct: 1, ...patch,
});

describe("Brain CPU's numbers", () => {
  it("come with their range, where there is one", () => {
    expect(range(15.621, 36.44, 2)).toBe(" [15.62,\u00a036.44]");
    expect([range(null, null, 2), range(undefined, undefined, 2), range(3, 3, 2)]).toEqual(["", "", ""]);
    expect(range(4.8, null, 3)).toBe(" [4.800,\u00a0–]"); // at the most it can cost, it's never done
    expect(timesText(profile({}))).toBe("Estimated Brain times use 25.00× host CPU, with a 15.00–35.00× range.");
    expect(timesText(profile({ band: [25, 25] }))).toBe("Estimated Brain times use 25.00× host CPU.");
    expect(timesText(profile({ mode: "charge", factor: 35 }))).toBe("Recorded costs were replayed at 35.00× host CPU, with a 15.00–35.00× range.");
    expect(responseText(profile({}))).toContain("can take");
    expect(responseText(profile({ mode: "charge" }))).toContain("took");
  });

  it("say at which costs a setting is the best in budget, as the command does", () => {
    expect(inBudget(point(), front())).toBe("best in budget at 15× and 25×");
    expect(inBudget(point({ best_in_budget_high: true }), front())).toBe("best in budget over the whole range");
    expect(inBudget(point({ best_in_budget: false, best_in_budget_low: false }), front())).toBe("");
    expect(inBudget(point(), front({ band: [24.1, 24.1], factor: 24.1 }))).toBe("best in budget"); // measured on a Brain
    // a result from before the range was kept, and a replay's: only what it was taken at
    expect(inBudget(point(), front({ band: undefined, factor: undefined }))).toBe("best in budget");
    expect(inBudget(point({ control_low_ms: null, control_high_ms: null }), front())).toBe("best in budget");
    expect(picks(point(), front())).toBe("Pareto front · best in budget at 15× and 25×");
    expect(picks(point({ front: false, best_in_budget: false, best_in_budget_low: false }), front())).toBe("–");
    expect(picks(point({ complete: false, trials: 3 }), front())).toBe("not compared: 3 of its 5 seeds gave a result");
  });

  it("are taken on half the computer's cores", () => {
    expect([poolWorkers(false, 32), poolWorkers(true, 32), poolWorkers(false, 1), poolWorkers(true, 1)]).toEqual([31, 16, 1, 1]);
  });
});
