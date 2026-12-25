import { mkdirSync, rmSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { RESULTS } from "../playwright.config";
import type { SweepResult, SweepSummary, SweepTrial } from "../src/protocol";

// Sweeps' results as the server keeps them, written for the tests that open one: no sweep to wait
// for, and what a small sweep doesn't show (trials that failed, a result an older vexsim saved).

export const RUN = "Tour (Python)"; // whose trials these are
const LABELS = ["plain", "spicy"]; // of TOUR_FLAVOR, two seeds each

function trial(index: number, patch: Partial<SweepTrial> = {}): SweepTrial {
  const variation = LABELS[Math.floor(index / 2)];
  const off = 0.5 + index;
  return {
    index, run: RUN, variation, env: { TOUR_FLAVOR: variation }, seed: index % 2, start: [0.1, 0.2, 0.5],
    spec: { robot: "examples/robots/full_omni_6m.yaml", program: "examples/programs/tour.py", env: { TOUR_FLAVOR: variation }, seed: index % 2, start: [0.1, 0.2, 0.5] },
    finished: true, error: null, seconds: 4, end: [24, 0, 0], end_estimate: [24, off, 0], mean_in: off / 2, max_in: off, final_in: off, max_deg: 1,
    trace: [0, off / 2, off], wall_s: 0.5, ...patch,
  }; // prettier-ignore
}

/** A result as a sweep wrote it before December 2026 (vexsim fcbc950): its trials alone, with
 * nothing of how often the code was lost, no summary and no ranking. */
export function oldResult(title: string): Omit<SweepResult, "about"> {
  const variations = LABELS.map((label) => ({ label, env: { TOUR_FLAVOR: label } }));
  const sweep = { name: title, description: "", runs: [RUN], vary: { TOUR_FLAVOR: LABELS }, seeds: 2, first_seed: 0, placement_sd: [0.5, 0.5, 1] as [number, number, number], max_seconds: 6 };
  return { sweep, variations, trace_step_s: 0.1, workers: 2, wall_time_s: 2, trials: [0, 1, 2, 3].map((i) => trial(i)), files: [] };
}

/** One of today's in which the second variation went wrong: a trial that failed (so it isn't
 * ranked), and one that lost the robot; its code's time measured (a Brain's a guess, so a range). */
export function troubledResult(title: string): Omit<SweepResult, "about"> {
  const old = oldResult(title);
  const none = { finished: false, seconds: null, end: null, end_estimate: null, mean_in: null, max_in: null, final_in: null, max_deg: null, trace: [] };
  const trials = [trial(0, { lost: false }), trial(1, { lost: false }), trial(2, { lost: true, max_in: 8 }), trial(3, { ...none, lost: null, error: "the program stopped: tour.py, line 12: division by zero" })];
  const spread = (...values: number[]) => ({ n: values.length, mean: values.reduce((a, b) => a + b, 0) / values.length, p95: Math.max(...values), min: Math.min(...values), max: Math.max(...values) });
  const summary = (variation: string, finals: number[], patch: Partial<SweepSummary>): SweepSummary => ({
    run: RUN, variation, trials: 2, finished: 2, failed: 0, seconds: spread(4), autonomous_s: null, autonomous_limit_s: 15, late: 0, perimeter_checked: 0, perimeter_clear: 0, perimeter_gap_in: null,
    estimated: finals.length, lost: 0, mean_in: spread(...finals.map((v) => v / 2)), max_in: spread(...finals), final_in: spread(...finals), steps: [], ...patch,
  }); // prettier-ignore
  const point = { run: RUN, trials: 2, asked: 2, complete: true, front: true, cheapest_near_best: true, utilization_pct: 3.12, utilization_low_pct: 1.87, utilization_high_pct: 4.37, control_ms: 0.589, control_low_ms: 0.353, control_high_ms: 0.825, brain_ms: 0.31, brain_low_ms: 0.186, brain_high_ms: 0.434, within_budget: true, best_in_budget: true, best_in_budget_low: true, best_in_budget_high: true, p95_in: 1.5 }; // prettier-ignore
  return {
    ...old,
    trials,
    summary: [summary("plain", [0.5, 1.5], {}), summary("spicy", [2.5], { finished: 1, failed: 1, lost: 1 })],
    ranking: [
      { variation: "plain", runs: 1, trials: 2, failed: 0, estimated: 2, lost: 0, missed: 0, mean_in: 0.5, final_in: 1, max_in: 1.5 },
      { variation: "spicy", runs: 1, trials: 2, failed: 1, estimated: 1, lost: 1, missed: 1, mean_in: 1.25, final_in: 2.5, max_in: 8 },
    ],
    cpu: {
      mode: "measure", source: "uncalibrated estimate (PLAN.md)", factor: 25, band: [15, 35], changed: [], budget: 60, epsilon: 0.1, control_ms: 2, advice: "Use spare CPU for localization.",
      points: [{ ...point, setting: "plain" }, { ...point, setting: "spicy", trials: 1, complete: false, front: false, cheapest_near_best: false, best_in_budget: false, best_in_budget_low: false, best_in_budget_high: false, within_budget: false }],
    }, // prettier-ignore
  };
}

/** Kept among the server's sweeps with this id (`20261201-120000-aaaa`; the ids order the list). */
export function keepResult(id: string, result: Omit<SweepResult, "about">): void {
  const folder = join(RESULTS, "sweeps", id);
  mkdirSync(folder, { recursive: true });
  const about = { id, kind: "sweeps", title: result.sweep.name, created: 1_790_000_000, summary: "1 run x 2 variations x 2 seeds: 4 trials in 2 s" };
  writeFileSync(join(folder, "result.json"), JSON.stringify({ about, ...result }));
}

export function dropResults(...ids: string[]): void {
  for (const id of ids) rmSync(join(RESULTS, "sweeps", id), { recursive: true, force: true });
}
