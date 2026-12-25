import { describe, expect, it } from "vitest";
import { brainText, CPU_LIMITS, costsThere, costsToCharge, cpuForm, cpuOf, inBudget, limitsOf, NO_CPU, othersCosts, picks, range, responseText, timesText } from "../src/cpu";
import { poolWorkers } from "../src/jobs";
import type { Cpu, CpuFront, CpuPoint, CpuProfile, RunRecord, WorkspaceItem } from "../src/protocol";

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

describe("what a form asks of its programs' CPU time", () => {
  it("is what the command takes: measured or charged, with what goes with each", () => {
    expect(cpuOf(NO_CPU)).toBeNull();
    expect(cpuOf({ ...NO_CPU, factor: "30", costs: "cpu.json" })).toBeNull(); // (kept, for when it's asked)
    expect(cpuOf({ ...NO_CPU, mode: "measure", costs: "cpu.json" })).toEqual({ mode: "measure" });
    expect(cpuOf({ ...NO_CPU, mode: "measure", factor: " 30 " })).toEqual({ mode: "measure", factor: 30 });
    // a session timed the Brain: no factor is assumed with it
    expect(cpuOf({ mode: "measure", costs: "", session: "sessions/a", factor: "30" })).toEqual({ mode: "measure", session: "sessions/a" });
    expect(cpuOf({ mode: "charge", costs: "cpu.json", session: "sessions/a", factor: "35" })).toEqual({ mode: "charge", costs: "cpu.json", factor: 35 });
    expect(() => cpuOf({ ...NO_CPU, mode: "charge" })).toThrow("Pick the CPU costs to charge");
    for (const factor of ["0", "-2", "fast"]) expect(() => cpuOf({ ...NO_CPU, mode: "measure", factor })).toThrow("must be a number more than 0");
  });

  it("comes back from a run's spec as it was asked", () => {
    const asked: Cpu[] = [{ mode: "measure" }, { mode: "measure", session: "sessions/a" }, { mode: "charge", costs: "cpu.json", factor: 35 }];
    for (const cpu of asked) expect(cpuOf(cpuForm(cpu))).toEqual(cpu);
    expect([cpuForm(null), cpuForm(undefined)]).toEqual([NO_CPU, NO_CPU]);
  });

  it("charges what a recorded run of the program was measured at, or a file", () => {
    const run = (id: string, program: string, cpu_costs = true) => ({ id, name: `Run ${id}`, created: 0, spec: { robot: "r", program }, cpu_costs }) as RunRecord;
    const runs = [run("3", "pros/a"), run("2", "pros/b"), run("1", "pros/a", false)];
    const items: WorkspaceItem[] = [{ kind: "cpucosts", path: "logs/cpu.json", name: "cpu.json", detail: "CPU costs of a", problem: "" }, { kind: "robot", path: "r", name: "r", detail: "", problem: "" }];
    const mine = costsToCharge(runs, items, ["pros/a"]);
    expect(mine.runs.map((c) => c.path)).toEqual([".vexsim/runs/3/cpu.json"]);
    expect(mine.files).toEqual([{ path: "logs/cpu.json", label: "logs/cpu.json (CPU costs of a)" }]);
    // costs picked, then another program's runs in place of theirs: said to be no use to it
    const picked = ".vexsim/runs/3/cpu.json";
    expect(othersCosts(picked, runs, items, ["pros/b"])).toBe("These are a's: no other program can be charged with them.");
    expect(othersCosts("logs/cpu.json", runs, items, ["pros/b"])).toBe("These are a's: no other program can be charged with them.");
    expect([othersCosts(picked, runs, items, ["pros/b", "pros/a"]), othersCosts(picked, runs, items, []), othersCosts(picked, runs, items, null), othersCosts("logs/cpu.json", runs, items, ["team/a"])]).toEqual([null, null, null, null]);
    expect([picked, "logs/cpu.json", ".vexsim/runs/1/cpu.json", "logs/gone.json"].map((costs) => costsThere(costs, runs, items))).toEqual([true, true, false, false]);
    const any = costsToCharge(runs, items, null); // (a benchmark's or a sweep's: each named with its program)
    expect(any.runs.map((c) => c.label.replace(/ \(.*\)/, ""))).toEqual(["Run 3 · a", "Run 2 · b"]);
  });

  it("holds settings to the command's limits, unless it's told others", () => {
    expect(limitsOf(CPU_LIMITS)).toEqual({ budget: 60, epsilon: 0.1, control_ms: 2 });
    expect(limitsOf({ budget: "40", epsilon: "", control: " 1.5 " })).toEqual({ budget: 40, epsilon: 0.1, control_ms: 1.5 });
    expect(() => limitsOf({ ...CPU_LIMITS, budget: "-1" })).toThrow("The CPU budget must be a number, 0 or more");
  });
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
    expect(brainText(front())).toBe("In brackets: for a Brain 15 and 35 times slower than this computer, in place of 25.");
    expect(brainText(front({ band: [24.13, 24.13], factor: 24.13 }))).toBe("Times are for a Brain 24.13 times slower than this computer.");
    expect(brainText(front({ band: undefined, factor: undefined }))).toBe("");
    expect(picks(point(), front())).toBe("Pareto front · best in budget at 15× and 25×");
    expect(picks(point({ front: false, best_in_budget: false, best_in_budget_low: false }), front())).toBe("–");
    expect(picks(point({ best_in_budget: false, best_in_budget_low: false, uncosted: ["MCL", "moveToPose"] }), front())).toBe("Pareto front · no recorded cost for MCL, moveToPose, so in no budget");
    expect(picks(point({ complete: false, trials: 3 }), front())).toBe("not compared: 3 of its 5 seeds gave a result");
  });

  it("are taken on half the computer's cores", () => {
    expect([poolWorkers(false, 32), poolWorkers(true, 32), poolWorkers(false, 1), poolWorkers(true, 1)]).toEqual([31, 16, 1, 1]);
  });
});
