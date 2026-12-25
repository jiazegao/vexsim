import { describe, expect, it } from "vitest";
import { CPU_LIMITS, NO_CPU } from "../src/cpu";
import type { CpuFront, RunConfiguration, Spread, StepSummary, Sweep, SweepSummary, SweepTrial, WorkspaceItem } from "../src/protocol";
import { runFileLabel } from "../src/runfiles";
import { countText, cpuAsked, cpuNote, emptyForm, endedWell, endRows, failures, followers, formToSweep, logName, lostText, missingRuns, otherLog, pickedCpu, programRuns, rankColumn, valuesHint, valuesOf, valuesText, resultsText, runsWithSteps, seedsOf, spreadText, stepBelieved, stepNotes, stepOff, stepRows, sweepTable, sweepToForm, traceCharts, trialCount, trialName, variationLabel, variationsOf, waitingForLogs, waitingText, watchText } from "../src/sweeps";

const SWEEP: Sweep = {
  name: "1239E six-bar on FBLib: RCL + MCL vs odometry",
  description: "",
  runs: ["1239E six-bar on FBLib: L_5P", "1239E six-bar on FBLib: R_5P"],
  vary: { FBLIB_TRACKING: ["rcl+mcl", "odom"] },
  seeds: 3,
  first_seed: 0,
  placement_sd: [0.5, 0.5, 1],
  max_seconds: 75,
};

function trial(run: string, variation: string, seed: number, patch: Partial<SweepTrial> = {}): SweepTrial {
  return {
    index: 0,
    run,
    variation,
    env: { FBLIB_TRACKING: variation },
    seed,
    start: [62, 6.5, 0],
    spec: { robot: "r.yaml" },
    finished: true,
    error: null,
    seconds: 15,
    end: [0, 0, 0],
    end_estimate: [0, 0, 0],
    mean_in: 1,
    max_in: 5,
    final_in: 1,
    max_deg: 2,
    trace: [0, 1, 2],
    wall_s: 3,
    ...patch,
  };
}

describe("a sweep's form", () => {
  it("round-trips a sweep", () => {
    const form = sweepToForm(SWEEP);
    expect(form.vary).toEqual([{ key: "FBLIB_TRACKING", values: "rcl+mcl, odom" }]);
    expect(formToSweep(form)).toEqual({ sweep: SWEEP });
  });

  it("says what's wrong with it", () => {
    const form = sweepToForm(SWEEP);
    const error = (patch: Partial<typeof form>) => {
      const checked = formToSweep({ ...form, ...patch });
      return "error" in checked ? checked.error : null;
    };
    expect(error({ name: " " })).toBe("Give the sweep a name.");
    expect(error({ runs: [] })).toBe("Pick at least one saved run.");
    expect(error({ vary: [{ key: "NOT OK", values: "a" }] })).toMatch(/isn't an environment variable's name/);
    expect(error({ vary: [{ key: "A", values: " , " }] })).toBe("Give A at least one value.");
    expect(error({ vary: [{ key: "A", values: "1" }, { key: "A", values: "2" }] })).toBe("A is varied twice.");
    expect(error({ vary: [{ key: "", values: "" }] })).toBeNull(); // an empty row is left out
    expect(error({ seeds: "2.5" })).toMatch(/Seeds/);
    expect(error({ placement: ["-1", "0", "0"] })).toMatch(/Placement/);
    expect(error({ maxSeconds: "0" })).toMatch(/time limit/);
    expect(error({ seeds: "1000", vary: [{ key: "A", values: "a, b, c" }] })).toBe("That's 6000 trials; a sweep runs at most 5000.");
    expect(formToSweep(emptyForm())).toEqual({ error: "Give the sweep a name." });
  });

  it("varies every combination, named as vexsim names them", () => {
    const both: Sweep = { ...SWEEP, vary: { A: ["1", "2"], B: ["x", "y"] } };
    expect(variationsOf(both).map((v) => v.label)).toEqual(["A=1, B=x", "A=1, B=y", "A=2, B=x", "A=2, B=y"]);
    expect(variationsOf({ ...SWEEP, vary: {} })).toEqual([{ label: "as saved", env: {} }]);
    expect(variationLabel({ FBLIB_TRACKING: "odom" })).toBe("odom");
    expect(trialCount(SWEEP)).toBe(2 * 2 * 3);
    const saved = [{ name: "1239E six-bar on FBLib: L_5P", robot: "r.yaml" }] as RunConfiguration[];
    expect(missingRuns(SWEEP, saved)).toEqual(["1239E six-bar on FBLib: R_5P"]);
  });
});

describe("a variable's values", () => {
  it("read back as they were saved, one with a comma of its own among them", () => {
    const saved: Sweep = { ...SWEEP, vary: { START: ["12,30", "14,30"], NAME: ["", " a ", 'say "hi"', '"quoted"'] } };
    const form = sweepToForm(saved);
    expect(form.vary[0]).toEqual({ key: "START", values: '"12,30", "14,30"' });
    expect(formToSweep(form)).toEqual({ sweep: saved });
    expect(countText(saved)).toBe("2 runs × 8 variations × 3 seeds = 48 trials");
  });

  it("are what's between the commas, but in quotes", () => {
    expect(valuesOf(" rcl+mcl, odom ,,")).toEqual(["rcl+mcl", "odom"]);
    expect(valuesOf("")).toEqual([]);
    expect(valuesOf('"a, b" , 5", "c')).toEqual(["a, b", '5"', '"c']); // (a quote that isn't closed is only a quote)
    expect(valuesText(["1", "2.5"])).toBe("1, 2.5");
  });
});

describe("the time a sweep's programs take on a Brain", () => {
  const projects = new Set(["pros/a", "pros/b"]);
  const saved = [
    { name: "Plain", robot: "r.yaml", program: "pros/a" },
    { name: "Measured", robot: "r.yaml", program: "pros/a", cpu: { mode: "measure" } },
    { name: "Before", robot: "r.yaml", program: "pros/b", env: { VEXSIM_CPU: "measure" } }, // (saved before a run had `cpu`)
    { name: "Charged", robot: "r.yaml", program: "pros/a", cpu: { mode: "charge", costs: "cpu.json" } },
    { name: "Python", robot: "r.yaml", program: "tour.py", env: { VEXSIM_CPU: "measure" } },
  ] as RunConfiguration[];
  const picked = (...runs: string[]) => pickedCpu(runs, saved, projects);

  it("is for the chosen runs of PROS projects, some of them saved with a choice of their own", () => {
    expect(picked("Plain", "Measured", "Before", "Charged", "Python", "Gone")).toEqual({ programs: ["pros/a", "pros/b"], untimed: ["Python"], measured: ["Measured", "Before"], charged: ["Charged"] });
    expect(picked("Python").programs).toEqual([]);
  });

  it("is asked of the job as it's typed, with the limits wherever some run's time is counted", () => {
    const typed = { budget: "40", epsilon: "", control: "1.5" };
    const held = { budget: 40, epsilon: 0.1, control_ms: 1.5 };
    expect(cpuAsked(NO_CPU, typed, picked("Plain"))).toEqual({ cpu: null, cpu_limits: null, measuring: false });
    expect(cpuAsked({ ...NO_CPU, mode: "measure", factor: "30" }, typed, picked("Plain"))).toEqual({ cpu: { mode: "measure", factor: 30 }, cpu_limits: held, measuring: true });
    expect(cpuAsked({ ...NO_CPU, mode: "charge", costs: "cpu.json" }, typed, picked("Plain", "Measured"))).toEqual({ cpu: { mode: "charge", costs: "cpu.json" }, cpu_limits: held, measuring: false });
    // a saved run's own choice, where the sweep makes none
    expect(cpuAsked(NO_CPU, typed, picked("Plain", "Before"))).toEqual({ cpu: null, cpu_limits: held, measuring: true });
    expect(cpuAsked(NO_CPU, typed, picked("Charged"))).toEqual({ cpu: null, cpu_limits: held, measuring: false });
    expect(cpuAsked({ ...NO_CPU, mode: "off" }, typed, picked("Measured", "Charged"))).toEqual({ cpu: "off", cpu_limits: null, measuring: false }); // (--cpu off, whatever they ask)
    expect(cpuAsked({ ...NO_CPU, mode: "measure" }, CPU_LIMITS, picked("Python"))).toMatchObject({ measuring: false }); // nothing to time
    expect(cpuAsked({ ...NO_CPU, mode: "charge" }, typed, picked("Plain"))).toEqual({ error: "Pick the CPU costs to charge: a run that was measured, or a file of them." });
    expect(cpuAsked({ ...NO_CPU, mode: "measure" }, { ...typed, budget: "most" }, picked("Plain"))).toEqual({ error: "The CPU budget must be a number, 0 or more." });
  });

  it("says when a chosen run brings a choice of its own, and whose code isn't timed", () => {
    expect(cpuNote("", picked("Plain", "Python"))).toBe("");
    expect(cpuNote("", picked("Measured", "Charged"))).toBe("Measured is measured, as saved. Charged is charged, as saved.");
    expect(cpuNote("off", picked("Measured", "Charged", "Python"))).toBe("This goes for every chosen run, in place of what Measured and Charged were saved with.");
    expect(cpuNote("", picked("Measured", "Before", "Python"))).toBe("Measured and Before are measured, as saved. Only PROS programs' code is timed: Python has none.");
    expect(cpuNote("charge", picked("Plain", "Measured"))).toBe("This goes for every chosen run, in place of what Measured was saved with.");
    expect(cpuNote("measure", picked("Plain", "Python"))).toBe("Only PROS programs' code is timed: Python has none.");
    expect(cpuNote("", { programs: [], untimed: [], measured: ["a", "b", "c", "d", "e"], charged: [] })).toBe("a, b, c and 2 more are measured, as saved.");
  });

  it("goes with a trial watched again, but for a result from before its trials kept it", () => {
    const [charge, measure] = [{ mode: "charge" }, { mode: "measure" }] as CpuFront[];
    const spec = (mode?: "charge" | "measure") => [trial("Plain", "x", 0, { spec: { robot: "r.yaml", ...(mode ? { cpu: { mode } } : {}) } })];
    expect(watchText(spec(), null)).toBe("it runs again exactly, with its seed and placement");
    expect(watchText(spec("charge"), charge)).toBe("it runs again exactly, with its seed and placement, charged the same CPU time");
    expect(watchText(spec("measure"), measure)).toBe("it runs again exactly, with its seed and placement, its CPU time measured again");
    expect(watchText(spec(), measure)).toBe("it runs again exactly, with its seed and placement"); // (measuring changes nothing in it)
    expect(watchText([...spec("measure"), ...spec("charge")], measure)).toBe("it runs again exactly, with its seed and placement, its CPU time counted as it was"); // (saved runs, each in its own way)
    expect(watchText(spec(), charge)).toBe("it runs again with its seed and placement, but not the CPU time it was charged: this result is from before its trials kept that");
    expect(watchText(spec(), { source: "recorded • uncalibrated estimate" } as CpuFront)).toContain("but not the CPU time it was charged"); // (from before it had its mode)
    expect(watchText(spec(), { source: "uncalibrated estimate" } as CpuFront)).toBe("it runs again exactly, with its seed and placement");
  });
});

describe("a sweep that replays logs", () => {
  const LOGS = ["logs/mcl_log1.1239e", ".vexsim/runs/20261207-101500-ab12/sd/mcl_log2.1239e"];
  const saved: RunConfiguration[] = [
    { name: "Replay", robot: "r.yaml", program: "tank.py", follow: { sticks: "tank", curve: null } }, // whichever log it's given
    { name: "Left log", robot: "r.yaml", program: "tank.py", follow: { log: "logs/left.csv" } }, // its own
    { name: "Auton", robot: "r.yaml", program: "tank.py" },
  ];

  it("keeps its logs, and runs each run once per log", () => {
    const sweep: Sweep = { ...SWEEP, runs: ["Replay"], follow: LOGS };
    const form = sweepToForm(sweep);
    expect(form.follow).toEqual(LOGS);
    expect(formToSweep(form)).toEqual({ sweep });
    expect(formToSweep(emptyForm())).toEqual({ error: "Give the sweep a name." });
    expect("follow" in (formToSweep(sweepToForm(SWEEP)) as { sweep: Sweep }).sweep).toBe(false); // none, none sent
    expect(trialCount(sweep)).toBe(1 * 2 * 2 * 3);
    expect(countText(sweep)).toBe("1 run × 2 logs × 2 variations × 3 seeds = 12 trials");
    expect(countText({ ...sweep, follow: [LOGS[0]] })).toBe("1 run × 1 log × 2 variations × 3 seeds = 6 trials");
    expect(countText(SWEEP)).toBe("2 runs × 2 variations × 3 seeds = 12 trials"); // no logs: as it was
    expect("sweep" in formToSweep({ ...form, seeds: "1000" })).toBe(true); // 4000 trials
    expect(formToSweep({ ...form, seeds: "1000", follow: [...LOGS, "logs/c.csv"] })).toEqual({ error: "That's 6000 trials; a sweep runs at most 5000." });
  });

  it("names each replay for its log's file, so two logs of one name can't both be replayed", () => {
    expect(LOGS.map(logName)).toEqual(["mcl_log1.1239e", "mcl_log2.1239e"]);
    const twice = formToSweep({ ...sweepToForm(SWEEP), follow: ["logs/a/mcl_log1.1239e", "logs/b/mcl_log1.1239e"] });
    expect(twice).toEqual({ error: "Two logs to replay are called mcl_log1.1239e: each replay is named for its log's file, so pick one of them." });
  });

  it("offers logs for the runs that follow one, and says when one is waiting for them", () => {
    expect(followers(["Auton", "Replay", "Left log", "Gone"], saved)).toEqual(["Replay", "Left log"]);
    const sweep: Sweep = { ...SWEEP, runs: ["Auton", "Replay", "Left log"] };
    expect(waitingForLogs(sweep, saved)).toEqual(["Replay"]); // the one with a log of its own can run
    expect(waitingForLogs({ ...sweep, follow: [LOGS[0]] }, saved)).toEqual([]);
    expect(waitingForLogs({ ...sweep, runs: ["Auton"] }, saved)).toEqual([]);
    expect(waitingText(["Replay"])).toBe("Replay replays whichever log it's given: pick the logs to replay.");
    expect(waitingText(["A", "B"])).toBe("A, B replay whichever log they're given: pick the logs to replay.");
  });

  it("shows a log it keeps that the list doesn't offer: a recorded run's by its run, any other by why", () => {
    const items = [
      { kind: "robotlog", path: "logs/routine.csv", name: "routine.csv", detail: "robot log", followable: false }, // its code logged no pose
      { kind: "robot", path: "robots/r.yaml", name: "r.yaml", detail: "" },
    ] as WorkspaceItem[];
    const now = new Date(2026, 11, 7, 18, 0, 0).getTime();
    expect(otherLog(LOGS[1], items, now)).toEqual({ label: runFileLabel(LOGS[1], now), problem: null }); // its run's card's (the list doesn't scan runs)
    expect(otherLog(LOGS[1], items, now).label).toMatch(/^mcl_log2\.1239e \(the run at /);
    expect(otherLog("logs/routine.csv", items)).toEqual({ label: "logs/routine.csv", problem: "can't be followed" });
    expect(otherLog("robots/r.yaml", items)).toEqual({ label: "robots/r.yaml", problem: "can't be followed" });
    expect(otherLog("logs/gone.1239e", items)).toEqual({ label: "logs/gone.1239e", problem: "not found" });
    expect(otherLog(".vexsim/runs/not-a-run.csv", items)).toEqual({ label: ".vexsim/runs/not-a-run.csv", problem: null }); // a run's, by the path it has
  });
});

describe("a sweep's results", () => {
  const trials = [
    trial("1239E six-bar on FBLib: L_5P", "rcl+mcl", 0, { mean_in: 1, max_in: 4, final_in: 0.5, trace: [0, 1, 5] }),
    trial("1239E six-bar on FBLib: L_5P", "rcl+mcl", 1, { mean_in: 2, max_in: 6, final_in: 1.5, seconds: 16 }),
    trial("1239E six-bar on FBLib: L_5P", "odom", 0, { mean_in: 4, max_in: 7, final_in: 6, finished: false, trace: [0, 2] }),
    trial("1239E six-bar on FBLib: R_5P", "odom", 0, { error: "it broke", finished: false, mean_in: null, max_in: null, final_in: null, seconds: null }),
  ];
  const labels = ["rcl+mcl", "odom"];

  it("says why trials failed, each reason once with the trials it stopped", () => {
    const more = [...trials, trial("1239E six-bar on FBLib: R_5P", "odom", 1, { error: "it broke" }), trial("1239E six-bar on FBLib: R_5P", "rcl+mcl", 1, { error: "another way" })];
    expect(failures(more, true)).toEqual([
      { error: "it broke", trials: ["1239E six-bar on FBLib: R_5P, odom, seed 0", "1239E six-bar on FBLib: R_5P, odom, seed 1"] },
      { error: "another way", trials: ["1239E six-bar on FBLib: R_5P, rcl+mcl, seed 1"] },
    ]);
    expect(failures(trials.slice(0, 3), true)).toEqual([]);
  });

  it("averages each run's errors over the seeds, per variation, and marks the best", () => {
    const [left, right] = sweepTable(trials, SWEEP.runs, labels);
    expect(left.cells[0]).toEqual({ trials: 2, unfinished: 0, failed: 0, mean: 1.5, max: 5, final: 1 });
    expect(left.cells[1]).toMatchObject({ trials: 1, unfinished: 1, mean: 4 });
    expect(left.best).toBe(0);
    expect(left.seconds).toBeCloseTo(15.333, 3);
    expect(right.cells[0].trials).toBe(0); // not done yet
    expect(right.cells[1]).toMatchObject({ trials: 1, failed: 1, mean: null });
    expect(right.best).toBeNull();
    expect(sweepTable(trials, SWEEP.runs, ["odom"])[0].best).toBeNull(); // nothing to compare
  });

  it("charts one seed's error over time, a chart per run on one scale", () => {
    const { charts, top } = traceCharts(trials, SWEEP.runs, labels, 0, 0.1);
    expect(charts.map((c) => c.title)).toEqual(SWEEP.runs);
    expect(charts[0].x).toEqual([0, 0.1, 0.2]);
    expect(charts[0].series.map((s) => [s.label, s.slot, s.values])).toEqual([
      ["rcl+mcl", 1, [0, 1, 5]],
      ["odom", 2, [0, 2]],
    ]);
    expect(top).toBeCloseTo(5.25);
    expect(seedsOf(trials)).toEqual([0, 1]);
    expect(trialName(trials[2], true)).toBe("1239E six-bar on FBLib: L_5P, odom, seed 0");
    expect(trialName(trials[2], false)).toBe("1239E six-bar on FBLib: L_5P, seed 0");
  });
});

describe("how a sweep's routine went, step by step", () => {
  const spread = (mean: number, max = mean, n = 3): Spread => ({ n, mean, p95: max, min: mean, max });
  const stepOf = (number: number, label: string, patch: Partial<StepSummary> = {}): StepSummary => ({
    number, label, varies: false, trials: 3, ended: 3, results: { settled: 3 }, moving: 0, missed: 0, ended_s: spread(1), duration_s: spread(0.8),
    error_in: null, error_deg: null, believed_in: null, believed_deg: null, localization_in: null, exit_speed_in_s: spread(0.4), exit_yaw_deg_s: spread(2), ...patch,
  }); // prettier-ignore
  const group = (run: string, variation: string, steps: StepSummary[], patch: Partial<SweepSummary> = {}): SweepSummary => ({
    run, variation, trials: 3, finished: 3, failed: 0, seconds: spread(15), autonomous_s: spread(14.9, 15.2), autonomous_limit_s: 15, late: 1, perimeter_checked: 3, perimeter_clear: 3,
    perimeter_gap_in: spread(12), estimated: 3, lost: 0, mean_in: spread(1), max_in: spread(5), final_in: spread(1), steps, ...patch,
  }); // prettier-ignore
  const SUMMARY = [
    group("Left", "120", [stepOf(1, "moveToPoint (35, 14)", { error_in: spread(3.1, 8), believed_in: spread(0.7) }), stepOf(2, "turnToHeading 240°", { error_deg: spread(1.2, 2), believed_deg: spread(0.9) })]),
    group("Left", "240", [
      stepOf(1, "moveToPoint (35, 14)", { error_in: spread(0.8, 0.9), believed_in: spread(0.6), results: { settled: 2, timeout: 1 }, moving: 1, missed: 2 }),
      stepOf(2, "turnToHeading 240°", { error_deg: spread(3.6, 4), results: { stopped: 3 } }),
      stepOf(3, "moveToPoint (47, 23.5)", { results: { "not reached": 3 }, ended: 0, ended_s: null, duration_s: null, varies: true }),
    ]),
    group("Driver", "120", [], { autonomous_s: null }), // a run with no routine to say anything of
  ];

  it("lines a run's steps up across the variations, the nearest to its target marked", () => {
    const rows = stepRows(SUMMARY, "Left", ["120", "240"]);
    expect(rows.map((r) => [r.number, r.label, r.best])).toEqual([
      [1, "moveToPoint (35, 14)", 1], // 0.8 in beats 3.1
      [2, "turnToHeading 240°", 0], // 1.2° beats 3.6
      [3, "moveToPoint (47, 23.5)", null], // nobody got to it
    ]);
    expect(rows[2].cells[0]).toBeNull(); // (the first variation has no third step)
    expect(stepRows(SUMMARY, "Left", ["120"])[0].best).toBeNull(); // one variation: nothing to mark
    expect(runsWithSteps(SUMMARY, ["Driver", "Left", "Gone"])).toEqual(["Left"]);
  });

  it("says where the code thought the robot was at the end, mean / p95 / max, as vexsim sweep prints it", () => {
    const summary = [
      group("Left", "120", [], { final_in: { n: 3, mean: 1.234, p95: 2.5, min: 0.5, max: 2.75 } }),
      group("Left", "240", [], { final_in: spread(0.8, 1.6), lost: 1 }),
      group("Driver", "120", [], { estimated: 0, final_in: null }), // keeps no pose: no row
    ];
    expect(endRows(summary, ["Left", "Driver"], ["120", "240"])).toEqual([
      { run: "Left", cells: ["1.23 / 2.50 / 2.75; lost in 0 of 3", "0.80 / 1.60 / 1.60; lost in 1 of 3"] },
    ]);
    expect(endRows(summary, ["Left"], ["120", "999"])[0].cells[1]).toBe("–"); // a variation it didn't run
    expect(endRows([], ["Left"], ["120"])).toEqual([]); // a live sweep: nothing summed up yet
  });

  it("says in how many trials the code was lost, and never 0 where nobody counted", () => {
    const { lost: _, ...uncounted } = group("Left", "120", [], { final_in: spread(1) });
    expect([lostText({ lost: 0, estimated: 3 }), lostText({ lost: 2, estimated: 3 }), lostText(uncounted), lostText({ lost: null, estimated: 3 })]).toEqual(["0 of 3", "2 of 3", "not counted", "not counted"]);
    expect(endRows([uncounted as SweepSummary], ["Left"], ["120"])[0].cells).toEqual(["1.00 / 1.00 / 1.00; lost: not counted"]);
  });

  it("says how far off a step ended, in inches or (a turn) degrees, and what its code believed", () => {
    const [move, turn, unreached] = SUMMARY[1].steps;
    expect(stepOff(move)).toEqual({ spread: spread(0.8, 0.9), unit: "in" });
    expect(stepOff(turn)?.unit).toBe("°");
    expect(stepOff(unreached)).toBeNull();
    expect([stepBelieved(move), stepBelieved(SUMMARY[0].steps[1]), stepBelieved(unreached)]).toEqual(["0.60 in", "0.90°", "–"]);
    expect(spreadText(spread(1.234, 5.678))).toBe("1.23 / 5.68 / 5.68");
    expect(spreadText(null)).toBe("–");
  });

  it("says how a step ended in the code's words, and what to doubt of it", () => {
    const [move, turn, unreached] = SUMMARY[1].steps;
    expect(resultsText(move.results)).toBe("settled 2, timeout 1");
    expect([endedWell(SUMMARY[0].steps[0]), endedWell(move), endedWell(turn), endedWell(unreached)]).toEqual([true, false, false, false]);
    expect(stepNotes(move)).toEqual(["called settled while moving in 1", "outside its tolerance in 2"]);
    expect(stepNotes(unreached)).toEqual(["not the same step in every trial"]);
    expect(stepNotes(turn)).toEqual([]);
  });

  it("names a ranking's column after the one variable a sweep varies", () => {
    expect(rankColumn(SWEEP)).toBe("FBLIB_TRACKING");
    expect(rankColumn({ ...SWEEP, vary: { A: ["1"], B: ["2"] } })).toBe("Variation");
    expect(rankColumn({ ...SWEEP, vary: {} })).toBe("Variation");
  });
});

describe("the variables a sweep can vary", () => {
  it("are the settings its runs' programs say they read", () => {
    const saved: RunConfiguration[] = [
      { name: "Left", robot: "r.yaml", program: "." },
      { name: "Right", robot: "r.yaml", program: "." },
      { name: "Tour", robot: "r.yaml", program: "tour.py" },
      { name: "By hand", robot: "r.yaml" },
    ];
    // each program once, in the runs' order, with the robot and field of the first chosen run
    // of it (what asking a program that hasn't run yet takes)
    expect(programRuns(["Tour", "Left", "Right", "By hand", "Gone"], saved).map((run) => run.program)).toEqual(["tour.py", "."]);
    expect(programRuns([], saved)).toEqual([]);
    const fielded = saved.map((run) => (run.name === "Right" ? run : { ...run, field: "f.yaml" }));
    expect(programRuns(["Right", "Tour", "Left", "By hand", "Gone"], fielded)).toEqual([
      { program: ".", robot: "r.yaml", field: null },
      { program: "tour.py", robot: "r.yaml", field: "f.yaml" },
    ]);
  });

  it("say what a setting's own value is where its values go", () => {
    const base = { name: "KP", label: "", group: "", about: "", choices: [] };
    expect(valuesHint(undefined)).toBe("values, separated by commas");
    expect(valuesHint({ ...base, kind: "number", value: "10" })).toBe("values, separated by commas (the code's: 10)");
    expect(valuesHint({ ...base, kind: "flag", value: "on" })).toBe("on, off (the code's: on)");
    expect(valuesHint({ ...base, kind: "choice", value: "", choices: ["Left", "Right"] })).toBe("some of: Left, Right");
    expect(valuesHint({ ...base, kind: "text", value: "" })).toBe("values, separated by commas");
  });
});
