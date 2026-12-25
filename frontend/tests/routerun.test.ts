import { describe, expect, it } from "vitest";
import type { RouteRun, RouteStepEnd } from "../src/protocol";
import { lastWord, ownAccount, planText, poseText, resultText, runFileName, runJson, runRows, runSummary } from "../src/routerun";

function end(number: number, extra: Partial<RouteStepEnd> = {}): RouteStepEnd {
  return {
    number,
    kind: "move_to_point",
    label: `move_to_point (${number}, 0)`,
    started_s: number - 1,
    ended_s: number - 0.25,
    duration_s: 0.75,
    pose: [number, 0.04, 90],
    lemlib: [number + 0.5, 0, 89.96],
    timed_out: false,
    result: null,
    ...extra,
  };
}

function run(steps: RouteStepEnd[], extra: Partial<RouteRun> = {}): RouteRun {
  return { name: "Test", error: null, started: true, finished: true, ended_s: 2.75, period_s: 15, steps, ...extra };
}

describe("a route's simulated run", () => {
  it("has a row for each step, as vexsim route run prints it", () => {
    const rows = runRows(run([end(1), end(2, { timed_out: true }), end(3, { kind: "call", label: "intake()", timed_out: null, duration_s: 0 })]));
    expect(rows[0]).toEqual({
      number: 1,
      label: "move_to_point (1, 0)",
      started: "0.000",
      ended: "0.750",
      took: "0.750",
      robot: "1.0, 0.0, 90.0",
      library: "1.5, 0.0, 90.0",
      account: "",
      plan: "",
      how: "done",
      short: false,
    });
    expect([rows[1].how, rows[1].short]).toEqual(["used up its timeout", true]);
    expect([rows[2].how, rows[2].took, rows[2].short]).toEqual(["done", "0.000", false]);
  });

  it("says which steps didn't start or didn't end, and gives the library's own word", () => {
    const rows = runRows(
      run([end(1, { result: "settled" }), end(2, { result: "stalled" }), end(3, { ended_s: null, duration_s: null, pose: null, lemlib: null }), end(4, { started_s: null, ended_s: null, duration_s: null, pose: null, lemlib: null })], {
        finished: false,
      }),
    );
    expect(rows.map((r) => [r.ended, r.how, r.short])).toEqual([
      ["0.750", "settled", false],
      ["1.750", "stalled", true],
      ["—", "didn't end", true],
      ["—", "didn't start", true],
    ]);
    expect([rows[3].started, rows[3].took, rows[3].robot]).toEqual(["—", "—", "—"]);
  });

  it("says a motion that couldn't start gave up, and what that means", () => {
    const [row] = runRows(run([end(1, { result: "IMPOSSIBLE" })]));
    expect([row.how, row.short]).toEqual(["IMPOSSIBLE: its voltage limit leaves nothing to drive with", true]);
    expect(resultText("SETTLED")).toBe("SETTLED");
  });

  it("has a word beside a step only where its motion fell short, and says whose it is", () => {
    // (each arc and path said SETTLED, "How LemLib says its motion ended": it isn't LemLib's)
    const word = (kind: string, result: string | null, extra: Partial<RouteStepEnd> = {}, library: "lemlib" | "fblib" = "lemlib") => lastWord(end(1, { kind, result, ...extra }), library);
    for (const result of [null, "SETTLED", "PASSED"]) expect(word("move_arc", result)).toBeNull();
    for (const result of ["settled", "passed", "early exit"]) expect(word("moveToPoint", result, {}, "fblib")).toBeNull();
    expect(word("ramsete", "TIMEOUT", { timed_out: true })).toBeNull(); // (it has a mark of its own)
    expect(word("ramsete", "STALLED")).toEqual({ text: "STALLED", bad: true, from: "vexsim's own motion says it ended" });
    expect(word("move_arc", "IMPOSSIBLE")!.text).toBe("IMPOSSIBLE: its voltage limit leaves nothing to drive with");
    expect(word("moveArc", "stopped", {}, "fblib")).toEqual({ text: "stopped", bad: true, from: "FBLib says its motion ended" });
    expect(word("moveArc", "held", {}, "fblib")).toEqual({ text: "held", bad: false, from: "FBLib says its motion ended" }); // (a word vexsim doesn't know)
  });

  it("gives what one of vexsim's own motions said of itself, and how far behind it fell where that slowed it", () => {
    const said = (extra = {}) => end(1, { kind: "move_arc", result: "SETTLED", motion_result: { status: "SETTLED", error_in: 0.312, exit_speed_in_s: 0.151, duration_ms: 1980, max_lag_in: 1.96, ...extra } });
    expect(ownAccount(end(1))).toBe("");
    expect(ownAccount(said())).toBe("0.3 in off, 0.2 in/s");
    expect(ownAccount(said({ exit_speed_in_s: 31.04, max_lag_in: 2.04 }))).toBe("0.3 in off, 31.0 in/s, 2.0 in behind");
    expect(ownAccount(said({ status: "IMPOSSIBLE", error_in: 0, exit_speed_in_s: 0, duration_ms: 0, max_lag_in: 0 }))).toBe("—"); // it never began
    expect(runRows(run([end(1), said()])).map((row) => row.account)).toEqual(["", "0.3 in off, 0.2 in/s"]);
  });

  it("puts FBLib's own plan of each step beside the run", () => {
    const plan = { error: null, seconds: 1.5, path: [], steps: [{ number: 1, pose: [1, 0, 90] as [number, number, number], seconds: 1.5, result: "settled" }, { number: 2, pose: null, seconds: null, result: null }] };
    const rows = runRows(run([end(1), end(2)], { plan }));
    expect(rows.map((r) => r.plan)).toEqual(["1.0, 0.0, 90.0", "—"]);
    expect(planText(run([], { plan }), "fblib")).toBe("FBLib's plan is its own dry run of the steps, on an ideal drive: 1.50 s of motion.");
    expect(planText(run([], { plan: { ...plan, error: "it didn't end" } }), "fblib")).toBe("FBLib's plan: it didn't end");
    expect(planText(run([]), "lemlib")).toBe("");
  });

  it("sums it up against the autonomous period", () => {
    expect(runSummary(run([end(1)]))).toBe("Simulated: done 2.75 s into the 15 s autonomous period");
    expect(runSummary(run([end(1)], { ended_s: 15.5 }))).toBe("Simulated: done 15.50 s into the 15 s autonomous period (too long!)");
    expect(runSummary(run([end(1), end(2, { ended_s: null })], { finished: false }))).toBe("Simulated: 1 of 2 steps didn't end");
    expect(runSummary(run([], { error: "the robot code stopped" }))).toBe("Simulated: the robot code stopped");
  });

  it("is the JSON vexsim route run --json prints, in a file named for the route", () => {
    // the route job's own text of the run, as Python wrote it: 15.0 stays 15.0
    const printed = '{\n  "name": "Test",\n  "period_s": 15.0,\n  "label": "turn_to_heading (90\\u00b0)"\n}\n';
    expect(runJson(run([end(1)], { json_text: printed }))).toBe(printed);
    // a run no job wrote: as the page has it
    const ran = run([end(1)]);
    expect(JSON.parse(runJson(ran))).toEqual(ran);
    expect(runJson(ran)).toMatch(/^\{\n {2}"name": "Test",\n/);
    expect(runJson({ ...ran, json_text: "" })).toBe(runJson(ran));
    expect(runFileName("examples/project/routes/left_start.yaml", 0, "")).toBe("left_start-run.json");
    expect(runFileName("routes/left.yaml", 3, "harsh")).toBe("left-run-seed3-harsh.json");
    expect(poseText([-0.04, 12.345, 359.99])).toBe("0.0, 12.3, 360.0");
  });
});
