import { describe, expect, it } from "vitest";
import { doubts, fellShort, howEnded, periodsToTell, periodText, reallyOff, stepAt, stillMoving, thoughtOff } from "../src/motions";
import type { MotionRow, PeriodRow, RunMotions } from "../src/protocol";

function row(number: number, patch: Partial<MotionRow> = {}): MotionRow {
  return {
    number, name: "moveToPoint", label: "moveToPoint (35, 14)", phase: "autonomous", target: { x: 35, y: 14, theta: null, facing: false, tolerance_in: 1, tolerance_deg: null },
    started_s: 0.1, ended_s: 1.6, time_s: 3.62, duration_s: 1.5, result: "settled", end: "settled", pose: [34.2, 13.8, 270], estimate: [34.9, 14, 270],
    error_in: 0.8246, error_deg: null, believed_in: 0.1, believed_deg: null, localization_in: 0.73, exit_speed_in_s: 1.74, exit_yaw_deg_s: 0.4, moving: false, missed: false, ...patch,
  }; // prettier-ignore
}

function period(patch: Partial<PeriodRow> = {}): PeriodRow {
  return { name: "autonomous", limit_s: null, held: false, seconds: 14.94, cut: false, overran: false, at_s: 14.94, pose: [0, 0, 0], estimate: null, perimeter_gap_in: 13.8, perimeter_clear: true, ...patch };
}

describe("a run's motions, as the Motions tab says them", () => {
  it("says how far off a step ended, what its code thought, and how fast the robot still moved", () => {
    const turn = row(2, { error_in: null, error_deg: 4.52, believed_in: null, believed_deg: 3.3, exit_speed_in_s: 2.31, exit_yaw_deg_s: 16.4 });
    expect([reallyOff(row(1)), thoughtOff(row(1)), stillMoving(row(1))]).toEqual(["0.82 in", "0.10 in", "1.7 in/s, 0°/s"]);
    expect([reallyOff(turn), thoughtOff(turn), stillMoving(turn)]).toEqual(["4.5°", "3.3°", "2.3 in/s, 16°/s"]);
    const pose = row(3, { error_in: 1.2, error_deg: 3.5 });
    expect(reallyOff(pose)).toBe("1.20 in, 3.5°");
    const going = row(4, { ended_s: null, time_s: null, duration_s: null, result: null, end: null, error_in: null, believed_in: null, exit_speed_in_s: null, exit_yaw_deg_s: null });
    expect([reallyOff(going), thoughtOff(going), stillMoving(going)]).toEqual(["–", "–", "–"]);
  });

  it("says how a step ended in its code's word, and which fell short", () => {
    const going = row(2, { ended_s: null, result: null, end: null });
    const unreached = row(3, { started_s: null, ended_s: null, result: null, end: null });
    const timeout = row(4, { result: "timeout", end: "gave up" });
    const route = row(5, { result: null }); // (a step a route says nothing of: a pause, a function)
    expect([row(1), going, unreached, timeout, route].map(howEnded)).toEqual(["settled", "still going", "not reached", "timeout", "done"]);
    expect([row(1), going, unreached, timeout, row(6, { result: "passed", end: "passed" })].map(fellShort)).toEqual([false, true, true, true, false]);
    expect(howEnded(row(7, { result: "IMPOSSIBLE", end: "gave up" }))).toBe("IMPOSSIBLE: its voltage limit leaves nothing to drive with");
    expect(doubts(row(1, { moving: true, missed: true }))).toEqual(["called settled while moving", "outside its tolerance"]);
    expect(doubts(row(1))).toEqual([]);
  });

  it("says how a period ended, as vexsim run does", () => {
    expect(periodText(period())).toBe("autonomous took 14.94 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)");
    expect(periodText(period({ limit_s: 15, held: true, seconds: 9.1, at_s: 15, perimeter_gap_in: 0.01, perimeter_clear: false }))).toBe(
      "autonomous took 9.10 s of its 15 s; when its time was up the robot was 0.01 in from the nearest wall (touching the perimeter)",
    );
    expect(periodText(period({ limit_s: 15, seconds: 15, cut: true, at_s: 15, perimeter_gap_in: null, perimeter_clear: null }))).toBe("autonomous took 15.00 s (field control ended it)");
    expect(periodText(period({ seconds: 15.42, overran: true, at_s: 15 }))).toBe("autonomous took 15.42 s, 0.42 s past its time; when its time was up the robot was 13.80 in from the nearest wall (clear of the perimeter)");
    const going = period({ seconds: null, at_s: null, perimeter_gap_in: null, perimeter_clear: null });
    expect(periodText(going)).toBe("autonomous is still going");
    // once the run is over (a recording), as vexsim run says it
    expect(periodText(going, true)).toBe("autonomous was still going when the run stopped");
  });

  it("says the win point's 15 s check, the line it crossed and what it touched, as vexsim run does", () => {
    const early = period({ seconds: 1.5, at_s: 1.5, awp_perimeter_gap_in: 20.119, awp_perimeter_clear: true, line_crossed: true, contacts: ["red goal", "toggle 2"] });
    const start = "autonomous took 1.50 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)";
    expect(periodText(early)).toBe(`${start}; 15 s in it was 20.12 in from the nearest wall (clear of the perimeter); it crossed the autonomous line; it touched red goal, toggle 2`);
    // judged at 15 s already: said once; a field with no line, and nothing touched: nothing to say
    expect(periodText(period({ limit_s: 15, held: true, seconds: 9.1, at_s: 15, awp_perimeter_gap_in: 13.8, awp_perimeter_clear: true, line_crossed: null, contacts: [] }))).not.toMatch(/15 s in|line|touched/);
    expect(periodText(period({ line_crossed: false, awp_perimeter_gap_in: 0, awp_perimeter_clear: false, at_s: 3 }))).toMatch(/; 15 s in it was 0\.00 in from the nearest wall \(touching the perimeter\); it didn't cross the autonomous line$/);
    // while it's going, what it crosses and touches could change
    const going = period({ seconds: null, at_s: null, perimeter_gap_in: null, perimeter_clear: null, line_crossed: false });
    expect(periodText(going)).toBe("autonomous is still going");
    expect(periodText(going, true)).toBe("autonomous was still going when the run stopped; it didn't cross the autonomous line");
  });

  it("tells of the periods a routine runs in, and finds the step a recording is at", () => {
    const motions: RunMotions = {
      steps: [row(1, { time_s: 3.6 }), row(2, { time_s: 5.1 }), row(3, { phase: "opcontrol", time_s: null, ended_s: null })],
      periods: [period({ name: "initialize", perimeter_gap_in: null }), period(), period({ name: "opcontrol", seconds: null })],
      route: false,
    };
    expect(periodsToTell(motions).map((p) => p.name)).toEqual(["autonomous", "opcontrol"]);
    expect([stepAt(motions, 0), stepAt(motions, 3.6), stepAt(motions, 4.9), stepAt(motions, 99)]).toEqual([null, 1, 1, 2]);
  });

  it("tells of the autonomous period of code that reports no motions, as vexsim run --headless prints it", () => {
    const none: RunMotions = { steps: [], periods: [period({ name: "initialize", perimeter_gap_in: null }), period({ seconds: 2.5, at_s: 2.5 })], route: false };
    expect(periodsToTell(none).map((p) => periodText(p))).toEqual(["autonomous took 2.50 s; when it ended the robot was 13.80 in from the nearest wall (clear of the perimeter)"]);
    const driven: RunMotions = { steps: [], periods: [period({ name: "opcontrol", seconds: null })], route: false };
    expect(periodsToTell(driven)).toEqual([]); // (driver control alone: nothing to tell)
    // until it has ended (or run out of time), with the robot somewhere, there's nothing to tell
    const going = period({ seconds: null, at_s: null, perimeter_gap_in: null, perimeter_clear: null });
    expect(periodsToTell({ steps: [], periods: [going], route: false })).toEqual([]);
    const timeUp = period({ seconds: null, overran: true, at_s: 15 }); // (its code still going at 15 s)
    expect(periodsToTell({ steps: [], periods: [timeUp], route: false })).toEqual([timeUp]);
    // with motions it's told all the same, as the command prints it
    expect(periodsToTell({ steps: [row(1)], periods: [going], route: false })).toEqual([going]);
  });
});
