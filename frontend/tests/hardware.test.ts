import { describe, expect, it } from "vitest";
import type { SurveyDraft } from "../src/hardware";
import { draftOf, HARDWARE_TESTS, listed, offset, sameDraft, share, stillOpen, surveyOf, surveyRows, valueLabel, valueText } from "../src/hardware";
import type { HardwareReport, HardwareTest, TapeSurvey } from "../src/protocol";

const SURVEY: TapeSurvey = {
  x_in: [143.68, 143.7, 143.72],
  y_in: [143.18, 143.2, 143.22],
  spots: [
    { log: "a.csv", x: 62, y: 6.5, heading: 0, hold_out: false },
    { log: "b.csv", x: -26, y: 12, heading: 90, hold_out: true },
  ],
};

describe("what the hardware tests found, in words", () => {
  it("names every test", () => {
    expect(Object.keys(HARDWARE_TESTS)).toEqual(["T1", "T2", "T3", "T4", "T5", "T6", "T7", "T8", "T9", "T10"]);
  });

  it("says what a motor's setting does, not its key", () => {
    expect(valueLabel({ key: "motor.zero_voltage", port: null })).toBe("Told 0 V, a motor");
    expect(valueText("motor.zero_voltage", "coast")).toBe("coasts, whatever its brake mode");
    expect(valueText("motor.hold_target", "rest")).toBe("where it comes to rest");
    expect([0, 1, 0.97].map((cap) => valueText("motor.voltage_cap", cap))).toEqual(["any speed it can", "its rated speed", "97% of its rated speed"]);
    expect(valueText("motor.command_latency_ms", 12)).toBe("12 ms");
    expect(valueText("motor_5_5w.natural_free_rpm", 300.2361)).toBe("300.2 rpm");
    expect(valueText("thermal.winding_heat_capacity_j_per_k", 7.19742)).toBe("7.197 J/K");
  });

  it("says how a sensor reads", () => {
    expect(valueLabel({ key: "scale_error_cw", port: 10 })).toBe("Turning clockwise, port 10 reads");
    expect(valueText("scale_error_cw", -0.009)).toBe("0.90% less than it turned");
    expect([valueText("scale", 0.022), valueText("scale", 0)]).toEqual(["2.20% long", "true"]);
    expect(valueText("offset_in", -0.12)).toBe("0.12 in short");
    expect(valueText("latency_ms", null)).toBe("not set");
    expect([share(-0.00001), offset(0.001)]).toEqual(["true", "true"]);
  });

  it("shows a key it has no words for as it is", () => {
    expect([valueLabel({ key: "motor.new", port: null }), valueText("motor.new", 0.1234567)]).toEqual(["motor.new", "0.1235"]);
  });

  it("lists what's still open, a test's missing parts among them", () => {
    const tests = Object.keys(HARDWARE_TESTS).map((test) => ({ test, found: !["T2", "T3"].includes(test), values: [], note: "" }) satisfies HardwareTest);
    const report = { tests, survey: { missing_ports: [4, 11] }, brain: { ratio: null } } as unknown as HardwareReport;
    expect(stillOpen(report)).toEqual(["T2", "T3", "T10's distance sensors on ports 4 and 11", "T9's check against your program's own timing"]);
    expect(stillOpen({ ...report, tests: tests.slice(3), survey: null, brain: null })).toEqual([]);
    expect([listed([]), listed(["T1"]), listed(["T1", "T2", "T3"])]).toEqual(["", "T1", "T1, T2 and T3"]);
  });
});

describe("the taped survey's form", () => {
  it("shows a saved survey, and says the same back", () => {
    const draft = draftOf(SURVEY);
    expect(draft.x).toEqual(["143.68", "143.7", "143.72"]);
    expect(draft.spots["b.csv"]).toEqual({ x: "-26", y: "12", heading: "90", holdOut: true });
    expect(surveyOf(draft)).toEqual({ survey: SURVEY });
  });

  it("has a row for each Tape survey log, then what the file names that isn't one", () => {
    const rows = surveyRows(draftOf(SURVEY), [
      { file: "b.csv", run: 1 },
      { file: "c.csv", run: 2 },
    ]);
    expect(rows.map((r) => [r.file, r.log?.run ?? null, r.spot.x])).toEqual([
      ["b.csv", 1, "-26"],
      ["c.csv", 2, ""],
      ["a.csv", null, "62"],
    ]);
    // one left out of the fits isn't gone: its place is out with it, and kept
    const left = surveyRows(draftOf(SURVEY), [], ["a.csv"]);
    expect(left.map((r) => [r.file, r.unused, r.spot.x])).toEqual([
      ["a.csv", true, "62"],
      ["b.csv", false, "-26"],
    ]);
  });

  const typed = (more: Partial<SurveyDraft>): SurveyDraft => ({ ...draftOf(SURVEY), ...more });
  const spot = (x: string, y: string, heading: string) => ({ x, y, heading, holdOut: false });

  it("says what it still needs", () => {
    const problem = (draft: SurveyDraft) => {
      const found = surveyOf(draft);
      return "problem" in found ? found.problem : null;
    };
    expect(problem(draftOf(null))).toBe("The field along x: give its three spans, in inches");
    expect(problem(typed({ y: ["143", "0", "143"] }))).toBe("The field along y: give its three spans, in inches");
    expect(problem(typed({ spots: { "a.csv": spot("62", "", "0") } }))).toBe("a.csv: give its x, its y and its heading, or leave all three empty");
    expect(problem(typed({ spots: { "a.csv": spot("0", "-72", "0") } }))).toBe("a.csv: 0, -72 is outside the field (inches from its center)");
  });

  it("leaves out a log with nothing typed", () => {
    const found = surveyOf(typed({ spots: { "a.csv": spot("1", "2", "3"), "b.csv": spot(" ", "", "") } }));
    expect("survey" in found && found.survey.spots.map((s) => s.log)).toEqual(["a.csv"]);
  });

  it("knows a change from another way of typing the same", () => {
    const draft = draftOf(SURVEY);
    expect(sameDraft(draft, typed({ spots: { ...draft.spots, "a.csv": spot("62.0", "6.50", "0") } }))).toBe(true);
    expect(sameDraft(draft, typed({ spots: { ...draft.spots, "c.csv": spot("", "", "") } }))).toBe(true); // (blank: not in it)
    expect(sameDraft(draft, typed({ spots: { ...draft.spots, "a.csv": spot("61", "6.5", "0") } }))).toBe(false);
    expect(sameDraft(draft, typed({ x: ["143.68", "143.7", ""] }))).toBe(false);
  });
});
