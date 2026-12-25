import { describe, expect, it } from "vitest";
import type { RunRecord } from "../src/protocol";
import { assumed, heatText, madeBy, poseErrorText, runFacts, runTitle, told } from "../src/recording";

const RUN = {
  id: "20261125-120000-ab12",
  name: "Tour",
  command: "vexsim run robot.yaml --program tour.py",
} as RunRecord;

describe("which physics step made a run", () => {
  it("is what its record says", () => {
    expect(madeBy({ ...RUN, physics: "compiled" })).toBe("the compiled physics step");
    expect(madeBy({ ...RUN, physics: "python" })).toBe("the Python physics step");
  });

  it("is nothing for a run recorded before vexsim said", () => {
    expect(madeBy(RUN)).toBeNull();
    expect(madeBy({ ...RUN, physics: null })).toBeNull();
  });

  it("is in what hovering over the run says, between its command and what a click does", () => {
    expect(runTitle({ ...RUN, physics: "compiled" })).toBe(
      "vexsim run robot.yaml --program tour.py\n\nSimulated with the compiled physics step\n\nOpen this run to play it back",
    );
    expect(runTitle(RUN)).toBe("vexsim run robot.yaml --program tour.py\n\nOpen this run to play it back");
  });
});

describe("what a run's record says, as `vexsim run --headless` prints it", () => {
  const error = { mean_in: 1.234, max_in: 3.456, max_at_s: 12.34, final_in: 0.8, mean_deg: 1.2, max_deg: 4.56 };

  it("says how far its code's pose was off: on average, at most and when, at the end, and its heading", () => {
    expect(poseErrorText({ ...RUN, pose_error: error })).toBe(
      "Its code's pose was off by 1.23 in on average, 3.46 in at most (at 12.3 s), 0.80 in at the end; its heading by 1.20° on average, 4.6° at most",
    );
    expect(poseErrorText({ ...RUN, pose_error: null })).toBeNull(); // its code reported no pose
  });

  it("is under the timeline (or in the Readings), with what the run assumed, and in what hovering over it says", () => {
    const assumes = { "motor.zero_voltage": "brake", "motor.hold_target": "where it was told to hold" };
    expect(runFacts({ ...RUN, pose_error: error, assumes })).toEqual([
      `${poseErrorText({ ...RUN, pose_error: error })}.`,
      "Assuming motor.zero_voltage: brake, motor.hold_target: where it was told to hold (not measured on a robot).",
    ]);
    expect(runFacts({ ...RUN, pose_error: null, assumes: null })).toEqual([]); // (recorded before vexsim said)
    expect(runFacts({ ...RUN, derated_s: 0, assumes: { ...assumes, "sensor.preset": "ideal" } })).toEqual([
      "No motor was held back by its heat.",
      "Sensor preset: ideal.",
      "Assuming motor.zero_voltage: brake, motor.hold_target: where it was told to hold (not measured on a robot).",
    ]);
    expect(runTitle({ ...RUN, pose_error: error, physics: "python" })).toBe(
      `vexsim run robot.yaml --program tour.py\n\n${poseErrorText({ ...RUN, pose_error: error })}\n\nSimulated with the Python physics step\n\nOpen this run to play it back`,
    );
  });

  it("tells what the run was told from what nobody measured on a robot", () => {
    const assumes = { "motor.zero_voltage": "brake_mode", "thermal.initial_c": "45", "thermal_5_5w.initial_c": "45", "sensor.preset": "default (legacy)", rules: "override" };
    expect(told({ assumes })).toBe("Sensor preset: default (legacy); motor rules: override; motors at the start: 45 °C");
    expect(assumed({ assumes })).toBe("Assuming motor.zero_voltage: brake_mode (not measured on a robot)");
    expect(told({ assumes: { ...assumes, "thermal_5_5w.initial_c": "30" } })).toContain("motors at the start: 45 °C; 5.5W motors at the start: 30 °C");
    expect([told({ assumes: { "motor.zero_voltage": "brake_mode" } }), assumed({ assumes: { rules: "override" } }), told({})]).toEqual([null, null, null]);
  });

  it("says how long heat held a motor back, and that it held none", () => {
    expect([heatText({ ...RUN, derated_s: 3.24 }), heatText({ ...RUN, derated_s: 0 }), heatText(RUN)]).toEqual(["Its motors' heat held one or more back for 3.2 s", "No motor was held back by its heat", null]);
  });
});
