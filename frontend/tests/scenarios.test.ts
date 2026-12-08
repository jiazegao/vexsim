import { describe, expect, it } from "vitest";
import { fileStem, newRobotPath, robotFolder } from "../src/design";
import { newScenarioPath, SCENARIO_TASKS, startingWith } from "../src/scenarios";

describe("a new benchmark scenario", () => {
  it("goes beside the other scenarios, named for its name, never over a file", () => {
    const scenarios = ["examples/scenarios/s_curve.yaml", "examples/scenarios/pose_approach.yaml", "mine.yaml"];
    expect(newScenarioPath(scenarios, "Turn under a shove", [])).toBe("examples/scenarios/turn_under_a_shove.yaml");
    expect(newScenarioPath(scenarios, "S curve", scenarios)).toBe("examples/scenarios/s_curve_2.yaml");
    expect(newScenarioPath([], "Turn", [])).toBe("scenarios/turn.yaml"); // the workspace's first
    expect(newScenarioPath([], "#!", [])).toBe("scenarios/scenario.yaml"); // nothing to name it from
  });

  it("starts from the run form's robot and field where it can", () => {
    expect(startingWith(["a.yaml", "b.yaml"], "b.yaml")).toBe("b.yaml");
    expect(startingWith(["a.yaml", "b.yaml"], "gone.yaml")).toBe("a.yaml");
    expect(startingWith([], "gone.yaml")).toBe("");
  });

  it("offers every task a scenario can be", () => {
    expect(SCENARIO_TASKS.map(([task]) => task)).toEqual(["move_to_point", "move_to_pose", "turn_to_heading", "drive", "follow"]);
  });

  it("leaves a new robot's file as it was", () => {
    expect(fileStem("#!")).toBe("robot");
    expect(robotFolder([])).toBe("robots");
    expect(newRobotPath("", "Bot", ["bot.yaml"])).toBe("bot_2.yaml");
  });
});
