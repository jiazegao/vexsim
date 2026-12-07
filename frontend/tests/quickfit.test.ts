import { describe, expect, it } from "vitest";
import { fitList, parameterGroups, parameterValue } from "../src/calibration";
import type { FitParameter } from "../src/protocol";

const p = (name: string, value = 1, overridden = false): FitParameter => ({ name, value, overridden });
const DEFAULTS = [p("wheel.omni.longitudinal_mu"), p("wheel.omni.lateral_mu"), p("wheel.omni.rolling_resistance")];

describe("the quick fit's parameters", () => {
  it("fits the default ones when nothing is unticked or added", () => {
    expect(fitList(DEFAULTS, [], [])).toBeNull();
  });

  it("fits those left ticked, then those added, once each", () => {
    expect(fitList(DEFAULTS, ["wheel.omni.lateral_mu"], [])).toEqual(["wheel.omni.longitudinal_mu", "wheel.omni.rolling_resistance"]);
    expect(fitList(DEFAULTS, [], ["motor.free_current_a"])).toEqual([
      "wheel.omni.longitudinal_mu",
      "wheel.omni.lateral_mu",
      "wheel.omni.rolling_resistance",
      "motor.free_current_a",
    ]);
    expect(fitList(DEFAULTS, DEFAULTS.map((d) => d.name), ["motor.free_current_a", "motor.free_current_a"])).toEqual(["motor.free_current_a"]);
    expect(fitList(DEFAULTS, ["motor.free_current_a"], ["motor.free_current_a"])).toBeNull(); // added, then unticked
    expect(fitList(DEFAULTS, DEFAULTS.map((d) => d.name), [])).toEqual([]); // nothing: the page won't start it
  });

  it("offers the others by group, in the server's order", () => {
    const groups = parameterGroups([p("motor.free_current_a"), p("motor.coulomb_fraction"), p("wheel.traction.mu"), p("battery.capacity_mah")]);
    expect(groups.map(([group, list]) => [group, list.map((x) => x.name)])).toEqual([
      ["motor", ["motor.free_current_a", "motor.coulomb_fraction"]],
      ["wheel.traction", ["wheel.traction.mu"]],
      ["battery", ["battery.capacity_mah"]],
    ]);
  });

  it("says each one's value now, and where it comes from", () => {
    expect(parameterValue(p("motor.free_current_a", 0.15))).toBe("0.15");
    expect(parameterValue(p("wheel.omni.lateral_mu", 0.123456, true))).toBe("0.1235, from the config");
  });
});
