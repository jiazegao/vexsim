import { describe, expect, it } from "vitest";
import type { PreferencesInfo } from "../src/protocol";
import { changedFrom, compilerToCheck, draftOf, emptySettings, FIELDS, parallelCompiles, STEPS, shownValue } from "../src/toolchain";

const VARIABLES = { cxx: "VEXSIM_CXX", lemlib_source: "VEXSIM_LEMLIB_SOURCE", lemlib_version: "VEXSIM_LEMLIB_VERSION", step: "VEXSIM_STEP", pros: "VEXSIM_PROS" };

function info(saved: PreferencesInfo["saved"], environment: Record<string, string> = {}): PreferencesInfo {
  return { saved, environment, variables: VARIABLES, file: "/home/me/.cache/vexsim/preferences.json" };
}

describe("the Toolchain card", () => {
  it("has a box for each setting the server keeps", () => {
    expect(FIELDS.map((f) => f.key)).toEqual(Object.keys(VARIABLES));
    expect(draftOf(info({ step: "python" }))).toEqual({ ...emptySettings(), step: "python" });
  });

  it("offers every physics step VEXSIM_STEP takes, the check said to be slow", () => {
    expect(STEPS.map(([step]) => step)).toEqual(["", "python", "compiled", "check"]);
    expect(STEPS.find(([step]) => step === "check")?.[1]).toMatch(/compared at every step \(slow/);
  });

  it("shows a setting the environment set as it is, with the variable that set it", () => {
    const found = info({ cxx: "g++-15" }, { cxx: "g++-14" });
    const draft = draftOf(found);
    expect(shownValue(found, draft, "cxx")).toEqual({ value: "g++-14", setBy: "VEXSIM_CXX" });
    expect(shownValue(found, { ...draft, pros: "/opt/pros" }, "pros")).toEqual({ value: "/opt/pros", setBy: null });
  });

  it("knows when the draft isn't what's saved", () => {
    const found = info({ lemlib_version: "0.5.6" });
    expect(changedFrom(found, draftOf(found))).toBe(false);
    expect(changedFrom(found, { ...draftOf(found), lemlib_version: "0.5.6 " })).toBe(false); // (as it would be saved)
    expect(changedFrom(found, { ...draftOf(found), step: "compiled" })).toBe(true);
  });

  it("checks the compiler in the box, unless the environment named one", () => {
    const found = info({});
    expect(compilerToCheck(found, { ...emptySettings(), cxx: " g++-15 " })).toBe("g++-15");
    expect(compilerToCheck(found, emptySettings())).toBeNull(); // the one builds use
    expect(compilerToCheck(info({}, { cxx: "g++-14" }), { ...emptySettings(), cxx: "g++-15" })).toBeNull();
    expect(compilerToCheck(null, emptySettings())).toBeNull();
  });

  it("takes parallel compiles as a whole number from 1 to 64, or one per core", () => {
    expect(parallelCompiles("")).toEqual({ workers: null });
    expect(parallelCompiles(" 4 ")).toEqual({ workers: 4 });
    for (const bad of ["0", "65", "2.5", "four"]) expect(parallelCompiles(bad)).toHaveProperty("error");
  });
});
