import { describe, expect, it } from "vitest";
import { fileBadge, loggerSays, wroteSays } from "../src/autoncheck";
import type { ProjectLogger, RoutineFile } from "../src/protocol";
import { parseEnv } from "../src/runform";

function logger(states: RoutineFile["state"][], starts: boolean, project = "examples/pros_projects/auton"): ProjectLogger {
  const paths = [`${project}/include/vexsim_log.hpp`, `${project}/src/vexsim_log.cpp`];
  return { project, files: states.map((state, i) => ({ path: paths[i], state })), starts, lemlib: false, main_cpp: "", wrote: [] };
}

describe("vexsim's logger in the competition code", () => {
  it("says it's there when both files are vexsim's and the code starts a log", () => {
    expect(loggerSays(logger(["same", "same"], true))).toEqual({ ok: true, text: "vexsim's logger is in auton, and its code starts a log." });
  });

  it("says what's missing: the files, or the call that starts a log", () => {
    expect(loggerSays(logger(["new", "new"], false)).text).toBe("vexsim's logger isn't in auton yet: add it, then log from src/main.cpp as below.");
    const quiet = loggerSays(logger(["same", "same"], false));
    expect(quiet.ok).toBe(false);
    expect(quiet.text).toContain("its code never starts a log (vexsim_log::start, in src/)");
    expect(loggerSays(logger(["same", "different"], true)).text).toContain("isn't vexsim's as it is now: adding it again writes vexsim's over it");
    expect(loggerSays(logger(["same", "new"], true)).text).toBe("Part of vexsim's logger is in auton: add it again for the rest.");
  });

  it("names the workspace itself as this project", () => {
    expect(loggerSays(logger(["new", "new"], false, ".")).text).toContain("isn't in this project yet");
  });

  it("badges each file by what adding it does", () => {
    expect(["new", "same", "different"].map((s) => fileBadge(s as RoutineFile["state"]))).toEqual(["new", "already there", "replaces what's there"]);
  });

  it("says what adding it wrote", () => {
    expect(
      wroteSays([
        { path: "auton/include/vexsim_log.hpp", state: "same" },
        { path: "auton/src/vexsim_log.cpp", state: "updated" },
      ]),
    ).toBe("Added: src/vexsim_log.cpp (updated).");
    expect(wroteSays([{ path: "a/include/vexsim_log.hpp", state: "same" }])).toBe("It was there already: nothing to write.");
  });
});

describe("the program's environment, as the check takes it", () => {
  it("reads KEY=VALUE lines as the run bar does", () => {
    expect(parseEnv("VEXSIM_TRACKING=odom\n\n  VEXSIM_AUTON=Left 40  \nEMPTY=")).toEqual({ VEXSIM_TRACKING: "odom", VEXSIM_AUTON: "Left 40", EMPTY: "" });
    expect(parseEnv("")).toEqual({});
  });

  it("says which line isn't one", () => {
    expect(() => parseEnv("VEXSIM_TRACKING=odom\nodom")).toThrow('environment lines are KEY=VALUE, not "odom"');
    expect(() => parseEnv("=odom")).toThrow('not "=odom"');
  });
});
