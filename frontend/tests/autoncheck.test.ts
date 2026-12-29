import { describe, expect, it } from "vitest";
import { checkLines, checkRequest, fileBadge, isRoutineLog, loggerSays, notRoutineLogs, outsideWorkspace, poseText, wroteSays } from "../src/autoncheck";
import type { AutonCheckResult, ProjectLogger, RoutineFile, RunFile, RunRecord, WorkspaceItem } from "../src/protocol";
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

describe("a run's log to check", () => {
  const file = { path: ".vexsim/runs/20261207-101500-ab12/sd/vexsim_0001_left_40.csv", detail: "robot log: Left 40" } as RunFile;
  const asked = (spec: Partial<RunRecord["spec"]>) => checkRequest({ spec: { robot: "robot.yaml", ...spec } } as RunRecord, file, 3);

  it("asks for what the run ran: its project, routine, field and environment", () => {
    expect(asked({ program: "projects/left", routine: "left40", field: "field.yaml", env: { TRACKING: "odom", SIDE: "a=b" } })).toEqual({
      id: 3,
      log: file.path,
      detail: "robot log: Left 40",
      project: "projects/left",
      routine: "left40",
      field: "field.yaml",
      env: "TRACKING=odom\nSIDE=a=b",
    });
  });

  it("leaves what the run didn't say to the page, and names a project by its folder", () => {
    expect(asked({ program: "projects/left/project.pros" })).toMatchObject({ project: "projects/left", routine: "", field: "", env: "" });
    expect(asked({ program: "project.pros" }).project).toBe("."); // the workspace itself
    expect(asked({ program: "." }).project).toBe(".");
  });
});

describe("a routine's logs, for the check", () => {
  const item = (path: string, kind: WorkspaceItem["kind"], detail: string): WorkspaceItem => ({ kind, path, name: path.split("/").at(-1)!, detail, problem: "" });
  const items = [
    item("calibration/auton/vexsim_0001_left_40.csv", "robotlog", "robot log: Left 40"),
    item("calibration/auton/vexsim_0002_push.csv", "robotlog", "calibration log: push, run 2"),
    item("calibration/auton/vexsim_0003_x.csv", "log", "telemetry log"),
    item("logs/run.txt", "robotlog", "robot log, in terminal output"),
  ];

  it("takes a robot log of the competition code's, not a calibration program's test", () => {
    expect(items.map(isRoutineLog)).toEqual([true, false, false, true]);
  });

  it("names each file copied in from the card that isn't one, with what it is", () => {
    const copied = [...items.slice(0, 3).map((i) => i.path), "calibration/auton/vexsim_0004_cut.csv"];
    expect(notRoutineLogs(copied, items)).toEqual([
      "vexsim_0002_push.csv (calibration log: push, run 2)",
      "vexsim_0003_x.csv (telemetry log)",
      "vexsim_0004_cut.csv (not a log vexsim reads)",
    ]);
    expect(notRoutineLogs([items[0].path], items)).toEqual([]);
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

describe("a check's lines, as its report.md says them", () => {
  const result = {
    start: [60, 0, 0],
    sims: [
      { seed: 0, end: [46.86, 21.52, 204.8] },
      { seed: 1, end: [46.58, 21.66, 204.9] },
    ],
    runs: [{}, {}],
    end_off: [1.234, -0.46],
    sim_spread: [0.31, 0.45],
    real_spread: [0.8, 1.2],
  } as unknown as AutonCheckResult;

  it("says where the simulated runs started, how far the real end is, and each set's spread", () => {
    expect(checkLines(result)).toEqual([
      "Simulated from 60.00, 0.00 in, 0.0° (the routine's setPose), 2 times, each until the robot was still after the period ended.",
      "The real end (the runs' mean) is 1.23 in and -0.5° from the simulated one.",
      "The simulated runs end within 0.31 in and 0.5° of their mean; the real ones within 0.80 in and 1.2° of theirs.",
    ]);
  });

  it("knows a log named by its full path, as a check made at a terminal may name it, as outside the workspace", () => {
    expect(["logs/vexsim_0001_left_40.csv", "calibration/auton/vexsim_0002_left_40.csv"].map(outsideWorkspace)).toEqual([false, false]);
    const outside = ["/media/team/VEX/vexsim_0001_left_40.csv", "E:/vexsim_0007_left_40.csv", "E:\\vexsim_0007_left_40.csv", "../card/vexsim_0001_left_40.csv"];
    expect(outside.map(outsideWorkspace)).toEqual([true, true, true, true]);
  });

  it("leaves out what a check of one run doesn't have", () => {
    const one = { ...result, runs: [{}], end_off: [0.5, 2], real_spread: null, start: null } as unknown as AutonCheckResult;
    expect(checkLines(one)).toEqual(["The real end is 0.50 in and +2.0° from the simulated one.", "The simulated runs end within 0.31 in and 0.5° of their mean."]);
    expect(poseText([46.858, 21.5, 204.84])).toBe("46.86, 21.50 in, 204.8°");
  });
});
