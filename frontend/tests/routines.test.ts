import { describe, expect, it } from "vitest";
import type { RoutineInfo } from "../src/protocol";
import { inProject, plain, routeProject, routineStart, routineTitle } from "../src/routines";

const left40: RoutineInfo = { name: "left40", line: 12, source: "src/autons.cpp", start: [-60, 24.5, 0] };

describe("a project's routines", () => {
  it("names a project's files as the workspace does", () => {
    expect(inProject("examples/pros_projects/1239e_2026-27", "include/custom/auton.hpp")).toBe("examples/pros_projects/1239e_2026-27/include/custom/auton.hpp");
    expect(inProject(".", "include/custom/auton.hpp")).toBe("include/custom/auton.hpp"); // a project that is the folder
    expect(routeProject("examples/pros_projects/1239e_2026-27/routes/left_start.yaml")).toBe("examples/pros_projects/1239e_2026-27");
    expect(routeProject("routes/left_2_pin.yaml")).toBe(".");
  });

  it("says where a routine starts, as the run bar takes it and with LemLib's θ", () => {
    expect(routineStart(left40)).toBe("(-60, 24.5) facing 0° (LemLib θ 90°)");
    expect(routineStart({ ...left40, start: [12, -36, -90] })).toBe("(12, -36) facing -90° (LemLib θ 180°)");
    expect(routineStart({ ...left40, start: null })).toBeNull();
    expect(plain(1 / 3)).toBe("0.3333");
    expect(plain(2.5)).toBe("2.5");
  });

  it("titles a routine's option with its file and its start", () => {
    expect(routineTitle(left40)).toBe("src/autons.cpp: starts at (-60, 24.5) facing 0° (LemLib θ 90°)");
    expect(routineTitle({ ...left40, start: null })).toBe("src/autons.cpp");
    expect(routineTitle({ ...left40, source: null })).toBe("vexsim can't tell which file defines it");
  });
});
