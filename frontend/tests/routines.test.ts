import { describe, expect, it } from "vitest";
import type { RoutineInfo, WorkspaceItem } from "../src/protocol";
import { exportsRoutes, inProject, plain, routeProject, routineStart, routineTitle, unsavedNote, unsavedRoutes } from "../src/routines";

const left40: RoutineInfo = { name: "left40", line: 12, source: "src/autons.cpp", start: [-60, 24.5, 0] };

describe("a project's routines", () => {
  it("names a project's files as the workspace does", () => {
    expect(inProject("examples/pros_projects/lemlib_template", "include/custom/auton.hpp")).toBe("examples/pros_projects/lemlib_template/include/custom/auton.hpp");
    expect(inProject(".", "include/custom/auton.hpp")).toBe("include/custom/auton.hpp"); // a project that is the folder
    expect(routeProject("examples/pros_projects/lemlib_template/routes/left_start.yaml")).toBe("examples/pros_projects/lemlib_template");
    expect(routeProject("routes/skills.yaml")).toBe(".");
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

  it("says which of a project's routes an export takes as last saved, their tabs' changes not saved", () => {
    const project = "examples/pros_projects/lemlib_template";
    const unsaved = [`${project}/routes/left_start.yaml`, "examples/pros_projects/other/routes/x.yaml", `${project}/routes/right.yaml`];
    expect(unsavedRoutes(project, unsaved)).toEqual(["routes/left_start.yaml", "routes/right.yaml"]);
    expect(unsavedRoutes(".", ["routes/skills.yaml", `${project}/routes/left_start.yaml`])).toEqual(["routes/skills.yaml"]); // a project that is the folder
    expect(unsavedRoutes(project, [])).toEqual([]);
    expect(unsavedNote([])).toBe("");
    expect(unsavedNote(["routes/left_start.yaml"])).toBe("routes/left_start.yaml has changes not saved: it's exported as it was last saved. Save it first to export them.");
    expect(unsavedNote(["routes/a.yaml", "routes/b.yaml", "routes/c.yaml"])).toBe(
      "routes/a.yaml, routes/b.yaml and routes/c.yaml have changes not saved: they're exported as they were last saved. Save them first to export the changes.",
    );
  });
});

describe("what Export routes… offers", () => {
  const item = (kind: WorkspaceItem["kind"], path: string, more: Partial<WorkspaceItem> = {}): WorkspaceItem => ({ kind, path, name: path, detail: "", problem: "", ...more });
  it("offers a project's YAML routes, but not an FBLib project's routines, which are its C++ already", () => {
    const lemlib = item("project", "team", { libraries: ["lemlib"] });
    const fblib = item("project", "fb", { libraries: ["fblib"] });
    const both = item("project", "both", { libraries: ["lemlib", "fblib"] });
    const items = [
      lemlib, fblib, both,
      item("route", "team/routes/left.yaml"),
      item("route", "fb/src/auton.cpp", { routine: "Left 2 pin" }), // (a routine: its file, by its name)
      item("route", "fb/routes/old.yaml", { problem: "library: an FBLib route" }),
      item("route", "both/routes/left.yaml"),
    ]; // prettier-ignore
    expect(exportsRoutes(lemlib, items)).toBe(true);
    expect(exportsRoutes(fblib, items)).toBe(false); // (an old FBLib route there says to convert it)
    expect(exportsRoutes(both, items)).toBe(true); // its LemLib routes
    expect(exportsRoutes(fblib, items.filter((i) => !i.path.endsWith(".yaml")))).toBe(false);
    expect(exportsRoutes(item("project", "team", { libraries: ["lemlib"] }), [item("route", "team/src/auton.cpp", { routine: "x" })])).toBe(false);
  });
});
