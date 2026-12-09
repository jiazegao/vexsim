import { describe, expect, it } from "vitest";
import { formatPlace, parsePlace } from "../src/address";
import type { FblibApiInfo, FblibFieldInfo, FblibMotionInfo, RouteData, RouteFunctionInfo, RouteStepData } from "../src/protocol";
import { plan } from "../src/route";
import {
  callDropEdits,
  callTargets,
  drawnRoute,
  drawnStep,
  motionTitle,
  newRoutineStep,
  projectOfFile,
  routineDropEdit,
  routineKey,
  routineStepOptions,
  splitKey,
  tabTitle,
  withCallDrag,
} from "../src/routine";

// FBLib's API as a project's headers declare it (the part these need)
const motion = (name: string, kind: FblibMotionInfo["kind"], shape: FblibMotionInfo["shape"], code_only = false): FblibMotionInfo => ({
  name,
  kind,
  shape,
  code_only,
  params: [],
  fields: [],
});
const API: FblibApiInfo = {
  motions: [
    motion("moveToPoint", "move", "point"),
    motion("turnToPoint", "turn", "point"),
    motion("turnToHeading", "turn", "heading"),
    motion("swingToHeading", "swing", "heading"),
    motion("moveThrough", "move", "path"),
    motion("moveRAMSETE", "move", "poses"),
    motion("runMotion", "move", null, true),
  ],
  enums: { TurnDirection: ["CCW", "CW", "SHORTEST"] },
  pause: true,
  registration: true,
};

const step = (kind: string, target: number[], more: Partial<RouteStepData> = {}): RouteStepData => ({
  kind,
  library: "fblib",
  target,
  timeout: 1000,
  side: null,
  options: {},
  function: null,
  args: {},
  label: kind,
  ...more,
});

describe("an FBLib routine's editor", () => {
  it("is named by its file and its routine, and the address carries both", () => {
    const key = routineKey("src/robot/autons.cpp", "Left 5 pin AWP");
    expect(splitKey(key)).toEqual({ file: "src/robot/autons.cpp", routine: "Left 5 pin AWP" });
    expect(splitKey("project/routes/left.yaml")).toEqual({ file: "project/routes/left.yaml", routine: null });
    expect(tabTitle(key)).toBe("Left 5 pin AWP, in src/robot/autons.cpp");
    const address = formatPlace({ page: "edit", file: key });
    expect(address).toBe("#/edit?file=src/robot/autons.cpp&routine=Left%205%20pin%20AWP");
    expect(parsePlace(address)).toEqual({ page: "edit", file: key });
    expect(projectOfFile("fblib/src/robot/autons.cpp", [".", "fblib", "other"])).toBe("fblib");
    expect(projectOfFile("src/robot/autons.cpp", ["."])).toBe(".");
  });

  it("offers FBLib's motions as its headers declare them, the pauses and the file's functions", () => {
    const fn: RouteFunctionInfo = { name: "openClaw", header: "src/robot/autons.cpp", line: 3, declaration: "void openClaw(float degrees, int velocity = 127)", params: [], required: 0, hint: null, hint_problem: null };
    const options = routineStepOptions(API, [fn]);
    expect(options.map((o) => o.id)).toEqual(["moveToPoint", "turnToPoint", "turnToHeading", "swingToHeading", "moveThrough", "moveRAMSETE", "wait", "wait_until", "wait_until_done", "call:openClaw"]);
    expect(options[0]).toMatchObject({ title: "Move to point", detail: "chassis.moveToPoint", group: "FBLib" });
    expect(options.find((o) => o.id === "wait")?.detail).toBe("wait(ms)");
    expect(routineStepOptions({ ...API, pause: false }, []).find((o) => o.id === "wait")?.detail).toBe("pros::delay(ms)");
    expect(motionTitle("swingToHeading")).toBe("Swing to heading");
  });

  it("writes a new step by FBLib's names, its target from where the robot is", () => {
    const at = [0, 0, 0] as const; // facing +y
    expect(newRoutineStep("moveToPoint", at, API)).toMatchObject({ moveToPoint: [0, 24] });
    expect(newRoutineStep("turnToHeading", at, API)).toMatchObject({ turnToHeading: 90 });
    expect(newRoutineStep("swingToHeading", at, API)).toMatchObject({ side: "left" });
    const path = newRoutineStep("moveThrough", at, API) as Record<string, unknown>;
    expect((path.moveThrough as number[][]).length).toBe(2);
    expect(path.timeout).toBeGreaterThanOrEqual(1500);
    expect(newRoutineStep("wait", at, API)).toEqual({ wait: 250 });
    expect(newRoutineStep("wait_until_done", at, API)).toBe("wait_until_done");
    expect(newRoutineStep("moveRAMSETE", at, API)).toBeNull(); // (drawn from FBLib's plan alone)
  });

  it("draws each step as the FBLib motion of its shape; code, and a target that's code, only a run places", () => {
    expect(drawnStep(step("moveToPoint", [24, 0], { options: { forwards: false, maxSpeed: 60 } }), API)).toMatchObject({ kind: "move_to_point", options: { forwards: false } });
    expect(drawnStep(step("turnToPoint", [24, 24], { options: { offset: 180, direction: "CW" } }), API).options).toEqual({ offset: 180, direction: "cw" });
    expect(drawnStep(step("moveRAMSETE", [1, 2, 0]), API).kind).toBe("invalid");
    expect(drawnStep(step("moveToPoint", [], { code: { "target[0]": "BACK_X" } }), API).kind).toBe("invalid");
    expect(drawnStep(step("code", [], { text: "if (x) {}" }), API).kind).toBe("invalid");
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [step("moveToPoint", [24, 0]), step("turnToHeading", [180])] };
    const planned = plan(drawnRoute(route, API), [], 12);
    expect(planned.map((p) => p.pose.map((v) => Math.round(v)))).toEqual([
      [24, 0, 90],
      [24, 0, 180],
    ]);
  });

  it("draws a step with its params struct's defaults where it writes none, as FBLib's headers give them", () => {
    const field = (name: string, value: number | boolean | string | null, hidden = false): FblibFieldInfo => ({ key: name, struct: "BoomerangParams", name, type: "float", kind: "number", default: value, default_text: String(value), help: "", hidden, enum: null });
    const boomerang = { ...motion("moveBoomerang", "move", "pose"), fields: [field("forwards", true), field("lead", 0.5), field("leadDecay", 0), field("maxSpeed", 127)] };
    const turn = { ...motion("turnToPoint", "turn", "point"), fields: [field("direction", "SHORTEST"), field("offset", 0)] };
    const api: FblibApiInfo = { ...API, motions: [boomerang, turn] };
    expect(drawnStep(step("moveBoomerang", [24, 24, 0]), api).options).toEqual({ forwards: true, lead: 0.5 }); // (those the plan reads)
    expect(drawnStep(step("moveBoomerang", [24, 24, 0], { options: { lead: 0.2 } }), api).options).toEqual({ forwards: true, lead: 0.2 });
    expect(drawnStep(step("turnToPoint", [0, 24]), api).options).toEqual({ direction: "shortest", offset: 0 });
    // a boomerang is drawn with its own lead, not LemLib's move to a pose's (0.6)
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [step("moveBoomerang", [24, 24, 0])] };
    const ours = plan(drawnRoute(route, api), [], 12)[0].path;
    const lemlibs = plan(drawnRoute(route, { ...api, motions: [{ ...boomerang, fields: [] }] }), [], 12)[0].path;
    expect(ours).not.toEqual(lemlibs);
  });

  it("drops a drag where the routine writes its motion, by its own method name", () => {
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [step("moveThrough", [10, 0, 20, 10])] };
    const drawn = drawnRoute(route, API);
    expect(routineDropEdit(route, drawn, { grip: { kind: "waypoint", index: 0, point: 1 }, value: [22, 12] })).toEqual({ op: "set", location: "steps[0].moveThrough[1]", value: [22, 12] });
    expect(routineDropEdit(route, drawn, { grip: { kind: "start" }, value: [1, 2, 90] })).toEqual({ op: "set", location: "start", value: [1, 2, 90] });
  });

  it("drags a call's point where its function's comment says it goes, writing its arguments", () => {
    const moveTo: RouteFunctionInfo = {
      name: "moveTo",
      header: "src/robot/autons.cpp",
      line: 40,
      declaration: "void moveTo(float x, float y, uint32_t ms)",
      params: [
        { name: "x", type: "float", kind: "number", default: null, value: null },
        { name: "y", type: "float", kind: "number", default: null, value: null },
        { name: "ms", type: "uint32_t", kind: "integer", default: null, value: null },
      ],
      required: 3,
      hint: { motion: "point", args: ["x", "y"] },
      hint_problem: null,
    };
    const call = step("call", [], { function: "moveTo", args: { x: 35, y: 14, ms: 500 } });
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [call, step("wait", [100])] };
    expect(callTargets(route.steps, [moveTo])).toEqual([[35, 14], null]);
    const dragged = { grip: { kind: "target" as const, index: 0 }, value: [40.04, 12] };
    expect(withCallDrag(route, [moveTo], dragged)?.steps[0].args).toEqual({ x: 40.04, y: 12, ms: 500 });
    expect(callDropEdits(route, [moveTo], dragged)).toEqual([
      { op: "set", location: "steps[0].args.x", value: 40 },
      { op: "set", location: "steps[0].args.y", value: 12 },
    ]);
    expect(callDropEdits(route, [{ ...moveTo, hint: null }], dragged)).toBeNull();
  });
});
