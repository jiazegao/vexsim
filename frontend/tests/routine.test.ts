import { describe, expect, it } from "vitest";
import { formatPlace, parsePlace } from "../src/address";
import type { FblibApiInfo, FblibFieldInfo, FblibMotionInfo, RouteData, RouteFunctionInfo, RouteStepData } from "../src/protocol";
import type { Dragged } from "../src/route";
import { plan, travelHeading, travelRadians, withDrag } from "../src/route";
import {
  callDropEdits,
  callHandles,
  drawnRoute,
  drawnStep,
  motionsOf,
  motionTitle,
  newRoutineStep,
  pathAdvice,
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

// ...and what an FBLib has since it gained planned motions, pure pursuit and the rest (its
// params structs' fields that the plan reads)
const has = (name: string, fallback: number | boolean | string | null): FblibFieldInfo => ({ key: name, struct: "Params", name, type: "float", kind: "number", default: fallback, default_text: String(fallback), help: "", hidden: false, enum: null });
const PATH = [has("forwards", true), has("endHeading", null), has("smooth", false)];
const NEWER: FblibApiInfo = {
  ...API,
  motions: [
    ...API.motions.filter((m) => m.name !== "moveThrough"),
    { ...motion("moveThrough", "move", "path"), fields: PATH },
    { ...motion("swingToPoint", "swing", "point"), fields: [has("direction", "SHORTEST"), has("offset", 0)] },
    { ...motion("movePurePursuit", "move", "path"), fields: PATH },
    { ...motion("movePlanned", "move", "path"), fields: PATH },
    { ...motion("movePlannedArc", "move", "arc"), fields: [has("forwards", true)] },
    { ...motion("movePlannedDistance", "move", "distance"), fields: [has("forwards", true)] },
    { ...motion("settleAt", "settle", "point"), fields: [has("targetTolerance", 0.5), has("heading", null)] },
  ],
  wait_turned: true,
  drive_model: true,
};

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
    // moveRAMSETE's poses: a line ahead, each with the way it drives there (radians from +x)
    expect(newRoutineStep("moveRAMSETE", at, API)).toEqual({ moveRAMSETE: [[0, 0, 1.5708], [0, 24, 1.5708]], timeout: 2900 });
    expect(newRoutineStep("moveRAMSETE", [57, 6.75, 270], API)).toMatchObject({ moveRAMSETE: [[57, 6.8, 3.1416], [33, 6.8, 3.1416]] });
  });

  it("can make a step of every motion it offers", () => {
    const offered = routineStepOptions(NEWER, []).map((o) => o.kind);
    expect(offered).toEqual(expect.arrayContaining(motionsOf(NEWER).map((m) => m.name)));
    for (const kind of offered) expect(newRoutineStep(kind, [0, 0, 0], NEWER), kind).not.toBeNull();
    expect(newRoutineStep("runMotion", [0, 0, 0], NEWER)).toBeNull(); // (only code can call it: not offered)
  });

  it("draws each step as the FBLib motion of its shape; code, and a target that's code, only a run places", () => {
    expect(drawnStep(step("moveToPoint", [24, 0], { options: { forwards: false, maxSpeed: 60 } }), API)).toMatchObject({ kind: "move_to_point", options: { forwards: false } });
    expect(drawnStep(step("turnToPoint", [24, 24], { options: { offset: 180, direction: "CW" } }), API).options).toEqual({ offset: 180, direction: "cw" });
    expect(drawnStep(step("moveRAMSETE", [], { code: { target: "path" } }), API).kind).toBe("invalid");
    expect(drawnStep(step("moveToPoint", [], { code: { "target[0]": "BACK_X" } }), API).kind).toBe("invalid");
    expect(drawnStep(step("code", [], { text: "if (x) {}" }), API).kind).toBe("invalid");
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [step("moveToPoint", [24, 0]), step("turnToHeading", [180])] };
    const planned = plan(drawnRoute(route, API), [], 12);
    expect(planned.map((p) => p.pose.map((v) => Math.round(v)))).toEqual([
      [24, 0, 90],
      [24, 0, 180],
    ]);
  });

  it("draws moveRAMSETE along its poses, ending at the last, facing the way it drives there", () => {
    const poses = [0, 0, 0, 24, 0, 0, 24, 24, Math.PI / 2];
    const ends = (options: RouteStepData["options"]) => {
      const route: RouteData = { name: "Left", library: "fblib", start: [-2, 0, 90], robot: null, field: null, functions: [], steps: [step("moveRAMSETE", poses, { options })] };
      return plan(drawnRoute(route, API), [], 12)[0];
    };
    expect(ends({}).path).toEqual([[-2, 0], [0, 0], [24, 0], [24, 24]]);
    expect(ends({}).pose.map((v) => Math.round(v))).toEqual([24, 24, 0]);
    expect(ends({ forwards: false }).pose.map((v) => Math.round(v))).toEqual([24, 24, 180]); // its back leads
    expect(ends({}).known).toBe(true);
  });

  it("follows a pose of moveRAMSETE's list as it's dragged, and the way it drives there, and writes each by itself", () => {
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps: [step("moveRAMSETE", [0, 0, 0, 24, 0, 0, 24, 24, 1.5708])] };
    const drawn = drawnRoute(route, API);
    const moved: Dragged = { grip: { kind: "waypoint", index: 0, point: 1 }, value: [30, 6] };
    expect(withDrag(drawn, moved).steps[0].target).toEqual([0, 0, 0, 30, 6, 0, 24, 24, 1.5708]);
    expect(routineDropEdit(route, drawn, moved)).toEqual({ op: "set", location: "steps[0].moveRAMSETE[1]", value: [30, 6] });
    // turned to a heading of 45 (clockwise from +y): 45 degrees counter-clockwise from +x too
    const turned: Dragged = { grip: { kind: "pose-heading", index: 0, point: 1 }, value: [45] };
    expect(withDrag(drawn, turned).steps[0].target).toEqual([0, 0, 0, 24, 0, 0.7854, 24, 24, 1.5708]);
    expect(routineDropEdit(route, drawn, turned)).toEqual({ op: "set", location: "steps[0].moveRAMSETE[1][2]", value: 0.7854 });
    for (const heading of [0, 45, 90, 180, 270, 345]) expect(Math.round(travelHeading(travelRadians(heading))) % 360).toBe(heading);
  });

  it("offers what FBLib gained, and an FBLib without it doesn't have it offered", () => {
    const ids = (api: FblibApiInfo) => routineStepOptions(api, []).map((o) => o.id);
    expect(ids(NEWER)).toEqual(expect.arrayContaining(["swingToPoint", "movePurePursuit", "movePlanned", "movePlannedArc", "movePlannedDistance", "settleAt", "wait_until_turned"]));
    expect(routineStepOptions(NEWER, []).find((o) => o.id === "wait_until_turned")?.detail).toBe("chassis.waitUntilTurned(degrees)");
    expect(ids(API)).not.toContain("wait_until_turned");
    expect(ids(API)).not.toContain("movePlanned");
    const at = [10, 0, 0] as const;
    const made = (kind: string) => newRoutineStep(kind, at, NEWER);
    expect(made("movePlannedArc")).toEqual({ movePlannedArc: [18, 90], timeout: 2600 });
    expect(made("movePlannedDistance")).toMatchObject({ movePlannedDistance: 24 });
    expect(made("swingToPoint")).toMatchObject({ swingToPoint: [10, 24], side: "left" });
    expect(made("settleAt")).toMatchObject({ settleAt: [10, 0] }); // where it is: to put right what's left there
    expect((made("movePlanned") as { movePlanned: number[][] }).movePlanned).toHaveLength(2);
    expect((made("movePurePursuit") as { movePurePursuit: number[][] }).movePurePursuit).toHaveLength(2);
    expect(made("wait_until_turned")).toEqual({ wait_until_turned: 45 });
  });

  // The same steps as tests/test_fblib.py's GAINED, which holds FBLib's dry run of them to these ends
  it("draws each motion FBLib gained to where FBLib ends it", () => {
    const steps = [
      step("movePlannedArc", [18, 90]),
      step("movePlannedArc", [18, 90], { options: { forwards: false } }),
      step("movePlannedDistance", [-12]),
      step("movePlannedDistance", [6], { options: { forwards: false } }),
      step("movePlanned", [-30, 12, -24, 36], { options: { forwards: false, endHeading: 180, smooth: true } }),
      step("settleAt", [-24, 35], { options: { heading: 180 } }),
      step("movePurePursuit", [-12, 12, -12, -12]),
      step("moveThrough", [-6, 12, 12, 24], { options: { forwards: false, endHeading: 270 } }),
      step("wait_until_turned", [45]),
    ];
    const route: RouteData = { name: "Gained", library: "fblib", start: [-48, -48, 0], robot: null, field: null, functions: [], steps };
    const planned = plan(drawnRoute(route, NEWER), [], 12);
    expect(planned.map((p) => p.pose.map((v) => +v.toFixed(6) + 0))).toEqual([
      [-30, -30, 90],
      [-48, -12, 180],
      [-48, 0, 180],
      [-48, 6, 180],
      [-24, 36, 180],
      [-24, 35, 180],
      [-12, -12, 180],
      [12, 24, 270],
      [12, 24, 270],
    ]);
    expect(planned.every((p) => p.known)).toBe(true);
    // settling on a point nearer than its params' tolerance, it stays facing the way it was
    const settled = (options: RouteStepData["options"]) => plan(drawnRoute({ ...route, steps: [step("settleAt", [-47.3, -48], { options })] }, NEWER), [], 12)[0].pose[2];
    expect([settled({}), settled({ targetTolerance: 1 })]).toEqual([90, 0]);
    // each point there is drags, and is written where the routine has it
    const drawn = drawnRoute(route, NEWER);
    const drop = (grip: Dragged["grip"]) => routineDropEdit(route, drawn, { grip, value: [1, 2] });
    expect(drop({ kind: "waypoint", index: 4, point: 1 })).toEqual({ op: "set", location: "steps[4].movePlanned[1]", value: [1, 2] });
    expect(drop({ kind: "waypoint", index: 6, point: 0 })).toEqual({ op: "set", location: "steps[6].movePurePursuit[0]", value: [1, 2] });
    expect(drop({ kind: "target", index: 5 })).toEqual({ op: "set", location: "steps[5].settleAt", value: [1, 2] });
  });

  it("says which points of a path FBLib leaves out, where its paths leave any out", () => {
    const route: RouteData = {
      name: "Near", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [],
      steps: [step("movePlanned", [1, 0, 24, 12, 24.1, 12.1, 48, 0]), step("moveThrough", [48.5, 0, 60, 12])],
    };
    const said = (api: FblibApiInfo, of: RouteData = route) => {
      const drawn = drawnRoute(of, api);
      return [0, 1].flatMap((k) => pathAdvice(of, drawn, plan(drawn, [], 12), k));
    };
    expect(said(NEWER)).toEqual([
      { location: "movePlanned[0]", message: "1.0 in from where the robot is then (less than 1.5), so it's left out" },
      { location: "movePlanned[2]", message: "0.1 in from point 2 (less than 0.5), so point 2 stands for both" },
      { location: "moveThrough[0]", message: "0.5 in from where the robot is then (less than 1.5), so it's left out" },
    ]);
    expect(said(API)).toEqual([]); // (its path goes through each)
    // with no setPose of its own, where it starts isn't known here
    expect(said(NEWER, { ...route, start_written: false }).map((a) => a.location)).toEqual(["movePlanned[2]"]);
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

  it("draws a step dashed, as its target alone says, where its params are code: only a run knows how it goes", () => {
    const fast = { name: "params", type: "const Params&", kind: "struct", enum: null, default: "{}", struct: "Params" } as const;
    const api: FblibApiInfo = { ...NEWER, motions: NEWER.motions.map((m) => ({ ...m, params: [...m.params, fast] })) };
    const coded = (kind: string, target: number[], code: Record<string, string>) => {
      const steps = [step(kind, target, { code }), step("wait", [100])];
      const route: RouteData = { name: "Coded", library: "fblib", start: [0, 0, 0], robot: null, field: null, functions: [], steps };
      const drawn = drawnRoute(route, api);
      return { drawn, first: plan(drawn, [], 12)[0], ran: plan(drawn, [], 12, [[1, 2, 3], null])[0] };
    };
    const NOWHERE = { pose: [0, 0, 0], path: [], known: false };
    const params = { params: "FAST" };
    // backwards or not, an arc or a distance goes the one way or the other
    expect(coded("movePlannedArc", [18, 90], params).first).toMatchObject(NOWHERE);
    expect(coded("movePlannedDistance", [24], { forwards: "BACK" }).first).toMatchObject(NOWHERE);
    // a path, a settling or a swing ends by its target, which still drags; a run then says where
    for (const [kind, target, code] of [["movePlanned", [0, 24], params], ["settleAt", [1, 1], { heading: "EAST" }], ["swingToPoint", [0, 24], params]] as const) {
      const { drawn, first, ran } = coded(kind, [...target], code);
      expect(first.known, kind).toBe(false);
      expect(first.path.length, kind).toBeGreaterThan(1);
      expect(ran, kind).toMatchObject({ pose: [1, 2, 3], path: [], ran: true });
      expect(drawn.steps[0].kind, kind).not.toBe("invalid");
    }
    // speeds don't move where it goes, and a turn's way round isn't drawn
    expect(coded("movePlanned", [0, 24], { maxVelocity: "SLOW", timeout: "LONG" }).first.known).toBe(true);
    expect(coded("turnToHeading", [90], { direction: "WAY" }).first).toMatchObject({ pose: [0, 0, 90], known: true });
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
    expect(callHandles(route.steps, [moveTo])).toEqual([{ point: [35, 14], faces: false, turns: false }, null]);
    const dragged = { grip: { kind: "target" as const, index: 0 }, value: [40.04, 12] };
    expect(withCallDrag(route, [moveTo], dragged)?.steps[0].args).toEqual({ x: 40.04, y: 12, ms: 500 });
    expect(callDropEdits(route, [moveTo], dragged)).toEqual([
      { op: "set", location: "steps[0].args.x", value: 40 },
      { op: "set", location: "steps[0].args.y", value: 12 },
    ]);
    expect(callDropEdits(route, [{ ...moveTo, hint: null }], dragged)).toBeNull();
  });

  it("drags the point a call's turn faces, and the heading another turns to", () => {
    const number = (name: string) => ({ name, type: "float", kind: "number", default: null, value: null }) as RouteFunctionInfo["params"][number];
    const fn = (name: string, params: string[], hint: RouteFunctionInfo["hint"]): RouteFunctionInfo => ({ name, header: "a.hpp", line: 1, declaration: "", params: params.map(number), required: params.length, hint, hint_problem: null });
    const functions = [fn("turnToPoint", ["x", "y"], { motion: "turn_to_point", args: ["x", "y"] }), fn("turnToHeading", ["theta"], { motion: "turn_to_heading", args: ["theta"] }), fn("faceNorth", [], { motion: "turn_to_heading", args: [0] })];
    const steps = [step("call", [], { function: "turnToPoint", args: { x: 47.5, y: 23.5 } }), step("call", [], { function: "turnToHeading", args: { theta: 250 } }), step("call", [], { function: "faceNorth" }), step("call", [], { function: "turnToHeading", args: {}, code: { "args.theta": "HOME" } })];
    const route: RouteData = { name: "Left", library: "fblib", start: [0, 0, 90], robot: null, field: null, functions: [], steps };
    expect(callHandles(steps, functions)).toEqual([{ point: [47.5, 23.5], faces: true, turns: false }, { point: null, faces: false, turns: true }, null, null]);
    const turned = { grip: { kind: "heading" as const, index: 1 }, value: [265] };
    expect(withCallDrag(route, functions, turned)?.steps[1].args).toEqual({ theta: 265 });
    expect(callDropEdits(route, functions, turned)).toEqual([{ op: "set", location: "steps[1].args.theta", value: 265 }]);
    expect(callDropEdits(route, functions, { ...turned, grip: { kind: "heading", index: 2 } })).toBeNull();
  });
});
