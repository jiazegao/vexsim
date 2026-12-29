import { describe as group, expect, it } from "vitest";
import type { RouteData, RouteFunctionInfo, RouteStepData } from "../src/protocol";
import type { RouteDriveInfo } from "../src/protocol";
import { bearing, describe, dropEdit, infoOf, mergedPoints, MOTION_INFO, motionInfo, motionsOf, newRoutePath, newStep, numbersText, optionDefault, pathLength, plan, planAdvice, planStep, pointsOf, relativePath, rotateAbout, routeFileName, shortest, shortTimeout, stepValue, timeoutFor, turnAmount, withDrag, wrap360, tracker } from "../src/route";
import { MERGE, MERGE_START, pathPoints } from "../src/trajectory";
import FBLIB_PATHS from "./fixtures/fblib_paths.json";

function step(kind: string, target: number[], extra: Partial<RouteStepData> = {}): RouteStepData {
  return { kind, target, timeout: 1000, side: null, options: {}, function: null, args: {}, label: kind, ...extra };
}

function route(start: [number, number, number], steps: RouteStepData[]): RouteData {
  return { name: "test", start, robot: null, field: null, functions: [], steps };
}

const close = (actual: readonly number[], expected: number[], digits = 6) => actual.forEach((v, i) => expect(v).toBeCloseTo(expected[i], digits));

const MOVE_FORWARD: RouteFunctionInfo = {
  name: "moveForward",
  header: "include/custom/util_funcs.hpp",
  line: 7,
  declaration: "void moveForward(float inches, int timeout, float maxSpeed = 127)",
  params: [
    { name: "inches", type: "float", kind: "number", default: null, value: null, values: [] },
    { name: "timeout", type: "int", kind: "integer", default: null, value: null, values: [] },
    { name: "maxSpeed", type: "float", kind: "number", default: "127", value: 127, values: [] },
  ],
  required: 2,
  hint: { motion: "drive", args: ["inches"] },
  hint_problem: null,
};

group("LemLib's angles", () => {
  it("measures headings clockwise from +y, and turns the way it's told", () => {
    expect([bearing([0, 0], [0, 10]), bearing([0, 0], [10, 0]), bearing([0, 0], [0, -10]), bearing([0, 0], [-10, 0])]).toEqual([0, 90, 180, 270]);
    expect(wrap360(-90)).toBe(270);
    expect(turnAmount(350, 10, "auto")).toBeCloseTo(20);
    expect(turnAmount(10, 350, "cw")).toBeCloseTo(340);
    expect(turnAmount(350, 10, "ccw")).toBeCloseTo(-340);
    close(rotateAbout([1, 0], [0, 0], 90), [0, -1]); // clockwise
  });
});

group("planned endpoints", () => {
  it("follows LemLib's targets: a point, facing the way it went, a pose, turns in place", () => {
    const planned = plan(
      route([0, 0, 0], [
        step("move_to_point", [24, 24]),
        step("move_to_point", [24, 0], { options: { forwards: false } }),
        step("turn_to_heading", [270]),
        step("turn_to_point", [0, 0]),
        step("move_to_pose", [-24, 0, 180], { options: { lead: 0.5 } }),
        step("wait", [100]),
      ]),
      [],
      12,
    );
    close(planned[0].pose, [24, 24, 45]);
    close(planned[1].pose, [24, 0, 0]); // backwards: facing away from where it went
    close(planned[2].pose, [24, 0, 270]);
    close(planned[3].pose, [24, 0, 270]); // (0, 0) is straight ahead of it
    close(planned[4].pose, [-24, 0, 180]);
    close(planned[4].path[0], [24, 0]);
    close(planned[4].path.at(-1)!, [-24, 0]);
    expect(planned[5].path).toEqual([]);
    expect(planned.every((p) => p.known)).toBe(true);
  });

  it("swings about the locked side, the drive's track across", () => {
    const [left, right] = [
      plan(route([0, 0, 0], [step("swing_to_heading", [90], { side: "left" })]), [], 10)[0],
      plan(route([0, 0, 0], [step("swing_to_heading", [90], { side: "right" })]), [], 10)[0],
    ];
    close(left.pose, [-5, -5, 90]); // about its left wheels: back and to the left
    close(right.pose, [5, 5, 90]); // about its right wheels: ahead and to the right
    const toward = plan(route([0, 0, 0], [step("swing_to_point", [40, 0], { side: "right" })]), [], 10)[0];
    expect(toward.pose[2]).toBeCloseTo(bearing([toward.pose[0], toward.pose[1]], [40, 0]), 3); // facing it, from where it ended
  });

  it("follows the team's functions as their comments say, and carries the others on", () => {
    const steps = [step("call", [], { function: "moveForward", args: { inches: -10, timeout: 800 } }), step("call", [], { function: "startIntake" }), step("move_to_point", [0, 0])];
    const planned = plan(route([60, 0, 90], steps), [MOVE_FORWARD], 12);
    close(planned[0].pose, [50, 0, 90]); // 10 in back along its heading
    expect([planned[1].known, planned[1].ran]).toEqual([false, false]);
    close(planned[1].pose, [50, 0, 90]); // stays put: nothing says where it goes
    // after a run, the plan goes on from where the robot really was
    const after = plan(route([60, 0, 90], steps), [MOVE_FORWARD], 12, [null, [49, 2, 95]]);
    expect(after[1].ran).toBe(true);
    close(after[2].path[0], [49, 2]);
    const unknown = plan(route([60, 0, 90], [step("call", [], { function: "moveForward", args: { timeout: 800 } })]), [MOVE_FORWARD], 12);
    expect(unknown[0].known).toBe(false); // inches has no value to plan with
  });
});

group("writing steps", () => {
  it("writes a step as its YAML has it, its keys in LemLib's order", () => {
    const swing = step("swing_to_point", [24, 0], { side: "right", timeout: 900, options: { async: false, early_exit: 2, direction: "cw" } });
    expect(JSON.stringify(stepValue(swing))).toBe('{"swing_to_point":[24,0],"locked_side":"right","timeout":900,"direction":"cw","early_exit":2,"async":false}');
    expect(stepValue(step("wait_until_done", []))).toBe("wait_until_done");
    expect(stepValue(step("turn_to_heading", [90]))).toEqual({ turn_to_heading: 90, timeout: 1000 });
    expect(stepValue(step("call", [], { function: "startIntake" }))).toEqual({ call: "startIntake" });
  });

  it("starts a new step 24 inches ahead of where the robot is, or a quarter turn on", () => {
    expect(newStep("move_to_point", [0, 0, 90]).target).toEqual([24, 0]);
    expect(newStep("turn_to_heading", [0, 0, 300]).target).toEqual([30]);
    expect(newStep("call", [0, 0, 0], MOVE_FORWARD).args).toEqual({ inches: 0, timeout: 1000 });
  });

  it("makes a new motion wait until it's done, with time to get there", () => {
    const move = newStep("move_to_point", [0, 0, 90]); // 24 in ahead
    expect([move.options, move.timeout]).toEqual([{ async: false }, 1600]);
    expect(newStep("move_to_point", [0, 0, 90], undefined, [60, 0]).timeout).toBe(3000); // farther: longer
    expect(newStep("turn_to_heading", [0, 0, 0]).timeout).toBe(1000); // a quarter turn
    expect(newStep("wait", [0, 0, 0]).options).toEqual({});
    expect(stepValue(move)).toEqual({ move_to_point: [24, 0], timeout: 1600, async: false });
  });

  it("numbers the steps that end in one place as one marker", () => {
    expect([numbersText([4]), numbersText([1, 2]), numbersText([1, 2, 3, 5]), numbersText([1, 2, 4, 5])]).toEqual(["4", "1,2", "1–3,5", "1,2,4,5"]);
  });

  it("describes each step in a few words", () => {
    expect(describe(step("move_to_point", [14, 0], { options: { max_speed: 60 } }))).toBe("Move to (14, 0) · max 60 · async");
    expect(describe(step("turn_to_heading", [270], { options: { async: false, direction: "ccw" } }))).toBe("Turn to 270° · ccw · waits");
    expect(describe(step("call", [], { function: "moveForward", args: { inches: -10, timeout: 800 } }))).toBe("moveForward(inches -10, timeout 800)");
  });
});

group("dragging on the field", () => {
  it("moves what's dragged at once, and writes just its numbers when it's dropped", () => {
    const start = route([0, 0, 0], [step("move_to_pose", [24, 0, 90]), step("turn_to_heading", [90])]);
    const moved = withDrag(start, { grip: { kind: "target", index: 0 }, value: [30, 6] });
    expect(moved.steps[0].target).toEqual([30, 6, 90]); // its heading stays
    close(plan(moved, [], 12)[0].pose, [30, 6, 90]); // the plan follows the drag
    expect(withDrag(start, { grip: { kind: "heading", index: 0 }, value: [180] }).steps[0].target).toEqual([24, 0, 180]);
    expect(withDrag(start, { grip: { kind: "start" }, value: [-12, 6, 0] }).start).toEqual([-12, 6, 0]);
    expect(withDrag(start, null)).toBe(start);
    expect(dropEdit(start, { grip: { kind: "target", index: 0 }, value: [30, 6] })).toEqual({ op: "set", location: "steps[0].move_to_pose", value: [30, 6, 90] });
    expect(dropEdit(start, { grip: { kind: "heading", index: 1 }, value: [180] })).toEqual({ op: "set", location: "steps[1].turn_to_heading", value: 180 });
    expect(dropEdit(start, { grip: { kind: "start-heading" }, value: [0, 0, 45] })).toEqual({ op: "set", location: "start", value: [0, 0, 45] });
  });
});

group("a route's files", () => {
  it("writes its robot and field relative to it", () => {
    expect(relativePath("examples/pros_projects/p/routes/a.yaml", "examples/robots/r.yaml")).toBe("../../../robots/r.yaml");
    expect(relativePath("routes/a.yaml", "robot.yaml")).toBe("../robot.yaml");
    expect(relativePath("p/routes/a.yaml", "p/routes/field.yaml")).toBe("field.yaml");
  });

  it("names a new route's file as the server does, never over another", () => {
    expect(routeFileName("Left 40 (fast)!")).toBe("left_40_fast.yaml");
    expect(routeFileName("!!!")).toBe("route.yaml");
    expect(newRoutePath("p", "Left", ["p/routes/left.yaml", "p/routes/left_2.yaml"])).toBe("p/routes/left_3.yaml");
    expect(newRoutePath(".", " ", [])).toBe("routes/new_route.yaml"); // a project at the workspace's root
  });
});

const DRIVE: RouteDriveInfo = { kS: 0.8, kV: 0.14, kA: 0.017, kT: 1.1, kP: 0.56, max_velocity: 64, max_accel: 220, max_lateral_accel: 13, top_speed: 80 };

group("vexsim's own motions", () => {
  it("plans an arc and a smooth path, with their speeds, from where the robot is", () => {
    const planned = plan(
      route([0, 0, 0], [
        step("move_arc", [18, 90]), // facing +y: a quarter circle to the right
        step("move_arc", [12, -90], { options: { forwards: false } }),
        step("ramsete", [24, 30, 0, 48], { options: { end_heading: 270 } }),
      ]),
      [],
      10,
      [],
      DRIVE,
    );
    close(planned[0].pose, [18, 18, 90]);
    close(planned[1].pose, [6, 6, 0]); // backing away from +x, turning counter-clockwise: round to face +y
    close(planned[2].pose, [0, 48, 270]);
    for (const p of planned) {
      expect(p.speeds!.length).toBe(p.path.length);
      expect(p.seconds).toBeGreaterThan(0.5);
      expect(Math.max(...p.speeds!)).toBeLessThanOrEqual(64);
      expect(p.speeds![0]).toBe(0);
      expect(p.speeds!.at(-1)).toBe(0);
    }
    expect(planned[0].seconds! - planned[0].path.length * 0.01).toBeLessThan(0.01); // a point every 10 ms
    // on an 18 in arc, the drive's 13 in/s^2 sideways holds it to sqrt(13 * 18) in/s
    expect(Math.max(...planned[0].speeds!)).toBeCloseTo(Math.sqrt(13 * 18), 6);
    // a step's own limit, and without the drive model: what the motions take for 0
    const slower = plan(route([0, 0, 0], [step("move_arc", [18, 90], { options: { max_velocity: 10 } })]), [], 10, [], DRIVE);
    expect(Math.max(...slower[0].speeds!)).toBeCloseTo(10, 6);
    expect(plan(route([0, 0, 0], [step("move_arc", [18, 90])]), [], 10)[0].pose[0]).toBeCloseTo(18, 6);
  });

  it("writes a path's points as a list of [x, y], and drags them one at a time", () => {
    const path = step("ramsete", [24, 24, 48, 0], { timeout: 3000, options: { max_velocity: 40, async: false } });
    expect(pointsOf(path)).toEqual([
      [24, 24],
      [48, 0],
    ]);
    expect(stepValue(path)).toEqual({ ramsete: [[24, 24], [48, 0]], timeout: 3000, max_velocity: 40, async: false });
    expect(stepValue(step("move_arc", [18, -45], { timeout: 1500 }))).toEqual({ move_arc: [18, -45], timeout: 1500 });
    const r = route([0, 0, 0], [path]);
    const dragged = { grip: { kind: "waypoint" as const, index: 0, point: 1 }, value: [50, 6] };
    expect(withDrag(r, dragged).steps[0].target).toEqual([24, 24, 50, 6]);
    expect(dropEdit(r, dragged)).toEqual({ op: "set", location: "steps[0].ramsete[1]", value: [50, 6] });
    expect(describe(path)).toBe("Smooth path through (24, 24), (48, 0) · max 40 in/s · waits");
    // LTV follows it, unless RAMSETE is asked for or given a gain
    const by = (options: RouteStepData["options"]): RouteStepData => ({ ...path, options });
    const given: RouteStepData["options"][] = [{}, { ltv: true }, { ltv: false }, { b_bar: 4 }, { zeta: 1 }];
    expect(given.map((o) => tracker(by(o)))).toEqual(["ltv", "ltv", "ramsete", "ramsete", "ramsete"]);
    expect(describe(by({ b_bar: 4 }))).toContain("RAMSETE · b̄ 4");
    expect(describe(step("move_arc", [18, -45]))).toBe("Arc 45° counter-clockwise, radius 18 in · async");
    // every option that changes what the robot does is said (six weren't)
    const all: RouteStepData["options"] = { forwards: false, max_velocity: 40, max_accel: 90, end_heading: 45, ltv: false, settle: false, time_scaling: false, max_lateral_accel: 15, max_volts: 8, start_velocity: 0, end_velocity: 20, c2: true, async: false };
    expect(describe(by(all))).toBe(
      "Smooth path through (24, 24), (48, 0) · backwards · RAMSETE · no settle · fixed clock · max 40 in/s · accel 90 in/s² · turn limit 15 in/s² · max 8 V · enters at 0 in/s · exits at 20 in/s · C² · ends facing 45° · waits",
    );
    expect(MOTION_INFO.ramsete.options.filter((key) => !["b_bar", "zeta"].includes(key) && describe(by({ [key]: all[key] })) === describe(by({})))).toEqual([]);
    // one written as its default isn't: the robot does the same without it
    const plain = { forwards: true, settle: true, time_scaling: true, max_volts: 10.5, end_velocity: 0, c2: false, ltv: true };
    expect(describe(by(plain))).toBe(describe(by({})));
    expect(describe(step("move_to_pose", [0, 0, 0], { options: { lead: 0.6, horizontal_drift: 0, max_speed: 127, min_speed: 0, early_exit: 0 } }))).toBe("Move to (0, 0) facing 0° · async");
  });

  it("starts a new one off ahead of the robot, with time for catch-up and settling", () => {
    const arc = newStep("move_arc", [0, 0, 90], undefined, undefined, DRIVE, 10);
    expect([arc.target, arc.options]).toEqual([[18, 90], { async: false }]);
    const seconds = plan(route([0, 0, 90], [arc]), [], 10, [], DRIVE)[0].seconds!;
    expect(arc.timeout).toBe(Math.ceil((seconds * 1250 + 750) / 100) * 100);
    expect(timeoutFor(arc, [0, 0, 90], 10, DRIVE)).toBe(arc.timeout);
    const tuned = { ...arc, options: { b_bar: 1, zeta: 1, settle: false, time_scaling: false } };
    expect(timeoutFor(tuned, [0, 0, 90], 10, DRIVE)).toBe(Math.ceil(seconds * 12.5) * 100);
    expect(stepValue(tuned)).toMatchObject(tuned.options);
    expect(describe(tuned)).toContain("no settle");
    const path = newStep("ramsete", [0, 0, 90], undefined, undefined, DRIVE, 10); // facing +x: off to its right, -y
    expect(path.target).toEqual([24, -12, 48, -24]);
    expect(newStep("ramsete", [0, 0, 0], undefined, [12, 36], DRIVE, 10).target).toEqual([12, 36]); // a click on the field
  });

  // In the words of vexsim route check (tests/test_routes.py holds them to the same)
  it("says when a timeout ends before the motion has settled, and what would do", () => {
    const arc = (timeout: number, options = {}) => step("move_arc", [18, 90], { timeout, options });
    const settling = "the plan takes 1.93 s, and settling up to 0.75 s more, so the step can end as a TIMEOUT though the robot got there: 3200 ms would do";
    expect(shortTimeout(arc(2500), 1.93)).toBe(settling); // what the maker gave it once: its plan and half a second
    expect(shortTimeout(arc(1500), 1.93)).toBe("the plan takes 1.93 s, so this stops the robot before it's there: 3200 ms would do");
    expect([arc(2680), arc(3200)].map((s) => shortTimeout(s, 1.93))).toEqual([null, null]);
    // one that doesn't settle ends with its plan
    expect(shortTimeout(arc(2000, { settle: false }), 1.93)).toBeNull();
    expect(shortTimeout(arc(2000, { end_velocity: 10 }), 1.93)).toBeNull();
  });

  it("says which of a path's points are planned as one, or left out where the robot is", () => {
    expect([MERGE, MERGE_START]).toEqual([0.5, 1.5]);
    const merged = (points: [number, number][], from: number[] | null = null) => [...mergedPoints(points, from)];
    expect(merged([[0, 10], [0, 10.3], [0, 20], [10, 20], [10, 20.4]])).toEqual([
      [1, "0.3 in from point 1 (less than 0.5), so point 1 stands for both"],
      [3, "0.4 in from point 5 (less than 0.5), so point 5 stands for both"], // (the path's last point stays)
    ]);
    expect(merged([[0, 10], [0, 10.5], [0, 11]])).toEqual([]);
    expect(merged([[0, 0.1], [0, 24]], [0, 0])).toEqual([[0, "0.1 in from where the robot is then (less than 1.5), so it's left out"]]);
    expect(merged([[0, 0.1], [0, 1.4], [0, 1.5]], [0, 0]).map(([k]) => k)).toEqual([0, 1]);
    expect(merged([[0, 0.1]], [0, 0])).toEqual([]); // its only point
  });

  it("says them of a route's steps, by where the steps before leave the robot, or the last run did", () => {
    const path = step("ramsete", [24, 24.5, 48, 0], { timeout: 900 });
    const advice = (steps: RouteStepData[], ran: ([number, number, number] | null)[] = []) => {
      const r = route([0, 0, 0], steps);
      return planAdvice(r, plan(r, [], 10, ran, DRIVE), steps.length - 1).map((a) => a.location);
    };
    const there = step("move_to_point", [24, 24]);
    expect(advice([there, path])).toEqual(["ramsete[0]", "timeout"]);
    expect(advice([there, step("wait", [10], { timeout: null }), path])).toEqual(["ramsete[0]", "timeout"]);
    // not where that isn't known: a motion that only passes its target, a function that doesn't say
    expect(advice([{ ...there, options: { early_exit: 3 } }, path])).toEqual([]);
    const mystery = step("call", [], { timeout: null, function: "mystery" });
    expect(advice([mystery, path])).toEqual([]);
    expect(advice([mystery, path], [[24, 24, 0], null])).toEqual(["ramsete[0]", "timeout"]); // the last run says
    expect(advice([mystery, step("move_arc", [18, 90], { timeout: 900 })])).toEqual(["timeout"]); // as long from anywhere
    expect(advice([there])).toEqual([]); // LemLib's own
  });
});

// An FBLib routine's steps as the plan and the field draw them (routine.ts's drawnStep): the
// shapes of its motions, with the options the plan reads written in
group("an FBLib routine's steps, as they're drawn", () => {
  const fb = (kind: string, target: number[], extra: Partial<RouteStepData> = {}): RouteStepData => step(kind, target, { library: "fblib", ...extra });
  const fbRoute = (start: [number, number, number], steps: RouteStepData[]): RouteData => ({ ...route(start, steps), library: "fblib" });

  it("are drawn as the shapes of FBLib's motions, not as LemLib's", () => {
    expect(motionsOf()).not.toContain("move_boomerang"); // (a route's are LemLib's)
    expect(motionInfo("move_to_pose", "fblib")).toBeNull();
    expect(motionInfo("move_boomerang", "lemlib")).toBeNull();
    expect(motionInfo("move_arc", "fblib")?.target).toBe("arc_to"); // to a point, round a radius
    expect(motionInfo("move_arc", "lemlib")?.target).toBe("arc"); // vexsim's own: a radius and degrees
    expect(motionInfo("move_boomerang", "fblib")?.call).toBe("chassis.moveBoomerang");
    const path = motionInfo("move_through", "fblib");
    expect([path?.target, path?.call, path?.own]).toEqual(["path", "chassis.moveThrough", undefined]); // FBLib's own, not vexsim's
    expect(motionInfo("ramsete", "fblib")).toBeNull(); // vexsim's own path is LemLib routes'
    expect(infoOf(fb("move_distance", [12]))?.target).toBe("distance");
    expect(infoOf(step("move_distance", [12]))).toBeNull(); // not one of LemLib's
    expect(optionDefault("lead")).toBe(0.6); // LemLib's: a routine's step has its own written in
  });

  it("plans a distance along the heading, a turn so far clockwise of its point, a boomerang to its pose", () => {
    const planned = plan(
      fbRoute([0, 0, 90], [
        fb("move_distance", [12]),
        fb("move_distance", [6], { options: { forwards: false } }),
        fb("move_distance", [-6]),
        fb("turn_to_point", [0, 24]), // (no offset: none)
        fb("turn_to_point", [0, 24], { options: { offset: 180 } }),
        fb("move_boomerang", [24, 24, 0], { options: { lead: 0.4 } }),
      ]),
      [],
      12,
    );
    close(planned[0].pose, [12, 0, 90]); // facing +x: ahead is +x
    close(planned[1].pose, [6, 0, 90]); // told to drive backwards
    close(planned[2].pose, [0, 0, 90]); // a negative distance is backwards too
    close(planned[3].pose, [0, 0, 0]); // facing (0, 24): +y
    close(planned[4].pose, [0, 0, 180]); // its back to it
    close(planned[5].pose, [24, 24, 0]);
    expect(planned.every((p) => p.known)).toBe(true);
  });

  it("plans an arc round a circle through where it is and its point, ending along it", () => {
    // from (0, 0) to (10, 10) round a 10 in circle: counter-clockwise about (0, 10), clockwise about (10, 0)
    const [ccw] = plan(fbRoute([0, 0, 90], [fb("move_arc", [10, 10, 10])]), [], 12);
    close(ccw.pose, [10, 10, 0]); // a quarter turn counter-clockwise from facing +x: +y
    close(ccw.path[Math.floor(ccw.path.length / 2)], [10 * Math.sin(Math.PI / 4), 10 - 10 * Math.cos(Math.PI / 4)]);
    const [cw] = plan(fbRoute([0, 0, 0], [fb("move_arc", [10, 10, -10])]), [], 12);
    close(cw.pose, [10, 10, 90]); // clockwise from facing +y: +x
    // a radius shorter than half the way there is stretched to a half circle
    const [half] = plan(fbRoute([0, 0, 0], [fb("move_arc", [20, 0, -1])]), [], 12);
    close(half.pose, [20, 0, 180]);
    close(half.path[Math.floor(half.path.length / 2)], [10, 10]);
    // backwards: the same way round, its back leading
    const [back] = plan(fbRoute([0, 0, 270], [fb("move_arc", [10, 10, 10], { options: { forwards: false } })]), [], 12);
    close(back.pose, [10, 10, 180]);
  });

  it("takes FBLib's own plan of a step for where it ends, once a run brings one", () => {
    const steps = [fb("move_to_point", [24, 0]), fb("turn_to_heading", [0])];
    const own = { error: null, seconds: 1.5, path: [], steps: [{ number: 1, pose: [23.4, 0.3, 91] as [number, number, number], seconds: 0.9, result: "settled" }, { number: 2, pose: null, seconds: null, result: null }] };
    const planned = plan(fbRoute([0, 0, 90], steps), [], 12, [], null, own);
    close(planned[0].pose, [23.4, 0.3, 91]);
    expect(planned[0]).toMatchObject({ own: true, seconds: 0.9, result: "settled", known: true });
    close(planned[1].pose, [23.4, 0.3, 0]); // (no plan of its own: its target, from where the plan left the robot)
    expect(planned[1].own).toBeUndefined();
  });

  it("draws a path as FBLib's own curve goes, to its numbers: its places, and the robot's heading at its end", () => {
    // (tests/test_fblib.py holds the fixture to FBLib's curveThrough())
    for (const c of FBLIB_PATHS) {
      const options = { forwards: c.forwards, smooth: c.smooth, ...(c.end_heading === null ? {} : { end_heading: c.end_heading }) };
      const drawn = planStep(c.start as [number, number, number], fb("move_through", c.points.flat(), { options }), undefined, 12);
      const [x, y, theta] = c.start;
      const back = c.forwards ? 0 : 180;
      const way = pathPoints(x, y, ((90 - theta + back) * Math.PI) / 180, c.points as [number, number][], c.end_heading === null ? null : ((90 - c.end_heading + back) * Math.PI) / 180, c.smooth);
      expect([drawn.path.length, way.length], c.name).toEqual([c.count, c.count]);
      for (const [k, s, px, py, heading, curvature] of c.curve) {
        close(drawn.path[k], [px, py]);
        close([way[k].s, way[k].x, way[k].y, way[k].heading, way[k].curvature], [s, px, py, heading, curvature]);
      }
      const [, , px, py, heading] = c.curve.at(-1)!;
      close(drawn.pose.slice(0, 2), [px, py]);
      expect(Math.abs(shortest(drawn.pose[2] - (90 - (heading * 180) / Math.PI + back))), c.name).toBeLessThan(1e-6);
      if (c.end_heading !== null) expect(drawn.pose[2]).toBeCloseTo(c.end_heading, 6); // the robot's, backwards too
    }
  });

  it("turns to a path's end heading where there's nowhere to go but there", () => {
    const [there] = plan(fbRoute([10, -10, 45], [fb("move_through", [10.25, -10], { options: { smooth: false, end_heading: 180 } })]), [], 12);
    close(there.pose, [10, -10, 180]);
  });

  it("draws the path of an FBLib from before it took points that nearly coincide as one through each", () => {
    const near = [24, 12, 24.125, 12.25, 48, 0];
    const kept = (options: RouteStepData["options"]) => planStep([0, 0, 90], fb("move_through", near, { options }), undefined, 12).path;
    expect(kept({ smooth: false })).toEqual(planStep([0, 0, 90], fb("move_through", [24, 12, 48, 0], { options: { smooth: false } }), undefined, 12).path);
    expect(kept({}).some(([x, y]) => x === 24.125 && y === 12.25)).toBe(true);
  });

  it("plans an arc from here by its radius and the degrees it turns the robot, ahead of it and behind", () => {
    const ends = (steps: RouteStepData[], start: [number, number, number] = [0, 0, 0]) => plan(fbRoute(start, steps), [], 12);
    const [right, on] = ends([fb("arc_from_here", [18, 90]), fb("arc_from_here", [18, -90])]);
    close(right.pose, [18, 18, 90]); // clockwise from facing +y, about (18, 0)
    close(right.path[5], [18 - 18 * Math.cos(Math.PI / 6), 9]); // (a place every 6 degrees)
    close(on.pose, [36, 36, 0]); // and counter-clockwise on from there
    const [back] = ends([fb("arc_from_here", [18, 90], { options: { forwards: false } })]);
    close(back.pose, [-18, -18, 90]); // backing, clockwise: about (-18, 0)
    close(back.path[5], [18 * Math.cos(Math.PI / 6) - 18, -9]);
    const [still] = ends([fb("arc_from_here", [18, 0])], [5, 6, 30]);
    close(still.pose, [5, 6, 30]);
  });

  it("settles on a point whichever way turns it least, or facing its heading", () => {
    const settled = (target: number[], options: RouteStepData["options"] = {}) => plan(fbRoute([0, 0, 0], [fb("settle_at", target, { options })]), [], 12)[0].pose;
    close(settled([1, 1]), [1, 1, 45]);
    close(settled([1, -1]), [1, -1, 315]); // backs onto it
    close(settled([0, 0]), [0, 0, 0]);
    close(settled([1, -1], { heading: 90 }), [1, -1, 90]);
    close(settled([0.3, -0.3]), [0.3, -0.3, 0]); // within its tolerance (0.5 in) it stays as it is
    close(settled([1, -1], { tolerance: 1.5 }), [1, -1, 0]);
    close(settled([0.3, -0.3], { tolerance: 0.3 }), [0.3, -0.3, 315]);
    close(settled([0.3, -0.3], { heading: 90 }), [0.3, -0.3, 90]); // (or turns to its heading)
  });

  it("swings to face a point, or so far clockwise of it, from where the swing ends", () => {
    for (const [side, offset] of [["left", 0], ["right", 0], ["left", 180], ["right", 30]] as const) {
      const [swung] = plan(fbRoute([0, 0, 0], [fb("swing_to_point", [30, 20], { side, options: { direction: "shortest", offset } })]), [], 12);
      const [x, y, theta] = swung.pose;
      expect(Math.abs(shortest(theta - bearing([x, y], [30, 20]) - offset)), `${side} ${offset}`).toBeLessThan(0.05);
      // the side that stays is half the track from the robot's middle, before and after
      const at = side === "right" ? 6 : -6;
      close([x + at * Math.cos((theta * Math.PI) / 180), y - at * Math.sin((theta * Math.PI) / 180)], [at, 0]);
    }
  });

  it("makes a new motion's shape without async (an FBLib call waits as it is)", () => {
    const made = newStep("move_to_point", [0, 0, 90], undefined, undefined, null, 12, "fblib");
    expect([made.target, made.timeout, made.options]).toEqual([[24, 0], 1600, {}]);
    expect(newStep("move_distance", [0, 0, 90], undefined, undefined, null, 12, "fblib").target).toEqual([24]);
    expect(newStep("move_arc", [0, 0, 0], undefined, undefined, null, 12, "fblib").target).toEqual([12, 24, -24]);
    expect(newStep("move_boomerang", [0, 0, 0], undefined, undefined, null, 12, "fblib").target).toEqual([0, 24, 0]);
    const settle = newStep("settle_at", [3, 4, 0], undefined, undefined, null, 12, "fblib");
    expect([settle.target, settle.timeout]).toEqual([[3, 4], 2000]); // where it is, with time to turn, drive and turn back
    const arc = newStep("arc_from_here", [0, 0, 0], undefined, undefined, null, 12, "fblib");
    expect([arc.target, arc.timeout]).toEqual([[18, 90], 2600]); // by its length (28 in) and its turn
    const to = newStep("move_arc", [0, 0, 0], undefined, undefined, null, 12, "fblib");
    expect([to.target, to.timeout]).toEqual([[12, 24, -24], 2600]);
    expect(timeoutFor(fb("arc_from_here", [40, 90]), [0, 0, 0], 12)).toBe(4000); // (63 in)
  });

  it("describes them, saying async only where a motion goes on at once", () => {
    expect(describe(fb("move_to_point", [24, 0]))).toBe("Move to (24, 0)");
    expect(describe(fb("move_to_point", [24, 0], { options: { async: true, forwards: false } }))).toBe("Move to (24, 0) · backwards · async");
    expect(describe(fb("move_distance", [-6]))).toBe("Move 6 in back");
    expect(describe(fb("move_distance", [6], { options: { forwards: false } }))).toBe("Move 6 in back");
    expect(describe(fb("move_arc", [48, 24, 18]))).toBe("Arc to (48, 24), radius 18 in counter-clockwise");
    expect(describe(fb("turn_to_point", [0, 24], { options: { offset: 180 } }))).toBe("Turn to face (0, 24) · its back to it");
    expect(describe(fb("swing_to_point", [0, 24], { side: "right" }))).toBe("Swing to face (0, 24) on the right side");
    expect(describe(fb("arc_from_here", [18, -90], { options: { forwards: false } }))).toBe("Arc 90° counter-clockwise, radius 18 in · backwards");
    expect(describe(fb("settle_at", [3, 4], { options: { heading: 90 } }))).toBe("Settle on (3, 4) · ends facing 90°");
    expect(describe(fb("move_through", [24, 24], { options: { smooth: true } }))).toBe("Path through (24, 24) · smooth");
    expect(describe(fb("move_boomerang", [0, 48, 270], { options: { lead: 0.4 } }))).toBe("Boomerang to (0, 48) facing 270° · lead 0.4");
    expect(describe(step("move_to_point", [24, 0]))).toBe("Move to (24, 0) · async"); // LemLib's goes on at once
  });

  it("plans a call's turn as its function's comment says, by what FBLib's params in it say", () => {
    const params = ["x", "y"].map((name) => ({ name, type: "float", kind: "number", default: null, value: null, values: [] })) as RouteFunctionInfo["params"];
    const fn = (name: string, motion: "turn_to_point" | "turn_to_heading" | "point", args: (string | number)[]): RouteFunctionInfo => ({ name, header: "h.hpp", line: 1, declaration: "", params, required: 2, hint: { motion, args }, hint_problem: null });
    const functions = [fn("look", "turn_to_point", ["x", "y"]), fn("face", "turn_to_heading", ["x"]), fn("go", "point", ["x", "y"])];
    const call = (name: string, x: number, y: number, written = "") => fb("call", [], { function: name, args: { x, y }, ...(written ? { code: { "args.params": written } } : {}) });
    const steps = [call("look", 10, 0), call("look", 10, 0, "{.offset = 180.0f}"), call("go", 0, -10, "{.forwards = false, .maxSpeed = 60}"), call("face", 45, 0), call("look", 10, -10, "{.offset = AWAY}")];
    const route: RouteData = { name: "r", library: "fblib", start: [0, 0, 0], robot: null, field: null, functions: [], steps };
    const planned = plan(route, functions, 12);
    expect(planned.map((p) => p.pose.map((v) => Math.round(v)))).toEqual([[0, 0, 90], [0, 0, 270], [0, -10, 0], [0, -10, 45], [0, -10, 90]]);
    expect(planned.map((p) => p.known)).toEqual([true, true, true, true, false]); // (how far it faces away isn't a number)
  });

  // The targets' geometry: where each of FBLib's steps ends, before a run brings FBLib's own
  // plan of them. A path sets off from where the step before it ends, the way the robot faces
  it("plans where each of an FBLib routine's steps ends, a path from the step before it", () => {
    const moves: RouteFunctionInfo[] = [
      { name: "moveForward", header: "h.hpp", line: 1, declaration: "", params: [{ name: "inches", type: "float", kind: "number", default: null, value: null, values: [] }], required: 1, hint: { motion: "drive", args: ["inches"] }, hint_problem: null },
      { name: "turnBy", header: "h.hpp", line: 2, declaration: "", params: [{ name: "degrees", type: "float", kind: "number", default: "30", value: 30, values: [] }], required: 0, hint: { motion: "turn_by", args: ["degrees"] }, hint_problem: null },
      { name: "unknown", header: "h.hpp", line: 3, declaration: "", params: [], required: 0, hint: null, hint_problem: null },
    ];
    const steps = [
      fb("move_to_point", [24, -40]),
      fb("move_to_point", [36, -28], { options: { forwards: false } }),
      fb("move_distance", [-6]),
      fb("turn_to_heading", [0]),
      fb("turn_to_point", [10, 10], { options: { offset: 180 } }),
      fb("swing_to_heading", [90], { side: "right", options: { direction: "cw" } }),
      fb("move_arc", [20, 0, 18]),
      fb("move_boomerang", [0, 24, 300]),
      fb("call", [], { function: "moveForward", args: { inches: 5 } }),
      fb("call", [], { function: "turnBy" }),
      fb("move_through", [-24, 36, -40, 12], { options: { end_heading: 180 } }),
      fb("wait", [100]),
      fb("call", [], { function: "unknown" }),
      fb("move_through", [-20, -10]),
    ];
    const ends = [
      [24, -40, 270], [36, -28, 225], [40.242641, -23.757359, 225], [40.242641, -23.757359, 0], [40.242641, -23.757359, 138.143382],
      [36.369592, -22.027157, 90], [20, 0, 273.71222], [0, 24, 300], [-4.330127, 26.5, 300], [-4.330127, 26.5, 330],
      [-40, 12, 180], [-40, 12, 180], [-40, 12, 180], [-20, -10, 137.726311],
    ]; // prettier-ignore
    const planned = plan(fbRoute([48, -40, 270], steps), moves, 10.4);
    planned.forEach((made, k) => close(made.pose, ends[k], 5));
    close(planned[10].path[0], [-4.330127, 26.5], 5);
    close(planned[13].path[0], [-40, 12], 5);
    expect(pathLength(planned[10].path)).toBeCloseTo(53.5, 0);
  });

  // FBLib makes a path when its motion starts, from where the robot is then: so it's drawn
  // from where the plan has the step before it end, which is FBLib's own dry run's once a run
  // has brought it
  it("draws an FBLib path from where the step before it ends, by FBLib's own plan once there is one", () => {
    const steps = [fb("move_to_point", [24, 0]), fb("move_through", [48, 12]), fb("turn_to_heading", [0])];
    close(plan(fbRoute([0, 0, 90], steps), [], 12)[1].path[0], [24, 0]); // the target itself
    const own = { error: null, seconds: 2, path: [], steps: [{ number: 1, pose: [23.2, 0.4, 92] as [number, number, number], seconds: 0.9, result: "settled" }, { number: 2, pose: [47.5, 11.6, 60] as [number, number, number], seconds: 1.1, result: "settled" }, { number: 3, pose: null, seconds: null, result: null }] };
    const planned = plan(fbRoute([0, 0, 90], steps), [], 12, [], null, own);
    close(planned[0].pose, [23.2, 0.4, 92]); // the dry run's
    close(planned[1].path[0], [23.2, 0.4]); // the path, from where the dry run ended the move
    close(planned[1].path.at(-1)!, [48, 12]);
    close(planned[1].pose, [47.5, 11.6, 60]); // where the dry run ended it
    close(planned[2].pose, [47.5, 11.6, 0]); // and what follows goes on from there
  });

  it("adds, describes and drags an FBLib path as it does vexsim's own", () => {
    const made = newStep("move_through", [0, 0, 90], undefined, undefined, null, 12, "fblib"); // facing +x: off to its right, -y
    expect(made.target).toEqual([24, -12, 48, -24]);
    expect(made.options).toEqual({}); // it waits, as FBLib's calls do
    expect(made.timeout).toBe(timeoutFor(made, [0, 0, 90], 12));
    expect(made.timeout).toBe(4700); // by its own length (54 in), with room to settle on its end
    expect(timeoutFor(fb("move_through", [0.5, 0]), [0, 0, 90], 12)).toBe(1500);
    expect(describe(fb("move_through", [24, 24, 48, 0], { options: { end_heading: 180 } }))).toBe("Path through (24, 24), (48, 0) · ends facing 180°");
    const r = fbRoute([0, 0, 0], [fb("move_through", [24, 24, 48, 0])]);
    const dragged = { grip: { kind: "waypoint" as const, index: 0, point: 1 }, value: [50, 6] };
    expect(withDrag(r, dragged).steps[0].target).toEqual([24, 24, 50, 6]);
    expect(dropEdit(r, dragged)).toEqual({ op: "set", location: "steps[0].move_through[1]", value: [50, 6] });
    expect(newStep("move_through", [0, 0, 0], undefined, [12, 36], null, 12, "fblib").target).toEqual([12, 36]); // a click on the field
  });

  it("drags an arc's point and keeps its radius, a boomerang's heading and keeps its point", () => {
    const made = fbRoute([0, 0, 0], [fb("move_arc", [10, 10, 18]), fb("move_boomerang", [20, 20, 90]), fb("swing_to_heading", [90], { side: "left" })]);
    expect(dropEdit(made, { grip: { kind: "target", index: 0 }, value: [12, 14] })).toEqual({ op: "set", location: "steps[0].move_arc", value: [12, 14, 18] });
    expect(dropEdit(made, { grip: { kind: "heading", index: 1 }, value: [45] })).toEqual({ op: "set", location: "steps[1].move_boomerang", value: [20, 20, 45] });
    expect(dropEdit(made, { grip: { kind: "heading", index: 2 }, value: [45] })).toEqual({ op: "set", location: "steps[2].swing_to_heading", value: 45 });
  });
});
