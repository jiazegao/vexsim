import { describe, expect, it } from "vitest";
import type { ScenarioChoices } from "../src/protocol";
import type { Written } from "../src/scenariodesign";
import { readSeeds } from "../src/seeds";
import {
  addLocalizerEdits,
  addParamEdits,
  awpChoice,
  capChoice,
  capEdits,
  cleared,
  controllerNameProblem,
  disturbanceTypeEdits,
  endOf,
  factoryProblem,
  gridText,
  keyProblem,
  kindChoice,
  kindEdits,
  listed,
  localizersOf,
  misfits,
  newController,
  newDisturbance,
  newRange,
  nextItem,
  nextPoint,
  optionNameProblem,
  optionValue,
  place,
  placedOf,
  placeEdits,
  placementProblem,
  placesOf,
  pointsOf,
  putAt,
  removeControllerEdits,
  removeLocalizerEdits,
  removeOptionEdits,
  removeParamEdits,
  seedEdits,
  seedsText,
  startEdits,
  startOf,
  taskTypeEdits,
  turnedTo,
  typedNumber,
  typedRange,
  valueText,
} from "../src/scenariodesign";

// examples/scenarios/s_curve.yaml and pose_approach.yaml, as YAML reads them
const S_CURVE: Written = {
  version: 1,
  name: "S-curve under a mid-path shove",
  robot: "../robots/full_omni_6m.yaml",
  start: { x: -40, y: -20, heading: 0 },
  task: { type: "follow", waypoints: [[-40, -20], [-10, -20], [10, 10], [40, 10]], tolerance_in: 2.0 },
  disturbances: [{ type: "push", at_s: 1.2, duration_s: 0.3, force_n: [0, 25] }],
  randomize: { start_xy_in: 0.5, start_heading_deg: 1.0, battery_soc: [0.6, 1.0], params: { "wheel.omni.lateral_mu": [0.15, 0.25] } },
  localizers: ["tracking wheels + IMU", "drive encoders + IMU"],
  controllers: [
    { name: "pure pursuit", kind: "pure_pursuit" },
    { name: "LTV", kind: "vexsim_motions" },
    { name: "LTV on drive encoders", kind: "vexsim_motions", options: { odometry: "drive" } },
    { name: "RAMSETE", kind: "vexsim_motions", options: { ltv: false } },
    { name: "textbook RAMSETE (Python)", kind: "ramsete" },
  ],
};
const POSE: Written = {
  name: "Boomerang to a pose, 9 V vs 12 V",
  robot: "../robots/full_omni_6m.yaml",
  task: { type: "move_to_pose", x: 30, y: 30, heading: 90 },
  controllers: [
    { name: "boomerang 9V", kind: "boomerang" },
    { name: "boomerang 12V", kind: "boomerang", options: { max_volts: 12 } },
  ],
};
const CHOICES: ScenarioChoices = {
  controller_kinds: {
    move_to_point: ["move_to_point"],
    move_to_pose: ["boomerang"],
    turn_to_heading: ["turn_pid"],
    drive: ["profiled_trapezoid", "profiled_scurve"],
    follow: ["pure_pursuit", "ramsete", "vexsim_motions"],
  },
  params: { "wheel.omni.lateral_mu": 0.2, "motor.free_current_a": 0.15, "motor.max_drive_v": null, "chassis.bias": 0 },
  robot_path: "examples/robots/full_omni_6m.yaml",
  robot: { localizers: ["drive encoders", "drive encoders + IMU", "tracking wheels + IMU"], imu_ports: [10], rotation_ports: [11, 12] },
};

describe("what's written, as the forms show and name it", () => {
  it("shows a value as YAML writes it, and names a place as the server's edits do", () => {
    expect(["", "1.5", "drive", "false", "[0, 25]", "{odometry: drive}"]).toEqual([undefined, 1.5, "drive", false, [0, 25], { odometry: "drive" }].map(valueText));
    expect(valueText(1 / 3)).toBe("0.333333");
    expect(place("task", "x")).toBe("task.x");
    expect(place("disturbances", 2, "force_n", 0)).toBe("disturbances[2].force_n[0]");
    expect(place("randomize", "params", "wheel.omni.lateral_mu", 1)).toBe('randomize.params["wheel.omni.lateral_mu"][1]');
    expect(place("controllers", 0, "options", "max_volts")).toBe("controllers[0].options.max_volts");
  });

  it("takes a key out only where it's written, which leaves its default", () => {
    expect(cleared(S_CURVE, "robot", "robot")).toEqual([{ location: "robot", op: "remove" }]);
    expect(cleared(S_CURVE, "noise", "noise")).toEqual([]);
    expect(cleared(null, "noise", "noise")).toEqual([]);
  });

  it("reads a number or a range typed in a box, or says why it isn't one", () => {
    expect(typedNumber("2.5", "positive", "Tolerance")).toBe(2.5);
    expect(typedNumber("-3", "any", "x")).toBe(-3);
    expect(() => typedNumber("far", "any", "Distance")).toThrow('Distance: "far" isn\'t a number.');
    expect(() => typedNumber("0", "positive", "Time limit")).toThrow("Time limit is more than 0.");
    expect(() => typedNumber("-1", "nonnegative", "At")).toThrow("At is 0 or more.");
    expect(() => typedNumber("1.5", "fraction", "Battery")).toThrow("Battery is between 0 and 1.");
    expect(typedRange("0.6, 1", "The battery's range", true)).toEqual([0.6, 1]);
    expect(typedRange("-2 3", "x")).toEqual([-2, 3]);
    expect(() => typedRange("1, 0.6", "The battery's range", true)).toThrow("is low, then high");
    expect(() => typedRange("0.6, 1.2", "The battery's range", true)).toThrow("between 0 and 1");
    expect(() => typedRange("0.6", "The battery's range")).toThrow("two numbers");
  });
});

describe("the start and the task", () => {
  it("sets the start's numbers, and takes the start out with the last of them", () => {
    expect(startOf(S_CURVE)).toEqual({ x: -40, y: -20, heading: 0 });
    expect(startOf(POSE)).toEqual({ x: 0, y: 0, heading: 0 });
    expect(startEdits(POSE, "x", 5)).toEqual([{ location: "start.x", op: "set", value: 5 }]); // (the server adds start)
    expect(startEdits(S_CURVE, "y", null)).toEqual([{ location: "start.y", op: "remove" }]);
    expect(startEdits({ start: { y: -20 } }, "y", null)).toEqual([{ location: "start", op: "remove" }]);
    expect(startEdits(POSE, "heading", null)).toEqual([]);
  });

  it("changes a task's type: what it doesn't have out, what it needs in, from where it went", () => {
    // a pose to a drive: the way to (30, 30), straight
    expect(taskTypeEdits(POSE, "drive")).toEqual([
      { location: "task.type", op: "set", value: "drive" },
      { location: "task.x", op: "remove" },
      { location: "task.y", op: "remove" },
      { location: "task.heading", op: "remove" },
      { location: "task.distance_in", op: "set", value: 42.4 },
    ]);
    // a path to a point: its end; the tolerance stays, a point task has one
    expect(taskTypeEdits(S_CURVE, "move_to_point")).toEqual([
      { location: "task.type", op: "set", value: "move_to_point" },
      { location: "task.waypoints", op: "remove" },
      { location: "task.x", op: "set", value: 40 },
      { location: "task.y", op: "set", value: 10 },
    ]);
    // a path to a pose: its end, facing the way there from the start
    expect(taskTypeEdits(S_CURVE, "move_to_pose").slice(-1)).toEqual([{ location: "task.heading", op: "set", value: 20.6 }]);
    // a pose to a path: from the start to it; a pose to a turn: a quarter turn, its heading kept
    expect(taskTypeEdits(POSE, "follow").at(-1)).toEqual({ location: "task.waypoints", op: "set", value: [[0, 0], [30, 30]] });
    expect(taskTypeEdits(POSE, "turn_to_heading")).toEqual([
      { location: "task.type", op: "set", value: "turn_to_heading" },
      { location: "task.x", op: "remove" },
      { location: "task.y", op: "remove" },
    ]);
    const drive = { start: { x: 10, y: 0, heading: 90 }, task: { type: "drive", distance_in: 36, tolerance_in: 1 } };
    expect(taskTypeEdits(drive, "turn_to_heading").slice(1)).toEqual([
      { location: "task.distance_in", op: "remove" },
      { location: "task.tolerance_in", op: "remove" },
      { location: "task.heading", op: "set", value: 180 },
    ]);
    expect(taskTypeEdits(drive, "move_to_point").slice(-2)).toEqual([
      { location: "task.x", op: "set", value: 10 }, // 36 in ahead, facing +y
      { location: "task.y", op: "set", value: 36 },
    ]);
    // a turn to a point: two feet ahead
    const turn = { task: { type: "turn_to_heading", heading: 90 } };
    expect(taskTypeEdits(turn, "move_to_point").slice(-2).map((e) => e.value)).toEqual([24, 0]);
    expect(taskTypeEdits(POSE, "move_to_pose")).toEqual([]);
    expect(() => taskTypeEdits({ task: "move_to_point" }, "drive")).toThrow("isn't written as a mapping of its fields");
  });

  it("says which controllers a new task type can't use", () => {
    expect(misfits(POSE, "turn_to_heading", CHOICES)).toEqual(["boomerang 9V", "boomerang 12V"]);
    expect(misfits(S_CURVE, "follow", CHOICES)).toEqual([]);
    const own = { controllers: [{ name: "mine", kind: "my.py:make" }, { name: "LemLib", kind: "pros" }, { name: "default" }] };
    expect(misfits(own, "drive", CHOICES)).toEqual([]); // its own, robot code, the task's default
    expect(listed(["a"])).toBe("a");
    expect(listed(["a", "b", "c"])).toBe("a, b and c");
  });

  it("reads a path's points, and puts the next one as far on as the last step went", () => {
    expect(pointsOf([[0, 0], [24, 12]])).toEqual([[0, 0], [24, 12]]);
    expect(pointsOf([[0, 0], [24, "far"]])).toBeNull();
    expect(pointsOf("a path")).toBeNull();
    expect(nextPoint([[-40, -20], [-10, -20], [10, 10], [40, 10]], startOf(S_CURVE))).toEqual([70, 10]);
    expect(nextPoint([[5, 5]], { x: 0, y: 0, heading: 90 })).toEqual([5, 29]);
    expect(nextPoint([], { x: 1, y: 2, heading: 0 })).toEqual([25, 2]);
  });
});

describe("disturbances, what each seed varies, localizers", () => {
  it("starts a disturbance a second in, a liftoff on the robot's first rotation sensor", () => {
    expect(newDisturbance("push", CHOICES)).toEqual({ type: "push", at_s: 1, duration_s: 0.3, force_n: [0, 25] });
    expect(newDisturbance("imu_bias_step", null)).toEqual({ type: "imu_bias_step", at_s: 1, deg_per_s: 0.5 }); // every IMU
    expect(newDisturbance("tracking_wheel_liftoff", CHOICES)).toEqual({ type: "tracking_wheel_liftoff", at_s: 1, duration_s: 0.2, port: 11 });
    expect(() => newDisturbance("tracking_wheel_liftoff", { ...CHOICES, robot: null })).toThrow("doesn't load");
    expect(() => newDisturbance("tracking_wheel_liftoff", { ...CHOICES, robot: { ...CHOICES.robot!, rotation_ports: [] } })).toThrow("no rotation sensor");
  });

  it("makes a disturbance another type in place, keeping what both have", () => {
    const at = (key: string) => `disturbances[2].${key}`;
    const set = (key: string, value: unknown) => ({ location: at(key), op: "set", value });
    const push = { type: "push", at_s: 1.2, duration_s: 0.4, force_n: [0, 25] };
    // when, and how long; its force goes, and the sensor's port comes from the robot
    expect(disturbanceTypeEdits(2, push, "tracking_wheel_liftoff", CHOICES)).toEqual([set("type", "tracking_wheel_liftoff"), { location: at("force_n"), op: "remove" }, set("port", 11)]);
    expect(disturbanceTypeEdits(2, push, "imu_bias_step", null)).toEqual([set("type", "imu_bias_step"), { location: at("duration_s"), op: "remove" }, { location: at("force_n"), op: "remove" }, set("deg_per_s", 0.5)]);
    // a port is one type's sensor or the other's: it isn't kept
    expect(disturbanceTypeEdits(2, { type: "imu_bias_step", at_s: 3, deg_per_s: 1, port: 10 }, "tracking_wheel_liftoff", CHOICES)).toEqual([set("type", "tracking_wheel_liftoff"), { location: at("deg_per_s"), op: "remove" }, set("duration_s", 0.2), set("port", 11)]);
    expect(disturbanceTypeEdits(2, { type: "tracking_wheel_liftoff", at_s: 3, duration_s: 1, port: 11 }, "imu_bias_step", CHOICES)).toEqual([set("type", "imu_bias_step"), { location: at("duration_s"), op: "remove" }, { location: at("port"), op: "remove" }, set("deg_per_s", 0.5)]);
    expect(disturbanceTypeEdits(2, push, "push", CHOICES)).toEqual([]);
    expect(() => disturbanceTypeEdits(2, push, "tracking_wheel_liftoff", { ...CHOICES, robot: null })).toThrow("doesn't load");
  });

  it("varies a parameter around the model's own value, and stops", () => {
    expect(newRange(0.2)).toEqual([0.18, 0.22]);
    expect(newRange(-4)).toEqual([-4.4, -3.6]);
    expect(newRange(0)).toEqual([0, 0]);
    expect(newRange(null)).toEqual([0, 0]); // no limit: a range to type
    expect(addParamEdits(S_CURVE, "motor.free_current_a", CHOICES)).toEqual([{ location: 'randomize.params["motor.free_current_a"]', op: "set", value: [0.135, 0.165] }]);
    expect(() => addParamEdits(S_CURVE, "wheel.omni.lateral_mu", CHOICES)).toThrow("varied already");
    expect(removeParamEdits(S_CURVE, "wheel.omni.lateral_mu")).toEqual([{ location: "randomize.params", op: "remove" }]); // the last
    const two = { randomize: { params: { "a.b": [1, 2], "c.d": [3, 4] } } };
    expect(removeParamEdits(two, "c.d")).toEqual([{ location: 'randomize.params["c.d"]', op: "remove" }]);
    expect(removeParamEdits(POSE, "a.b")).toEqual([]);
  });

  it("adds and takes away localizers: none written is all of them, which stays for the last", () => {
    expect(localizersOf(POSE)).toEqual({ names: ["all"], written: false });
    expect(addLocalizerEdits(POSE, "my_algos.py:make_ekf")).toEqual([{ location: "localizers", op: "set", value: ["all", "my_algos.py:make_ekf"] }]);
    expect(addLocalizerEdits(S_CURVE, "drive encoders")).toEqual([{ location: "localizers", op: "add", value: "drive encoders" }]);
    expect(() => addLocalizerEdits(S_CURVE, "drive encoders + IMU")).toThrow("there already");
    expect(removeLocalizerEdits(S_CURVE, 1)).toEqual([{ location: "localizers[1]", op: "remove" }]);
    expect(removeLocalizerEdits({ localizers: ["all"] }, 0)).toEqual([{ location: "localizers", op: "remove" }]);
    expect(removeLocalizerEdits(POSE, 0)).toEqual([]); // the default: nothing to take away
    expect(factoryProblem("my_algos.py:make_ekf")).toBeNull();
    expect(factoryProblem("../algos/ekf.py:make")).toBeNull();
    expect(factoryProblem("make_ekf")).toContain("file.py:factory");
    expect(factoryProblem("ekf.py:")).toContain("file.py:factory");
  });
});

describe("controllers and their options", () => {
  it("tells a controller's kind apart as the form lists it", () => {
    const follow = CHOICES.controller_kinds.follow;
    expect([undefined, "ramsete", "pros", "algos.py:make", "boomerang", 7].map((kind) => kindChoice(kind, follow))).toEqual(["", "ramsete", "pros", "factory", "other", "other"]);
  });

  it("changes a kind: only pros takes a project, given the first there is", () => {
    const pros = { name: "LemLib", kind: "pros", project: "../pros_projects/lemlib_bench" };
    expect(kindEdits(1, pros, "boomerang", [])).toEqual([
      { location: "controllers[1].kind", op: "set", value: "boomerang" },
      { location: "controllers[1].project", op: "remove" },
    ]);
    expect(kindEdits(0, { name: "b", kind: "boomerang" }, "pros", ["../pros_projects/lemlib_bench"])).toEqual([
      { location: "controllers[0].kind", op: "set", value: "pros" },
      { location: "controllers[0].project", op: "set", value: "../pros_projects/lemlib_bench" },
    ]);
    expect(kindEdits(0, { name: "b", kind: "boomerang" }, "pros", [])).toEqual([{ location: "controllers[0].kind", op: "set", value: "pros" }]); // the check says it needs one
    expect(kindEdits(0, { name: "b", kind: "boomerang" }, "", [])).toEqual([{ location: "controllers[0].kind", op: "remove" }]);
    expect(kindEdits(0, { name: "b" }, "", [])).toEqual([]);
    expect(kindEdits(2, { name: "mine" }, "factory", [], "algos.py:make")).toEqual([{ location: "controllers[2].kind", op: "set", value: "algos.py:make" }]);
  });

  it("names a controller apart from the others, and adds one of a kind not yet compared", () => {
    expect(controllerNameProblem("boomerang 9V", ["boomerang 12V"])).toBeNull();
    expect(controllerNameProblem("boomerang 12V", ["boomerang 12V"])).toContain("already");
    expect(controllerNameProblem(" ", [])).toContain("needs a name");
    expect(newController(POSE, CHOICES.controller_kinds.move_to_pose)).toEqual({ name: "boomerang", kind: "boomerang" });
    expect(newController({ controllers: [{ name: "boomerang", kind: "boomerang" }] }, ["boomerang"])).toEqual({ name: "boomerang 2", kind: "boomerang" });
    expect(newController(S_CURVE, CHOICES.controller_kinds.follow)).toEqual({ name: "pure_pursuit", kind: "pure_pursuit" });
    expect(newController({ controllers: [{ name: "pp", kind: "pure_pursuit" }] }, CHOICES.controller_kinds.follow)).toEqual({ name: "ramsete", kind: "ramsete" });
    expect(newController({}, CHOICES.controller_kinds.drive)).toEqual({ name: "profiled_trapezoid", kind: "profiled_trapezoid" }); // the default
    expect(removeControllerEdits(POSE, 1)).toEqual([{ location: "controllers[1]", op: "remove" }]);
    expect(removeControllerEdits({ controllers: [{ name: "a" }] }, 0)).toEqual([{ location: "controllers", op: "remove" }]); // the task's default
    expect(removeControllerEdits(POSE, 5)).toEqual([]);
  });

  it("reads an option's value as a number, true or false, or a word, and names it a word", () => {
    expect(["12", "-0.5", "1e3", "true", "false", "drive", "tracking_wheels", "12 V", "0x10"].map(optionValue)).toEqual([12, -0.5, 1000, true, false, "drive", "tracking_wheels", "12 V", "0x10"]);
    expect(() => optionValue(" ")).toThrow("needs a value");
    expect(optionNameProblem("max_volts", ["odometry"])).toBeNull();
    expect(optionNameProblem("odometry", ["odometry"])).toContain("already");
    expect(optionNameProblem("max volts", [])).toContain("is a word");
    expect(optionNameProblem("2b", [])).toContain("is a word");
    const twelve = (POSE.controllers as Written[])[1];
    expect(removeOptionEdits(1, twelve, "max_volts")).toEqual([{ location: "controllers[1].options", op: "remove" }]); // the last
    const two = { name: "r", options: { b: 2, zeta: 0.7 } };
    expect(removeOptionEdits(0, two, "zeta")).toEqual([{ location: "controllers[0].options.zeta", op: "remove" }]);
    expect(removeOptionEdits(0, two, "lead_s")).toEqual([]);
  });
});

describe("the 15 s check, the voltage cap and the seeds", () => {
  const set = (location: string, value: unknown) => ({ location, op: "set", value });
  const remove = (location: string) => ({ location, op: "remove" });

  it("checks 15 s in as it says, or by the time limit", () => {
    expect(awpChoice({}, 15)).toEqual({ choice: "", on: true });
    expect(awpChoice({ time_limit_s: 14.9 }, 15)).toEqual({ choice: "", on: false });
    expect(awpChoice({ time_limit_s: 6, check_awp: true }, 15)).toEqual({ choice: "true", on: true });
    expect(awpChoice({ check_awp: false }, 15)).toEqual({ choice: "false", on: false });
  });

  it("assumes one voltage cap, both, or neither, and shows what it can't offer as it is", () => {
    expect([{}, { assume: null }, { assume: {} }, { assume: { voltage_cap: [] } }].map(capChoice)).toEqual(["", "", "", ""]);
    const caps = (...voltage_cap: string[]) => ({ assume: { voltage_cap } });
    expect([caps("none"), caps("rated"), caps("rated", "none"), caps("half"), { assume: [1] }].map(capChoice)).toEqual(["none", "rated", "both", "other", "other"]);
    expect(capEdits({}, "both")).toEqual([set("assume.voltage_cap", ["none", "rated"])]);
    expect(capEdits(caps("none"), "rated")).toEqual([set("assume.voltage_cap", ["rated"])]);
    expect(capEdits(caps("rated", "none"), "both")).toEqual([]); // both already, in its own order
    expect(capEdits(caps("none"), "")).toEqual([remove("assume")]); // nothing left in it
    expect(capEdits({ assume: { voltage_cap: ["none"], more: 1 } }, "")).toEqual([remove("assume.voltage_cap")]);
  });

  it("reads seeds as ranges and numbers, and shows them so", () => {
    expect(readSeeds("0-3", "Seeds")).toEqual([0, 1, 2, 3]);
    expect(readSeeds("0, 1 2,10 - 12", "Seeds")).toEqual([0, 1, 2, 10, 11, 12]);
    expect(() => readSeeds("1, two", "Seeds")).toThrow('Seeds are whole numbers, like 0-9 or 0, 1, 2: "two" isn\'t.');
    expect(() => readSeeds("-1", "Seeds")).toThrow('"-1" isn\'t.');
    expect(() => readSeeds("5-3", "Seeds")).toThrow("Seeds: 5-3 goes from high to low.");
    expect(() => readSeeds("0-4, 3", "Seeds")).toThrow("Seeds: 3 is there twice.");
    expect(() => readSeeds("0-999999999", "Seeds")).toThrow("Seeds: that's more than 1000.");
    expect(readSeeds("0-999", "Seeds")).toHaveLength(1000);
    expect(seedsText([0, 1, 2, 3])).toBe("0-3");
    expect(seedsText([0, 1, 5, 10, 11, 12, 4])).toBe("0, 1, 5, 10-12, 4");
    expect(seedsText(undefined)).toBe("");
    expect(seedsText("0-9")).toBe("0-9"); // (written as a word: as it is)
  });

  it("gives a grid both its robots and its runs, or neither", () => {
    expect(seedEdits({}, "robot_seeds", "0-2")).toEqual([set("robot_seeds", [0, 1, 2]), set("run_seeds", [0])]);
    expect(seedEdits({}, "run_seeds", "7")).toEqual([set("run_seeds", [7]), set("robot_seeds", [0])]);
    const grid = { robot_seeds: [0, 1, 2], run_seeds: [10, 11] };
    expect(seedEdits(grid, "run_seeds", "10-13")).toEqual([set("run_seeds", [10, 11, 12, 13])]);
    expect(seedEdits(grid, "robot_seeds", "")).toEqual([remove("robot_seeds"), remove("run_seeds")]);
    expect(seedEdits({}, "robot_seeds", " ")).toEqual([]);
    expect(gridText(grid)).toBe("3 robots × 2 runs: 6 trials of each combination");
    expect(gridText({ robot_seeds: [1], run_seeds: [1] })).toBe("1 robot × 1 run: 1 trial of each combination");
    expect(gridText({ robot_seeds: [1] })).toBeNull();
  });

  it("varies places one way or the other: a spread, or bounded offsets", () => {
    expect(placementProblem({}, "field_xy_in", 1)).toBeNull();
    const offsets = { randomize: { element_offset_in: 1, piece_offset_in: 0 } };
    expect(placementProblem(offsets, "field_xy_in", 0.5)).toBe("Places vary by an offset as it is: clear Elements and Pieces first, to give a spread.");
    expect(placementProblem(offsets, "field_xy_in", 0)).toBeNull();
    expect(placementProblem(offsets, "piece_offset_in", 2)).toBeNull();
    expect(placementProblem({ randomize: { field_xy_in: 0.5 } }, "element_offset_in", 1)).toBe("Places vary by Spread as it is: clear that first, to give an offset.");
  });
});

describe("a scenario on its field", () => {
  it("moves the start and what its task has, and writes the numbers that changed", () => {
    const at = placesOf(POSE);
    expect(at).toEqual({ start: { x: 0, y: 0, heading: 0 }, target: [30, 30], heading: 90, distance: null, waypoints: [] });
    expect(placedOf(at)).toEqual(["start", "target"]);
    expect(endOf(at)).toEqual({ x: 30, y: 30, heading: 90 });
    expect(placeEdits(at, putAt(at, "target", 24.5, 30, 0.5))).toEqual([{ location: "task.x", op: "set", value: 24.5 }]);
    expect(placeEdits(at, turnedTo(at, "target", -45))).toEqual([{ location: "task.heading", op: "set", value: -45 }]);
    expect(placeEdits(at, turnedTo(putAt(at, "start", 0, -48, 0.5), "start", 180))).toEqual([{ location: "start.y", op: "set", value: -48 }, { location: "start.heading", op: "set", value: 180 }]);
    expect(placeEdits(at, at)).toEqual([]);
  });

  it("moves a path's points, and has nowhere to end but its last", () => {
    const at = placesOf(S_CURVE);
    expect(placedOf(at)).toEqual(["start", 0, 1, 2, 3]);
    expect(endOf(at)).toBeNull();
    expect(placeEdits(at, putAt(at, 2, 12, 9, 0.5))).toEqual([{ location: "task.waypoints[2][0]", op: "set", value: 12 }, { location: "task.waypoints[2][1]", op: "set", value: 9 }]);
    expect(turnedTo(at, 2, 90)).toBe(at);
  });

  it("drives along its line, and turns where it stands", () => {
    const drive = placesOf({ start: { x: 10, y: 0, heading: 90 }, task: { type: "drive", distance_in: 24 } });
    expect(endOf(drive)!.y).toBeCloseTo(24);
    // as far along the line as the point is, whichever side of it that's on; or back
    expect(placeEdits(drive, putAt(drive, "target", 30, 36.2, 0.5))).toEqual([{ location: "task.distance_in", op: "set", value: 36 }]);
    expect(putAt(drive, "target", 10, -12, 0.5).distance).toBe(-12);
    const turn = placesOf({ start: { x: 10, y: 0 }, task: { type: "turn_to_heading", heading: 45, x: 3 } }); // (x isn't a turn's)
    expect(turn).toMatchObject({ target: null, heading: 45 });
    expect(endOf(turn)).toEqual({ x: 10, y: 0, heading: 45 });
    expect(putAt(turn, "target", 20, 20, 0.5)).toBe(turn);
    expect(placedOf(placesOf({ task: "drive 24 in" }))).toEqual(["start"]); // (a task that doesn't read)
  });

  it("names an option's parts by a key of their own, and adds an item like the last", () => {
    expect(keyProblem("kP", ["kD"])).toBeNull();
    expect(keyProblem("kD", ["kD"])).toBe("There's a kD already.");
    expect(keyProblem('a["b"]', [])).toContain("no brackets or quotes");
    expect(nextItem([1, 2.5])).toBe(2.5);
    expect(nextItem([[0, 0], [24, 12]])).toEqual([24, 12]);
    expect(nextItem([])).toBe(0);
  });
});
