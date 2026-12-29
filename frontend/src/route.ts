// The autonomous maker (PLAN.md 13.2): a route's steps as the server reads them, where each
// one is planned to end, as its library's targets say, and the values the editor writes back.
// Poses here are LemLib's: x, y (inches) and theta, degrees clockwise from +y. A route's
// motions are LemLib's. An FBLib routine's (routine.ts) are drawn as the shapes FBLIB_MOTIONS
// names, whose geometry is FBLib's own (PLAN.md section 25).

import type { MotionHintInfo, RouteData, RouteDriveInfo, RouteFunctionInfo, RoutePlan, RouteStepData } from "./protocol";
import type { Limits } from "./trajectory";
import { MERGE, MERGE_START, pathPoints, planArc, planPath } from "./trajectory";

export type LemPose = readonly [number, number, number];
export type Point = readonly [number, number];

/** LemLib's motions, then vexsim's own (vexsim/motions.hpp): an arc, and a smooth path. */
export const MOTIONS = ["move_to_point", "move_to_pose", "turn_to_heading", "turn_to_point", "swing_to_heading", "swing_to_point", "move_arc", "ramsete"] as const;
/** The shapes an FBLib routine's motions are drawn as (routine.ts's `drawnStep`), by what
 * their targets are and whether they move, turn or swing. */
export const FBLIB_MOTIONS = ["move_to_point", "settle_at", "move_distance", "turn_to_heading", "turn_to_point", "swing_to_heading", "swing_to_point", "move_arc", "arc_from_here", "move_boomerang", "move_through", "follow_poses"] as const;
export const PAUSES = ["wait", "wait_until", "wait_until_turned", "wait_until_done"] as const;
export type Library = "lemlib" | "fblib";
export type Motion = (typeof MOTIONS)[number] | (typeof FBLIB_MOTIONS)[number];

/** A motion's own key: what it's written with (a point, a pose, a heading, a distance, an
 * arc's radius and degrees, FBLib's arc to a point with a radius, a path's points or poses), and
 * its options in the order its params struct has them (the order they're written in). */
export interface MotionInfo {
  target: "point" | "pose" | "heading" | "distance" | "arc" | "arc_to" | "path" | "poses";
  options: readonly string[];
  swing?: boolean;
  wholeSpeeds?: boolean;
  own?: boolean;
  title: string;
  call: string; // as code calls it: chassis.moveToPoint
  words?: readonly string[]; // what else a search for a step finds it by
}

export const MOTION_INFO: Record<(typeof MOTIONS)[number], Omit<MotionInfo, "call">> = {
  move_to_point: { target: "point", options: ["forwards", "max_speed", "min_speed", "early_exit"], title: "Move to a point" },
  move_to_pose: { target: "pose", options: ["forwards", "horizontal_drift", "lead", "max_speed", "min_speed", "early_exit"], title: "Move to a pose" },
  turn_to_heading: { target: "heading", options: ["direction", "max_speed", "min_speed", "early_exit"], wholeSpeeds: true, title: "Turn to a heading" },
  turn_to_point: { target: "point", options: ["forwards", "direction", "max_speed", "min_speed", "early_exit"], wholeSpeeds: true, title: "Turn to face a point" },
  swing_to_heading: { target: "heading", options: ["direction", "max_speed", "min_speed", "early_exit"], swing: true, title: "Swing to a heading" },
  swing_to_point: { target: "point", options: ["forwards", "direction", "max_speed", "min_speed", "early_exit"], swing: true, title: "Swing to face a point" },
  move_arc: { target: "arc", options: ["forwards", "max_velocity", "max_accel", "b_bar", "zeta", "settle", "time_scaling", "max_lateral_accel", "max_volts", "start_velocity", "end_velocity", "ltv"], own: true, title: "Arc" },
  ramsete: { target: "path", options: ["forwards", "max_velocity", "max_accel", "end_heading", "b_bar", "zeta", "settle", "time_scaling", "max_lateral_accel", "max_volts", "start_velocity", "end_velocity", "c2", "ltv"], own: true, title: "Smooth path" },
};

// (their options are the routine's own, from FBLib's headers: the plan reads those it draws
// with, which drawnStep writes in)
const FBLIB_MOTION_INFO: Record<(typeof FBLIB_MOTIONS)[number], Omit<MotionInfo, "call">> = {
  move_to_point: { target: "point", options: [], title: "Move to a point" },
  settle_at: { target: "point", options: [], title: "Settle on a point" },
  move_distance: { target: "distance", options: [], title: "Move a distance" },
  turn_to_heading: { target: "heading", options: [], title: "Turn to a heading" },
  turn_to_point: { target: "point", options: [], title: "Turn to face a point" },
  swing_to_heading: { target: "heading", options: [], swing: true, title: "Swing to a heading" },
  swing_to_point: { target: "point", options: [], swing: true, title: "Swing to face a point" },
  move_arc: { target: "arc_to", options: [], title: "Arc to a point" },
  arc_from_here: { target: "arc", options: [], title: "Arc" },
  move_boomerang: { target: "pose", options: [], title: "Boomerang to a pose" },
  // a smooth path through points, which FBLib makes from where the robot is when the motion
  // starts, and follows with RAMSETE, pure pursuit or a plan
  move_through: { target: "path", options: [], title: "Path through points" },
  // a list of poses, each with the way it drives there, which FBLib follows as it is
  follow_poses: { target: "poses", options: [], title: "Follow poses" },
};

/** A library's name, as people write it. */
export const LIBRARY_TITLE: Record<Library, string> = { lemlib: "LemLib", fblib: "FBLib" };

const camel = (kind: string) => kind.replace(/_([a-z])/g, (_, letter: string) => letter.toUpperCase());

/** A route's motions, in the order they're offered: LemLib's, then vexsim's own. */
export function motionsOf(): readonly Motion[] {
  return MOTIONS;
}

/** What `kind` is among `library`'s motions; null if it isn't one of them. */
export function motionInfo(kind: string, library: Library = "lemlib"): MotionInfo | null {
  const table: Record<string, Omit<MotionInfo, "call">> = library === "fblib" ? FBLIB_MOTION_INFO : MOTION_INFO;
  const info = Object.hasOwn(table, kind) ? table[kind] : null;
  return info ? { ...info, call: `${info.own ? "motions" : "chassis"}.${camel(kind)}` } : null;
}

/** A step's motion, in its route's library; null for a pause or a call. */
export function infoOf(step: Pick<RouteStepData, "kind" | "library">): MotionInfo | null {
  return motionInfo(step.kind, step.library ?? "lemlib");
}

/** What an option a step leaves out is: LemLib's default. (An FBLib routine's drawn step
 * has those the plan reads written in, from its params struct: routine.ts's drawnStep.) */
export function optionDefault(name: string): number | boolean | string {
  return OPTION_DEFAULTS[name];
}

/** LemLib's defaults for the options (as its params structs have them). */
export const OPTION_DEFAULTS: Record<string, number | boolean | string> = {
  forwards: true,
  horizontal_drift: 0,
  lead: 0.6,
  direction: "auto",
  max_speed: 127,
  min_speed: 0,
  early_exit: 0,
  async: true,
  b_bar: 2,
  zeta: 0.7,
  settle: true,
  time_scaling: true,
  max_volts: 10.5,
  end_velocity: 0,
  c2: false,
  ltv: true,
};

export function isMotion(kind: string, library: Library = "lemlib"): kind is Motion {
  return motionInfo(kind, library) !== null;
}

/** Whether `kind` is one of vexsim's own motions (on LemLib's chassis), planned on a speed
 * profile. */
export function isOwn(kind: string, library: Library = "lemlib"): boolean {
  return !!motionInfo(kind, library)?.own;
}

/** A path step's points (a smooth path's), each (x, y): its target is them one after another. */
export function pointsOf(step: RouteStepData): Point[] {
  const points: Point[] = [];
  for (let i = 0; i + 1 < step.target.length; i += 2) points.push([step.target[i], step.target[i + 1]]);
  return points;
}

/** The poses FBLib's moveRAMSETE follows: x and y (in) and the direction of travel, in radians
 * counter-clockwise from +x. */
export function posesOf(step: RouteStepData): [number, number, number][] {
  const poses: [number, number, number][] = [];
  for (let i = 0; i + 2 < step.target.length; i += 3) poses.push([step.target[i], step.target[i + 1], step.target[i + 2]]);
  return poses;
}

const DEG = Math.PI / 180;
const NEAR = 1e-6;

/** A pose's direction of travel, as posesOf has it, as a heading (degrees clockwise from +y)... */
export function travelHeading(radians: number): number {
  return wrap360(90 - radians / DEG);
}

/** ...and a heading as one, in (-π, π], as a new step's are written. */
export function travelRadians(heading: number): number {
  return Math.round(shortest(90 - heading) * DEG * 1e4) / 1e4;
}

/** The direction from `from` to `to` as LemLib's theta: degrees clockwise from +y, [0, 360). */
export function bearing(from: Point, to: Point): number {
  return wrap360(Math.atan2(to[0] - from[0], to[1] - from[1]) / DEG);
}

export function wrap360(degrees: number): number {
  const wrapped = ((degrees % 360) + 360) % 360;
  return Math.abs(wrapped - 360) < 1e-9 ? 0 : wrapped;
}

/** An angle in (-180, 180]. */
export function shortest(degrees: number): number {
  const wrapped = wrap360(degrees);
  return wrapped > 180 ? wrapped - 360 : wrapped;
}

/** How far a turn from `from` to `to` goes (clockwise positive), the way it's told to:
 * `auto` the short way. */
export function turnAmount(from: number, to: number, direction: string): number {
  const delta = wrap360(to - from);
  if (direction === "cw") return delta;
  if (direction === "ccw") return delta === 0 ? 0 : delta - 360;
  return shortest(to - from);
}

/** `point` turned `clockwise` degrees about `center`. */
export function rotateAbout(point: Point, center: Point, clockwise: number): [number, number] {
  const c = Math.cos(clockwise * DEG);
  const s = Math.sin(clockwise * DEG);
  const dx = point[0] - center[0];
  const dy = point[1] - center[1];
  return [center[0] + c * dx + s * dy, center[1] - s * dx + c * dy];
}

/** Straight ahead, and to the right, of a robot facing `theta`. */
export function ahead(theta: number): [number, number] {
  return [Math.sin(theta * DEG), Math.cos(theta * DEG)];
}
function rightOf(theta: number): [number, number] {
  return [Math.cos(theta * DEG), -Math.sin(theta * DEG)];
}

function arc(from: Point, center: Point, clockwise: number): Point[] {
  const count = Math.max(2, Math.ceil(Math.abs(clockwise) / 6));
  return Array.from({ length: count + 1 }, (_, i) => rotateAbout(from, center, (clockwise * i) / count));
}

/** An arc of `radius` inches from `at`, turning the robot `clockwise` degrees as it goes (the
 * other way round for a negative angle), ahead of it or behind: about a center to the right of
 * the way it goes (or the left). */
function arcFrom(at: LemPose, radius: number, clockwise: number, forwards = true): Omit<Planned, "ran"> {
  const here: Point = [at[0], at[1]];
  const [rx, ry] = rightOf(at[2] + (forwards ? 0 : 180));
  const side = clockwise >= 0 ? 1 : -1;
  const center: Point = [at[0] + side * rx * radius, at[1] + side * ry * radius];
  const end = rotateAbout(here, center, clockwise);
  return { pose: [end[0], end[1], wrap360(at[2] + clockwise)], path: arc(here, center, clockwise), known: true };
}

/** A swing from `at` about its locked `side`, half of `track` inches from the middle, the way
 * `direction` says, to the heading `to` gives for where it stands. (Facing a point, that's
 * the heading from where the swing ends: a few rounds settle it.) */
function swing(at: LemPose, side: "left" | "right" | null, direction: string, track: number, to: (from: Point) => number): Omit<Planned, "ran"> {
  const here: Point = [at[0], at[1]];
  const [rx, ry] = rightOf(at[2]);
  const reach = ((side === "right" ? 1 : -1) * track) / 2;
  const pivot: Point = [at[0] + rx * reach, at[1] + ry * reach];
  let turn = turnAmount(at[2], to(here), direction);
  for (let i = 0; i < 6; i++) turn = turnAmount(at[2], to(rotateAbout(here, pivot, turn)), direction);
  const end = rotateAbout(here, pivot, turn);
  return { pose: [end[0], end[1], wrap360(at[2] + turn)], path: arc(here, pivot, turn), known: true };
}

function curve(from: Point, control: Point, to: Point): Point[] {
  return Array.from({ length: 25 }, (_, i) => {
    const t = i / 24;
    const a = (1 - t) * (1 - t);
    const b = 2 * (1 - t) * t;
    const c = t * t;
    return [a * from[0] + b * control[0] + c * to[0], a * from[1] + b * control[1] + c * to[1]] as const;
  });
}

export interface Planned {
  pose: LemPose; // where it ends
  path: Point[]; // the way there, from where the step before ended (none: it stays put)
  known: boolean; // false: the planner can't tell (one of the team's functions that doesn't say)
  ran: boolean; // its end is where the last run's robot was, which the plan goes on from
  speeds?: number[]; // vexsim's own motions: the speed (in/s) at each point of the path, every 10 ms
  seconds?: number; // and how long it takes
  own?: boolean; // its end is its library's own plan of it (FBLib's dry run), not the target's geometry
  result?: string | null; // and how its motion ended there, in the library's word
}

/** A step as the plan draws it. `unsure`: how it goes there, or how it faces then, is written as
 * code (a routine's), so it's drawn as its target alone says, and dashed, until a run says. */
export interface DrawnStep extends RouteStepData {
  unsure?: boolean;
}

/** Where each step of `route` is planned to end, and the way there: LemLib's targets for its
 * motions (a swing turns about its locked side, `track` inches across), vexsim's own motions
 * as they plan, with the `drive` model's limits, and for the team's functions, what their
 * `// vexsim:` comments say. One that doesn't say stays put, unless the last run (`ran`: each
 * step's end in it, or null) says where it ended. */
export function plan(
  route: RouteData,
  functions: readonly RouteFunctionInfo[],
  track: number,
  ran: readonly (LemPose | null)[] = [],
  drive: RouteDriveInfo | null = null,
  own: RoutePlan | null = null, // the library's own plan of the route as it is (FBLib's dry run of it)
): Planned[] {
  const byName = new Map(functions.map((f) => [f.name, f]));
  let at: LemPose = route.start;
  return route.steps.map((step, k) => {
    const entry = route.steps[k - 1]?.options.end_velocity;
    if (typeof entry === "number" && entry > 0 && step.options.start_velocity == null)
      step = { ...step, options: { ...step.options, start_velocity: entry } };
    const made = planStep(at, step, byName.get(step.function ?? ""), track, drive);
    const { unsure } = step as DrawnStep;
    let planned: Planned = { ...made, known: made.known && !unsure, ran: false };
    const dry = own?.steps[k];
    if (dry?.pose) planned = { ...planned, path: unsure ? [] : planned.path, pose: dry.pose, known: true, own: true, seconds: dry.seconds ?? undefined, result: dry.result };
    else if (!planned.known && ran[k]) planned = { pose: ran[k]!, path: [], known: false, ran: true };
    at = planned.pose;
    return planned;
  });
}

function option(step: RouteStepData, name: string): number | boolean | string {
  return step.options[name] ?? optionDefault(name);
}

/** One step from `at`: where it ends and the way there. */
export function planStep(at: LemPose, step: RouteStepData, fn: RouteFunctionInfo | undefined, track: number, drive: RouteDriveInfo | null = null): Omit<Planned, "ran"> {
  const here: Point = [at[0], at[1]];
  const forwards = option(step, "forwards") !== false;
  const facing = (to: Point, from: Point = here) => (Math.hypot(to[0] - from[0], to[1] - from[1]) < NEAR ? at[2] : wrap360(bearing(from, to) + (forwards ? 0 : 180)));
  const [a, b, c] = step.target;
  if (step.library === "fblib") {
    const made = planFblib(at, step, track);
    if (made) return made;
  }
  switch (step.kind) {
    case "move_to_point": {
      const to: Point = [a, b];
      return { pose: [a, b, facing(to)], path: [here, to], known: true };
    }
    case "move_to_pose":
      return { pose: [a, b, wrap360(c)], path: boomerang(here, [a, b, c], Number(option(step, "lead")), forwards), known: true };
    case "turn_to_heading":
      return { pose: [at[0], at[1], wrap360(a)], path: [], known: true };
    case "turn_to_point":
      return { pose: [at[0], at[1], facing([a, b])], path: [], known: true };
    case "swing_to_heading":
      return swing(at, step.side, String(option(step, "direction")), track, () => a);
    case "swing_to_point":
      return swing(at, step.side, String(option(step, "direction")), track, (from) => facing([a, b], from));
    case "move_arc":
    case "ramsete":
      return planOwn(at, step, track, drive);
    case "call":
      return fn?.hint ? hinted(at, fn.hint, fn, step) : { pose: at, path: [], known: false };
    case "invalid":
      return { pose: at, path: [], known: false };
    default: // the pauses
      return { pose: at, path: [], known: true };
  }
}

/** One of FBLib's motions from `at`, where its target's geometry differs from LemLib's of the
 * same name (null: it doesn't). A distance is along the heading (back, if negative or told
 * to drive backwards); a turn or a swing to a point ends `offset` degrees clockwise of it; an
 * arc goes to its point round a circle of its radius through both (the shorter way;
 * counter-clockwise for a positive radius), ending along the circle, or from here by its radius
 * and the degrees it turns the robot (clockwise); a boomerang is LemLib's move to a pose. */
function planFblib(at: LemPose, step: RouteStepData, track: number): Omit<Planned, "ran"> | null {
  const here: Point = [at[0], at[1]];
  const forwards = option(step, "forwards") !== false;
  const [a, b, c] = step.target;
  switch (step.kind) {
    case "move_distance": {
      const travel = a * (forwards ? 1 : -1);
      const [dx, dy] = ahead(at[2]);
      const to: Point = [at[0] + dx * travel, at[1] + dy * travel];
      return { pose: [to[0], to[1], at[2]], path: [here, to], known: true };
    }
    case "settle_at": {
      // it backs onto a point behind it, and ends facing its `heading` or however it got there: as
      // it was, on a point within its tolerance
      const { heading, tolerance } = step.options;
      const far = Math.hypot(a - at[0], b - at[1]);
      const off = shortest(bearing(here, [a, b]) - at[2]);
      const turn = far <= Number(tolerance ?? 0.5) ? 0 : Math.abs(off) <= 90 ? off : shortest(off + 180);
      return { pose: [a, b, wrap360(typeof heading === "number" ? heading : at[2] + turn)], path: [here, [a, b]], known: true };
    }
    case "turn_to_point": {
      const away = Math.hypot(a - at[0], b - at[1]) < NEAR;
      return { pose: [at[0], at[1], away ? at[2] : wrap360(bearing(here, [a, b]) + Number(step.options.offset ?? 0))], path: [], known: true };
    }
    case "swing_to_point":
      return swing(at, step.side, String(option(step, "direction")), track, (from) => wrap360(bearing(from, [a, b]) + Number(step.options.offset ?? 0)));
    case "arc_from_here":
      return arcFrom(at, Math.abs(a), b, forwards);
    case "move_arc": {
      const chord = Math.hypot(a - at[0], b - at[1]);
      if (chord < NEAR) return { pose: at, path: [], known: true };
      if (Math.abs(c) < 1e-3) return planStep(at, { ...step, kind: "move_to_point", library: "lemlib", target: [a, b] }, undefined, track);
      const half = chord / 2;
      const radius = Math.max(Math.abs(c), half);
      const high = Math.sqrt(Math.max(radius * radius - half * half, 0));
      const side = c >= 0 ? 1 : -1; // counter-clockwise: the center is left of the way there
      const [ux, uy] = [(a - at[0]) / chord, (b - at[1]) / chord];
      const center: Point = [(at[0] + a) / 2 - side * high * uy, (at[1] + b) / 2 + side * high * ux];
      const sweep = 2 * Math.asin(Math.min(1, half / radius)) / DEG; // degrees round the circle
      const way = arc(here, center, -side * sweep);
      // along the circle where it ends: a quarter turn on from the line out from the center
      const out = Math.atan2(b - center[1], a - center[0]) / DEG;
      const along = out + side * 90 + (forwards ? 0 : 180); // counter-clockwise from +x
      return { pose: [a, b, wrap360(90 - along)], path: [...way.slice(0, -1), [a, b]], known: true };
    }
    case "move_boomerang":
      return { pose: [a, b, wrap360(c)], path: boomerang(here, [a, b, c], Number(option(step, "lead")), forwards), known: true };
    case "move_through": {
      // a smooth path from here through its points, setting off the way the robot faces, or
      // backwards the way its back does (FBLib's curveThrough, which makes it where the robot is
      // when the motion starts). Headings are the robot's
      const round = forwards ? 0 : 180;
      const end = step.options.end_heading;
      const way = pathPoints(at[0], at[1], (90 - at[2] + round) * DEG, pointsOf(step), typeof end === "number" ? (90 - end + round) * DEG : null, step.options.smooth === true, mergesPoints(step));
      const last = way[way.length - 1];
      const ends = way.length < 2 && typeof end === "number" ? end : 90 - last.heading / DEG + round; // (nowhere to go: it turns there)
      return { pose: [last.x, last.y, wrap360(ends)], path: way.map((p) => [p.x, p.y] as const), known: true };
    }
    case "follow_poses": {
      // along its poses, straight from each to the next, to the last: it ends facing the way that
      // one says it drives, or its back does
      const poses = posesOf(step);
      const last = poses.at(-1);
      if (!last) return { pose: at, path: [], known: false };
      return { pose: [last[0], last[1], wrap360(90 - last[2] / DEG + (forwards ? 0 : 180))], path: [here, ...poses.map(([x, y]) => [x, y] as const)], known: true };
    }
    default:
      return null;
  }
}

/** Whether FBLib takes a path's points that nearly coincide as one (`merged`), as its paths do
 * since they have been `smooth` or not. (A drawn step has the option from its params struct.) */
export function mergesPoints(step: RouteStepData): boolean {
  return step.options.smooth !== undefined;
}

/** How long a planned path is (in). */
export function pathLength(path: readonly Point[]): number {
  let length = 0;
  for (let i = 1; i < path.length; i++) length += Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
  return length;
}

/** The limits one of vexsim's own motions plans within: the `drive` model's (without it, what
 * vexsim/motions.hpp takes for a limit left at 0), and the step's own, and its top speed. */
export function limitsOf(step: RouteStepData, track: number, drive: RouteDriveInfo | null): { limits: Limits; speed: number } {
  const own = (key: string) => (typeof step.options[key] === "number" && (step.options[key] as number) > 0 ? (step.options[key] as number) : null);
  const limits: Limits = {
    maxVelocity: drive?.max_velocity ?? 60,
    maxAccel: own("max_accel") ?? drive?.max_accel ?? 120,
    maxLateralAccel: own("max_lateral_accel") ?? drive?.max_lateral_accel ?? 20,
    maxVolts: own("max_volts") ?? 10.5,
    kS: drive?.kS ?? 0,
    kV: drive?.kV ?? 0,
    kA: drive?.kA ?? 0,
    kT: drive?.kT ?? 0,
    startVelocity: own("start_velocity") ?? 0,
    endVelocity: own("end_velocity") ?? 0,
    c2: step.options.c2 === true,
    trackWidth: track,
  };
  return { limits, speed: own("max_velocity") ?? limits.maxVelocity };
}

/** One of vexsim's own motions from `at`, as it plans (src/trajectory.ts): the way it goes,
 * and how fast, every 10 ms. */
function planOwn(at: LemPose, step: RouteStepData, track: number, drive: RouteDriveInfo | null): Omit<Planned, "ran"> {
  const { limits, speed } = limitsOf(step, track, drive);
  if ((limits.maxVolts ?? 10.5) <= (limits.kS ?? 0) + (limits.kT ?? 0))
    return { pose: at, path: [], known: false };
  const forwards = option(step, "forwards") !== false;
  const heading = (90 - at[2]) * DEG; // radians counter-clockwise from +x
  const end = step.options.end_heading;
  const states =
    step.kind === "move_arc"
      ? planArc(at[0], at[1], heading, Math.abs(step.target[0]), -step.target[1] * DEG, forwards, speed, limits)
      : planPath(at[0], at[1], heading, pointsOf(step), forwards, typeof end === "number" ? (90 - end) * DEG : null, speed, limits);
  const last = states[states.length - 1];
  return {
    pose: [last.x, last.y, wrap360(90 - last.heading / DEG)],
    path: states.map((s) => [s.x, s.y] as const),
    speeds: states.map((s) => Math.abs(s.v)),
    seconds: last.t,
    known: true,
  };
}

/** LemLib's moveToPose drives at a carrot point `lead` of the way back from the target along
 * its heading: drawn as the curve that makes. */
function boomerang(from: Point, target: LemPose, lead: number, forwards: boolean): Point[] {
  const distance = Math.hypot(target[0] - from[0], target[1] - from[1]);
  const [dx, dy] = ahead(target[2] + (forwards ? 0 : 180));
  const carrot: Point = [target[0] - dx * lead * distance, target[1] - dy * lead * distance];
  return curve(from, carrot, [target[0], target[1]]);
}

/** How far from the way to its point a call ends facing (degrees, clockwise), as FBLib's params
 * written in it say: its back first (`{.forwards = false}`), or turned from it
 * (`{.offset = 180}`). Null: by an offset that isn't a number. */
export function callAway(step: RouteStepData): number | null {
  let away = 0;
  for (const [key, written] of Object.entries(step.code ?? {})) {
    if (!key.startsWith("args.")) continue;
    if (/\.\s*forwards\s*=\s*false\b/.test(written)) away += 180;
    const offset = /\.\s*offset\s*=\s*([^,}]+)/.exec(written);
    if (!offset) continue;
    const number = /^([-+]?(?:\d+\.?\d*|\.\d+))[fF]?$/.exec(offset[1].trim());
    if (!number) return null;
    away += Number(number[1]);
  }
  return away;
}

/** A call's motion, as its function's `// vexsim:` comment says (unknown if an argument it
 * names has no value). */
function hinted(at: LemPose, hint: MotionHintInfo, fn: RouteFunctionInfo, step: RouteStepData): Omit<Planned, "ran"> {
  const values = hint.args.map((arg) => {
    if (typeof arg === "number") return arg;
    const given = step.args[arg] ?? fn.params.find((p) => p.name === arg)?.value;
    return typeof given === "number" ? given : null;
  });
  if (values.some((v) => v === null)) return { pose: at, path: [], known: false };
  const [a, b, c] = values as number[];
  const here: Point = [at[0], at[1]];
  const away = callAway(step);
  const facing = () => (Math.hypot(a - at[0], b - at[1]) < NEAR ? at[2] : wrap360(bearing(here, [a, b]) + (away ?? 0)));
  switch (hint.motion) {
    case "drive": {
      const [dx, dy] = ahead(at[2]);
      const to: Point = [at[0] + dx * a, at[1] + dy * a];
      return { pose: [to[0], to[1], at[2]], path: [here, to], known: true };
    }
    case "turn_by":
      return { pose: [at[0], at[1], wrap360(at[2] + a)], path: [], known: true };
    case "turn_to_heading":
      return { pose: [at[0], at[1], wrap360(a)], path: [], known: true };
    case "turn_to_point":
      return { pose: [at[0], at[1], facing()], path: [], known: away !== null };
    case "arc":
      return arcFrom(at, a, b);
    case "point":
      return { pose: [a, b, facing()], path: [here, [a, b]], known: away !== null };
    case "pose":
      return { pose: [a, b, wrap360(c)], path: boomerang(here, [a, b, c], 0.6, true), known: true };
    default: // none: it doesn't move the robot
      return { pose: at, path: [], known: true };
  }
}

/** A pose as vexsim draws it: x, y and heading, degrees counter-clockwise from +x. */
export function toVexsim(pose: LemPose): [number, number, number] {
  return [pose[0], pose[1], wrap360(90 - pose[2])];
}

// --- writing steps ----------------------------------------------------------------------------

export type StepValue = string | Record<string, unknown>;

/** A step as its YAML has it, for the editor to write: `{move_to_point: [24, 0],
 * timeout: 1000}`, `{call: moveForward, args: {inches: 10}}`, `wait_until_done`. */
export function stepValue(step: RouteStepData): StepValue {
  if (step.kind === "wait_until_done") return "wait_until_done";
  if (step.kind === "call") {
    const args = Object.keys(step.args).length ? { args: { ...step.args } } : {};
    return { call: step.function, ...args };
  }
  if (step.kind === "wait" || step.kind === "wait_until") return { [step.kind]: step.target[0] };
  const info = infoOf(step);
  if (!info) return { wait: 0 };
  const single = info.target === "heading" || info.target === "distance";
  const target = single ? step.target[0] : info.target === "path" ? pointsOf(step).map((p) => [...p]) : [...step.target];
  const value: Record<string, unknown> = { [step.kind]: target };
  if (info.swing) value.locked_side = step.side ?? "left";
  value.timeout = step.timeout ?? 1000;
  for (const name of [...info.options, "async"]) if (name in step.options) value[name] = step.options[name];
  return value;
}

// --- what to say about vexsim's own motions' plans ------------------------------------------------
// vexsim route check says these too (vexsim/app/routeplan.py), in the same words. The maker works
// them out itself as well: it knows where the last run's robot was, where the check can't tell.

const SETTLE_MS = 750; // how long a motion may settle once it's there (vexsim::SettleParams)

/** What follows the plan of one of vexsim's own motions: LTV, or RAMSETE where it's asked for or
 * given a gain of its own (as vexsim::Motions has it). */
export function tracker(step: RouteStepData): "ltv" | "ramsete" {
  const { ltv, b_bar, zeta } = step.options;
  return ltv === false || b_bar !== undefined || zeta !== undefined ? "ramsete" : "ltv";
}

/** Whether one of vexsim's own motions settles on its target once its plan is over. */
export function settles(step: RouteStepData): boolean {
  return step.options.settle !== false && !step.options.end_velocity;
}

/** A timeout (ms) that covers a plan of `seconds`: 25% more for the robot falling behind it, and
 * the settling after it, if it settles. */
export function enoughMs(seconds: number, settling: boolean): number {
  return Math.ceil((seconds * 1250 + (settling ? SETTLE_MS : 0)) / 100) * 100;
}

/** What's wrong with the timeout of one of vexsim's own motions, whose plan takes `seconds`: it
 * ends before the plan, or before the robot has settled; null if it covers them. */
export function shortTimeout(step: RouteStepData, seconds: number): string | null {
  const settling = settles(step);
  if (step.timeout === null || step.timeout >= seconds * 1000 + (settling ? SETTLE_MS : 0)) return null;
  const what =
    step.timeout < seconds * 1000
      ? `the plan takes ${seconds.toFixed(2)} s, so this stops the robot before it's there`
      : `the plan takes ${seconds.toFixed(2)} s, and settling up to ${SETTLE_MS / 1000} s more, so the step can end as a TIMEOUT though the robot got there`;
  return `${what}: ${enoughMs(seconds, settling)} ms would do`;
}

/** The points of a path that aren't planned on their own, by their place in it, and why. `from`:
 * where the robot is then, if that's known. */
export function mergedPoints(points: readonly Point[], from: readonly number[] | null): Map<number, string> {
  const apart = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const found = new Map<number, string>();
  const last = points.length - 1;
  let first = 0;
  for (; from && first < last && apart(points[first], from) < MERGE_START; first++) {
    found.set(first, `${apart(points[first], from).toFixed(1)} in from where the robot is then (less than ${MERGE_START}), so it's left out`);
  }
  const one = (k: number, other: number) => found.set(k, `${apart(points[k], points[other]).toFixed(1)} in from point ${other + 1} (less than ${MERGE}), so point ${other + 1} stands for both`);
  const kept = [first];
  for (let k = first + 1; k < last; k++) {
    const before = kept[kept.length - 1];
    if (apart(points[k], points[before]) < MERGE) one(k, before);
    else kept.push(k);
  }
  // (the path always ends at its last point)
  while (first < last && kept.length && apart(points[last], points[kept[kept.length - 1]]) < MERGE) one(kept.pop()!, last);
  return found;
}

/** Where the robot is when step `k` starts, if the steps before it say (or the last run did): not
 * after a motion that only passes its target. */
export function startsFrom(route: RouteData, planned: readonly Planned[], k: number): LemPose | null {
  let j = k - 1;
  while (j >= 0 && (PAUSES as readonly string[]).includes(route.steps[j].kind)) j--;
  if (j < 0) return route.start;
  const step = route.steps[j];
  if (!planned[j] || !(planned[j].known || planned[j].ran)) return null;
  return step.options.min_speed || step.options.early_exit ? null : planned[j].pose;
}

/** What to say about step `k`'s plan, if it's one of vexsim's own motions: each at its place in
 * the step, as the route check has it (`timeout`, `ramsete[2]`). A timeout that's short of a
 * motion that doesn't settle is meant, as far as anyone can tell: the step's form shows it. */
export function planAdvice(route: RouteData, planned: readonly Planned[], k: number): { location: string; message: string }[] {
  const step = route.steps[k];
  if (!isOwn(step.kind, step.library ?? "lemlib")) return [];
  const from = startsFrom(route, planned, k);
  const found = infoOf(step)?.target === "path" ? [...mergedPoints(pointsOf(step), from)].map(([i, message]) => ({ location: `${step.kind}[${i}]`, message })) : [];
  const seconds = planned[k]?.seconds;
  const short = seconds != null && settles(step) && (from || step.kind === "move_arc") ? shortTimeout(step, seconds) : null;
  return short ? [...found, { location: "timeout", message: short }] : found;
}

/** A timeout that leaves a motion from `at` room to finish: longer the farther it goes and
 * the more it turns, or for one of vexsim's own, what its plan and its settling need
 * (milliseconds, in hundreds). */
export function timeoutFor(step: RouteStepData, at: LemPose, track = 12, drive: RouteDriveInfo | null = null): number {
  if (isOwn(step.kind, step.library ?? "lemlib")) {
    return enoughMs(planStep(at, step, undefined, track, drive).seconds ?? 0, settles(step));
  }
  const made = planStep(at, step, undefined, track);
  const end = made.pose;
  if (infoOf(step)?.target === "path" || infoOf(step)?.target === "poses") {
    // FBLib's path: by its own length, with room to settle on its end (which takes it a
    // second or more on a real drive)
    const ms = 1500 + 60 * pathLength(made.path);
    return Math.min(8000, Math.max(1500, Math.round(ms / 100) * 100));
  }
  const kind = infoOf(step)?.target;
  const arc = kind === "arc" || kind === "arc_to";
  const distance = arc ? pathLength(made.path) : Math.hypot(end[0] - at[0], end[1] - at[1]);
  const turn = Math.abs(shortest(end[2] - at[2]));
  // (an inch or two to the side is a turn, a drive and a turn back: settling took the six-bar 1.9 s.
  // An arc goes no faster than its wheels hold it: 18 in round by 90 degrees took it 2.03 s)
  const ms = (step.kind === "settle_at" ? 2000 : arc ? 1100 : 600) + 40 * distance + 4 * turn;
  return Math.min(5000, Math.max(arc ? 2600 : 800, Math.round(ms / 100) * 100));
}

/** A new step of `kind`, to add after `at` (where the robot is then): `target` if it's given,
 * else 24 inches ahead or a quarter turn on (an arc of 18 inches, a path curving off to the
 * right). A motion waits until it's done (LemLib's default is to go on at once), so the route
 * runs as it's drawn, one step after another. Its timeout fits its plan (vexsim's own motions
 * plan with the `drive` model's limits, `track` inches across). */
export function newStep(kind: string, at: LemPose, fn?: RouteFunctionInfo, target?: number[], drive: RouteDriveInfo | null = null, track = 12, library: Library = "lemlib"): RouteStepData {
  const base: RouteStepData = { kind, library, target: [], timeout: null, side: null, options: {}, function: null, args: {}, label: kind };
  const [dx, dy] = ahead(at[2]);
  const [rx, ry] = rightOf(at[2]);
  const round = (v: number) => Math.round(v * 10) / 10;
  const motion = (made: RouteStepData): RouteStepData => {
    // (an FBLib call waits for its motion as it is; LemLib's has to be told to)
    const step: RouteStepData = { ...made, target: target ?? made.target, options: library === "fblib" ? {} : { async: false } };
    return { ...step, timeout: isOwn(kind, library) ? timeoutFor(step, at, track, drive) : timeoutFor(step, at, track) };
  };
  if (library === "fblib") {
    switch (kind) {
      case "move_distance":
        return motion({ ...base, target: [24] });
      case "settle_at": // where it is: what the motion before left is what there is to put right
        return motion({ ...base, target: [round(at[0]), round(at[1])] });
      case "arc_from_here":
        return motion({ ...base, target: [18, 90] });
      case "move_arc": // to a point ahead and to the right, round a 24 in circle
        return motion({ ...base, target: [round(at[0] + dx * 24 + rx * 12), round(at[1] + dy * 24 + ry * 12), -24] });
      case "move_boomerang":
        return motion({ ...base, target: [round(at[0] + dx * 24), round(at[1] + dy * 24), round(at[2])] });
      case "move_through": // a path curving off to the right
        return motion({ ...base, target: [round(at[0] + dx * 24 + rx * 12), round(at[1] + dy * 24 + ry * 12), round(at[0] + dx * 48 + rx * 24), round(at[1] + dy * 48 + ry * 24)] });
      case "follow_poses": {
        // straight ahead: from where it is to 24 inches on, driving the same way at both
        // (from the rounded place, so rounding the two ends apart doesn't bend the line)
        const way = travelRadians(at[2]);
        const [x, y] = [round(at[0]), round(at[1])];
        return motion({ ...base, target: [x, y, way, round(x + dx * 24), round(y + dy * 24), way] });
      }
    }
  }
  switch (kind) {
    case "move_to_point":
    case "turn_to_point":
    case "swing_to_point":
      return motion({ ...base, target: [round(at[0] + dx * 24), round(at[1] + dy * 24)], side: kind === "swing_to_point" ? "left" : null });
    case "move_to_pose":
      return motion({ ...base, target: [round(at[0] + dx * 24), round(at[1] + dy * 24), round(at[2])] });
    case "turn_to_heading":
    case "swing_to_heading":
      return motion({ ...base, target: [round(wrap360(at[2] + 90))], side: kind === "swing_to_heading" ? "left" : null });
    case "move_arc":
      return motion({ ...base, target: [18, 90] });
    case "ramsete":
      return motion({ ...base, target: [round(at[0] + dx * 24 + rx * 12), round(at[1] + dy * 24 + ry * 12), round(at[0] + dx * 48 + rx * 24), round(at[1] + dy * 48 + ry * 24)] });
    case "wait":
      return { ...base, target: [250] };
    case "wait_until":
      return { ...base, target: [6] };
    case "call": {
      // its arguments: those it needs, each its default or a start
      const args: Record<string, number | boolean | string> = {};
      for (const param of fn?.params.slice(0, fn.required) ?? []) {
        args[param.name] = param.kind === "bool" ? true : param.kind === "enum" ? (param.values?.[0] ?? "") : param.name.toLowerCase().includes("timeout") ? 1000 : 0;
      }
      return { ...base, function: fn?.name ?? null, args };
    }
    default:
      return base;
  }
}

/** A step in a few words, as the list shows it: `Move to (14, 0) · max 60 · async`. Each option
 * that changes what the robot does is in it: one written as its default isn't. */
export function describe(step: RouteStepData): string {
  const n = (v: number) => String(Number(v.toFixed(2)));
  const extras: string[] = [];
  const fblib = step.library === "fblib"; // (a routine's step, as it's drawn: its defaults are its own)
  // (RAMSETE's gains count at their defaults too: giving one has RAMSETE track the motion)
  const counts = ([key, value]: [string, unknown]) => fblib || key === "async" || key === "b_bar" || key === "zeta" || value !== OPTION_DEFAULTS[key];
  const opt = Object.fromEntries(Object.entries(step.options).filter(counts));
  if (opt.forwards === false && step.kind !== "move_distance") extras.push("backwards");
  if (opt.max_speed !== undefined) extras.push(`max ${opt.max_speed}`);
  if (opt.min_speed !== undefined) extras.push(`min ${opt.min_speed}`);
  if (opt.early_exit !== undefined) extras.push(`exit ${opt.early_exit} early`);
  if (opt.lead !== undefined) extras.push(`lead ${opt.lead}`);
  if (opt.horizontal_drift !== undefined) extras.push(`drift ${opt.horizontal_drift}`);
  if (opt.direction !== undefined && opt.direction !== "auto" && opt.direction !== "shortest") extras.push(String(opt.direction));
  if (infoOf(step)?.own) {
    if (tracker(step) === "ramsete") extras.push("RAMSETE");
    if (opt.b_bar !== undefined) extras.push(`b̄ ${opt.b_bar}`);
    if (opt.zeta !== undefined) extras.push(`ζ ${opt.zeta}`);
    if (opt.settle === false) extras.push("no settle");
    if (opt.time_scaling === false) extras.push("fixed clock");
  }
  if (opt.max_velocity !== undefined) extras.push(`max ${opt.max_velocity} in/s`);
  if (opt.max_accel !== undefined) extras.push(`accel ${opt.max_accel} in/s²`);
  if (opt.max_lateral_accel !== undefined) extras.push(`turn limit ${opt.max_lateral_accel} in/s²`);
  if (opt.max_volts !== undefined) extras.push(`max ${opt.max_volts} V`);
  if (opt.start_velocity !== undefined) extras.push(`enters at ${opt.start_velocity} in/s`);
  if (opt.end_velocity !== undefined) extras.push(`exits at ${opt.end_velocity} in/s`);
  if (opt.c2 === true) extras.push("C²");
  if (opt.smooth === true) extras.push("smooth");
  if (opt.end_heading !== undefined) extras.push(`ends facing ${opt.end_heading}°`);
  if (opt.heading !== undefined) extras.push(`ends facing ${opt.heading}°`);
  if (opt.offset !== undefined && opt.offset !== 0) extras.push(opt.offset === 180 ? "its back to it" : `${opt.offset}° clockwise of it`);
  // a motion goes on at once (LemLib's way) or waits (FBLib's): said where it's the other
  if (infoOf(step)) {
    if (fblib) opt.async === true && extras.push("async");
    else extras.push(opt.async === false ? "waits" : "async");
  }
  const [a, b, c] = step.target;
  let head: string;
  if (fblib && step.kind === "move_arc") return [`Arc to (${n(a)}, ${n(b)}), radius ${n(Math.abs(c))} in ${c < 0 ? "clockwise" : "counter-clockwise"}`, ...extras].join(" · ");
  switch (step.kind) {
    case "move_to_point":
      head = `Move to (${n(a)}, ${n(b)})`;
      break;
    case "move_to_pose":
      head = `Move to (${n(a)}, ${n(b)}) facing ${n(c)}°`;
      break;
    case "move_boomerang":
      head = `Boomerang to (${n(a)}, ${n(b)}) facing ${n(c)}°`;
      break;
    case "move_distance":
      head = `Move ${n(Math.abs(a))} in ${a < 0 !== (opt.forwards === false) ? "back" : "ahead"}`;
      break;
    case "turn_to_heading":
      head = `Turn to ${n(a)}°`;
      break;
    case "turn_to_point":
      head = `Turn to face (${n(a)}, ${n(b)})`;
      break;
    case "swing_to_heading":
      head = `Swing to ${n(a)}° on the ${step.side} side`;
      break;
    case "swing_to_point":
      head = `Swing to face (${n(a)}, ${n(b)}) on the ${step.side} side`;
      break;
    case "settle_at":
      head = `Settle on (${n(a)}, ${n(b)})`;
      break;
    case "move_arc":
    case "arc_from_here":
      head = `Arc ${n(Math.abs(b))}° ${b < 0 ? "counter-clockwise" : "clockwise"}, radius ${n(a)} in`;
      break;
    case "ramsete":
    case "move_through":
      head = `${step.kind === "ramsete" ? "Smooth path" : "Path"} through ${pointsOf(step)
        .map(([x, y]) => `(${n(x)}, ${n(y)})`)
        .join(", ")}`;
      break;
    case "wait":
      head = `Wait ${n(a)} ms`;
      break;
    case "wait_until":
      head = `Wait until ${n(a)} in along`;
      break;
    case "wait_until_done":
      head = "Wait until the motion is done";
      break;
    case "call": {
      const args = Object.entries(step.args).map(([k, v]) => `${k} ${typeof v === "number" ? n(v) : v}`);
      head = `${step.function}(${args.join(", ")})`;
      break;
    }
    default:
      head = "A step that doesn't read: fix it in the YAML";
  }
  return [head, ...extras].join(" · ");
}

// --- copying steps between routes -------------------------------------------------------------

let clipboard: StepValue[] | null = null;

export function copySteps(steps: StepValue[]): void {
  clipboard = steps.map((step) => structuredClone(step));
}

export function copiedSteps(): StepValue[] | null {
  return clipboard && clipboard.map((step) => structuredClone(step));
}

// --- dragging on the field ----------------------------------------------------------------------

/** What a drag on the field holds: the start (or its heading), a step's target, its heading,
 * one of a path's points or of a list's poses, or the way one of those poses drives. */
export type Grip =
  | { kind: "start" }
  | { kind: "start-heading" }
  | { kind: "target"; index: number }
  | { kind: "heading"; index: number }
  | { kind: "waypoint"; index: number; point: number }
  | { kind: "pose-heading"; index: number; point: number };

/** A drag's value: the start's pose, a target's x and y, or a heading (a pose's too, as a
 * heading: posesOf has it in radians, counter-clockwise from +x). */
export interface Dragged {
  grip: Grip;
  value: number[];
}

/** `route` as it would be with the drag dropped, for the plan to follow it at once. */
export function withDrag(route: RouteData, dragged: Dragged | null): RouteData {
  if (!dragged) return route;
  const [a, b, c] = dragged.value;
  const { grip } = dragged;
  if (grip.kind === "start" || grip.kind === "start-heading") return { ...route, start: [a, b, c] };
  const steps = route.steps.map((step, i) => {
    if (i !== grip.index) return step;
    if (grip.kind === "pose-heading") return { ...step, target: step.target.map((v, k) => (k === 3 * grip.point + 2 ? travelRadians(a) : v)) };
    if (grip.kind === "waypoint") {
      const first = grip.point * (infoOf(step)?.target === "poses" ? 3 : 2);
      return { ...step, target: step.target.map((v, k) => (k === first ? a : k === first + 1 ? b : v)) };
    }
    // (a pose keeps its heading as its point moves, and FBLib's arc its radius)
    const three = step.target.length === 3;
    if (grip.kind === "target") return { ...step, target: three ? [a, b, step.target[2]] : [a, b] };
    return { ...step, target: three ? [step.target[0], step.target[1], a] : [a] };
  });
  return { ...route, steps };
}

/** The edit a drag makes when it's dropped: the number(s) it moved, written in place. */
export function dropEdit(route: RouteData, dragged: Dragged): { op: "set"; location: string; value: unknown } {
  const moved = withDrag(route, dragged);
  const { grip } = dragged;
  if (grip.kind === "start" || grip.kind === "start-heading") return { op: "set", location: "start", value: [...moved.start] };
  const step = moved.steps[grip.index];
  if (grip.kind === "pose-heading") return { op: "set", location: `steps[${grip.index}].${step.kind}[${grip.point}][2]`, value: posesOf(step)[grip.point][2] };
  if (grip.kind === "waypoint") {
    const [x, y] = infoOf(step)?.target === "poses" ? posesOf(step)[grip.point] : pointsOf(step)[grip.point];
    return { op: "set", location: `steps[${grip.index}].${step.kind}[${grip.point}]`, value: [x, y] };
  }
  const value = infoOf(step)?.target === "heading" ? step.target[0] : [...step.target];
  return { op: "set", location: `steps[${grip.index}].${step.kind}`, value };
}

/** `to` (a workspace path) as a path from the folder `from` is in: what a route writes for
 * its robot and field. */
export function relativePath(from: string, to: string): string {
  const base = from.split("/").slice(0, -1);
  const target = to.split("/");
  let same = 0;
  while (same < base.length && same < target.length - 1 && base[same] === target[same]) same++;
  return [...base.slice(same).map(() => ".."), ...target.slice(same)].join("/");
}

/** The file a route's name gives it, as the server names it: `Left 40` is `left_40.yaml`. */
export function routeFileName(name: string): string {
  const slug = name
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "_")
    .replace(/^_+|_+$/g, "");
  return `${slug || "route"}.yaml`;
}

/** Where the server puts a route called `name` in `project`: never over a file in `taken`. */
export function newRoutePath(project: string, name: string, taken: readonly string[]): string {
  const file = routeFileName(name.trim() || "New route");
  const stem = file.slice(0, -".yaml".length);
  const folder = project === "." ? "routes" : `${project}/routes`; // a project at the workspace's root
  let path = `${folder}/${file}`;
  for (let count = 2; taken.includes(path); count++) path = `${folder}/${stem}_${count}.yaml`;
  return path;
}

/** A marker's numbers, a run of three or more as a range: `1–3,5`. */
export function numbersText(numbers: readonly number[]): string {
  const parts: string[] = [];
  for (let i = 0; i < numbers.length; ) {
    let j = i;
    while (j + 1 < numbers.length && numbers[j + 1] === numbers[j] + 1) j++;
    parts.push(j - i >= 2 ? `${numbers[i]}–${numbers[j]}` : numbers.slice(i, j + 1).join(","));
    i = j + 1;
  }
  return parts.join(",");
}
