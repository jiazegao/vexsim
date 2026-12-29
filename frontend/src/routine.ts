// An FBLib routine in the autonomous maker (PLAN.md section 25): a routine of a project's
// auton file, its C++ the only copy. The server reads it into the route model (each top-level
// statement a step, FBLib's motions by FBLib's own names) and writes each change into the C++
// in place. Here: how an editor tab names it, the steps the picker offers from FBLib's API as
// the project's headers declare it, a new step's value, and its steps as the shapes the plan
// and the field draw (route.ts's FBLIB_MOTIONS), which one small table gives: what a motion's
// target is drawn as, and whether it moves, turns or swings.

import type { FblibApiInfo, FblibMotionInfo, RouteData, RouteDriveInfo, RouteFunctionInfo, RouteStepData } from "./protocol";
import type { Dragged, DrawnStep, LemPose, Planned, StepValue } from "./route";
import { dropEdit, infoOf, mergedPoints, mergesPoints, newStep, pointsOf, posesOf, startsFrom } from "./route";
import type { StepOption } from "./stepsearch";

export { projectOfFile, routineKey, ROUTINE_MARK, splitKey, tabTitle } from "./tabkey";

/** A motion's name as people say it: moveToPoint is "Move to point". */
export function motionTitle(name: string): string {
  const words = name.replace(/([a-z0-9])([A-Z])/g, "$1 $2").toLowerCase();
  return words.charAt(0).toUpperCase() + words.slice(1);
}

export function motionOf(api: FblibApiInfo | null | undefined, kind: string): FblibMotionInfo | null {
  return api?.motions.find((m) => m.name === kind) ?? null;
}

/** The motions a routine's steps can be: FBLib's, but the one only code can call. */
export function motionsOf(api: FblibApiInfo | null | undefined): FblibMotionInfo[] {
  return api?.motions.filter((m) => !m.code_only) ?? [];
}

/** The shape a motion is drawn as (route.ts's FBLIB_MOTIONS), by what its target is and
 * whether it moves, turns or swings (null: drawn from FBLib's own plan alone). */
export function drawnAs(motion: FblibMotionInfo): string | null {
  const key = `${motion.shape}/${motion.kind}`;
  const table: Record<string, string> = {
    "point/move": "move_to_point",
    "point/settle": "settle_at",
    "point/turn": "turn_to_point",
    "point/swing": "swing_to_point",
    "heading/turn": "turn_to_heading",
    "heading/swing": "swing_to_heading",
    "distance/move": "move_distance",
    "arc_to/move": "move_arc",
    "arc/move": "arc_from_here",
    "pose/move": "move_boomerang",
    "path/move": "move_through",
    "poses/move": "follow_poses",
  };
  return table[key] ?? null;
}

/** The options the plan reads, by FBLib's field names and its YAML routes' names. */
const DRAWN_OPTIONS: Record<string, string> = {
  forwards: "forwards",
  offset: "offset",
  direction: "direction",
  heading: "heading",
  targetTolerance: "tolerance",
  endHeading: "end_heading",
  smooth: "smooth",
  lead: "lead",
  minSpeed: "min_speed",
  earlyExitRange: "early_exit",
};

/** Those of them that say how a motion goes, or how it ends facing. (A turn goes on the spot,
 * whichever way round.) */
const waysOf = (motion: FblibMotionInfo) => ["forwards", "offset", "heading", "endHeading", "smooth", "lead", ...(motion.kind === "swing" ? ["direction"] : [])];

/** Whether a step says one of those in code: a field, or the params struct that has it. */
function saysInCode(motion: FblibMotionInfo, code: Record<string, string>): boolean {
  const ways = waysOf(motion);
  return Object.keys(code).some((key) => {
    const struct = motion.params.find((p) => p.name === key)?.struct;
    return motion.fields.some((f) => (f.key === key || (struct && f.struct === struct)) && ways.includes(f.name));
  });
}

/** A routine's step as the plan draws it: the shape of its motion, with the options the plan
 * reads (each as the step writes it, else its params struct's default); or (a motion only
 * FBLib's plan places, one whose target is written as code, or whether an arc or a distance is
 * driven backwards) a step whose end only a run knows. A call, a pause and code are as they are. */
export function drawnStep(step: RouteStepData, api: FblibApiInfo | null | undefined): DrawnStep {
  const motion = motionOf(api, step.kind);
  if (!motion) return step.kind === "code" ? { ...step, kind: "invalid" } : step;
  const kind = drawnAs(motion);
  const code = step.code ?? {};
  if (!kind || Object.keys(code).some((k) => k.startsWith("target"))) return { ...step, kind: "invalid" };
  const unsure = saysInCode(motion, code);
  if (unsure && (motion.shape === "arc" || motion.shape === "distance")) return { ...step, kind: "invalid" };
  const options: Record<string, number | boolean | string> = {};
  const given = (name: string, value: number | boolean | string) => {
    const as = DRAWN_OPTIONS[name];
    if (as) options[as] = name === "direction" ? String(value).toLowerCase() : value;
  };
  for (const field of motion.fields) if (field.default !== null && !field.hidden) given(field.name, field.default);
  for (const [name, value] of Object.entries(step.options)) given(name, value);
  return { ...step, kind, library: "fblib", options, ...(unsure ? { unsure } : {}) };
}

/** A routine as the plan and the field draw it. */
export function drawnRoute(route: RouteData, api: FblibApiInfo | null | undefined): RouteData {
  return { ...route, steps: route.steps.map((step) => drawnStep(step, api)) };
}

/** The edit a drag on the field makes to a routine: where the drawn step's motion is written,
 * by the routine's own method name. */
export function routineDropEdit(route: RouteData, drawn: RouteData, dragged: Dragged): { op: "set"; location: string; value: unknown } {
  const edit = dropEdit(drawn, dragged);
  const grip = dragged.grip;
  if (grip.kind === "start" || grip.kind === "start-heading") return edit;
  const from = drawn.steps[grip.index].kind;
  const to = route.steps[grip.index].kind;
  const prefix = `steps[${grip.index}].${from}`;
  return edit.location.startsWith(prefix) ? { ...edit, location: `steps[${grip.index}].${to}${edit.location.slice(prefix.length)}` } : edit;
}

/** What to say of the points of step `index`'s path that FBLib leaves out, each at its place in
 * the step (`movePlanned[1]`): they nearly coincide with the one before, or with where the robot
 * is then (as the plan has it, or the run). */
export function pathAdvice(route: RouteData, drawn: RouteData, planned: readonly Planned[], index: number): { location: string; message: string }[] {
  const step = drawn.steps[index];
  if (infoOf(step)?.target !== "path" || !mergesPoints(step)) return [];
  const known = route.start_written !== false || route.start_from; // (else it's drawn from wherever)
  const left = mergedPoints(pointsOf(step), known ? startsFrom(drawn, planned, index) : null);
  return [...left].map(([k, message]) => ({ location: `${route.steps[index].kind}[${k}]`, message }));
}

// (each pause: its kind, its title, and the call FBLib's routine makes)
const PAUSES = [
  ["wait", "Wait (ms)", "wait(ms)"],
  ["wait_until", "Wait until the motion is this far along", "chassis.waitUntilDist(distance)"],
  ["wait_until_turned", "Wait until the motion has turned this far", "chassis.waitUntilTurned(degrees)"],
  ["wait_until_done", "Wait until the motion is done", "chassis.waitUntilSettled()"],
] as const;

/** Every step there is to add to a routine: FBLib's motions as its headers declare them, the
 * pauses, then the functions its file can call. */
export function routineStepOptions(api: FblibApiInfo | null | undefined, functions: readonly RouteFunctionInfo[]): StepOption[] {
  const options: StepOption[] = motionsOf(api).map((m) => {
    const title = motionTitle(m.name);
    const call = `chassis.${m.name}`;
    return { id: m.name, kind: m.name, title, detail: call, group: "FBLib", words: [title, m.name, call, "FBLib"] };
  });
  for (const [kind, title, call] of PAUSES) {
    if (kind === "wait_until_turned" && !api?.wait_turned) continue; // (an FBLib from before it)
    const shown = kind === "wait" && api && !api.pause ? "pros::delay(ms)" : call;
    options.push({ id: kind, kind, title, detail: shown, group: "pause", words: [title, kind, shown] });
  }
  for (const fn of functions) {
    const file = fn.header.split("/").at(-1) ?? fn.header;
    options.push({ id: `call:${fn.name}`, kind: "call", title: `${fn.name}()`, detail: fn.declaration, group: file, fn, words: [fn.name, file] });
  }
  return options;
}

/** A new step of a routine, as the server writes one: a motion by FBLib's names (its target
 * as the plan has it from `at`, and a timeout that fits it), a pause, or a call with the
 * arguments it needs. Null where it can't be made here. */
export function newRoutineStep(kind: string, at: LemPose, api: FblibApiInfo | null | undefined, fn?: RouteFunctionInfo, target?: number[], track = 12, drive: RouteDriveInfo | null = null): StepValue | null {
  if (kind === "wait") return { wait: 250 };
  if (kind === "wait_until") return { wait_until: 6 };
  if (kind === "wait_until_turned") return { wait_until_turned: 45 };
  if (kind === "wait_until_done") return "wait_until_done";
  if (kind === "call") {
    if (!fn) return null;
    const args: Record<string, unknown> = {};
    for (const param of fn.params.slice(0, fn.required)) args[param.name] = param.value ?? (param.kind === "bool" ? false : param.kind === "enum" ? (param.values?.[0] ?? 0) : 0);
    return { call: fn.name, ...(Object.keys(args).length ? { args } : {}) };
  }
  const motion = motionOf(api, kind);
  const drawn = motion ? drawnAs(motion) : null;
  if (!motion || !drawn) return null;
  const made = newStep(drawn, at, fn, target, drive, track, "fblib");
  const value: Record<string, unknown> = {};
  if (motion.shape === "path") value[kind] = pointsOf(made).map((p) => [...p]);
  else if (motion.shape === "poses") value[kind] = posesOf(made);
  else if (motion.shape === "heading" || motion.shape === "distance") value[kind] = made.target[0];
  else value[kind] = [...made.target];
  if (motion.kind === "swing") value.side = "left";
  value.timeout = made.timeout ?? 1000;
  return value;
}

/** A routine step's value as the picker pastes or duplicates it: its statement, as written. */
export function routineStepValue(step: RouteStepData): StepValue {
  return { code: step.text ?? "" };
}

/** Where a routine's step says it's written as code: the key's text, if any. */
export function codeOf(step: RouteStepData, key: string): string | null {
  const code = step.code ?? {};
  return Object.hasOwn(code, key) ? code[key] : null;
}

// --- dragging a call of the team's functions --------------------------------------------------

/** The function a call step calls, among `functions` (named as the routine's namespace names
 * them, or as written). */
export function calledBy(step: RouteStepData, functions: readonly RouteFunctionInfo[]): RouteFunctionInfo | undefined {
  if (step.kind !== "call" || !step.function) return undefined;
  const name = step.function;
  return functions.find((f) => f.name === name) ?? functions.find((f) => name.endsWith(`::${f.name}`) || f.name.endsWith(`::${name}`));
}

/** The parameters a call's `// vexsim: point(x, y)` (or pose, or turn_to_point) comment says its
 * point is, when both are parameters the call gives (or defaults) numbers for. */
function pointParams(step: RouteStepData, fn: RouteFunctionInfo | undefined): [string, string] | null {
  const hint = fn?.hint;
  if (!hint || !["point", "pose", "turn_to_point"].includes(hint.motion)) return null;
  const [xs, ys] = hint.args;
  if (typeof xs !== "string" || typeof ys !== "string") return null;
  const code = step.code ?? {};
  if (`args.${xs}` in code || `args.${ys}` in code) return null;
  return [xs, ys];
}

/** The parameter its comment says is the heading it ends at, likewise. */
function headingParam(step: RouteStepData, fn: RouteFunctionInfo | undefined): string | null {
  const hint = fn?.hint;
  const theta = hint?.motion === "turn_to_heading" ? hint.args[0] : hint?.motion === "pose" ? hint.args[2] : null;
  return typeof theta === "string" && !(`args.${theta}` in (step.code ?? {})) ? theta : null;
}

function argNumber(step: RouteStepData, fn: RouteFunctionInfo, name: string): number | null {
  const given = step.args[name];
  if (typeof given === "number") return given;
  const value = fn.params.find((p) => p.name === name)?.value;
  return typeof value === "number" ? value : null;
}

/** What a call is dragged by on the field, as its function's comment says. */
export interface CallHandles {
  point: [number, number] | null; // it goes there...
  faces: boolean; // ...or only turns to it, where it is
  turns: boolean; // it ends at a heading
}

/** Each step's handles, where it calls a function whose comment gives it any. */
export function callHandles(steps: readonly RouteStepData[], functions: readonly RouteFunctionInfo[]): (CallHandles | null)[] {
  return steps.map((step) => {
    const fn = calledBy(step, functions);
    if (!fn) return null;
    const [params, theta] = [pointParams(step, fn), headingParam(step, fn)];
    const x = params && argNumber(step, fn, params[0]);
    const y = params && argNumber(step, fn, params[1]);
    const point: [number, number] | null = x === null || y === null ? null : [x, y];
    const turns = theta !== null && argNumber(step, fn, theta) !== null;
    return point || turns ? { point, faces: fn.hint?.motion === "turn_to_point", turns } : null;
  });
}

/** The arguments a drag of a call's point or heading changes, and their values (null: the drag
 * isn't of a call's). */
function draggedArgs(route: RouteData, functions: readonly RouteFunctionInfo[], dragged: Dragged): [string, number][] | null {
  const { grip, value } = dragged;
  if (grip.kind !== "target" && grip.kind !== "heading") return null;
  const step = route.steps[grip.index];
  const fn = calledBy(step, functions);
  if (grip.kind === "heading") {
    const theta = headingParam(step, fn);
    return theta === null ? null : [[theta, value[0]]];
  }
  const params = pointParams(step, fn);
  return params && [[params[0], value[0]], [params[1], value[1]]];
}

/** `route` with a dragged call's point or heading moved, for the plan to follow the drag (null:
 * the drag isn't of a call's). */
export function withCallDrag(route: RouteData, functions: readonly RouteFunctionInfo[], dragged: Dragged | null): RouteData | null {
  const changed = dragged && draggedArgs(route, functions, dragged);
  if (!dragged || !changed || !("index" in dragged.grip)) return null;
  const { index } = dragged.grip;
  return { ...route, steps: route.steps.map((s, k) => (k === index ? { ...s, args: { ...s.args, ...Object.fromEntries(changed) } } : s)) };
}

/** The edits a dropped drag of a call's point or heading makes: its arguments, written in place. */
export function callDropEdits(route: RouteData, functions: readonly RouteFunctionInfo[], dragged: Dragged): { op: "set"; location: string; value: unknown }[] | null {
  const changed = draggedArgs(route, functions, dragged);
  if (!changed || !("index" in dragged.grip)) return null;
  const { index } = dragged.grip;
  return changed.map(([name, value]) => ({ op: "set", location: `steps[${index}].args.${name}`, value: Math.round(value * 10) / 10 }));
}
