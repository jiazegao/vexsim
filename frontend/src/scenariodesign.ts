// A benchmark scenario's Design view (vexsim/bench/scenario.py; README section 11): its forms
// show the scenario as its YAML has it (`ConfigCheck.written`, whether or not it loads), and
// each change is a few edits the server writes into the YAML in place (vexsim/app/yamledit.py),
// so its text and comments stay the scenario. A default is written by leaving its key out.

import { shown } from "./design";
import type { ConfigEdit, Scenario, ScenarioChoices } from "./protocol";

export type Written = Record<string, unknown>;
export type Task = Scenario["task"];
export type TaskType = Task["type"];
export type Disturbance = NonNullable<Scenario["disturbances"]>[number];
export type DisturbanceType = Disturbance["type"];

export const set = (location: string, value: unknown): ConfigEdit => ({ location, op: "set", value });
export const remove = (location: string): ConfigEdit => ({ location, op: "remove" });
export const add = (location: string, value: unknown): ConfigEdit => ({ location, op: "add", value });
export const rename = (location: string, value: string): ConfigEdit => ({ location, op: "rename", value });

// --- reading what's written ------------------------------------------------------------------

/** A mapping, or null for anything else. */
export function mapOf(value: unknown): Written | null {
  return typeof value === "object" && value !== null && !Array.isArray(value) ? (value as Written) : null;
}

/** A list, or null for anything else. */
export function listOf(value: unknown): unknown[] | null {
  return Array.isArray(value) ? value : null;
}

/** A number, or null for anything else (true and false aren't numbers). */
export function numberOf(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

/** A value as its box shows it: a number tidily, a word as it is, a list or a mapping as YAML
 * writes it on one line, nothing for none. */
export function valueText(value: unknown): string {
  if (value === undefined || value === null) return "";
  if (typeof value === "number") return shown(value);
  if (typeof value === "string") return value;
  if (typeof value === "boolean") return String(value);
  if (Array.isArray(value)) return `[${value.map(valueText).join(", ")}]`;
  const map = mapOf(value);
  return map ? `{${Object.entries(map).map(([k, v]) => `${k}: ${valueText(v)}`).join(", ")}}` : String(value);
}

const PLAIN_KEY = /^[A-Za-z_][A-Za-z0-9_]*$/;

/** A place in the YAML as the server's edits name it: `task.x`, `disturbances[2].at_s`,
 * `randomize.params["wheel.omni.lateral_mu"]` (a key that isn't one word, quoted). */
export function place(...parts: (string | number)[]): string {
  let out = "";
  for (const part of parts) {
    if (typeof part === "number") out += `[${part}]`;
    else if (PLAIN_KEY.test(part)) out += out ? `.${part}` : part;
    else out += `["${part}"]`;
  }
  return out;
}

/** The edits that take a key out (back to its default): none when it isn't written. */
export function cleared(parent: unknown, key: string, location: string): ConfigEdit[] {
  return mapOf(parent) && key in mapOf(parent)! ? [remove(location)] : [];
}

export type NumberRule = "any" | "positive" | "nonnegative" | "fraction";

/** The number typed in a box (`what` names it), or an Error saying why it can't be one. */
export function typedNumber(text: string, rule: NumberRule, what: string): number {
  const value = Number(text);
  if (!text.trim() || !Number.isFinite(value)) throw new Error(`${what}: "${text}" isn't a number.`);
  if (rule === "positive" && value <= 0) throw new Error(`${what} is more than 0.`);
  if (rule === "nonnegative" && value < 0) throw new Error(`${what} is 0 or more.`);
  if (rule === "fraction" && !(value >= 0 && value <= 1)) throw new Error(`${what} is between 0 and 1.`);
  return value;
}

/** A range typed as "low, high" (`what` names it), or an Error saying why it isn't one. */
export function typedRange(text: string, what: string, fraction = false): [number, number] {
  const parts = text.split(/[\s,]+/).filter(Boolean);
  const range = parts.map(Number);
  if (range.length !== 2 || !range.every(Number.isFinite)) throw new Error(`${what} is two numbers, low and high: "${text}" isn't.`);
  if (fraction && !range.every((v) => v >= 0 && v <= 1)) throw new Error(`${what} is two numbers between 0 and 1: "${text}" isn't.`);
  if (range[0] > range[1]) throw new Error(`${what} is low, then high: "${text}" isn't.`);
  return [range[0], range[1]];
}

/** A number as a form writes one it worked out: to a tenth (never -0). */
function tenth(value: number): number {
  const tidy = Math.round(value * 10) / 10;
  return tidy === 0 ? 0 : tidy;
}

// --- the 15 s check, the voltage cap and the seeds ---------------------------------------------

export const AWP_S = 15; // seconds into autonomous: when the game checks its win point

/** Whether trials are watched to 15 s and checked there, as the form has it: "" where it's by
 * the time limit (`check_awp` left out), and what that comes to (`limit`: the model's own). */
export function awpChoice(written: Written, limit: unknown): { choice: "" | "true" | "false"; on: boolean } {
  const said = written.check_awp;
  if (typeof said === "boolean") return { choice: said ? "true" : "false", on: said };
  return { choice: "", on: (numberOf(written.time_limit_s) ?? numberOf(limit) ?? AWP_S) >= AWP_S };
}

/** The voltage caps the scenario compares, as the form's list has them: none said, one, both,
 * or something else as it's written (`other`). */
export type CapChoice = "" | "none" | "rated" | "both" | "other";

export function capChoice(written: Written): CapChoice {
  const assume = written.assume;
  if (assume === undefined || assume === null) return "";
  const caps = mapOf(assume)?.voltage_cap;
  if (mapOf(assume) && caps === undefined) return "";
  const list = listOf(caps);
  if (!list) return "other";
  if (!list.length) return "";
  if (list.length === 1 && (list[0] === "none" || list[0] === "rated")) return list[0];
  return list.length === 2 && list.includes("none") && list.includes("rated") ? "both" : "other";
}

/** The edits that assume `choice` of the voltage cap (none said: what was assumed taken out). */
export function capEdits(written: Written, choice: CapChoice): ConfigEdit[] {
  const assume = mapOf(written.assume);
  if (choice === capChoice(written) || choice === "other") return [];
  if (choice !== "") return [set("assume.voltage_cap", choice === "both" ? ["none", "rated"] : [choice])];
  return [remove(assume && Object.keys(assume).length > 1 ? "assume.voltage_cap" : "assume")];
}

export const MOST_SEEDS = 1000; // in one list, as many as the Bench page runs

/** Seeds as typed: "0-9", "0, 1, 2" or both ("0-4, 7"). Throws, saying why, where they aren't. */
export function readSeeds(text: string, what: string): number[] {
  const seeds: number[] = [];
  for (const part of text.replace(/\s*-\s*/g, "-").split(/[\s,]+/).filter(Boolean)) {
    const range = /^(\d+)(?:-(\d+))?$/.exec(part);
    if (!range) throw new Error(`${what} are whole numbers, like 0-9 or 0, 1, 2: "${part}" isn't.`);
    const [first, last] = [Number(range[1]), Number(range[2] ?? range[1])];
    if (last < first) throw new Error(`${what}: ${part} goes from high to low.`);
    if (seeds.length + last - first >= MOST_SEEDS) throw new Error(`${what}: that's more than ${MOST_SEEDS}.`);
    for (let seed = first; seed <= last; seed++) seeds.push(seed);
  }
  const twice = seeds.find((seed, i) => seeds.indexOf(seed) !== i);
  if (twice !== undefined) throw new Error(`${what}: ${twice} is there twice.`);
  return seeds;
}

/** Seeds as their box shows them: three or more in a row as a range ("0-9, 20"). Anything else
 * written there, as it is. */
export function seedsText(value: unknown): string {
  const seeds = listOf(value);
  if (!seeds?.every((seed) => Number.isInteger(seed))) return valueText(value);
  const parts: string[] = [];
  for (let i = 0; i < seeds.length; ) {
    let j = i;
    while (j + 1 < seeds.length && seeds[j + 1] === (seeds[j] as number) + 1) j++;
    if (j - i < 2) j = i;
    parts.push(j > i ? `${seeds[i]}-${seeds[j]}` : String(seeds[i]));
    i = j + 1;
  }
  return parts.join(", ");
}

/** The edits for a list of seeds typed (`key`; blank: none). A grid has robots and runs both, or
 * neither: a first list of one brings the other in at seed 0, and one taken out takes both. */
export function seedEdits(written: Written, key: "robot_seeds" | "run_seeds", text: string): ConfigEdit[] {
  const other = key === "robot_seeds" ? "run_seeds" : "robot_seeds";
  if (!text.trim()) return [...cleared(written, key, key), ...cleared(written, other, other)];
  const seeds = readSeeds(text, key === "robot_seeds" ? "The robots' seeds" : "The runs' seeds");
  const edits = [set(key, seeds)];
  return written[other] == null ? [...edits, set(other, [0])] : edits;
}

/** What a grid of seeds comes to, in words, or null without one. */
export function gridText(written: Written): string | null {
  const [robots, runs] = [listOf(written.robot_seeds)?.length, listOf(written.run_seeds)?.length];
  if (!robots || !runs) return null;
  const many = (n: number, what: string) => `${n} ${what}${n === 1 ? "" : "s"}`;
  return `${many(robots, "robot")} × ${many(runs, "run")}: ${many(robots * runs, "trial")} of each combination`;
}

/** Things' places vary in one of two ways, by a spread or by bounded offsets, never both: why
 * `key` can't be set to `value` as the scenario is written, or null. */
export function placementProblem(written: Written, key: "field_xy_in" | "element_offset_in" | "piece_offset_in", value: number): string | null {
  const randomize = mapOf(written.randomize) ?? {};
  if (key !== "field_xy_in") return numberOf(randomize.field_xy_in) ? "Places vary by Spread as it is: clear that first, to give an offset." : null;
  const offsets = [["element_offset_in", "Elements"], ["piece_offset_in", "Pieces"]].filter(([k]) => randomize[k] != null).map(([, label]) => label);
  return value > 0 && offsets.length ? `Places vary by an offset as it is: clear ${listed(offsets)} first, to give a spread.` : null;
}

// --- the start and the task ------------------------------------------------------------------

export interface StartAt {
  x: number;
  y: number;
  heading: number;
}

/** Where the robot starts, as written (0 for what isn't). */
export function startOf(written: Written): StartAt {
  const start = mapOf(written.start) ?? {};
  return { x: numberOf(start.x) ?? 0, y: numberOf(start.y) ?? 0, heading: numberOf(start.heading) ?? 0 };
}

/** The edits that set the start's `key` (`value` null: back to 0, its default; the start
 * taken out when nothing's left in it). */
export function startEdits(written: Written, key: "x" | "y" | "heading", value: number | null): ConfigEdit[] {
  if (value !== null) return [set(`start.${key}`, value)];
  const start = mapOf(written.start);
  if (!start || !(key in start)) return [];
  return Object.keys(start).length === 1 ? [remove("start")] : [remove(`start.${key}`)];
}

/** What each task type has, in the order its form shows them (vexsim/bench/scenario.py; the
 * types below fail the build if the server's models and this disagree). */
export const TASK_FIELDS = {
  move_to_point: ["x", "y", "forwards", "tolerance_in"],
  move_to_pose: ["x", "y", "heading", "tolerance_in", "heading_tolerance_deg"],
  turn_to_heading: ["heading", "heading_tolerance_deg"],
  drive: ["distance_in", "tolerance_in"],
  follow: ["waypoints", "tolerance_in"],
} as const satisfies { [T in TaskType]: readonly FieldOf<T>[] };

/** What each task type can't do without. */
export const TASK_NEEDS = {
  move_to_point: ["x", "y"],
  move_to_pose: ["x", "y", "heading"],
  turn_to_heading: ["heading"],
  drive: ["distance_in"],
  follow: ["waypoints"],
} as const satisfies { [T in TaskType]: readonly NeedOf<T>[] };

type TaskOf<T extends TaskType> = Extract<Task, { type: T }>;
type FieldOf<T extends TaskType> = Exclude<keyof TaskOf<T>, "type">;
type NeedOf<T extends TaskType> = { [K in FieldOf<T>]-?: undefined extends TaskOf<T>[K] ? never : K }[FieldOf<T>];
type Unlisted = { [T in TaskType]: Exclude<FieldOf<T>, (typeof TASK_FIELDS)[T][number]> | Exclude<NeedOf<T>, (typeof TASK_NEEDS)[T][number]> }[TaskType];
/** True while every field of every task type is listed above, and every one it needs. */
export type EveryTaskField = [Unlisted] extends [never] ? true : never;
export const EVERY_TASK_FIELD: EveryTaskField = true;

/** The task types as the form offers them. */
export const TASK_TYPES: readonly (readonly [TaskType, string])[] = [
  ["move_to_point", "Move to a point"],
  ["move_to_pose", "Move to a pose"],
  ["turn_to_heading", "Turn to a heading"],
  ["drive", "Drive straight"],
  ["follow", "Follow waypoints"],
];

/** A point `distance` in ahead of the start. */
function ahead(start: StartAt, distance: number): [number, number] {
  const turn = (start.heading * Math.PI) / 180;
  return [tenth(start.x + distance * Math.cos(turn)), tenth(start.y + distance * Math.sin(turn))];
}

/** A list of points as written, or null where it isn't one. */
export function pointsOf(value: unknown): [number, number][] | null {
  const list = listOf(value);
  if (!list) return null;
  const points = list.map((p) => listOf(p)?.map(numberOf) ?? []);
  return points.every((p) => p.length === 2 && p[0] !== null && p[1] !== null) ? (points as [number, number][]) : null;
}

/** A point to add to the end of a path: as far on again as its last step went (with one
 * point, or none, two feet ahead of it, or of the start). */
export function nextPoint(points: readonly [number, number][], start: StartAt): [number, number] {
  if (points.length >= 2) {
    const [[x0, y0], [x1, y1]] = points.slice(-2);
    return [tenth(2 * x1 - x0), tenth(2 * y1 - y0)];
  }
  const from = points.length ? { ...start, x: points[0][0], y: points[0][1] } : start;
  return ahead(from, 24);
}

/** Where a task ends up, as written: its point, its path's last point, or a drive's end. */
function targetOf(task: Written, start: StartAt): [number, number] | null {
  const [x, y] = [numberOf(task.x), numberOf(task.y)];
  if (x !== null && y !== null) return [x, y];
  const points = pointsOf(task.waypoints);
  if (points?.length) return points[points.length - 1];
  const distance = numberOf(task.distance_in);
  return distance === null ? null : ahead(start, distance);
}

/** The edits that make the task a `type` task: the new type, the fields it doesn't have taken
 * out, and those it needs that aren't written put in, from where the old task went (its point,
 * its path's end, facing the way there) or else two feet from the start (a turn: a quarter
 * turn from it). Throws, saying why, if the task isn't written as a mapping of its fields. */
export function taskTypeEdits(written: Written, type: TaskType): ConfigEdit[] {
  const task = mapOf(written.task);
  if (!task) throw new Error("The task isn't written as a mapping of its fields (type, x, y, …), so its type can't be changed here: change it in the YAML.");
  if (task.type === type) return [];
  const fields: readonly string[] = TASK_FIELDS[type];
  const edits = [set("task.type", type)];
  for (const key of Object.keys(task)) if (key !== "type" && !fields.includes(key)) edits.push(remove(place("task", key)));
  const start = startOf(written);
  const target = targetOf(task, start);
  const away = target && Math.hypot(target[0] - start.x, target[1] - start.y) > 0.05 ? target : null;
  const point = away ?? ahead(start, 24);
  const starting: Record<string, unknown> = {
    x: point[0],
    y: point[1],
    heading: away && type !== "turn_to_heading" ? tenth((Math.atan2(away[1] - start.y, away[0] - start.x) * 180) / Math.PI) : tenth(start.heading + 90),
    distance_in: away ? tenth(Math.hypot(away[0] - start.x, away[1] - start.y)) : 24,
    waypoints: [[start.x, start.y], point],
  };
  for (const need of TASK_NEEDS[type] as readonly string[]) if (!(need in task)) edits.push(set(place("task", need), starting[need]));
  return edits;
}

/** The controllers written with a built-in kind a `type` task hasn't (CONTROLLER_KINDS): after
 * the task's type changes, they need another. */
export function misfits(written: Written, type: TaskType, choices: ScenarioChoices | null): string[] {
  const kinds = choices?.controller_kinds[type] ?? [];
  return (listOf(written.controllers) ?? []).flatMap((c, i) => {
    const kind = mapOf(c)?.kind;
    if (typeof kind !== "string" || kind.includes(":") || kind === "pros" || kinds.includes(kind)) return [];
    return [typeof mapOf(c)?.name === "string" ? (mapOf(c)!.name as string) : `controller ${i + 1}`];
  });
}

/** A few names as a sentence: "a", "a and b", "a, b and c". */
export function listed(names: readonly string[]): string {
  return names.length <= 1 ? (names[0] ?? "") : `${names.slice(0, -1).join(", ")} and ${names[names.length - 1]}`;
}

// --- disturbances ----------------------------------------------------------------------------

export const DISTURBANCES: readonly (readonly [DisturbanceType, string])[] = [
  ["push", "A push"],
  ["imu_bias_step", "An IMU bias step"],
  ["tracking_wheel_liftoff", "A tracking wheel liftoff"],
];

/** A disturbance to start from, a second into the trial (as the README's examples have them):
 * a liftoff on the robot's first rotation sensor. Throws, saying why, when it has none. */
export function newDisturbance(type: DisturbanceType, choices: ScenarioChoices | null): Record<string, unknown> {
  if (type === "push") return { type, at_s: 1, duration_s: 0.3, force_n: [0, 25] };
  if (type === "imu_bias_step") return { type, at_s: 1, deg_per_s: 0.5 };
  const robot = choices?.robot;
  if (!robot) throw new Error("Which tracking wheel lifts off? The robot's config doesn't load, so its sensors aren't known: fix it first, or write the liftoff in the YAML.");
  if (!robot.rotation_ports.length) throw new Error("The robot has no rotation sensor: there's no tracking wheel to lift off.");
  return { type, at_s: 1, duration_s: 0.2, port: robot.rotation_ports[0] };
}

// --- what each seed varies -------------------------------------------------------------------

/** A range to start a parameter's from: the model's own value, give or take a tenth. */
export function newRange(value: number | null | undefined): [number, number] {
  if (value === null || value === undefined || !Number.isFinite(value) || value === 0) return [0, 0];
  const [a, b] = [value * 0.9, value * 1.1].map((v) => Number(v.toPrecision(4)));
  return a <= b ? [a, b] : [b, a];
}

/** The parameters the scenario varies, as written (none: an empty mapping). */
export function paramsOf(written: Written): Written {
  return mapOf(mapOf(written.randomize)?.params) ?? {};
}

/** The edits that vary `key` over its model's range (an Error if it's varied already). */
export function addParamEdits(written: Written, key: string, choices: ScenarioChoices | null): ConfigEdit[] {
  if (key in paramsOf(written)) throw new Error(`${key} is varied already.`);
  return [set(place("randomize", "params", key), newRange(choices?.params[key]))];
}

/** The edits that stop varying `key` (the parameters taken out with the last one). */
export function removeParamEdits(written: Written, key: string): ConfigEdit[] {
  const params = paramsOf(written);
  if (!(key in params)) return [];
  return Object.keys(params).length === 1 ? [remove("randomize.params")] : [remove(place("randomize", "params", key))];
}

// --- localizers ------------------------------------------------------------------------------

/** The localizers as the scenario has them: as written, or its default, all of them. */
export function localizersOf(written: Written): { names: unknown[]; written: boolean } {
  const list = listOf(written.localizers);
  return list ? { names: list, written: true } : { names: ["all"], written: false };
}

/** Why a localizer or a controller of your own can't be written as `text` (null: it can). */
export function factoryProblem(text: string): string | null {
  return /^[^:\s][^:]*\.py:[A-Za-z_][A-Za-z0-9_]*$/.test(text)
    ? null
    : `One of your own is file.py:factory, a Python file (from the scenario's folder) and the function in it that makes it: "${text}" isn't.`;
}

/** The edits that add localizer `name` (with the default, all, when none are written). */
export function addLocalizerEdits(written: Written, name: string): ConfigEdit[] {
  const { names, written: there } = localizersOf(written);
  if (!name) return [];
  if (names.includes(name)) throw new Error(`${name} is there already.`);
  return there ? [add("localizers", name)] : [set("localizers", [...names, name])];
}

/** The edits that take localizer `index` away: the last one leaves the default, all. */
export function removeLocalizerEdits(written: Written, index: number): ConfigEdit[] {
  const { names, written: there } = localizersOf(written);
  if (!there) return [];
  return names.length <= 1 ? [remove("localizers")] : [remove(`localizers[${index}]`)];
}

// --- controllers -----------------------------------------------------------------------------

/** What a controller's kind is, as the form's list has it: the task's default (none written),
 * one of the task's built-ins, a PROS project, one of your own (file.py:factory), or a kind
 * this task hasn't (`other`). */
export type KindChoice = "" | "pros" | "factory" | "other" | string;

export function kindChoice(kind: unknown, builtins: readonly string[]): KindChoice {
  if (kind === undefined || kind === null) return "";
  if (typeof kind !== "string") return "other";
  if (kind === "pros") return "pros";
  if (kind.includes(":")) return "factory";
  return builtins.includes(kind) ? kind : "other";
}

/** The edits that give controller `index` (as written: `controller`) the kind picked in the
 * form: none (the task's default), a built-in or `pros` (with the first of `projects`, from
 * the scenario's folder, if it has none), a factory (`factory`, already checked). Only `pros`
 * takes a project: a change from it takes the project out. */
export function kindEdits(index: number, controller: Written, choice: string, projects: readonly string[], factory = ""): ConfigEdit[] {
  const at = (key: string) => `controllers[${index}].${key}`;
  const edits: ConfigEdit[] = [];
  if (choice === "") {
    if ("kind" in controller) edits.push(remove(at("kind")));
  } else edits.push(set(at("kind"), choice === "factory" ? factory : choice));
  if (choice === "pros") {
    if (!("project" in controller) && projects.length) edits.push(set(at("project"), projects[0]));
  } else if ("project" in controller) edits.push(remove(at("project")));
  return edits;
}

/** Why a controller can't be named `name` (null: it can): it needs one, its own. */
export function controllerNameProblem(name: string, others: readonly unknown[]): string | null {
  if (!name.trim()) return "A controller needs a name: the report's tables and charts go by it.";
  if (others.includes(name)) return `There's a controller named ${name} already.`;
  return null;
}

/** A controller to add: of the task's built-in kinds, the first no other controller has (as
 * named by it), named apart from the others. With none written, the task's default. */
export function newController(written: Written, builtins: readonly string[]): Record<string, unknown> {
  const controllers = (listOf(written.controllers) ?? []).map(mapOf);
  const used = controllers.map((c) => c?.kind ?? builtins[0]);
  const kind = builtins.find((k) => !used.includes(k)) ?? builtins[0] ?? "pros";
  const names = controllers.map((c) => c?.name);
  let name = kind;
  for (let n = 2; names.includes(name); n++) name = `${kind} ${n}`;
  return { name, kind };
}

/** The edits that take controller `index` away: the last one leaves the default, the task's
 * first built-in. */
export function removeControllerEdits(written: Written, index: number): ConfigEdit[] {
  const count = listOf(written.controllers)?.length ?? 0;
  if (index >= count) return [];
  return count === 1 ? [remove("controllers")] : [remove(`controllers[${index}]`)];
}

/** An option's value as typed: a number, true or false, or else a word. */
export function optionValue(text: string): string | number | boolean {
  const trimmed = text.trim();
  if (!trimmed) throw new Error("An option needs a value (× takes the option away).");
  if (trimmed === "true" || trimmed === "false") return trimmed === "true";
  const number = Number(trimmed);
  return /^[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?$/.test(trimmed) && Number.isFinite(number) ? number : trimmed;
}

/** Why an option can't be named `name` (null: it can): a word, not taken. */
export function optionNameProblem(name: string, taken: readonly string[]): string | null {
  if (!PLAIN_KEY.test(name)) return `An option's name is a word (letters, digits and _, not first a digit): "${name}" isn't.`;
  if (taken.includes(name)) return `There's an option ${name} already.`;
  return null;
}

/** The edits that take option `key` of controller `index` away (its options with the last). */
export function removeOptionEdits(index: number, controller: Written, key: string): ConfigEdit[] {
  const options = mapOf(controller.options) ?? {};
  if (!(key in options)) return [];
  return Object.keys(options).length === 1 ? [remove(`controllers[${index}].options`)] : [remove(place("controllers", index, "options", key))];
}
