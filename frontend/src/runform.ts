// The run form: text fields as typed, turned into a RunSpec (or a reason it can't be),
// and remembered per workspace in this browser.

import type { CpuForm } from "./cpu";
import { cpuForm, cpuOf, NO_CPU } from "./cpu";
import type { ProgramSetting, RenamedInSweep, RenamedRun, RunConfiguration, RunSpec, Sweep, WorkspaceItem } from "./protocol";
import { isRunFile } from "./runfiles";
import { formatStart } from "./startpose";

export const MODES = ["autonomous", "driver", "match", "skills"] as const;
export const NOISE = ["ideal", "default", "legacy", "uncalibrated", "calibrated", "harsh", "measured", "spec"] as const;
export function noiseLabel(name: string): string {
  if (name === "default") return "default (legacy)";
  if (name === "spec" || name === "measured") return `${name} (distance)`;
  return name;
}
/** The motor rules a robot can be held to (--rules), each in a few words; "" is its own. */
export const MOTOR_RULES = [
  ["", "Use robot settings"],
  ["override", "Override · 88 W total, 55 W drive"],
  ["pinnacle", "Pinnacle · 99 W total"],
] as const;
export type MotorRules = "override" | "pinnacle";
export const STICKS = ["tank", "arcade"] as const;
export type Mode = (typeof MODES)[number];
export type Noise = (typeof NOISE)[number];
export type Sticks = (typeof STICKS)[number];

export interface RunForm {
  config: string; // the saved run configuration it was filled from; "" = none
  robot: string;
  field: string; // "" = an empty field
  program: string; // "" = none: the controller drives
  routine: string; // a PROS project's routine, run inside autonomous(); "" = as the project picks
  route: string; // or a route of the project's (routes/*.yaml), run as a routine is; "" = none
  mode: "" | Mode; // "" = the program's default
  x: string;
  y: string;
  heading: string;
  seed: string;
  rules: "" | "override" | "pinnacle";
  noise: "" | Noise; // "" = as each sensor is configured
  input: string; // "" = none
  follow: string; // a log whose path a virtual driver follows; "" = none
  sticks: Sticks; // how the program drives from the sticks (when following)
  curve: string; // its LemLib drive curve "deadband, min output, curve"; "" = none
  following: boolean; // a saved run that follows any log it's given (follow, sticks, curve)
  env: string; // KEY=VALUE, one per line
  sd: string; // PROS projects: a folder of the workspace's that stands in for the SD card; "" = a fresh card each run
  busy: string; // PROS projects: seconds a task may run without blocking (0 = no limit)
  battery: string; // the battery's charge as the run starts, in percent (100 = full)
  motorTemp: string; // how hot every motor is as it starts (°C); "" = as the robot has it, or the room's
  cpu: CpuForm; // PROS projects: the time its code takes on a Brain, measured or charged
  // the run's length (not the spec's: the session's): it stops at this simulated time, whatever
  // its program does; or gives up on its program after so long. "" = to its end; never
  seconds: string;
  maxSeconds: string;
}

export function emptyForm(): RunForm {
  return {
    config: "",
    robot: "",
    field: "",
    program: "",
    routine: "",
    route: "",
    mode: "",
    x: "0",
    y: "0",
    heading: "0",
    seed: "0",
    rules: "",
    noise: "",
    input: "",
    follow: "",
    sticks: "tank",
    curve: "",
    following: false,
    env: "",
    sd: "",
    busy: "5",
    battery: "100",
    motorTemp: "",
    cpu: NO_CPU,
    seconds: "",
    maxSeconds: "",
  };
}

function number(text: string, name: string): number {
  const value = Number(text.trim());
  if (text.trim() === "" || !Number.isFinite(value)) throw new Error(`${name} must be a number`);
  return value;
}

/** A program's environment as typed: KEY=VALUE, a line each (blank lines skipped). Throws
 * for a line that isn't one. */
export function parseEnv(text: string): Record<string, string> {
  const env: Record<string, string> = {};
  for (const raw of text.split("\n")) {
    const line = raw.trim();
    if (!line) continue;
    const at = line.indexOf("=");
    if (at <= 0) throw new Error(`environment lines are KEY=VALUE, not "${line}"`);
    env[line.slice(0, at).trim()] = line.slice(at + 1);
  }
  return env;
}

/** The spec the form describes, or why it doesn't describe one. */
export function formToSpec(form: RunForm): { spec: RunSpec } | { error: string } {
  if (!form.robot) return { error: "Pick a robot" };
  try {
    const env = parseEnv(form.env);
    const seed = number(form.seed, "Seed");
    if (!Number.isInteger(seed)) throw new Error("Seed must be a whole number");
    const busy = number(form.busy, "Busy timeout");
    if (busy < 0) throw new Error("Busy timeout can't be negative");
    const battery = form.battery.trim() === "" ? 100 : number(form.battery, "Battery charge");
    if (battery < 0 || battery > 100) throw new Error("Battery charge is a percent: 0 to 100");
    let curve: [number, number, number] | null = null;
    if (form.curve.trim()) {
      const values = form.curve.split(",").map((v) => (v.trim() === "" ? NaN : Number(v)));
      if (values.length !== 3 || !values.every(Number.isFinite)) throw new Error("The drive curve is three numbers: deadband, min output, curve (15, 20, 1.05)");
      curve = values as [number, number, number];
    }
    const following = !!form.follow || form.following;
    const motorTemp = form.motorTemp.trim() === "" ? null : number(form.motorTemp, "The motors' temperature");
    const cpu = cpuOf(form.cpu);
    const spec: RunSpec = {
      robot: form.robot,
      program: form.program || null,
      routine: (form.program && !form.route && form.routine) || null,
      ...(form.program && form.route ? { route: form.route } : {}),
      field: form.field || null,
      mode: form.mode || null,
      start: [number(form.x, "Start x"), number(form.y, "Start y"), number(form.heading, "Heading")],
      seed,
      ...(form.rules ? { rules: form.rules } : {}),
      noise: form.noise || null,
      input: form.input || null,
      follow: following ? { log: form.follow || null, sticks: form.sticks, curve } : null,
      env,
      ...(form.sd.trim() ? { sd: form.sd.trim() } : {}),
      busy_timeout: busy,
      ...(battery !== 100 ? { battery_soc: battery / 100 } : {}),
      ...(motorTemp !== null ? { motor_temp_c: motorTemp } : {}),
      ...(cpu ? { cpu } : {}),
    };
    return { spec };
  } catch (error) {
    return { error: (error as Error).message };
  }
}

export function specToForm(spec: RunSpec, config = ""): RunForm {
  const [x, y, heading] = spec.start ?? [0, 0, 0];
  return {
    config,
    robot: spec.robot,
    field: spec.field ?? "",
    program: spec.program ?? "",
    routine: spec.routine ?? "",
    route: spec.route ?? "",
    mode: (spec.mode ?? "") as RunForm["mode"],
    x: String(x),
    y: String(y),
    heading: String(heading),
    seed: String(spec.seed ?? 0),
    rules: spec.rules ?? "",
    noise: (spec.noise ?? "") as RunForm["noise"],
    input: spec.input ?? "",
    follow: spec.follow?.log ?? "",
    sticks: spec.follow?.sticks ?? "tank",
    curve: spec.follow?.curve ? spec.follow.curve.join(", ") : "",
    following: !!spec.follow,
    env: Object.entries(spec.env ?? {})
      .map(([k, v]) => `${k}=${v}`)
      .join("\n"),
    sd: spec.sd ?? "",
    busy: String(spec.busy_timeout ?? 5),
    battery: String(Number(((spec.battery_soc ?? 1) * 100).toFixed(6))),
    motorTemp: spec.motor_temp_c == null ? "" : String(spec.motor_temp_c),
    cpu: cpuForm(spec.cpu),
    seconds: "",
    maxSeconds: "",
  };
}

/** How long a run set up by the form lasts (`vexsim run --headless --seconds`), or when it gives
 * up on its program (`--max-seconds`): null for either left empty (to its end; never); or why
 * what was typed isn't a length. */
export function runLength(form: RunForm): { seconds: number | null; max_seconds: number | null } | { error: string } {
  const length = (text: string, name: string): number | null => {
    if (text.trim() === "") return null;
    const value = number(text, name);
    if (value <= 0) throw new Error(`${name} is a time after the start: more than 0 s`);
    return value;
  };
  try {
    return { seconds: length(form.seconds, "Stop at"), max_seconds: length(form.maxSeconds, "Give up after") };
  } catch (error) {
    return { error: (error as Error).message };
  }
}

/** What Run starts from the form: the run's spec and its length, as the bar has them; or what's
 * wrong with either. Every way to start a run from the form (Run, the route maker's, the first
 * run's steps, a routine beside its log) starts it so. */
export function formToRun(form: RunForm): { spec: RunSpec; length: { seconds: number | null; max_seconds: number | null } } | { error: string } {
  const result = formToSpec(form);
  if ("error" in result) return result;
  const length = runLength(form);
  if ("error" in length) return length;
  return { spec: result.spec, length };
}

/** A spec with its defaults filled in and its keys in order, to compare two. */
function canonical(spec: RunSpec): string {
  return JSON.stringify({
    robot: spec.robot,
    program: spec.program || null,
    routine: spec.routine || null,
    route: spec.route || null,
    field: spec.field || null,
    mode: spec.mode || null,
    start: (spec.start ?? [0, 0, 0]).map(Number),
    seed: spec.seed ?? 0,
    rules: spec.rules || null,
    noise: spec.noise || null,
    input: spec.input || null,
    follow: spec.follow ? [spec.follow.log || null, spec.follow.sticks ?? "tank", spec.follow.curve?.map(Number) ?? null] : null,
    env: Object.entries(spec.env ?? {}).sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0)),
    sd: spec.sd || null,
    busy_timeout: spec.busy_timeout ?? 5,
    battery_soc: spec.battery_soc ?? 1,
    motor_temp_c: spec.motor_temp_c ?? null,
    cpu: spec.cpu ? cpuForm(spec.cpu) : null,
  });
}

/** Whether the form still describes `spec` (unchanged since it was filled from it). */
export function sameRun(form: RunForm, spec: RunSpec): boolean {
  const result = formToSpec(form);
  return "spec" in result && canonical(result.spec) === canonical(spec);
}

/** The form with picks that no longer exist in the workspace cleared, and a robot picked. (A
 * run's file isn't in the workspace's list: the run checks it's still there.) */
export function reconcile(form: RunForm, items: WorkspaceItem[]): RunForm {
  const has = (kinds: string[], path: string) =>
    items.some((item) => kinds.includes(item.kind) && item.path === path);
  const next = { ...form };
  if (next.robot && !has(["robot"], next.robot)) next.robot = "";
  if (next.field && !has(["field"], next.field)) next.field = "";
  if (next.program && !has(["program", "project"], next.program)) next.program = "";
  if (next.route && !has(["route"], next.route)) next.route = "";
  if (next.input && !has(["input"], next.input)) next.input = "";
  if (next.follow && !has(["mcllog", "robotlog"], next.follow) && !isRunFile(next.follow)) next.follow = "";
  const { costs, session } = next.cpu;
  if (costs && !has(["cpucosts"], costs) && !isRunFile(costs)) next.cpu = { ...next.cpu, costs: "" };
  if (session && !has(["calsession"], session)) next.cpu = { ...next.cpu, session: "" };
  if (!has(["project"], next.program)) next.cpu = NO_CPU;
  if (!next.robot) {
    const robot = items.find((item) => item.kind === "robot" && !item.problem);
    if (robot) next.robot = robot.path;
  }
  return next;
}

/** The form with another program picked: a routine or a route of the last one's isn't this one's,
 * nor are the CPU costs it was charged with; and only a PROS project's code (`project`) has its
 * CPU time measured. */
export function withProgram(form: RunForm, program: string, project: boolean): RunForm {
  if (program === form.program) return form;
  return { ...form, program, routine: "", route: "", cpu: project && form.cpu.mode !== "charge" ? form.cpu : NO_CPU };
}

/** What the form asks of its program's CPU time: what it has picked, or what its environment says
 * (VEXSIM_CPU=measure, as a run saved before this was a choice of its own has it). */
export function cpuAsked(form: RunForm): CpuForm {
  return !form.cpu.mode && envValue(form.env, "VEXSIM_CPU") === "measure" ? { ...NO_CPU, mode: "measure" } : form.cpu;
}

/** The form with another choice of it, which its environment no longer has a say in. */
export function withCpu(form: RunForm, cpu: CpuForm): RunForm {
  return { ...form, cpu, env: withEnv(form.env, "VEXSIM_CPU", null) };
}

/** The workspace's logs a run can follow: MCL logs, and the robot logs of vexsim's logger that
 * have a pose their code logged (vexsim_log::pose; the server says which: a calibration
 * program's, or one of the quick fit's routine, has none). */
export function logsToFollow(items: readonly WorkspaceItem[]): { mcl: WorkspaceItem[]; robot: WorkspaceItem[] } {
  return {
    mcl: items.filter((item) => item.kind === "mcllog"),
    robot: items.filter((item) => item.kind === "robotlog" && !!item.followable),
  };
}

/** The form set up to follow `log`, from `start`, where the log starts (as `vexsim run --follow`
 * starts it): with no scripted input, which a run that follows a log can't take. */
export function following(form: RunForm, log: string, start: readonly [number, number, number]): RunForm {
  return { ...form, input: "", follow: log, following: true, x: formatStart(start[0]), y: formatStart(start[1]), heading: formatStart(start[2]) };
}

const KEY = "vexsim.runForm:";

export function loadForm(workspace: string): RunForm | null {
  try {
    const text = localStorage.getItem(KEY + workspace);
    return text ? { ...emptyForm(), ...(JSON.parse(text) as Partial<RunForm>) } : null;
  } catch {
    return null; // storage off (private window) or garbled: start fresh
  }
}

export function saveForm(workspace: string, form: RunForm): void {
  try {
    localStorage.setItem(KEY + workspace, JSON.stringify(form));
  } catch {
    // storage off: the form just isn't remembered
  }
}

// --- the program's settings: the environment, a variable at a time ------------------------------

/** What the environment (the form's KEY=VALUE lines) gives `name`: its last line's value, or
 * null if no line gives it. */
export function envValue(env: string, name: string): string | null {
  let found: string | null = null;
  for (const raw of env.split("\n")) {
    const line = raw.trim();
    const at = line.indexOf("=");
    if (at > 0 && line.slice(0, at).trim() === name) found = line.slice(at + 1);
  }
  return found;
}

/** The environment with `name` given `value`: in its line's place, or on a new line at the
 * end; with null, not given at all. Every other line stays as it was typed. */
export function withEnv(env: string, name: string, value: string | null): string {
  const lines = env === "" ? [] : env.split("\n");
  const mine = (raw: string) => {
    const at = raw.indexOf("=");
    return at > 0 && raw.slice(0, at).trim() === name;
  };
  const first = lines.findIndex(mine);
  const kept = lines.filter((raw, i) => !mine(raw) || (value !== null && i === first));
  if (value === null) return kept.join("\n");
  const line = `${name}=${value}`;
  if (first < 0) return [...kept.filter((raw, i) => raw.trim() !== "" || i < kept.length - 1), line].join("\n");
  return kept.map((raw) => (mine(raw) ? line : raw)).join("\n");
}

/** A routine's names: its function's, as C++ calls it, and the one FBLib's selector lists it by. */
export interface RoutineNames {
  routine: string;
  name: string;
}

/** The form once a routine of `project` has been saved under other names (renamed in the maker):
 * what named it here (the Routine picked, or the environment's FBLIB_AUTON) names it still.
 * Another project's routine of the same name isn't it. */
export function routineRenamed(form: RunForm, project: string, was: RoutineNames, now: RoutineNames): RunForm {
  if (form.program !== project) return form;
  const routine = form.routine === was.routine ? now.routine : form.routine === was.name ? now.name : form.routine;
  const env = envValue(form.env, "FBLIB_AUTON") === was.name ? withEnv(form.env, "FBLIB_AUTON", now.name) : form.env;
  return routine === form.routine && env === form.env ? form : { ...form, routine, env };
}

/** A name a routine had before (`was`, its latest last) as it's now, by the like of it: the one it's
 * listed by, its function's, or that without its namespaces (a run finds it by any). Null for a
 * name that isn't one of those, or that it has now. */
function nameNow(name: string | null | undefined, was: readonly RoutineNames[], now: RoutineNames): string | null {
  const base = (routine: string) => routine.split("::").at(-1)!;
  if (!name || [now.name, now.routine, base(now.routine)].includes(name)) return null;
  const had = [...was].reverse().find((old) => [old.name, old.routine, base(old.routine)].includes(name));
  if (!had) return null;
  return name === had.name ? now.name : name === had.routine ? now.routine : base(now.routine);
}

/** Whether a saved run is of `project`, however its path is written. */
function runsProject(run: RunConfiguration, project: string): boolean {
  const plain = (path: string) => path.replaceAll("\\", "/").replace(/^\.\//, "").replace(/\/+$/, "") || ".";
  return !!run.program && plain(run.program) === plain(project);
}

/** The saved runs of `project` that start a routine by a name it had before, each with what to
 * write in place of it. */
export function runsToRename(runs: readonly RunConfiguration[], project: string, was: readonly RoutineNames[], now: RoutineNames): RenamedRun[] {
  return runs.flatMap((run) => {
    if (!runsProject(run, project)) return [];
    const [routine, auton] = [nameNow(run.routine, was, now), nameNow(run.env?.FBLIB_AUTON, was, now)];
    return routine || auton ? [{ name: run.name, routine, auton }] : [];
  });
}

/** The saved sweeps of `project`'s runs alone that vary FBLIB_AUTON over a name a routine of its
 * had before, each with what to write in place of it. */
export function sweepsToRename(sweeps: readonly Sweep[], runs: readonly RunConfiguration[], project: string, was: readonly RoutineNames[], now: RoutineNames): RenamedInSweep[] {
  return sweeps.flatMap((sweep) => {
    const its = runs.filter((run) => sweep.runs.includes(run.name));
    if (!its.length || !its.every((run) => runsProject(run, project))) return [];
    const values = (sweep.vary?.FBLIB_AUTON ?? []).flatMap((value) => [[value, nameNow(value, was, now)]].filter((pair): pair is [string, string] => pair[1] !== null));
    return values.length ? [{ name: sweep.name, values: Object.fromEntries(values) }] : [];
  });
}

/** What the maker says of the saved runs and sweeps that have a renamed routine's old name. */
export function oldNamesText(runs: readonly { name: string }[], sweeps: readonly { name: string }[]): string {
  const count = (list: readonly unknown[], what: string) => (list.length === 0 ? [] : [list.length === 1 ? `a saved ${what}` : `${list.length} saved ${what}s`]);
  const which = [...count(runs, "run"), ...count(sweeps, "sweep")].join(" and ");
  const names = [runs, sweeps].filter((list) => list.length).map((list) => list.map(({ name }) => name).join(", ")).join("; ");
  return `${which[0].toUpperCase()}${which.slice(1)} still ${runs.length + sweeps.length === 1 ? "has" : "have"} its old name: ${names}.`;
}

/** A program's settings under their headings, in the order it said them (those with no
 * heading first). */
export function settingGroups(settings: readonly ProgramSetting[]): { group: string; settings: ProgramSetting[] }[] {
  const groups: { group: string; settings: ProgramSetting[] }[] = [];
  for (const setting of settings) {
    const name = setting.group ?? "";
    let found = groups.find((g) => g.group === name);
    if (!found) {
      found = { group: name, settings: [] };
      if (name === "") groups.unshift(found);
      else groups.push(found);
    }
    found.settings.push(setting);
  }
  return groups;
}

/** A program's settings as `vexsim run --settings` writes them: each with its code's value. */
export function settingsFile(settings: readonly ProgramSetting[]): string {
  return `${JSON.stringify({ settings }, null, 1)}\n`;
}

/** What a program's settings file is called: the program's name as the workspace's list has it
 * (a PROS project's folder's, the workspace's own for "."; a Python file's without .py). */
export function settingsFileName(program: string, items: readonly WorkspaceItem[]): string {
  const listed = items.find((item) => item.path === program && (item.kind === "program" || item.kind === "project"));
  const name = listed?.name ?? program.split("/").filter((part) => part && part !== ".").at(-1) ?? "";
  return `${name.replace(/\.py$/, "") || "program"}-settings.json`;
}

/** The settings the environment gives a value. */
export function settingsGiven(settings: readonly ProgramSetting[], env: string): ProgramSetting[] {
  return settings.filter((setting) => envValue(env, setting.name) !== null);
}

/** A switch's value as on or off, whichever word says it ("" if it's neither). */
export function flagWord(value: string): "on" | "off" | "" {
  const word = value.trim().toLowerCase();
  if (["1", "true", "on", "yes"].includes(word)) return "on";
  return ["0", "false", "off", "no"].includes(word) ? "off" : "";
}
