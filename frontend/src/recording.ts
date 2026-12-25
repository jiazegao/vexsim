// A recorded run opened in the browser: a run from the history (.vexsim/runs) or a
// telemetry log from the workspace, ready to scrub, compare and plot.

import { api } from "./api";
import { Playback } from "./playback";
import { fixed } from "./pose";
import type { RunMotions, RunRecord, Telemetry } from "./protocol";

export interface Recording {
  key: string; // the run's id, or "log:" and the log's path
  name: string;
  label: string; // the name and when it was made, to tell runs of the same name apart
  run: RunRecord | null; // null: a telemetry log from the workspace
  playback: Playback;
  telemetry: Telemetry | null; // a log's comes with it; a run's is fetched for the plots
  console: string[] | null; // null: the live session's own console shows instead
  motions: RunMotions | null; // how its routine went (a run's; a log has none)
  robot: string; // the robot and field the run form names while this is shown
  field: string;
}

/** A run from the history. `own`: the live session's run, whose console is already on screen. */
export async function openRun(id: string, own = false): Promise<Recording> {
  const [details, tape] = await Promise.all([api.run(id), api.tape(id)]);
  const { run } = details;
  return {
    key: run.id,
    name: run.name,
    label: `${when(run.created)} ${run.name}`,
    run,
    playback: new Playback(tape),
    telemetry: null,
    console: own ? null : details.console,
    motions: details.motions ?? null,
    robot: run.spec.robot,
    field: run.spec.field ?? "",
  };
}

/** A telemetry log (vexsim run --record) from the workspace, drawn with `robot` on `field` (no
 * robot: a stand-in, an 18-inch square; its plots need none). */
export async function openLog(log: string, robot: string, field: string): Promise<Recording> {
  const replay = await api.replay(log, robot || null, field || null);
  return {
    key: `log:${log}`,
    name: replay.name,
    label: replay.name,
    run: null,
    playback: new Playback(replay.tape),
    telemetry: replay.telemetry,
    console: [],
    motions: null,
    robot,
    field,
  };
}

/** A benchmark's worst case (a telemetry log in its result), drawn with the scenario's
 * robot on its field. `folder`: a benchmark run at a terminal, `result` being its folder. */
export async function openWorstCase(result: string, file: string, robot: string, field: string, folder = false): Promise<Recording> {
  const replay = folder ? await api.benchFolderReplay(result, file) : await api.benchReplay(result, file);
  return {
    key: folder ? `log:${result}/${file}` : `bench:${result}/${file}`,
    name: replay.name,
    label: replay.name,
    run: null,
    playback: new Playback(replay.tape),
    telemetry: replay.telemetry,
    console: replay.console ?? [],
    motions: null,
    robot,
    field,
  };
}

/** When a run was made: the time today (to the second: runs come quickly), the day and
 * time before. */
export function when(created: number, now = Date.now()): string {
  const date = new Date(created * 1000);
  const time = date.toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" });
  if (new Date(now).toDateString() === date.toDateString()) return time;
  return `${date.toLocaleDateString([], { month: "short", day: "numeric" })} ${time}`;
}

/** Which physics step made a run's numbers, as its record says: vexsim's step is Python,
 * or the same arithmetic compiled where there's a compiler. The two agree to a nanometre
 * over a run, not to the digit. Null for a run recorded before vexsim said. */
export function madeBy(run: RunRecord): string | null {
  if (run.physics === "compiled") return "the compiled physics step";
  if (run.physics === "python") return "the Python physics step";
  return null;
}

// Of what a run's record says it assumed, what it was told (vexsim/physics/params.py's TOLD), and
// how to say each: nobody has to measure those on a robot
const TOLD: Record<string, (value: string) => string> = {
  "sensor.preset": (value) => `sensor preset: ${value}`,
  rules: (value) => `motor rules: ${value}`,
  "thermal.initial_c": (value) => `motors at the start: ${value} °C`,
  "thermal_5_5w.initial_c": (value) => `5.5W motors at the start: ${value} °C`,
};

/** What a run was told, as its record says (its sensors' preset, its motor rules, how hot its
 * motors started); a benchmark's result too. Null where it says none. */
export function told(run: { assumes?: Record<string, string> | null }): string | null {
  const said = { ...run.assumes };
  if (said["thermal_5_5w.initial_c"] === said["thermal.initial_c"]) delete said["thermal_5_5w.initial_c"]; // (both sizes alike)
  const words = Object.entries(TOLD).flatMap(([key, say]) => (said[key] === undefined ? [] : [say(said[key])]));
  const text = words.join("; ");
  return text ? text[0].toUpperCase() + text.slice(1) : null;
}

/** What a run assumed of what nobody has measured (what 0 V does to a motor, where HOLD
 * holds), as its record says (a benchmark's result too). Null for one recorded before vexsim
 * said. */
export function assumed(run: { assumes?: Record<string, string> | null }): string | null {
  const said = Object.entries(run.assumes ?? {}).filter(([key]) => !(key in TOLD));
  if (said.length === 0) return null;
  return `Assuming ${said.map(([key, value]) => `${key}: ${value}`).join(", ")} (not measured on a robot)`;
}

/** How long the brain held some motor back for its heat, as `vexsim run --headless` prints it.
 * Null for a run recorded before vexsim said. */
export function heatText(run: RunRecord): string | null {
  if (run.derated_s == null) return null;
  return run.derated_s > 0 ? `Its motors' heat held one or more back for ${fixed(run.derated_s, 1)} s` : "No motor was held back by its heat";
}

/** How far a run's code's pose was from the truth while its program ran the robot, as
 * `vexsim run --headless` prints it: on average, at most (and when), at the end; its heading
 * on average and at most. Null for a run whose code reported no pose. */
export function poseErrorText(run: RunRecord): string | null {
  const e = run.pose_error;
  if (!e) return null;
  const at = `${fixed(e.max_in, 2)} in at most (at ${fixed(e.max_at_s, 1)} s)`;
  return `Its code's pose was off by ${fixed(e.mean_in, 2)} in on average, ${at}, ${fixed(e.final_in, 2)} in at the end; its heading by ${fixed(e.mean_deg, 2)}° on average, ${fixed(e.max_deg, 1)}° at most`;
}

/** What `vexsim run --headless` prints of a run that the line under its timeline leaves out:
 * how far its code's pose was off, all told, how long heat held its motors back, what it was
 * told, and what it assumed of what nobody has measured. Under the timeline, and in the Readings
 * where the window is too short for it there. */
export function runFacts(run: RunRecord): string[] {
  return [poseErrorText(run), heatText(run), told(run), assumed(run)].filter((fact): fact is string => !!fact).map((fact) => `${fact}.`);
}

/** What hovering over a run in the history says: its command, how far its code's pose was
 * off, what made it, what it assumed, what a click does. */
export function runTitle(run: RunRecord): string {
  const made = madeBy(run);
  return [run.command, poseErrorText(run), heatText(run), made && `Simulated with ${made}`, told(run), assumed(run), "Open this run to play it back"].filter(Boolean).join("\n\n");
}

/** A recording with a new name (and label). */
export function renamed(recording: Recording, run: RunRecord): Recording {
  return { ...recording, run, name: run.name, label: `${when(run.created)} ${run.name}` };
}

/** The telemetry of each recording, fetched once (a run's), or as it came (a log's). */
const fetched = new Map<string, Promise<Telemetry>>();

export function telemetryOf(recording: Recording): Promise<Telemetry> {
  if (recording.telemetry) return Promise.resolve(recording.telemetry);
  let pending = fetched.get(recording.key);
  if (!pending) {
    pending = api.telemetry(recording.key);
    pending.catch(() => fetched.delete(recording.key)); // try again next time
    fetched.set(recording.key, pending);
  }
  return pending;
}

export function forgetTelemetry(key: string): void {
  fetched.delete(key);
}

// --- compared runs ---------------------------------------------------------------------------

/** Runs drawn over the shown one, at most. */
export const MAX_COMPARED = 3;

/** How each compared run is drawn, in order: in grey ink, told apart by the dashes of its
 * line (on the field and in the plots) and by its name. Hues are taken: the field already
 * uses as many as stay distinct for every kind of color vision. */
export const COMPARE_DASHES: readonly (readonly number[])[] = [
  [8, 5],
  [2, 4],
  [10, 4, 2, 4],
];

/** A name short enough to label a robot on the field. */
export function shortName(name: string, max = 28): string {
  return name.length > max ? `${name.slice(0, max - 1)}…` : name;
}
