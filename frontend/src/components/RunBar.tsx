import { useRef, useState } from "react";
import { saveFile } from "../host";
import { lemlibTheta } from "../pose";
import type { ProgramSetting, ProjectRoutines, RunConfiguration, RunRecord, WorkspaceInfo } from "../protocol";
import type { RunForm } from "../runform";
import { routineTitle } from "../routines";
import { cpuAsked, logsToFollow, MODES, MOTOR_RULES, NOISE, noiseLabel, sameRun, settingsFile, settingsFileName, settingsGiven, STICKS, withCpu, withProgram } from "../runform";
import { runFileLabel } from "../runfiles";
import { CpuFields } from "./CpuFields";
import { SettingsForm } from "./SettingsForm";

const ANY_LOG = "*"; // a saved run that follows whichever log it's given
const ROUTE = "route:"; // the routine list's routes: no routine is called that
const NEW_ROBOT = "\u0000new"; // the robot list's "New robot…": no file is called that
const NEW_FIELD = "\u0000new field"; // the field list's "New field…"

export function RunBar(props: {
  workspace: WorkspaceInfo | null;
  form: RunForm;
  routines: ProjectRoutines | null; // the program's, when it's a PROS project
  settings?: readonly ProgramSetting[]; // what the program says it reads from its environment
  asking?: boolean; // the program hasn't run here, and is being asked which settings it reads
  settingsProblem?: string | null; // why it couldn't be asked
  onChange: (form: RunForm) => void;
  onRun: () => void;
  starting: boolean;
  configurations: RunConfiguration[];
  configFile: string;
  configError: string | null;
  runs: RunRecord[]; // the recorded ones: some have CPU costs to charge
  onPick: (name: string) => void;
  onSave: (name: string) => Promise<string | null>; // an error, or null when saved
  onDelete: (name: string) => Promise<string | null>;
  onNewRobot: () => void; // "New robot…" picked from the robots
  onNewField?: () => void; // "New field…" picked from the fields
  folded?: boolean; // a short window with a run on show: one line saying what's set up
  onFold?: (folded: boolean) => void; // given while the bar may fold: Edit and Fold
  runOnSave: boolean; // a save of the run's code or configs runs it again
  onRunOnSave: (on: boolean) => void;
  robotLog?: boolean; // each run logs its robot's sensors, as vexsim's logger does
  onRobotLog?: (on: boolean) => void;
  // set the run up to follow a log, from where it starts, if it's still `wanted` then; why not, if it can't
  onFollowLog?: (log: string, wanted: () => boolean) => Promise<string | null>;
}) {
  const { workspace, form, onChange, configurations } = props;
  const items = workspace?.items ?? [];
  const of = (kind: string) => items.filter((item) => item.kind === kind);
  const set = <K extends keyof RunForm>(key: K) => (value: RunForm[K]) => onChange({ ...form, [key]: value });
  const heading = Number(form.heading);
  const theta = Number.isFinite(heading) ? lemlibTheta(heading) : null;
  const isProject = (path: string) => of("project").some((item) => item.path === path);
  const project = isProject(form.program);
  const cpu = cpuAsked(form);
  const following = !!form.follow || form.following;
  const logs = logsToFollow(items);
  const settings = form.program ? (props.settings ?? []) : [];
  const couldnt = (props.settingsProblem ?? "").split("\n")[0].slice(0, 200); // (a build's error goes on)
  const given = settingsGiven(settings, form.env).length;
  const listed = project ? props.routines : null;
  const routines = listed?.found ? listed : null;
  const routes = listed?.routes ?? [];
  const pickRoutine = (value: string) => {
    const route = value.startsWith(ROUTE) ? routes.find((r) => r.path === value.slice(ROUTE.length)) : undefined;
    const start = route ? route.start : routines?.routines.find((r) => r.name === value)?.start; // where its setPose puts it
    const at = start ? { x: String(start[0]), y: String(start[1]), heading: String(start[2]) } : {};
    if (route) onChange({ ...form, routine: "", route: route.path, ...at, ...(route.robot ? { robot: route.robot } : {}), field: route.field ?? form.field });
    else onChange({ ...form, routine: value, route: "", ...at });
  };

  const chosen = configurations.find((c) => c.name === form.config) ?? null;
  const changed = chosen !== null && !sameRun(form, chosen);
  const [naming, setNaming] = useState<string | null>(null); // the new configuration's name, while asking
  const [confirming, setConfirming] = useState(false);
  const [message, setMessage] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  // what's been picked to follow, or instead (a saved run, recorded input): only the last pick counts
  const picks = useRef(0);
  const letGo = () => picks.current++; // (a log picked to follow before is let go)
  const act = async (work: () => Promise<string | null>) => {
    setBusy(true);
    const error = await work();
    setBusy(false);
    setMessage(error);
    return error;
  };
  /** A log picked to follow: the run follows it from where it starts (None: no log). Where a
   * log starts is the server's to say: by then something else may have been picked, and then
   * what it says of this one is let go. */
  const pickLog = async (value: string) => {
    if (value === ANY_LOG) return;
    const pick = ++picks.current;
    const last = () => pick === picks.current;
    if (value && props.onFollowLog) {
      const why = await props.onFollowLog(value, last);
      if (last()) setMessage(why);
      return;
    }
    onChange({ ...form, follow: value, following: value !== "" });
    if (!value) setMessage(null); // (why the log picked before couldn't be followed, say)
  };

  if (props.folded) {
    const named = (path: string) => items.find((item) => item.path === path)?.name ?? path.split("/").at(-1) ?? path;
    const route = form.route ? named(form.route) : "";
    const what = [
      form.program ? named(form.program) : "driven by hand",
      form.routine || route,
      form.mode,
      `from ${form.x || 0}, ${form.y || 0} at ${form.heading || 0}°`,
    ].filter(Boolean);
    return (
      <form
        className="runbar folded"
        aria-label="Set up a run"
        onSubmit={(event) => {
          event.preventDefault();
          props.onRun();
        }}
        data-testid="runbar-folded"
      >
        <h2 className="visually-hidden">Set up a run</h2>
        <div className="row">
          <span className="run-summary" title="The run as it's set up: Edit to change it">
            <b>{chosen && !changed ? chosen.name : form.robot ? named(form.robot) : "No robot picked"}</b>
            <span className="muted"> {chosen && !changed ? "" : "· "}{what.join(" · ")}</span>
          </span>
          <span className="spacer" />
          <OnSave runOnSave={props.runOnSave} onRunOnSave={props.onRunOnSave} />
          <button type="button" className="ghost small" onClick={() => props.onFold?.(false)} title="Change the robot, the program, the start and the rest" data-testid="runbar-edit">
            Edit
          </button>
          <button type="submit" id="run" className="primary" disabled={!form.robot || props.starting} data-testid="run">
            {props.starting ? "Starting…" : "Run"}
          </button>
        </div>
      </form>
    );
  }

  return (
    <form
      className="runbar"
      aria-label="Set up a run"
      onSubmit={(event) => {
        event.preventDefault();
        props.onRun();
      }}
    >
      <h2 className="visually-hidden">Set up a run</h2>
      <div className="row">
        <label className="field config" title={`Saved runs, kept in ${props.configFile}`}>
          <span>
            Saved run {changed && <em className="changed">changed</em>}
          </span>
          <select
            value={chosen ? chosen.name : ""}
            onChange={(e) => {
              letGo();
              props.onPick(e.target.value);
            }}
            data-testid="config"
          >
            <option value="">{configurations.length ? "None (set it up below)" : "None saved yet"}</option>
            {configurations.map((c) => (
              <option key={c.name} value={c.name}>
                {c.name}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>Robot</span>
          <select value={form.robot} onChange={(e) => (e.target.value === NEW_ROBOT ? props.onNewRobot() : set("robot")(e.target.value))} data-testid="robot">
            {!form.robot && <option value="">Pick a robot…</option>}
            {of("robot").map((item) => (
              <option key={item.path} value={item.path} disabled={!!item.problem}>
                {item.name}
                {item.problem ? " (has errors)" : ""}
              </option>
            ))}
            <option value={NEW_ROBOT}>New robot…</option>
          </select>
        </label>
        <label className="field">
          <span>Field</span>
          <select value={form.field} onChange={(e) => (e.target.value === NEW_FIELD ? props.onNewField?.() : set("field")(e.target.value))} data-testid="field-select">
            <option value="">Empty field (walls only)</option>
            {of("field").map((item) => (
              <option key={item.path} value={item.path} disabled={!!item.problem}>
                {item.name}
              </option>
            ))}
            {props.onNewField && <option value={NEW_FIELD}>New field…</option>}
          </select>
        </label>
        <label className="field wide">
          <span>Program</span>
          <select value={form.program} onChange={(e) => onChange(withProgram(form, e.target.value, isProject(e.target.value)))} data-testid="program">
            <option value="">None: drive it with the keys or a gamepad</option>
            {of("program").length > 0 && (
              <optgroup label="Python programs">
                {of("program").map((item) => (
                  <option key={item.path} value={item.path}>
                    {item.name}
                  </option>
                ))}
              </optgroup>
            )}
            {of("project").length > 0 && (
              <optgroup label="PROS projects (built when you run them)">
                {of("project").map((item) => (
                  <option key={item.path} value={item.path}>
                    {item.name}
                    {folderOf(item.path) === "." ? "" : ` · ${folderOf(item.path)}`}
                  </option>
                ))}
              </optgroup>
            )}
          </select>
        </label>
        {(routines || routes.length > 0) && (
          <label
            className="field routine"
            title={`The routine to run inside the project's autonomous(), in place of the one it calls (${routines ? `the functions in ${routines.header}` : "it has none"}), or one of its routes (routes/): picking one starts the robot where its setPose puts it`}
          >
            <span>Routine</span>
            <select value={form.route ? ROUTE + form.route : form.routine} onChange={(e) => pickRoutine(e.target.value)} data-testid="routine">
              <option value="">As the project picks</option>
              {routines && form.routine && !routines.routines.some((r) => r.name === form.routine) && <option value={form.routine}>{form.routine} (not in {routines.header})</option>}
              {routines?.routines.map((r) => (
                <option key={r.name} value={r.name} disabled={!r.source} title={routineTitle(r)}>
                  {r.display ?? r.name}
                  {r.source ? "" : " (not found)"}
                  {r.display && !r.registered ? " (not registered)" : ""}
                </option>
              ))}
              {(routes.length > 0 || form.route) && (
                <optgroup label="Routes (routes/)">
                  {form.route && !routes.some((r) => r.path === form.route) && <option value={ROUTE + form.route}>{form.route} (not found)</option>}
                  {routes.map((r) => (
                    <option key={r.path} value={ROUTE + r.path} disabled={!!r.problem} title={r.problem ?? r.path}>
                      {r.name}
                      {r.problem ? " (has errors)" : ""}
                    </option>
                  ))}
                </optgroup>
              )}
            </select>
          </label>
        )}
        <label className="field narrow-ish">
          <span>Mode</span>
          <select value={form.mode} onChange={(e) => set("mode")(e.target.value as RunForm["mode"])} data-testid="mode">
            <option value="">Program's default</option>
            {MODES.map((mode) => (
              <option key={mode} value={mode}>
                {mode}
              </option>
            ))}
          </select>
        </label>
        <div className="actions">
          <button type="submit" id="run" className="primary" disabled={!form.robot || props.starting} data-testid="run">
            {props.starting ? "Starting…" : "Run"}
          </button>
        </div>
      </div>
      <div className="row secondary">
        <fieldset className="start" title="Where the robot starts: inches from the field's center, heading counter-clockwise from +x. Or drag the robot on the field.">
          <legend>Start</legend>
          <label>
            x
            <input inputMode="decimal" value={form.x} onChange={(e) => set("x")(e.target.value)} aria-label="Start x (in)" />
          </label>
          <label>
            y
            <input inputMode="decimal" value={form.y} onChange={(e) => set("y")(e.target.value)} aria-label="Start y (in)" />
          </label>
          <label>
            heading
            <input inputMode="decimal" value={form.heading} onChange={(e) => set("heading")(e.target.value)} aria-label="Start heading (degrees)" />
            °
          </label>
          <span className="muted hint" title="LemLib measures theta clockwise from +y: chassis.setPose(x, y, theta)">
            = LemLib θ {theta === null ? "—" : `${+theta.toFixed(2)}°`}
          </span>
        </fieldset>
        <label className="field narrow">
          <span>Seed</span>
          <input inputMode="numeric" value={form.seed} onChange={(e) => set("seed")(e.target.value)} aria-label="Seed" />
        </label>
        <details className="more">
          <summary>More</summary>
          <div className="more-body">
            <label className="field">
              <span>Motor rules</span>
              <select value={form.rules} onChange={(e) => set("rules")(e.target.value as RunForm["rules"])} data-testid="rules">
                {MOTOR_RULES.map(([rules, words]) => (
                  <option key={rules} value={rules}>
                    {words}
                  </option>
                ))}
              </select>
            </label>
            <label className="field">
              <span>Sensor noise</span>
              <select value={form.noise} onChange={(e) => set("noise")(e.target.value as RunForm["noise"])} data-testid="noise">
                <option value="">As configured</option>
                {NOISE.map((noise) => (
                  <option key={noise} value={noise}>
                    {noiseLabel(noise)}
                  </option>
                ))}
              </select>
            </label>
            <label
              className="field narrow-ish"
              title="How charged the battery is as the run starts, as vexsim run --battery sets it: a battery that's run down gives the motors less voltage. Does the autonomous hold on a 60% battery? (100: full)"
            >
              <span>Battery charge (%)</span>
              <input inputMode="decimal" value={form.battery} onChange={(e) => set("battery")(e.target.value)} placeholder="100" aria-label="Battery charge (%)" data-testid="battery" />
            </label>
            <label
              className="field narrow-ish"
              title="How hot every motor is as the run starts, as vexsim run --motor-temp sets it: motors still warm from the last match reach the heat they're held back at (55 °C) sooner. Empty: as the robot's overrides have it, or the room's temperature."
            >
              <span>Motors start at (°C)</span>
              <input inputMode="decimal" value={form.motorTemp} onChange={(e) => set("motorTemp")(e.target.value)} placeholder="the room's" aria-label="Motors start at (°C)" data-testid="motor-temp" />
            </label>
            <label className="field">
              <span>Recorded controller input</span>
              <select
                value={form.input}
                onChange={(e) => {
                  letGo();
                  set("input")(e.target.value);
                }}
                disabled={following}
                data-testid="input"
              >
                <option value="">None</option>
                {of("input").map((item) => (
                  <option key={item.path} value={item.path}>
                    {item.name}
                  </option>
                ))}
              </select>
            </label>
            <label
              className="field"
              title="A virtual driver drives the robot along a real robot's path, with the program's driver control: from its robot log (the first pose its code logged with vexsim_log::pose) or its MCL log. Picking one starts the robot where the log does; the run ends with the log."
            >
              <span>Follow a robot's log</span>
              <select value={form.follow || (following ? ANY_LOG : "")} onChange={(e) => void pickLog(e.target.value)} disabled={!!form.input} data-testid="follow">
                <option value="">None</option>
                {following && !form.follow && <option value={ANY_LOG}>The one it replays (pick it on its log)</option>}
                {form.follow && ![...logs.mcl, ...logs.robot].some((item) => item.path === form.follow) && <option value={form.follow}>{runFileLabel(form.follow)}</option>}
                {logs.robot.length > 0 && (
                  <optgroup label="Robot logs (vexsim's logger)">
                    {logs.robot.map((item) => (
                      <option key={item.path} value={item.path} title={item.detail}>
                        {item.name}
                      </option>
                    ))}
                  </optgroup>
                )}
                {logs.mcl.length > 0 && (
                  <optgroup label="MCL logs">
                    {logs.mcl.map((item) => (
                      <option key={item.path} value={item.path} title={item.detail}>
                        {item.name}
                      </option>
                    ))}
                  </optgroup>
                )}
              </select>
            </label>
            {following && (
              <>
                <label className="field narrow-ish" title="How the program drives from the sticks: tank (both sticks' y) or arcade (left y forward, right x turning)">
                  <span>Its sticks</span>
                  <select value={form.sticks} onChange={(e) => set("sticks")(e.target.value as RunForm["sticks"])} data-testid="sticks">
                    {STICKS.map((sticks) => (
                      <option key={sticks} value={sticks}>
                        {sticks}
                      </option>
                    ))}
                  </select>
                </label>
                <label className="field narrow-ish" title="The program's LemLib ExpoDriveCurve(deadband, min output, curve), if it shapes the sticks with one">
                  <span>Its drive curve</span>
                  <input value={form.curve} onChange={(e) => set("curve")(e.target.value)} placeholder="none" aria-label="Drive curve" spellCheck={false} data-testid="curve" />
                </label>
              </>
            )}
            <label
              className="field narrow-ish"
              title="End the run at this moment of simulated time, whatever its program does, as vexsim run --headless --seconds does: a driver run, or one with recorded input, never ends by itself. Empty: it runs to its end, or until Stop. Restart runs it as long again."
            >
              <span>Stop at (s)</span>
              <input inputMode="decimal" value={form.seconds} onChange={(e) => set("seconds")(e.target.value)} placeholder="its end" aria-label="Stop at (s)" data-testid="stop-at" />
            </label>
            <label
              className="field narrow-ish"
              title="Give up on a program that is still running after this many seconds of simulated time, and say so, as vexsim run --headless --max-seconds does (the command gives up after 180 s). Empty: it runs until it ends, or until Stop."
            >
              <span>Give up after (s)</span>
              <input inputMode="decimal" value={form.maxSeconds} onChange={(e) => set("maxSeconds")(e.target.value)} placeholder="never" aria-label="Give up after (s)" data-testid="give-up-after" />
            </label>
            <label className="field narrow" title="PROS projects: stop the run if one task runs this many seconds of real time without waiting (0 = never)">
              <span>Busy timeout (s){project ? "" : " · PROS"}</span>
              <input inputMode="decimal" value={form.busy} onChange={(e) => set("busy")(e.target.value)} aria-label="Busy timeout (s)" data-testid="busy" />
            </label>
            <label
              className="field"
              title="PROS projects: a folder of the workspace's that stands in for the brain's SD card (/usd/), kept from run to run, as vexsim run --sd does (it's made if it isn't there). Left empty, each run has a card of its own, empty as it starts: what its code writes there is under the run's Files."
            >
              <span>SD card folder{project ? "" : " · PROS"}</span>
              <input value={form.sd} onChange={(e) => set("sd")(e.target.value)} placeholder="none: a fresh card each run" aria-label="SD card folder" spellCheck={false} data-testid="sd" />
            </label>
            {props.onRobotLog && (
              <label
                className="check"
                title="Each run writes robot_log.csv in its folder, as vexsim run --robot-log does: what the robot's own sensors read and what its code told its motors, every 10 ms, as a real robot's log. It's among the run's Files, to fit or compare with a real robot's."
              >
                <input type="checkbox" checked={!!props.robotLog} onChange={(e) => props.onRobotLog?.(e.target.checked)} data-testid="robot-log" />
                Log the robot's sensors (as vexsim's logger does)
              </label>
            )}
            {(project || cpu.mode !== "") && (
              <div className="cpu-fields">
                <CpuFields value={cpu} onChange={(value) => onChange(withCpu(form, value))} runs={props.runs} items={items} programs={[form.program]} />
              </div>
            )}
            <label className="field env">
              <span>Environment for the program (KEY=VALUE per line)</span>
              <textarea rows={3} value={form.env} onChange={(e) => set("env")(e.target.value)} placeholder="VEXSIM_AUTON=Left 40" spellCheck={false} data-testid="env" />
              {form.program && settings.length === 0 && (
                <span className="muted small" data-testid="settings-hint">
                  A program can say which of these it reads (vexsim::setting, bot.setting in Python): they're then a form here, beside More.
                  {props.asking ? " vexsim is asking this one now." : couldnt ? ` vexsim couldn't ask this one (${couldnt}): its form is here once it has run.` : ""}
                </span>
              )}
            </label>
          </div>
        </details>
        {props.asking && form.program && settings.length === 0 && (
          <span
            className="muted small asking"
            role="status"
            data-testid="settings-asking"
            title="This program hasn't run here yet, so vexsim is asking it which settings it reads: it is built (a project's first build takes a while; a run started meanwhile shares it) and run until its initialize() is over."
          >
            Settings: asking the program…
          </span>
        )}
        {settings.length > 0 && (
          <details className="more settings" data-testid="settings">
            <summary title="What the program says it reads from its environment (the last time it ran, or when vexsim asked it): each with the value its own code has for it">
              Settings{given ? ` · ${given} set` : ""}
            </summary>
            <div className="more-body">
              <p className="muted small">
                What the program says it reads from its run. A box left empty keeps the code's own value (shown in it); what you give is this run's, and is kept with a saved run (as its environment: More).{" "}
                <button
                  type="button"
                  className="ghost small"
                  onClick={() => saveFile(new Blob([settingsFile(settings)], { type: "application/json" }), settingsFileName(form.program, items))}
                  title="These settings, each with its code's value, as vexsim run --settings writes them"
                  data-testid="settings-json"
                >
                  JSON
                </button>
              </p>
              <SettingsForm settings={settings} env={form.env} onEnv={set("env")} />
            </div>
          </details>
        )}
        <OnSave runOnSave={props.runOnSave} onRunOnSave={props.onRunOnSave} />
        <span className="spacer" />
        <div className="configs" aria-label="Saved runs">
          {naming !== null ? (
            <>
              <input
                autoFocus
                value={naming}
                onChange={(e) => setNaming(e.target.value)}
                onKeyDown={(e) => {
                  if (e.key === "Escape") setNaming(null);
                }}
                placeholder="Name this run"
                aria-label="Name for the saved run"
                data-testid="config-name"
                maxLength={80}
              />
              <button
                type="button"
                disabled={!naming.trim() || busy}
                data-testid="config-save-as"
                onClick={async () => {
                  const name = naming.trim();
                  if (configurations.some((c) => c.name.toLowerCase() === name.toLowerCase())) {
                    setMessage(`A saved run is already named "${name}"`);
                    return;
                  }
                  if (!(await act(() => props.onSave(name)))) setNaming(null);
                }}
              >
                Save
              </button>
              <button type="button" className="ghost" onClick={() => setNaming(null)}>
                Cancel
              </button>
            </>
          ) : confirming && chosen ? (
            <>
              <span className="small">Delete “{chosen.name}”?</span>
              <button
                type="button"
                className="danger"
                disabled={busy}
                onClick={async () => {
                  await act(() => props.onDelete(chosen.name));
                  setConfirming(false);
                }}
              >
                Delete
              </button>
              <button type="button" className="ghost" onClick={() => setConfirming(false)}>
                Keep
              </button>
            </>
          ) : (
            <>
              <button
                type="button"
                className="ghost small"
                disabled={!changed || busy || !!props.configError}
                title={chosen ? `Save these settings as “${chosen.name}”` : "Pick a saved run first"}
                onClick={() => chosen && act(() => props.onSave(chosen.name))}
              >
                Save
              </button>
              <button
                type="button"
                className="ghost small"
                disabled={!form.robot || busy || !!props.configError}
                title="Save these settings as a new run"
                data-testid="config-new"
                onClick={() => {
                  setMessage(null);
                  setNaming(chosen ? `${chosen.name} (copy)` : "");
                }}
              >
                Save as…
              </button>
              <button type="button" className="ghost small" disabled={!chosen || busy || !!props.configError} onClick={() => setConfirming(true)}>
                Delete
              </button>
            </>
          )}
          {props.onFold && (
            <button type="button" className="ghost small" onClick={() => props.onFold?.(true)} title="Fold these settings to one line, for more room for the field" data-testid="runbar-fold">
              Fold
            </button>
          )}
        </div>
      </div>
      {(message || props.configError) && (
        <p className="config-message" role="alert">
          <span aria-hidden="true">⚠</span> {props.configError ? `${props.configError} (fix it, then refresh)` : message}
        </p>
      )}
    </form>
  );
}

/** The folder a workspace path is in ("." for the workspace itself). */
function folderOf(path: string): string {
  const at = path.lastIndexOf("/");
  return at < 0 ? "." : path.slice(0, at);
}

/** Run on save: with it on, the run on show runs again whenever a file it's made from is saved
 * (its program or project, its robot, field or route). */
function OnSave(props: { runOnSave: boolean; onRunOnSave: (on: boolean) => void }) {
  return (
    <label className="onsave" title="Run again whenever a file this run is made from is saved: its program or project, its robot, field or route">
      <input type="checkbox" checked={props.runOnSave} onChange={(event) => props.onRunOnSave(event.target.checked)} data-testid="run-on-save" />
      Run on save
    </label>
  );
}
