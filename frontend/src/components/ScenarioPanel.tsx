import { NOISE, noiseLabel } from "../runform";
import type { KeyboardEvent } from "react";
import { useRef, useState } from "react";
import { shown } from "../design";
import type { ConfigEdit, PlacedIssue, ScenarioChoices, WorkspaceInfo } from "../protocol";
import { relativePath } from "../route";
import type { CapChoice, DisturbanceType, NumberRule, TaskType, Written } from "../scenariodesign";
import {
  add,
  addLocalizerEdits,
  addParamEdits,
  AWP_S,
  awpChoice,
  capChoice,
  capEdits,
  cleared,
  controllerNameProblem,
  DISTURBANCES,
  disturbanceTypeEdits,
  factoryProblem,
  gridText,
  keyProblem,
  kindChoice,
  kindEdits,
  listed,
  listOf,
  localizersOf,
  mapOf,
  misfits,
  newController,
  newDisturbance,
  nextItem,
  nextPoint,
  numberOf,
  optionNameProblem,
  optionValue,
  paramsOf,
  place,
  placementProblem,
  pointsOf,
  remove,
  removeControllerEdits,
  removeLocalizerEdits,
  removeOptionEdits,
  removeParamEdits,
  rename,
  seedEdits,
  seedsText,
  set,
  startEdits,
  startOf,
  TASK_FIELDS,
  TASK_TYPES,
  taskTypeEdits,
  typedNumber,
  typedRange,
  valueText,
} from "../scenariodesign";
import { useScrollFocus } from "../scrollfocus";
import { Entry, Row } from "./DesignPanel";
import { ScenarioField } from "./ScenarioField";

/** Makes a change: the edits `make` returns (then `done`, said in the editor), or the reason
 * it throws, said there instead. */
type Act = (make: () => ConfigEdit[], done?: () => string | null) => Promise<void>;
type Run = (make: () => ConfigEdit[], done?: () => string | null) => void;

const DISTURBANCE_TITLES: Record<string, string> = { push: "Push", imu_bias_step: "IMU bias step", tracking_wheel_liftoff: "Tracking wheel liftoff" };

const TRIAL = ["start", "noise", "battery_soc", "time_limit_s", "settle_window_s", "check_awp", "assume"]; // each trial's

/** A benchmark scenario's Design view: a form for each part of it (what it is, where the
 * robot starts, the task, what goes wrong, what each seed varies, the localizers and the
 * controllers to compare), showing what its YAML says, whether or not it loads. Each change is
 * a few edits the server writes into the YAML where they belong, so the text and its comments
 * stay the scenario; a default is written by leaving its key out. The server's check says
 * what's wrong at each part, as `vexsim bench` would. */
export function ScenarioPanel(props: {
  path: string; // the scenario's, in the workspace: its paths are written from its folder
  written: Written; // as its YAML has it
  choices: ScenarioChoices | null;
  stale: boolean; // the YAML doesn't read just now: this is how it last did
  issues: PlacedIssue[];
  workspace: WorkspaceInfo | null;
  onEdits: (edits: ConfigEdit[], done: string | null) => Promise<void>; // rejects, having said why, if they can't be made
  onProblem: (message: string) => void;
  onUndo: () => void;
  onRedo: () => void;
}) {
  const w = props.written;
  const { choices } = props;
  const box = useScrollFocus<HTMLDivElement>();

  const act: Act = async (make, done) => {
    let edits: ConfigEdit[];
    try {
      edits = make();
    } catch (problem) {
      props.onProblem((problem as Error).message);
      throw problem;
    }
    if (edits.length) await props.onEdits(edits, done?.() ?? null);
  };
  const run: Run = (make, done) => {
    act(make, done).catch(() => {});
  };

  /** The issues about a part (or what's in it). */
  const about = (...paths: string[]) => props.issues.filter((i) => paths.some((p) => i.location === p || i.location.startsWith(`${p}.`) || i.location.startsWith(`${p}[`)));
  const flag = (...paths: string[]) => {
    const found = about(...paths);
    return found.some((i) => i.severity === "error") ? " error" : found.length ? " warning" : "";
  };

  const items = props.workspace?.items ?? [];
  const robots = items.filter((i) => i.kind === "robot");
  const fields = items.filter((i) => i.kind === "field");
  const projects = items.filter((i) => i.kind === "project").map((p) => [relativePath(props.path, p.path), p.name] as const);
  const task = mapOf(w.task) ?? {};
  const taskType = (typeof task.type === "string" ? task.type : "") as TaskType;
  const builtins = choices?.controller_kinds[taskType] ?? [];
  const known = (TASK_FIELDS as Record<string, readonly string[]>)[taskType] ?? [];
  // what a key left out is: the model's own default (not what the file has now)
  const taskDefault = (key: string) => valueText(choices?.task_defaults?.[taskType]?.[key]);
  const randomize = mapOf(w.randomize) ?? {};
  const disturbances = listOf(w.disturbances);
  const controllers = listOf(w.controllers);
  const names = (controllers ?? []).map((c) => mapOf(c)?.name);

  const robotPath = choices?.robot_path ?? null;
  const robotListed = robots.some((r) => r.path === robotPath);
  const fieldWritten = typeof w.field === "string" ? w.field : null;
  const fieldListed = fields.some((f) => f.path === choices?.field_path);
  const fieldLoads = !props.issues.some((i) => i.location === "field" && i.severity === "error");
  const noise = typeof w.noise === "string" ? w.noise : "";
  const awp = awpChoice(w, choices?.defaults?.time_limit_s);
  const cap = capChoice(w);
  const placed = (key: Parameters<typeof placementProblem>[1], value: number) => {
    const problem = placementProblem(w, key, value);
    return problem ? fail(problem) : [set(`randomize.${key}`, value)];
  };

  return (
    <div className="design-panel scenario-panel" ref={box} data-testid="scenario-panel">
      {props.stale && (
        <p className="design-stale small" role="status">
          The YAML doesn't read just now, so this is how it last did. Undo, or fix the text.
        </p>
      )}
      <fieldset disabled={props.stale}>
        <section className={flag("name", "description", "robot", "field")}>
          <h3>Scenario</h3>
          <Row label="Name" title="The report and the Bench page show it">
            <Entry value={valueText(w.name)} label="Scenario name" wide onCommit={(text) => act(() => (text ? [set("name", text)] : fail("A scenario needs a name: the report shows it.")))} testid="scenario-name" />
          </Row>
          <Row label="About" title="What it's for, in a few sentences (blank: none)">
            <Paragraph value={valueText(w.description).trim()} label="Scenario description" onCommit={(text) => act(() => (text ? [set("description", text)] : cleared(w, "description", "description")))} testid="scenario-description" />
          </Row>
          <Row label="Robot" title="The robot config it drives, written from the scenario's folder">
            <select className="wide" value={robotListed ? robotPath! : ""} onChange={(e) => e.target.value && run(() => [set("robot", relativePath(props.path, e.target.value))])} aria-label="Robot" data-testid="scenario-robot">
              {!robotListed && <option value="">{typeof w.robot === "string" ? w.robot : "Pick one…"}</option>}
              {robots.map((r) => (
                <option key={r.path} value={r.path}>
                  {r.name}
                </option>
              ))}
            </select>
          </Row>
          <Row label="Motor rules" title="Check this scenario with a different motor budget">
            <select value={typeof w.rules === "string" ? w.rules : ""} onChange={(e) => run(() => (e.target.value ? [set("rules", e.target.value)] : cleared(w, "rules", "rules")))} aria-label="Motor rules" data-testid="scenario-rules">
              <option value="">Use robot settings</option>
                <option value="override">Override · 88 W total, 55 W drive</option>
                <option value="pinnacle">Pinnacle · 99 W total</option>
            </select>
          </Row>
          <Row label="Field" title="The field it drives on, written from the scenario's folder (none: an empty field)">
            <select
              className="wide"
              value={fieldWritten === null ? "" : fieldListed ? choices!.field_path! : "?"}
              onChange={(e) => {
                const value = e.target.value;
                if (value === "") run(() => cleared(w, "field", "field"));
                else if (value !== "?") run(() => [set("field", relativePath(props.path, value))]);
              }}
              aria-label="Field"
              data-testid="scenario-field"
            >
              <option value="">None: an empty field</option>
              {fieldWritten !== null && !fieldListed && <option value="?">{fieldWritten}</option>}
              {fields.map((f) => (
                <option key={f.path} value={f.path}>
                  {f.name}
                </option>
              ))}
            </select>
          </Row>
          <Problems issues={about("name", "description", "robot", "field")} />
        </section>

        <section data-testid="scenario-on-field">
          <h3>On its field</h3>
          <ScenarioField
            written={w}
            robot={choices?.robot ? robotPath : null}
            field={fieldLoads ? (choices?.field_path ?? null) : null}
            walls={fieldWritten !== null && !(fieldLoads && choices?.field_path) ? "Its field isn't one that loads here, so an empty one is drawn." : null}
            refresh={props.workspace}
            stale={props.stale}
            onEdits={(edits) => act(() => edits)}
            onUndo={props.onUndo}
            onRedo={props.onRedo}
          />
        </section>

        <section className={flag(...TRIAL)} data-testid="scenario-trial">
          <h3>Each trial</h3>
          <Row label="Start" unit="in, °" title="Where the robot starts, and where its odometry believes it starts: x and y in inches, its heading in degrees counter-clockwise (blank: 0)">
            {(["x", "y", "heading"] as const).map((key) => (
              <NumberBox
                key={key}
                label={`Start ${key} (${key === "heading" ? "degrees" : "in"})`}
                value={mapOf(w.start)?.[key]}
                placeholder="0"
                act={act}
                onSet={(v) => startEdits(w, key, v)}
                onClear={() => startEdits(w, key, null)}
                testid={`start-${key}`}
              />
            ))}
          </Row>
          <Row label="Noise" title="One noise preset for every sensor, or each sensor's own, as its config says">
            <select value={noise} onChange={(e) => run(() => (e.target.value ? [set("noise", e.target.value)] : cleared(w, "noise", "noise")))} aria-label="Sensor noise" data-testid="scenario-noise">
              <option value="">Each sensor's own</option>
              {!NOISE.includes(noise as (typeof NOISE)[number]) && noise && <option value={noise}>{noise}</option>}
              {NOISE.map((n) => (
                <option key={n} value={n}>
                  {noiseLabel(n)}
                </option>
              ))}
            </select>
          </Row>
          {(
            [
              ["battery_soc", "Battery", "", "fraction", "Its charge as the trial starts, 0 to 1"],
              ["time_limit_s", "Time limit", "s", "positive", "How long a trial may take"],
              ["settle_window_s", "Settling", "s", "nonnegative", "How long the robot is still watched after its controller says it's done"],
            ] as const
          ).map(([key, label, unit, rule, hint]) => (
            <Row key={key} label={label} unit={unit} title={`${hint} (blank: ${valueText(choices?.defaults?.[key]) || "its default"})`}>
              <NumberBox label={`${label}${unit ? ` (${unit})` : " (0 to 1)"}`} value={w[key]} rule={rule} placeholder={valueText(choices?.defaults?.[key])} act={act} onSet={(v) => [set(key, v)]} onClear={() => cleared(w, key, key)} testid={`scenario-${key}`} />
            </Row>
          ))}
          <Row label="15 s check" title="Whether each trial is watched to 15 s, as long as a match's autonomous, and what the win point goes by is noted there: how far the robot is from the walls, and what it has touched (check_awp). A shorter trial's own result stays as it was">
            <select
              className="wide"
              value={awp.choice}
              onChange={(e) => run(() => (e.target.value ? [set("check_awp", e.target.value === "true")] : cleared(w, "check_awp", "check_awp")))}
              aria-label="The check 15 s in"
              data-testid="scenario-check_awp"
            >
              <option value="">By the time limit: {awp.choice ? `on from ${AWP_S} s` : awp.on ? "on" : `off (under ${AWP_S} s)`}</option>
              <option value="true">On</option>
              <option value="false">Off</option>
            </select>
          </Row>
          <Row label="Voltage cap" title="What a motor told a voltage does past its rated speed isn't settled for every robot (assume: voltage_cap). Rated: it's held to it. None: it goes as fast as the voltage takes it. Both: every controller runs once each way, on the same seeds">
            <select className="wide" value={cap} onChange={(e) => run(() => capEdits(w, e.target.value as CapChoice))} aria-label="Voltage cap" data-testid="scenario-voltage_cap">
              <option value="">As the robot has it</option>
              <option value="none">None</option>
              <option value="rated">Rated speed</option>
              <option value="both">Both, compared</option>
              {cap === "other" && <option value="other">{valueText(mapOf(w.assume)?.voltage_cap ?? w.assume)}</option>}
            </select>
          </Row>
          <Problems issues={about(...TRIAL)} />
        </section>

        <section className={flag("robot_seeds", "run_seeds")} data-testid="scenario-seeds">
          <h3>Seeds</h3>
          <p className="muted small" data-testid="seeds-summary">
            {gridText(w) ?? "As many as each benchmark is run for, every seed a robot and a run of its own."}
          </p>
          {(
            [
              ["robot_seeds", "Robots", "The robots a grid runs, each a seed: one's sensors err the same way in all its runs. Every robot does every run"],
              ["run_seeds", "Runs", "The runs each robot of a grid does, each a seed: its start, its battery, its sensors' noise, and what else a seed varies"],
            ] as const
          ).map(([key, label, hint]) => (
            <Row key={key} label={label} title={`${hint}. Like 0-9, or 0, 1, 2 (${key}). Blank: no grid`}>
              <Entry
                value={seedsText(w[key])}
                label={`${label.slice(0, -1)} seeds`}
                placeholder="none"
                wide
                onCommit={(text) =>
                  act(
                    () => seedEdits(w, key, text),
                    () => (!text ? "A grid needs both its robots' seeds and its runs', so both are taken out." : w[key === "robot_seeds" ? "run_seeds" : "robot_seeds"] == null ? `A grid has both, so its ${key === "robot_seeds" ? "runs'" : "robots'"} seeds are 0 to start with.` : null),
                  )
                }
                testid={`scenario-${key}`}
              />
            </Row>
          ))}
          <Problems issues={about("robot_seeds", "run_seeds")} />
        </section>

        <section className={flag("task")} data-testid="scenario-task">
          <h3>Task</h3>
          <Row label="Type">
            <select
              value={taskType}
              onChange={(e) => {
                const type = e.target.value as TaskType;
                const out = misfits(w, type, choices);
                const kinds = choices?.controller_kinds[type] ?? [];
                run(
                  () => taskTypeEdits(w, type),
                  () => (out.length ? `${listed(out)} can't do a ${type} task: give ${out.length > 1 ? "each" : "it"} a kind that can (${kinds.join(", ")}), or your own.` : null),
                );
              }}
              aria-label="Task type"
              data-testid="task-type"
            >
              {!TASK_TYPES.some(([t]) => t === taskType) && <option value={taskType}>{taskType || "Pick one…"}</option>}
              {TASK_TYPES.map(([type, label]) => (
                <option key={type} value={type}>
                  {label}
                </option>
              ))}
            </select>
          </Row>
          {known.includes("x") && (
            <Row label="Target" unit="in" title="Where it goes: x and y">
              {(["x", "y"] as const).map((key) => (
                <NumberBox key={key} label={`Target ${key} (in)`} value={task[key]} act={act} onSet={(v) => [set(`task.${key}`, v)]} testid={`task-${key}`} />
              ))}
            </Row>
          )}
          {known.includes("heading") && (
            <Row label="Heading" unit="°" title={taskType === "turn_to_heading" ? "The heading it turns to, degrees counter-clockwise" : "The heading it arrives at, degrees counter-clockwise"}>
              <NumberBox label="Task heading (degrees)" value={task.heading} act={act} onSet={(v) => [set("task.heading", v)]} testid="task-heading" />
            </Row>
          )}
          {known.includes("forwards") && (
            <Row label="Forwards" title="It drives there facing the point (unticked: it backs up to it)">
              <input
                type="checkbox"
                checked={task.forwards !== false}
                onChange={(e) => run(() => (e.target.checked ? cleared(task, "forwards", "task.forwards") : [set("task.forwards", false)]))}
                aria-label="Drives forwards"
                data-testid="task-forwards"
              />
            </Row>
          )}
          {known.includes("distance_in") && (
            <Row label="Distance" unit="in" title="How far it drives straight ahead (negative: back)">
              <NumberBox label="Drive distance (in)" value={task.distance_in} act={act} onSet={(v) => [set("task.distance_in", v)]} testid="task-distance_in" />
            </Row>
          )}
          {known.includes("waypoints") && <Waypoints value={task.waypoints} written={w} act={act} run={run} />}
          {(
            [
              ["tolerance_in", "Tolerance", "in", "How close to the target counts as there"],
              ["heading_tolerance_deg", "Heading ±", "°", "How close to the heading counts as there"],
            ] as const
          )
            .filter(([key]) => known.includes(key))
            .map(([key, label, unit, hint]) => (
              <Row key={key} label={label} unit={unit} title={`${hint} (blank: ${taskDefault(key) || "its default"})`}>
                <NumberBox
                  label={`${key === "tolerance_in" ? "Tolerance" : "Heading tolerance"} (${unit === "in" ? "in" : "degrees"})`}
                  value={task[key]}
                  rule="positive"
                  placeholder={taskDefault(key)}
                  act={act}
                  onSet={(v) => [set(`task.${key}`, v)]}
                  onClear={() => cleared(task, key, `task.${key}`)}
                  testid={`task-${key}`}
                />
              </Row>
            ))}
          <Problems issues={about("task")} />
        </section>

        <section data-testid="disturbances">
          <h3>What goes wrong</h3>
          {w.disturbances !== undefined && !disturbances && <p className="muted small">Its disturbances aren't written as a list: change them in the YAML.</p>}
          {!disturbances?.length && <p className="muted small">Nothing yet: a trial runs undisturbed.</p>}
          {(disturbances ?? []).map((d, i) => (
            <DisturbanceItem key={i} index={i} value={d} choices={choices} act={act} run={run} className={`design-item${flag(`disturbances[${i}]`)}`} issues={about(`disturbances[${i}]`)} />
          ))}
          <div className="design-add">
            <span className="muted small">Add</span>
            {DISTURBANCES.map(([type, label]) => (
              <button key={type} type="button" className="small" onClick={() => run(() => [add("disturbances", newDisturbance(type, choices))])} data-testid={`add-${type}`}>
                {label}
              </button>
            ))}
          </div>
        </section>

        <section className={flag("randomize")} data-testid="randomize">
          <h3>Each seed varies</h3>
          {(["element_offset_in", "piece_offset_in"] as const).map((key) => (
            <Row key={key} label={key === "element_offset_in" ? "Elements" : "Pieces"} unit="in" title="Maximum placement error. Blank uses the field tolerance. Zero fixes the positions.">
              <NumberBox label={key === "element_offset_in" ? "Element offset (in)" : "Piece offset (in)"} value={randomize[key]} rule="nonnegative" placeholder="field" act={act} onSet={(v) => placed(key, v)} onClear={() => cleared(randomize, key, "randomize." + key)} testid={"randomize-" + key} />
            </Row>
          ))}
          <Row label="Spread" unit="in" title="Instead of the two above: each thing's place, along each axis, drawn from a bell curve this wide (field_xy_in: its standard deviation). Blank: 0">
            <NumberBox label="Placement spread (in)" value={randomize.field_xy_in} rule="nonnegative" placeholder="0" act={act} onSet={(v) => placed("field_xy_in", v)} onClear={() => cleared(randomize, "field_xy_in", "randomize.field_xy_in")} testid="randomize-field_xy_in" />
          </Row>
          <Row label="Field side" unit="in" title="Inside wall span, or a uniform range written low, high">
            <Entry
              label="Field side (in)"
              value={listOf(randomize.field_size_in)?.map(valueText).join(", ") ?? valueText(randomize.field_size_in)}
              placeholder="field"
              onCommit={(text) => act(() => {
                if (!text) return cleared(randomize, "field_size_in", "randomize.field_size_in");
                const size = Number(text);
                const value = Number.isFinite(size) ? size : typedRange(text, "The field size");
                if ((typeof value === "number" ? value : value[0]) <= 0) throw new Error("The field side must be positive.");
                return [set("randomize.field_size_in", value)];
              })}
              testid="randomize-field_size_in"
            />
          </Row>
          <Row label="Per robot" title="One field for each robot of a grid, its places and side drawn from the robot's seed (fix_field_offsets). Unticked: each run has its own">
            <input
              type="checkbox"
              checked={randomize.fix_field_offsets === true}
              onChange={(e) => run(() => (e.target.checked ? [set("randomize.fix_field_offsets", true)] : cleared(randomize, "fix_field_offsets", "randomize.fix_field_offsets")))}
              aria-label="One field for each robot"
              data-testid="randomize-fix_field_offsets"
            />
          </Row>
          <Row label="Start" unit="in" title="How far the robot really starts from where its odometry believes: a standard deviation (blank: 0)">
            <NumberBox label="Start error (in)" value={randomize.start_xy_in} rule="nonnegative" placeholder="0" act={act} onSet={(v) => [set("randomize.start_xy_in", v)]} onClear={() => cleared(randomize, "start_xy_in", "randomize.start_xy_in")} testid="randomize-start_xy_in" />
          </Row>
          <Row label="Heading" unit="°" title="How far its heading really is from what odometry believes: a standard deviation (blank: 0)">
            <NumberBox label="Start heading error (degrees)" value={randomize.start_heading_deg} rule="nonnegative" placeholder="0" act={act} onSet={(v) => [set("randomize.start_heading_deg", v)]} onClear={() => cleared(randomize, "start_heading_deg", "randomize.start_heading_deg")} testid="randomize-start_heading_deg" />
          </Row>
          <Row label="Battery" title="Its charge as each trial starts, drawn from a range: low, high, each 0 to 1 (blank: the trial's own, every time)">
            <Entry
              value={listOf(randomize.battery_soc)?.map(valueText).join(", ") ?? valueText(randomize.battery_soc)}
              label="Battery charge range (low, high)"
              placeholder="fixed"
              onCommit={(text) => act(() => (text ? [set("randomize.battery_soc", typedRange(text, "The battery's range", true))] : cleared(randomize, "battery_soc", "randomize.battery_soc")))}
              testid="randomize-battery_soc"
            />
          </Row>
          <Params written={w} choices={choices} act={act} run={run} />
          <Problems issues={about("randomize")} />
        </section>

        <section className={flag("localizers")} data-testid="localizers">
          <h3>Localizers</h3>
          <Localizers written={w} choices={choices} act={act} run={run} />
          <Problems issues={about("localizers")} />
        </section>

        <section data-testid="controllers">
          <h3>Controllers</h3>
          {w.controllers !== undefined && !controllers && <p className="muted small">Its controllers aren't written as a list: change them in the YAML.</p>}
          {!controllers?.length && <p className="muted small">None written: it runs the task's default, {builtins[0] ?? "its first built-in"}.</p>}
          {(controllers ?? []).map((c, i) => (
            <ControllerItem
              key={`${i}:${valueText(mapOf(c)?.name)}`} // a row's own state stays with its controller
              index={i}
              value={c}
              written={w}
              others={names.filter((_, j) => j !== i)}
              builtins={builtins}
              taskType={taskType}
              projects={projects}
              act={act}
              run={run}
              className={`design-item${flag(`controllers[${i}]`)}`}
              issues={about(`controllers[${i}]`)}
            />
          ))}
          <div className="design-add">
            <button type="button" className="small" onClick={() => run(() => [add("controllers", newController(w, builtins))])} data-testid="add-controller">
              Add a controller
            </button>
          </div>
          <Problems issues={props.issues.filter((i) => i.location === "controllers")} />
        </section>
      </fieldset>
    </div>
  );
}

function fail(message: string): never {
  throw new Error(message);
}

/** What the server's check says about a part, under its form. */
function Problems(props: { issues: PlacedIssue[] }) {
  if (!props.issues.length) return null;
  return (
    <ul className="design-problems small">
      {props.issues.map((issue, i) => (
        <li key={i} className={issue.severity === "error" ? "bad" : "warning-text"}>
          {issue.message}
        </li>
      ))}
    </ul>
  );
}

/** A number in a box, as written (whatever else is written there shows as it is). Blank takes
 * it out where it has a default (`onClear`; `placeholder` shows it), else says it needs one. */
function NumberBox(props: { label: string; value: unknown; rule?: NumberRule; placeholder?: string; act: Act; onSet: (value: number) => ConfigEdit[]; onClear?: () => ConfigEdit[]; testid?: string }) {
  const what = props.label.replace(/ \(.*\)$/, "");
  return (
    <Entry
      numeric
      value={valueText(props.value)}
      label={props.label}
      placeholder={props.placeholder}
      testid={props.testid}
      onCommit={(text) =>
        props.act(() => {
          if (!text) return props.onClear ? props.onClear() : fail(`${what} needs a number.`);
          return props.onSet(typedNumber(text, props.rule ?? "any", what));
        })
      }
    />
  );
}

/** A paragraph typed in a box: written when you leave it (or Ctrl+Enter), put back as it is with
 * Escape. */
function Paragraph(props: { value: string; label: string; onCommit: (text: string) => Promise<void>; testid?: string }) {
  const [draft, setDraft] = useState<string | null>(null);
  // what's typed and not taken to be written yet, as in Entry: a second commit before the box is
  // drawn again (Ctrl+Enter, then leaving it just as its write comes back) finds nothing to write
  const typed = useRef<string | null>(null);
  const type = (text: string | null) => {
    typed.current = text;
    setDraft(text);
  };
  const commit = async () => {
    const text = typed.current?.trim();
    if (text === undefined) return;
    typed.current = null;
    if (text !== props.value) {
      try {
        await props.onCommit(text);
      } catch {
        // the editor says why; the box shows the value as it is
      }
    }
    if (typed.current === null) setDraft(null); // (unless more was typed meanwhile)
  };
  return (
    <textarea
      rows={3}
      value={draft ?? props.value}
      onChange={(e) => type(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter" && (e.ctrlKey || e.metaKey)) {
          e.preventDefault();
          commit();
        } else if (e.key === "Escape" && draft !== null) {
          e.preventDefault();
          type(null);
        }
      }}
      aria-label={props.label}
      title={props.label}
      placeholder="none"
      data-testid={props.testid}
    />
  );
}

/** Text typed to add something: added with the button, or Enter; the box empties once it is. */
function AddBox(props: { label: string; placeholder: string; button: string; onAdd: (text: string) => Promise<void>; testid: string }) {
  const [text, setText] = useState("");
  const submit = () => {
    const typed = text.trim();
    if (typed) props.onAdd(typed).then(() => setText(""), () => {});
  };
  return (
    <>
      <input
        className="wide"
        value={text}
        onChange={(e) => setText(e.target.value)}
        onKeyDown={(e) => {
          if (e.key === "Enter") {
            e.preventDefault();
            submit();
          }
        }}
        aria-label={props.label}
        title={props.label}
        placeholder={props.placeholder}
        spellCheck={false}
        autoComplete="off"
        data-testid={`${props.testid}-text`}
      />
      <button type="button" className="small" onClick={submit} disabled={!text.trim()} data-testid={props.testid}>
        {props.button}
      </button>
    </>
  );
}

/** A port picked from the robot's (`ports`: its sensors' of the kind; null: its config doesn't
 * load, so it's typed), or `every` one when that's a choice. */
function PortPicker(props: { label: string; value: unknown; ports: readonly number[] | null; every?: string; act: Act; run: Run; at: string; testid: string }) {
  const { value, at } = props;
  const unset = () => (value === undefined ? [] : [remove(at)]); // every one: its default
  if (props.ports === null) {
    return (
      <Entry
        numeric
        value={valueText(value)}
        label={props.label}
        placeholder={props.every ? "every" : ""}
        onCommit={(text) =>
          props.act(() => {
            if (!text) return props.every ? unset() : fail(`${props.label} needs a port.`);
            const port = typedNumber(text, "positive", props.label);
            if (!Number.isInteger(port)) throw new Error(`${props.label}: a port is a whole number, "${text}" isn't.`);
            return [set(at, port)];
          })
        }
        testid={props.testid}
      />
    );
  }
  const written = value === undefined || value === null ? "" : valueText(value);
  const ports = props.ports.map(String);
  return (
    <select value={written} onChange={(e) => props.run(() => (e.target.value ? [set(at, Number(e.target.value))] : unset()))} aria-label={props.label} data-testid={props.testid}>
      {(props.every || !written) && <option value="">{props.every ?? "Pick one…"}</option>}
      {written && !ports.includes(written) && <option value={written}>{written} (not on the robot)</option>}
      {ports.map((port) => (
        <option key={port} value={port}>
          {port}
        </option>
      ))}
    </select>
  );
}

// --- the parts that are lists ----------------------------------------------------------------

function Waypoints(props: { value: unknown; written: Written; act: Act; run: Run }) {
  const points = props.value === undefined ? [] : pointsOf(props.value);
  if (!points) return <p className="muted small">Its waypoints aren't written as a list of [x, y] points: change them in the YAML.</p>;
  return (
    <>
      <table className="design-table" data-testid="waypoints">
        <thead>
          <tr>
            <th>Waypoint</th>
            <th>x</th>
            <th>y</th>
            <th aria-label="Remove" />
          </tr>
        </thead>
        <tbody>
          {points.map((point, i) => (
            <tr key={i}>
              <td className="muted">{i + 1}</td>
              {point.map((value, k) => (
                <td key={k}>
                  <NumberBox label={`Waypoint ${i + 1} ${"xy"[k]} (in)`} value={value} act={props.act} onSet={(v) => [set(`task.waypoints[${i}][${k}]`, v)]} />
                </td>
              ))}
              <td>
                <button type="button" className="ghost small" aria-label={`Remove waypoint ${i + 1}`} title={points.length <= 2 ? "A path needs two points" : "Take this point away"} disabled={points.length <= 2} onClick={() => props.run(() => [remove(`task.waypoints[${i}]`)])}>
                  ×
                </button>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      <div className="design-add">
        <button type="button" className="small" title="A point at the end, as far on again as the last step went" onClick={() => props.run(() => [add("task.waypoints", nextPoint(points, startOf(props.written)))])} data-testid="add-waypoint">
          Add a waypoint
        </button>
      </div>
    </>
  );
}

function DisturbanceItem(props: { index: number; value: unknown; choices: ScenarioChoices | null; act: Act; run: Run; className: string; issues: PlacedIssue[] }) {
  const { act, index } = props;
  const d = mapOf(props.value) ?? {};
  const at = (key: string) => `disturbances[${index}].${key}`;
  const type = typeof d.type === "string" ? d.type : "";
  const title = DISTURBANCE_TITLES[type] ?? (type || "A disturbance");
  const what = `${title} ${index + 1}`;
  const force = listOf(d.force_n);
  const robot = props.choices?.robot ?? null;
  return (
    <div className={props.className} data-path={`disturbances[${index}]`} data-testid={`disturbance-${index}`}>
      <div className="design-item-head">
        <strong>{title}</strong>
        <button type="button" className="ghost small" aria-label={`Remove ${what}`} title="Take it away" onClick={() => props.run(() => [remove(`disturbances[${index}]`)])} data-testid={`remove-disturbance-${index}`}>
          ×
        </button>
      </div>
      <Row label="Type" title="Another type keeps when it happens (and how long it lasts, where it lasts), and starts with that type's own numbers">
        <select className="wide" value={type} onChange={(e) => props.run(() => disturbanceTypeEdits(index, d, e.target.value as DisturbanceType, props.choices))} aria-label={`${what} type`} data-testid={`disturbance-${index}-type`}>
          {!(type in DISTURBANCE_TITLES) && <option value={type}>{type || "Pick one…"}</option>}
          {Object.entries(DISTURBANCE_TITLES).map(([value, name]) => (
            <option key={value} value={value}>
              {name}
            </option>
          ))}
        </select>
      </Row>
      <Row label="At" unit="s" title="When it happens, in seconds from the trial's start">
        <NumberBox label={`${what} at (s)`} value={d.at_s} rule="nonnegative" act={act} onSet={(v) => [set(at("at_s"), v)]} testid={`disturbance-${index}-at_s`} />
      </Row>
      {(type === "push" || type === "tracking_wheel_liftoff") && (
        <Row label="For" unit="s" title="How long it lasts">
          <NumberBox label={`${what} for (s)`} value={d.duration_s} rule="positive" act={act} onSet={(v) => [set(at("duration_s"), v)]} testid={`disturbance-${index}-duration_s`} />
        </Row>
      )}
      {type === "push" && (
        <Row label="Force" unit="N" title="The force on the robot in the field's frame, newtons: x and y">
          {[0, 1].map((k) => (
            <NumberBox
              key={k}
              label={`${what} force ${"xy"[k]} (N)`}
              value={force?.[k]}
              act={act}
              onSet={(v) => (force?.length === 2 ? [set(`${at("force_n")}[${k}]`, v)] : [set(at("force_n"), k ? [numberOf(force?.[0]) ?? 0, v] : [v, numberOf(force?.[1]) ?? 0])])}
              testid={`disturbance-${index}-force-${"xy"[k]}`}
            />
          ))}
        </Row>
      )}
      {type === "imu_bias_step" && (
        <>
          <Row label="Bias" unit="°/s" title="How far the gyro's bias jumps, degrees a second">
            <NumberBox label={`${what} bias (degrees a second)`} value={d.deg_per_s} act={act} onSet={(v) => [set(at("deg_per_s"), v)]} testid={`disturbance-${index}-deg_per_s`} />
          </Row>
          <Row label="IMU" title="The IMU it happens to, by its port (or every one)">
            <PortPicker label={`${what} IMU port`} value={d.port} ports={robot?.imu_ports ?? null} every="Every IMU" act={act} run={props.run} at={at("port")} testid={`disturbance-${index}-port`} />
          </Row>
        </>
      )}
      {type === "tracking_wheel_liftoff" && (
        <Row label="Wheel" title="The tracking wheel's rotation sensor, by its port">
          <PortPicker label={`${what} rotation sensor port`} value={d.port} ports={robot?.rotation_ports ?? null} act={act} run={props.run} at={at("port")} testid={`disturbance-${index}-port`} />
        </Row>
      )}
      <Problems issues={props.issues} />
    </div>
  );
}

/** The parameters each seed varies: any number a robot's `overrides` set, over a range. */
function Params(props: { written: Written; choices: ScenarioChoices | null; act: Act; run: Run }) {
  const { act, run, choices } = props;
  const params = paramsOf(props.written);
  const keys = Object.keys(choices?.params ?? {});
  const groups = [...new Set(keys.map(groupOf))].map((group) => [group, keys.filter((k) => groupOf(k) === group)] as const);
  const options = (keep: string | null) =>
    groups.map(([group, members]) => {
      const free = members.filter((k) => k === keep || !(k in params));
      return free.length ? (
        <optgroup key={group} label={group}>
          {free.map((k) => (
            <option key={k} value={k}>
              {k}
              {typeof choices?.params[k] === "number" ? ` (${shown(choices.params[k])})` : ""}
            </option>
          ))}
        </optgroup>
      ) : null;
    });
  return (
    <>
      <h4>Parameters</h4>
      {Object.keys(params).length > 0 && (
        <table className="design-table params" data-testid="params">
          <colgroup>
            <col />
            <col className="num" />
            <col className="num" />
            <col className="remove" />
          </colgroup>
          <thead>
            <tr>
              <th>Parameter</th>
              <th title="The lowest value a seed draws">Low</th>
              <th title="The highest">High</th>
              <th aria-label="Remove" />
            </tr>
          </thead>
          <tbody>
            {Object.entries(params).map(([key, range], n) => {
              const pair = listOf(range);
              const bound = (k: number) => (v: number) => {
                const other = numberOf(pair?.[1 - k]);
                if (other !== null && (k ? v < other : v > other)) throw new Error(`${key}'s range is low, then high: ${k ? "high" : "low"} can't be ${k ? "under" : "over"} ${shown(other)}.`);
                return pair?.length === 2 ? [set(place("randomize", "params", key, k), v)] : [set(place("randomize", "params", key), k ? [other ?? v, v] : [v, other ?? v])];
              };
              return (
                <tr key={key} data-testid={`param-${key}`}>
                  <td>
                    <select value={key} onChange={(e) => run(() => [rename(place("randomize", "params", key), e.target.value)])} aria-label={`Parameter ${n + 1}`}>
                      {!keys.includes(key) && <option value={key}>{key}</option>}
                      {options(key)}
                    </select>
                  </td>
                  {[0, 1].map((k) => (
                    <td key={k}>
                      <NumberBox label={`${key} ${k ? "high" : "low"}`} value={pair?.[k]} act={act} onSet={bound(k)} testid={`param-${key}-${k ? "high" : "low"}`} />
                    </td>
                  ))}
                  <td>
                    <button type="button" className="ghost small" aria-label={`Stop varying ${key}`} title="Stop varying it" onClick={() => run(() => removeParamEdits(props.written, key))}>
                      ×
                    </button>
                  </td>
                </tr>
              );
            })}
          </tbody>
        </table>
      )}
      <div className="design-add">
        <select value="" onChange={(e) => e.target.value && run(() => addParamEdits(props.written, e.target.value, choices))} aria-label="Vary a parameter" data-testid="add-param" disabled={!keys.length}>
          <option value="">Vary a parameter…</option>
          {options(null)}
        </select>
      </div>
    </>
  );
}

function groupOf(key: string): string {
  return key.slice(0, key.lastIndexOf("."));
}

function Localizers(props: { written: Written; choices: ScenarioChoices | null; act: Act; run: Run }) {
  const { names, written: there } = localizersOf(props.written);
  const baselines = props.choices?.robot?.localizers ?? null;
  return (
    <>
      <ul className="design-list" data-testid="localizer-list">
        {names.map((name, i) => (
          <li key={i} data-testid={`localizer-${i}`}>
            <span>
              {valueText(name)}
              {name === "all" && <span className="muted">: every one the robot has{there ? "" : " (the default)"}</span>}
            </span>
            <button
              type="button"
              className="ghost small"
              aria-label={`Remove localizer ${valueText(name)}`}
              title={!there ? "The default: add others to compare instead" : names.length === 1 ? "Take it away: the default, all, is left" : "Take it away"}
              disabled={!there}
              onClick={() => props.run(() => removeLocalizerEdits(props.written, i))}
              data-testid={`remove-localizer-${i}`}
            >
              ×
            </button>
          </li>
        ))}
      </ul>
      <div className="design-add">
        <select value="" onChange={(e) => e.target.value && props.run(() => addLocalizerEdits(props.written, e.target.value))} aria-label="Add one of the robot's localizers" data-testid="add-localizer">
          <option value="">Add the robot's…</option>
          {!names.includes("all") && <option value="all">all: every one it has</option>}
          {(baselines ?? []).filter((name) => !names.includes(name)).map((name) => (
            <option key={name} value={name}>
              {name}
            </option>
          ))}
        </select>
      </div>
      <div className="design-add">
        <AddBox
          label="A localizer of your own: file.py:factory"
          placeholder="my_algos.py:make_ekf"
          button="Add"
          onAdd={(text) => props.act(() => (factoryProblem(text) ? fail(factoryProblem(text)!) : addLocalizerEdits(props.written, text)))}
          testid="add-localizer-file"
        />
      </div>
      {baselines === null && <p className="muted small">The robot's config doesn't load, so which localizers it has isn't known.</p>}
    </>
  );
}

function ControllerItem(props: {
  index: number;
  value: unknown;
  written: Written;
  others: unknown[];
  builtins: readonly string[];
  taskType: TaskType;
  projects: readonly (readonly [string, string])[];
  act: Act;
  run: Run;
  className: string;
  issues: PlacedIssue[];
}) {
  const { act, run, index: i, builtins } = props;
  const c = mapOf(props.value) ?? {};
  const name = valueText(c.name);
  const what = name || `Controller ${i + 1}`;
  const at = (key: string) => `controllers[${i}].${key}`;
  const choice = kindChoice(c.kind, builtins);
  const [factory, setFactory] = useState(false); // "your own" picked, its file.py:factory not yet typed
  const shownChoice = factory ? "factory" : choice;
  const project = typeof c.project === "string" ? c.project.replace(/\/+$/, "") : "";
  const projectListed = props.projects.some(([path]) => path === project);
  const options = mapOf(c.options);
  const keys = Object.keys(options ?? {});
  return (
    <div className={props.className} data-path={`controllers[${i}]`} data-testid={`controller-${i}`}>
      <div className="design-item-head">
        <Entry
          value={name}
          label={`Controller ${i + 1} name`}
          className="name wide"
          onCommit={(text) => act(() => (controllerNameProblem(text, props.others) ? fail(controllerNameProblem(text, props.others)!) : [set(at("name"), text)]))}
          testid={`controller-${i}-name`}
        />
        <button type="button" className="ghost small" aria-label={`Remove controller ${what}`} title="Take it away" onClick={() => run(() => removeControllerEdits(props.written, i))} data-testid={`remove-controller-${i}`}>
          ×
        </button>
      </div>
      <Row label="Kind" title="One of the task's built-in controllers, a PROS project's code (its autonomous), or one of your own in Python">
        <select
          className="wide"
          value={shownChoice}
          onChange={(e) => {
            const picked = e.target.value;
            setFactory(picked === "factory");
            if (picked !== "factory" && picked !== "other") run(() => kindEdits(i, c, picked, props.projects.map(([path]) => path)));
          }}
          aria-label={`${what} kind`}
          data-testid={`controller-${i}-kind`}
        >
          <option value="">The task's default{builtins.length ? ` (${builtins[0]})` : ""}</option>
          {builtins.map((kind) => (
            <option key={kind} value={kind}>
              {kind}
            </option>
          ))}
          <option value="pros">pros: a PROS project</option>
          <option value="factory">Your own: file.py:factory</option>
          {choice === "other" && <option value="other">{valueText(c.kind)}: not one a {props.taskType} task has</option>}
        </select>
      </Row>
      {shownChoice === "factory" && (
        <Row label="Factory" title="A Python file (from the scenario's folder) and the function in it that makes the controller: my_algos.py:make_follower">
          <Entry
            value={choice === "factory" ? valueText(c.kind) : ""}
            label={`${what} factory (file.py:factory)`}
            placeholder="my_algos.py:make_follower"
            wide
            onCommit={(text) => act(() => (factoryProblem(text) ? fail(factoryProblem(text)!) : kindEdits(i, c, "factory", [], text))).then(() => setFactory(false))}
            testid={`controller-${i}-factory`}
          />
        </Row>
      )}
      {choice === "pros" && (
        <Row label="Project" title="The PROS project whose autonomous drives the task, written from the scenario's folder">
          <select className="wide" value={projectListed ? project : ""} onChange={(e) => e.target.value && run(() => [set(at("project"), e.target.value)])} aria-label={`${what} PROS project`} data-testid={`controller-${i}-project`}>
            {!projectListed && <option value="">{project || (props.projects.length ? "Pick its project…" : "No PROS project in this folder")}</option>}
            {props.projects.map(([path, projectName]) => (
              <option key={path} value={path}>
                {projectName}
              </option>
            ))}
          </select>
        </Row>
      )}
      {c.options !== undefined && !options && <p className="muted small">Its options aren't written as a mapping: change them in the YAML.</p>}
      {keys.length > 0 && (
        <table className="design-table" data-testid={`controller-${i}-options`}>
          <thead>
            <tr>
              <th>Option</th>
              <th>Value</th>
              <th aria-label="Remove" />
            </tr>
          </thead>
          <tbody>
            {Object.entries(options!).flatMap(([key, value]) => {
              const scalar = isScalar(value);
              const parts = !scalar && (
                <tr key={`${key}: parts`}>
                  <td colSpan={3}>
                    <Parts value={value} at={["controllers", i, "options", key]} what={`${what} option ${key}`} act={act} run={run} testid={`controller-${i}-option-${key}`} />
                  </td>
                </tr>
              );
              const row = (
                <tr key={key} data-testid={`controller-${i}-option-${key}`}>
                  <td>
                    <Entry
                      value={key}
                      label={`${what} option ${key}: its name`}
                      className="option-name"
                      onCommit={(text) => act(() => (optionNameProblem(text, keys.filter((k) => k !== key)) ? fail(optionNameProblem(text, keys.filter((k) => k !== key))!) : [rename(place("controllers", i, "options", key), text)]))}
                    />
                  </td>
                  <td>
                    {scalar ? (
                      <Entry value={valueText(value)} label={`${what} option ${key}`} wide onCommit={(text) => act(() => [set(place("controllers", i, "options", key), optionValue(text))])} testid={`controller-${i}-option-${key}-value`} />
                    ) : (
                      <span className="muted">{sizeText(value)}</span>
                    )}
                  </td>
                  <td>
                    <button type="button" className="ghost small" aria-label={`Remove option ${key} of ${what}`} title="Take it away" onClick={() => run(() => removeOptionEdits(i, c, key))} data-testid={`remove-controller-${i}-option-${key}`}>
                      ×
                    </button>
                  </td>
                </tr>
              );
              return parts ? [row, parts] : [row];
            })}
          </tbody>
        </table>
      )}
      <AddNamed
        name={`${what}: a new option's name`}
        value={`${what}: the new option's value`}
        noun="option"
        button="Add an option"
        problem={(key) => optionNameProblem(key, keys)}
        at={["controllers", i, "options"]}
        act={act}
        testid={`controller-${i}-new-option`}
        buttonTestid={`controller-${i}-add-option`}
      />
      <Problems issues={props.issues} />
    </div>
  );
}

const isScalar = (value: unknown) => value === null || typeof value !== "object";

/** A list or a mapping, by how much is in it: its parts are below. */
function sizeText(value: unknown): string {
  const list = listOf(value);
  const count = list ? list.length : Object.keys(mapOf(value) ?? {}).length;
  return list ? `a list of ${count}` : `${count} named value${count === 1 ? "" : "s"}`;
}

/** The parts of an option that's a list or a mapping (`at`: where it's written), each a box of
 * its own, or a list of its own parts again: changed, taken away and added where they're
 * written, a mapping's renamed. */
function Parts(props: { value: unknown; at: (string | number)[]; what: string; act: Act; run: Run; testid: string }) {
  const { at, act, run, what, testid } = props;
  const list = listOf(props.value);
  const entries: [string | number, unknown][] = list ? list.map((v, k) => [k, v]) : Object.entries(mapOf(props.value) ?? {});
  const names = list ? [] : entries.map(([key]) => String(key));
  return (
    <ul className="option-parts" aria-label={what}>
      {entries.map(([key, value]) => {
        const where = place(...at, key);
        const part = typeof key === "number" ? `${what} item ${key + 1}` : `${what} ${key}`;
        const id = `${testid}-${key}`;
        return (
          <li key={key}>
            <div className="option-part">
              {typeof key === "number" ? (
                <span className="muted option-place">{key + 1}</span>
              ) : (
                <Entry
                  value={key}
                  label={`${part}: its name`}
                  className="option-name"
                  onCommit={(text) =>
                    act(() => {
                      const problem = keyProblem(text, names.filter((name) => name !== key));
                      return problem ? fail(problem) : [rename(where, text)];
                    })
                  }
                  testid={`${id}-name`}
                />
              )}
              {isScalar(value) ? (
                <Entry value={valueText(value)} label={part} className="option-value" onCommit={(text) => act(() => [set(where, optionValue(text))])} testid={`${id}-value`} />
              ) : (
                <span className="muted option-value">{sizeText(value)}</span>
              )}
              <button type="button" className="ghost small" aria-label={`Remove ${part}`} title="Take it away" onClick={() => run(() => [remove(where)])} data-testid={`remove-${id}`}>
                ×
              </button>
            </div>
            {!isScalar(value) && <Parts value={value} at={[...at, key]} what={part} act={act} run={run} testid={id} />}
          </li>
        );
      })}
      <li>
        {list ? (
          <button type="button" className="small" title={list.length ? "Another at the end, the same as the last, to change" : "Its first, 0 to start with"} aria-label={`Add an item to ${what}`} onClick={() => run(() => [add(place(...at), nextItem(list))])} data-testid={`${testid}-add`}>
            Add an item
          </button>
        ) : (
          <AddNamed name={`${what}: a new value's name`} value={`${what}: the new value`} noun="name" button="Add" problem={(key) => keyProblem(key, names)} at={at} act={act} testid={`${testid}-new`} buttonTestid={`${testid}-add`} />
        )}
      </li>
    </ul>
  );
}

/** A new option (or a value of one that's a mapping): its name and value typed, added with the
 * button (or Enter). */
function AddNamed(props: {
  name: string; // each box's label
  value: string;
  noun: string; // what the name's box shows, empty
  button: string;
  problem: (name: string) => string | null;
  at: (string | number)[]; // the mapping it goes in
  act: Act;
  testid: string;
  buttonTestid: string;
}) {
  const [name, setName] = useState("");
  const [value, setValue] = useState("");
  const submit = () => {
    const key = name.trim();
    if (!key) return;
    props
      .act(() => {
        const problem = props.problem(key);
        if (problem) throw new Error(problem);
        return [set(place(...props.at, key), optionValue(value))];
      })
      .then(
        () => {
          setName("");
          setValue("");
        },
        () => {},
      );
  };
  const enter = (e: KeyboardEvent) => {
    if (e.key === "Enter") {
      e.preventDefault();
      submit();
    }
  };
  return (
    <div className="design-add">
      <input className="option-name" value={name} onChange={(e) => setName(e.target.value)} onKeyDown={enter} aria-label={props.name} title={`The new ${props.noun === "option" ? "option's name" : "value's name"}`} placeholder={props.noun} spellCheck={false} autoComplete="off" data-testid={props.testid} />
      <input value={value} onChange={(e) => setValue(e.target.value)} onKeyDown={enter} aria-label={props.value} title="Its value: a number, true or false, or a word" placeholder="value" spellCheck={false} autoComplete="off" data-testid={`${props.testid}-value`} />
      <button type="button" className="small" onClick={submit} disabled={!name.trim()} data-testid={props.buttonTestid}>
        {props.button}
      </button>
    </div>
  );
}
