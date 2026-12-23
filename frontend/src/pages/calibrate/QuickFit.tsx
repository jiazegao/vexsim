import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api } from "../../api";
import { calibrationCharts, fitList, parameterGroups, parameterValue, uncertainty, workersOf } from "../../calibration";
import { FileLink } from "../../components/FileLink";
import { JobStatus, ProblemBox, ResultList } from "../../components/JobPanel";
import { LineChart } from "../../components/LineChart";
import { isActive, latest, useJob } from "../../jobs";
import { fixed } from "../../pose";
import type { CalibrationResult, FitParameter, FittedDrive, ResultAbout, RoutinePlan, RunProblem, RunRecord, WorkspaceInfo, WorkspaceItem } from "../../protocol";
import { when } from "../../recording";
import { runFileLabel } from "../../runfiles";
import { CardImport } from "./CardImport";
import { DriveToRoute } from "./DriveToRoute";
import { RunLogPicker } from "../../components/RunLogPicker";
import { WorkersField } from "./WorkersField";

/** The quick fit, from one run (`vexsim calibration-routine` and `vexsim calibrate ROBOT LOG`):
 * put the routine in a PROS project for the real robot to drive on open floor and log; then fit
 * the simulator's wheel parameters to the log. */
export function QuickFit(props: {
  workspace: WorkspaceInfo | null;
  robot: string;
  onRobot: (path: string) => void;
  log: string;
  onLog: (path: string) => void;
  project: string;
  onProject: (path: string) => void;
  onApply: (robot: string, values: Record<string, number>) => Promise<void>;
  onRescan: () => void;
  runs: RunRecord[]; // the recorded runs, as the app lists them
  onDriveToRoute: (route: string, values: Record<string, number>) => void; // the fitted drive model, into a route
}) {
  const items = props.workspace?.items ?? [];
  const robots = useMemo(() => items.filter((i) => i.kind === "robot" && !i.problem), [items]);
  const projects = useMemo(() => items.filter((i) => i.kind === "project"), [items]);
  const logs = useMemo(() => items.filter((i) => i.kind === "robotlog"), [items]);
  const robot = props.robot || robots[0]?.path || "";
  const project = props.project || projects.find((p) => p.name === "calibration")?.path || projects[0]?.path || "";
  const log = props.log || logs[0]?.path || "";
  const { onRobot, onLog, onProject } = props;
  useEffect(() => {
    // what's picked by default, marked in the sidebar too
    if (robot && !props.robot) onRobot(robot);
    if (log && !props.log) onLog(log);
    if (project && !props.project) onProject(project);
  }, [robot, log, project, props.robot, props.log, props.project, onRobot, onLog, onProject]);

  const [plan, setPlan] = useState<RoutinePlan | null>(null);
  const [planProblem, setPlanProblem] = useState<RunProblem | null>(null);
  const [wrote, setWrote] = useState<string | null>(null);
  const [parameters, setParameters] = useState<FitParameter[]>([]);
  // the parameters not to fit: kept as the robot's list loads, so a box unticked meanwhile stays so
  const [skipped, setSkipped] = useState<string[]>([]);
  const [others, setOthers] = useState<FitParameter[]>([]); // every other one it can fit
  const [added, setAdded] = useState<string[]>([]); // those of them listed, to fit too (unless unticked)
  const fitting = fitList(parameters, skipped, added);
  const count = fitting?.length ?? parameters.length;
  const groups = useMemo(() => parameterGroups(others.filter((p) => !added.includes(p.name))), [others, added]);
  const [compareOnly, setCompareOnly] = useState(false);
  const [iterations, setIterations] = useState("12");
  const [workers, setWorkers] = useState(""); // "": vexsim's own number
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const [saved, setSaved] = useState<ResultAbout[]>([]);
  const [shown, setShown] = useState<CalibrationResult | null>(null);

  const loadSaved = useCallback(() => {
    api
      .results("calibrations")
      .then(setSaved)
      .catch(() => {});
  }, []);
  const open = useCallback(async (id: string) => {
    try {
      setShown(await api.result<CalibrationResult>("calibrations", id));
    } catch (error) {
      setProblem({ error: `Couldn't open that calibration: ${(error as Error).message}`, issues: [] });
    }
  }, []);
  const job = useJob((ended) => {
    loadSaved();
    if (ended.state === "succeeded" && typeof ended.result?.id === "string") open(ended.result.id);
  });
  const { follow } = job;
  useEffect(() => {
    loadSaved();
    api
      .jobs()
      .then((jobs) => {
        const running = latest(jobs, "calibrate", true);
        if (running) follow(running.id);
      })
      .catch(() => {});
  }, [loadSaved, follow]);

  const planAsked = useRef(0);
  const loadPlan = useCallback(async (write: boolean) => {
    const mine = ++planAsked.current;
    if (!robot || !project) return;
    const found = await api.routine(robot, project, write).catch((error: Error) => ({ problem: { error: error.message, issues: [] } }));
    if (mine !== planAsked.current) return; // (another robot or project picked meanwhile: its routine, not this one's)
    if ("problem" in found) {
      setPlan(null);
      setPlanProblem(found.problem);
    } else {
      setPlan(found.ok);
      setPlanProblem(null);
      if (write) setWrote(`Added to ${found.ok.project}.`);
    }
  }, [robot, project]);
  useEffect(() => {
    setWrote(null);
    loadPlan(false);
  }, [loadPlan]);

  useEffect(() => {
    if (!robot) return;
    let current = true;
    api
      .calibrationSetup(robot)
      .then((found) => {
        if (!current || "problem" in found) return;
        setParameters(found.ok.parameters);
        setOthers(found.ok.others);
        setAdded((now) => now.filter((name) => found.ok.others.some((p) => p.name === name))); // (another robot's may not have them)
      })
      .catch(() => {});
    return () => {
      current = false;
    };
  }, [robot]);

  const running = isActive(job.job?.state);
  const maxIterations = Math.floor(Number(iterations));
  const run = async () => {
    setShown(null);
    setProblem(
      await job.start({
        kind: "calibrate",
        robot,
        log,
        fit: fitting,
        compare_only: compareOnly,
        max_iterations: maxIterations >= 1 && maxIterations <= 100 ? maxIterations : 12,
        workers: workersOf(workers),
      }),
    );
  };
  const changes = plan?.files.filter((f) => f.state !== "same") ?? [];

  return (
    <div className="page-split" data-testid="quick-fit">
        <div className="page-main">
          <p className="muted">
            A quicker fit than a session's, from one run of a short drive routine on open floor: it fits the wheels' grip and rolling, and any other
            parameter you add. Same as{" "}
            <code>vexsim calibration-routine</code> and <code>vexsim calibrate ROBOT LOG</code>; results are kept in <code>.vexsim/calibrations/</code>.
          </p>
          <section className="card" data-testid="routine">
            <h2>1. Log the routine on the robot</h2>
            <div className="form-row">
              <label className="field wide">
                <span>Robot</span>
                <select value={robot} onChange={(e) => props.onRobot(e.target.value)} data-testid="calibrate-robot">
                  {robots.length === 0 && <option value="">No robot configs in this workspace</option>}
                  {robots.map((r) => (
                    <option key={r.path} value={r.path}>
                      {r.name} ({r.path})
                    </option>
                  ))}
                </select>
              </label>
              <label className="field wide">
                <span>Its PROS project</span>
                <select value={project} onChange={(e) => props.onProject(e.target.value)} data-testid="calibrate-project">
                  {projects.length === 0 && <option value="">No PROS projects in this workspace</option>}
                  {projects.map((p) => (
                    <option key={p.path} value={p.path}>
                      {p.name} ({p.path})
                    </option>
                  ))}
                </select>
              </label>
            </div>
            <ProblemBox problem={planProblem} />
            {plan && (
              <>
                <p>
                  The routine drives {plan.steps.length} maneuvers in {plan.seconds} s (plus the IMU's calibration) and needs about 3 × 3 m of
                  open floor. Adding it to the project writes:
                </p>
                <ul className="files" data-testid="routine-files">
                  {plan.files.map((f) => (
                    <li key={f.path}>
                      <code>{f.path}</code>{" "}
                      <span className={`badge${f.state === "different" ? " warning" : ""}`}>
                        {f.state === "new" ? "new" : f.state === "same" ? "already there" : "replaces what's there"}
                      </span>
                    </li>
                  ))}
                </ul>
                <details>
                  <summary>The maneuvers</summary>
                  <table className="data compact">
                    <thead>
                      <tr>
                        <th>Maneuver</th>
                        <th className="num">From (s)</th>
                        <th className="num">For (s)</th>
                      </tr>
                    </thead>
                    <tbody>
                      {plan.steps.map((step, i) => (
                        <tr key={i}>
                          <td>{step.name}</td>
                          <td className="num">{fixed(step.start_s, 1)}</td>
                          <td className="num">{fixed(step.seconds, 1)}</td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </details>
                <div className="form-row">
                  <button type="button" disabled={changes.length === 0} onClick={() => loadPlan(true)} data-testid="write-routine">
                    {changes.length === 0 ? "The routine is in the project" : `Add the routine to ${plan.project}`}
                  </button>
                  {wrote && <span className="muted small">{wrote}</span>}
                </div>
                <ol className="steps muted">
                  <li>
                    Call <code>vexsim_calibration::run();</code> from <code>autonomous()</code> (include <code>vexsim_calibration.hpp</code>), build
                    and upload the project, and run autonomous with the robot on open floor.
                  </li>
                  <li>
                    Its log is on the SD card as <code>/usd/vexsim_0001_calibration.csv</code>, numbered up from there, a run each: bring it in below
                    with <i>Import from the card</i>. Without a card, save the terminal's output to a <code>.txt</code> file here (the log is printed
                    there). Then fit it below.
                  </li>
                </ol>
              </>
            )}
          </section>
          <section className="card" data-testid="fit">
            <h2>2. Fit the simulator to the log</h2>
            <div className="form-row">
              <label className="field wide">
                <span>Robot log</span>
                <select value={log} onChange={(e) => props.onLog(e.target.value)} data-testid="calibrate-log">
                  {logs.length === 0 && <option value="">No robot logs in this workspace yet</option>}
                  {log && !logs.some((l) => l.path === log) && <option value={log}>{runFileLabel(log)}</option>}
                  {logs.map((l) => (
                    <option key={l.path} value={l.path}>
                      {l.name} ({l.path})
                    </option>
                  ))}
                </select>
              </label>
              <label className="field narrow-ish">
                <span>Iterations, at most</span>
                <input type="number" min={1} max={100} value={iterations} onChange={(e) => setIterations(e.target.value)} disabled={compareOnly} />
              </label>
              <WorkersField value={workers} onChange={setWorkers} testid="calibrate-workers" />
            </div>
            <CardImport
              folder="calibration/quick"
              testid="fit-card"
              onImported={(paths) => {
                if (paths[0]) props.onLog(paths[0]);
                props.onRescan();
              }}
            />
            <RunLogPicker runs={props.runs} onPick={props.onLog} />
            <fieldset className="choices" disabled={compareOnly}>
              <legend>Parameters to fit (values now)</legend>
              {[...parameters, ...others.filter((o) => added.includes(o.name))].map((p) => (
                <label key={p.name} data-testid={added.includes(p.name) ? "fit-added" : undefined}>
                  <input type="checkbox" checked={!skipped.includes(p.name)} onChange={() => setSkipped(skipped.includes(p.name) ? skipped.filter((n) => n !== p.name) : [...skipped, p.name])} />{" "}
                  <code>{p.name}</code> <span className="muted small">{parameterValue(p)}</span>
                </label>
              ))}
            </fieldset>
            <div className="form-row">
              {/* (a div, not a label: a label's name would take in every option's) */}
              <div className="field wide" title="Any of the simulator's physics parameters, as vexsim calibrate --fit names them: it's fitted with those above">
                <span id="fit-other-name">Fit another parameter too</span>
                <select
                  aria-labelledby="fit-other-name"
                  value=""
                  disabled={compareOnly || groups.length === 0}
                  onChange={(e) => e.target.value && setAdded([...added, e.target.value])}
                  data-testid="fit-other"
                >
                  <option value="">Pick one to add…</option>
                  {groups.map(([group, list]) => (
                    <optgroup key={group} label={group}>
                      {list.map((p) => (
                        <option key={p.name} value={p.name}>
                          {p.name} ({parameterValue(p)})
                        </option>
                      ))}
                    </optgroup>
                  ))}
                </select>
              </div>
            </div>
            <div className="form-row">
              <label className="check" title="Replay the log with the robot as configured, and fit nothing">
                <input type="checkbox" checked={compareOnly} onChange={(e) => setCompareOnly(e.target.checked)} /> Only compare (fit nothing)
              </label>
              <span className="spacer" />
              {running ? (
                <button type="button" onClick={job.cancel}>
                  Cancel
                </button>
              ) : (
                <button type="button" className="primary" disabled={!robot || !log || (!compareOnly && count === 0)} onClick={run} data-testid="calibrate-run">
                  {compareOnly ? "Compare" : "Fit"}
                </button>
              )}
            </div>
            <ProblemBox problem={problem} />
            {job.job && job.job.state !== "succeeded" && <JobStatus job={job.job} onCancel={job.cancel} />}
          </section>
          {shown && <CalibrationView result={shown} onApply={props.onApply} routes={items.filter((i) => i.kind === "route")} onDriveToRoute={props.onDriveToRoute} />}
        </div>
        <aside className="page-side card">
          <h2>Calibrations</h2>
          <ResultList
            results={saved}
            shown={shown?.about.id ?? null}
            onOpen={(about) => open(about.id)}
            onDelete={async (about) => {
              await api.deleteResult("calibrations", about.id).catch(() => {});
              if (shown?.about.id === about.id) setShown(null);
              loadSaved();
            }}
            empty="Fits you run are kept here."
          />
        </aside>
    </div>
  );
}

function CalibrationView(props: {
  result: CalibrationResult;
  onApply: (robot: string, values: Record<string, number>) => Promise<void>;
  routes: WorkspaceItem[]; // the workspace's, for the fitted drive model to go in
  onDriveToRoute: (route: string, values: Record<string, number>) => void;
}) {
  const { result } = props;
  const charts = useMemo(() => calibrationCharts(result), [result]);
  const [applying, setApplying] = useState(false);
  const facts = result.log_facts;
  const file = (name: string) => api.resultFileUrl("calibrations", result.about.id, name);
  const count = Object.keys(result.overrides).length;
  return (
    <section className="card" data-testid="calibration-result">
      <header className="result-head">
        <h2>{result.about.title}</h2>
        <span className="muted small">
          {when(result.about.created)} · {result.about.summary}
        </span>
        <span className="spacer" />
        {result.files.map((name) => (
          <FileLink key={name} className="button" href={file(name)} name={name}>
            {name}
          </FileLink>
        ))}
      </header>
      <p className="muted small">
        {result.log}: {facts.rows} rows ({fixed(facts.seconds, 1)} s): {facts.found}
        {facts.skipped_lines > 0 && `; ${facts.skipped_lines} malformed lines skipped`}
        {facts.ignored_motors.length > 0 && `; motors ${facts.ignored_motors.join(", ")} aren't in the drivetrain, so they're left out`}.
      </p>
      {(result.parameters.length > 0 || result.direct.length > 0) && (
        <table className="data" data-testid="fitted">
          <thead>
            <tr>
              <th>Parameter</th>
              <th className="num">Before</th>
              <th className="num">Fitted</th>
              <th>How sure</th>
            </tr>
          </thead>
          <tbody>
            {result.parameters.map((p) => (
              <tr key={p.name}>
                <td>
                  <code>{p.name}</code>
                </td>
                <td className="num">{+p.before.toPrecision(4)}</td>
                <td className="num">
                  <b>{+p.after.toPrecision(4)}</b>
                </td>
                <td className={p.uncertainty < 0.5 ? undefined : "muted"}>{uncertainty(p.uncertainty)}</td>
              </tr>
            ))}
            {result.direct.map((p) => (
              <tr key={p.name}>
                <td>
                  <code>{p.name}</code>
                </td>
                <td className="num">{p.before === null ? "—" : +p.before.toPrecision(4)}</td>
                <td className="num">
                  <b>{+p.after.toPrecision(4)}</b>
                </td>
                <td className="muted">from the battery's voltage against its current</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      <table className="data" data-testid="rms">
        <thead>
          <tr>
            <th>Simulated against logged (RMS difference)</th>
            {!result.compare_only && <th className="num">Before</th>}
            <th className="num">{result.compare_only ? "Now" : "After"}</th>
          </tr>
        </thead>
        <tbody>
          {result.rms.map((r) => (
            <tr key={r.group}>
              <td>
                {r.group} <span className="muted small">({r.unit})</span>
              </td>
              {!result.compare_only && <td className="num">{r.before === null ? "—" : +r.before.toPrecision(3)}</td>}
              <td className="num">{+r.after.toPrecision(3)}</td>
            </tr>
          ))}
        </tbody>
      </table>
      {count > 0 && (
        <div className="form-row">
          <button
            type="button"
            className="primary"
            disabled={applying}
            onClick={async () => {
              setApplying(true);
              try {
                await props.onApply(result.robot, result.overrides);
              } finally {
                setApplying(false);
              }
            }}
            data-testid="apply-overrides"
          >
            Add the fitted values to {result.robot.split("/").at(-1)}
          </button>
          <span className="muted small">Opens the robot's config with them under overrides, to look over and save.</span>
        </div>
      )}
      {result.drive && <DriveFit drive={result.drive} routes={props.routes} onWrite={props.onDriveToRoute} />}
      <div className="charts" data-testid="calibration-charts">
        {charts.map((c) => (
          <LineChart key={c.id} title={c.title} unit={c.unit} x={c.x} xUnit="s" series={c.series} digits={c.digits} sync="calibration" height={150} />
        ))}
      </div>
    </section>
  );
}

/** The model of the drive fitted to the log, for vexsim's own motions (its arcs and RAMSETE
 * paths, PLAN.md 13.4): the line a route's drive: section takes, to copy. */
function DriveFit(props: { drive: FittedDrive; routes: WorkspaceItem[]; onWrite: (route: string, values: Record<string, number>) => void }) {
  const { drive } = props;
  const [copied, setCopied] = useState(false);
  const copy = async () => {
    try {
      await navigator.clipboard.writeText(drive.section);
      setCopied(true);
    } catch {
      setCopied(false); // (no clipboard here: the line can be selected and copied by hand)
    }
  };
  return (
    <div className="drive-fit" data-testid="drive-fit">
      <h3>Drive model, for vexsim's arcs and RAMSETE paths</h3>
      <p className="muted small" data-testid="drive-diagnostics">
        Held-out one-step velocity RMSE {drive.velocity_rmse == null ? "unavailable" : fixed(drive.velocity_rmse, 3) + " in/s"}.
        {" "}Coefficient standard errors {Object.entries(drive.standard_errors ?? {}).map(([key, value]) => key + " " + value.toPrecision(3)).join(", ") || "unavailable"}.
      </p>
      <p className="muted small">
        Fitted to the log's driving ({drive.samples} samples, R² {fixed(drive.r2, 3)}): each side gets kS {drive.kS} V, kV {drive.kV} V per in/s of its speed and kA {drive.kA} V per in/s² of its acceleration
        {drive.turned ? `, and kT ${drive.kT} V more on the outside of a turn` : " (the log doesn't turn the robot, so it says nothing of kT: vexsim's stays)"}; {drive.top_speed} in/s at 12 V. For a route to drive
        the real robot with it, add this line to the route:
      </p>
      <div className="form-row">
        <code className="snippet" data-testid="drive-section">
          {drive.section}
        </code>
        <button type="button" className="small" onClick={copy} data-testid="copy-drive">
          {copied ? "Copied" : "Copy"}
        </button>
      </div>
      <DriveToRoute section={drive.section} routes={props.routes} onWrite={props.onWrite} />
    </div>
  );
}
