import { useEffect, useMemo, useRef, useState } from "react";
import { api } from "../api";
import { MOTOR_RULES, type MotorRules, NOISE, noiseLabel, type Noise } from "../runform";
import {
  analysisFile,
  driftCsv,
  driftPaths,
  driftTitle,
  isDifferential,
  mclConfidenceRows,
  mclDelayRows,
  mclFilterRows,
  mclJson,
  mclJsonName,
  mclSensorRows,
  mclSummary,
  mclTruthRows,
  motorCharts,
  motorCsv,
  motorTitle,
  NOT_IN_LOGS,
  odometryCharts,
  odometryCsv,
  odometryPaths,
  odometryTitle,
  olderFormat,
  parseFrictions,
  runTelemetry,
  startNote,
  telemetryOf,
} from "../analysis";
import type { StatRow } from "../analysis";
import { JobStatus, ProblemBox } from "../components/JobPanel";
import { LineChart } from "../components/LineChart";
import { PathChart } from "../components/PathChart";
import { saveFigures } from "../figures";
import { saveFile } from "../host";
import { isActive, latest, useJob } from "../jobs";
import { fixed } from "../pose";
import type { Drift, JobInfo, MclStart, MclStats, MotorCurves, Odometry, RunFile, RunProblem, RunRecord, WorkspaceInfo } from "../protocol";
import { when } from "../recording";
import { useRoving } from "../roving";
import { runFileLabel } from "../runfiles";
import { useScrollFocus } from "../scrollfocus";

export type AnalyzeTool = "motors" | "drift" | "odometry" | "mcl";
const TOOLS: [AnalyzeTool, string][] = [
  ["motors", "Motor curves"],
  ["drift", "Drift in an arc"],
  ["odometry", "Odometry"],
  ["mcl", "MCL logs"],
];
const CARTRIDGES: [string, string][] = [
  ["red", "red (100 rpm)"],
  ["green", "green (200 rpm)"],
  ["blue", "blue (600 rpm)"],
  ["5.5w", "5.5 W motor (200 rpm)"],
];
const STACK_FACE = "67.4"; // in: where the team's map puts the wall stacks' face (--stack-face)
const FACE_MIN = 60; // in from the middle: the field takes 60 to 72 (the walls), as the server does
const FACE_MAX = 72;

/** MCL logs to score at once (the log bar's Statistics), numbered so each is heard once. */
export interface ScoreRequest {
  logs: string[];
  id: number;
}

/** `vexsim motor-curves`, `drift`, `odometry` and `mcl-stats`: a motor on the dynamometer, a
 * differential robot's arc across roller frictions, the baseline localizers against the truth
 * over a scripted drive, and what MCL logs say of the distance sensors and the filter. The
 * tool on show and the MCL logs ticked are the app's (the workspace list and the log bar pick
 * them too). */
export function AnalyzePage(props: {
  workspace: WorkspaceInfo | null;
  robot: string;
  onRobot: (path: string) => void;
  active: boolean;
  tool: AnalyzeTool;
  onTool: (tool: AnalyzeTool) => void;
  mclLogs: string[];
  onMclLogs: (logs: string[]) => void;
  score: ScoreRequest | null;
  runs: RunRecord[]; // recorded runs: their SD cards may hold MCL logs
}) {
  const { tool, onTool } = props;
  const robots = useMemo(() => props.workspace?.items.filter((i) => i.kind === "robot" && !i.problem) ?? [], [props.workspace]);
  const robot = props.robot || robots[0]?.path || "";
  const tabs = useRoving<HTMLDivElement>('[role="tab"]');
  // the server's jobs, asked once: each tool shows its kind's last, after a reload
  const [jobs, setJobs] = useState<JobInfo[] | null>(null);
  useEffect(() => {
    api
      .jobs()
      .then(setJobs)
      .catch(() => setJobs([]));
  }, []);

  return (
    <div className="page" data-testid="analyze-page">
      <header className="page-head">
        <h1>Analyze</h1>
        <p className="muted">
          A motor on the simulated dynamometer, how far a robot drifts in an arc, how the baseline localizers track a scripted drive, and what MCL logs say of
          the distance sensors and the filter. Same as <code>vexsim motor-curves</code>, <code>drift</code>, <code>odometry</code> and <code>mcl-stats</code>.
        </p>
      </header>
      <div className="tabs subtabs" role="tablist" aria-label="Tools" {...tabs.props}>
        {TOOLS.map(([id, label]) => (
          <button key={id} role="tab" id={`tool-tab-${id}`} aria-controls={`tool-${id}`} aria-selected={tool === id} className={tool === id ? "on" : ""} onClick={() => onTool(id)} data-testid={`tool-${id}`}>
            {label}
          </button>
        ))}
      </div>
      <div hidden={tool !== "motors"} role="tabpanel" id="tool-motors" aria-labelledby="tool-tab-motors">
        <MotorTool active={props.active && tool === "motors"} jobs={jobs} />
      </div>
      <div hidden={tool !== "drift"} role="tabpanel" id="tool-drift" aria-labelledby="tool-tab-drift" data-testid="drift-pane">
        <DriftTool robots={robots} robot={robot} onRobot={props.onRobot} jobs={jobs} />
      </div>
      <div hidden={tool !== "odometry"} role="tabpanel" id="tool-odometry" aria-labelledby="tool-tab-odometry" data-testid="odometry-pane">
        <OdometryTool robots={robots} robot={robot} onRobot={props.onRobot} jobs={jobs} />
      </div>
      <div hidden={tool !== "mcl"} role="tabpanel" id="tool-mcl" aria-labelledby="tool-tab-mcl" data-testid="mcl-pane">
        <MclTool active={props.active && tool === "mcl"} workspace={props.workspace} runs={props.runs} logs={props.mclLogs} onLogs={props.onMclLogs} score={props.score} jobs={jobs} />
      </div>
    </div>
  );
}

/** A tool's job: the one it starts, or once the server's `jobs` are known, the last of its
 * kind the server still keeps (after a reload; one that was cancelled has nothing to show),
 * unless one was started first. `onPicked` hears
 * that one. `picked`: null until the tool has looked, then whether it found one. */
function useToolJob(kind: string, jobs: JobInfo[] | null, onPicked?: (job: JobInfo) => void) {
  const job = useJob();
  const [picked, setPicked] = useState<boolean | null>(null);
  const heard = useRef(onPicked);
  heard.current = onPicked;
  const { follow } = job;
  const started = job.job !== null;
  useEffect(() => {
    if (jobs === null || picked !== null) return;
    const last = started ? null : latest(jobs.filter((j) => j.state !== "cancelled"), kind);
    if (last) {
      follow(last.id);
      heard.current?.(last);
    }
    setPicked(!!last);
  }, [jobs, picked, kind, follow, started]);
  return { ...job, picked };
}

/** What an analysis saves, as its command writes it: its charts as one picture (--out) and its
 * samples as CSV (--csv). */
function Downloads(props: { command: string; onPicture: () => void; onCsv: () => void; testid: string }) {
  return (
    <span className="downloads">
      <button type="button" className="small" onClick={props.onPicture} title={`Save the charts as one PNG picture, as ${props.command} --out does`} data-testid={`${props.testid}-picture`}>
        Save picture
      </button>
      <button type="button" className="small" onClick={props.onCsv} title={`Save every sample as ${props.command} --csv prints them`} data-testid={`${props.testid}-csv`}>
        Download CSV
      </button>
    </span>
  );
}

const saveCsv = (text: string, filename: string) => saveFile(new Blob([text], { type: "text/csv" }), filename);

/** A job's robot, as its params name it (the workspace's path), by its file's name. */
function robotOf(job: { params: Record<string, unknown> } | null): string {
  const named = job?.params.robot_name;
  return typeof named === "string" ? (named.split("/").at(-1) ?? named) : "";
}

function MotorTool(props: { active: boolean; jobs: JobInfo[] | null }) {
  const [cartridge, setCartridge] = useState("green");
  const [volts, setVolts] = useState("12.8");
  const [points, setPoints] = useState("61");
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const job = useToolJob("motor_curves", props.jobs);
  const samples = Number(points);
  const valid = Number(volts) >= 6 && Number(volts) <= 14 && Number.isInteger(samples) && samples >= 5 && samples <= 401;
  const run = async () => setProblem(await job.start({ kind: "motor_curves", cartridge: cartridge as "green" | "5.5w", supply_voltage: Number(volts), points: samples }));
  const { start, picked } = job;
  const shown = job.job;
  useEffect(() => {
    if (props.active && picked === false && !shown) start({ kind: "motor_curves" }).then(setProblem); // something to look at
  }, [props.active, picked, shown, start]);
  const result = shown?.state === "succeeded" ? (shown.result as unknown as MotorCurves) : null;
  const charts = useMemo(() => (result ? motorCharts(result) : []), [result]);
  const box = useRef<HTMLDivElement>(null);
  const named = (extension: string) => (result ? analysisFile(["motor-curves", result.cartridge, `${result.supply_voltage}V`], extension) : "");
  return (
    <section className="card">
      <div className="form-row">
        <label className="field">
          <span>Cartridge</span>
          <select value={cartridge} onChange={(e) => setCartridge(e.target.value)} data-testid="cartridge">
            {CARTRIDGES.map(([value, label]) => (
              <option key={value} value={value}>
                {label}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>Battery (V)</span>
          <input type="number" min={6} max={14} step={0.1} value={volts} onChange={(e) => setVolts(e.target.value)} data-testid="supply-voltage" />
        </label>
        <label className="field narrow-ish" title="How many speeds each command is measured at, from stalled to free running (--points)">
          <span>Samples</span>
          <input
            type="number"
            min={5}
            max={401}
            step={1}
            value={points}
            onChange={(e) => setPoints(e.target.value)}
            aria-invalid={!(Number.isInteger(samples) && samples >= 5 && samples <= 401)}
            data-testid="motor-points"
          />
        </label>
        <button type="button" className="primary" onClick={run} disabled={isActive(shown?.state) || !valid} data-testid="run-motors">
          Show
        </button>
      </div>
      <ProblemBox problem={problem} />
      {shown?.state !== "succeeded" && <JobStatus job={shown} onCancel={job.cancel} />}
      {result && (
        <>
          <div className="result-head">
            <p className="muted small" data-testid="motor-caption">
              {result.cartridge === "5.5w" ? "The 5.5 W motor" : `A ${result.cartridge} cartridge`} at {result.supply_voltage} V: what <code>move_velocity</code> at full speed and{" "}
              <code>move_voltage(12000)</code> give, from stalled to free running{result.cartridge === "5.5w" ? " (its drive is held to 8 V)" : ""}, at{" "}
              {result.curves[0]?.speed_rpm.length ?? 0} speeds.
            </p>
            <span className="spacer" />
            <Downloads
              command="vexsim motor-curves"
              onPicture={() => saveFigures(box.current, motorTitle(result), named("png"))}
              onCsv={() => saveCsv(motorCsv(result), named("csv"))}
              testid="motor"
            />
          </div>
          <div className="charts" data-testid="motor-charts" ref={box}>
            {charts.map((c) => (
              <LineChart key={c.id} title={c.title} unit={c.unit} x={c.x} xUnit="rpm" series={c.series} digits={c.digits} refs={c.refs} sync="motor-curves" testid={`chart-${c.id}`} />
            ))}
          </div>
        </>
      )}
    </section>
  );
}

function RobotSelect(props: { robots: { path: string; name: string; detail: string }[]; robot: string; onRobot: (path: string) => void; usable?: (detail: string) => boolean; why?: string }) {
  return (
    <label className="field wide">
      <span>Robot</span>
      <select value={props.robot} onChange={(e) => props.onRobot(e.target.value)} data-testid="analyze-robot">
        {props.robots.length === 0 && <option value="">No robot configs in this workspace</option>}
        {props.robots.map((r) => {
          const usable = props.usable ? props.usable(r.detail) : true;
          return (
            <option key={r.path} value={r.path} disabled={!usable}>
              {r.name} ({r.path}){usable ? "" : ` — ${props.why}`}
            </option>
          );
        })}
      </select>
    </label>
  );
}

/** The motor budget the robot is held to for this run (--rules): one it breaks isn't driven, and
 * the tool says why. */
function RulesSelect(props: { rules: string; onRules: (rules: string) => void; testid: string }) {
  return (
    <label className="field wide" title="Hold the robot to this motor budget, whatever its config says (--rules): one that breaks it isn't driven">
      <span>Motor rules</span>
      <select value={props.rules} onChange={(e) => props.onRules(e.target.value)} data-testid={props.testid}>
        {MOTOR_RULES.map(([value, label]) => (
          <option key={value} value={value}>
            {label}
          </option>
        ))}
      </select>
    </label>
  );
}

/** The rules a job held its robot to, for its caption ("" for the robot's own). */
function heldTo(job: { params: Record<string, unknown> } | null): string {
  const rules = MOTOR_RULES.find(([value]) => value !== "" && value === job?.params.rules);
  return rules ? `, held to ${rules[0] === "override" ? "Override" : "Pinnacle"}'s motor rules` : "";
}

function DriftTool(props: { robots: WorkspaceInfo["items"]; robot: string; onRobot: (path: string) => void; jobs: JobInfo[] | null }) {
  const [left, setLeft] = useState("100");
  const [right, setRight] = useState("40");
  const [seconds, setSeconds] = useState("1.5");
  const [frictions, setFrictions] = useState("0.4, 0.2, 0.1");
  const [rules, setRules] = useState("");
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const job = useToolJob("drift", props.jobs);
  const differential = props.robots.filter(isDifferential);
  const robot = differential.some((r) => r.path === props.robot) ? props.robot : (differential[0]?.path ?? "");
  const mus = parseFrictions(frictions);
  const valid = robot && mus && [left, right].every((v) => Math.abs(Number(v)) <= 100) && Number(seconds) > 0 && Number(seconds) <= 10;
  const run = async () =>
    setProblem(
      await job.start({ kind: "drift", robot, left: Number(left) / 100, right: Number(right) / 100, seconds: Number(seconds), lateral_mu: mus ?? undefined, rules: (rules || null) as MotorRules | null }),
    );
  const shown = job.job;
  const result = shown?.state === "succeeded" ? (shown.result as unknown as Drift) : null;
  const paths = useMemo(() => (result ? driftPaths(result) : []), [result]);
  const box = useRef<HTMLDivElement>(null);
  const ran = robotOf(shown);
  const named = (extension: string) => analysisFile(["drift", ran || "robot"], extension);
  return (
    <section className="card">
      <div className="form-row">
        <RobotSelect robots={props.robots} robot={robot} onRobot={props.onRobot} usable={(detail) => detail.startsWith("differential")} why="not a differential drive" />
        <label className="field narrow-ish">
          <span>Left (% of top speed)</span>
          <input type="number" min={-100} max={100} value={left} onChange={(e) => setLeft(e.target.value)} />
        </label>
        <label className="field narrow-ish">
          <span>Right (% of top speed)</span>
          <input type="number" min={-100} max={100} value={right} onChange={(e) => setRight(e.target.value)} />
        </label>
        <label className="field narrow-ish">
          <span>For (s)</span>
          <input type="number" min={0.1} max={10} step={0.1} value={seconds} onChange={(e) => setSeconds(e.target.value)} />
        </label>
        <label className="field" title="The omni wheels' roller friction (wheel.omni.lateral_mu): up to three values to compare">
          <span>Roller friction</span>
          <input value={frictions} onChange={(e) => setFrictions(e.target.value)} aria-invalid={!mus} />
        </label>
        <RulesSelect rules={rules} onRules={setRules} testid="drift-rules" />
        <button type="button" className="primary" onClick={run} disabled={!valid || isActive(shown?.state)} data-testid="run-drift">
          Drive
        </button>
      </div>
      <ProblemBox problem={problem} />
      {shown?.state !== "succeeded" && <JobStatus job={shown} onCancel={job.cancel} />}
      {result && (
        <>
          <div className="result-head">
            <p className="muted small" data-testid="drift-caption">
              {ran ? `${ran}: ` : ""}an arc at left {Math.round(result.left * 100)}% and right {Math.round(result.right * 100)}% of top speed for {result.seconds} s, at each roller
              friction{heldTo(shown)}.
            </p>
            <span className="spacer" />
            <Downloads command="vexsim drift" onPicture={() => saveFigures(box.current, driftTitle(result), named("png"))} onCsv={() => saveCsv(driftCsv(result), named("csv"))} testid="drift" />
          </div>
          <div className="analysis" ref={box}>
            <PathChart
              title={`Left ${Math.round(result.left * 100)}%, right ${Math.round(result.right * 100)}% for ${result.seconds} s`}
              paths={paths}
              start={[0, 0]}
              testid="drift-chart"
              note={<p className="muted small">Solid: where the robot really went. Dashed: where its drive-encoder odometry thinks it went.</p>}
            />
            <table className="data" data-testid="drift-table">
              <thead>
                <tr>
                  <th>Roller friction</th>
                  <th className="num">Ends at (in)</th>
                  <th className="num">Odometry off by (in)</th>
                </tr>
              </thead>
              <tbody>
                {result.runs.map((run) => (
                  <tr key={run.lateral_mu}>
                    <td>{run.lateral_mu}</td>
                    <td className="num">
                      {fixed(run.end_in[0], 1)}, {fixed(run.end_in[1], 1)}
                    </td>
                    <td className="num">{fixed(run.final_error_in, 1)}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </>
      )}
    </section>
  );
}

function OdometryTool(props: { robots: WorkspaceInfo["items"]; robot: string; onRobot: (path: string) => void; jobs: JobInfo[] | null }) {
  const [script, setScript] = useState<"gentle" | "aggressive">("aggressive");
  const [noise, setNoise] = useState("");
  const [seed, setSeed] = useState("0");
  const [strip, setStrip] = useState(false);
  const [rules, setRules] = useState("");
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const job = useToolJob("odometry", props.jobs);
  const robot = props.robot;
  const run = async () =>
    setProblem(await job.start({ kind: "odometry", robot, script, noise: (noise || null) as Noise | null, seed: Math.max(0, Math.floor(Number(seed) || 0)), gps_strip: strip, rules: (rules || null) as MotorRules | null }));
  const shown = job.job;
  const result = shown?.state === "succeeded" ? (shown.result as unknown as Odometry) : null;
  const paths = useMemo(() => (result ? odometryPaths(result) : []), [result]);
  const charts = useMemo(() => (result ? odometryCharts(result) : []), [result]);
  const box = useRef<HTMLDivElement>(null);
  const ran = robotOf(shown);
  const named = (extension: string) => (result ? analysisFile(["odometry", ran || "robot", result.script, `seed${result.seed}`], extension) : "");
  return (
    <section className="card">
      <div className="form-row">
        <RobotSelect robots={props.robots} robot={robot} onRobot={props.onRobot} />
        <label className="field">
          <span>Drive</span>
          <select value={script} onChange={(e) => setScript(e.target.value as "gentle")} data-testid="odometry-script">
            <option value="aggressive">aggressive: fast turns</option>
            <option value="gentle">gentle</option>
          </select>
        </label>
        <label className="field">
          <span>Sensor noise</span>
          <select value={noise} onChange={(e) => setNoise(e.target.value)} data-testid="odometry-noise">
            <option value="">as configured</option>
            {NOISE.map((n) => <option key={n} value={n}>{noiseLabel(n)}</option>)}
          </select>
        </label>
        <label className="field narrow-ish">
          <span>Seed</span>
          <input type="number" min={0} step={1} value={seed} onChange={(e) => setSeed(e.target.value)} data-testid="odometry-seed" />
        </label>
        <RulesSelect rules={rules} onRules={setRules} testid="odometry-rules" />
        <label className="check" title="The walls carry the code strip a GPS reads, as a Skills field's do">
          <input type="checkbox" checked={strip} onChange={(e) => setStrip(e.target.checked)} data-testid="odometry-strip" /> GPS code strip
        </label>
        <button type="button" className="primary" onClick={run} disabled={!robot || isActive(shown?.state)} data-testid="run-odometry">
          Drive
        </button>
      </div>
      <ProblemBox problem={problem} />
      {shown?.state !== "succeeded" && <JobStatus job={shown} onCancel={job.cancel} />}
      {result && (
        <>
          <div className="result-head">
            <p className="muted small" data-testid="odometry-caption">
              {ran ? `${ran}: ` : ""}the {result.script} drive, {result.noise ?? "configured"} sensor noise, seed {result.seed}{heldTo(shown)}.
            </p>
            <span className="spacer" />
            <Downloads
              command="vexsim odometry"
              onPicture={() => saveFigures(box.current, odometryTitle(result), named("png"))}
              onCsv={() => saveCsv(odometryCsv(result), named("csv"))}
              testid="odometry"
            />
          </div>
          {result.note && (
            <p className="warn small" data-testid="odometry-note">
              {result.note}
            </p>
          )}
          <div className="analysis" ref={box}>
            <PathChart title="Where it went, and where each localizer thinks it went" paths={paths} start={[result.truth[0][0], result.truth[0][1]]} testid="odometry-chart" />
            <div className="charts one">
              {charts.map((c) => (
                <LineChart key={c.id} title={c.title} unit={c.unit} x={c.x} xUnit="s" series={c.series} digits={c.digits} sync="odometry" height={150} testid={`chart-${c.id}`} />
              ))}
            </div>
          </div>
          <table className="data" data-testid="odometry-table">
            <thead>
              <tr>
                <th>Localizer</th>
                <th className="num">Final error (in)</th>
                <th className="num">Final heading error (°)</th>
                <th className="num">Worst (in)</th>
              </tr>
            </thead>
            <tbody>
              {result.estimates.map((e) => (
                <tr key={e.name}>
                  <td>{e.name}</td>
                  <td className="num">{fixed(e.final_in, 2)}</td>
                  <td className="num">{fixed(e.final_deg, 2)}</td>
                  <td className="num">{fixed(e.worst_in, 2)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </>
      )}
    </section>
  );
}

/** The MCL logs recorded runs' code wrote to their SD cards: each run's files, asked once,
 * while `active`. */
function useRunLogs(runs: RunRecord[], active: boolean): { run: RunRecord; file: RunFile }[] {
  const [files, setFiles] = useState<Record<string, RunFile[]>>({});
  const asked = useRef(new Set<string>());
  useEffect(() => {
    if (!active) return;
    for (const run of runs) {
      if (asked.current.has(run.id)) continue;
      asked.current.add(run.id);
      api.runFiles(run.id).then(
        (found) => setFiles((known) => ({ ...known, [run.id]: found.filter((file) => file.kind === "mcllog") })),
        () => asked.current.delete(run.id), // asked again next time
      );
    }
  }, [runs, active]);
  return runs.flatMap((run) => (files[run.id] ?? []).map((file) => ({ run, file })));
}

/** `vexsim mcl-stats`: MCL logs, a real robot's and a simulated one's alike, scored with the
 * team's MCL review's numbers. The logs are the workspace's and those recorded runs' code
 * wrote to their SD cards (FBLib's, 1239E's), ticked here, in the workspace list, or by the log
 * bar's Statistics, which scores its log at once (`score`). */
function MclTool(props: {
  active: boolean;
  workspace: WorkspaceInfo | null;
  runs: RunRecord[];
  logs: string[];
  onLogs: (logs: string[]) => void;
  score: ScoreRequest | null;
  jobs: JobInfo[] | null;
}) {
  const { logs, onLogs } = props;
  const [face, setFace] = useState(STACK_FACE);
  const [against, setAgainst] = useState(false);
  const [pickedTruth, setPicked] = useState("");
  const [start, setStart] = useState({ of: "", text: "" }); // typed, for that log and telemetry
  const [found, setFound] = useState<MclStart | null>(null);
  const [problem, setProblem] = useState<RunProblem | null>(null);
  // after a reload, its last scoring: the logs it scored ticked again (unless some are)
  const job = useToolJob("mcl_stats", props.jobs, (last) => {
    const names = last.params.log_names;
    if (Array.isArray(names) && !logs.length) onLogs(names.map(String));
    if (typeof last.params.stack_face === "number") setFace(String(last.params.stack_face));
    const { truth_name: scoredTruth, mcl_start_s: from } = last.params;
    if (typeof scoredTruth !== "string" || !Array.isArray(names)) return;
    setAgainst(true);
    if (runTelemetry(String(names[0])) === null) setPicked(scoredTruth); // (a run's log has its own)
    if (typeof from === "number") setStart({ of: `${names[0]}|${scoredTruth}`, text: String(from) });
  });
  const mine = props.workspace?.items.filter((item) => item.kind === "mcllog") ?? [];
  const runLogs = useRunLogs(props.runs, props.active);
  const listed = [...mine.map((item) => item.path), ...runLogs.map(({ file }) => file.path)];
  const missing = logs.filter((path) => !listed.includes(path)); // gone, or not listed yet
  const chosen = [...listed.filter((path) => logs.includes(path)), ...missing];
  // one log against where its robot really was (--truth, --mcl-start-s): the telemetry of the
  // run it's from, a recorded run's own or one picked, and when the log's clock started on it.
  // Unless it's typed the scoring finds that itself, from the files as they are then; what's
  // found here says so beforehand, and is looked for again as the folder changes
  const log = chosen.length === 1 ? chosen[0] : null;
  const own = log && runTelemetry(log);
  const truth = own ?? pickedTruth;
  const pair = against && log && truth ? `${log}|${truth}` : "";
  const startText = start.of === pair ? start.text : "";
  const startAt = startText.trim() === "" ? null : Number(startText);
  const foundHere = found && `${found.log}|${found.truth}` === pair ? found : null;
  const foundAt = foundHere?.start_s ?? null;
  const truthOk = !against || (!!pair && (startAt === null ? foundAt !== null : Number.isFinite(startAt)));
  useEffect(() => {
    if (!pair || !log) return;
    let current = true;
    api
      .mclStart(log, truth)
      .then((answer) => current && setFound(answer))
      .catch((error: Error) => current && setFound({ log, truth, start_s: null, apart_in: null, why: error.message }));
    return () => {
      current = false;
    };
  }, [pair, log, truth, props.workspace]);
  const telemetry = props.workspace?.items.filter((item) => item.kind === "log") ?? [];
  const stackFace = Number(face);
  const faceOk = face.trim() !== "" && stackFace >= FACE_MIN && stackFace <= FACE_MAX;
  const shown = job.job;
  const running = isActive(shown?.state);
  const { start: startJob } = job;
  const toggle = (path: string) => onLogs(logs.includes(path) ? logs.filter((p) => p !== path) : [...logs, path]);
  const score = async () => setProblem(await startJob({ kind: "mcl_stats", logs: chosen, stack_face: stackFace, ...(against && log ? { truth, mcl_start_s: startAt } : {}) }));

  // the log bar's Statistics: its log, scored at once with the wall stacks' face set here, once
  // the tool has its last scoring's face back (after a reload: the first time it's shown)
  const handled = useRef(0);
  const request = props.score;
  const usedFace = faceOk ? stackFace : Number(STACK_FACE);
  const { picked } = job;
  useEffect(() => {
    if (!request || request.id === handled.current || picked === null) return;
    handled.current = request.id;
    void startJob({ kind: "mcl_stats", logs: request.logs, stack_face: usedFace }).then(setProblem);
  }, [request, startJob, usedFace, picked]);

  const box = useScrollFocus<HTMLDivElement>();
  const result = shown?.state === "succeeded" ? (shown.result as unknown as MclStats) : null;
  const scored = Array.isArray(shown?.params.log_names) ? (shown.params.log_names as unknown[]).map(String) : [];
  const scoredFace = typeof shown?.params.stack_face === "number" ? shown.params.stack_face : null;
  const folder = (path: string) => path.split("/").slice(0, -1).join("/");
  return (
    <section className="card">
      <fieldset className="choices runs-choice" data-testid="mcl-logs">
        <legend>
          MCL logs{" "}
          <span className="muted small">
            ({chosen.length} of {listed.length + missing.length})
          </span>
        </legend>
        <div className="choice-tools">
          <button type="button" className="ghost small" onClick={() => onLogs([...new Set([...logs, ...listed])])} disabled={!listed.length} data-testid="mcl-all">
            All
          </button>
          <button type="button" className="ghost small" onClick={() => onLogs([])} disabled={!logs.length} data-testid="mcl-none">
            None
          </button>
          <span className="muted small">The workspace's, and those recorded runs' code wrote to their SD cards</span>
        </div>
        <div className="choice-list mcl-choices" ref={box}>
          {!listed.length && !missing.length && <span className="muted">No MCL logs in this folder, nor on recorded runs' SD cards</span>}
          {mine.map((item) => (
            <label key={item.path} title={`${item.path}\n${item.detail}`}>
              <input type="checkbox" checked={logs.includes(item.path)} onChange={() => toggle(item.path)} data-testid={`mcl-log-${item.path}`} /> {item.name}{" "}
              <span className="muted small">{folder(item.path)}</span>
            </label>
          ))}
          {runLogs.map(({ run, file }) => (
            <label key={file.path} title={`${file.path}\n${file.detail}`}>
              <input type="checkbox" checked={logs.includes(file.path)} onChange={() => toggle(file.path)} data-testid={`mcl-log-${file.path}`} /> {file.name.replace(/^sd\//, "")}{" "}
              <span className="muted small">
                {run.name}, {when(run.created)}
              </span>
            </label>
          ))}
          {missing.map((path) => (
            <label key={path} className="missing" title={path}>
              <input type="checkbox" checked onChange={() => toggle(path)} data-testid={`mcl-log-${path}`} /> {runFileLabel(path)}
            </label>
          ))}
        </div>
      </fieldset>
      <div className="form-row">
        <label className="field narrow-ish" title="Where the team's map puts the wall stacks' face, in inches from the middle of the field (--stack-face): 68.0 in the code of logs 99 to 110">
          <span>Wall stacks' face (in)</span>
          <input type="number" min={FACE_MIN} max={FACE_MAX} step={0.1} value={face} onChange={(e) => setFace(e.target.value)} aria-invalid={!faceOk} data-testid="stack-face" />
        </label>
        <span className="muted small">68.0 for logs 99–110</span>
        <span className="spacer" />
        <button type="button" className="primary" onClick={score} disabled={!chosen.length || !faceOk || !truthOk || running} data-testid="run-mcl">
          Score
        </button>
      </div>
      <div className="form-row mcl-truth">
        <label className="check" title="A simulated run's log: its readings against the map from where the robot really was too, by the run's telemetry (--truth)">
          <input type="checkbox" checked={against} onChange={(e) => setAgainst(e.target.checked)} data-testid="mcl-truth" /> Against where the robot really was
        </label>
        {against && !log && <span className="muted small">One log at a time: tick the one to score so</span>}
        {against && log && (
          <>
            {own ? (
              <span className="muted small" data-testid="mcl-truth-own">
                by its own run's telemetry
              </span>
            ) : (
              <label className="field wide" title="The telemetry of the run whose code wrote this log: a file vexsim run --record wrote, or a recorded run's">
                <span>Its run's telemetry</span>
                <select value={pickedTruth} onChange={(e) => setPicked(e.target.value)} data-testid="mcl-truth-log">
                  <option value="">Pick it…</option>
                  {pickedTruth && ![...telemetry.map((item) => item.path), ...props.runs.map((run) => telemetryOf(run.id))].includes(pickedTruth) && <option value={pickedTruth}>{runFileLabel(pickedTruth)}</option>}
                  {telemetry.length > 0 && (
                    <optgroup label="Telemetry logs">
                      {telemetry.map((item) => (
                        <option key={item.path} value={item.path}>
                          {item.path}
                        </option>
                      ))}
                    </optgroup>
                  )}
                  {props.runs.length > 0 && (
                    <optgroup label="Recorded runs">
                      {props.runs.map((run) => (
                        <option key={run.id} value={telemetryOf(run.id)}>
                          {run.name}, {when(run.created)}
                        </option>
                      ))}
                    </optgroup>
                  )}
                </select>
              </label>
            )}
            <label className="field narrow-ish" title="When the log's clock started: the telemetry's time at the log's zero, in seconds (--mcl-start-s). Empty: found from the two, as they are when it's scored">
              <span>Log starts at (s)</span>
              <input
                type="number"
                step="any"
                value={startText}
                placeholder={foundAt === null ? "" : foundAt.toFixed(3)}
                disabled={!pair}
                onChange={(e) => setStart({ of: pair, text: e.target.value })}
                aria-invalid={!!foundHere && !truthOk}
                data-testid="mcl-start"
              />
            </label>
            {pair && (
              <p className="muted small mcl-start-note" role="status" data-testid="mcl-start-note">
                {foundHere ? startNote(foundHere) : "Lining the log up with the telemetry…"}
              </p>
            )}
          </>
        )}
      </div>
      <ProblemBox problem={problem} />
      {shown?.state !== "succeeded" && <JobStatus job={shown} onCancel={job.cancel} unit="logs" />}
      {result && <MclResult stats={result} logs={scored} face={scoredFace} />}
    </section>
  );
}

/** A table of numbers, each in words, its name in the command's JSON on hover. */
function StatTable(props: { title: string; rows: StatRow[]; testid: string }) {
  return (
    <table className="data" data-testid={props.testid}>
      <caption>{props.title}</caption>
      <tbody>
        {props.rows.map((row) => (
          <tr key={row.key} title={row.key}>
            <th scope="row">{row.label}</th>
            <td className="num">{row.value}</td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** What `vexsim mcl-stats` prints, as tables: the sensors, the filter, readings by confidence,
 * each sensor's delay behind the tracking wheel, and each log's few numbers; and its --json. */
function MclResult(props: { stats: MclStats; logs: string[]; face: number | null }) {
  const { stats, logs } = props;
  const box = useScrollFocus<HTMLDivElement>();
  const eachBox = useScrollFocus<HTMLDivElement>(); // a row a log, the whole width: its names are long
  const save = () => saveFile(new Blob([mclJson(stats)], { type: "application/json" }), mclJsonName(logs));
  return (
    <div className="mcl-result" data-testid="mcl-result">
      <div className="result-head">
        <p data-testid="mcl-summary">
          {mclSummary(stats)}
          {props.face !== null ? `, the wall stacks' face at ${props.face} in` : ""}
          {stats.truth ? `, against its run's telemetry from ${stats.truth.start_s} s` : ""}. <span className="muted">{NOT_IN_LOGS}: not in the logs.</span>
        </p>
        <span className="spacer" />
        <button type="button" className="small" onClick={save} title="Save the numbers as vexsim mcl-stats --json writes them" data-testid="mcl-json">
          Download JSON
        </button>
      </div>
      {olderFormat(stats) && <p className="muted small">Logs from before 11/29 have no confidence, sizes or filter stats.</p>}
      {stats.truth && (
        <div className="mcl-tables">
          <StatTable title="Against where the robot really was" rows={mclTruthRows(stats)} testid="mcl-against" />
        </div>
      )}
      <div className="mcl-tables">
        <StatTable title="The sensors" rows={mclSensorRows(stats)} testid="mcl-sensor" />
        <StatTable title="The filter" rows={mclFilterRows(stats)} testid="mcl-filter" />
      </div>
      <div className="table-scroll" ref={box}>
        <table className="data" data-testid="mcl-confidence">
          <caption>Readings over 200 mm by confidence, a parked robot's once: how far off the map</caption>
          <thead>
            <tr>
              <th>Confidence</th>
              <th className="num">Readings</th>
              <th className="num">Median off (in)</th>
              <th className="num">Within 1 in (%)</th>
              <th className="num">Within 2 in (%)</th>
              <th className="num">Over 3 in (%)</th>
            </tr>
          </thead>
          <tbody>
            {mclConfidenceRows(stats).map((row) => (
              <tr key={row.name}>
                <td>{row.name}</td>
                <td className="num">{row.readings}</td>
                <td className="num">{row.median}</td>
                <td className="num">{row.within1}</td>
                <td className="num">{row.within2}</td>
                <td className="num">{row.over3}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      <div className="mcl-tables">
        <table className="data" data-testid="mcl-delay">
          <caption>How far each sensor's readings trail the tracking wheel</caption>
          <thead>
            <tr>
              <th>Sensor</th>
              <th className="num">Delay (ms)</th>
              <th className="num">Runs</th>
            </tr>
          </thead>
          <tbody>
            {mclDelayRows(stats).map((row) => (
              <tr key={row.name}>
                <td>{row.name}</td>
                <td className="num">{row.delay}</td>
                <td className="num">{row.runs}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      {stats.each.length > 1 && (
        <div className="table-scroll" ref={eachBox}>
          <table className="data" data-testid="mcl-each">
            <caption>Each log</caption>
            <thead>
              <tr>
                <th>Log</th>
                <th className="num">Updates</th>
                <th className="num">Used each update</th>
                <th className="num">Used off the map (%)</th>
                <th className="num">Lag (ms)</th>
              </tr>
            </thead>
            <tbody>
              {stats.each.map((row, i) => (
                <tr key={`${i}:${row.log}`}>
                  <td title={logs[i] ?? row.log}>{logs[i] ? runFileLabel(logs[i]) : row.log}</td>
                  <td className="num">{row.updates}</td>
                  <td className="num">{row.used_per_update ?? NOT_IN_LOGS}</td>
                  <td className="num">{row.used_off_map_pct ?? NOT_IN_LOGS}</td>
                  <td className="num">{row.lag_ms ?? NOT_IN_LOGS}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
    </div>
  );
}
