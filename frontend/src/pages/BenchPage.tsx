import { CpuBudget } from "../components/CpuBudget";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api } from "../api";
import { comboLabel, crashNotes, cutShort, ecdfCharts, endingNotes, finalError, meanP95, optionsText, percent, stillPicked, summaryOf, trialName, xUnitOf } from "../bench";
import { FileLink } from "../components/FileLink";
import { JobLog, JobStatus, ProblemBox, ResultList } from "../components/JobPanel";
import { LineChart } from "../components/LineChart";
import { openInBrowser } from "../host";
import { isActive, latest, poolWorkers, useJob } from "../jobs";
import { MAX_SERIES } from "../plots";
import { fixed } from "../pose";
import type { BenchFolder, BenchResult, ResultAbout, RunProblem, ScenarioInfo, WorkspaceInfo } from "../protocol";
import { assumed, when } from "../recording";
import { ComparePanel } from "./bench/ComparePanel";

type WatchWorstCase = (result: string, file: string, robot: string, field: string, folder?: boolean) => Promise<void>;

/** `vexsim bench`: a scenario run for many seeds with each localizer and controller it
 * compares; how often each combination succeeds and how well, how its trials ended, and each
 * one's worst trial to watch on the field. The benchmarks run here are kept (and those run at a
 * terminal into the folder are listed); `vexsim bench compare` compares two of them. */
export function BenchPage(props: {
  workspace: WorkspaceInfo | null;
  scenario: string;
  rescans: number; // the folder was read again: so is the scenario
  onScenario: (path: string) => void;
  onWorstCase: WatchWorstCase;
}) {
  const scenarios = useMemo(() => props.workspace?.items.filter((i) => i.kind === "scenario") ?? [], [props.workspace]);
  const path = props.scenario || scenarios[0]?.path || "";
  const { onScenario } = props;
  useEffect(() => {
    if (path && !props.scenario) onScenario(path); // marked in the sidebar too
  }, [path, props.scenario, onScenario]);
  const [info, setInfo] = useState<ScenarioInfo | null>(null);
  const [scenarioProblem, setScenarioProblem] = useState<RunProblem | null>(null);
  const [seeds, setSeeds] = useState("20");
  const [firstSeed, setFirstSeed] = useState("0");
  const [workers, setWorkers] = useState("");
  const [measureCpu, setMeasureCpu] = useState(false);
  const [localizers, setLocalizers] = useState<string[]>([]);
  const [controllers, setControllers] = useState<string[]>([]);
  const [worst, setWorst] = useState(true);
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const [saved, setSaved] = useState<ResultAbout[]>([]);
  const [folders, setFolders] = useState<BenchFolder[]>([]);
  const [shown, setShown] = useState<BenchResult | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);

  const loadSaved = useCallback(() => {
    api
      .results("bench")
      .then(setSaved)
      .catch(() => {});
  }, []);
  const open = useCallback(async (id: string, folder = false) => {
    try {
      setShown(folder ? await api.benchFolder(id) : await api.result<BenchResult>("bench", id));
      setLoadError(null);
    } catch (error) {
      setLoadError(`Couldn't open that benchmark: ${(error as Error).message}`);
    }
  }, []);
  // the benchmarks run at a terminal into the folder: looked for again as the folder changes
  useEffect(() => {
    api
      .benchFolders()
      .then(setFolders)
      .catch(() => {});
  }, [props.workspace]);
  const keep = async (about: ResultAbout, kept: boolean) => {
    try {
      const changed = await api.keepResult("bench", about.id, kept);
      setSaved((list) => list.map((a) => (a.id === changed.id ? changed : a)));
    } catch (error) {
      setLoadError(`Couldn't keep that benchmark: ${(error as Error).message}`);
    }
  };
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
        const running = latest(jobs, "bench", true);
        if (running) follow(running.id);
      })
      .catch(() => {});
  }, [loadSaved, follow]);

  // the scenario, read as it's picked, and again whenever the folder is (it, or its robot, may
  // have been changed and saved, here or in another editor): what's on show stays meanwhile, and
  // so does what's picked of it
  const read = useRef<{ path: string; info: ScenarioInfo | null }>({ path: "", info: null });
  const { rescans } = props;
  useEffect(() => {
    if (!path) return;
    let current = true;
    const again = read.current.path === path;
    if (!again) {
      setInfo(null);
      setScenarioProblem(null);
    }
    const show = (found: ScenarioInfo | null, problem: RunProblem | null) => {
      const before = again ? read.current.info : null;
      read.current = { path, info: found };
      setInfo(found);
      setScenarioProblem(problem);
      if (!found) return;
      setLocalizers((picked) => stillPicked(picked, before?.localizers ?? [], found.localizers));
      const names = (of: ScenarioInfo | null) => of?.controllers.map((c) => c.name) ?? [];
      setControllers((picked) => stillPicked(picked, names(before), names(found)));
    };
    api
      .scenario(path)
      .then((found) => current && ("problem" in found ? show(null, found.problem) : show(found.ok, null)))
      .catch((error: Error) => current && show(null, { error: error.message, issues: [] }));
    return () => {
      current = false;
    };
  }, [path, rescans]);

  const running = isActive(job.job?.state);
  const grid = info?.robot_seeds && info?.run_seeds ? { robots: info.robot_seeds, runs: info.run_seeds } : null;
  const count = grid ? grid.robots.length * grid.runs.length : Math.floor(Number(seeds));
  const valid = info && count >= 1 && count <= 1000 && localizers.length > 0 && controllers.length > 0 && Number(firstSeed) >= 0;
  const run = async () => {
    if (!info) return;
    const all = (chosen: string[], every: string[]) => (chosen.length === every.length ? null : chosen);
    setProblem(
      await job.start({
        kind: "bench",
        scenario: path,
        seeds: count,
        first_seed: Math.floor(Number(firstSeed) || 0),
        workers: workers ? Math.max(1, Math.floor(Number(workers))) : null,
        localizers: all(localizers, info.localizers),
        controllers: all(
          controllers,
          info.controllers.map((c) => c.name),
        ),
        worst_cases: worst,
        cpu: measureCpu ? { mode: "measure" } : null,
      }),
    );
  };
  const toggle = (list: string[], name: string) => (list.includes(name) ? list.filter((n) => n !== name) : [...list, name]);
  // robot code (a PROS project, vexsim's own motions) localizes itself: one combination; the
  // others, one per localizer
  const combos = info ? info.controllers.filter((c) => controllers.includes(c.name)).reduce((n, c) => n + (c.native ? 1 : localizers.length), 0) : 0;
  const trials = count > 0 ? count * combos : 0;

  return (
    <div className="page" data-testid="bench-page">
      <header className="page-head">
        <h1>Bench</h1>
        <p className="muted">
          Run a scenario for many seeds with each localizer and controller it compares. Same as <code>vexsim bench</code>; results are kept in{" "}
          <code>.vexsim/bench/</code>. Compare two, paired by seed, as <code>vexsim bench compare</code> does.
        </p>
      </header>
      <div className="page-split">
        <div className="page-main">
          <section className="card">
            <div className="form-row">
              <label className="field wide">
                <span>Scenario</span>
                <select value={path} onChange={(e) => props.onScenario(e.target.value)} data-testid="bench-scenario">
                  {scenarios.length === 0 && <option value="">No benchmark scenarios in this workspace</option>}
                  {scenarios.map((s) => (
                    <option key={s.path} value={s.path}>
                      {s.name} ({s.path})
                    </option>
                  ))}
                </select>
              </label>
            </div>
            {scenarioProblem && <ProblemBox problem={scenarioProblem} />}
            {info && (
              <div className="scenario" data-testid="scenario-info">
                <p>{info.description}</p>
                <dl className="facts">
                  <dt>Task</dt>
                  <dd>
                    {info.task}, within {info.time_limit_s} s
                  </dd>
                  <dt>Robot</dt>
                  <dd>
                    {info.robot}
                    {info.field ? ` on ${info.field}` : ""}
                    {info.rules ? `, ${info.rules} motor rules` : ""}
                    {info.noise ? `, ${info.noise} sensor noise` : ""}
                  </dd>
                  {info.disturbances.length > 0 && (
                    <>
                      <dt>What goes wrong</dt>
                      <dd>{info.disturbances.join("; ")}</dd>
                    </>
                  )}
                  {info.randomized.length > 0 && (
                    <>
                      <dt>Each seed varies</dt>
                      <dd>{info.randomized.join("; ")}</dd>
                    </>
                  )}
                  {info.controllers.some((c) => optionsText(c.options)) && (
                    <>
                      <dt>Controllers' options</dt>
                      <dd data-testid="controller-options">
                        {info.controllers
                          .filter((c) => optionsText(c.options))
                          .map((c) => (
                            <div key={c.name}>
                              {c.name}: {optionsText(c.options)}
                            </div>
                          ))}
                      </dd>
                    </>
                  )}
                </dl>
                <div className="form-row">
                  <fieldset className="choices">
                    <legend>Localizers</legend>
                    {info.localizers.map((name) => (
                      <label key={name}>
                        <input type="checkbox" checked={localizers.includes(name)} onChange={() => setLocalizers(toggle(localizers, name))} /> {name}
                      </label>
                    ))}
                  </fieldset>
                  <fieldset className="choices">
                    <legend>Controllers</legend>
                    {info.controllers.map((c) => (
                      <label key={c.name} title={c.project ? `PROS project ${c.project}` : c.kind}>
                        <input type="checkbox" checked={controllers.includes(c.name)} onChange={() => setControllers(toggle(controllers, c.name))} /> {c.name}
                      </label>
                    ))}
                  </fieldset>
                </div>
                <div className="form-row">
                  <label className="field narrow-ish">
                    <span>{grid ? "Seed pairs" : "Seeds"}</span>
                    <input type="number" min={1} max={1000} disabled={!!grid} value={grid ? count : seeds} onChange={(e) => setSeeds(e.target.value)} data-testid="bench-seeds" />
                  </label>
                  <label className="field narrow-ish">
                    <span>{grid ? "Robot × run seeds" : "From seed"}</span>
                    {grid ? <span>{grid.robots.length} × {grid.runs.length} (scenario)</span> :
                      <input type="number" min={0} value={firstSeed} onChange={(e) => setFirstSeed(e.target.value)} />}
                  </label>
                  <label className="field narrow-ish" title="Worker processes (default: all but one of this computer's cores, or half of them to measure Brain CPU)">
                    <span>Workers</span>
                    <input type="number" min={1} max={64} placeholder={String(poolWorkers(measureCpu))} value={workers} onChange={(e) => setWorkers(e.target.value)} />
                  </label>
                  <label className="check"><input type="checkbox" checked={measureCpu} onChange={e => setMeasureCpu(e.target.checked)} /> Measure Brain CPU for PROS runs</label>
                  <label className="check" title="Run each combination's worst trial again with full telemetry, to watch on the field">
                    <input type="checkbox" checked={worst} onChange={(e) => setWorst(e.target.checked)} /> Keep the worst cases
                  </label>
                  <span className="spacer" />
                  <span className="muted small num">{trials > 0 ? `${trials} trials` : ""}</span>
                  {running ? (
                    <button type="button" onClick={job.cancel} data-testid="bench-cancel">
                      Cancel
                    </button>
                  ) : (
                    <button type="button" className="primary" onClick={run} disabled={!valid} data-testid="bench-run">
                      Run
                    </button>
                  )}
                </div>
              </div>
            )}
            {problem && <ProblemBox problem={problem} />}
            {job.job && (job.job.state !== "succeeded" ? <JobStatus job={job.job} onCancel={job.cancel} unit="trials" /> : <JobLog job={job.job} />)}
          </section>
          {loadError && <ProblemBox problem={{ error: loadError, issues: [] }} />}
          {shown && <BenchView result={shown} onWorstCase={props.onWorstCase} />}
          <ComparePanel saved={saved} folders={folders} shown={shown} />
        </div>
        <aside className="page-side card">
          <h2>Benchmarks</h2>
          <ResultList
            results={saved}
            shown={shown && !shown.folder ? shown.about.id : null}
            onOpen={(about) => open(about.id)}
            onKeep={keep}
            onDelete={async (about) => {
              await api.deleteResult("bench", about.id).catch(() => {});
              if (shown?.about.id === about.id && !shown.folder) setShown(null);
              loadSaved();
            }}
            empty="Benchmarks you run are kept here: the newest 20, and any you keep."
          />
          <h3>In the folder</h3>
          <ResultList
            results={folders.map((f) => ({ id: f.path, kind: "bench", title: f.title, created: f.created, summary: `${f.path} · ${f.summary}` }))}
            shown={shown?.folder ?? null}
            onOpen={(about) => open(about.id, true)}
            empty="A benchmark run at a terminal into this folder (vexsim bench --out) is listed here."
            testid="bench-folders"
          />
        </aside>
      </div>
    </div>
  );
}

function BenchView(props: { result: BenchResult; onWorstCase: WatchWorstCase }) {
  const { result } = props;
  const charts = useMemo(() => ecdfCharts(result), [result]);
  const final = finalError(result); // a turn's is its heading
  const notes = useMemo(() => [...crashNotes(result.rows), ...endingNotes(result.summary)], [result]);
  const [watching, setWatching] = useState<string | null>(null);
  const [copied, setCopied] = useState(false);
  // a benchmark run at a terminal: its files are its folder's
  const { folder } = result;
  const file = (name: string) => (folder ? api.benchFileUrl(`${folder}/${name}`) : api.resultFileUrl("bench", result.about.id, name));
  const robot = result.scenario.robot;
  const assumptions = assumed(result);
  return (
    <section className="card" data-testid="bench-result">
      <header className="result-head">
        <h2>{result.about.title}</h2>
        <span className="muted small">
          {when(result.about.created)} · {folder ? `${folder} · ` : ""}
          {result.about.summary}
        </span>
        <span className="spacer" />
        {result.report && (
          <a
            className="button"
            href={file(result.report)}
            target="_blank"
            rel="noreferrer"
            data-testid="bench-report"
            onClick={(event) => {
              if (openInBrowser(file(result.report!))) event.preventDefault(); // a framed page opens no tabs
            }}
          >
            Open the report
          </a>
        )}
        {result.files
          .filter((name) => (name.endsWith(".csv") && !name.startsWith("worst_")) || name.endsWith(".json"))
          .map((name) => (
            <FileLink key={name} className="button" href={file(name)} name={name} title={name === "bench.json" ? "How its trials were run, for vexsim bench compare" : undefined}>
              {name}
            </FileLink>
          ))}
      </header>
      {result.rules && <p className="muted small">Motor rules · {result.rules}</p>}
      {assumptions && (
        <p className="muted small" data-testid="bench-assumes">
          {assumptions}
        </p>
      )}
      {result.cap_ranking && (
        <p className="muted small" data-testid="bench-cap-ranking">
          {result.cap_ranking}
        </p>
      )}
      {result.notes?.map((note) => (
        <p key={note} className="warn small" data-testid="bench-scenario-note">
          {note}
        </p>
      ))}
      {!result.report && (
        <p className="muted small" data-testid="needs-matplotlib">
          No report: its charts need matplotlib, <code>python -m pip install -e ".[viz]"</code> in the vexsim folder, then run the benchmark again.
        </p>
      )}
      {result.cpu && <CpuBudget result={result.cpu} />}
      <table className="data" data-testid="bench-summary">
        <thead>
          <tr>
            <th>Localizer / controller</th>
            <th className="num">Succeeded</th>
            <th className="num" title={`${final.title}: mean / 95th percentile`}>
              Final error ({final.unit})
            </th>
            <th className="num" title="Mean / 95th percentile">
              Localization error (in)
            </th>
            <th className="num">Time (s)</th>
            <th className="num">Path RMS (in)</th>
            <th className="num">Plan RMS (in)</th>
            <th className="num">Saturated</th>
          </tr>
        </thead>
        <tbody>
          {result.combos.map((c, i) => {
            const s = summaryOf(result, c);
            return (
              <tr key={comboLabel(c)}>
                <td>
                  <span className="dot" style={{ background: `var(--series-${(i % MAX_SERIES) + 1})` }} aria-hidden="true" />
                  {comboLabel(c)}
                </td>
                <td className="num">
                  {percent(s?.success_rate)}
                  {cutShort(s) ? <span className="muted small">{cutShort(s)}</span> : null}
                </td>
                <td className="num">{meanP95(s?.stats[final.key])}</td>
                <td className="num">{meanP95(s?.stats.loc_error_final_in)}</td>
                <td className="num">{fixed(s?.stats.completion_time_s?.mean, 2)}</td>
                <td className="num">{fixed(s?.stats.path_rms_in?.mean, 2)}</td>
                <td className="num">{fixed(s?.stats.plan_rms_in?.mean, 2)}</td>
                <td className="num">{s?.stats.sat_share ? percent(s.stats.sat_share.mean) : "–"}</td>
              </tr>
            );
          })}
        </tbody>
      </table>
      {!!result.robot_spread?.length && (
        <details open data-testid="robot-spread">
          <summary>Run-to-run spread by robot</summary>
          <p className="small muted">Sample standard deviations across runs. Pooled rows include differences between robots.</p>
          <table className="data">
            <thead><tr><th>Localizer / controller</th><th>Robot seed</th><th>Runs</th>
              <th>Position (in)</th><th>Heading (°)</th><th>Time (s)</th><th>Control (in)</th></tr></thead>
            <tbody>{result.robot_spread.map((row, index) => (
              <tr key={index}><td>{row.localizer} / {row.controller}</td><td>{row.robot_seed ?? "Pooled"}</td><td>{row.trials}</td>
                {["final_error_in_sd", "final_heading_error_deg_sd", "completion_time_s_sd", "control_error_in_sd"].map(key =>
                  <td key={key} className="num">{typeof row[key] === "number" ? row[key].toFixed(3) : "–"}</td>)}
              </tr>
            ))}</tbody>
          </table>
        </details>
      )}
      {notes.length > 0 && (
        <div className="small bench-endings" data-testid="bench-endings">
          How the trials ended:
          <ul>
            {notes.map((note) => (
              <li key={note}>{note}</li>
            ))}
          </ul>
        </div>
      )}
      <p className="muted small">
        Errors are the mean / the 95th percentile over {result.seeds} seeds. The charts show, for each value, the share of trials that did at
        least that well: further left and higher is better.
      </p>
      <div className="charts" data-testid="bench-charts">
        {charts.map((c) => (
          <LineChart key={c.id} title={c.title} unit={c.unit} x={c.x} xUnit={xUnitOf(c)} series={c.series} digits={2} refs={c.refs} stepped yRange={[0, 1]} testid={`ecdf-${c.id}`} />
        ))}
      </div>
      {result.worst.length > 0 && (
        <>
          <h3>Worst cases</h3>
          {!robot && (
            <p className="muted small" data-testid="worst-no-robot">
              Its scenario ({result.scenario.path || "not named"}) isn't in this folder: there's no robot to watch them with.
            </p>
          )}
          <ul className="worst" data-testid="worst-cases">
            {result.worst.map((w) => {
              const key = `${w.localizer}/${w.controller}`;
              return (
                <li key={key}>
                  <span>
                    {comboLabel(w)}: {trialName(result.rows.find((r) => r.seed === w.seed) ?? { seed: w.seed })}
                  </span>
                  <button
                    type="button"
                    className="small"
                    disabled={watching !== null || !robot}
                    onClick={async () => {
                      setWatching(key);
                      try {
                        await props.onWorstCase(folder ?? result.about.id, w.file, robot, result.scenario.field ?? "", !!folder);
                      } finally {
                        setWatching(null);
                      }
                    }}
                    data-testid="watch-worst"
                  >
                    {watching === key ? "Opening…" : "Watch on the field"}
                  </button>
                </li>
              );
            })}
          </ul>
        </>
      )}
      <p className="command">
        <code>{result.command}</code>{" "}
        <button
          type="button"
          className="ghost small"
          onClick={() =>
            navigator.clipboard?.writeText(result.command).then(
              () => setCopied(true),
              () => {},
            )
          }
        >
          {copied ? "Copied" : "Copy"}
        </button>
      </p>
    </section>
  );
}
