import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api } from "../api";
import { CpuBudget } from "../components/CpuBudget";
import { CpuFields } from "../components/CpuFields";
import { FileLink } from "../components/FileLink";
import { JobLog, JobStatus, ProblemBox, ResultList } from "../components/JobPanel";
import { LineChart } from "../components/LineChart";
import { RunLogPicker } from "../components/RunLogPicker";
import { CPU_LIMITS, NO_CPU } from "../cpu";
import { isActive, latest, poolWorkers, useJob } from "../jobs";
import { useOpened } from "../opened";
import { fixed } from "../pose";
import type { ProgramSetting, ResultAbout, RunConfiguration, RunProblem, RunRecord, StepSummary, Sweep, SweepRank, SweepResult, SweepSummary, SweepTrial, SweepVariation, SweepsFile, WorkspaceInfo } from "../protocol";
import { when } from "../recording";
import { logsToFollow } from "../runform";
import type { SweepForm } from "../sweeps";
import { countText, cpuAsked, cpuNote, emptyForm, endedWell, endRows, failures, followers, formToSweep, lostText, missingRuns, otherLog, pickedCpu, programRuns, rankColumn, resultsText, runsWithSteps, seedsOf, spreadText, stepBelieved, stepNotes, stepOff, stepRows, sweepTable, sweepToForm, traceCharts, trialCount, trialName, valuesHint, variationsOf, waitingForLogs, waitingText, watchText } from "../sweeps";

const NEW = ""; // the picker's value for a sweep not saved yet

/** What a result's files are, beside their links. */
const FILE_TITLES: Record<string, string> = {
  "trials.csv": "A row per trial: its run, variation and seed, and how it went",
  "steps.csv": "A row per step of every trial",
  "cpu_trials.csv": "A row per task of every trial: the time its code took, as a Brain would take",
  "cpu.json": "The Brain CPU table, and every trial's tasks in full",
  "result.json": "Everything: the summary and the ranking (what vexsim sweep --json prints), and every trial",
};

/** What's on show: a saved result, or the trials of the running sweep so far. */
interface Shown {
  cpu?: SweepResult["cpu"];
  sweep: Sweep;
  runs: string[]; // as they run: a run that replays logs once per log ("Replay: mcl_log1.1239e")
  variations: SweepVariation[];
  trials: SweepTrial[];
  step: number;
  about: ResultAbout | null;
  // a finished sweep's: each run and variation summed up over its seeds, and the variations
  // ranked (a sweep still running has neither yet)
  summary: SweepSummary[];
  ranking: SweepRank[];
  files: string[]; // the files it wrote beside its result.json (trials.csv, steps.csv)
}

/** Sweeps: saved runs run many times over (each variation of their environment
 * variables, each seed, the robot put down a little off its start), and measured. */
export function SweepsPage(props: {
  workspace: WorkspaceInfo | null;
  configurations: RunConfiguration[];
  written: number; // goes up when the maker has written into the file (a renamed routine's name)
  onSaved: (sweeps: Sweep[]) => void; // the file's sweeps, as saved here
  onWatch: (trial: SweepTrial, name: string) => Promise<void>;
  runs: RunRecord[]; // the recorded runs: a log one's code wrote to its card replays too
}) {
  const [file, setFile] = useState<SweepsFile | null>(null);
  const [picked, setPicked] = useState<string>(NEW);
  const [form, setForm] = useState<SweepForm>(emptyForm);
  const [workers, setWorkers] = useState("");
  const [cpu, setCpu] = useState(NO_CPU);
  const [limits, setLimits] = useState(CPU_LIMITS);
  const [filter, setFilter] = useState("");
  const [message, setMessage] = useState<{ text: string; bad: boolean } | null>(null);
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const [confirmDelete, setConfirmDelete] = useState(false);
  const [saved, setSaved] = useState<ResultAbout[]>([]);
  const { shown: opened, open, close, gone } = useOpened<SweepResult>("sweeps", (why) => setMessage({ text: `Couldn't open that sweep's result: ${why}`, bad: true }));

  const loadSaved = useCallback(() => {
    api
      .results("sweeps")
      .then(setSaved)
      .catch(() => {});
  }, []);
  const job = useJob((ended) => {
    loadSaved();
    if (ended.state === "succeeded" && typeof ended.result?.id === "string") open(ended.result.id);
  });
  const { follow } = job;

  // Set by the user's own pick or edit: the folder's sweeps, if they arrive
  // after it, don't replace it with the first of them
  const touched = useRef(false);
  const choose = useCallback((name: string, sweeps: Sweep[]) => {
    const sweep = sweeps.find((s) => s.name === name);
    setPicked(sweep ? sweep.name : NEW);
    setForm(sweep ? sweepToForm(sweep) : emptyForm());
    setConfirmDelete(false);
    setMessage(null);
  }, []);

  useEffect(() => {
    loadSaved();
    api
      .sweeps()
      .then((found) => {
        setFile(found);
        if (found.sweeps.length && !touched.current) choose(found.sweeps[0].name, found.sweeps);
      })
      .catch((error: Error) => setMessage({ text: error.message, bad: true }));
    api
      .jobs()
      .then((jobs) => {
        const running = latest(jobs, "sweep", true);
        if (running) follow(running.id);
      })
      .catch(() => {});
  }, [loadSaved, follow, choose]);

  const sweeps = file?.sweeps ?? [];
  const checked = formToSweep(form);
  const draft = "sweep" in checked ? checked.sweep : null;
  const savedSweep = sweeps.find((s) => s.name === picked) ?? null;
  const dirty = picked === NEW ? form.name.trim() !== "" || form.runs.length > 0 : JSON.stringify(draft) !== JSON.stringify(savedSweep && formToSweepOf(savedSweep));
  const missing = draft ? missingRuns(draft, props.configurations) : [];
  // runs that replay whichever log they're given, in a sweep with no logs: they couldn't start
  const waiting = draft ? waitingForLogs(draft, props.configurations) : [];
  const running = isActive(job.job?.state);

  // the time the chosen runs' code takes on a Brain: this sweep's choice, or what a run was saved with
  const picks = useMemo(() => pickedCpu(form.runs, props.configurations, new Set((props.workspace?.items ?? []).filter((item) => item.kind === "project").map((item) => item.path))), [form.runs, props.configurations, props.workspace]);
  const asked = cpuAsked(cpu, limits, picks);
  const cpuSaid = cpuNote(cpu.mode, picks);

  // a saved result on show, else the trials of the sweep run here so far (as they come,
  // and what a cancelled or failed one got through), named as the runs it runs: the server
  // says so of a sweep that replays logs (each run once per log)
  const live = !opened && job.job && job.job.state !== "succeeded" && job.job.items.length > 0 ? job.job : null;
  const liveSweep = live ? (live.params.sweep as Sweep) : null;
  const liveRuns = live ? ((live.params.runs as string[] | undefined) ?? liveSweep?.runs ?? null) : null;
  const liveTrials = live ? (live.items as unknown as SweepTrial[]) : null; // the same until more come
  const liveVariations = useMemo(() => (liveSweep ? variationsOf(liveSweep) : []), [liveSweep]);
  const view: Shown | null = useMemo(() => {
    if (liveTrials && liveSweep && liveRuns) return { sweep: liveSweep, runs: liveRuns, variations: liveVariations, trials: liveTrials, step: 0.1, about: null, summary: [], ranking: [], files: [] };
    if (!opened) return null;
    const { sweep, variations, trials, about, files, cpu, trace_step_s: step, summary = [], ranking = [] } = opened;
    return { sweep, runs: sweep.runs, variations, trials, step, about, summary, ranking, files, cpu };
  }, [liveTrials, liveSweep, liveRuns, liveVariations, opened]);

  // written into from the maker (a renamed routine's name): read again, or a save here would put
  // the old name back; the one on show too, unless it's being changed
  const { written } = props;
  const shownHere = useRef({ written, picked, dirty });
  shownHere.current = { ...shownHere.current, picked, dirty };
  useEffect(() => {
    if (shownHere.current.written === written) return;
    shownHere.current.written = written;
    api
      .sweeps()
      .then((found) => {
        setFile(found);
        const { picked, dirty } = shownHere.current;
        if (picked !== NEW && !dirty) choose(picked, found.sweeps);
      })
      .catch(() => {});
  }, [written, choose]);

  const save = async () => {
    if (!draft) return;
    const others = sweeps.filter((s) => s.name !== picked && s.name !== draft.name);
    const at = sweeps.findIndex((s) => s.name === picked);
    const next = at < 0 ? [...others, draft] : [...others.slice(0, at), draft, ...others.slice(at)];
    if (picked !== draft.name && sweeps.some((s) => s.name.toLowerCase() === draft.name.toLowerCase())) {
      setMessage({ text: `There's already a sweep named ${draft.name}.`, bad: true });
      return;
    }
    try {
      const result = await api.saveSweeps(next);
      setFile(result);
      props.onSaved(result.sweeps);
      setPicked(draft.name);
      setForm(sweepToForm(result.sweeps.find((s) => s.name === draft.name) ?? draft));
      setMessage({ text: `Saved in ${result.file}.`, bad: false });
    } catch (error) {
      setMessage({ text: `Couldn't save: ${(error as Error).message}`, bad: true });
    }
  };
  const remove = async () => {
    try {
      const result = await api.saveSweeps(sweeps.filter((s) => s.name !== picked));
      setFile(result);
      props.onSaved(result.sweeps);
      choose(result.sweeps[0]?.name ?? NEW, result.sweeps);
      setMessage({ text: `Deleted from ${result.file}.`, bad: false });
    } catch (error) {
      setMessage({ text: `Couldn't delete: ${(error as Error).message}`, bad: true });
    }
  };
  const run = async () => {
    if (!draft || "error" in asked) return;
    close();
    setProblem(await job.start({ kind: "sweep", sweep: draft, cpu: asked.cpu, cpu_limits: asked.cpu_limits, workers: workers ? Math.max(1, Math.floor(Number(workers))) : null }));
  };

  // the settings the chosen runs' programs say they read, to offer as the variables to vary:
  // what each said the last time it ran, or, for one that hasn't run here, what it says when
  // the server asks it (once: one that can't be asked isn't asked again)
  const programs = useMemo(() => programRuns(form.runs, props.configurations), [form.runs, props.configurations]);
  const [known, setKnown] = useState<ProgramSetting[]>([]);
  const refused = useRef(new Set<string>());
  useEffect(() => {
    let current = true;
    const said = async ({ program, robot, field }: (typeof programs)[number]): Promise<ProgramSetting[]> => {
      const last = await api.settings(program);
      if (last.known || !robot || refused.current.has(program)) return last.settings;
      const found = await api.findSettings({ robot, program, field });
      if (!found.known) refused.current.add(program);
      return found.settings;
    };
    Promise.all(programs.map((run) => said(run).catch(() => [] as ProgramSetting[]))).then((found) => {
      const byName = new Map<string, ProgramSetting>();
      for (const setting of found.flat()) if (!byName.has(setting.name)) byName.set(setting.name, setting);
      if (current) setKnown([...byName.values()]);
    });
    return () => {
      current = false;
    };
  }, [programs]);

  const runs = props.configurations.map((c) => c.name);
  const listed = runs.filter((name) => name.toLowerCase().includes(filter.trim().toLowerCase()));
  const set = (patch: Partial<SweepForm>) => {
    touched.current = true;
    setForm((f) => ({ ...f, ...patch }));
  };

  // logs to replay: offered once a chosen run follows a log; the workspace's that a run can
  // follow (an MCL log, a robot log with its code's pose), and the sweep's own that aren't
  // among them (a recorded run's, or one that's gone), to take out
  const replayers = useMemo(() => new Set(followers(props.configurations.map((c) => c.name), props.configurations)), [props.configurations]);
  const logs = useMemo(() => {
    const found = logsToFollow(props.workspace?.items ?? []);
    return [...found.mcl, ...found.robot];
  }, [props.workspace]);
  const otherLogs = form.follow.filter((path) => !logs.some((item) => item.path === path));
  const logOrder = [...logs.map((item) => item.path), ...otherLogs];
  const replaying = form.runs.some((name) => replayers.has(name)) || form.follow.length > 0;
  const toggleLog = (path: string) => set({ follow: form.follow.includes(path) ? form.follow.filter((p) => p !== path) : logOrder.filter((p) => p === path || form.follow.includes(p)) });

  return (
    <div className="page" data-testid="sweeps-page">
      <header className="page-head">
        <h1>Sweeps</h1>
        <p className="muted">
          Run saved runs many times over: once per value of the environment variables you vary and per seed, with the robot put down a little
          off its start each time, as a hand does. Each run is measured by how far the robot code's pose is from the truth. Sweeps are kept in{" "}
          <code>{file?.file ?? ".vexsim/sweeps.yaml"}</code>, results in <code>.vexsim/sweeps/</code>.
        </p>
      </header>
      {file?.error && <ProblemBox problem={{ error: file.error, issues: [] }} />}
      <div className="page-split">
        <div className="page-main">
          <section className="card" data-testid="sweep-editor">
            <div className="form-row">
              <label className="field wide">
                <span>Sweep</span>
                <select
                  value={picked}
                  onChange={(e) => {
                    touched.current = true;
                    choose(e.target.value, sweeps);
                  }}
                  data-testid="sweep-pick"
                >
                  {sweeps.map((s) => (
                    <option key={s.name} value={s.name}>
                      {s.name}
                    </option>
                  ))}
                  <option value={NEW}>New sweep…</option>
                </select>
              </label>
              <label className="field wide">
                <span>Name</span>
                <input value={form.name} onChange={(e) => set({ name: e.target.value })} maxLength={80} data-testid="sweep-name" />
              </label>
            </div>
            <label className="field">
              <span>Description</span>
              <input value={form.description} onChange={(e) => set({ description: e.target.value })} data-testid="sweep-description" />
            </label>
            <fieldset className="choices runs-choice">
              <legend>
                Saved runs <span className="muted small">({form.runs.length} of {runs.length})</span>
              </legend>
              <div className="choice-tools">
                <input placeholder="Filter" value={filter} onChange={(e) => setFilter(e.target.value)} aria-label="Filter the saved runs" />
                <button type="button" className="ghost small" onClick={() => set({ runs: [...new Set([...form.runs, ...listed])] })}>
                  All
                </button>
                <button type="button" className="ghost small" onClick={() => set({ runs: form.runs.filter((r) => !listed.includes(r)) })}>
                  None
                </button>
              </div>
              <div className="choice-list">
                {listed.map((name) => (
                  <label key={name} title={replayers.has(name) ? "It replays a log: pick the logs below" : undefined}>
                    <input
                      type="checkbox"
                      checked={form.runs.includes(name)}
                      onChange={() => set({ runs: form.runs.includes(name) ? form.runs.filter((r) => r !== name) : runs.filter((r) => r === name || form.runs.includes(r)) })}
                    />{" "}
                    {name}
                    {replayers.has(name) && <span className="muted small"> replays logs</span>}
                  </label>
                ))}
                {missing.map((name) => (
                  <label key={name} className="missing" title="Not in .vexsim/launch.yaml any more">
                    <input type="checkbox" checked onChange={() => set({ runs: form.runs.filter((r) => r !== name) })} /> {name} <span className="badge warning">not saved</span>
                  </label>
                ))}
              </div>
            </fieldset>
            {replaying && (
              <fieldset className="choices runs-choice" data-testid="sweep-logs">
                <legend>
                  Replay these logs{" "}
                  <span className="muted small">
                    ({form.follow.length} of {logOrder.length})
                  </span>
                </legend>
                <p className="muted small">
                  Each chosen run replays each log: a virtual driver drives the path the log records, through the program's driver control, from where the log starts until it
                  ends. Logs of one file name are told apart by their folders. A time limit shorter than the longest log is raised to cover it.
                </p>
                {logOrder.length === 0 ? (
                  <p className="muted small">This workspace has no logs to replay: an MCL log, or a robot log whose code logged its pose (vexsim_log::pose).</p>
                ) : (
                  <>
                    <div className="choice-tools">
                      <button type="button" className="ghost small" onClick={() => set({ follow: [...logOrder] })}>
                        All
                      </button>
                      <button type="button" className="ghost small" onClick={() => set({ follow: [] })}>
                        None
                      </button>
                    </div>
                    <div className="choice-list">
                      {logs.map((item) => {
                        const folder = item.path.slice(0, Math.max(0, item.path.length - item.name.length - 1));
                        const repeated = logs.some((other) => other !== item && other.name === item.name);
                        return (
                          <label key={item.path} title={`${item.path}\n${item.detail}`}>
                            <input type="checkbox" checked={form.follow.includes(item.path)} onChange={() => toggleLog(item.path)} /> {item.name}
                            {repeated && <span className="muted small"> in {folder || "the workspace"}</span>}
                          </label>
                        );
                      })}
                      {otherLogs.map((path) => {
                        const { label, problem } = otherLog(path, props.workspace?.items ?? []);
                        return (
                          <label key={path} className={problem ? "missing" : undefined} title={path}>
                            <input type="checkbox" checked onChange={() => toggleLog(path)} /> {label} {problem && <span className="badge warning">{problem}</span>}
                          </label>
                        );
                      })}
                    </div>
                  </>
                )}
                <RunLogPicker
                  runs={props.runs}
                  which={(file) => file.followable}
                  action="Replay it too"
                  logLabel="Its log"
                  none="That run's card has no log a run can follow"
                  about="A log a recorded run's code wrote to its card (an MCL log, or a robot log with its code's pose): replayed as the workspace's are."
                  onPick={(path) => !form.follow.includes(path) && set({ follow: [...form.follow, path] })}
                  testid="sweep-run-logs"
                />
              </fieldset>
            )}
            <fieldset className="vary">
              <legend>Vary environment variables</legend>
              {form.vary.map((row, i) => (
                <div className="form-row" key={i}>
                  <input placeholder="VARIABLE" value={row.key} onChange={(e) => set({ vary: form.vary.map((r, j) => (j === i ? { ...r, key: e.target.value } : r)) })} aria-label="Variable" data-testid="vary-key" list="vary-names" />
                  <input
                    className="grow"
                    placeholder={valuesHint(known.find((k) => k.name === row.key.trim()))}
                    value={row.values}
                    onChange={(e) => set({ vary: form.vary.map((r, j) => (j === i ? { ...r, values: e.target.value } : r)) })}
                    aria-label="Values"
                    title={'Separated by commas; a value with a comma of its own goes in quotes: "12,30"'}
                    data-testid="vary-values"
                  />
                  <button type="button" className="ghost small" onClick={() => set({ vary: form.vary.filter((_, j) => j !== i) })} aria-label="Remove">
                    ×
                  </button>
                </div>
              ))}
              <button type="button" className="ghost small" onClick={() => set({ vary: [...form.vary, { key: "", values: "" }] })} data-testid="vary-add">
                Add a variable
              </button>
              {/* the settings these runs' programs say they read: a variable's box offers them */}
              <datalist id="vary-names" data-testid="vary-names">
                {known.map((k) => (
                  <option key={k.name} value={k.name}>
                    {[k.group, k.label].filter(Boolean).join(": ") || k.name} (the code's: {k.value === "" ? "nothing" : k.value})
                  </option>
                ))}
              </datalist>
              {known.length > 0 && <span className="muted small"> {known.length} settings these runs' programs say they read are offered as you type a variable.</span>}
            </fieldset>
            <div className="form-row">
              <label className="field narrow-ish">
                <span>Seeds</span>
                <input type="number" min={1} max={1000} value={form.seeds} onChange={(e) => set({ seeds: e.target.value })} data-testid="sweep-seeds" />
              </label>
              <label className="field narrow-ish">
                <span>From seed</span>
                <input type="number" min={0} value={form.firstSeed} onChange={(e) => set({ firstSeed: e.target.value })} data-testid="sweep-first-seed" />
              </label>
              <fieldset className="start" title="How far off its start a hand puts the robot down: standard deviations">
                <legend>Placement error (σ)</legend>
                {(["x", "y", "heading"] as const).map((axis, i) => (
                  <label key={axis}>
                    {axis}
                    <input
                      type="number"
                      min={0}
                      step={0.1}
                      value={form.placement[i]}
                      onChange={(e) => set({ placement: form.placement.map((v, j) => (j === i ? e.target.value : v)) as [string, string, string] })}
                      data-testid={`sweep-placement-${axis}`}
                    />
                    {axis === "heading" ? "°" : "in"}
                  </label>
                ))}
              </fieldset>
              <label className="field narrow-ish" title="Each run stops after this long if its program hasn't finished">
                <span>Time limit (s)</span>
                <input type="number" min={1} max={3600} value={form.maxSeconds} onChange={(e) => set({ maxSeconds: e.target.value })} data-testid="sweep-seconds" />
              </label>
              <label className="field narrow-ish" title="Worker processes (default: all but one of this computer's cores, or half of them to measure Brain CPU)">
                <span>Workers</span>
                <input type="number" min={1} max={64} placeholder={String(poolWorkers("measuring" in asked && asked.measuring))} value={workers} onChange={(e) => setWorkers(e.target.value)} data-testid="sweep-workers" />
              </label>
            </div>
            {(picks.programs.length > 0 || cpu.mode !== "") && (
              <>
                <div className="cpu-fields">
                  <CpuFields
                    value={cpu}
                    onChange={setCpu}
                    limits={limits}
                    onLimits={setLimits}
                    saved={{ counted: picks.measured.length + picks.charged.length > 0 }}
                    runs={props.runs}
                    items={props.workspace?.items ?? []}
                    programs={picks.programs}
                    testid="sweep-cpu"
                  />
                </div>
                {cpuSaid && (
                  <p className="muted small" data-testid="sweep-cpu-note">
                    {cpuSaid}
                  </p>
                )}
              </>
            )}
            <div className="form-row actions-row">
              <span className={`small${draft && !waiting.length && !("error" in asked) ? " muted" : " bad"}`} data-testid="sweep-count">
                {"error" in checked ? checked.error : waiting.length ? waitingText(waiting) : "error" in asked ? asked.error : countText(checked.sweep)}
              </span>
              <span className="spacer" />
              {picked !== NEW &&
                (confirmDelete ? (
                  <>
                    <button type="button" className="danger" onClick={remove}>
                      Delete {picked}
                    </button>
                    <button type="button" onClick={() => setConfirmDelete(false)}>
                      Keep
                    </button>
                  </>
                ) : (
                  <button type="button" className="ghost" onClick={() => setConfirmDelete(true)}>
                    Delete
                  </button>
                ))}
              <button type="button" disabled={!dirty} onClick={() => choose(picked, sweeps)}>
                Revert
              </button>
              <button type="button" disabled={!draft || !dirty} onClick={save} data-testid="sweep-save">
                Save
              </button>
              {running ? (
                <button type="button" onClick={job.cancel}>
                  Cancel
                </button>
              ) : (
                <button type="button" className="primary" disabled={!draft || missing.length > 0 || waiting.length > 0 || "error" in asked} onClick={run} data-testid="sweep-run">
                  Run
                </button>
              )}
            </div>
            {message && (
              <p className={`small ${message.bad ? "bad" : "muted"}`} role={message.bad ? "alert" : undefined}>
                {message.text}
              </p>
            )}
            {problem && <ProblemBox problem={problem} />}
            {job.job && (job.job.state !== "succeeded" ? <JobStatus job={job.job} onCancel={job.cancel} unit="trials" /> : <JobLog job={job.job} />)}
          </section>
          {view && <SweepView shown={view} live={!!live && running} onWatch={props.onWatch} />}
        </div>
        <aside className="page-side card">
          <h2>Results</h2>
          <ResultList
            results={saved}
            shown={opened?.about.id ?? null}
            onOpen={(about) => {
              setMessage(null);
              open(about.id);
            }}
            onKeep={async (about, kept) => {
              try {
                const changed = await api.keepResult("sweeps", about.id, kept);
                setSaved((list) => list.map((a) => (a.id === changed.id ? changed : a)));
              } catch (error) {
                setMessage({ text: `Couldn't keep that sweep's result: ${(error as Error).message}`, bad: true });
              }
            }}
            onDelete={async (about) => {
              await api.deleteResult("sweeps", about.id).catch(() => {});
              gone(about.id);
              loadSaved();
            }}
            empty="Sweeps you run are kept here: the newest 20, and any you keep."
          />
        </aside>
      </div>
    </div>
  );
}

/** A saved sweep as the form would give it back (for telling whether the form changed). */
function formToSweepOf(sweep: Sweep): Sweep | null {
  const checked = formToSweep(sweepToForm(sweep));
  return "sweep" in checked ? checked.sweep : null;
}

function SweepView(props: { shown: Shown; live: boolean; onWatch: (trial: SweepTrial, name: string) => Promise<void> }) {
  const { sweep, runs, variations, trials, step, about, summary, ranking, files } = props.shown;
  const labels = useMemo(() => variations.map((v) => v.label), [variations]);
  const table = useMemo(() => sweepTable(trials, runs, labels), [trials, runs, labels]);
  const seeds = useMemo(() => seedsOf(trials), [trials]);
  const [seed, setSeed] = useState<number | null>(null);
  const shownSeed = seed !== null && seeds.includes(seed) ? seed : (seeds[0] ?? sweep.first_seed ?? 0);
  const { charts, top } = useMemo(() => traceCharts(trials, runs, labels, shownSeed, step), [trials, runs, labels, shownSeed, step]);
  const yRange = useMemo((): [number, number] => [0, top], [top]);
  const [watching, setWatching] = useState<number | null>(null);
  const varied = labels.length > 1;
  const sorted = useMemo(() => [...trials].sort((a, b) => a.index - b.index), [trials]);
  const failed = useMemo(() => failures(trials, varied), [trials, varied]);
  const countFailed = failed.reduce((n, reason) => n + reason.trials.length, 0);

  const watch = async (trial: SweepTrial) => {
    setWatching(trial.index);
    try {
      await props.onWatch(trial, trialName(trial, varied));
    } finally {
      setWatching(null);
    }
  };

  return (
    <section className="card" data-testid="sweep-result">
      <header className="result-head">
        <h2>{sweep.name}</h2>
        <span className="muted small">{about ? `${when(about.created)} · ${about.summary}` : props.live ? `running: ${trials.length} of ${trialCount(sweep)} trials done` : ""}</span>
        <span className="spacer" />
        {about &&
          [...files, "result.json"].map((name) => (
            <FileLink key={name} className="button" href={api.resultFileUrl("sweeps", about.id, name)} name={name} title={FILE_TITLES[name]}>
              {name}
            </FileLink>
          ))}
      </header>
      <p className="muted small">
        Position error between the robot code's pose and the truth (inches): mean / max / at the end, averaged over the seeds
        {varied ? "; the lowest mean in each row in bold" : ""}.
      </p>
      <div className="table-scroll">
        <table className="data sweep-table" data-testid="sweep-table">
          <thead>
            <tr>
              <th>Saved run</th>
              <th className="num">Time (s)</th>
              {labels.map((label, i) => (
                <th key={label} className="num">
                  {i < 8 && <span className="dot" style={{ background: `var(--series-${i + 1})` }} aria-hidden="true" />}
                  {label}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {table.map((row) => (
              <tr key={row.run}>
                <td>{row.run}</td>
                <td className="num">{fixed(row.seconds, 1)}</td>
                {row.cells.map((cell, i) => (
                  <td key={labels[i]} className={`num${row.best === i ? " best" : ""}`}>
                    {cell.trials === 0 ? (
                      <span className="muted">…</span>
                    ) : (
                      <>
                        {fixed(cell.mean, 2)} / {fixed(cell.max, 2)} / {fixed(cell.final, 2)}
                        {cell.unfinished > 0 && (
                          <span className="muted small">
                            {" "}
                            ({cell.unfinished} unfinished{cell.failed > 0 && `, ${cell.failed} failed`})
                          </span>
                        )}
                      </>
                    )}
                  </td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      <EndTable summary={summary} runs={runs} labels={labels} />
      {failed.length > 0 && (
        <div className="problem" role="alert" data-testid="sweep-failed">
          <strong>
            <span aria-hidden="true">⚠</span> {countFailed} trial{countFailed === 1 ? "" : "s"} failed
          </strong>
          <ul>
            {failed.map(({ error, trials: names }) => (
              <li key={error}>
                {names.slice(0, 6).join("; ")}
                {names.length > 6 && ` and ${names.length - 6} more`}: {error}
              </li>
            ))}
          </ul>
        </div>
      )}
      {props.shown.cpu && <CpuBudget result={props.shown.cpu} />}
      {ranking.length > 1 && <Ranking sweep={sweep} ranking={ranking} />}
      <RoutineSteps sweep={sweep} runs={runs} labels={labels} summary={summary} />
      <div className="form-row">
        <h3>Error over time</h3>
        <label className="field narrow-ish inline">
          <span>Seed</span>
          <select value={shownSeed} onChange={(e) => setSeed(Number(e.target.value))} data-testid="sweep-seed">
            {seeds.map((s) => (
              <option key={s} value={s}>
                {s}
              </option>
            ))}
          </select>
        </label>
      </div>
      <div className="charts small-multiples" data-testid="sweep-charts">
        {charts.map((c) => (
          <LineChart key={c.id} title={c.title} unit={c.unit} x={c.x} xUnit="s" series={c.series} digits={2} yRange={yRange} sync="sweep" height={140} />
        ))}
      </div>
      <details className="trials">
        <summary>
          Every trial ({trials.length}){" "}
          <span className="muted small">
            — watch one on the field: {watchText(trials, props.shown.cpu)}
          </span>
        </summary>
        <div className="table-scroll">
          <table className="data" data-testid="sweep-trials">
            <thead>
              <tr>
                <th>Saved run</th>
                {varied && <th>Variation</th>}
                <th className="num">Seed</th>
                <th>Finished</th>
                <th className="num">Time (s)</th>
                <th className="num">Mean (in)</th>
                <th className="num">Max (in)</th>
                <th className="num">Final (in)</th>
                <th className="num">Max heading (°)</th>
                <th>
                  <span className="visually-hidden">Watch</span>
                </th>
              </tr>
            </thead>
            <tbody>
              {sorted.map((t) => (
                <tr key={t.index}>
                  <td>{t.run}</td>
                  {varied && <td>{t.variation}</td>}
                  <td className="num">{t.seed}</td>
                  <td>{t.error ? <span className="bad" title={t.error}>failed</span> : t.finished ? "yes" : "no"}</td>
                  <td className="num">{fixed(t.seconds, 1)}</td>
                  <td className="num">{fixed(t.mean_in, 2)}</td>
                  <td className="num">{fixed(t.max_in, 2)}</td>
                  <td className="num">{fixed(t.final_in, 2)}</td>
                  <td className="num">{fixed(t.max_deg, 1)}</td>
                  <td>
                    <button type="button" className="small" disabled={watching !== null} onClick={() => watch(t)} data-testid="watch-trial">
                      {watching === t.index ? "Starting…" : "Watch"}
                    </button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </details>
    </section>
  );
}

/** A sweep's variations, best first: by how far the code's position was from the truth over
 * every run and seed (vexsim/app/sweeps.py's ``rank``, as `vexsim sweep` prints it). One without
 * a position in a trial that another has one in comes last, without a place. */
function Ranking(props: { sweep: Sweep; ranking: SweepRank[] }) {
  const { sweep, ranking } = props;
  const failed = ranking.some((r) => r.failed > 0);
  return (
    <>
      <h3>Ranked</h3>
      <p className="muted small">
        The variations, best first by how far the robot code's position was from the truth on average, each over its {ranking[0].trials} trial{ranking[0].trials === 1 ? "" : "s"} ({ranking[0].runs} saved run
        {ranking[0].runs === 1 ? "" : "s"}). “Lost” counts the trials in which it was over 6 in off at some point.
        {ranking.some((r) => r.missed) && " One with no result in a trial that another has one in isn't ranked: it may have failed on the hard ones."}
      </p>
      <div className="table-scroll">
        <table className="data" data-testid="sweep-ranking">
          <thead>
            <tr>
              <th className="num">#</th>
              <th>{rankColumn(sweep)}</th>
              <th className="num">On average (in)</th>
              <th className="num">At the end (in)</th>
              <th className="num">At worst (in)</th>
              <th className="num">Lost</th>
              {failed && <th className="num">Failed</th>}
            </tr>
          </thead>
          <tbody>
            {ranking.map((r, i) => (
              <tr key={r.variation}>
                <td className="num">{r.missed ? "–" : i + 1}</td>
                <td className={i === 0 && !r.missed && r.mean_in !== null ? "best" : ""}>
                  {r.variation}
                  {!!r.missed && <span className="muted small"> no result in {r.missed} trial{r.missed === 1 ? "" : "s"} others have</span>}
                </td>
                {r.mean_in === null ? (
                  <td colSpan={4} className="muted">
                    its code reported no position
                  </td>
                ) : (
                  <>
                    <td className={`num${i === 0 && !r.missed ? " best" : ""}`}>{fixed(r.mean_in, 2)}</td>
                    <td className="num">{fixed(r.final_in, 2)}</td>
                    <td className="num">{fixed(r.max_in, 2)}</td>
                    <td className="num">{lostText(r)}</td>
                  </>
                )}
                {failed && <td className="num">{r.failed}</td>}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </>
  );
}

/** A unit after its number: inches apart from it, degrees against it. */
function unitText(unit: "in" | "°"): string {
  return unit === "in" ? " in" : "°";
}

/** How the routine went over a sweep's trials: its autonomous period, and each step (a
 * route's, or the motions the robot code reported) against where the robot really was. One
 * saved run at a time, a column for each variation; one variation's steps in full below. */
/** Where the robot code thought the robot was at the end, over the trials: mean / p95 / max, as
 * `vexsim sweep` prints it for each run and variation (the table above has the means). */
function EndTable(props: { summary: SweepSummary[]; runs: string[]; labels: string[] }) {
  const rows = useMemo(() => endRows(props.summary, props.runs, props.labels), [props.summary, props.runs, props.labels]);
  if (!rows.length) return null;
  return (
    <>
      <p className="muted small">At the end: how far the robot code's position was from the truth (inches), mean / p95 / max over the trials, and the trials it was lost in (over 6 in off at some point).</p>
      <div className="table-scroll">
        <table className="data sweep-table" data-testid="sweep-end">
          <thead>
            <tr>
              <th>Saved run</th>
              {props.labels.map((label) => (
                <th key={label} className="num">
                  {label}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {rows.map((row) => (
              <tr key={row.run}>
                <td>{row.run}</td>
                {row.cells.map((cell, i) => (
                  <td key={props.labels[i]} className="num">
                    {cell}
                  </td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </>
  );
}

function RoutineSteps(props: { sweep: Sweep; runs: string[]; labels: string[]; summary: SweepSummary[] }) {
  const { sweep, labels, summary } = props;
  const runs = useMemo(() => runsWithSteps(summary, props.runs), [summary, props.runs]);
  const [picked, setPicked] = useState<string | null>(null);
  const [detailed, setDetailed] = useState<string | null>(null);
  const run = picked !== null && runs.includes(picked) ? picked : runs[0];
  const rows = useMemo(() => (run === undefined ? [] : stepRows(summary, run, labels)), [summary, run, labels]);
  if (run === undefined) return null;
  const varied = labels.length > 1;
  const groups = labels.map((label) => summary.find((g) => g.run === run && g.variation === label) ?? null);
  const detail = detailed !== null && labels.includes(detailed) ? detailed : labels[0];
  const steps = groups[labels.indexOf(detail)]?.steps ?? [];
  const cell = (step: StepSummary | null, best: boolean) => {
    const off = step && stepOff(step);
    if (!step) return <span className="muted">–</span>;
    const digits = off?.unit === "in" ? 2 : 1;
    return (
      <>
        <span className={best ? "best" : ""}>{off ? `${off.spread.mean.toFixed(digits)} / ${off.spread.max.toFixed(digits)}${unitText(off.unit)}` : "–"}</span>
        {!endedWell(step) && <div className="muted small">{resultsText(step.results)}</div>}
      </>
    );
  };
  return (
    <>
      <div className="form-row">
        <h3>The routine, step by step</h3>
        {runs.length > 1 && (
          <label className="field inline">
            <span>Saved run</span>
            <select value={run} onChange={(e) => setPicked(e.target.value)} data-testid="sweep-steps-run">
              {runs.map((name) => (
                <option key={name} value={name}>
                  {name}
                </option>
              ))}
            </select>
          </label>
        )}
      </div>
      <div className="table-scroll">
        <table className="data sweep-periods" data-testid="sweep-periods">
          <thead>
            <tr>
              {varied && <th>{rankColumn(sweep)}</th>}
              <th className="num">Autonomous (s): mean / p95 / max</th>
              <th className="num">Past its time</th>
              <th className="num">Clear of the perimeter at its end</th>
              <th className="num">Nearest wall (in)</th>
              <th className="num">Clear at 15 s</th>
              <th className="num">Crossed line</th>
              <th className="num">Toggle / loader contacts</th>
              <th className="num">Lost</th>
            </tr>
          </thead>
          <tbody>
            {groups.map((g, i) =>
              g === null ? null : (
                <tr key={labels[i]}>
                  {varied && <td>{labels[i]}</td>}
                  <td className="num">{spreadText(g.autonomous_s)}</td>
                  <td className="num">{g.autonomous_s ? `${g.late} of ${g.autonomous_s.n} (${fixed(g.autonomous_limit_s, 0)} s)` : "–"}</td>
                  <td className="num">{g.perimeter_checked ? `${g.perimeter_clear} of ${g.perimeter_checked}` : "–"}</td>
                  <td className="num">{g.perimeter_gap_in ? fixed(g.perimeter_gap_in.min, 2) : "–"}</td>
                  <td className="num">{g.awp_checked ? g.awp_perimeter_clear + " of " + g.awp_checked : "–"}</td>
                  <td className="num">{g.line_checked ? g.line_crossed + " of " + g.line_checked : "–"}</td>
                  <td className="num">{g.toggle_contact ?? "–"} / {g.loader_contact ?? "–"}</td>
                  <td className="num">{g.estimated ? lostText(g) : "–"}</td>
                </tr>
              ),
            )}
          </tbody>
        </table>
      </div>
      {rows.length > 0 && (
        <>
          <p className="muted small">
            Each step's end over the trials: how far the robot really was from the step's target, mean / worst (for a turn, in degrees)
            {varied ? "; the nearest on average in bold" : ""}. Where a step didn't always end as a motion should, how it ended is beside it.
          </p>
          <div className="table-scroll">
            <table className="data sweep-table" data-testid="sweep-steps">
              <thead>
                <tr>
                  <th className="num">#</th>
                  <th>Step</th>
                  {labels.map((label) => (
                    <th key={label} className="num">
                      {label}
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody>
                {rows.map((row) => (
                  <tr key={row.number}>
                    <td className="num">{row.number}</td>
                    <td>{row.label}</td>
                    {row.cells.map((step, i) => (
                      <td key={labels[i]} className="num">
                        {cell(step, row.best === i)}
                      </td>
                    ))}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          <details className="steps-full" data-testid="sweep-step-details">
            <summary>
              Each step in full <span className="muted small">— when it ended, how long it took, what the code believed, how fast the robot still moved</span>
            </summary>
            {varied && (
              <label className="field inline">
                <span>{rankColumn(sweep)}</span>
                <select value={detail} onChange={(e) => setDetailed(e.target.value)} data-testid="sweep-steps-variation">
                  {labels.map((label) => (
                    <option key={label} value={label}>
                      {label}
                    </option>
                  ))}
                </select>
              </label>
            )}
            <div className="table-scroll">
              <table className="data" data-testid="sweep-steps-full">
                <thead>
                  <tr>
                    <th className="num">#</th>
                    <th>Step</th>
                    <th className="num">Ended (s)</th>
                    <th className="num">Took (s)</th>
                    <th className="num">Really off: mean / p95 / max</th>
                    <th className="num">It thought</th>
                    <th className="num">Still moving (in/s)</th>
                    <th>How it ended</th>
                  </tr>
                </thead>
                <tbody>
                  {steps.map((step) => {
                    const off = stepOff(step);
                    const notes = stepNotes(step);
                    return (
                      <tr key={step.number}>
                        <td className="num">{step.number}</td>
                        <td>{step.label}</td>
                        <td className="num">{step.ended_s ? fixed(step.ended_s.mean, 2) : "–"}</td>
                        <td className="num">{step.duration_s ? fixed(step.duration_s.mean, 2) : "–"}</td>
                        <td className="num">{off ? `${spreadText(off.spread, off.unit === "in" ? 2 : 1)}${unitText(off.unit)}` : "–"}</td>
                        <td className="num">{stepBelieved(step)}</td>
                        <td className="num">{step.exit_speed_in_s ? fixed(step.exit_speed_in_s.mean, 1) : "–"}</td>
                        <td>
                          {resultsText(step.results)}
                          {notes.length > 0 && <span className="muted small"> ({notes.join("; ")})</span>}
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          </details>
        </>
      )}
    </>
  );
}
