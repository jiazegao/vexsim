import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api } from "../../api";
import { isSerialPort, newSession, workersOf } from "../../calibration";
import { FileLink } from "../../components/FileLink";
import { JobStatus, ProblemBox } from "../../components/JobPanel";
import { Snippet } from "../../components/Snippet";
import type { Step } from "../../components/Steps";
import { Steps } from "../../components/Steps";
import { isActive, latest, useJob } from "../../jobs";
import type { CalibrationProgram, CalibrationSessionState, HeldLogs, MissingTest, ProgramPlan, RunProblem, RunRecord, SessionReport, SessionRun, WorkspaceInfo, WorkspaceItem } from "../../protocol";
import { DriveToRoute } from "./DriveToRoute";
import type { ApplyFit } from "./HardwareTests";
import { HardwareTests } from "./HardwareTests";
import { GUIDE, SESSION_STEPS, sessionSteps } from "./steps";
import { WorkersField } from "./WorkersField";

const PROGRAM = "calibration/vexsim_calibration"; // where the guide puts the program
const PRACTICE = "calibration/practice";
const REPORT_FILES = ["report.md", "changes.yaml"]; // a fit's, in the session's report/

function pad(n: number): string {
  return String(n).padStart(2, "0");
}

/** Today, as a session's folder is named (calibration/2026-11-07). */
export function todaysSession(): string {
  const d = new Date();
  return `calibration/${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}`;
}

/** A value as the report gives it: four figures, or "—". */
export function figure(value: number | null | undefined): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return "—";
  if (value === 0) return "0";
  return Math.abs(value) >= 100 ? value.toFixed(0) : String(+value.toPrecision(4));
}

function problemOf(error: unknown): RunProblem {
  return { error: (error as Error).message, issues: [] };
}

/** A calibration session in the app, as the guide goes (docs/calibration_guide.md): the robot and
 * field, the plan and its program, the session's logs (from the card, a folder, USB, or a practice in
 * vexsim), each test's runs, and the fit with its report, to apply to the robot's config. */
export function SessionPanel(props: {
  workspace: WorkspaceInfo | null;
  runs: RunRecord[]; // the recorded runs
  robot: string;
  onRobot: (path: string, byDefault?: boolean) => void;
  session: string;
  onSession: (path: string) => void;
  onApplySession: (config: string, session: string, fit?: ApplyFit) => void;
  onDriveToRoute: (route: string, values: Record<string, number>) => void; // the fitted drive model, into a route
  onQuickFit: (log: string) => void; // a run's log, on the Quick fit tab
  onEdit: (path: string) => void;
  onPlayLog: (path: string) => void;
  onRescan: () => void;
  guide: (doc: string, at?: string | null) => { href: string; go: () => void }; // a link into the guide
}) {
  const items = props.workspace?.items ?? [];
  const robots = useMemo(() => items.filter((i) => i.kind === "robot"), [items]);
  const fields = useMemo(() => items.filter((i) => i.kind === "field" && !i.problem), [items]);
  const sessions = useMemo(() => items.filter((i) => i.kind === "calsession"), [items]);
  const robot = props.robot || robots.find((r) => !r.problem)?.path || "";
  const robotItem = robots.find((r) => r.path === robot) ?? null;
  const session = props.session || todaysSession();
  const { onRobot, onSession, onRescan } = props;
  useEffect(() => {
    if (robot && !props.robot) onRobot(robot, true);
  }, [robot, props.robot, onRobot]);

  const [field, setField] = useState("");
  const [folder, setFolder] = useState(PROGRAM);
  const [margin, setMargin] = useState("6");
  const [workers, setWorkers] = useState(""); // "": vexsim's own number
  const [force, setForce] = useState(false); // write over another program's src/main.cpp
  const [confirming, setConfirming] = useState(false); // ...once asked if that's meant
  const [program, setProgram] = useState<CalibrationProgram | null>(null);
  const [programProblem, setProgramProblem] = useState<RunProblem | null>(null);
  const [state, setState] = useState<CalibrationSessionState | null>(null);
  const [sessionProblem, setSessionProblem] = useState<RunProblem | null>(null);
  const [collectFrom, setCollectFrom] = useState("");
  const [port, setPort] = useState(""); // Over USB's: "" the one PROS finds
  const [collected, setCollected] = useState<string[] | null>(null);
  const [elsewhere, setElsewhere] = useState<{ from: string | null; held: HeldLogs[] } | null>(null); // logs an earlier session has
  const [practiceTests, setPracticeTests] = useState<string[] | null>(null); // null: every one
  const [unlike, setUnlike] = useState(true);
  const [practicePath, setPracticePath] = useState(PRACTICE);
  const [version, setVersion] = useState(0); // the plan's maps and the report's plots, drawn again
  const [busy, setBusy] = useState(false);
  const [fitWorkers, setFitWorkers] = useState(""); // "": vexsim's own number

  // the session's field: the one its logs name, else the first
  const named = state?.field ? fields.find((f) => f.name === state.field)?.path : undefined;
  const fieldPath = field || named || fields[0]?.path || "";

  // Answers can come in another order than they were asked for, and after another session, robot or
  // folder is picked: the last one asked for is the one shown, and a change's (logs collected, a
  // run left out) only while the session it changed is still the one picked
  const asked = useRef({ program: 0, session: 0 });
  const picked = useRef("");
  picked.current = `${session}\n${robot}`;
  const loadProgram = useCallback(async () => {
    const mine = ++asked.current.program;
    setForce(false);
    setConfirming(false);
    if (!folder.trim()) return setProgram(null);
    const found = await api.calibrationProgram(folder.trim(), robot).catch((error) => ({ problem: problemOf(error) }));
    if (mine !== asked.current.program) return;
    if ("ok" in found) setProgram(found.ok);
    else setProgram(null);
  }, [folder, robot]);
  useEffect(() => {
    loadProgram();
  }, [loadProgram]);

  const loadSession = useCallback(async () => {
    const mine = ++asked.current.session;
    const found = await api.calibrationSession(session, robot).catch((error) => ({ problem: problemOf(error) }));
    if (mine !== asked.current.session) return;
    if ("ok" in found) {
      setState(found.ok);
      setSessionProblem(null);
    } else {
      setState(null);
      setSessionProblem(found.problem);
    }
  }, [session, robot]);
  useEffect(() => {
    setCollected(null);
    setElsewhere(null);
    loadSession();
  }, [loadSession]);
  // a session joins the list with its first logs, though more are still coming (over USB)
  const unlisted = state?.exists ? (sessions.some((s) => s.path === state.path) ? "" : state.path) : "";
  useEffect(() => {
    if (unlisted) onRescan();
  }, [unlisted]); // eslint-disable-line react-hooks/exhaustive-deps -- once for each: the list may leave it out

  const programJob = useJob((ended) => {
    loadProgram();
    setVersion((v) => v + 1);
    if (ended.state === "succeeded") onRescan();
  });
  const practiceJob = useJob((ended) => {
    if (ended.state === "succeeded") {
      onSession(practicePath);
      onRescan();
    }
    loadSession();
  });
  const usbJob = useJob(() => {
    loadSession();
    onRescan();
  });
  const fitJob = useJob(() => {
    loadSession();
    setVersion((v) => v + 1);
    onRescan();
  });
  // how a fit or a USB listener of another session ended says nothing of this one
  const ended = useRef([fitJob, usbJob]);
  ended.current = [fitJob, usbJob];
  useEffect(() => {
    for (const job of ended.current) if (!isActive(job.job?.state)) job.clear();
  }, [session]);
  const followProgram = programJob.follow;
  const followPractice = practiceJob.follow;
  const followUsb = usbJob.follow;
  const followFit = fitJob.follow;
  useEffect(() => {
    // pick up jobs that were running when the page was reloaded
    api
      .jobs()
      .then((jobs) => {
        for (const [kind, follow] of [
          ["calibration_program", followProgram],
          ["calibration_plan", followProgram],
          ["calibration_practice", followPractice],
          ["calibration_usb", followUsb],
          ["calibration_fit", followFit],
        ] as const) {
          const running = latest(jobs, kind, true);
          if (running) follow(running.id);
        }
      })
      .catch(() => {});
  }, [followProgram, followPractice, followUsb, followFit]);
  // while listening over USB, each log shows as it comes
  const usbLines = usbJob.job?.log.length ?? 0;
  useEffect(() => {
    if (usbLines > 1) loadSession();
  }, [usbLines, loadSession]);

  const planned = { robot, field: fieldPath, folder: folder.trim(), margin: margin.trim() === "" ? 6 : Number(margin), workers: workersOf(workers) };
  const writeProgram = async () => {
    if (force && !confirming) return setConfirming(true); // (asked first: that main.cpp is lost)
    setConfirming(false);
    setProgramProblem(await programJob.start({ kind: "calibration_program", ...planned, force }));
  };
  const planOnly = async () => {
    setProgramProblem(await programJob.start({ kind: "calibration_plan", ...planned }));
  };
  const practice = async () => {
    const tests = practiceTests ?? program?.plan?.tests.map((t) => t.key) ?? null;
    setSessionProblem(
      await practiceJob.start({ kind: "calibration_practice", robot, field: fieldPath, program: folder.trim(), session: practicePath.trim(), tests, unlike }),
    );
  };
  const collect = async (from: string | null, again = false) => {
    const about = picked.current;
    setBusy(true);
    setCollected(null);
    setElsewhere(null);
    try {
      const found = await api.collectSession(session, from, robot, again);
      if ("ok" in found) onRescan();
      if (about !== picked.current) return;
      if ("problem" in found) setSessionProblem(found.problem);
      else {
        asked.current.session++; // (one still being read is from before them)
        setState(found.ok.state);
        setSessionProblem(null);
        const head = `${found.ok.added} new run${found.ok.added === 1 ? "" : "s"} from ${found.ok.card}`;
        setCollected([head, ...found.ok.messages]);
        if (found.ok.elsewhere.length) setElsewhere({ from, held: found.ok.elsewhere });
        if (!props.session) onSession(session);
      }
    } catch (error) {
      if (about === picked.current) setSessionProblem(problemOf(error));
    } finally {
      setBusy(false);
    }
  };
  const listen = async () => {
    setSessionProblem(await usbJob.start({ kind: "calibration_usb", session, port: port.trim() || null }));
    if (!props.session) onSession(session);
  };
  const fit = async () => {
    setSessionProblem(await fitJob.start({ kind: "calibration_fit", robot, session, field: fieldPath || null, workers: workersOf(fitWorkers) }));
  };
  const setUse = async (run: SessionRun, use: boolean) => {
    const about = picked.current;
    const found = await api.setRunUse(session, run.file, use, robot).catch((error) => ({ problem: problemOf(error) }));
    if (about !== picked.current) return;
    if ("ok" in found) {
      asked.current.session++;
      setState(found.ok);
    } else setSessionProblem(found.problem);
  };

  // a session of its own, and its folder's name in hand: the page looks the same until it has logs
  const folderField = useRef<HTMLInputElement>(null);
  const startNew = () => {
    const filling = isActive(usbJob.job?.state) ? String(usbJob.job?.params.session ?? "") : "";
    onSession(newSession(todaysSession(), sessions.map((s) => s.path), filling));
    folderField.current?.focus();
  };

  const plan = program?.plan ?? null;
  // the five steps, each done, next or to do, with a way to its card and to its section of the guide
  const states = sessionSteps(robot, fieldPath, plan, state, program?.written ?? false, !!program?.again);
  const steps: Step[] = SESSION_STEPS.map((step, i) => ({
    key: step.key,
    title: step.title,
    state: states[i].state,
    detail: states[i].detail,
    more: { label: "In the guide", ...props.guide(GUIDE, step.at) },
    onPick: () => document.querySelector(`[data-testid="${step.card}"]`)?.scrollIntoView({ behavior: "smooth", block: "start" }),
  }));
  const writing = isActive(programJob.job?.state);
  const lastPlan = programJob.job;
  const wrote = lastPlan?.state === "succeeded" && Array.isArray(lastPlan.result?.wrote) ? (lastPlan.result.wrote as { path: string; state: string }[]) : [];
  const listening = isActive(usbJob.job?.state);
  const portProblem = port.trim() && !isSerialPort(port.trim()) ? "a port is named COM5, /dev/ttyACM0 or /dev/cu.usbmodem1101" : null;
  const practicing = isActive(practiceJob.job?.state);
  const fitting = isActive(fitJob.job?.state);

  return (
    <div className="page-split" data-testid="session-panel">
      <div className="page-main">
        <Steps steps={steps} label="The session, step by step" testid="session-steps" />
        <section className="card" data-testid="session-setup">
          <h2>1. The robot and the field</h2>
          <p className="muted small">
            The tests measure what a ruler can't, and build on what the robot's config already says: describe it carefully first (its weight,
            outline, wheels and sensors), and check the field's config against your field (the guide's section 3).
          </p>
          <div className="form-row">
            <label className="field grow">
              <span>Robot</span>
              <select value={robot} onChange={(e) => props.onRobot(e.target.value)} data-testid="session-robot">
                {robots.length === 0 && <option value="">No robot configs in this workspace</option>}
                {robots.map((r) => (
                  <option key={r.path} value={r.path} disabled={!!r.problem}>
                    {r.name} ({r.path})
                  </option>
                ))}
              </select>
            </label>
            <button type="button" className="small" disabled={!robot} onClick={() => props.onEdit(robot)} data-testid="session-edit-robot">
              Edit
            </button>
            <label className="field grow">
              <span>Field, with its elements where they'll be</span>
              <select value={fieldPath} onChange={(e) => setField(e.target.value)} data-testid="session-field">
                {fields.length === 0 && <option value="">No field configs in this workspace</option>}
                {fields.map((f) => (
                  <option key={f.path} value={f.path}>
                    {f.name} ({f.path})
                  </option>
                ))}
              </select>
            </label>
            <button type="button" className="small" disabled={!fieldPath} onClick={() => props.onEdit(fieldPath)}>
              Edit
            </button>
          </div>
          {robotItem?.problem && <ProblemBox problem={{ error: `${robotItem.path}: ${robotItem.problem}`, issues: [] }} />}
        </section>

        <section className="card" data-testid="session-program">
          <h2>2. Plan the session, and write its program</h2>
          <p className="muted small">
            vexsim simulates each driving test many times, as the robot might really be, and finds a spot on the field where every run stays clear
            of the walls and the elements. Then it writes the program for the robot and that plan into a PROS project of its own, for a spare slot
            on the brain. Same as <code>vexsim calibration program</code>; <i>Plan only</i> writes the plan alone, into the folder's{" "}
            <code>plan/</code>, to try a field's config or the room first (<code>vexsim calibration plan</code>).
          </p>
          <div className="form-row">
            <label className="field grow">
              <span>The program's folder (a PROS project)</span>
              <input value={folder} onChange={(e) => setFolder(e.target.value)} spellCheck={false} data-testid="program-folder" />
            </label>
            <label className="field narrow-ish" title="Room to keep between each test and the walls and elements">
              <span>Room (in)</span>
              <input type="number" min={1} max={24} step={0.5} value={margin} onChange={(e) => setMargin(e.target.value)} placeholder="6" data-testid="program-margin" />
            </label>
            <WorkersField value={workers} onChange={setWorkers} testid="program-workers" />
            <span className="spacer" />
            {writing ? (
              <button type="button" onClick={programJob.cancel}>
                Cancel
              </button>
            ) : (
              <>
                <button
                  type="button"
                  disabled={!robot || !fieldPath || !folder.trim() || !!program?.written}
                  onClick={planOnly}
                  title={program?.written ? "The program here was written with its plan: plan and write it again, or plan in another folder" : "The plan and its maps, without the program"}
                  data-testid="program-plan"
                >
                  Plan only
                </button>
                <button type="button" className="primary" disabled={!robot || !fieldPath || !folder.trim()} onClick={writeProgram} data-testid="program-write">
                  {program?.written ? "Plan and write it again" : "Plan and write the program"}
                </button>
              </>
            )}
          </div>
          <ProblemBox problem={programProblem} />
          {programJob.job && programJob.job.state !== "succeeded" && <JobStatus job={programJob.job} onCancel={programJob.cancel} />}
          {/* (only main.cpp in the way: code of its own beside it, the program never goes over) */}
          {program?.other_main && program.other_code.length === 0 && programJob.job?.kind === "calibration_program" && programJob.job.state === "failed" && !writing && (
            <label className="check" title="The calibration program goes in a project of its own: this writes it over the program that's there" data-testid="program-force">
              <input type="checkbox" checked={force} onChange={(e) => setForce(e.target.checked)} /> Write over its src/main.cpp
            </label>
          )}
          {confirming && (
            <div className="editor-ask bad" role="alertdialog" aria-label="Write over its src/main.cpp" data-testid="program-confirm">
              Write the calibration program over {program?.folder ?? folder}/src/main.cpp? The code in it now is lost.
              <button type="button" className="small danger" onClick={writeProgram} data-testid="program-confirm-write">
                Write over it
              </button>
              <button type="button" className="small" onClick={() => setConfirming(false)}>
                Cancel
              </button>
            </div>
          )}
          {wrote.length > 0 && (
            <details className="small" data-testid="program-wrote">
              <summary>What it wrote ({wrote.length} files)</summary>
              <ul className="files">
                {wrote.map((f) => (
                  <li key={f.path}>
                    <code>{f.path}</code> <span className="badge">{f.state}</span>
                  </li>
                ))}
              </ul>
            </details>
          )}
          {program?.again && !writing && (
            <div className="problem" role="alert" data-testid="program-again">
              <strong>Write this program again before you run a session.</strong> {program.again} Then build it and put it on the robot again.
            </div>
          )}
          {program?.written && <ProgramSteps program={program} />}
          {plan && program && <PlanView plan={plan} files={program.plan_files} version={version} />}
        </section>

        <section className="card" data-testid="session-collect">
          <h2>3. Run the session, and collect its logs</h2>
          <p className="muted small">
            Run each test from the program's menu on the robot, in order (the guide's section 5): each saves a log to the brain's SD card. Then put the
            card in this computer and collect them into the session's folder: every calibration log on the card, but those that another session
            in the same folder has already. Same as <code>vexsim calibration collect</code>.
          </p>
          <div className="form-row">
            <label className="field grow">
              <span>The session's folder</span>
              <input ref={folderField} list="calibration-sessions" value={session} onChange={(e) => props.onSession(e.target.value)} spellCheck={false} data-testid="session-path" />
              <datalist id="calibration-sessions">
                {sessions.map((s) => (
                  <option key={s.path} value={s.path}>
                    {s.detail}
                  </option>
                ))}
              </datalist>
            </label>
          </div>
          <div className="form-row">
            <button type="button" className="primary" disabled={busy || listening} onClick={() => collect(null)} data-testid="collect-card">
              Collect from the card
            </button>
            <label className="field grow">
              <span>Or from a folder (a copy of the card, say)</span>
              <input value={collectFrom} onChange={(e) => setCollectFrom(e.target.value)} placeholder="E:\  or  /Volumes/NO NAME" spellCheck={false} data-testid="collect-from" />
            </label>
            <button type="button" disabled={busy || listening || !collectFrom.trim()} onClick={() => collect(collectFrom.trim())} data-testid="collect-folder">
              Collect
            </button>
            {listening ? (
              <button type="button" onClick={usbJob.cancel} data-testid="usb-stop">
                Stop listening
              </button>
            ) : (
              <button
                type="button"
                disabled={busy || !!portProblem}
                onClick={listen}
                title="No card in the brain: the program prints each log over the USB cable as it ends. It runs pros terminal (where pros isn't on PATH, name the PROS CLI on the Build page, under Toolchain), the brain plugged into this computer: leave it listening for the whole session."
                data-testid="usb-start"
              >
                Over USB…
              </button>
            )}
            <input
              className="usb-port"
              value={port}
              onChange={(e) => setPort(e.target.value)}
              disabled={listening}
              placeholder="port: PROS's pick"
              aria-label="The brain's serial port, for Over USB (COM5, /dev/ttyACM0; empty: the one PROS finds)"
              title="The brain's serial port, where PROS picks the wrong one: pros terminal PORT. Empty: the one PROS finds."
              spellCheck={false}
              data-testid="usb-port"
            />
            {portProblem && (
              <span className="bad small" role="status" data-testid="usb-port-problem">
                {portProblem}
              </span>
            )}
          </div>
          {collected && (
            <ul className="files small" data-testid="collected">
              {collected.map((line, i) => (
                <li key={i} className={i === 0 ? undefined : "muted"}>
                  {line}
                </li>
              ))}
            </ul>
          )}
          {elsewhere && (
            <div className="form-row small" role="status" data-testid="collect-elsewhere">
              <span>
                Left out, as {elsewhere.held.length === 1 ? "an earlier session has" : "earlier sessions have"} them already:{" "}
                {elsewhere.held.map((held) => `${held.logs} log${held.logs === 1 ? "" : "s"} in ${held.session}`).join(", ")}.
              </span>
              <button type="button" className="small" disabled={busy || listening} onClick={() => collect(elsewhere.from, true)} data-testid="collect-again">
                Collect them here too
              </button>
            </div>
          )}
          {usbJob.job && <JobStatus job={usbJob.job} onCancel={usbJob.cancel} />}
          <details className="practice" data-testid="practice">
            <summary>Practice in vexsim first</summary>
            <p className="muted small">
              The simulated student runs the program on the simulated robot, test by test, as you will on the real one: the same screens, the
              same spots. Its logs go into a practice session of their own, to collect, look over and fit before the field. It needs the program
              written above.
            </p>
            {plan && (
              <fieldset className="choices">
                <legend>Tests to run</legend>
                {plan.tests.map((t) => {
                  const chosen = practiceTests === null || practiceTests.includes(t.key);
                  return (
                    <label key={t.key}>
                      <input
                        type="checkbox"
                        checked={chosen}
                        onChange={() => {
                          const all = plan.tests.map((x) => x.key);
                          const now = practiceTests ?? all;
                          setPracticeTests(chosen ? now.filter((k) => k !== t.key) : all.filter((k) => k === t.key || now.includes(k)));
                        }}
                      />{" "}
                      {t.number}. {t.title}
                    </label>
                  );
                })}
              </fieldset>
            )}
            <label className="check" title="Wheels about 1.5% smaller, the IMU 0.25% further off, grippier or slipperier wheels, voltage held to rated speed and the real distance sensors: as a real robot is">
              <input type="checkbox" checked={unlike} onChange={(e) => setUnlike(e.target.checked)} /> The simulated robot not quite as its config says,
              as a real robot is: for the fit to find something
            </label>
            <div className="form-row">
              <label className="field grow">
                <span>The practice session's folder</span>
                <input value={practicePath} onChange={(e) => setPracticePath(e.target.value)} spellCheck={false} data-testid="practice-path" />
              </label>
              {practicing ? (
                <button type="button" onClick={practiceJob.cancel}>
                  Cancel
                </button>
              ) : (
                <button
                  type="button"
                  disabled={!program?.written || !practicePath.trim() || (practiceTests !== null && practiceTests.length === 0)}
                  onClick={practice}
                  data-testid="practice-run"
                >
                  Practice
                </button>
              )}
            </div>
            {practiceJob.job && <JobStatus job={practiceJob.job} onCancel={practiceJob.cancel} unit="tests" />}
          </details>
          <ProblemBox problem={sessionProblem} />
        </section>

        <section className="card" data-testid="session-runs">
          <h2>
            4. Each test's runs{" "}
            {state?.practice && (
              <span className="chip" title="The simulated student's runs, not a robot's">
                practice
              </span>
            )}
          </h2>
          {state?.refused && (
            <div className="problem" role="alert" data-testid="session-refused">
              <strong>These logs can't be fitted.</strong> {sentence(state.refused)}
            </div>
          )}
          <RunsTable state={state} plan={plan} onUse={setUse} onPlay={props.onPlayLog} onQuickFit={props.onQuickFit} />
        </section>

        <section className="card" data-testid="session-fit">
          <h2>5. Fit the session</h2>
          <p className="muted small">
            vexsim fits each test into what it measures, in order, each fit using what the ones before it found: the motors, the IMU, the wheels'
            size, the drive's grip and rolling (one driving run held out, to check the result), the tracking wheels, the distance sensors. A few
            minutes. Same as <code>vexsim calibrate ROBOT SESSION</code>.
          </p>
          <div className="form-row">
            <WorkersField value={fitWorkers} onChange={setFitWorkers} testid="session-fit-workers" />
            {fitting ? (
              <button type="button" onClick={fitJob.cancel}>
                Cancel
              </button>
            ) : (
              <button type="button" className="primary" disabled={!robot || !state?.runs.length} onClick={fit} data-testid="session-fit-run">
                {state?.report ? "Fit it again" : "Fit the session"}
              </button>
            )}
            {state?.report && <span className="muted small">Fitted {state.report.fitted}, to {state.report.robot_file}.</span>}
          </div>
          {fitJob.job && fitJob.job.state !== "succeeded" && <JobStatus job={fitJob.job} onCancel={fitJob.cancel} />}
          {state?.report && (
            <ReportView
              report={state.report}
              session={state.path}
              version={version}
              onApply={() => props.onApplySession(state.report!.robot_file, state.path)}
              routes={items.filter((i) => i.kind === "route")}
              onDriveToRoute={props.onDriveToRoute}
            />
          )}
        </section>

        <HardwareTests
          session={session}
          robot={robot}
          field={fieldPath}
          fieldName={fields.find((f) => f.path === fieldPath)?.name ?? fieldPath}
          state={state}
          workspace={props.workspace}
          runs={props.runs}
          onApply={props.onApplySession}
          guide={props.guide}
        />
      </div>
      <aside className="page-side card">
        <h2>Sessions</h2>
        {sessions.length === 0 ? (
          <p className="muted small">Sessions you collect are listed here (each a folder with its session.yaml).</p>
        ) : (
          <ul className="results" data-testid="sessions">
            {sessions.map((s) => (
              <li key={s.path} className={s.path === session ? "shown" : undefined}>
                <button type="button" className="item" onClick={() => props.onSession(s.path)} aria-pressed={s.path === session} data-testid="session">
                  <span className="item-name">{s.path}</span>
                  <span className="item-detail">{s.detail}</span>
                </button>
              </li>
            ))}
          </ul>
        )}
        <button type="button" className="small" onClick={startNew} title="A new session, named by today's date (and a number, where today has one)" data-testid="session-new">
          New session
        </button>
      </aside>
    </div>
  );
}

/** What vexsim draws with matplotlib (the `viz` extra), and how to get it. */
export function NeedsMatplotlib(props: { what: string; then: string }) {
  return (
    <p className="muted small" data-testid="needs-matplotlib">
      {props.what} need matplotlib: <code>python -m pip install -e ".[viz]"</code> in the vexsim folder, then {props.then}.
    </p>
  );
}

/** How to put the written program on the robot, with the PROS CLI. */
function ProgramSteps(props: { program: CalibrationProgram }) {
  const { program } = props;
  return (
    <div className="program-steps" data-testid="program-steps">
      {!program.pros_project && (
        <div className="verdict" data-testid="not-pros">
          <strong>{program.folder} isn't a PROS project yet.</strong> The program runs in vexsim (Practice, below), but to put it on the robot, make it
          a PROS project first, in the PROS terminal, then write the program again:
          <pre className="snippet">{`pros c n ${program.folder}`}</pre>
        </div>
      )}
      <p className="muted small">On the robot, in the PROS terminal, the brain plugged in with USB: it goes in slot 8, beside your competition program.</p>
      <pre className="snippet">{`cd ${program.folder}\npros make\npros upload --slot 8`}</pre>
    </div>
  );
}

/** What the server says in the middle of its own sentence, as one of the page's. */
function sentence(text: string): string {
  return `${text.charAt(0).toUpperCase()}${text.slice(1)}${/[.!?]$/.test(text) ? "" : "."}`;
}

/** Tests with no spot on the field: why each has none, what's in its way, what's lost without it. */
function LeftOut(props: { tests: MissingTest[] }) {
  return (
    <ul className="files">
      {props.tests.map((m) => (
        <li key={m.key}>
          {m.title}: {[m.why || "No room for it on this field.", m.blocked_by.length ? `In the way: ${m.blocked_by.join(", ")}.` : "", m.without].filter(Boolean).join(" ")}
        </li>
      ))}
    </ul>
  );
}

/** The session's tests as the program's menu has them: what each takes, where it goes, its map. */
function PlanView(props: { plan: ProgramPlan; files: string[]; version: number }) {
  const { plan } = props;
  const optional = plan.optional ?? []; // (a plan made before there were any)
  return (
    <div className="plan" data-testid="plan">
      <p className="muted small">
        {plan.robot} on {plan.field}, {plan.margin_in} in of room around each test. Clear the game pieces off the field: the plan leaves them out.
      </p>
      {props.files.length > 0 && (
        <div className="form-row file-links" data-testid="plan-files">
          <span className="muted small">The plan, to print or keep:</span>
          {props.files.map((path) => {
            const name = path.split("/").at(-1) ?? path;
            return (
              <FileLink key={path} className="button small" href={api.calibrationFileUrl(path)} name={name} title={`Save ${path}`}>
                {name}
              </FileLink>
            );
          })}
        </div>
      )}
      <table className="data compact" data-testid="plan-tests">
        <thead>
          <tr>
            <th className="num">#</th>
            <th>Test</th>
            <th className="num">Runs</th>
            <th>Where</th>
            <th className="num" title="The least room between what the test covers, on every run, and a wall or an element">
              Room to spare
            </th>
            <th>Map</th>
          </tr>
        </thead>
        <tbody>
          {[...plan.tests, ...optional].map((t) => (
            <tr key={t.key}>
              <td className="num">{t.number}</td>
              <td>
                {t.title}
                {optional.includes(t) && (
                  <span className="muted small" title="The session doesn't need it: vexsim calibration hardware fits it">
                    {" "}
                    (optional)
                  </span>
                )}
                {t.scale !== null && <span className="muted small"> (at {Math.round(t.scale * 100)}% speed: there's less room)</span>}
              </td>
              <td className="num">{t.runs}</td>
              <td className="small">
                {t.place.length ? t.place.map((line, i) => <div key={i}>{line}</div>) : <span className="muted">{t.kind === "on_hand" ? "anywhere: on its side, or by hand" : ""}</span>}
              </td>
              <td className="num small">{t.clearance_in === null ? "" : `${t.clearance_in.toFixed(1)} in`}</td>
              <td>
                {t.map && (
                  <a href={api.imageUrl(t.map, String(props.version))} target="_blank" rel="noreferrer" title="The map, to print">
                    <img className="map-thumb" src={api.imageUrl(t.map, String(props.version))} alt={`Map ${t.number}: ${t.title}`} loading="lazy" />
                  </a>
                )}
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      {[...plan.tests, ...optional].some((t) => t.place.length > 0 && !t.map) && <NeedsMatplotlib what="The maps" then="plan and write the program again" />}
      {plan.missing.length > 0 && (
        <div className="problem" role="alert" data-testid="plan-missing">
          <strong>Left out of the session on this field:</strong>
          <LeftOut tests={plan.missing} />
          Check the field's config: an element in the wrong place takes up room it doesn't have.
        </div>
      )}
      {(plan.optional_missing ?? []).length > 0 && (
        <div className="muted small" data-testid="plan-optional-missing">
          An optional test left out on this field:
          <LeftOut tests={plan.optional_missing ?? []} />
        </div>
      )}
    </div>
  );
}

/** Each test's runs: how each ended, what it measured, whether the fit uses it; tests not run yet.
 * A test the plan hasn't got (another program's folder is picked, say, or it's one of the menu's
 * optional ones) goes by the session's own account of it. */
function RunsTable(props: {
  state: CalibrationSessionState | null;
  plan: ProgramPlan | null;
  onUse: (run: SessionRun, use: boolean) => void;
  onPlay: (path: string) => void;
  onQuickFit: (log: string) => void; // the quick fit, with the run's log picked
}) {
  const { state, plan } = props;
  const tests = plan?.tests ?? [];
  const runs = state?.runs ?? [];
  if (runs.length === 0 && tests.length === 0) return <p className="muted">No runs yet: collect them above.</p>;
  const own = state?.tests ?? [];
  // the plan's order, then the tests it doesn't have
  const keys = [...tests.map((t) => t.key), ...own.map((t) => t.key).filter((k) => !tests.some((t) => t.key === k))];
  return (
    <table className="data compact" data-testid="runs-table">
      <thead>
        <tr>
          <th>Test</th>
          <th>Log</th>
          <th>What it measured</th>
          <th title="Whether the fit uses it">Use</th>
          <th>
            <span className="visually-hidden">What to do with it</span>
          </th>
        </tr>
      </thead>
      <tbody>
        {keys.map((key) => {
          const mine = runs.filter((r) => r.test === key);
          const test = own.find((t) => t.key === key);
          const planned = tests.find((t) => t.key === key);
          const title = planned?.title ?? test?.title ?? key;
          const wanted = (planned?.runs ?? test?.runs) || mine.length; // (0: as often as it's wanted)
          const good = mine.filter((r) => r.use).length;
          if (mine.length === 0)
            return (
              <tr key={key} className="muted">
                <td>{title}</td>
                <td colSpan={4}>not run yet{wanted > 1 ? ` (${wanted} runs)` : ""}</td>
              </tr>
            );
          return mine.map((run, i) => (
            <tr key={run.file} data-testid="session-run">
              {i === 0 && (
                <td rowSpan={mine.length}>
                  {title}
                  {test?.optional && (
                    <span className="muted small" title="The session's fit doesn't need it: the hardware tests' does, in step 6">
                      {" "}
                      (optional)
                    </span>
                  )}
                  <div className={`small ${good >= wanted ? "muted" : "warning-text"}`}>{good > wanted ? `${good} used` : `${good} of ${wanted} used`}</div>
                </td>
              )}
              <td className="small">
                <code>{run.file}</code>
              </td>
              <td className="small">
                <span className={run.quality === "good" ? undefined : "warning-text"}>{run.result}</span>
                {run.quality !== "good" && <div className="warning-text">left out: {run.quality}</div>}
                {run.warnings.map((w, k) => (
                  <div key={k} className="muted">
                    ⚠ {w}
                  </div>
                ))}
              </td>
              <td>
                <input type="checkbox" checked={run.use} onChange={(e) => props.onUse(run, e.target.checked)} aria-label={`Use ${run.file}`} />
              </td>
              <td className="play-or-fit">
                {run.plays && state && (
                  <button
                    type="button"
                    className="ghost small"
                    onClick={() => props.onPlay(`${state.path}/runs/${run.file}`)}
                    title="Play it on the field, from its spot, by odometry"
                    data-testid="session-run-play"
                  >
                    Play
                  </button>
                )}
                {run.quick_fit && state && (
                  <button
                    type="button"
                    className="ghost small"
                    onClick={() => props.onQuickFit(`${state.path}/runs/${run.file}`)}
                    title="Fit the simulator to this run's log alone, on the Quick fit tab (vexsim calibrate ROBOT SESSION/runs/LOG)"
                    aria-label={`Quick fit ${run.file}`}
                    data-testid="session-run-fit"
                  >
                    Quick fit
                  </button>
                )}
              </td>
            </tr>
          ));
        })}
      </tbody>
    </table>
  );
}

/** A session's fit, as its report says it: does the held-out run match, what Apply writes, each step. */
function ReportView(props: {
  report: SessionReport;
  session: string;
  version: number;
  onApply: () => void;
  routes: WorkspaceItem[];
  onDriveToRoute: (route: string, values: Record<string, number>) => void;
}) {
  const { report } = props;
  const held = report.held_out;
  const image = (file: string) => api.imageUrl(`${props.session}/report/${file}`, `${report.fitted}-${props.version}`);
  return (
    <div className="report" data-testid="session-report">
      <div className="form-row file-links" data-testid="session-report-files">
        <span className="muted small">The report, to keep or share (what Apply writes is in changes.yaml):</span>
        {REPORT_FILES.map((name) => (
          <FileLink key={name} className="button small" href={api.calibrationFileUrl(`${props.session}/report/${name}`)} name={name} title={`Save ${props.session}/report/${name}`}>
            {name}
          </FileLink>
        ))}
      </div>
      {held ? (
        <div className={`verdict ${held.matches ? "good" : "bad"}`} data-testid="held-out">
          <strong>
            The held-out run ({held.run}), which the fit didn't use, {held.matches ? "matches" : "doesn't match"} within the sensors' noise.
          </strong>{" "}
          <span className="small">
            {held.groups.map((g) => `${g.group} ${figure(g.rms)} ${g.unit} (noise ${figure(g.noise)})`).join(" · ")}
          </span>
        </div>
      ) : (
        <p className="muted">No driving run was held out to check the fit (it takes two or more).</p>
      )}
      {report.warnings.length > 0 && (
        <ul className="warnings small">
          {report.warnings.map((w, i) => (
            <li key={i}>⚠ {w}</li>
          ))}
        </ul>
      )}
      <h3>What Apply writes into {report.robot_file}</h3>
      {report.changes.length === 0 ? (
        <p className="muted">Nothing: the logs agree with the config as it is.</p>
      ) : (
        <>
          <table className="data compact" data-testid="session-changes">
            <tbody>
              {report.changes.map((c) => (
                <tr key={c.location}>
                  <td>
                    <code>{c.location}</code>
                  </td>
                  <td className="num">{Array.isArray(c.value) ? c.value.map(figure).join(", ") : figure(c.value)}</td>
                </tr>
              ))}
            </tbody>
          </table>
          <div className="form-row">
            <button type="button" className="primary" onClick={props.onApply} data-testid="session-apply">
              Apply them to {report.robot_file.split("/").at(-1)}
            </button>
            <span className="muted small">Opens the config with them written in (its comments kept), to look over and save.</span>
          </div>
        </>
      )}
      {report.drive_section && (
        <div className="drive-fit">
          <h3>Drive model, for routes made in vexsim's autonomous maker</h3>
          <p className="muted small">{report.drive}. For a route to drive the real robot with it, add this line to the route:</p>
          <Snippet text={report.drive_section} testid="session-drive-section" copyTestid="session-copy-drive" />
          <DriveToRoute section={report.drive_section} routes={props.routes} onWrite={props.onDriveToRoute} />
          {report.drive_cpp && (
            <>
              <p className="muted small">For a project on FBLib, whose planned motions drive with it, put this in its ChassisConfig after any stallTimeoutMs, in place of its own{report.drive_cpp_note ? ` (${report.drive_cpp_note})` : ""}:</p>
              <Snippet text={report.drive_cpp} testid="session-drive-cpp" copyTestid="session-copy-drive-cpp" />
            </>
          )}
        </div>
      )}
      {report.steps.map((step, n) => (
        <details key={step.name} className="step" open={step.values.length > 0}>
          <summary>
            <b>
              {n + 1}. {step.name}
            </b>{" "}
            {step.skipped ? <span className="muted small">skipped: {step.skipped}</span> : <span className="muted small">from {step.runs.join(", ")}</span>}
          </summary>
          {step.values.length > 0 && (
            <table className="data compact">
              <thead>
                <tr>
                  <th>Value</th>
                  <th className="num">Before</th>
                  <th className="num">After</th>
                  <th className="num">Known to</th>
                  <th>
                    <span className="visually-hidden">Whether it's written, and what it rests on</span>
                  </th>
                </tr>
              </thead>
              <tbody>
                {step.values.map((v) => (
                  <tr key={v.key}>
                    <td>
                      <code>{v.key}</code>
                    </td>
                    <td className="num">{figure(v.before)}</td>
                    <td className="num">
                      <b>{figure(v.after)}</b>
                    </td>
                    <td className="num">{v.uncertainty === null ? "?" : `±${figure(v.uncertainty)}`}</td>
                    <td className={`small${v.why_not ? " muted" : ""}`}>{[v.why_not || "written", v.note].filter(Boolean).join("; ")}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
          {step.rms.length > 0 && (
            <p className="small muted">
              Simulated against logged, before → after: {step.rms.map((r) => `${r.group} ${figure(r.before)} → ${figure(r.after)} ${r.unit}`).join(", ")}
            </p>
          )}
          {[...step.notes, ...step.warnings].length > 0 && (
            <ul className="small">
              {step.notes.map((note, i) => (
                <li key={`n${i}`}>{note}</li>
              ))}
              {step.warnings.map((w, i) => (
                <li key={`w${i}`} className="warning-text">
                  ⚠ {w}
                </li>
              ))}
            </ul>
          )}
        </details>
      ))}
      {report.plots.length === 0 && <NeedsMatplotlib what="The report's plots" then="fit the session again" />}
      {report.plots.length > 0 && (
        <div className="report-plots" data-testid="session-plots">
          {report.plots.map((p) => (
            <figure key={p.file}>
              <a href={image(p.file)} target="_blank" rel="noreferrer">
                <img src={image(p.file)} alt={p.title} loading="lazy" />
              </a>
              <figcaption className="muted small">{p.title}</figcaption>
            </figure>
          ))}
        </div>
      )}
    </div>
  );
}
