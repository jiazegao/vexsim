import { Fragment, useCallback, useEffect, useRef, useState } from "react";
import { api } from "../../api";
import { FileLink } from "../../components/FileLink";
import { JobStatus, ProblemBox } from "../../components/JobPanel";
import type { SpotDraft, SurveyDraft } from "../../hardware";
import { draftOf, HARDWARE_TESTS, listed, NO_SPOT, offset, sameDraft, share, stillOpen, surveyOf, surveyRows, valueLabel, valueText } from "../../hardware";
import { isActive, latest, useJob } from "../../jobs";
import { fixed } from "../../pose";
import type { CalibrationSessionState, HardwareFile, HardwareReport, HardwareState, HardwareTest, RunProblem, RunRecord, SessionApplyRequest, WorkspaceInfo } from "../../protocol";
import { isRunFile, runFileLabel } from "../../runfiles";
import { useScrollFocus } from "../../scrollfocus";
import { GuideLink } from "./GuideLink";
import { GUIDE } from "./steps";

/** Which of a session's findings Apply writes: its fit's, its hardware tests' or the field's size. */
export type ApplyFit = NonNullable<SessionApplyRequest["fit"]>;

/** What's typed for a session and not saved: kept while the page is open, whichever is picked. */
interface Typed {
  survey?: SurveyDraft;
  room?: string;
  useSurvey?: boolean;
}

const AXES = [
  { key: "x", label: "Along x", between: "between the -x and +x walls" },
  { key: "y", label: "Along y", between: "between the -y and +y walls" },
] as const;
const WHERE = ["at one end", "in the middle", "at the other end"];

/** The hardware tests (`vexsim calibration hardware`): the program's optional tests and some of the
 * session's own, fitted into what this robot's motors, brain and sensors do; the taped survey,
 * filled in here; what was found, and what's still open. */
export function HardwareTests(props: {
  session: string;
  robot: string;
  field: string;
  fieldName: string;
  state: CalibrationSessionState | null; // the session, read again whenever its runs change
  workspace: WorkspaceInfo | null; // the folder's files and
  runs: RunRecord[]; // the recorded runs, some of them what the brain's speed is told by
  onApply: (config: string, session: string, fit: ApplyFit) => void;
  guide: (doc: string, at?: string | null) => { href: string; go: () => void };
}) {
  const { session, robot, state } = props;
  const [found, setFound] = useState<{ of: string; state: HardwareState } | null>(null);
  const [problem, setProblem] = useState<RunProblem | null>(null);
  const [typed, setTyped] = useState<Record<string, Typed>>({});
  const [profile, setProfile] = useState<string | null>(null); // null: the last fit's
  const [localization, setLocalization] = useState<string | null>(null);
  const [saving, setSaving] = useState(false);
  const [saved, setSaved] = useState(false);
  const [jobOf, setJobOf] = useState(""); // the session the job is of ("": one going when the page opened)

  // the last one asked for is the one shown, as the session's own state is
  const asked = useRef(0);
  const about = `${session}\n${robot}`;
  const picked = useRef(about);
  picked.current = about;
  const load = useCallback(async () => {
    const mine = ++asked.current;
    const answer = await api.hardware(session, robot).catch((error: Error) => ({ problem: { error: error.message, issues: [] } }));
    if (mine !== asked.current) return;
    if ("ok" in answer) setFound({ of: session, state: answer.ok });
    else setFound(null); // (the card above says what's wrong with the session)
  }, [session, robot]);
  const { workspace, runs: recorded } = props;
  useEffect(() => {
    if (state) load(); // (and again whenever its runs change, or the files the lists are of)
  }, [load, state, workspace, recorded]);
  useEffect(() => {
    setProblem(null);
    setSaved(false);
  }, [session]);

  const job = useJob(() => {
    load();
  });
  const { follow } = job;
  useEffect(() => {
    api
      .jobs()
      .then((jobs) => {
        const running = latest(jobs, "calibration_hardware", true);
        if (running) follow(running.id);
      })
      .catch(() => {});
  }, [follow]);

  const here = found?.of === session ? found.state : null;
  const mine = typed[session] ?? {};
  const type = (more: Partial<Typed>) => setTyped((all) => ({ ...all, [session]: { ...all[session], ...more } }));
  const survey = mine.survey ?? draftOf(here?.survey ?? null);
  const changed = mine.survey !== undefined && !sameDraft(mine.survey, draftOf(here?.survey ?? null));
  const hasSurvey = !!here?.survey || changed;
  const useSurvey = hasSurvey && (mine.useSurvey ?? true);
  const room = mine.room ?? (here?.report?.room_c == null ? "" : String(here.report.room_c));
  const roomC = room.trim() ? Number(room) : null;
  const roomProblem = roomC !== null && !(roomC >= -20 && roomC <= 60) ? "in Celsius, from -20 to 60" : null;
  const inList = (path: string | null, files: HardwareFile[]) => (files.some((f) => f.path === path) ? (path ?? "") : "");
  const profilePath = inList(profile ?? here?.report?.profile ?? null, here?.profiles ?? []);
  const localizationPath = inList(localization ?? here?.report?.localization_log ?? null, here?.localization_logs ?? []);

  /** Keep the survey in the session's tape.yaml; whether it's kept. */
  const save = async (): Promise<boolean> => {
    const draft = survey;
    const read = surveyOf(draft);
    if ("problem" in read) {
      setProblem({ error: read.problem, issues: [] });
      return false;
    }
    setSaving(true);
    try {
      const answer = await api.saveTape(session, read.survey, robot).catch((error: Error) => ({ problem: { error: error.message, issues: [] } }));
      if (about !== picked.current) return false; // (another session picked meanwhile: what's shown is its own)
      if ("problem" in answer) {
        setProblem(answer.problem);
        return false;
      }
      asked.current++; // (one still being read is from before it)
      setFound({ of: session, state: answer.ok });
      setTyped((all) => (all[session]?.survey === draft ? { ...all, [session]: { ...all[session], survey: undefined } } : all));
      setProblem(null);
      setSaved(true);
      return true;
    } finally {
      setSaving(false);
    }
  };
  const fit = async () => {
    setProblem(null);
    if (useSurvey && changed && !(await save())) return;
    setJobOf(session);
    const why = await job.start({
      kind: "calibration_hardware",
      robot,
      session,
      field: props.field || null,
      room_c: roomC,
      tape: useSurvey,
      profile: profilePath || null,
      localization_log: localizationPath || null,
    });
    if (about === picked.current) setProblem(why); // (another session picked meanwhile: it isn't of that one)
  };

  const ours = !jobOf || jobOf === session; // (another session's, still going, has nothing to say here)
  const fitting = ours && isActive(job.job?.state);
  const runs = state?.runs.length ?? 0;
  const logs = here?.tape_logs ?? [];
  const report = here?.report ?? null;
  return (
    <section className="card" data-testid="session-hardware">
      <h2>6. The hardware tests (optional)</h2>
      <p className="muted small">
        The menu's last tests, with some of the session's own, tell how this robot's motors, brain and sensors differ from vexsim's estimates: what 0 V
        does, the motors' delay and heat, the battery, the IMU each way, a taped field. Run any of them (
        <GuideLink to={props.guide(GUIDE, "59-the-optional-tests")}>how to</GuideLink>), collect their logs as in step 3, and fit what's there: each test
        is on its own, and one that can't tell says what it needs. Same as <code>vexsim calibration hardware</code>.
      </p>
      {here?.refused && (
        <div className="verdict bad refused" role="status" data-testid="hardware-refused">
          {here.refused}
        </div>
      )}
      <div className="form-row">
        <label className="field room" title="How fast a motor warms depends on the room, so the Heat log isn't fitted without it (--room-c)">
          <span>Room temperature as the Heat log ran (°C)</span>
          <input type="number" min={-20} max={60} step={0.5} value={room} onChange={(e) => type({ room: e.target.value })} data-testid="hardware-room" />
        </label>
        {roomProblem && (
          <span className="bad small" role="status">
            {roomProblem}
          </span>
        )}
        {here && here.heat_logs === 0 && <span className="muted small">This session has no Heat log, the one test that needs it.</span>}
      </div>
      <p className="muted small" data-testid="hardware-field">
        {props.field ? (
          <>
            The distance sweeps are read on <b>{props.fieldName}</b>, the field picked in step 1.
          </>
        ) : (
          "The distance sweeps are left out: they're read on the field picked in step 1, and there's none."
        )}
      </p>
      {here?.practice ? (
        <p className="muted small" data-testid="hardware-practice">
          A practice session has no brain to time, so the brain's speed is left out.
        </p>
      ) : (
        <div className="form-row">
          <FilePick
            label="The brain's speed: a CPU profile recorded on this computer"
            title="A run of your program that measured its CPU time (the run bar's Brain CPU, or vexsim run --cpu measure --cpu-out FILE): the CPU test's times on the brain are read against it (--profile)"
            files={here?.profiles ?? []}
            none="None yet: run your program with its Brain CPU measured"
            value={profilePath}
            onChange={setProfile}
            testid="hardware-profile"
          />
          <FilePick
            label="A log of your program that times its localization"
            title="On the brain, with vexsim's logger: vexsim_log::localization_update_us. The factor found is checked against it (--localization-log)"
            files={here?.localization_logs ?? []}
            none="No robot logs that time it"
            value={localizationPath}
            onChange={setLocalization}
            testid="hardware-localization"
          />
        </div>
      )}
      <SurveyForm
        session={session}
        state={here}
        draft={survey}
        changed={changed}
        saving={saving}
        saved={saved && !changed}
        reads={(file) => state?.runs.find((r) => r.file === file)?.result ?? ""}
        onChange={(next) => {
          setSaved(false);
          type({ survey: next });
        }}
        onUndo={() => type({ survey: undefined })}
        onSave={save}
      />
      <div className="form-row">
        <label className="check" title="The survey tells the field's size, and each distance sensor's scale and offset (--tape). Off: the other tests go without it">
          <input type="checkbox" checked={useSurvey} disabled={!hasSurvey} onChange={(e) => type({ useSurvey: e.target.checked })} data-testid="hardware-tape" /> Fit with the
          taped survey{hasSurvey ? "" : ` (none yet${logs.length ? ": fill it in above" : ""})`}
        </label>
        <span className="spacer" />
        {fitting ? (
          <button type="button" onClick={job.cancel}>
            Cancel
          </button>
        ) : (
          <button type="button" className="primary" disabled={!robot || !runs || !!here?.refused || !!roomProblem || saving} onClick={fit} data-testid="hardware-fit">
            {report ? "Fit them again" : "Fit the hardware tests"}
          </button>
        )}
      </div>
      <ProblemBox problem={problem} />
      {job.job && job.job.state !== "succeeded" && ours && <JobStatus job={job.job} onCancel={job.cancel} />}
      {report && <Found report={report} session={here!.session} onApply={(config, which) => props.onApply(config, here!.session, which)} />}
    </section>
  );
}

/** One of the workspace's files, or none. */
function FilePick(props: { label: string; title: string; files: HardwareFile[]; none: string; value: string; onChange: (path: string) => void; testid: string }) {
  return (
    <label className="field grow" title={props.title}>
      <span>{props.label}</span>
      <select value={props.value} onChange={(e) => props.onChange(e.target.value)} disabled={props.files.length === 0} data-testid={props.testid}>
        <option value="">{props.files.length ? "None" : props.none}</option>
        {props.files.map((f) => (
          <option key={f.path} value={f.path}>
            {isRunFile(f.path) ? `${runFileLabel(f.path)}: ${f.detail}` : `${f.path} (${f.detail})`}
          </option>
        ))}
      </select>
    </label>
  );
}

/** The taped survey (T10): the field's spans, and where the robot was parked for each Tape survey
 * log, kept in the session's tape.yaml. */
function SurveyForm(props: {
  session: string;
  state: HardwareState | null;
  draft: SurveyDraft;
  changed: boolean;
  saving: boolean;
  saved: boolean;
  reads: (file: string) => string; // what a log's sensors read, to know it by
  onChange: (draft: SurveyDraft) => void;
  onUndo: () => void;
  onSave: () => void;
}) {
  const { state, draft } = props;
  const box = useScrollFocus<HTMLDivElement>();
  const logs = state?.tape_logs ?? [];
  const rows = surveyRows(draft, logs, state?.tape_unused ?? []);
  const placed = state?.survey?.spots.length ?? 0;
  const setSpan = (axis: "x" | "y", i: number, text: string) => props.onChange({ ...draft, [axis]: draft[axis].map((v, k) => (k === i ? text : v)) });
  const setSpot = (file: string, more: Partial<SpotDraft>) => props.onChange({ ...draft, spots: { ...draft.spots, [file]: { ...(draft.spots[file] ?? NO_SPOT), ...more } } });
  // what the keyboard goes to where the button it's on goes away (Undo, Take out): Save, next
  const save = useRef<HTMLButtonElement>(null);
  const drop = (file: string) => {
    const { [file]: _, ...rest } = draft.spots;
    props.onChange({ ...draft, spots: rest });
    save.current?.focus();
  };
  const canSave = props.changed && !props.saving;
  // open while there's something to fill in; once closed or opened by hand, as it's left
  const [open, setOpen] = useState<boolean | null>(null);
  const shown = open ?? (logs.length > 0 || !!state?.survey);
  return (
    <details className="practice survey" open={shown} onToggle={(e) => e.currentTarget.open !== shown && setOpen(e.currentTarget.open)} data-testid="survey">
      <summary>
        The taped field survey{" "}
        <span className="muted small survey-state" data-testid="survey-state">
          {state?.survey ? `${placed} place${placed === 1 ? "" : "s"}, kept in ${props.session}/tape.yaml${props.changed ? ", changed since" : ""}` : props.changed ? "not saved yet" : "none yet"}
        </span>
      </summary>
      <div className="stack">
        <p className="muted small">
          Tape the inside of the field, wall to wall, three times each way. Then park the robot at places you've measured, and record the program's{" "}
          <i>Tape survey</i> at each. Three places or more in every sensor's sight, over 10 in or more of its range, tell its scale and offset.
        </p>
        {state?.survey_problem && (
          <p className="small warning-text" data-testid="survey-problem">
            ⚠ {state.survey_problem}
            {state.survey ? "" : ". Saving writes a new one, and keeps this as tape.yaml.bak"}
          </p>
        )}
        <div className="survey-spans">
          {AXES.map((axis) => (
            <fieldset key={axis.key} className="spans">
              <legend title={`Inside, ${axis.between}`}>{axis.label}, wall to wall (in)</legend>
              {WHERE.map((where, i) => (
                <label key={where} className="field">
                  <span>{where}</span>
                  <input
                    type="number"
                    min={0}
                    step={0.01}
                    value={draft[axis.key][i]}
                    onChange={(e) => setSpan(axis.key, i, e.target.value)}
                    aria-label={`${axis.label}, ${where} (in)`}
                    data-testid={`span-${axis.key}-${i}`}
                  />
                </label>
              ))}
            </fieldset>
          ))}
        </div>
        {rows.length === 0 ? (
          <p className="muted small">No Tape survey logs in this session yet: the spans alone tell the field's size.</p>
        ) : (
          <div className="table-scroll" ref={box}>
            <table className="data compact" data-testid="survey-spots">
              <thead>
                <tr>
                  <th>Tape survey log</th>
                  <th title="The robot's middle, from the field's center">x (in)</th>
                  <th title="The robot's middle, from the field's center">y (in)</th>
                  <th title="Which way it faced: degrees counterclockwise from +x">Heading (°)</th>
                  <th title="The fit doesn't use the place: it's checked against it">Hold out</th>
                  <th>
                    <span className="visually-hidden">What to do with it</span>
                  </th>
                </tr>
              </thead>
              <tbody>
                {rows.map(({ file, log, unused, spot }) => (
                  <tr key={file} data-testid="survey-spot">
                    <td className="small">
                      <code>{file}</code>
                      <div className={log || unused ? "muted" : "warning-text"}>
                        {log ? props.reads(file).replace("parked, its distance sensors ", "") : unused ? "left out of the fits (Use, in the runs' table), and this place with it" : "no finished Tape survey log of this name"}
                      </div>
                    </td>
                    {(["x", "y", "heading"] as const).map((key) => (
                      <td key={key}>
                        <input
                          className="spot"
                          type="number"
                          step={key === "heading" ? 1 : 0.25}
                          value={spot[key]}
                          onChange={(e) => setSpot(file, { [key]: e.target.value })}
                          aria-label={`${file}: ${key === "heading" ? "heading (degrees)" : `${key} (in)`}`}
                        />
                      </td>
                    ))}
                    <td>
                      <input type="checkbox" checked={spot.holdOut} onChange={(e) => setSpot(file, { holdOut: e.target.checked })} aria-label={`Hold out ${file}`} />
                    </td>
                    <td>
                      {!log && !unused && (
                        <button type="button" className="ghost small" onClick={() => drop(file)} aria-label={`Take ${file} out of the survey`}>
                          Take out
                        </button>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
        <p className="muted small">
          x and y are inches from the field's center (+x right and +y up, on the field's picture), the heading degrees counterclockwise from +x. A log left
          empty stays out of the survey. <i>Hold out</i> keeps a place from the fit, to check it with.
        </p>
        <div className="form-row">
          <button type="button" ref={save} aria-disabled={!canSave} onClick={() => canSave && props.onSave()} data-testid="survey-save">
            Save the survey
          </button>
          {props.changed && (
            <button
              type="button"
              className="ghost"
              onClick={() => {
                props.onUndo();
                save.current?.focus();
              }}
              data-testid="survey-undo"
            >
              Undo the changes
            </button>
          )}
          {props.saved && (
            <span className="muted small" role="status" data-testid="survey-saved">
              Saved in {props.session}/tape.yaml, as <code>--tape</code> takes it.
            </span>
          )}
        </div>
      </div>
    </details>
  );
}

/** What the tests found: each by its number, or why it found nothing; then what stands behind some. */
function Found(props: { report: HardwareReport; session: string; onApply: (config: string, fit: ApplyFit) => void }) {
  const { report } = props;
  const box = useScrollFocus<HTMLDivElement>();
  const told = report.tests.filter((t) => t.found).length;
  const open = stillOpen(report);
  const changes = report.changes.length;
  const name = (path: string) => path.split("/").at(-1);
  return (
    <div className="report" data-testid="hardware-report">
      <div className={`verdict ${told ? "good" : "bad"}`} data-testid="hardware-verdict">
        <strong>{told ? `${told} of the 10 tests ${told === 1 ? "tells" : "tell"} something.` : "The session's logs tell none of the tests anything."}</strong>
        {told > 0 && open.length > 0 && <span className="small"> Still open: {listed(open)}.</span>}
      </div>
      <p className="muted small" data-testid="hardware-fitted">
        Fitted {report.fitted}, to {report.robot_file}
        {report.room_c !== null && `, in a room at ${report.room_c} °C`}.
      </p>
      <div className="form-row file-links">
        {changes > 0 && (
          <button type="button" className="primary" onClick={() => props.onApply(report.robot_file, "hardware")} data-testid="hardware-apply">
            Apply {changes === 1 ? "it" : `the ${changes} changes`} to {name(report.robot_file)}
          </button>
        )}
        {report.field_size && report.field_file && (
          <button type="button" onClick={() => props.onApply(report.field_file!, "field_size")} data-testid="hardware-apply-field">
            Put the taped size into {name(report.field_file)}
          </button>
        )}
        {(changes > 0 || report.field_size) && <span className="muted small">Opens the config with it written in (its comments kept), to look over and save.</span>}
        {told > 0 && changes === 0 && <span className="muted">Nothing to write: the robot's config says what the tests found.</span>}
        <span className="spacer" />
        <FileLink className="button small" href={api.calibrationFileUrl(`${props.session}/report/hardware.json`)} name="hardware.json" title="Everything the fit found, as vexsim calibration hardware --out writes it" testid="hardware-json">
          hardware.json
        </FileLink>
      </div>
      <div className="table-scroll" ref={box}>
        <table className="data hardware-found" data-testid="hardware-tests">
          <thead>
            <tr>
              <th>Test</th>
              <th colSpan={2}>What it found</th>
              <th>The config has</th>
              <th>Apply writes it</th>
            </tr>
          </thead>
          <tbody>
            {report.tests.map((test) => (
              <TestRows key={test.test} test={test} report={report} />
            ))}
          </tbody>
        </table>
      </div>
      <HeatDetails report={report} />
      <ImuDetails report={report} />
      <BrainDetails report={report} />
      <SurveyDetails report={report} />
    </div>
  );
}

/** A test's rows: its values, each beside the config's (a long key folds at its dots and
 * underscores), or why there are none. */
function TestRows(props: { test: HardwareTest; report: HardwareReport }) {
  const { test, report } = props;
  const about = HARDWARE_TESTS[test.test];
  const survey = test.test === "T10" ? report.survey : null;
  // the survey's sensors have a table of their own, below
  const values = survey ? [] : test.values;
  const size = (inches: number[] | null | undefined) => (inches ? `${inches.map((v) => +v.toFixed(2)).join(" × ")} in` : "not set");
  const extra = survey ? 1 + Number(survey.sensors.length > 0) : test.test === "T9" && report.brain ? 1 : 0;
  const note = test.note ? 1 : 0;
  const rows = Math.max(values.length + extra + note, 1);
  const head = (
    <th scope="rowgroup" rowSpan={rows} title={about?.settles}>
      <span className="test-number">{test.test}</span> {about?.title}
    </th>
  );
  const cells = [
    ...values.map((v) => (
      <>
        <td>
          {valueLabel(v)}
          {v.port === null && (
            <div>
              <code className="muted small">
                {v.key.split(/(?<=[._])/).map((part, k) => (
                  <Fragment key={k}>
                    <wbr />
                    {part}
                  </Fragment>
                ))}
              </code>
            </div>
          )}
        </td>
        <td className="found-value">
          <b>{valueText(v.key, v.after)}</b>
        </td>
        <td className="muted">{v.location === null ? "" : valueText(v.key, v.before)}</td>
        <td className={`small${v.why_not ? " muted" : ""}`}>{v.why_not ? `no, ${v.why_not}` : "yes"}</td>
      </>
    )),
    ...(survey
      ? [
          <>
            <td>The field inside, x by y</td>
            <td className="found-value">
              <b>{size(survey.size_in)}</b>
            </td>
            <td className="muted">{survey.before_in ? size(survey.before_in) : "no field picked"}</td>
            <td className={`small${report.field_size ? "" : " muted"}`}>{report.field_size ? "yes, into the field's config" : survey.before_in ? "no, the same" : "no"}</td>
          </>,
          ...(survey.sensors.length
            ? [
                <td key="sensors" colSpan={4}>
                  The scale and offset of the distance {survey.sensors.length === 1 ? "sensor on port" : "sensors on ports"} {listed(survey.sensors.map((s) => String(s.port)))}: below
                </td>,
              ]
            : []),
        ]
      : []),
    ...(test.test === "T9" && report.brain
      ? [
          <td key="brain" colSpan={4}>
            The brain is <b>{fixed(report.brain.factor, 1)} times</b> slower than this computer: below
          </td>,
        ]
      : []),
    ...(test.note
      ? [
          <td key="note" colSpan={4} className={test.found ? "small warning-text" : "muted"} data-testid={`hardware-note-${test.test}`}>
            {test.found ? "⚠ " : "Not found: "}
            {test.note}
          </td>,
        ]
      : []),
  ];
  return (
    <>
      {(cells.length ? cells : [<td key="none" colSpan={4} />]).map((cell, i) => (
        <tr key={i} className={i === 0 ? "first" : undefined} data-testid={i === 0 ? `hardware-${test.test}` : undefined}>
          {i === 0 && head}
          {cell}
        </tr>
      ))}
    </>
  );
}

/** How the heat logs fitted (T3), whether or not the factor is known well enough to write. */
function HeatDetails(props: { report: HardwareReport }) {
  const { heat } = props.report;
  if (!heat) return null;
  return (
    <details className="step" open data-testid="hardware-heat">
      <summary>
        <b>T3: how the heat logs fitted</b>
      </summary>
      <p className="small">
        The motor warms as vexsim's does with its four heat constants <b>× {fixed(heat.factor, 2)}</b>
        {heat.sd !== null && ` (known to ±${fixed(heat.sd, 2)})`}, in a room at {heat.room_c} °C.{" "}
        By the fit it began {heat.starts_c.length === 1 ? "the log" : "the logs"} at {listed(heat.starts_c.map((c) => fixed(c, 1)))} °C (its sensor only says which 5 °C step it's
        in){heat.rms_c !== null && `, and its readings step up within ${fixed(heat.rms_c, 2)} °C of where the fit has them`}.
      </p>
    </details>
  );
}

/** What each IMU read of its turns (T7), cold and warm. */
function ImuDetails(props: { report: HardwareReport }) {
  const { imu } = props.report;
  if (imu.length === 0) return null;
  const told = (value: number | null) => (value === null ? "no turns" : share(value, "more", "less"));
  return (
    <details className="step" open data-testid="hardware-imu">
      <summary>
        <b>T7: what the IMU read, against how far it turned</b>
      </summary>
      <table className="data compact">
        <thead>
          <tr>
            <th>IMU</th>
            <th>The robot was</th>
            <th>Clockwise</th>
            <th>Counterclockwise</th>
          </tr>
        </thead>
        <tbody>
          {imu.map((row) => (
            <tr key={`${row.port}.${row.condition}`}>
              <td>port {row.port}</td>
              <td>{row.condition === "unspecified" ? "not said" : row.condition}</td>
              <td>{told(row.cw)}</td>
              <td>{told(row.ccw)}</td>
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}

/** The brain against this computer (T9), and against the team's own timing of its localization. */
function BrainDetails(props: { report: HardwareReport }) {
  const { brain, profile, localization_log } = props.report;
  if (!brain) return null;
  return (
    <details className="step" open data-testid="hardware-brain">
      <summary>
        <b>T9: the brain against this computer</b>
      </summary>
      <p className="small">
        The brain takes <b>{fixed(brain.factor, 1)} times</b> as long as this computer, from {fixed(brain.band[0], 1)} to {fixed(brain.band[1], 1)} by kernel (
        {Object.entries(brain.ratios)
          .map(([kernel, ratio]) => `${kernel} ${fixed(ratio, 1)}`)
          .join(", ")}
        ), by <code>{profile}</code>.
      </p>
      {brain.predicted_us !== null ? (
        <p className="small">
          So one localization update would take about {fixed(brain.predicted_us / 1000, 2)} ms on the brain.{" "}
          {brain.measured_us !== null && brain.ratio !== null ? (
            <>
              Your program timed it at <b>{fixed(brain.measured_us / 1000, 2)} ms</b> there (<code>{localization_log}</code>), {fixed(brain.ratio, 1)} times this computer's.
            </>
          ) : (
            "Pick a log of your program that times it on the brain, to check that."
          )}
        </p>
      ) : (
        <p className="small muted">The profile times no task with MCL in its name, so there's no localization update to compare.</p>
      )}
    </details>
  );
}

/** What the survey said of each distance sensor (T10), and how well its spans and places agree. */
function SurveyDetails(props: { report: HardwareReport }) {
  const { survey, tests } = props.report;
  const box = useScrollFocus<HTMLDivElement>();
  if (!survey) return null;
  const values = tests.find((t) => t.test === "T10")?.values ?? [];
  const value = (port: number, key: string) => values.find((v) => v.port === port && v.key === key);
  const written = (port: number) => {
    const names = [
      ["scale", "scale"],
      ["offset_in", "offset"],
    ].flatMap(([key, name]) => (value(port, key)?.why_not === "" ? [name] : []));
    return names.length === 2 ? "yes" : names.length ? `only the ${names[0]}` : "no, the same";
  };
  return (
    <details className="step" open data-testid="hardware-survey">
      <summary>
        <b>T10: the taped field</b>
      </summary>
      <p className="small">
        The three spans are within {fixed(survey.spread_in[0], 2)} in of each other along x, and {fixed(survey.spread_in[1], 2)} in along y; the size is the middle one of each.
      </p>
      {survey.sensors.length > 0 && (
        <div className="table-scroll" ref={box}>
          <table className="data compact">
            <thead>
              <tr>
                <th>Distance sensor</th>
                <th>Reads</th>
                <th>At any distance</th>
                <th className="num">Places</th>
                <th className="num" title="The furthest a place it was fitted to is from the fit">
                  Furthest off
                </th>
                <th className="num" title="The furthest a place held out is from the fit">
                  Held out
                </th>
                <th>Apply writes it</th>
              </tr>
            </thead>
            <tbody>
              {survey.sensors.map((s) => (
                <tr key={s.port}>
                  <td>port {s.port}</td>
                  <td>{share(s.scale)}</td>
                  <td>{offset(s.offset_in)}</td>
                  <td className="num">{s.spots}</td>
                  <td className="num">{fixed(s.max_residual_mm, 1)} mm</td>
                  <td className="num">{s.holdout_max_mm === null ? "none" : `${fixed(s.holdout_max_mm, 1)} mm`}</td>
                  <td className="small">{written(s.port)}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      )}
      {survey.missing_ports.length > 0 && (
        <p className="small warning-text" data-testid="survey-missing">
          ⚠ Not enough for the {survey.missing_ports.length === 1 ? "sensor on port" : "sensors on ports"} {listed(survey.missing_ports.map(String))}: each needs three places or more it can
          see a wall from, over 10 in (250 mm) or more of its range, that agree within an inch.
        </p>
      )}
    </details>
  );
}
