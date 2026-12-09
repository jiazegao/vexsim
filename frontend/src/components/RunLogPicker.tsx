import type { ReactNode } from "react";
import { useRef, useState } from "react";
import { api } from "../api";
import type { RunFile, RunRecord } from "../protocol";
import { when } from "../recording";

/** A log a recorded run left (what its code's logger wrote to its card, or the robot log the run
 * recorded): a run of those recorded (the app's list, so a run made since is there), then one of
 * its logs, of those `which` takes. Calibrate's quick fit takes its robot logs (the default);
 * the Sweeps page, those a run can follow, to replay. */
export function RunLogPicker(props: {
  runs: RunRecord[];
  onPick: (path: string) => void;
  which?: (file: RunFile) => boolean;
  action?: string; // the button's words
  logLabel?: string;
  none?: string; // what the list of logs says of a run with none
  about?: ReactNode;
  testid?: string;
}) {
  const which = props.which ?? ((file: RunFile) => file.kind === "robotlog");
  const id = props.testid ?? "run-logs";
  const [run, setRun] = useState("");
  const [logs, setLogs] = useState<RunFile[] | null>(null);
  const [log, setLog] = useState("");
  const [problem, setProblem] = useState<string | null>(null);
  const picked = useRef(""); // the run picked last: an answer for one picked before it is dropped

  const pickRun = async (runId: string) => {
    picked.current = runId;
    setRun(runId);
    setLogs(null);
    setLog("");
    setProblem(null);
    if (!runId) return;
    try {
      const found = (await api.runFiles(runId)).filter(which);
      if (picked.current !== runId) return;
      setLogs(found);
      setLog(found[0]?.path ?? "");
    } catch (error) {
      if (picked.current === runId) setProblem((error as Error).message);
    }
  };

  return (
    <details className="card-import" data-testid={id}>
      <summary>From a recorded run</summary>
      <p className="muted small">
        {props.about ?? (
          <>
            A run in vexsim logs as a robot does: its code's logger writes to the run's card, or the run bar's <i>Log the robot's sensors</i> records one. Fit one to try the fit on the simulator first.
          </>
        )}
      </p>
      <div className="form-row">
        <label className="field grow">
          <span>Run</span>
          <select value={run} onChange={(e) => pickRun(e.target.value)} data-testid={`${id}-run`}>
            <option value="">{props.runs.length ? "Pick a run…" : "No recorded runs yet"}</option>
            {props.runs.map((r) => (
              <option key={r.id} value={r.id}>
                {r.name} ({when(r.created)})
              </option>
            ))}
          </select>
        </label>
        <label className="field grow">
          <span>{props.logLabel ?? "Its robot log"}</span>
          <select value={log} onChange={(e) => setLog(e.target.value)} disabled={!logs?.length} data-testid={`${id}-log`}>
            {logs?.length === 0 && <option value="">{props.none ?? "That run logged nothing vexsim's logger reads"}</option>}
            {logs?.map((file) => (
              <option key={file.path} value={file.path}>
                {file.name.replace(/^sd\//, "")} ({file.detail || "robot log"})
              </option>
            ))}
          </select>
        </label>
        <button type="button" disabled={!log} onClick={() => props.onPick(log)} data-testid={`${id}-use`}>
          {props.action ?? "Fit it"}
        </button>
      </div>
      {problem && <p className="small warning-text">{problem}</p>}
    </details>
  );
}
