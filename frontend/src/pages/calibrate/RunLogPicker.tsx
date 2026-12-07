import { useState } from "react";
import { api } from "../../api";
import type { RunFile, RunRecord } from "../../protocol";
import { when } from "../../recording";

/** A recorded run's robot log, for the quick fit: a run of those recorded, then one of its
 * robot logs (what its code's logger wrote to its card, or the robot log the run recorded). */
export function RunLogPicker(props: { onPick: (path: string) => void }) {
  const [runs, setRuns] = useState<RunRecord[] | null>(null);
  const [run, setRun] = useState("");
  const [logs, setLogs] = useState<RunFile[] | null>(null);
  const [log, setLog] = useState("");
  const [problem, setProblem] = useState<string | null>(null);

  const loadRuns = async () => {
    try {
      setRuns(await api.runs());
    } catch (error) {
      setProblem((error as Error).message);
    }
  };
  const pickRun = async (id: string) => {
    setRun(id);
    setLogs(null);
    setLog("");
    if (!id) return;
    try {
      const found = (await api.runFiles(id)).filter((file) => file.kind === "robotlog");
      setLogs(found);
      setLog(found[0]?.path ?? "");
    } catch (error) {
      setProblem((error as Error).message);
    }
  };

  return (
    <details className="card-import" data-testid="run-logs" onToggle={(e) => (e.currentTarget.open && runs === null ? loadRuns() : undefined)}>
      <summary>From a recorded run</summary>
      <p className="muted small">
        A run in vexsim makes a log as the robot's does: its code's logger writes to the run's card, or ask for one with <i>Log the robot's sensors</i> in the
        run bar. To try the fit on the simulator, as the calibration guide does.
      </p>
      <div className="form-row">
        <label className="field grow">
          <span>Run</span>
          <select value={run} onChange={(e) => pickRun(e.target.value)} data-testid="run-logs-run">
            <option value="">{runs === null ? "Loading…" : runs.length ? "Pick a run…" : "No recorded runs yet"}</option>
            {runs?.map((r) => (
              <option key={r.id} value={r.id}>
                {r.name} ({when(r.created)})
              </option>
            ))}
          </select>
        </label>
        <label className="field grow">
          <span>Its robot log</span>
          <select value={log} onChange={(e) => setLog(e.target.value)} disabled={!logs?.length} data-testid="run-logs-log">
            {logs?.length === 0 && <option value="">That run logged nothing vexsim's logger reads</option>}
            {logs?.map((file) => (
              <option key={file.path} value={file.path}>
                {file.name.replace(/^sd\//, "")} ({file.detail || "robot log"})
              </option>
            ))}
          </select>
        </label>
        <button type="button" disabled={!log} onClick={() => props.onPick(log)} data-testid="run-logs-use">
          Fit it
        </button>
      </div>
      {problem && <p className="small warning-text">{problem}</p>}
    </details>
  );
}
