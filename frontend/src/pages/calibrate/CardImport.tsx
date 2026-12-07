import { useState } from "react";
import { api } from "../../api";
import type { CardLogs } from "../../protocol";
import { when } from "../../recording";
import { fileSize } from "../../runfiles";

/** A routine's logs from the brain's SD card, copied into a folder of the workspace, for the
 * check or the quick fit to pick: the card's vexsim_NNNN_*.csv, each with what it is. */
export function CardImport(props: { folder: string; onImported: (paths: string[]) => void; testid: string }) {
  const [found, setFound] = useState<CardLogs | null>(null);
  const [chosen, setChosen] = useState<string[]>([]);
  const [folder, setFolder] = useState(props.folder);
  const [said, setSaid] = useState<string | null>(null);
  const [problem, setProblem] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);

  const look = async () => {
    setBusy(true);
    setSaid(null);
    setProblem(null);
    try {
      const card = await api.card();
      setFound(card);
      setChosen((now) => now.filter((name) => card.logs.some((log) => log.name === name)));
    } catch (error) {
      setProblem((error as Error).message);
    } finally {
      setBusy(false);
    }
  };
  const copy = async () => {
    setBusy(true);
    setProblem(null);
    try {
      const done = await api.importFromCard(chosen, folder.trim());
      if ("problem" in done) return setProblem(done.problem.error);
      const { copied, there } = done.ok;
      const count = (n: number) => `${n} log${n === 1 ? "" : "s"}`;
      setSaid(`Copied ${count(copied.length)} into ${folder.trim()}${there.length ? ` (${count(there.length)} there already)` : ""}.`);
      setChosen([]);
      props.onImported([...copied, ...there]);
    } catch (error) {
      setProblem((error as Error).message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <details className="card-import" data-testid={props.testid} onToggle={(e) => (e.currentTarget.open && !found ? look() : undefined)}>
      <summary>Import from the card</summary>
      <div className="form-row">
        <button type="button" className="small" disabled={busy} onClick={look} data-testid="card-look">
          Look again
        </button>
        <span className="muted small" data-testid="card-says">
          {found === null
            ? "Looking for the brain's SD card…"
            : found.card === null
              ? "No SD card with vexsim's logs found: put the brain's card in this computer, then look again."
              : `The card at ${found.card}: ${found.logs.length} of vexsim's logs.`}
        </span>
      </div>
      {found?.card && found.logs.length > 0 && (
        <fieldset className="choices stack">
          <legend>Its logs, newest last</legend>
          {found.logs.map((log) => {
            const on = chosen.includes(log.name);
            return (
              <label key={log.name}>
                <input type="checkbox" checked={on} onChange={() => setChosen(on ? chosen.filter((n) => n !== log.name) : [...chosen, log.name])} data-testid="card-log" />{" "}
                <code>{log.name}</code>{" "}
                <span className="muted small">
                  {[log.detail, fileSize(log.size), when(log.modified)].filter(Boolean).join(", ")}
                </span>
              </label>
            );
          })}
        </fieldset>
      )}
      {found?.card && (
        <div className="form-row">
          <label className="field grow">
            <span>Into the folder</span>
            <input value={folder} onChange={(e) => setFolder(e.target.value)} spellCheck={false} data-testid="card-folder" />
          </label>
          <button type="button" disabled={busy || chosen.length === 0 || !folder.trim()} onClick={copy} data-testid="card-copy">
            Copy them in
          </button>
        </div>
      )}
      {said && (
        <p className="muted small" data-testid="card-copied">
          {said}
        </p>
      )}
      {problem && <p className="small warning-text">{problem}</p>}
    </details>
  );
}
