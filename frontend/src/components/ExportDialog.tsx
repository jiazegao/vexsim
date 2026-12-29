import { useEffect, useState } from "react";
import { api } from "../api";
import { useDialogFocus } from "../dialogfocus";
import type { ExportedFile, RoutesExport } from "../protocol";
import { plain, unsavedNote, unsavedRoutes } from "../routines";

const STATES: Record<string, string> = { new: "new", changed: "changes", unchanged: "as it is" };

/** What an export did, in a line. */
export function exportedText(done: RoutesExport): string {
  const written = done.files.filter((f) => f.state !== "unchanged").map((f) => f.path);
  const routines = done.routines.map((r) => `${r.name}()`).join(", ");
  return `Exported ${routines || "no routines"} into ${done.project}: ${written.length ? `wrote ${written.join(" and ")}` : "nothing changed"}.`;
}

/** The files a change to a project writes: each new, changed or as it is, with the change (open
 * to read at once: `open`). */
export function ChangedFiles(props: { files: readonly ExportedFile[]; open?: boolean; testid: string }) {
  return (
    <ul className="export-list" data-testid={`${props.testid}-files`}>
      {props.files.map((f) => (
        <li key={f.path} data-testid={`${props.testid}-file-${f.path}`} data-state={f.state}>
          <span className={`export-state ${f.state}`}>{STATES[f.state] ?? f.state}</span> <code>{f.path}</code>
          {f.diff && (
            <details open={props.open}>
              <summary className="small">{f.state === "new" ? "Its text" : "The change"}</summary>
              <pre className="export-diff">
                {f.diff.split("\n").map((line, i) => (
                  <span key={i} className={line.startsWith("+") && !line.startsWith("+++") ? "added" : line.startsWith("-") && !line.startsWith("---") ? "removed" : undefined}>
                    {line}
                    {"\n"}
                  </span>
                ))}
              </pre>
            </details>
          )}
        </li>
      ))}
    </ul>
  );
}

/** "Export…": a project's routes written into it as routines. First what it would write (each
 * file new, changed or as it is, with the change), then, on Export, written: only the files
 * that change. Once written it says what it did, unless `onExported` closes it. It reads the
 * routes' files: of `unsaved` (routes with changes not saved, in their tabs), it names the
 * project's. A project's copy of vexsim's motion library from an older vexsim is updated with
 * the export if that's ticked: a route that needs what the copy hasn't is left out until then. */
export function ExportDialog(props: { project: string; unsaved: readonly string[]; onClose: () => void; onExported: (done: RoutesExport) => void }) {
  const [plan, setPlan] = useState<RoutesExport | null>(null);
  const [updateLibrary, setUpdateLibrary] = useState(false);
  const [plannedFor, setPlannedFor] = useState(false); // the plan shown: whether it updates the library
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [done, setDone] = useState<string | null>(null);
  const box = useDialogFocus<HTMLDivElement>(); // for Escape
  const close = () => !busy && props.onClose(); // (what's being written is told of here)
  useEffect(() => {
    let current = true;
    api
      .planExport(props.project, updateLibrary)
      .then((found) => {
        if (!current) return;
        setPlan(found);
        setPlannedFor(updateLibrary);
        setError(null);
      })
      .catch((problem: Error) => current && setError(problem.message));
    return () => {
      current = false;
    };
  }, [props.project, updateLibrary]);
  const library = plan?.library ?? null;
  const changes = plan?.files.some((f) => f.state !== "unchanged") ?? false;
  const notSaved = unsavedNote(unsavedRoutes(props.project, props.unsaved));
  const write = async () => {
    setBusy(true);
    setError(null);
    try {
      const written = await api.exportRoutes(props.project, updateLibrary);
      setPlan(written);
      setDone(exportedText(written));
      props.onExported(written);
    } catch (problem) {
      setError((problem as Error).message);
    } finally {
      setBusy(false);
    }
  };
  return (
    <div className="overlay" role="presentation" onClick={close}>
      <div
        ref={box}
        tabIndex={-1}
        className="dialog export-routes"
        role="dialog"
        aria-modal="true"
        aria-labelledby="export-title"
        onClick={(e) => e.stopPropagation()}
        onKeyDown={(e) => {
          e.stopPropagation(); // not the route's keys, behind it
          if (e.key === "Escape") close();
        }}
        data-testid="export-dialog"
      >
        <div className="dialog-head">
          <h2 id="export-title">Export the routes to {props.project}</h2>
        </div>
        <p className="muted small">
          Each of the project's routes becomes a routine, for the robot: in <code>src/vexsim_autons.cpp</code>, which vexsim writes whole, declared in <code>include/custom/auton.hpp</code>, where vexsim's routine list and the team's
          selector can call it. Each step is the call the route made, so the routine drives as the route did.
        </p>
        {notSaved && (
          <p className="small warning-text" data-testid="export-unsaved">
            {notSaved}
          </p>
        )}
        {!plan && !error && <p className="muted small">Looking at the project…</p>}
        {plan && (
          <>
            {plan.routines.length > 0 && (
              <>
                <h3>Routines</h3>
                <ul className="export-list" data-testid="export-routines">
                  {plan.routines.map((r) => (
                    <li key={r.name}>
                      <code>{r.name}()</code>{" "}
                      <span className="muted">
                        from {r.route}, starts at ({r.start.map(plain).join(", ")})
                      </span>
                    </li>
                  ))}
                </ul>
              </>
            )}
            {plan.left_out.length > 0 && (
              <>
                <h3>Left out</h3>
                <ul className="export-list bad" data-testid="export-left-out">
                  {plan.left_out.map((why) => (
                    <li key={why}>{why}</li>
                  ))}
                </ul>
              </>
            )}
            {library && library.state !== "current" && !done && (
              <>
                <h3>Motion library</h3>
                <p className="small" data-testid="export-library" data-state={library.state}>
                  {library.says}
                </p>
                {library.can_update && (
                  <label className="small check">
                    <input type="checkbox" checked={updateLibrary} disabled={busy} onChange={(e) => setUpdateLibrary(e.target.checked)} data-testid="export-update-library" />
                    <span>Update it with this export. The routes that use it drive as this vexsim's motions do from then on: simulate them again.</span>
                  </label>
                )}
              </>
            )}
            {plan.files.length > 0 && <h3>Files</h3>}
            <ChangedFiles files={plan.files} testid="export" />
            {plan.notes.map((note) => (
              <p key={note} className="small">
                {note}
              </p>
            ))}
          </>
        )}
        {error && (
          <p className="bad small" role="alert" data-testid="export-error">
            {error}
          </p>
        )}
        {done && (
          <p className="small" role="status" data-testid="export-done">
            {done}
          </p>
        )}
        <div className="actions">
          <button type="button" onClick={close} aria-disabled={busy || undefined} data-testid="export-close">
            {done ? "Close" : "Cancel"}
          </button>
          <button type="button" className="primary" disabled={!plan || plannedFor !== updateLibrary || !changes || busy || !!done} onClick={write} data-testid="export-write">
            {busy ? "Exporting…" : done ? "Exported" : plan?.routines.length && !changes ? "Up to date" : "Export"}
          </button>
        </div>
      </div>
    </div>
  );
}
