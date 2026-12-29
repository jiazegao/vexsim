import { useEffect, useState } from "react";
import { api } from "../api";
import { useDialogFocus } from "../dialogfocus";
import type { ConvertedRoute } from "../protocol";
import { splitKey } from "../tabkey";
import { ChangedFiles } from "./ExportDialog";

/** "Convert…": an FBLib route from before FBLib's routines were C++ (library: fblib), written
 * into its project's auton file as a routine, as `vexsim route convert` does. First what it
 * would write, then, on Convert, written, and `onConverted` opens the routine. The route's file
 * stays. It reads the auton file as it was last saved: of `unsaved` (routines and routes with
 * changes not saved, in their tabs), it names that file's. */
export function ConvertDialog(props: { route: string; unsaved: readonly string[]; onClose: () => void; onConverted: (done: ConvertedRoute) => void }) {
  const [plan, setPlan] = useState<ConvertedRoute | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const box = useDialogFocus<HTMLDivElement>(); // for Escape
  const close = () => !busy && props.onClose(); // (a routine that's being written will open: it's too late to cancel)
  useEffect(() => {
    let current = true;
    api
      .planConversion(props.route)
      .then((found) => current && setPlan(found))
      .catch((problem: Error) => current && setError(problem.message));
    return () => {
      current = false;
    };
  }, [props.route]);
  const open = plan ? props.unsaved.map(splitKey).filter((key) => key.routine !== null && key.file === plan.path) : [];
  const write = async () => {
    setBusy(true);
    setError(null);
    try {
      props.onConverted(await api.convertRoute(props.route));
    } catch (problem) {
      setError((problem as Error).message);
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
        aria-labelledby="convert-title"
        onClick={(e) => e.stopPropagation()}
        onKeyDown={(e) => {
          e.stopPropagation(); // not the route's keys, behind it
          if (e.key === "Escape") close();
        }}
        data-testid="convert-dialog"
      >
        <div className="dialog-head">
          <h2 id="convert-title">Convert {props.route.split("/").at(-1)} into a routine</h2>
        </div>
        <p className="muted small">
          FBLib's routines are C++, in their project's auton file. This writes the route there as one, each step as FBLib's own call, and registers it with FBLib's selector under the route's name. Then it opens in the maker, with the route's robot, field and start in the run bar, to run as the route did.
        </p>
        {open.length > 0 && (
          <p className="small warning-text" data-testid="convert-unsaved">
            {open.map((key) => key.routine).join(", ")} {open.length === 1 ? "has" : "have"} changes not saved in that file: save them first, or the two clash when you do.
          </p>
        )}
        {!plan && !error && <p className="muted small">Looking at the project…</p>}
        {plan && (
          <>
            <h3>Routine</h3>
            <p className="small" data-testid="convert-routine">
              <code>{plan.function}()</code>, registered as "{plan.routine}"
            </p>
            <h3>File</h3>
            <ChangedFiles files={[plan.file]} open testid="convert" />
            {plan.notes.map((note) => (
              <p key={note} className="small" data-testid="convert-note">
                {note}
              </p>
            ))}
          </>
        )}
        {error && (
          <p className="bad small" role="alert" data-testid="convert-error">
            {error}
          </p>
        )}
        <div className="actions">
          <button type="button" onClick={close} aria-disabled={busy || undefined} data-testid="convert-close">
            Cancel
          </button>
          <button type="button" className="primary" disabled={!plan || busy} onClick={write} title="Write it into the auton file (vexsim route convert)" data-testid="convert-write">
            {busy ? "Converting…" : "Convert"}
          </button>
        </div>
      </div>
    </div>
  );
}
