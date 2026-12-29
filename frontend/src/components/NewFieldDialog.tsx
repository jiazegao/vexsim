import { useEffect, useState } from "react";
import { api } from "../api";
import { useDialogFocus } from "../dialogfocus";
import { newFieldPath } from "../design";
import type { FieldExample, WorkspaceItem } from "../protocol";

/** "New field…": a name, what to start from (an empty field, its walls only, or a copy of one
 * of vexsim's example fields), and where its file goes. The server writes the file, never over
 * one, and the field opens in its editor's Design view, its forms beside its diagram. */
export function NewFieldDialog(props: {
  fields: WorkspaceItem[];
  taken: string[]; // every path in the workspace
  onCreated: (path: string) => void;
  onClose: () => void;
}) {
  const [name, setName] = useState("New field");
  const [start, setStart] = useState(""); // "": an empty field; else an example's file
  const [examples, setExamples] = useState<FieldExample[]>([]);
  const [edited, setEdited] = useState<string | null>(null); // the file, if typed (else it follows the name)
  const path =
    edited ??
    newFieldPath(
      props.fields.map((f) => f.path),
      name,
      props.taken,
    );
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const first = useDialogFocus<HTMLInputElement>();
  useEffect(() => {
    api
      .fieldExamples()
      .then(setExamples)
      .catch(() => setExamples([])); // an empty field all the same
  }, []);

  const create = async () => {
    setBusy(true);
    setError(null);
    try {
      const made = await api.newField({ path, name: name.trim() || "New field", example: start || null });
      props.onCreated(made.path);
    } catch (problem) {
      setError((problem as Error).message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="overlay" role="presentation" onClick={props.onClose}>
      <form
        className="dialog new-robot"
        role="dialog"
        aria-modal="true"
        aria-labelledby="new-field-title"
        onClick={(e) => e.stopPropagation()}
        onKeyDown={(e) => e.key === "Escape" && props.onClose()}
        onSubmit={(e) => {
          e.preventDefault();
          if (!busy) create();
        }}
        data-testid="new-field-dialog"
      >
        <div className="dialog-head">
          <h2 id="new-field-title">New field</h2>
        </div>
        <p className="muted small">
          It opens in its editor's Design view, beside the field: add its obstacles and pieces there, then drag them where they go (README, section 5).
        </p>
        <label className="field">
          <span>Name</span>
          <input ref={first} value={name} onChange={(e) => setName(e.target.value)} data-testid="new-field-name" />
        </label>
        <label className="field">
          <span>Start from</span>
          <select value={start} onChange={(e) => setStart(e.target.value)} data-testid="new-field-start">
            <option value="">An empty field, 144 × 144 in: its walls only</option>
            {examples.length > 0 && (
              <optgroup label="A copy of vexsim's example">
                {examples.map((example) => (
                  <option key={example.file} value={example.file}>
                    {example.name} ({example.detail})
                  </option>
                ))}
              </optgroup>
            )}
          </select>
        </label>
        <label className="field">
          <span>File</span>
          <input value={path} onChange={(e) => setEdited(e.target.value)} spellCheck={false} data-testid="new-field-path" />
        </label>
        {error && (
          <p className="bad small" role="alert" data-testid="new-field-error">
            {error}
          </p>
        )}
        <div className="actions">
          <button type="button" onClick={props.onClose}>
            Cancel
          </button>
          <button type="submit" className="primary" disabled={busy || !path.trim()} data-testid="new-field-create">
            {busy ? "Creating…" : "Create"}
          </button>
        </div>
      </form>
    </div>
  );
}
