import { useState } from "react";
import { api } from "../api";
import { useDialogFocus } from "../dialogfocus";
import type { WorkspaceItem } from "../protocol";
import type { ScenarioTask } from "../scenarios";
import { newScenarioPath, SCENARIO_TASKS, startingWith } from "../scenarios";

/** "New scenario…": a benchmark scenario to start from: a name, the robot it drives, the field
 * (or none), its task, and where its file goes (beside the other scenarios). The server writes
 * it, never over a file, with the task's built-in controllers and what else a scenario can hold
 * written in it as comments; it opens in its editor, and on the Bench page. */
export function NewScenarioDialog(props: {
  scenarios: WorkspaceItem[];
  robots: WorkspaceItem[];
  fields: WorkspaceItem[];
  robot: string; // the run form's, to start with
  field: string;
  taken: string[]; // every path in the workspace
  onCreated: (path: string) => void;
  onClose: () => void;
}) {
  const [name, setName] = useState("New scenario");
  const [robot, setRobot] = useState(() => startingWith(props.robots.map((r) => r.path), props.robot));
  const [field, setField] = useState(() => (props.fields.some((f) => f.path === props.field) ? props.field : ""));
  const [task, setTask] = useState<ScenarioTask>("move_to_point");
  const [edited, setEdited] = useState<string | null>(null); // the file, if typed (else it follows the name)
  const path = edited ?? newScenarioPath(props.scenarios.map((s) => s.path), name, props.taken);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const first = useDialogFocus<HTMLInputElement>();

  const create = async () => {
    setBusy(true);
    setError(null);
    try {
      const made = await api.newScenario({ path, name: name.trim() || "New scenario", robot, field: field || null, task });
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
        aria-labelledby="new-scenario-title"
        onClick={(e) => e.stopPropagation()}
        onKeyDown={(e) => e.key === "Escape" && props.onClose()}
        onSubmit={(e) => {
          e.preventDefault();
          if (!busy) create();
        }}
        data-testid="new-scenario-dialog"
      >
        <div className="dialog-head">
          <h2 id="new-scenario-title">New scenario</h2>
        </div>
        <p className="muted small">
          A task for a robot to do many times over on the Bench page, each localizer with each controller. It opens in its editor, with the task's built-in controllers and
          what else a scenario can hold (disturbances, what each seed varies, a controller's options) written in it as comments.
        </p>
        <label className="field">
          <span>Name</span>
          <input ref={first} value={name} onChange={(e) => setName(e.target.value)} data-testid="new-scenario-name" />
        </label>
        <label className="field">
          <span>Robot</span>
          <select value={robot} onChange={(e) => setRobot(e.target.value)} data-testid="new-scenario-robot">
            {props.robots.length === 0 && <option value="">No robot configs in this workspace</option>}
            {props.robots.map((item) => (
              <option key={item.path} value={item.path}>
                {item.name}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>Field</span>
          <select value={field} onChange={(e) => setField(e.target.value)} data-testid="new-scenario-field">
            <option value="">None: an empty field</option>
            {props.fields.map((item) => (
              <option key={item.path} value={item.path}>
                {item.name}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>Task</span>
          <select value={task} onChange={(e) => setTask(e.target.value as ScenarioTask)} data-testid="new-scenario-task">
            {SCENARIO_TASKS.map(([id, label]) => (
              <option key={id} value={id}>
                {label}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>File</span>
          <input value={path} onChange={(e) => setEdited(e.target.value)} spellCheck={false} data-testid="new-scenario-path" />
        </label>
        {error && (
          <p className="bad small" role="alert" data-testid="new-scenario-error">
            {error}
          </p>
        )}
        <div className="actions">
          <button type="button" onClick={props.onClose}>
            Cancel
          </button>
          <button type="submit" className="primary" disabled={busy || !path.trim() || !robot} data-testid="new-scenario-create">
            {busy ? "Creating…" : "Create"}
          </button>
        </div>
      </form>
    </div>
  );
}
