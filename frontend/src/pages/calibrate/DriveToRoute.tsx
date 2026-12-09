import { useState } from "react";
import { driveValues } from "../../calibration";
import type { WorkspaceItem } from "../../protocol";

/** A fitted drive model (its route drive: line) written into one of the workspace's routes: the
 * route opens in the autonomous maker with the numbers set in its drive: section, as an edit,
 * to look over and save there (Undo takes it out). */
export function DriveToRoute(props: { section: string; routes: readonly WorkspaceItem[]; onWrite: (route: string, values: Record<string, number>) => void }) {
  const values = driveValues(props.section);
  const [route, setRoute] = useState("");
  if (!values || !props.routes.length) return null;
  const picked = props.routes.some((r) => r.path === route) ? route : props.routes[0].path;
  return (
    <div className="form-row">
      <select value={picked} onChange={(e) => setRoute(e.target.value)} aria-label="The route to write it into" data-testid="drive-route">
        {props.routes.map((r) => (
          <option key={r.path} value={r.path}>
            {r.name} · {r.path}
          </option>
        ))}
      </select>
      <button type="button" className="small" onClick={() => props.onWrite(picked, values)} title="Open the route in the autonomous maker with these numbers in its drive: section, to look over and save there" data-testid="drive-write">
        Write into the route
      </button>
    </div>
  );
}
