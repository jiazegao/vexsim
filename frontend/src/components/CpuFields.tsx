import type { CpuForm, CpuLimitsForm } from "../cpu";
import { CPU_LIMITS, costsThere, costsToCharge, othersCosts } from "../cpu";
import type { RunRecord, WorkspaceItem } from "../protocol";
import { runFileLabel } from "../runfiles";

/** What to do about the time a PROS program's code takes on a Brain (`--cpu`), as the run bar,
 * the Bench page and the Sweeps page ask it: nothing, measure it on this computer, or charge what
 * a run was measured at. Fields to stand in a form's row; `limits`: what a benchmark's or a
 * sweep's settings are held to once their time is known. */
export function CpuFields(props: {
  value: CpuForm;
  onChange: (value: CpuForm) => void;
  runs: readonly RunRecord[]; // the recorded runs, some of them measured
  items: readonly WorkspaceItem[];
  programs?: readonly string[] | null; // whose costs can be charged (a program's are no other's); null: any
  limits?: CpuLimitsForm;
  onLimits?: (limits: CpuLimitsForm) => void;
  // a sweep's: its saved runs may each ask for their own, and do unless something's picked here;
  // whether some do (the limits hold for theirs too)
  saved?: { counted: boolean };
  testid?: string;
}) {
  const { value, onChange, limits, onLimits } = props;
  const id = props.testid ?? "cpu";
  const set = (change: Partial<CpuForm>) => onChange({ ...value, ...change });
  const costs = costsToCharge(props.runs, props.items, props.programs ?? null);
  const listed = [...costs.runs, ...costs.files].some((found) => found.path === value.costs);
  const sessions = props.items.filter((item) => item.kind === "calsession");
  const timed = value.mode === "measure" && value.session !== "";
  const counts = value.mode === "measure" || value.mode === "charge";
  const theirs = value.mode === "charge" ? othersCosts(value.costs, props.runs, props.items, props.programs ?? null) : null;
  return (
    <>
      <label
        className="field"
        title="What the program's code costs a Brain (vexsim run --cpu). Not counted: it takes no simulated time. Measured: timed on this computer as it runs, which changes nothing in the simulation; what it comes to on a Brain is an estimate, and a run keeps its costs. Charged: the code takes as long as a measured run's did, so its loops come late and its readings age as they would on the robot."
      >
        <span>Brain CPU</span>
        <select value={value.mode} onChange={(e) => set({ mode: e.target.value as CpuForm["mode"] })} data-testid={id}>
          {props.saved && <option value="">As each saved run asks</option>}
          <option value={props.saved ? "off" : ""}>Not counted: code takes no time</option>
          <option value="measure">Measured on this computer</option>
          <option value="charge">Charged, from a measured run</option>
        </select>
      </label>
      {value.mode === "charge" && (
        <label className="field cpu-costs" title="The time each task's work took in one run that was measured, as a Brain would take (--cpu-costs): a recorded run's, or a file vexsim run --cpu measure --cpu-out wrote. They're one program's: no other can be charged with them.">
          <span>Costs to charge</span>
          <select value={value.costs} onChange={(e) => set({ costs: e.target.value })} data-testid={`${id}-costs`}>
            <option value="">{costs.runs.length + costs.files.length ? "Pick a measured run…" : "None yet: measure a run first"}</option>
            {value.costs && !listed && <option value={value.costs}>{`${runFileLabel(value.costs)}${costsThere(value.costs, props.runs, props.items) ? "" : " (not found)"}`}</option>}
            {costs.runs.length > 0 && (
              <optgroup label="Measured runs">
                {costs.runs.map((found) => (
                  <option key={found.path} value={found.path}>
                    {found.label}
                  </option>
                ))}
              </optgroup>
            )}
            {costs.files.length > 0 && (
              <optgroup label="Files">
                {costs.files.map((found) => (
                  <option key={found.path} value={found.path}>
                    {found.label}
                  </option>
                ))}
              </optgroup>
            )}
          </select>
        </label>
      )}
      {value.mode === "measure" && (
        <label className="field" title="A calibration session whose CPU test timed the same sums on your Brain (--cpu-session): how much slower than this computer it is, measured. With none, that's a guess.">
          <span>Brain timed by</span>
          <select value={value.session} onChange={(e) => set({ session: e.target.value })} data-testid={`${id}-session`}>
            <option value="">No session: assumed</option>
            {value.session && !sessions.some((item) => item.path === value.session) && <option value={value.session}>{value.session} (not found)</option>}
            {sessions.map((item) => (
              <option key={item.path} value={item.path} title={item.detail}>
                {item.path}
              </option>
            ))}
          </select>
        </label>
      )}
      {counts && (
        <label
          className="field narrow-ish"
          title={
            value.mode === "charge"
              ? "Charge the same costs as if a Brain were this many times slower than the computer they were measured on (--cpu-factor). Empty: as slow as the recording took it to be."
              : "How many times slower than this computer a Brain is taken to be (--cpu-factor). Empty: 25, which nobody has measured, with a range of 15 to 35."
          }
        >
          <span>Brain slower by (×)</span>
          <input
            inputMode="decimal"
            value={timed ? "" : value.factor}
            onChange={(e) => set({ factor: e.target.value })}
            disabled={timed}
            placeholder={timed ? "as timed" : value.mode === "charge" ? "as recorded" : "25"}
            data-testid={`${id}-factor`}
          />
        </label>
      )}
      {theirs && (
        <p className="small warning-text cpu-none" role="status" data-testid={`${id}-theirs`}>
          {theirs}
        </p>
      )}
      {(counts || (value.mode === "" && props.saved?.counted)) && limits && onLimits && (
        <>
          <Limit label="CPU budget (%)" title="The most of a Brain's time a setting may use to count as within budget (--cpu-budget)" value={limits.budget} usual={CPU_LIMITS.budget} onChange={(budget) => onLimits({ ...limits, budget })} testid={`${id}-budget`} />
          <Limit
            label="As good as the best (in)"
            title="The cheapest setting is picked of those whose localization error (p95) is within this of the lowest (--cpu-epsilon)"
            value={limits.epsilon}
            usual={CPU_LIMITS.epsilon}
            onChange={(epsilon) => onLimits({ ...limits, epsilon })}
            testid={`${id}-epsilon`}
          />
          <Limit label="Control within (ms)" title="A control loop's response must be under this for its setting to count as within budget (--cpu-control-ms)" value={limits.control} usual={CPU_LIMITS.control} onChange={(control) => onLimits({ ...limits, control })} testid={`${id}-control`} />
        </>
      )}
    </>
  );
}

function Limit(props: { label: string; title: string; value: string; usual: string; onChange: (value: string) => void; testid: string }) {
  return (
    <label className="field narrow-ish" title={props.title}>
      <span>{props.label}</span>
      <input inputMode="decimal" value={props.value} onChange={(e) => props.onChange(e.target.value)} placeholder={props.usual} data-testid={props.testid} />
    </label>
  );
}
