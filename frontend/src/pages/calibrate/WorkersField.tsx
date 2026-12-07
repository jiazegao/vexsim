import { defaultWorkers } from "../../calibration";

/** How many simulations a calibration job runs at once (`--workers`), as the Bench and Sweeps
 * pages ask it: empty is vexsim's own number. */
export function WorkersField(props: { value: string; onChange: (text: string) => void; testid: string }) {
  return (
    <label className="field narrow-ish" title="Simulations run at once (default: this computer's cores, up to 8)">
      <span>Workers</span>
      <input type="number" min={1} max={64} placeholder={String(defaultWorkers())} value={props.value} onChange={(e) => props.onChange(e.target.value)} data-testid={props.testid} />
    </label>
  );
}
