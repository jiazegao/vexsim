import type { BenchForm } from "../../bench";
import { gridWords, MOST_TRIALS, runsCode } from "../../bench";
import { CpuFields } from "../../components/CpuFields";
import { poolWorkers } from "../../jobs";
import type { RunRecord, ScenarioInfo, WorkspaceItem } from "../../protocol";
import { seedRanges } from "../../seeds";

/** What a benchmark of a scenario runs, and how (`vexsim bench`'s options but the motor rules,
 * which are beside the scenario): the localizers and controllers, the seeds or a grid of robots by
 * runs, the workers, the worst cases, and its robot code's time on a Brain. */
export function BenchOptions(props: {
  info: ScenarioInfo;
  form: BenchForm;
  onChange: (change: Partial<BenchForm>) => void;
  runs: readonly RunRecord[]; // the recorded runs, some of them measured
  items: readonly WorkspaceItem[];
}) {
  const { info, form, onChange } = props;
  const own = info.robot_seeds && info.run_seeds ? { robots: info.robot_seeds, runs: info.run_seeds } : null;
  const toggle = (list: string[], name: string) => (list.includes(name) ? list.filter((n) => n !== name) : [...list, name]);
  const code = runsCode(form, info);
  const programs = info.controllers.flatMap((c) => (c.program && form.controllers.includes(c.name) ? [c.program] : []));
  const typeGrid = (grid: boolean) =>
    // (the boxes begin with the scenario's own grid, or a small one)
    onChange(grid && !form.robots && !form.runs ? { grid, robots: own ? seedRanges(own.robots) : "0-4", runs: own ? seedRanges(own.runs) : "0-4" } : { grid });
  return (
    <>
      <div className="form-row">
        <fieldset className="choices" data-testid="bench-localizers">
          <legend>Localizers</legend>
          {info.localizers.map((name) => (
            <label key={name}>
              <input type="checkbox" checked={form.localizers.includes(name)} onChange={() => onChange({ localizers: toggle(form.localizers, name) })} /> {name}
            </label>
          ))}
        </fieldset>
        <fieldset className="choices" data-testid="bench-controllers">
          <legend>Controllers</legend>
          {info.controllers.map((c) => (
            <label key={c.name} title={c.project ? `PROS project ${c.project}` : c.kind}>
              <input type="checkbox" checked={form.controllers.includes(c.name)} onChange={() => onChange({ controllers: toggle(form.controllers, c.name) })} /> {c.name}
            </label>
          ))}
        </fieldset>
      </div>
      <div className="form-row">
        <label className="field" title="Each seed is a robot and a run of its own. In a grid every robot does every run, which tells the spread of one robot's runs from the differences between robots">
          <span>Trials</span>
          <select value={form.grid ? "grid" : ""} onChange={(e) => typeGrid(e.target.value === "grid")} data-testid="bench-trials">
            <option value="">{own ? `The scenario's grid: ${gridWords(own.robots, own.runs)}` : "Seeds, each a robot and a run"}</option>
            <option value="grid">{own ? "Another grid of robots by runs" : "A grid of robots by runs"}</option>
          </select>
        </label>
        {form.grid ? (
          <>
            <label className="field narrow-ish" title="Each robot is a seed: its sensors err the same way in all its runs. Like 0-9 or 0, 1, 2 (--robot-seeds)">
              <span>Robots' seeds</span>
              <input value={form.robots} onChange={(e) => onChange({ robots: e.target.value })} placeholder="0-9" spellCheck={false} data-testid="bench-robot-seeds" />
            </label>
            <label className="field narrow-ish" title="Each run is a seed: where the robot starts, its battery, its sensors' noise. Every robot does every one. Like 0-9 or 0, 1, 2 (--run-seeds)">
              <span>Runs' seeds</span>
              <input value={form.runs} onChange={(e) => onChange({ runs: e.target.value })} placeholder="0-9" spellCheck={false} data-testid="bench-run-seeds" />
            </label>
          </>
        ) : (
          !own && (
            <>
              <label className="field narrow-ish">
                <span>Seeds</span>
                <input type="number" min={1} max={MOST_TRIALS} value={form.seeds} onChange={(e) => onChange({ seeds: e.target.value })} data-testid="bench-seeds" />
              </label>
              <label className="field narrow-ish">
                <span>From seed</span>
                <input type="number" min={0} value={form.first} onChange={(e) => onChange({ first: e.target.value })} data-testid="bench-first-seed" />
              </label>
            </>
          )
        )}
        <label className="field narrow-ish" title="Worker processes (default: all but one of this computer's cores, or half of them to measure Brain CPU)">
          <span>Workers</span>
          <input type="number" min={1} max={64} placeholder={String(poolWorkers(form.cpu.mode === "measure" && code))} value={form.workers} onChange={(e) => onChange({ workers: e.target.value })} data-testid="bench-workers" />
        </label>
        <label className="check" title="Run each combination's worst trial again with full telemetry, to watch on the field">
          <input type="checkbox" checked={form.worst} onChange={(e) => onChange({ worst: e.target.checked })} data-testid="bench-worst" /> Keep the worst cases
        </label>
      </div>
      {(info.controllers.some((c) => c.native) || form.cpu.mode !== "") && (
        <div className="cpu-fields">
          <CpuFields value={form.cpu} onChange={(cpu) => onChange({ cpu })} runs={props.runs} items={props.items} programs={programs} limits={form.limits} onLimits={(limits) => onChange({ limits })} testid="bench-cpu" />
          {form.cpu.mode !== "" && !code && (
            <p className="muted small cpu-none" data-testid="bench-cpu-none">
              None of the controllers picked is robot code (a PROS project, or vexsim's own motions), so there's no CPU time to count.
            </p>
          )}
        </div>
      )}
    </>
  );
}
