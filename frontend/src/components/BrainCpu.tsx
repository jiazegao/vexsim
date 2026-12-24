import { range, responseText, timesText } from "../cpu";
import type { CpuProfile } from "../protocol";
import { fixed } from "../pose";

const ms = (v?: number | null) => v == null ? "–" : fixed(v, 3);

export function BrainCpu({ cpu }: { cpu: CpuProfile }) {
  return (
    <details open data-testid="brain-cpu">
      <summary>Brain CPU · {fixed(cpu.total_pct, 2)}%{range(cpu.total_low_pct, cpu.total_high_pct, 2)} · {cpu.source}</summary>
      <p>
        {timesText(cpu)} A slice is a task's work between two waits. {responseText(cpu)} Age is the period plus that. Times are in ms.
      </p>
      {!!cpu.changed?.length && <p className="warn">Since the costs were recorded: {cpu.changed.join("; ")}.</p>}
      <table className="data" aria-label="Brain CPU by task">
        <thead><tr>
          <th>Task</th><th>Priority</th><th>Period / p95</th><th>Slice mean / p95 / max</th>
          <th>Calls/s</th><th>Brain mean [range]</th><th>CPU</th><th>Response [range] / age</th>
        </tr></thead>
        <tbody>{cpu.tasks.map(t => (
          <tr key={t.id} className={t.overrun ? "warn" : undefined}>
            <td>#{t.id} {t.name}{t.overrun && " · overrun"}{t.approximate && " · approximate"}{t.missing_cost && " · no cost"}</td>
            <td>{t.priority}</td>
            <td>{ms(t.period_ms)} / {ms(t.period_p95_ms)}</td>
            <td>{ms(t.mean_ms)} / {ms(t.p95_ms)} / {ms(t.max_ms)}</td>
            <td>{fixed(t.calls_per_s, 0)}</td>
            <td>{ms(t.brain_mean_ms)} [{ms(t.brain_low_ms)}, {ms(t.brain_high_ms)}]</td>
            <td>{fixed(t.brain_pct, 2)}%</td>
            <td>{ms(t.response_ms)}{range(t.response_low_ms, t.response_high_ms, 3)} / {ms(t.reading_age_ms)}</td>
          </tr>
        ))}</tbody>
      </table>
    </details>
  );
}
