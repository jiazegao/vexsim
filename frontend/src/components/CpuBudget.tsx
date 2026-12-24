import { picks, range } from "../cpu";
import type { CpuFront } from "../protocol";
import { fixed } from "../pose";

export function CpuBudget({ result }: { result: CpuFront }) {
  const band = result.band;
  const ranged = !!band && band[0] < band[1];
  return (
    <section data-testid="cpu-budget">
      <h3>Brain CPU · {result.source}</h3>
      <p className="muted small">
        {result.budget}% total budget · control response under {result.control_ms} ms · within {result.epsilon} in of the lowest p95.
        CPU time is the mean MCL update, or the largest periodic task mean when MCL is absent.
        {ranged && ` In brackets: for a Brain ${fixed(band[0], 0)} and ${fixed(band[1], 0)} times slower than this computer, in place of ${fixed(result.factor, 0)}.`}
      </p>
      {!!result.changed?.length && <p className="warn">Since the costs were recorded: {result.changed.join("; ")}.</p>}
      <table className="data">
        <thead><tr><th>Run / setting</th><th>Brain ms</th><th>CPU (%)</th><th>Control ms</th><th>Localization p95</th><th>Selection</th></tr></thead>
        <tbody>{result.points.map(p => (
          <tr key={JSON.stringify([p.run, p.setting])}>
            <td>{p.run} / {p.setting}</td>
            <td>{fixed(p.brain_ms, 3)}{range(p.brain_low_ms, p.brain_high_ms, 3)}</td>
            <td>{fixed(p.utilization_pct, 2)}{range(p.utilization_low_pct, p.utilization_high_pct, 2)}</td>
            <td>{p.control_ms == null ? "unknown" : fixed(p.control_ms, 3)}{range(p.control_low_ms, p.control_high_ms, 3)}</td>
            <td>{p.p95_in == null ? "—" : `${fixed(p.p95_in, 3)} in`}</td>
            <td>{picks(p, result)}</td>
          </tr>
        ))}</tbody>
      </table>
      {!result.points.some(p => p.best_in_budget) && (
        <p>No setting with every seed's result and a known control response met both limits{ranged ? ` at ${fixed(result.factor, 0)}×` : ""}.</p>
      )}
      <p className="small">{result.advice}</p>
    </section>
  );
}
