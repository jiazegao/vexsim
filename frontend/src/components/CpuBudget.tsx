import { brainText, picks, range } from "../cpu";
import type { CpuFront } from "../protocol";
import { fixed } from "../pose";

/** What a benchmark's or a sweep's code costs a Brain: a table, or one for each way its runs'
 * time was counted (a sweep's saved runs can each have their own). */
export function CpuBudget({ result }: { result: CpuFront }) {
  return (
    <section data-testid="cpu-budget">
      {[result, ...(result.others ?? [])].map((way) => (
        <CpuTable key={way.points[0]?.run} result={way} />
      ))}
      <p className="small">{result.advice}</p>
    </section>
  );
}

function CpuTable({ result }: { result: CpuFront }) {
  const band = result.band;
  const ranged = !!band && band[0] < band[1];
  return (
    <>
      <h3>Brain CPU · {result.source}</h3>
      <p className="muted small">
        {result.budget}% total budget · control response under {result.control_ms} ms · within {result.epsilon} in of the lowest p95.
        CPU time is the mean MCL update, or the largest periodic task mean when MCL is absent. {brainText(result)}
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
        <p>No setting with every seed's result, every task's cost and a known control response met both limits{ranged ? ` at ${fixed(result.factor, 0)}×` : ""}.</p>
      )}
    </>
  );
}
