import type { CpuFront } from "../protocol";
import { fixed } from "../pose";

export function CpuBudget({ result }: { result: CpuFront }) {
  return (
    <section data-testid="cpu-budget">
      <h3>Brain CPU · {result.source}</h3>
      <p className="muted small">
        {result.budget}% total budget · control response under {result.control_ms} ms · within {result.epsilon} in of the lowest p95.
        CPU time is the mean MCL update, or the largest periodic task mean when MCL is absent.
      </p>
      <table className="data">
        <thead><tr><th>Run / setting</th><th>Brain ms</th><th>CPU</th><th>Control ms</th><th>Localization p95</th><th>Selection</th></tr></thead>
        <tbody>{result.points.map(p => (
          <tr key={JSON.stringify([p.run, p.setting])}>
            <td>{p.run} / {p.setting}</td>
            <td>{fixed(p.brain_ms, 3)}</td>
            <td>{p.utilization_pct == null ? "—" : `${fixed(p.utilization_pct, 2)}%`}</td>
            <td>{p.control_ms == null ? "unknown" : fixed(p.control_ms, 3)}</td>
            <td>{p.p95_in == null ? "—" : `${fixed(p.p95_in, 3)} in`}</td>
            <td>
              {p.complete === false
                ? `not compared: ${p.trials} of its ${p.asked} seeds gave a result`
                : [p.front && "Pareto front", p.cheapest_near_best && "cheapest near best", p.best_in_budget && "best in budget"].filter(Boolean).join(" · ") || "–"}
            </td>
          </tr>
        ))}</tbody>
      </table>
      {!result.points.some(p => p.best_in_budget) && <p>No setting with every seed's result and a known control response met both limits.</p>}
      <p className="small">{result.advice}</p>
    </section>
  );
}
