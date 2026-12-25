import { capLines, comboLabel, controllerFacts, metricRows, rulesText, settingsFacts } from "../../bench";
import type { BenchResult } from "../../protocol";
import { assumed, told } from "../../recording";
import { useScrollFocus } from "../../scrollfocus";

/** What `vexsim bench` prints above its table: the motor rules, the sensors' preset, whether each
 * trial is checked at 15 s, what it was told, what it assumed of what nobody has measured, and how
 * its controllers rank under each voltage cap; then, folded, all it ran with. */
export function BenchSettings({ result }: { result: BenchResult }) {
  const ran = [
    result.rules && `Motor rules: ${rulesText(result)}`,
    result.sensor_preset && `Sensor preset: ${result.sensor_preset}`,
    result.check_awp != null && `15 s check: ${result.check_awp ? "on" : "off"}`,
  ].filter(Boolean);
  const [said, assumptions] = [told(result), assumed(result)];
  const controllers = (result.controller_settings ?? []).map(controllerFacts);
  return (
    <>
      {ran.length > 0 && (
        <p className="muted small" data-testid="bench-ran">
          {ran.join(" · ")}
        </p>
      )}
      {said && (
        <p className="muted small" data-testid="bench-told">
          {said}
        </p>
      )}
      {assumptions && (
        <p className="muted small" data-testid="bench-assumes">
          {assumptions}
        </p>
      )}
      {result.cap_ranking && (
        <div className="small" data-testid="bench-cap-ranking">
          {capLines(result.cap_ranking).map((line) => (
            <div key={line}>{line}</div>
          ))}
        </div>
      )}
      <details data-testid="bench-settings">
        <summary>How it was run</summary>
        <dl className="facts small">
          {settingsFacts(result).map(([what, how]) => (
            <Fact key={what} what={what}>
              {how}
            </Fact>
          ))}
          {controllers.length > 0 && (
            <Fact what="Controllers">
              {controllers.map((c) => (
                <div key={c.name}>
                  <b>{c.name}</b>: {c.text}
                </div>
              ))}
            </Fact>
          )}
        </dl>
      </details>
    </>
  );
}

function Fact(props: { what: string; children: React.ReactNode }) {
  return (
    <>
      <dt>{props.what}</dt>
      <dd>{props.children}</dd>
    </>
  );
}

/** Every metric of a benchmark's trials, a row each (summary.csv's numbers), folded: the table
 * above it has those a benchmark is mostly judged by. */
export function EveryMetric({ result }: { result: BenchResult }) {
  const box = useScrollFocus<HTMLDivElement>();
  return (
    <details data-testid="bench-metrics">
      <summary>Every metric</summary>
      <p className="small muted">Mean / 95th percentile, over the trials that have one. Over a number: its median, and the most.</p>
      <div className="table-scroll" ref={box} role="group" aria-label="Every metric of each combination">
        <table className="data wide">
          <thead>
            <tr>
              <th>Metric</th>
              {result.combos.map((c) => (
                <th key={comboLabel(c)} className="num">
                  {comboLabel(c)}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {metricRows(result).map((row) => (
              <tr key={row.label}>
                <td>{row.label}</td>
                {row.cells.map((cell, i) => (
                  <td key={comboLabel(result.combos[i])} className="num" title={cell?.more}>
                    {cell?.text ?? "–"}
                  </td>
                ))}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </details>
  );
}
