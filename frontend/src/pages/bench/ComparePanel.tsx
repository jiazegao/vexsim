import { useEffect, useRef, useState } from "react";
import { api } from "../../api";
import type { CompareForm } from "../../bench";
import {
  assumedDifferently,
  comboLabel,
  comboName,
  compareRequest,
  comparisonsJson,
  differenceNotes,
  endedEarlyText,
  intervalText,
  metricName,
  p95Text,
  readable,
  resultKey,
  SAME,
  seedsText,
  sourceOf,
  successText,
} from "../../bench";
import { ProblemBox } from "../../components/JobPanel";
import { saveFile } from "../../host";
import { fixed } from "../../pose";
import type { BenchComparison, BenchFolder, BenchResult, Combination, ResultAbout } from "../../protocol";
import { when } from "../../recording";
import { useScrollFocus } from "../../scrollfocus";

const VERDICTS: Record<BenchComparison["verdict"], { label: string; chip: string }> = {
  regression: { label: "Regression", chip: "verdict-regression" },
  improvement: { label: "Improvement", chip: "verdict-improvement" },
  "no regression": { label: "No regression", chip: "verdict-no-regression" },
};

/** `vexsim bench compare` on the page: B's trials against A's, paired by seed, A and B each a
 * benchmark run here or one in the folder, with its combination: each metric's change with
 * its 95% interval, success with McNemar's p, each rule B must keep to, and the verdict. */
export function ComparePanel(props: { saved: ResultAbout[]; folders: BenchFolder[]; shown: BenchResult | null }) {
  const [form, setForm] = useState<CompareForm>({ a: "", aCombo: "", b: SAME, bCombo: "", tradesTime: false });
  const [combos, setCombos] = useState<Record<string, Combination[]>>({});
  // the last answer, with the request it answers: shown only while the form asks the same (an
  // answer that comes after the form has changed is for the form as it was)
  const [answer, setAnswer] = useState<{ asked: string; comparisons: BenchComparison[] | null; problem: string | null } | null>(null);
  const [busy, setBusy] = useState(false);
  const asked = useRef(new Set<string>()); // the benchmarks whose combinations are read, or being read

  const choices = [
    ...props.saved.map((about) => ({ key: `result:${about.id}`, label: `${about.title}, ${when(about.created)}`, here: true })),
    ...props.folders.map((folder) => ({ key: `folder:${folder.path}`, label: `${folder.title} (${folder.path})`, here: false })),
  ];
  const known = new Set(choices.map((c) => c.key));
  // A: as picked while it's there; else the benchmark on show; else none yet (a benchmark is
  // read only once it's picked, or opened)
  const shownKey = props.shown ? resultKey(props.shown) : "";
  const a = known.has(form.a) ? form.a : known.has(shownKey) ? shownKey : "";
  const b = form.b !== SAME && known.has(form.b) ? form.b : SAME;
  const aCombos = combos[a] ?? [];
  const bCombos = combos[b === SAME ? a : b] ?? [];
  const picked = (name: string, among: Combination[]) => (among.some((c) => comboName(c) === name) ? name : "");
  const current: CompareForm = { ...form, a, b, aCombo: picked(form.aCombo, aCombos), bCombo: picked(form.bCombo, bCombos) };
  const checked = compareRequest(current, (key) => combos[key]);
  const asking = "request" in checked ? JSON.stringify(checked.request) : "";
  const answered = answer && answer.asked === asking ? answer : null;
  const comparisons = answered?.comparisons ?? null;
  const problem = answered?.problem ?? null;
  const one = b === SAME || b === a; // two combinations of one benchmark

  const { shown } = props;
  useEffect(() => {
    if (!shown) return;
    const key = resultKey(shown);
    asked.current.add(key); // (read already: the page shows it)
    setCombos((had) => ({ ...had, [key]: shown.combos }));
  }, [shown]);
  useEffect(() => {
    for (const key of [a, b]) {
      const source = sourceOf(key);
      if (!source || asked.current.has(key)) continue;
      asked.current.add(key);
      const reading = source.folder ? api.benchFolder(source.folder) : api.result<BenchResult>("bench", source.result ?? "");
      reading.then(
        (found) => setCombos((had) => ({ ...had, [key]: found.combos })),
        () => asked.current.delete(key),
      );
    }
  }, [a, b]);

  const change = (patch: Partial<CompareForm>) => setForm({ ...current, ...patch });
  const compare = async () => {
    if (!("request" in checked)) return;
    const { request } = checked;
    setBusy(true);
    try {
      setAnswer({ asked: asking, comparisons: await api.compareBench(request), problem: null });
    } catch (error) {
      setAnswer({ asked: asking, comparisons: null, problem: `Couldn't compare them: ${(error as Error).message}` });
    } finally {
      setBusy(false);
    }
  };
  const groups = (
    <>
      {choices.some((c) => c.here) && (
        <optgroup label="Run here">
          {choices
            .filter((c) => c.here)
            .map((c) => (
              <option key={c.key} value={c.key}>
                {c.label}
              </option>
            ))}
        </optgroup>
      )}
      {choices.some((c) => !c.here) && (
        <optgroup label="In the folder">
          {choices
            .filter((c) => !c.here)
            .map((c) => (
              <option key={c.key} value={c.key}>
                {c.label}
              </option>
            ))}
        </optgroup>
      )}
    </>
  );
  const comboOptions = (among: Combination[], other: string) => (
    <>
      <option value="">{one ? "Pick one" : `Each one ${other} has too`}</option>
      {among.map((c) => (
        <option key={comboName(c)} value={comboName(c)}>
          {comboLabel(c)}
        </option>
      ))}
    </>
  );

  return (
    <section className="card" data-testid="bench-compare">
      <h2>Compare</h2>
      <p className="muted small">
        B's trials against A's, paired by seed, as <code>vexsim bench compare</code> does: each metric's change with its 95% interval, success with McNemar's p, and whether B makes anything worse.
      </p>
      {choices.length === 0 ? (
        <p className="muted small">Nothing to compare yet: run a benchmark here, or one at a terminal into this folder (vexsim bench --out).</p>
      ) : (
        <>
          <div className="form-row">
            <label className="field wide">
              <span>A</span>
              <select value={a} onChange={(e) => change({ a: e.target.value })} data-testid="compare-a">
                {a === "" && <option value="">Pick one</option>}
                {groups}
              </select>
            </label>
            <label className="field wide">
              <span>A's combination</span>
              <select value={current.aCombo} onChange={(e) => change({ aCombo: e.target.value })} data-testid="compare-a-combo">
                {comboOptions(aCombos, "B")}
              </select>
            </label>
          </div>
          <div className="form-row">
            <label className="field wide">
              <span>B</span>
              <select value={b} onChange={(e) => change({ b: e.target.value })} data-testid="compare-b">
                <option value={SAME}>A's benchmark</option>
                {groups}
              </select>
            </label>
            <label className="field wide">
              <span>B's combination</span>
              <select value={current.bCombo} onChange={(e) => change({ bCombo: e.target.value })} data-testid="compare-b-combo">
                {comboOptions(bCombos, "A")}
              </select>
            </label>
          </div>
          <div className="form-row actions-row">
            <label className="check" title="Don't hold B's completion time to A's (vexsim bench compare --trades-time)">
              <input type="checkbox" checked={form.tradesTime} onChange={(e) => change({ tradesTime: e.target.checked })} data-testid="compare-trades-time" /> B trades time for accuracy
            </label>
            <span className="spacer" />
            {"why" in checked && <span className="muted small">{checked.why}</span>}
            {comparisons && comparisons.length > 0 && (
              <button
                type="button"
                onClick={() => saveFile(new Blob([comparisonsJson(comparisons)], { type: "application/json" }), "comparison.json")}
                title="The comparisons as vexsim bench compare --json writes them"
                data-testid="compare-json"
              >
                Download JSON
              </button>
            )}
            <button type="button" className="primary" disabled={busy || !("request" in checked)} onClick={compare} data-testid="compare-run">
              {busy ? "Comparing…" : "Compare"}
            </button>
          </div>
        </>
      )}
      {problem && <ProblemBox problem={{ error: problem, issues: [] }} />}
      {comparisons?.map((c) => (
        <ComparisonView key={`${c.a} ${c.b}`} comparison={c} />
      ))}
    </section>
  );
}

function assumedText(assumes: Record<string, string>): string {
  return (
    Object.entries(assumes)
      .map(([key, value]) => `${key}: ${value}`)
      .join(", ") || "nothing recorded"
  );
}

/** One combination against another: the verdict, each metric, success, timeouts, each rule. */
function ComparisonView(props: { comparison: BenchComparison }) {
  const c = props.comparison;
  const box = useScrollFocus<HTMLDivElement>();
  const verdict = VERDICTS[c.verdict];
  return (
    <div className="comparison" data-testid="comparison">
      <div className="result-head">
        <span className={`chip ${verdict.chip}`} data-testid="compare-verdict">
          {verdict.label}
        </span>
        {c.improved.length > 0 && <span className="small">in {c.improved.join(" and ")}</span>}
        <span className="muted small">
          {seedsText(c)}
          {c.trades_time ? "; B trades time for accuracy" : ""}
        </span>
      </div>
      <dl className="facts small">
        <dt>A</dt>
        <dd>{c.a}</dd>
        <dt>B</dt>
        <dd>{c.b}</dd>
      </dl>
      {assumedDifferently(c) && (
        <p className="small warning-text" data-testid="compare-assumed">
          The two assumed differently of what nobody has measured on a robot: A {assumedText(c.assumes.a)}; B {assumedText(c.assumes.b)}.
        </p>
      )}
      {differenceNotes(c).map((note) => (
        <p key={note} className="small warning-text" data-testid="compare-differs">
          {note}
        </p>
      ))}
      {c.grid && (
        <p className="small muted" data-testid="compare-grid">
          Trials that share a robot or a run aren't independent: the intervals and p allow for both.
        </p>
      )}
      <div className="table-scroll" ref={box} role="group" aria-label="Each metric, B against A">
        <table className="data compare" data-testid="compare-metrics">
          <thead>
            <tr>
              <th>Metric</th>
              <th className="num">A mean</th>
              <th className="num">B mean</th>
              <th className="num" title="The pairs' mean difference, with its 95% interval">
                B − A [95% interval]
              </th>
              <th className="num">95th percentile, A to B</th>
            </tr>
          </thead>
          <tbody>
            {c.metrics.map(readable).map((m) => (
              <tr key={m.metric}>
                <td>{metricName(m)}</td>
                <td className="num">{fixed(m.mean_a, 2)}</td>
                <td className="num">{fixed(m.mean_b, 2)}</td>
                <td className="num">{intervalText(m)}</td>
                <td className="num">{p95Text(m)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      <p className="small" data-testid="compare-success">
        Success: {successText(c.success)}. {endedEarlyText(c)}
      </p>
      <ul className="rules small" data-testid="compare-rules" aria-label="The rules, B against A">
        {c.rules.map((rule) => (
          <li key={rule.name} className={rule.holds ? "holds" : "fails"}>
            <span>{rule.holds ? "holds" : "FAILS"}</span> {rule.name}: {rule.detail}
          </li>
        ))}
      </ul>
    </div>
  );
}
