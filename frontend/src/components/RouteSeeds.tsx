import { useEffect, useRef, useState } from "react";
import { isActive, useJob } from "../jobs";
import type { RouteSeeds as Tried, StartJob } from "../protocol";
import type { LemPose } from "../route";
import { MAX_SEEDS, offText, seedCount, seedsSummary, seedTrouble } from "../routeseeds";
import { useScrollFocus } from "../scrollfocus";
import { endedWell, resultsText } from "../sweeps";

/** The route as it is, tried over several seeds side by side: how far off each step ended over
 * them, how it ended, how long the whole takes, and which seeds went wrong, each to look at by
 * itself. A change to the route stops it, and so does leaving its tab. */
export function RouteSeeds(props: {
  wanted: string; // the route, its noise and what it's run with, as they are: another once one changes
  request: (seeds: number) => StartJob;
  runnable: boolean; // it reads, and has no errors
  active: boolean; // its tab is the one on show
  ends: readonly (LemPose | null)[]; // where each step that goes somewhere is planned to end, if known
  seed: number; // the one run's
  onSeed: (seed: number) => void; // shows that seed's run
}) {
  const { wanted, active } = props;
  const box = useScrollFocus<HTMLDivElement>();
  const [open, setOpen] = useState(false);
  const [typed, setTyped] = useState("5");
  const [tried, setTried] = useState<{ of: string; result: Tried } | null>(null);
  const [said, setSaid] = useState<{ bad: boolean; text: string } | null>(null);
  const of = useRef<string | null>(null); // what the running one is of
  const now = useRef({ wanted, active });
  now.current = { wanted, active };
  const job = useJob((ended) => {
    if (ended.state === "succeeded" && ended.result && of.current !== null) setTried({ of: of.current, result: ended.result as unknown as Tried });
    else if (ended.state === "failed") setSaid({ bad: true, text: `Couldn't try them: ${ended.error ?? "it failed"}` });
  });
  const { start, cancel } = job;
  const running = isActive(job.job?.state);

  const stopIfOld = () => {
    if (of.current === null || (of.current === now.current.wanted && now.current.active)) return;
    const changed = of.current !== now.current.wanted;
    of.current = null;
    cancel();
    setSaid({ bad: false, text: changed ? "Stopped: something changed." : "Stopped as this tab was left." });
  };
  useEffect(() => {
    if (running) stopIfOld();
  }, [wanted, active, running]);
  const gone = useRef(false);
  useEffect(() => {
    gone.current = false;
    return () => {
      gone.current = true;
      cancel(); // the tab closed
    };
  }, [cancel]);

  const count = seedCount(typed);
  const tryThem = () => {
    if (count === null) return;
    setSaid(null);
    of.current = wanted;
    start(props.request(count)).then((problem) => {
      if (gone.current) cancel(); // (closed while it was being asked for)
      else if (problem) setSaid({ bad: true, text: `Couldn't try them: ${problem.error}` });
    });
  };
  const stop = () => {
    of.current = null;
    cancel();
    setSaid({ bad: false, text: "Stopped." });
  };

  const result = tried?.of === wanted ? tried.result : null;
  const progress = job.job?.progress;
  const state = running && of.current !== null ? (progress ? `${progress[0]} of ${progress[1]} done…` : "Building its project first…") : said?.text;
  return (
    <details className="route-run route-seeds" open={open} onToggle={(e) => setOpen(e.currentTarget.open)} data-testid="route-seeds">
      <summary className="small">The same over several seeds</summary>
      <div className="route-seeds-bar">
        <label className="small" title={`How many: seeds 0, 1, 2 and so on, each with sensor noise of its own (1 to ${MAX_SEEDS})`}>
          Seeds
          <input className="num" inputMode="numeric" value={typed} onChange={(e) => setTyped(e.target.value)} aria-label="How many seeds to try" aria-invalid={count === null} data-testid="seeds-count" />
        </label>
        <button type="button" className="small" onClick={tryThem} disabled={!props.runnable || running || count === null} title="Run it as it is once for each seed, side by side on this computer's cores (its project is built first)" data-testid="seeds-try">
          {count === null ? "Try them" : `Try ${count} seed${count === 1 ? "" : "s"}`}
        </button>
        {running && (
          <button type="button" className="small" onClick={stop} data-testid="seeds-stop">
            Stop
          </button>
        )}
        <span className={`small${said?.bad && !running ? " bad" : " muted"}`} role="status" data-testid="seeds-state">
          {count === null ? `1 to ${MAX_SEEDS} seeds` : (state ?? (tried && !result ? "Changed since it was tried." : ""))}
        </span>
      </div>
      {result && (
        <>
          <p className="small" data-testid="seeds-summary">
            {seedsSummary(result)}
          </p>
          <div className="table-scroll" ref={box} role="group" aria-label="The route over several seeds">
            <table className="data" data-testid="seeds-steps">
              <thead>
                <tr>
                  <th className="num">#</th>
                  <th>Step</th>
                  <th className="num" title="How far the robot really was from the step's target as it ended (a turn's in degrees; a function's, from where it's planned to end), on average over the seeds">
                    Off, on average
                  </th>
                  <th className="num" title="And in the seed that ended it furthest off">
                    At worst
                  </th>
                  <th className="num" title="Seconds into the autonomous period, on average">
                    Ended (s)
                  </th>
                  <th title="How its motion ended, and in how many of the seeds">How it ended</th>
                </tr>
              </thead>
              <tbody>
                {result.steps.map((step) => {
                  const off = offText(step, result.seeds, props.ends[step.number - 1] ?? null);
                  return (
                    <tr key={step.number} data-testid={`seeds-step-${step.number}`}>
                      <td className="num">{step.number}</td>
                      <td>{step.label}</td>
                      <td className="num">{off?.mean ?? "—"}</td>
                      <td className="num">{off?.worst ?? "—"}</td>
                      <td className="num">{step.ended_s ? step.ended_s.mean.toFixed(2) : "—"}</td>
                      <td className={endedWell(step) ? undefined : "bad"}>{resultsText(step.results)}</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
            <table className="data" data-testid="seeds-each">
              <thead>
                <tr>
                  <th className="num">Seed</th>
                  <th className="num" title="Seconds into the autonomous period">
                    Done (s)
                  </th>
                  <th>What went wrong</th>
                  <th aria-label="Show it" />
                </tr>
              </thead>
              <tbody>
                {result.seeds.map((seed) => {
                  const wrong = seedTrouble(seed, result.period_s);
                  const shown = seed.seed === props.seed;
                  return (
                    <tr key={seed.seed} data-testid={`seeds-seed-${seed.seed}`}>
                      <td className="num">{seed.seed}</td>
                      <td className="num">{seed.finished && seed.ended_s !== null ? seed.ended_s.toFixed(2) : "—"}</td>
                      <td className={wrong.length ? "bad" : "muted"}>{wrong.length ? wrong.join("; ") : "nothing"}</td>
                      <td>
                        <button type="button" className={`ghost small${shown ? " on" : ""}`} aria-pressed={shown} aria-label={`Show seed ${seed.seed}`} onClick={() => props.onSeed(seed.seed)} title="Its run by itself, on the field and step by step above: its seed goes into Seed" data-testid={`seeds-show-${seed.seed}`}>
                          Show
                        </button>
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        </>
      )}
    </details>
  );
}
