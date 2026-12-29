import { useEffect, useState } from "react";
import { formatTime } from "../pose";
import type { SessionState } from "../protocol";
import type { SessionStore } from "../session";
import { isLive } from "../session";
import { useStore } from "../useStore";
import type { MenuAction } from "./ItemMenu";
import { ItemMenu } from "./ItemMenu";

export const STEP_MS = 10; // Step, and .: simulated time at a time, while paused
export const TICK_MS = 1; // Shift+. (>): one tick of the physics, as the pygame viewer's . steps

/** How far a key steps a paused run (ms): . 10 ms, Shift+. one tick (> on most keyboards, : on
 * some: the . key with Shift, whatever it types); null for another key. */
export function stepOf(event: { key: string; code?: string; shiftKey?: boolean }): number | null {
  if (event.key === ">" || (event.shiftKey && event.code === "Period")) return TICK_MS;
  return event.key === "." ? STEP_MS : null;
}

export const SPEEDS = [0.1, 0.25, 0.5, 1, 2, 4, 8, 0]; // 0 = as fast as possible

const STATE_LABEL: Record<SessionState, string> = {
  building: "Building",
  starting: "Starting",
  running: "Running",
  paused: "Paused",
  finished: "Finished",
  error: "Error",
  stopped: "Stopped",
};

export function speedLabel(speed: number): string {
  return speed <= 0 ? "Max" : `${speed}×`;
}

export function Controls(props: {
  store: SessionStore | null;
  speed: number;
  onSpeed: (speed: number) => void;
  onStop: () => void;
  onRestart: () => void;
  command: string | null;
}) {
  const { store } = props;
  useStore(store);
  const state = store?.state ?? null;
  const live = state !== null && isLive(state);
  const paused = state === "paused";
  // a run that stopped, or never started (its build failed), starts again too: with its code as it is now
  const canRestart = state !== null && state !== "building" && state !== "starting";
  const frame = store?.frame ?? null;
  const [stepping, setStepping] = useState<{ x: number; y: number } | null>(null); // the Step menu, where it's open
  useEffect(() => {
    if (!paused) setStepping(null); // (it steps a paused run: gone when the run goes on)
  }, [paused]);
  const steps: MenuAction[] = [
    { label: `${STEP_MS} ms`, testid: "step-10", title: "Advance 10 ms of simulated time (.)", run: () => store?.send({ cmd: "step", ms: STEP_MS }) },
    {
      label: `${TICK_MS} ms: one tick of the physics`,
      testid: "step-1",
      title: "Advance one millisecond, one tick of the physics, as the pygame viewer's . does (Shift+.)",
      run: () => store?.send({ cmd: "step", ms: TICK_MS }),
    },
  ];

  return (
    <div className="controls" role="toolbar" aria-label="Run controls">
      <div className="buttons">
        <button
          onClick={() => store?.send({ cmd: paused ? "resume" : "pause" })}
          disabled={!live}
          data-testid="pause"
          title={paused ? "Resume (Space)" : "Pause (Space)"}
        >
          {paused ? "Resume" : "Pause"}
        </button>
        <span className="split">
          <button onClick={() => store?.send({ cmd: "step", ms: STEP_MS })} disabled={!paused} title="Advance 10 ms (.)" data-testid="step">
            Step
          </button>
          <button
            type="button"
            className="more-steps"
            onClick={(event) => {
              const box = event.currentTarget.getBoundingClientRect();
              setStepping(stepping ? null : { x: box.left, y: box.bottom + 2 });
            }}
            disabled={!paused}
            aria-haspopup="menu"
            aria-expanded={!!stepping}
            aria-label="Step by…"
            title="Step by 10 ms or by 1 ms, one tick of the physics (Shift+.)"
            data-menu-trigger=""
            data-testid="step-by"
          >
            <span aria-hidden="true">▾</span>
          </button>
        </span>
        {stepping && paused && <ItemMenu label="Step by" at={stepping} actions={steps} onClose={() => setStepping(null)} />}
        <button onClick={props.onRestart} disabled={!canRestart} data-testid="restart" title="From the start again, same seed, with the code as it is now: built again if it changed (R)">
          Restart
        </button>
        <button onClick={props.onStop} disabled={!store || state === "stopped"} data-testid="stop" title="Stop the run and its program">
          Stop
        </button>
        <label className="speed" title="Simulated time per real second (+ / −)">
          Speed
          <select value={props.speed} onChange={(e) => props.onSpeed(Number(e.target.value))}>
            {SPEEDS.map((speed) => (
              <option key={speed} value={speed}>
                {speedLabel(speed)}
              </option>
            ))}
          </select>
        </label>
      </div>
      {props.command && <CopyCommand command={props.command} />}
      <div className="status">
        {/* the state is said as it changes; the clock beside it isn't, ten times a second */}
        <span role="status" aria-label="The run's state">
          {state && (
            <span className={`chip state-${state}`} data-testid="status" title={store?.message ?? undefined}>
              {STATE_LABEL[state]}
            </span>
          )}
        </span>
        {frame && (
          <>
            <span className="time" data-testid="sim-time" data-t={frame.t}>
              {formatTime(frame.t)}
            </span>
            <span className="muted" data-testid="phase">
              {frame.phase}
              {frame.period_left !== null && (
                <span title="Time left in this period, as field control counts it"> · {clock(frame.period_left)} left</span>
              )}
            </span>
            <span className="muted" title="Simulated seconds per real second, lately">
              {state === "running" ? `${frame.rate.toFixed(1)}× real time` : ""}
              {state === "running" && frame.speed !== null && frame.rate < 0.85 * frame.speed && (
                <span data-testid="speed-short" title={`${frame.speed}× was asked for: this is as fast as this computer runs this code`}>
                  {" "}
                  (of {frame.speed}× asked)
                </span>
              )}
            </span>
          </>
        )}
      </div>
    </div>
  );
}

/** A match clock: 1:05, 0:09. */
function clock(seconds: number): string {
  const whole = Math.ceil(Math.max(0, seconds));
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, "0")}`;
}

/** This run as a `vexsim run` command, for a terminal or a script. */
function CopyCommand({ command }: { command: string }) {
  const [copied, setCopied] = useState(false);
  return (
    <button
      type="button"
      className="ghost small"
      data-testid="command"
      data-command={command}
      title={`${command}\n\nCopy this run as a command`}
      onClick={() => {
        navigator.clipboard
          ?.writeText(command)
          .then(() => {
            setCopied(true);
            setTimeout(() => setCopied(false), 1500);
          })
          .catch(() => {});
      }}
    >
      {copied ? "Copied" : "Copy command"}
    </button>
  );
}
