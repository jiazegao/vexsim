import { BrainCpu } from "./BrainCpu";
import { ownAccount } from "../endings";
import { doubts, fellShort, howEnded, periodsToTell, periodText, reallyOff, stepAt, stillMoving, thoughtOff } from "../motions";
import type { Playhead } from "../playhead";
import { usePlayhead } from "../playhead";
import { fixed } from "../pose";
import type { RunMotions } from "../protocol";
import { useScrollFocus } from "../scrollfocus";

const NO_MOTIONS =
  "A run's motions are listed here as it makes them: a route's steps, or the motions the robot code reports (vexsim::motion_started and motion_ended, as FBLib does; a Python program's bot.chassis reports its own), each with how it ended and how far the robot really was from its target.";

/** How a run's routine went (the Simulate page's Motions tab): each step as it ended, how far
 * the robot really was from its target then, how far its code thought it was, and how fast
 * the robot still moved; and each period, the autonomous one even for code that reports no
 * motions (as `vexsim run --headless` prints it). In a recorded run (`playhead`) a row's number
 * takes the playhead to the moment its step ended, and the step the playhead is at is marked.
 * `over`: the run has ended (what was still going then is told as it was). */
export function MotionsTable(props: { motions: RunMotions | null; playhead?: Playhead | null; over?: boolean }) {
  const box = useScrollFocus<HTMLDivElement>();
  const { motions } = props;
  const playhead = props.playhead ?? null;
  usePlayhead(playhead); // (re-read as it moves)
  const onSeek = playhead ? (t: number) => playhead.seek(t) : undefined;
  const periods = motions ? periodsToTell(motions) : [];
  if (!motions || (!motions.cpu && motions.steps.length === 0 && periods.length === 0)) {
    return (
      <div className="lines motions">
        <span className="muted">{NO_MOTIONS}</span>
      </div>
    );
  }
  const now = playhead ? stepAt(motions, playhead.t) : null;
  const accounts = motions.steps.some(ownAccount); // one of vexsim's own motions is among them
  return (
    <div className="lines motions" ref={box} role="group" aria-label="The run's motions" data-testid="motions">
      {motions.cpu && <BrainCpu cpu={motions.cpu} />}
      {motions.steps.length > 0 && (
        <table className="data motions-table" data-testid="motions-table">
          <thead>
            <tr>
              <th className="num">#</th>
              <th className="num" title="Seconds into its period when it ended">
                Ended (s)
              </th>
              <th className="num">Took (s)</th>
              <th>{motions.route ? "Step" : "Motion"}</th>
              <th title="The code's own word for how it ended">How it ended</th>
              <th className="num" title="How far the robot really was from the target when it ended (for a turn, in degrees)">
                Really off
              </th>
              <th className="num" title="The same from the code's own pose: what its controller left. The difference from “really off” is the error of the code's position then">
                It thought
              </th>
              <th className="num" title="How fast the robot was still moving and turning">
                Still moving
              </th>
              {accounts && (
                <th title="What vexsim's own motions (arcs and smooth paths) said of themselves as they ended: how far their odometry left them from their target, how fast they still moved, and how far behind their plan they fell where that slowed it (2 in or more)">
                  By its own account
                </th>
              )}
            </tr>
          </thead>
          <tbody>
            {motions.steps.map((row) => {
              const notes = doubts(row);
              const seek = onSeek && row.time_s != null ? () => onSeek(row.time_s!) : undefined;
              return (
                <tr key={row.number} className={now === row.number ? "chosen" : ""} data-testid={`motion-${row.number}`} data-result={howEnded(row)}>
                  <td className="num">
                    {seek ? (
                      <button type="button" className="place" onClick={seek} title="Show the run at the moment this ended" data-testid={`motion-${row.number}-seek`}>
                        {row.number}
                      </button>
                    ) : (
                      row.number
                    )}
                  </td>
                  <td className="num">{fixed(row.ended_s, 2)}</td>
                  <td className="num">{fixed(row.duration_s, 2)}</td>
                  <td>{row.label}</td>
                  <td className={fellShort(row) ? "bad" : ""}>
                    {howEnded(row)}
                    {notes.length > 0 && <span className="warn small"> ({notes.join("; ")})</span>}
                  </td>
                  <td className="num">{reallyOff(row)}</td>
                  <td className="num">{thoughtOff(row)}</td>
                  <td className="num">{stillMoving(row)}</td>
                  {accounts && <td>{ownAccount(row)}</td>}
                </tr>
              );
            })}
          </tbody>
        </table>
      )}
      {periods.map((period) => (
        <p key={period.name} className="small muted" data-testid={`period-${period.name}`}>
          {periodText(period, props.over ?? !!playhead)}
        </p>
      ))}
      {motions.steps.length === 0 && <p className="small muted">{NO_MOTIONS}</p>}
    </div>
  );
}
