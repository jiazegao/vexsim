import type { ControllerInput } from "../controller";
import { usePlayhead } from "../playhead";
import { fixed, lemlibTheta, poseError } from "../pose";
import type { RunRecord } from "../protocol";
import { runFacts } from "../recording";
import { leftOut, sensorUse, useText } from "../sensoruse";
import { useStore } from "../useStore";
import { ControllerPad } from "./ControllerPad";
import type { FieldSource } from "./FieldView";

function PoseRows(props: { pose: readonly [number, number, number] }) {
  const [x, y, heading] = props.pose;
  return (
    <>
      <dt>x, y</dt>
      <dd className="num">
        {fixed(x)}, {fixed(y)} in
      </dd>
      <dt>heading</dt>
      <dd className="num" title="Counter-clockwise from +x">
        {fixed(heading)}°
      </dd>
      <dt title="Clockwise from +y, as chassis.getPose().theta">LemLib θ</dt>
      <dd className="num">{fixed(lemlibTheta(heading))}°</dd>
    </>
  );
}

/** The readings of what the field shows: the live run's latest, or a recorded run's at the
 * playhead (and in a window too short for the line under its timeline, what that says of the
 * whole run). */
export function Readout(props: {
  source: FieldSource;
  run?: RunRecord | null; // the recorded run on the field, if it's one
  driving: boolean; // the controller takes your input now
  scripted: boolean; // a recorded input file drives instead
  gamepad: string | null;
  onScreen: ControllerInput;
  onInput: (input: ControllerInput) => void;
}) {
  const { source } = props;
  const facts = source.kind === "recording" && props.run ? runFacts(props.run) : [];
  usePlayhead(source.kind === "recording" ? source.playhead : null);
  useStore(source.kind === "live" ? source.store : null);
  const frame =
    source.kind === "live" ? source.store.frame : source.kind === "recording" ? source.playback.frameAt(source.playhead.t) : null;
  const scene = source.kind === "live" ? source.store.scene : source.kind === "recording" ? source.playback.tape.scene : null;
  if (!frame || !scene) {
    return (
      <aside className="readout" aria-label="Readings" tabIndex={0}>
        <h2 className="visually-hidden">Readings</h2>
        <p className="muted">Readings appear here once a run starts.</p>
      </aside>
    );
  }
  const error = frame.estimate ? poseError(frame.estimate, frame.pose) : null;
  const sensors = scene.robot.sensors.filter((s) => s.kind === "distance");
  const imus = Object.entries(frame.imu);
  const gpss = Object.entries(frame.gps);
  const mechanisms = scene.robot.mechanisms;
  const driverMode = scene.mode === "driver" || scene.mode === "match";
  const controller = (
    <section>
      <h3>Controller</h3>
      <ControllerPad state={frame.controller} onScreen={props.onScreen} onInput={props.onInput} enabled={props.driving} />
      <p className="muted small">
        {source.kind === "recording"
          ? "As it was at this moment of the run."
          : props.scripted
            ? "Recorded input drives this run."
            : props.driving
              ? `Keys W A S D and the arrows drive${props.gamepad ? `; so does ${shorten(props.gamepad)}` : ", or plug in a gamepad"}. ? lists every key.`
              : "Drive while a run is live."}
      </p>
    </section>
  );
  return (
    <aside className="readout" aria-label="Readings" tabIndex={0} data-testid="readout">
      <h2 className="visually-hidden">Readings</h2>
      <section>
        <h3>{scene.robot.name}</h3>
        <dl data-testid="true-pose" data-x={frame.pose[0]} data-y={frame.pose[1]} data-heading={frame.pose[2]}>
          <PoseRows pose={frame.pose} />
          <dt>speed</dt>
          <dd className="num">{fixed(frame.speed_in_s)} in/s</dd>
          <dt>battery</dt>
          <dd className="num">
            {fixed(frame.battery[0], 2)} V · {fixed(frame.battery[1] * 100, 0)}%
          </dd>
        </dl>
      </section>
      <section>
        <h3>
          <i className="swatch line dashed estimate" /> Where its code thinks it is
        </h3>
        {frame.estimate ? (
          <dl>
            <PoseRows pose={frame.estimate} />
            <dt>off by</dt>
            <dd className="num" data-testid="pose-error">
              {fixed(error![0], 2)} in · {fixed(error![1])}°
            </dd>
          </dl>
        ) : (
          <p className="muted small">No estimate yet: the code hasn't reported a pose.</p>
        )}
      </section>
      {facts.length > 0 && (
        // (under the timeline where the window has room for it: here where it hasn't)
        <section className="whole-run" data-testid="readout-run">
          <h3>The whole run</h3>
          {facts.map((fact) => (
            <p key={fact} className="small">
              {fact}
            </p>
          ))}
        </section>
      )}
      {driverMode && controller}
      {frame.motors.length > 0 && (
        <section>
          <h3>Motors</h3>
          <table className="motors">
            <thead>
              <tr>
                <th>port</th>
                <th>current</th>
                <th>temp</th>
              </tr>
            </thead>
            <tbody>
              {frame.motors.map(([port, amps, temp, hot]) => (
                <tr key={port} className={hot ? "hot" : undefined}>
                  <td>{port}</td>
                  <td className="num">{fixed(amps, 2)} A</td>
                  <td className="num">
                    {fixed(temp, 0)} °C{hot ? " · hot" : ""}
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </section>
      )}
      {mechanisms.length > 0 && (
        <section>
          <h3>Mechanisms</h3>
          <dl>
            {mechanisms.map((m, i) => [
              <dt key={`n${m.name}`}>{m.name}</dt>,
              <dd key={`v${m.name}`} className="num" title={m.range ? `Hard stops at ${m.range[0]}° and ${m.range[1]}°` : "No hard stops"}>
                {fixed(frame.mechanisms[i], 1)}°
              </dd>,
            ])}
          </dl>
        </section>
      )}
      {(imus.length > 0 || gpss.length > 0) && (
        <section>
          <h3>Inertial and GPS sensors</h3>
          <dl>
            {imus.map(([port, reading]) => [
              <dt key={`i${port}`}>IMU {port}</dt>,
              <dd key={`iv${port}`} className="num" title="get_heading() (clockwise, 0-360) and get_rotation()">
                {reading ? `${fixed(reading[0])}° · ${fixed(reading[1])}°` : "calibrating"}
              </dd>,
            ])}
            {gpss.map(([port, reading]) => [
              <dt key={`g${port}`}>GPS {port}</dt>,
              <dd key={`gv${port}`} className="num" title="Position (in), heading (clockwise from +y), its own error estimate; * when it reads the field strip">
                {reading ? `${fixed(reading[0])}, ${fixed(reading[1])} · ${fixed(reading[2])}° ±${fixed(reading[3], 2)}${reading[4] ? " *" : ""}` : "no reading yet"}
              </dd>,
            ])}
          </dl>
        </section>
      )}
      {sensors.length > 0 && (
        <section>
          <h3>
            <i className="swatch line beam" /> Distance sensors
          </h3>
          <dl>
            {sensors.map((s) => {
              const mm = frame.distance[String(s.port)];
              const use = sensorUse(frame, s.port); // (what the code's localizer did with it, if it says)
              return [
                <dt key={`p${s.port}`}>port {s.port}</dt>,
                <dd key={`v${s.port}`} className="num">
                  {mm === null || mm === undefined ? "nothing" : `${mm} mm`}
                </dd>,
                use !== null && (
                  <dd
                    key={`u${s.port}`}
                    className={`use small${leftOut(use) ? " left-out" : ""}`}
                    data-testid="sensor-use"
                    data-port={s.port}
                    title="What the robot code's localizer did with this sensor's reading on its last update (vexsim::sensor_use)"
                  >
                    {useText(use)}
                  </dd>
                ),
              ];
            })}
          </dl>
        </section>
      )}
      {frame.lcd.some((line) => line.trim()) && (
        <section>
          <h3>Brain screen</h3>
          <pre className="screen">{frame.lcd.join("\n")}</pre>
        </section>
      )}
      {frame.controller_screen.some((line) => line.trim()) && (
        <section>
          <h3>Controller screen</h3>
          <pre className="screen">{frame.controller_screen.join("\n")}</pre>
        </section>
      )}
      {!driverMode && controller}
    </aside>
  );
}

function shorten(name: string): string {
  const plain = name.replace(/\s*\(.*\)\s*/g, " ").trim();
  return plain.length > 40 ? `${plain.slice(0, 38)}…` : plain || "a gamepad";
}
