import type { Dispatch, ReactNode, SetStateAction } from "react";
import { api } from "../api";
import { ConsolePanel } from "../components/ConsolePanel";
import { Controls } from "../components/Controls";
import { FieldKey, FieldView, shownShape } from "../components/FieldView";
import { later } from "../components/later";
import { Readout } from "../components/Readout";
import { RunBar } from "../components/RunBar";
import type { RunFiles } from "../components/RunFiles";
import { Timeline } from "../components/Timeline";
import type { Layers } from "../draw";
import type { Playhead } from "../playhead";
import type { Editor } from "../problems";
import type { RunProblem } from "../protocol";
import { COMPARE_DASHES } from "../recording";
import type { RunForm } from "../runform";
import { canRecordVideo } from "../video";
import { LogBar } from "./LogBar";
import { STARTABLE } from "./shared";
import type { RealLog } from "./useRealLog";
import type { useRunForm } from "./useRunForm";
import type { Runs } from "./useRuns";
import type { Settings } from "./useSettings";
import type { Workspace } from "./useWorkspace";

// The plots (and what draws them, uPlot) load when a recorded run's are first looked at
const Plots = later("panel", () => import("../components/Plots").then((m) => m.Plots));

/** The Simulate page (App.tsx): the run bar and the run's controls, the field (with a real
 * robot's log beside it, when one is open) and its key, a recorded run's timeline, the
 * readings, and the panel below. What it shows is the app's: the runs (useRuns.ts), the log
 * (useRealLog.ts), the run form (useRunForm.ts). */
export function SimulatePage(props: {
  hidden: boolean; // another page is on show (this one keeps what it has)
  ws: Workspace;
  runs: Runs;
  log: RealLog;
  form: RunForm;
  onForm: Dispatch<SetStateAction<RunForm>>;
  runForm: ReturnType<typeof useRunForm>;
  settings: Settings; // what the run form's program says it reads from its environment
  onRun: () => void;
  onNewRobot: () => void;
  onNewField: () => void;
  onStatistics: (path: string) => void; // an MCL log's numbers, on the Analyze page
  runbarFolded: boolean;
  onRunbarFold?: (folded: boolean) => void; // given while the bar may fold
  runOnSave: boolean;
  onRunOnSave: (on: boolean) => void;
  robotLog: boolean; // each run logs its robot's sensors
  onRobotLog: (on: boolean) => void;
  firstRun: ReactNode; // "Start here", while it shows
  playhead: Playhead;
  layers: Layers;
  onLayers: Dispatch<SetStateAction<Layers>>;
  hiddenDrawings: string[];
  onHiddenDrawings: (hidden: string[]) => void;
  follow: boolean;
  onFollow: (follow: boolean) => void;
  readoutOpen: boolean;
  onReadoutOpen: (open: boolean) => void;
  bottomOpen: boolean;
  onBottomOpen: (open: boolean) => void;
  problem: RunProblem | null;
  root: string;
  editor: Editor;
  onEditor: (editor: Editor) => void;
  runFiles: RunFiles; // a recorded run's files, in a menu
}) {
  const { form, playhead, layers, hiddenDrawings, follow, readoutOpen, problem, root, editor } = props;
  const { workspace, configurations, configFile, configError } = props.ws;
  const { store, speed, changeSpeed, stop, restart, starting, busy, source, recording, compared, setCompared, onField, recordingPhases } = props.runs;
  const { video, toggleVideo, closeRecording, driving, scripted, gamepad, onScreen, setOnScreen } = props.runs;
  const { realLog, drawnLayers, logAt, logAlone, logClock, closeRealLog } = props.log;
  const { routines, preview, startPose, moveStart, pickConfiguration, saveConfiguration, deleteConfiguration } = props.runForm;
  const start = startPose ? { pose: startPose, editable: !busy } : null;
  return (
    <div className="simulate" hidden={props.hidden}>
      <h1 className="visually-hidden">Simulate</h1>
      <RunBar
        workspace={workspace}
        form={form}
        routines={routines}
        settings={props.settings.settings}
        asking={props.settings.finding}
        settingsProblem={props.settings.problem}
        onChange={props.onForm}
        onRun={props.onRun}
        starting={starting}
        configurations={configurations}
        configFile={configFile}
        configError={configError}
        runs={props.runs.runs}
        onPick={pickConfiguration}
        onSave={saveConfiguration}
        onDelete={deleteConfiguration}
        onNewRobot={props.onNewRobot}
        onNewField={props.onNewField}
        folded={props.runbarFolded}
        onFold={props.onRunbarFold}
        runOnSave={props.runOnSave}
        onRunOnSave={props.onRunOnSave}
        robotLog={props.robotLog}
        onRobotLog={props.onRobotLog}
        onFollowLog={props.runForm.followLog}
      />
      <Controls
        store={store}
        speed={speed}
        onSpeed={changeSpeed}
        onStop={stop}
        onRestart={restart}
        command={store?.info?.command ?? store?.scene?.command ?? recording?.run?.command ?? null}
      />
      <LogBar log={props.log} starting={starting} onStatistics={props.onStatistics} />
      {props.firstRun}
      <div className={`stage${realLog ? " paired" : ""}${readoutOpen ? "" : " no-readout"}`}>
        <div className={`fieldcol${realLog ? " paired" : ""}${recording || (realLog && logAlone) ? " timed" : ""}`} role="region" aria-labelledby="field-heading">
          <h2 className="visually-hidden" id="field-heading">
            The field
          </h2>
          <div className={realLog ? "fieldpair" : "fieldsingle"}>
            {realLog && (
              <div className="fieldhalf">
                <div className="fieldlabel">
                  <b>Real robot</b> <span className="muted">its log: what its code thought and saw</span>
                </div>
                <FieldView
                  name="log"
                  source={{ kind: "log", log: realLog, clock: logClock, shape: source.kind === "live" ? source.store.scene : recording ? recording.playback.tape.scene : preview }}
                  compared={[]}
                  preview={null}
                  start={null}
                  onStart={moveStart}
                  layers={layers}
                  hiddenDrawings={hiddenDrawings}
                  follow={follow}
                  onFollow={props.onFollow}
                />
              </div>
            )}
            <div className="fieldhalf">
              {realLog && (
                <div className="fieldlabel">
                  <b>vexsim</b>{" "}
                  <span className="muted">
                    {recording ? recording.name : source.kind === "live" ? "the run" : "the robot as set up above"}
                    {logAt === null && !logAlone && (source.kind === "live" ? " · the log starts when the run follows it" : "")}
                  </span>
                </div>
              )}
              <FieldView
                source={source}
                compared={onField}
                preview={preview}
                start={start}
                onStart={moveStart}
                layers={layers}
                hiddenDrawings={hiddenDrawings}
                follow={follow}
                onFollow={props.onFollow}
                stamp={video && recording ? recording.name : null}
                notice={
                  store && store.changed.length > 0 && source.kind !== "preview" ? (
                    <button
                      type="button"
                      className="changed"
                      onClick={restart}
                      disabled={!STARTABLE.includes(store.state)}
                      title={`${store.changed.join(", ")} changed since this run started: what's on the field is the code as it was. Click (or Restart, R) to run it as it is now.`}
                      data-testid="code-changed"
                    >
                      <b>Code changed</b> since this run started · Restart runs it
                    </button>
                  ) : null
                }
                tools={
                  <button
                    type="button"
                    className={`ghost small${readoutOpen ? " on" : ""}`}
                    aria-pressed={readoutOpen}
                    onClick={() => props.onReadoutOpen(!readoutOpen)}
                    title="The readings beside the field: the poses, the motors, the sensors, the controller"
                    data-testid="readout-toggle"
                  >
                    Readings
                  </button>
                }
              />
            </div>
          </div>
          <FieldKey
            layers={layers}
            onLayers={props.onLayers}
            lines={shownShape(source, preview)?.field.lines ?? []}
            drawn={drawnLayers}
            hidden={hiddenDrawings}
            onHidden={props.onHiddenDrawings}
            compared={compared.map((r, i) => ({ key: r.key, name: r.label, dash: COMPARE_DASHES[i] }))}
            onUncompare={(key) => setCompared((list) => list.filter((r) => r.key !== key))}
          />
          {recording && (
            <Timeline
              phases={recordingPhases}
              playhead={playhead}
              name={recording.name}
              run={recording.run}
              csv={recording.run ? api.csvUrl(recording.run.id) : null}
              files={props.runFiles}
              video={video ? "recording" : canRecordVideo() ? "off" : "unsupported"}
              onVideo={toggleVideo}
              onClose={closeRecording}
            />
          )}
          {realLog && logAlone && (
            <Timeline
              phases={[]}
              playhead={playhead}
              name={realLog.name}
              run={null}
              summary="the real robot's log, played alone: replay it, or open a run, to see it beside one"
              csv={null}
              video={null}
              onVideo={() => {}}
              onClose={closeRealLog}
              closeTitle="Put the log away"
            />
          )}
        </div>
        <div className="readout-slot" hidden={!readoutOpen}>
          <Readout source={source} run={recording?.run ?? null} driving={driving} scripted={scripted} gamepad={gamepad} onScreen={onScreen} onInput={setOnScreen} />
        </div>
      </div>
      <ConsolePanel
        store={store}
        history={recording?.console ?? null}
        plots={recording ? <Plots shown={recording} compared={compared} playhead={playhead} /> : null}
        motions={recording ? recording.motions : (store?.motions ?? null)}
        playhead={recording ? playhead : null}
        problem={problem}
        root={root}
        editor={editor}
        onEditor={props.onEditor}
        open={props.bottomOpen}
        onOpen={props.onBottomOpen}
        consoleFile={recording?.run ? api.consoleUrl(recording.run.id) : null}
        motionsFile={recording?.run && recording.motions ? api.motionsUrl(recording.run.id) : null}
      />
    </div>
  );
}
