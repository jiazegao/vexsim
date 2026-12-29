import type { ReactNode } from "react";
import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { RoutineOf } from "../api";
import type { Aim, Made } from "../aim";
import { aimAt, aimed } from "../aim";
import { api } from "../api";
import { spanRange } from "../configdoc";
import { saveFile } from "../host";
import { isActive, useJob } from "../jobs";
import type { ConvertedRoute, FblibApiInfo, NotRouteFunctionInfo, RenamedInSweep, RenamedRun, RouteCheck, RouteDriveInfo, RouteEdit, RouteFile, RouteFunctionInfo, RouteParamInfo, RouteRun, RoutesExport, RouteStepData, RunConfiguration, Sweep, TextSpan, WorkspaceInfo } from "../protocol";
import type { Dragged, DrawnStep, LemPose, Library, Motion, Planned, Point, StepValue } from "../route";
import { ahead, bearing, copiedSteps, copySteps, describe, dropEdit, enoughMs, infoOf, isOwn, LIBRARY_TITLE, motionInfo, newStep, optionDefault, PAUSES, plan, planAdvice, pointsOf, posesOf, relativePath, settles, stepValue, tracker, travelHeading, withDrag } from "../route";
import { callDropEdits, callTargets, drawnAs, drawnRoute, motionOf, motionsOf, motionTitle, newRoutineStep, pathAdvice, projectOfFile, routineDropEdit, routineKey, routineStepOptions, routineStepValue, splitKey, withCallDrag } from "../routine";
import { GAVE_UP, lastWord, planText, runFileName, runJson, runRows, runSummary } from "../routerun";
import type { Noise, RoutineNames } from "../runform";
import { NOISE, oldNamesText, runsToRename, sweepsToRename } from "../runform";
import { useScrollFocus } from "../scrollfocus";
import type { StepOption } from "../stepsearch";
import { stepOptions } from "../stepsearch";
import { ConvertDialog } from "./ConvertDialog";
import { ExportDialog, exportedText } from "./ExportDialog";
import { marksOf, RouteField } from "./RouteField";
import { RouteSeeds } from "./RouteSeeds";
import { Snippet } from "./Snippet";
import { StepPicker } from "./StepPicker";
import type { YamlEditorHandle } from "./YamlEditor";
import { YamlEditor } from "./YamlEditor";

const CHECK_DELAY_MS = 250; // after the last keystroke
const RUN_DELAY_MS = 600; // after the last edit: then the route runs headless
// the maker's own changes kept, oldest first: where a change asked for before they were made
// was aimed is found through them (aim.ts)
const MADE_KEPT = 50;
const TEXTS_KEPT = 200; // texts of a routine's file whose name for it is remembered, for an undo
// The motions a click on the field adds a step of, there: LemLib's (and vexsim's own), and
// (a routine's) FBLib's of these shapes
const FIELD_TOOLS: Record<Library, readonly Motion[]> = {
  lemlib: ["move_to_point", "move_to_pose", "turn_to_point", "swing_to_point", "ramsete"],
  fblib: ["move_to_point", "move_boomerang", "move_arc", "move_through", "turn_to_point", "swing_to_point", "settle_at"],
};

interface Checked {
  text: string; // the text this is the check of
  result: RouteCheck;
}

/** A route: its steps beside its field, each step's end drawn as planned the moment it
 * changes and as simulated a moment later. The YAML stays the route: every change here is
 * written into it in place (comments and all), it has a YAML view, and Undo covers both;
 * nothing is written to the file until Save (Ctrl+S). */
/** What a page asks a route's maker to write in: a fitted drive model's numbers, into its
 * drive: section (each a new request, by id). */
export type RouteRequest = { id: number; drive: Record<string, number> };

/** The run bar's robot, field and start (x, y, heading): what an FBLib routine is drawn and
 * simulated with, since it names none of its own. */
export interface RunPlace {
  robot: string;
  field: string;
  start: [number, number, number] | null;
}

export function RouteEditor(props: {
  path: string; // a route's file, or an FBLib routine's key (routine.ts: its file and its name)
  run?: RunPlace | null;
  active: boolean;
  closing: boolean; // its tab is being closed with unsaved changes: ask first
  workspace: WorkspaceInfo | null;
  onClose: () => void;
  onKeepOpen: () => void;
  onDirty: (path: string, dirty: boolean) => void;
  onRenamed?: (from: string, to: string) => void; // an FBLib routine renamed here: its tab's key before and after
  onRoutineSaved?: (file: string, was: RoutineNames, now: RoutineNames) => void; // and saved: its names in the file before and after
  savedRuns: readonly RunConfiguration[]; // the folder's, some of which may start it by an old name
  savedSweeps: readonly Sweep[]; // and its sweeps, which may vary FBLIB_AUTON over one
  onRenameInSaved: (runs: RenamedRun[], sweeps: RenamedInSweep[]) => Promise<string | null>; // the new one written into those; why it can't be, or null
  onSaved: (path: string) => void;
  onWatch: (path: string) => void; // run it on the Simulate page
  onOpen: (path: string) => void; // a route made from this one (a mirrored copy)
  onConverted: (made: ConvertedRoute) => void; // the routine an FBLib route became
  unsavedRoutes: readonly string[]; // routes with changes not saved, in their tabs (an export reads the files)
  autoSimulate: boolean; // each change is simulated by itself, in every route's tab
  onAutoSimulate: (on: boolean) => void;
  request?: RouteRequest | null; // a fitted drive model to write in
}) {
  const { path } = props;
  // an FBLib routine: its file, its name (as renamed since), and the run's robot and field
  const opened = splitKey(path);
  const filePath = opened.file;
  const [routineName, setRoutineName] = useState<string | null>(opened.routine);
  const isRoutine = routineName !== null;
  const runRobot = props.run?.robot ?? "";
  const runField = props.run?.field ?? "";
  const runStart = props.run?.start ?? null;
  const routineOf: RoutineOf | null = useMemo(() => (routineName === null ? null : { name: routineName, robot: runRobot, field: runField }), [routineName, runRobot, runField]);
  const routineRef = useRef(routineOf);
  routineRef.current = routineOf;
  const [file, setFile] = useState<RouteFile | null>(null);
  const fileRef = useRef(file); // for a queued change, when it's made
  fileRef.current = file;
  const [loadError, setLoadError] = useState<string | null>(null);
  const [text, setText] = useState("");
  const [saved, setSaved] = useState<{ text: string; version: string } | null>(null);
  const [checked, setChecked] = useState<Checked | null>(null);
  const [shownAs, setShown] = useState<Checked | null>(null); // the last check whose route read, and its text
  const shown = shownAs?.result ?? null;
  const [selected, setSelected] = useState<number | null>(null);
  const [view, setView] = useState<"steps" | "yaml">("steps");
  const [notice, setNotice] = useState<{ bad: boolean; text: string } | null>(null);
  const [conflict, setConflict] = useState(false);
  const [saving, setSaving] = useState(false);
  const [dragged, setDragged] = useState<Dragged | null>(null);
  const [tool, setTool] = useState<string | null>(null); // a motion's kind
  // the simulated run: with this tab's seed and sensor noise; "Simulate again" counts `round` up
  const [seed, setSeed] = useState(0);
  const [noise, setNoise] = useState<"" | Noise>("");
  const [round, setRound] = useState(0);
  const [asked, setAsked] = useState<string | null>(null); // the run the button asked for, where none starts by itself
  const [runOpen, setRunOpen] = useState(false); // its table, step by step
  const [run, setRun] = useState<{ key: string; result: RouteRun } | null>(null);
  const [exporting, setExporting] = useState(false);
  const [converting, setConverting] = useState(false);
  const [runError, setRunError] = useState<{ key: string; message: string } | null>(null);
  const editor = useRef<YamlEditorHandle>(null);
  const textRef = useRef(text);
  textRef.current = text;
  // changes, one after another, the first once the file is open: one made while it's opening
  // (a paste) is made then, on the file as it was read
  const [opening] = useState(() => {
    let end = () => {};
    const over = new Promise<void>((resolve) => (end = resolve));
    return { over, end };
  });
  const queue = useRef<Promise<unknown>>(opening.over);
  const madeRef = useRef<Made[]>([]); // the changes made, as MADE_KEPT says
  const runFor = useRef<string | null>(null);
  const pathRef = useRef(path);
  pathRef.current = path;
  const renamedRef = useRef(props.onRenamed);
  renamedRef.current = props.onRenamed;

  // the routine's names in this tab so far, the latest last (a rename undone gives it one of them
  // back); its name in each text read lately; and those its file has (a save that changes them
  // tells the run bar, which may have it picked)
  const names = useRef<string[]>(opened.routine === null ? [] : [opened.routine]);
  const nameIn = useRef(new Map<string, string>());
  const savedAs = useRef<RoutineNames | null>(null);
  // once a save has given it others: those it had in the file, and those it has
  const [renames, setRenames] = useState<{ was: RoutineNames[]; now: RoutineNames } | null>(null);
  const [renaming, setRenaming] = useState(false);
  const noticeRef = useRef<HTMLDivElement>(null);

  const checkRef = useRef<Checked | null>(null); // the latest check, for a queued change
  const readRef = useRef<Checked | null>(null); // and the latest whose route read, as shownAs
  const take = useCallback((forText: string, result: RouteCheck) => {
    checkRef.current = { text: forText, result };
    setChecked({ text: forText, result });
    if (!result.route) return;
    readRef.current = { text: forText, result };
    setShown({ text: forText, result });
    const { name, routine } = result.route;
    if (!routine || !routineRef.current) return;
    nameIn.current.delete(forText);
    nameIn.current.set(forText, name);
    if (nameIn.current.size > TEXTS_KEPT) nameIn.current.delete(nameIn.current.keys().next().value!);
    if (name !== routineRef.current.name) {
      // renamed (or the rename undone): this tab takes the routine's new key, the address too
      names.current = [...names.current.filter((had) => had !== name), name];
      setRoutineName(name);
      routineRef.current = { ...routineRef.current, name };
      renamedRef.current?.(pathRef.current, routineKey(splitKey(pathRef.current).file, name));
    }
  }, []);

  /** A text of the file's checked, its routine by whichever name it has there: the one it had in
   * that text before (an undo, a redo or Revert gives a text back), the one it has now, its
   * function's (the name it's listed by typed over in the C++ view), or one it had earlier in this
   * tab: not one that's another routine's now, made since. */
  const checkText = useCallback(
    async (forText: string): Promise<RouteCheck> => {
      const of = routineRef.current;
      if (!of) return api.checkRoute(filePath, forText, of);
      const by = (name: string, text = forText) => api.checkRoute(filePath, text, { ...of, name });
      const had = nameIn.current.get(forText);
      if (had !== undefined && had !== of.name) {
        const again = await by(had);
        if (again.route?.name === had) return again;
      }
      const result = await by(of.name);
      if (result.route) return result;
      const last = readRef.current;
      const known = last && namesIn(last.result);
      if (known) {
        const again = await by(known.routine);
        if (again.route) return again;
      }
      for (const name of [...names.current].reverse()) {
        if (name === of.name) continue;
        const again = await by(name);
        if (again.route?.name !== name) continue;
        if (last && (await by(name, last.text)).route?.name === name) continue; // (it stood beside this one)
        return again;
      }
      return result;
    },
    [filePath],
  );

  const load = useCallback(async () => {
    try {
      const opened = await api.route(filePath, routineRef.current);
      setFile(opened);
      setSaved({ text: opened.text, version: opened.version });
      savedAs.current = namesIn(opened.check);
      setText(opened.text);
      take(opened.text, opened.check);
      setLoadError(null);
    } catch (error) {
      setLoadError((error as Error).message);
    }
  }, [filePath, take]);
  useEffect(() => {
    load();
  }, [load]);
  // read and drawn (the YAML view a change writes into is there), or it couldn't be read: the
  // changes waiting for it go ahead (on a file that didn't open, each is refused, saying why)
  useEffect(() => {
    if (file || loadError) opening.end();
  }, [file, loadError, opening]);

  // checked as it's typed
  useEffect(() => {
    if (!file || checked?.text === text) return;
    let current = true;
    const timer = setTimeout(() => {
      checkText(text)
        .then((result) => current && textRef.current === text && take(text, result))
        .catch(() => {});
    }, CHECK_DELAY_MS);
    return () => {
      current = false;
      clearTimeout(timer);
    };
  }, [file, text, checked, take, checkText]);
  /** The text checked again as it is: for a change to what it's checked against. */
  const recheck = useCallback(() => {
    const forText = textRef.current;
    checkText(forText)
      .then((result) => textRef.current === forText && take(forText, result))
      .catch(() => {});
  }, [checkText, take]);
  // and when its tab is come back to: its project may have changed meanwhile (its headers, or
  // its motion library, by an export from another page)
  const shownBefore = useRef(props.active);
  useEffect(() => {
    if (props.active && !shownBefore.current && fileRef.current) recheck();
    shownBefore.current = props.active;
  }, [props.active, recheck]);
  // a routine is drawn with the run bar's robot and field: checked again when they change
  const placed = `${runRobot}|${runField}`;
  const placedRef = useRef(placed);
  useEffect(() => {
    if (!isRoutine || !file || placedRef.current === placed) return;
    placedRef.current = placed;
    recheck();
  }, [isRoutine, file, placed, recheck]);

  const dirty = saved !== null && text !== saved.text;
  const { onDirty } = props;
  useEffect(() => onDirty(path, dirty), [onDirty, dirty, path]);

  const result = checked?.result ?? null;
  const current = checked?.text === text;
  const issues = result?.issues ?? [];
  const errors = issues.filter((i) => i.severity === "error").length;
  const route = shown?.route ?? null;
  const steps = route?.steps ?? [];
  const functions = shown?.functions ?? [];
  const stale = !current || !result?.route;

  // the simulated run: a moment after each change, the route as it is runs headless (a newer
  // change cancels it), and each step's end in it is drawn beside the plan. A new seed or noise
  // runs it at once, and so does "Simulate again" (after a change to the project's code, say).
  // With "Simulate automatically" off, only the button runs it.
  const job = useJob((ended) => {
    const forKey = runFor.current;
    if (forKey === null) return;
    if (ended.state === "succeeded" && ended.result) setRun({ key: forKey, result: ended.result as unknown as RouteRun });
    else if (ended.state === "failed") setRunError({ key: forKey, message: ended.error ?? "it failed" });
  });
  const runnable = current && !!result?.route && errors === 0 && props.active;
  const { start: startJob, cancel: cancelJob } = job;
  const { autoSimulate } = props;
  const placedBy = isRoutine ? [routineName, runRobot, runField, runStart] : [];
  const wantOf = (nth: number, withSeed = seed) => JSON.stringify([text, withSeed, noise, nth, ...placedBy]);
  const want = wantOf(round); // the run of the route as it is
  const simulate = () => {
    setRound(round + 1);
    setAsked(wantOf(round + 1));
  };
  /** The run with another seed, shown (it's asked for, where none starts by itself). */
  const showSeed = (other: number) => {
    setSeed(other);
    if (!autoSimulate) setAsked(wantOf(round, other));
  };
  const runAs = isRoutine ? { routine: routineName, robot: runRobot || null, field: runField || null, start: runStart } : {};
  const ranText = useRef<string | null>(null); // the text of the last run started
  useEffect(() => {
    if (!autoSimulate && asked !== want) {
      // nothing runs by itself: a run of the route as it was is of no more use
      if (runFor.current !== want) {
        cancelJob();
        runFor.current = null;
      }
      setAsked(null); // (and an undo back to what was asked for doesn't ask again)
      return;
    }
    if (!runnable || run?.key === want || runFor.current === want) return;
    const timer = setTimeout(
      () => {
        cancelJob();
        runFor.current = want;
        ranText.current = text;
        setRunError(null);
        const routine = isRoutine ? { routine: routineName, robot: runRobot || null, field: runField || null, start: runStart } : {};
        startJob({ kind: "route", route: filePath, text, seed, noise: noise || null, ...routine }).then((problem) => {
          if (problem) setRunError({ key: want, message: problem.error });
        });
      },
      asked === want || ranText.current === text ? 0 : RUN_DELAY_MS,
    );
    return () => clearTimeout(timer);
  }, [autoSimulate, asked, runnable, want, text, seed, noise, run, filePath, startJob, cancelJob, isRoutine, routineName, runRobot, runField, runStart]);
  useEffect(() => cancelJob, [cancelJob]); // the tab closed: its run is of no more use
  const simulated = run?.key === want ? run.result : null;
  const running = isActive(job.job?.state) && runFor.current === want;

  // the plan: each step's end as its library's targets say, following a drag as it goes. An
  // FBLib routine's run brings FBLib's own plan of it (its dry run of the steps), which is the
  // plan from then on, until the routine changes.
  const ran = useMemo(() => simulated?.steps.map((s) => (s.pose ? ([...s.pose] as unknown as LemPose) : null)) ?? [], [simulated]);
  // a routine's steps are drawn as the FBLib motions of their shapes (routine.ts)
  const fblib = shown?.api ?? null;
  const base = useMemo(() => (route && isRoutine ? drawnRoute(route, fblib) : route), [route, isRoutine, fblib]);
  // (a drag of a call's point, where its function's comment says where it goes, moves its arguments)
  const drawn = useMemo(() => (base ? (withCallDrag(base, functions, dragged) ?? withDrag(base, dragged)) : null), [base, dragged, functions]);
  const pointsOfCalls = useMemo(() => (drawn ? callTargets(drawn.steps, functions) : []), [drawn, functions]);
  const track = shown?.track ?? 12;
  const drive = shown?.drive ?? null;
  const library: Library = route?.library ?? "lemlib";
  const own = dragged ? null : (simulated?.plan ?? null);
  const planned = useMemo(() => (drawn ? plan(drawn, functions, track, ran, drive, own) : []), [drawn, functions, track, ran, drive, own]);
  const marks = useMemo(() => marksOf(planned, shown?.preview ?? null), [planned, shown]);
  const options = useMemo(() => (isRoutine ? routineStepOptions(fblib, functions) : stepOptions(functions, shown?.more_functions ?? [])), [isRoutine, fblib, functions, shown, library]);
  // the field's tools: a routine's are FBLib's motions of these shapes, as its headers name them
  const fieldTools: readonly { kind: string; title: string; path: boolean }[] = useMemo(() => {
    if (!isRoutine) return FIELD_TOOLS[library].map((kind) => ({ kind, title: motionInfo(kind, library)?.title ?? kind, path: motionInfo(kind, library)?.target === "path" }));
    const motions = motionsOf(fblib);
    return FIELD_TOOLS.fblib.flatMap((shape) => motions.filter((m) => drawnAs(m) === shape).map((m) => ({ kind: m.name, title: motionTitle(m.name), path: m.shape === "path" })));
  }, [isRoutine, library, fblib]);

  useEffect(() => {
    if (selected !== null && selected >= steps.length) setSelected(steps.length ? steps.length - 1 : null);
  }, [selected, steps.length]);

  /** A change the server writes into the text: made after the ones before it, on the text
   * they left (the first once the file is open). Its places (steps[3]) are in the route as it's
   * shown when the change is asked for; each is worked out again when it's made (aim.ts), so a
   * change asked for just after another is made on the step it was aimed at, wherever the other
   * moved it, and refused, saying why, if that step has gone. `edits` may instead be worked out
   * then, from the route as the changes before it left it and where what it was aimed at is in
   * it (`Aim`): null, there's nothing to change. Resolves to the route's check after it (null:
   * nothing was changed); rejects, having said why, if it can't be made. `done`: what the notice
   * says after (worked out from the check before and after it, where it's a function). */
  const change = (
    edits: RouteEdit[] | ((aim: Aim) => RouteEdit[] | null),
    done: string | null | ((before: RouteCheck | null, after: RouteCheck) => string | null) = null,
  ): Promise<RouteCheck | null> => {
    const seen = shownAs; // the route it's aimed at, as it's shown
    const made = queue.current.then(async () => {
      try {
        // (read now: the render that made this change may have been before the file was open)
        if (!fileRef.current) throw new Error(`${pathRef.current} didn't open, so the change made while it was opening wasn't made.`);
        const base = textRef.current;
        let before = checkRef.current?.text === base ? checkRef.current.result : null;
        if (!before) {
          // typed, and not checked yet: checked now, to find in it what the change was aimed at
          before = await checkText(base);
          if (textRef.current !== base) throw new Error("The text changed while that was being written: make the change again.");
          take(base, before); // (an undo may have given a routine its last name back: it's written by that)
        }
        const aim = aimAt(seen && { text: seen.text, route: seen.result.route }, { text: base, route: before.route }, madeRef.current);
        const writing = typeof edits === "function" ? edits(aim) : aimed(edits, aim);
        if (writing === null) return null;
        const patched = await api.patchRoute(filePath, base, writing, routineRef.current);
        if (textRef.current !== base) throw new Error("The text changed while that was being written: make the change again.");
        madeRef.current = [...madeRef.current.slice(1 - MADE_KEPT), { from: base, to: patched.text, edits: writing }];
        textRef.current = patched.text;
        editor.current?.replace(patched.text);
        setText(patched.text);
        take(patched.text, patched.check);
        const said = typeof done === "function" ? done(before, patched.check) : done;
        setNotice(said ? { bad: false, text: said } : null);
        return patched.check;
      } catch (error) {
        setNotice({ bad: true, text: (error as Error).message });
        throw error;
      }
    });
    queue.current = made.catch(() => {});
    return made;
  };
  const set = (location: string, value: unknown, done: string | null = null) => change([{ op: "set", location, value }], done).catch(() => {});
  /** A value added at the end of the list at `location`: a header the route lists already, as it
   * is when it's added (ticked twice before the first was written), isn't listed again. */
  const addTo = (location: string, value: unknown) =>
    change((aim) => (location === "functions" && aim.now?.functions.includes(String(value)) ? null : aimed([{ op: "add", location, value }], aim))).catch(() => {});
  // a fitted drive model asked to be written in (Calibrate's "Write into the route"): once the
  // route reads, set in its drive: section as an edit, to look over and save (Undo takes it out)
  const handled = useRef(0);
  const request = props.request ?? null;
  const ready = !!file && !!route;
  useEffect(() => {
    if (!request || request.id === handled.current || !ready) return;
    handled.current = request.id;
    const edits: RouteEdit[] = Object.entries(request.drive).map(([key, value]) => ({ op: "set", location: `drive.${key}`, value }));
    const keys = Object.keys(request.drive).join(", ");
    change(edits, `Wrote the fitted drive model into its drive: section (${keys}): look it over, then save (Undo takes it out).`).catch(() => {});
  });

  /** One number of a routine's start: on its own where a setPose of numbers starts it, else the
   * whole start, a setPose of its own first in it. Which is worked out when the change is made,
   * so a number changed just after another (before its setPose is written) doesn't put the other
   * back. */
  const setRoutineStart = (i: number, value: number) =>
    change((aim) => {
      const read = aim.now ?? route;
      if (!read || read.start_written) return [{ op: "set", location: `start[${i}]`, value }];
      const whole = [...read.start];
      whole[i] = value;
      return [{ op: "set", location: "start", value: whole }];
    }).catch(() => {});

  /** An option back to its library's default: taken out (if it's written). */
  const unset = (index: number, key: string) => {
    if (!(key in (steps[index]?.options ?? {})) && !(key in (steps[index]?.args ?? {}))) return;
    change([{ op: "remove", location: `steps[${index}].${key}` }]).catch(() => {});
  };

  // --- steps --------------------------------------------------------------------------------

  /** Where the robot is before step `index` (null: after the last), as planned. */
  const before = (index: number | null): LemPose => {
    const at = index ?? steps.length;
    return at === 0 || !planned[at - 1] ? (route?.start ?? [0, 0, 0]) : planned[at - 1].pose;
  };
  /** A step put in after step `after` (as shown), and selected: after the steps put in after it
   * by the changes ahead of it too, so two added at once go in the order they were added; with
   * `after` null, after the last as the route is when it's put in (after the changes ahead of
   * it, or once it's open). `value` may be worked out then, from the route as it is (a copy of
   * a step). `done`: the notice, from its number; `also`: edits made before it, in the same
   * change. */
  const insert = (value: StepValue | ((aim: Aim) => StepValue), after: number | null, done: (number: number) => string, also: RouteEdit[] = []) => {
    let place = after === null ? steps.length : after + 1;
    return change(
      (aim) => {
        place = aim.after(after);
        return [...also, { op: "insert", location: `steps[${place}]`, value: typeof value === "function" ? value(aim) : value }];
      },
      () => done(place + 1),
    ).then((made) => made && setSelected(place));
  };
  /** The step a step added now goes after: the selected one, or (null) the last. */
  const afterSelected = () => selected;
  /** Where the robot is before a step added after step `after` (null: the last), as planned. */
  const beforeAdded = (after: number | null) => before(after === null ? null : after + 1);
  const addKind = (kind: string, fn?: RouteFunctionInfo) => {
    const after = afterSelected();
    if (isRoutine) {
      const value = newRoutineStep(kind, beforeAdded(after), fblib, fn, undefined, track);
      const title = kind === "call" && fn ? `${fn.name}()` : (motionOf(fblib, kind) ? motionTitle(kind) : kind).toLowerCase();
      if (value) insert(value, after, (n) => `Added step ${n}: ${title}.`).catch(() => {});
      else setNotice({ bad: true, text: `This page can't make a ${title} step: write it in the C++ view.` });
      return;
    }
    const step = newStep(kind, beforeAdded(after), fn, undefined, drive, track, library);
    insert(stepValue(step), after, (n) => `Added step ${n}: ${describe(step)}.`).catch(() => {});
  };
  /** A step picked in "Add a step": a function from a header the route doesn't list yet
   * lists the header too, in the same change (once, though the list it was picked from is a
   * check behind). */
  const headersAdding = useRef(new Set<string>());
  useEffect(() => {
    for (const header of route?.functions ?? []) headersAdding.current.delete(header);
  }, [route]);
  const pickStep = (option: StepOption) => {
    const header = option.header;
    if (!header || isRoutine) return addKind(option.kind, option.fn);
    const add = !route?.functions.includes(header) && !headersAdding.current.has(header);
    if (add) headersAdding.current.add(header);
    const after = afterSelected();
    const step = newStep("call", beforeAdded(after), option.fn, undefined, null, track, library);
    const also: RouteEdit[] = add ? [{ op: "add", location: "functions", value: header }] : [];
    insert(stepValue(step), after, (n) => `Added step ${n}: ${describe(step)}${add ? `, and ${header} to the route's functions` : ""}.`, also).catch(() => add && headersAdding.current.delete(header));
  };
  const addAt = (kind: string, point: Point) => {
    const after = afterSelected();
    const from = beforeAdded(after);
    if (isRoutine) {
      const motion = motionOf(fblib, kind);
      const far = Math.hypot(point[0] - from[0], point[1] - from[1]);
      const third = motion?.shape === "pose" ? [Math.round(bearing([from[0], from[1]], point))] : motion?.shape === "arc_to" ? [-Math.max(6, Math.round(far))] : [];
      const round = (v: number) => Math.round(v * 10) / 10;
      // (a path: through the point halfway there, to the point)
      const target = motion?.shape === "path" ? [round((from[0] + point[0]) / 2), round((from[1] + point[1]) / 2), point[0], point[1]] : [point[0], point[1], ...third];
      const value = newRoutineStep(kind, from, fblib, undefined, target, track);
      if (value) insert(value, after, (n) => `Added step ${n}: ${motionTitle(kind).toLowerCase()}.`).catch(() => {});
      return;
    }
    // a pose faces the way there; FBLib's arc bends round a circle as wide as it is far
    const shape = motionInfo(kind, library)?.target;
    const far = Math.hypot(point[0] - from[0], point[1] - from[1]);
    const third = shape === "pose" ? [Math.round(bearing([from[0], from[1]], point))] : shape === "arc_to" ? [-Math.max(6, Math.round(far))] : [];
    const step = newStep(kind, from, undefined, [point[0], point[1], ...third], drive, track, library);
    insert(stepValue(step), after, (n) => `Added step ${n}: ${describe(step)}.`).catch(() => {});
  };
  /** Step `index` (as shown) taken out, wherever the changes ahead of it have moved it (aim.ts);
   * the one after it selected. */
  const remove = (index: number) => {
    let at = index;
    change(
      (aim) => {
        at = aim.step(index);
        return [{ op: "remove", location: `steps[${at}]` }];
      },
      () => `Took step ${at + 1} out (Undo brings it back).`,
    )
      .then((made) => {
        const left = made?.route?.steps.length ?? null;
        if (left !== null) setSelected(left ? Math.min(at, left - 1) : null);
      })
      .catch(() => {});
  };
  /** A copy of step `index` (as shown), as it is when it's made, after it. */
  const duplicate = (index: number) => {
    let from = index;
    const copied = (aim: Aim) => {
      from = aim.step(index);
      return (isRoutine ? routineStepValue : stepValue)(aim.now?.steps[from] ?? steps[index]);
    };
    insert(copied, index, (n) => `Step ${n} is a copy of step ${from + 1}.`).catch(() => {});
  };
  /** Step `index` (as shown) moved to where `to` says, from where it is now (aim.ts): one place
   * up or down from there, or to where another step is. A step that's first or last already
   * isn't moved further. */
  const move = (index: number, to: (aim: Aim, from: number) => number) => {
    let from = index;
    let place = index;
    change(
      (aim) => {
        from = aim.step(index);
        place = to(aim, from);
        const count = aim.now?.steps.length ?? steps.length;
        return place === from || place < 0 || place >= count ? null : [{ op: "move", location: `steps[${from}]`, value: place }];
      },
      () => `Moved step ${from + 1} to ${place + 1}.`,
    )
      .then((made) => made && setSelected(place))
      .catch(() => {});
  };
  const copy = () => {
    if (selected === null || !steps[selected]) return setNotice({ bad: false, text: "Select a step to copy first." });
    copySteps([(isRoutine ? routineStepValue : stepValue)(steps[selected])]);
    setNotice({ bad: false, text: `Copied step ${selected + 1}: Ctrl+V pastes it after the selected step, in this route or another.` });
  };
  const paste = () => {
    const copied = copiedSteps();
    if (!copied?.length) return setNotice({ bad: false, text: "Nothing's copied yet: select a step and press Ctrl+C." });
    insert(copied[0], afterSelected(), (n) => `Pasted it as step ${n}.`).catch(() => {});
  };
  const dropped = (d: Dragged) => {
    if (!route || !base) return;
    setDragged(d);
    change(callDropEdits(base, functions, d) ?? [isRoutine ? routineDropEdit(route, base, d) : dropEdit(route, d)])
      .catch(() => {}) // the notice says why
      .finally(() => setDragged(null));
  };

  const save = async (version: string | null = saved?.version ?? null): Promise<boolean> => {
    setSaving(true);
    const writing = textRef.current;
    try {
      const outcome = await api.saveConfig(filePath, writing, version);
      if ("conflict" in outcome) {
        setConflict(true);
        return false;
      }
      setSaved({ text: writing, version: outcome.version });
      setConflict(false);
      if (routineRef.current) {
        // its names in the file now, if they've changed: from the check of what was written
        const check = checkRef.current?.text === writing ? checkRef.current.result : await checkText(writing).catch(() => null);
        const was = savedAs.current;
        const now = check && namesIn(check);
        if (now) savedAs.current = now;
        if (was && now && (was.routine !== now.routine || was.name !== now.name)) {
          setRenames((had) => ({ was: [...(had?.was ?? []), was], now }));
          props.onRoutineSaved?.(filePath, was, now);
        }
      }
      setNotice(errors ? { bad: true, text: `Saved, with ${errors} error${errors > 1 ? "s" : ""}: it won't run until they're fixed.` } : { bad: false, text: "Saved." });
      props.onSaved(path);
      return true;
    } catch (error) {
      setNotice({ bad: true, text: `Couldn't save: ${(error as Error).message}` });
      return false;
    } finally {
      setSaving(false);
    }
  };
  // the saved runs and sweeps that have a name it had: the team's files, changed only when asked
  const { savedRuns, savedSweeps } = props;
  const oldNamed = useMemo(() => {
    if (!renames) return { runs: [], sweeps: [], count: 0 };
    const projects = props.workspace?.items.filter((i) => i.kind === "project").map((i) => i.path) ?? [];
    const project = projectOfFile(filePath, projects);
    const [runs, sweeps] = [runsToRename(savedRuns, project, renames.was, renames.now), sweepsToRename(savedSweeps, savedRuns, project, renames.was, renames.now)];
    return { runs, sweeps, count: runs.length + sweeps.length };
  }, [renames, savedRuns, savedSweeps, filePath, props.workspace]);
  const renameInSaved = async () => {
    setRenaming(true);
    const { runs, sweeps } = oldNamed;
    const into = (file: string, list: readonly { name: string }[]) => (list.length ? [`into .vexsim/${file}, in ${list.map(({ name }) => name).join(", ")}`] : []);
    const why = await props.onRenameInSaved(runs, sweeps);
    setRenaming(false);
    setNotice(why ? { bad: true, text: why } : { bad: false, text: `Wrote ${renames?.now.name} ${[...into("launch.yaml", runs), ...into("sweeps.yaml", sweeps)].join(", and ")}.` });
    requestAnimationFrame(() => noticeRef.current?.focus()); // (the button has gone: the keyboard hasn't)
  };
  const reloadFromDisk = async () => {
    const opened = await api.route(filePath, routineRef.current).catch((error: Error) => {
      setNotice({ bad: true, text: error.message });
      return null;
    });
    if (!opened) return;
    const check = await checkText(opened.text).catch(() => opened.check); // (its routine by the name the file has, renamed here or not)
    editor.current?.replace(opened.text);
    setText(opened.text);
    setSaved({ text: opened.text, version: opened.version });
    savedAs.current = namesIn(check) ?? savedAs.current;
    take(opened.text, check);
    setConflict(false);
    setNotice({ bad: false, text: "Loaded the file as it is on disk (Undo brings yours back)." });
  };
  const watch = async () => {
    if (dirty && !(await save())) return;
    props.onWatch(routineName === null ? path : routineKey(filePath, routineName));
  };
  /** The file again as saved (another routine was written into it), keeping what Undo has. */
  const reloadFile = async () => {
    const again = await api.route(filePath, routineRef.current);
    editor.current?.replace(again.text);
    setText(again.text);
    setSaved({ text: again.text, version: again.version });
    savedAs.current = namesIn(again.check) ?? savedAs.current;
    take(again.text, again.check);
  };
  const exportRoutes = async () => {
    if (dirty && !(await save())) return; // an export reads the routes' files
    setExporting(true);
  };
  const exported = (done: RoutesExport) => {
    setExporting(false);
    setNotice({ bad: false, text: exportedText(done) });
    props.onSaved(path); // the routine list picks them up
    if (done.library?.updated) recheck(); // (it may have what the route needs now)
  };
  // an FBLib route from before FBLib's routines were C++: all it does is become one
  const convertible = !!result?.convertible;
  const convert = async () => {
    if (dirty && !(await save())) return; // (the route's file is what's read)
    setConverting(true);
  };
  const converted = (done: ConvertedRoute) => {
    setConverting(false);
    setNotice({ bad: false, text: [`Converted into the routine ${done.routine}, in ${done.path}.`, ...done.notes].join(" ") });
    props.onConverted(done);
  };
  const mirror = async (axis: "x" | "y") => {
    try {
      if (isRoutine && dirty && !(await save())) return; // (its copy goes into the file as saved)
      const made = await api.mirrorRoute(filePath, textRef.current, axis, routineName);
      const across = axis === "x" ? "left and right (x = 0)" : "top and bottom (y = 0)";
      if (made.routine) {
        await reloadFile(); // (the file has the copy now)
        props.onOpen(routineKey(made.path, made.routine));
        setNotice({ bad: made.notes.length > 0, text: [`Made ${made.routine} in ${made.path}, mirrored ${across}.`, ...made.notes].join(" ") });
        return;
      }
      props.onOpen(made.path);
      setNotice({ bad: made.notes.length > 0, text: [`Made ${made.path}, mirrored ${across}.`, ...made.notes].join(" ") });
    } catch (error) {
      setNotice({ bad: true, text: `Couldn't mirror it: ${(error as Error).message}` });
    }
  };

  // Ctrl+S anywhere on this tab (the YAML editor handles its own first)
  const saveRef = useRef(() => {});
  saveRef.current = () => {
    if (dirty && !saving) save();
  };
  useEffect(() => {
    if (!props.active) return;
    const onKey = (event: KeyboardEvent) => {
      if (event.defaultPrevented || !(event.ctrlKey || event.metaKey) || event.key.toLowerCase() !== "s") return;
      event.preventDefault();
      saveRef.current();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [props.active]);

  /** The step list's and the field's keys (not while typing in a box or the YAML). */
  const onKey = (event: React.KeyboardEvent) => {
    const target = event.target as HTMLElement;
    if (target.closest("input, select, textarea, .cm-editor")) return;
    const command = event.ctrlKey || event.metaKey;
    const key = event.key.toLowerCase();
    if (command && key === "c" && !event.shiftKey) copy();
    else if (command && key === "v" && !event.shiftKey) paste();
    else if (command && key === "d" && selected !== null) duplicate(selected);
    else if (command && key === "z") (event.shiftKey ? editor.current?.redo() : editor.current?.undo());
    else if (command && key === "y") editor.current?.redo();
    else if ((key === "delete" || key === "backspace") && selected !== null) remove(selected);
    else if (key === "arrowup" && selected !== null) (event.altKey ? move(selected, (_, from) => from - 1) : setSelected(Math.max(0, selected - 1)));
    else if (key === "arrowdown" && steps.length) (event.altKey ? move(selected ?? 0, (_, from) => from + 1) : setSelected(Math.min(steps.length - 1, (selected ?? -1) + 1)));
    else if (key === "escape") (tool ? setTool(null) : setSelected(null));
    else return;
    event.preventDefault();
  };

  /** Where something is written, shown in the YAML view. */
  const showText = (span: TextSpan) => {
    setView("yaml");
    requestAnimationFrame(() => {
      const { from, to } = spanRange(textRef.current, span);
      editor.current?.select(from, to);
      editor.current?.focus();
    });
  };

  if (loadError) {
    return (
      <section className="config-editor" hidden={!props.active} aria-label={`Editing ${path}`}>
        <div className="banner" role="alert">
          Can't open {path}: {loadError}
          <button type="button" className="ghost small" onClick={props.onClose}>
            Close
          </button>
        </div>
        {notice && (
          <div className={`editor-notice small${notice.bad ? " bad" : ""}`} role="status" data-testid="route-notice">
            {notice.text}
          </div>
        )}
      </section>
    );
  }
  const robots = props.workspace?.items.filter((i) => i.kind === "robot") ?? [];
  const fields = props.workspace?.items.filter((i) => i.kind === "field") ?? [];
  const stepIssues = (index: number) => issues.filter((i) => i.location === `steps[${index}]` || i.location.startsWith(`steps[${index}].`));
  /** What the plan says of a step beside its check's issues, which say the same where the check
   * knows where the robot is. (A project with a copy of the motion library that isn't this
   * vexsim's drives as that copy plans: only the check can say.) */
  const stepAdvice = (index: number) =>
    !route || !drawn || shown?.own_library
      ? []
      : (isRoutine ? pathAdvice(route, drawn, planned, index) : planAdvice(drawn, planned, index))
          .map((a) => ({ severity: "warning", location: `steps[${index}].${a.location}`, message: a.message }))
          .filter((a) => !issues.some((issue) => issue.location === a.location));
  /** The simulated run as `vexsim route run --json` prints it: copied, or saved as a file. */
  const copyRun = async (ran: RouteRun) => {
    try {
      await navigator.clipboard.writeText(runJson(ran));
      setNotice({ bad: false, text: "Copied the simulated run as JSON." });
    } catch {
      setNotice({ bad: true, text: "Couldn't copy it here: save it as a file instead." });
    }
  };
  const saveRun = (ran: RouteRun) => saveFile(new Blob([runJson(ran)], { type: "application/json" }), runFileName(path, seed, noise));
  return (
    <section className="config-editor route-editor" hidden={!props.active} aria-label={`Editing ${path}`} data-testid="route-editor" data-path={path} onKeyDown={onKey}>
      <div className="editor-bar">
        <span className="editor-path" title={path}>
          {path}
        </span>
        {!file && <span className="muted small">opening…</span>}
        <span className="view-switch" role="group" aria-label="Show">
          <button type="button" className={`small${view === "steps" ? " on" : ""}`} aria-pressed={view === "steps"} onClick={() => setView("steps")} title="Its steps, each opened into a form" data-testid="view-steps">
            Steps
          </button>
          <button type="button" className={`small${view === "yaml" ? " on" : ""}`} aria-pressed={view === "yaml"} onClick={() => setView("yaml")} title={isRoutine ? "The routine's file, its C++" : "The route's text"} data-testid="view-yaml">
            {isRoutine ? "C++" : "YAML"}
          </button>
        </span>
        <span className="spacer" />
        <span className={`editor-state small${errors ? " bad" : ""}`} data-testid="route-state">
          {!current ? "checking…" : issues.length ? `${errors} error${errors === 1 ? "" : "s"}, ${issues.length - errors} warning${issues.length - errors === 1 ? "" : "s"}` : "no problems"}
          {dirty ? " · unsaved changes" : ""}
        </span>
        <button type="button" onClick={() => editor.current?.undo()} title="Undo the last change (Ctrl+Z)" data-testid="undo">
          Undo
        </button>
        <button type="button" onClick={() => editor.current?.redo()} title="Redo it (Ctrl+Shift+Z)" data-testid="redo">
          Redo
        </button>
        <button type="button" onClick={watch} disabled={!route || errors > 0 || saving} title="Run it on the Simulate page, with its timeline and plots (saving it first)" data-testid="watch">
          Watch
        </button>
        {convertible && (
          <button type="button" className="primary" onClick={convert} disabled={saving} title="Write it into its project's auton file as a routine, in C++ (vexsim route convert): see the change before it's written" data-testid="convert">
            Convert…
          </button>
        )}
        {!isRoutine && !convertible && (
          <button type="button" onClick={exportRoutes} disabled={!shown?.project || saving} title="Write the project's routes into it as routines, for the robot (saving this one first): see what changes before it's written" data-testid="export">
            Export…
          </button>
        )}
        <button type="button" onClick={() => saved && editor.current?.replace(saved.text)} disabled={!dirty || saving} title="Back to the file as it was saved (Undo undoes this too)">
          Revert
        </button>
        <button type="button" className="primary" onClick={() => save()} disabled={!dirty || saving} data-testid="save-route" title="Write it to the file (Ctrl+S)">
          {saving ? "Saving…" : "Save"}
        </button>
      </div>
      {props.closing && (
        <div className="editor-ask" role="alertdialog" aria-label="Unsaved changes">
          Save your changes to {path} before closing?
          <button type="button" className="primary small" onClick={async () => (await save()) && props.onClose()}>
            Save
          </button>
          <button type="button" className="small" onClick={props.onClose}>
            Don't save
          </button>
          <button type="button" className="ghost small" onClick={props.onKeepOpen}>
            Cancel
          </button>
        </div>
      )}
      {conflict && (
        <div className="editor-ask bad" role="alert">
          {path} changed on disk since you opened it.
          <button type="button" className="small" onClick={() => save(null)}>
            Save yours over it
          </button>
          <button type="button" className="small" onClick={reloadFromDisk}>
            Load the file's
          </button>
        </div>
      )}
      {notice ? (
        <div className={`editor-notice small${notice.bad ? " bad" : ""}`} role="status" ref={noticeRef} tabIndex={-1} data-testid="route-notice">
          {notice.text}
        </div>
      ) : (
        // (its place is kept: the field below would jump under the pointer as it comes and goes)
        <div className="editor-notice small none" aria-hidden="true">
          &nbsp;
        </div>
      )}
      {renames && oldNamed.count > 0 && (
        <div className="editor-ask" role="status" data-testid="old-name-saved">
          {oldNamesText(oldNamed.runs, oldNamed.sweeps)}
          <button type="button" className="small" onClick={renameInSaved} disabled={renaming} title="Write its new name into .vexsim/launch.yaml and .vexsim/sweeps.yaml, where they have the old one: the rest of each file, its comments among it, stays as it is" data-testid="rename-in-saved">
            Change {oldNamed.count === 1 ? "it" : "them"} to {renames.now.name}
          </button>
        </div>
      )}
      <div className="editor-split designing">
        <div className="editor-text" hidden={view !== "yaml"}>
          {file && (
            <YamlEditor
              ref={editor}
              initial={file.text}
              issues={checked ? { text: checked.text, issues: checked.result.issues } : null}
              onChange={setText}
              onCursor={(line) => {
                const places = result?.places ?? {};
                const at = Object.entries(places).find(([key, span]) => key.startsWith("steps[") && span.line === line);
                if (at && current) setSelected(Number(at[0].slice(6, -1)));
              }}
              onSave={() => dirty && save()}
              label={isRoutine ? `${filePath}, C++` : `${path}, YAML`}
              language={isRoutine ? "cpp" : "yaml"}
              onPlain={() => setNotice({ bad: true, text: "The C++ view's colors didn't load: its text is plain until the page is loaded again." })}
            />
          )}
        </div>
        {view === "steps" && (
          <div className="design-panel route-panel" data-testid="route-panel">
            {!route ? (
              <p className="muted small">{convertible ? "This route is from before FBLib's routines were C++, in their project's auton file: it can't be drawn or run as it is. Convert… (above) writes it there as a routine, shows you the change first, and opens it here." : file ? (isRoutine ? `${routineName} doesn't read: ${issues[0]?.message ?? "fix it in the C++ view"}` : "This route's YAML doesn't read, so there's nothing to show here yet: fix it in the YAML view.") : "Opening…"}</p>
            ) : (
              <fieldset disabled={stale && current}>
                {isRoutine ? (
                  <RoutineHead check={shown!} file={filePath} start={runStart} onSet={(location, value) => set(location, value)} onStart={setRoutineStart} />
                ) : (
                  <RouteHead
                    path={path}
                    check={shown!}
                    robots={robots.map((r) => [r.path, r.name] as const)}
                    fields={fields.map((f) => [f.path, f.name] as const)}
                    onSet={(location, value) => set(location, value)}
                    onAdd={addTo}
                    onRemove={(location) => change([{ op: "remove", location }]).catch(() => {})}
                  />
                )}
                <section>
                  <h3>
                    Steps <span className="count">{steps.length}</span>
                  </h3>
                  <ol className="route-steps" data-testid="steps">
                    {steps.map((step, i) => {
                      const end = simulated?.steps[i];
                      const off = end?.pose && planned[i] ? Math.hypot(end.pose[0] - planned[i].pose[0], end.pose[1] - planned[i].pose[1]) : null;
                      const word = end ? lastWord(end, library) : null;
                      const found = [...stepIssues(i), ...stepAdvice(i)];
                      const level = found.some((x) => x.severity === "error") ? " error" : found.length || marks[i]?.length ? " warning" : "";
                      return (
                        <li
                          key={i}
                          className={`design-item route-step${i === selected ? " on" : ""}${level}`}
                          data-testid={`step-${i}`}
                          data-planned={planned[i]?.pose.map((v) => v.toFixed(2)).join(",")}
                          draggable
                          onDragStart={(e) => e.dataTransfer.setData("text/x-vexsim-step", String(i))}
                          onDragOver={(e) => e.dataTransfer.types.includes("text/x-vexsim-step") && e.preventDefault()}
                          onDrop={(e) => {
                            const from = Number(e.dataTransfer.getData("text/x-vexsim-step"));
                            if (Number.isInteger(from)) move(from, (aim) => aim.step(i)); // (where the step it's dropped on is now)
                          }}
                        >
                          <div className="design-item-head" onClick={() => setSelected(i === selected ? null : i)}>
                            <span className="step-number" aria-hidden="true">
                              {i + 1}
                            </span>
                            <span className="step-label" title={isRoutine ? step.label : describe(step)}>
                              {isRoutine ? step.kind === "code" ? <code>{step.label}</code> : step.label : describe(step)}
                            </span>
                            <span className="step-end small" data-testid={`step-end-${i}`} data-pose={end?.pose?.map((v) => v.toFixed(2)).join(",") ?? ""}>
                              {!planned[i]?.known && !planned[i]?.ran ? <span title={(drawn?.steps[i] as DrawnStep | undefined)?.unsure ? "How it goes, or ends facing, is written as code: it's drawn as its target alone says until a run says" : "Nothing says where it goes: it's carried on unmoved until a run says"}>?</span> : null}
                              {marks[i]?.length ? <span className="bad" title={`Its end hits ${marks[i].join(" and ")}`}>⚠</span> : null}
                              {end?.ended_s != null ? ` ${end.ended_s.toFixed(2)} s` : ""}
                              {off != null ? ` · ${off.toFixed(1)} in off` : ""}
                              {end?.timed_out ? <span className="bad" title="It used up its timeout"> ⏱ TIMEOUT</span> : null}
                              {word ? <span className={word.bad ? "bad" : "muted"} title={`How ${word.from}`} data-testid={`step-word-${i}`}> {word.text}</span> : null}
                              {end?.ended_s == null && planned[i]?.seconds != null ? <span className="muted" title="How long its plan takes"> {planned[i].seconds!.toFixed(2)} s planned</span> : null}
                              {planned[i]?.own && planned[i].result && GAVE_UP.includes(planned[i].result!) ? <span className="bad" title={`${LIBRARY_TITLE[library]}'s own dry run of this step ends ${planned[i].result}, on an ideal drive: it doesn't reach its target as it is`}> plan: {planned[i].result}</span> : null}
                            </span>
                          </div>
                          {i === selected && isRoutine && (
                            <RoutineStepForm
                              step={step}
                              index={i}
                              api={fblib}
                              functions={functions}
                              issues={found.map((x) => x.message)}
                              onSet={(key, value) => set(`steps[${i}].${key}`, value)}
                              onTakeOut={(key) => change([{ op: "remove", location: `steps[${i}].${key}` }]).catch(() => {})}
                              onMove={(key, to) => change([{ op: "move", location: `steps[${i}].${key}`, value: to }]).catch(() => {})}
                              onDuplicate={() => duplicate(i)}
                              onRemove={() => remove(i)}
                            />
                          )}
                          {i === selected && !isRoutine && (
                            <StepForm
                              step={step}
                              index={i}
                              functions={functions}
                              issues={found.map((x) => x.message)}
                              from={before(i)}
                              planned={planned[i]}
                              drive={drive}
                              settles={shown?.own_library ? null : settles(step)}
                              onSet={(key, value) => set(`steps[${i}].${key}`, value)}
                              onAdd={(key, value) => change([{ op: "add", location: `steps[${i}].${key}`, value }]).catch(() => {})}
                              onTakeOut={(key) => change([{ op: "remove", location: `steps[${i}].${key}` }]).catch(() => {})}
                              onInsert={(key, value) => change([{ op: "insert", location: `steps[${i}].${key}`, value }]).catch(() => {})}
                              onMove={(key, to) => change([{ op: "move", location: `steps[${i}].${key}`, value: to }]).catch(() => {})}
                              onUnset={(key) => unset(i, key)}
                              onReplace={(value) => set(`steps[${i}]`, value)}
                              onDuplicate={() => duplicate(i)}
                              onRemove={() => remove(i)}
                            />
                          )}
                        </li>
                      );
                    })}
                  </ol>
                  {!steps.length && <p className="muted small">No steps yet: add one, or pick a motion tool and click the field.</p>}
                  <StepPicker options={options} onPick={pickStep} />
                </section>
              </fieldset>
            )}
          </div>
        )}
        <div className="route-side">
          <div className="route-tools" role="toolbar" aria-label="Field tools">
            <button type="button" className={`small${tool === null ? " on" : ""}`} aria-pressed={tool === null} onClick={() => setTool(null)} data-testid="tool-select" title="Select a step by its number; drag the start, and the selected step's target and heading">
              Select
            </button>
            {fieldTools.map(({ kind, title }) => (
              <button key={kind} type="button" className={`small${tool === kind ? " on" : ""}`} aria-pressed={tool === kind} onClick={() => setTool(tool === kind ? null : kind)} data-testid={`tool-${kind}`} title={`Click the field: a "${title.toLowerCase()}" step there`}>
                {title}
              </button>
            ))}
            <span className="view-switch route-mirror" role="group" aria-label="Mirror">
              <button type="button" className="small" onClick={() => mirror("x")} disabled={!route || stale} title="A copy for the other side of the field: mirrored left and right, across x = 0" data-testid="mirror-x">
                Mirror ↔
              </button>
              <button type="button" className="small" onClick={() => mirror("y")} disabled={!route || stale} title="A copy for the other side of the field: mirrored top and bottom, across y = 0" data-testid="mirror-y">
                Mirror ↕
              </button>
            </span>
          </div>
          <RouteField
            preview={shown?.preview ?? null}
            empty={convertible ? "It's drawn once it's converted into a routine" : undefined}
            start={drawn?.start ?? null}
            startFixed={!!route?.start_from}
            steps={drawn?.steps ?? []}
            callTargets={pointsOfCalls}
            planned={planned}
            topSpeed={drive?.max_velocity ?? null}
            marks={marks}
            selected={selected}
            run={simulated}
            stale={stale}
            tool={tool}
            toolTitle={fieldTools.find((t) => t.kind === tool)?.title ?? null}
            toolPath={fieldTools.find((t) => t.kind === tool)?.path ?? false}
            onSelect={setSelected}
            onDrag={(d) => d && setDragged(d)}
            onDrop={dropped}
            onAdd={addAt}
          />
          <div className="route-sim-bar">
            <p className="route-sim small" data-testid="route-sim">
              {running
                ? "Simulating… (a project's first run builds it first)"
                : runError?.key === want
                  ? `Couldn't simulate it: ${runError.message}`
                  : simulated
                    ? runSummary(simulated) + (simulated.finished && !simulated.error ? planNote(simulated, library) : "")
                    : errors
                      ? convertible
                        ? "It runs once it's converted into a routine."
                        : "It runs once its errors are fixed."
                      : autoSimulate
                        ? "It runs a moment after each change."
                        : run
                          ? "Changed since it was simulated."
                          : "Not simulated yet."}
            </p>
            <label className="small" title="Simulate a route by itself, a moment after each change. Off, it's simulated only when you press Simulate, and editing is lighter on the computer. For every route, and remembered">
              <input type="checkbox" checked={autoSimulate} onChange={(e) => props.onAutoSimulate(e.target.checked)} data-testid="auto-simulate" />
              Simulate automatically
            </label>
            <label className="small" title="The seed of the simulated run's random numbers (its sensor noise): another seed, another run">
              Seed
              <NumberBox value={seed} label="Seed of the simulated run" placeholder="0" whole onCommit={(v) => setSeed(v === null || v < 0 ? 0 : v)} testid="route-seed" />
            </label>
            <label className="small" title="How noisy the robot's sensors are in the simulated run: as the robot's config has them, or one of vexsim's presets">
              Noise
              <select value={noise} onChange={(e) => setNoise(e.target.value as "" | Noise)} aria-label="Sensor noise of the simulated run" data-testid="route-noise">
                <option value="">as configured</option>
                {NOISE.map((preset) => (
                  <option key={preset} value={preset}>
                    {preset}
                  </option>
                ))}
              </select>
            </label>
            <button
              type="button"
              className="small"
              onClick={simulate}
              disabled={!runnable || running}
              title={simulated || autoSimulate ? "Simulate it again as it is: after a change to the project's code, say (what changed is built again first)" : "Simulate the route as it is"}
              data-testid="simulate-again"
            >
              {simulated || autoSimulate ? "Simulate again" : "Simulate"}
            </button>
          </div>
        </div>
      </div>
      {route && (
        <RunTable
          run={simulated}
          library={library}
          open={runOpen}
          onToggle={setRunOpen}
          waiting={running ? "Simulating…" : "It shows here once the route has been simulated."}
          onCopy={() => simulated && copyRun(simulated)}
          onSave={() => simulated && saveRun(simulated)}
        />
      )}
      {route && (
        <RouteSeeds
          wanted={JSON.stringify([text, noise, ...placedBy])}
          request={(seeds) => ({ kind: "route_seeds", route: filePath, text, seeds, noise: noise || null, ...runAs })}
          runnable={runnable}
          active={props.active}
          ends={planned.map((p, i) => (p.known && !(PAUSES as readonly string[]).includes(steps[i]?.kind) ? p.pose : null))}
          seed={seed}
          onSeed={showSeed}
        />
      )}
      {exporting && shown?.project && (
        // (this route was saved first: the list may not know it yet)
        <ExportDialog project={shown.project} unsaved={props.unsavedRoutes.filter((other) => other !== path)} onClose={() => setExporting(false)} onExported={exported} />
      )}
      {converting && <ConvertDialog route={path} unsaved={props.unsavedRoutes} onClose={() => setConverting(false)} onConverted={converted} />}
      <div className="editor-foot">
        <ul className="config-problems" data-testid="route-problems">
          {issues.length === 0 ? (
            <li className="muted">{current ? "No problems." : "Checking…"}</li>
          ) : (
            issues.map((issue, i) => (
              <li key={i}>
                <span className={`badge ${issue.severity}`}>{issue.severity}</span>
                <button type="button" className="place" disabled={!issue.span || !current} onClick={() => issue.span && showText(issue.span)}>
                  {issue.location || "(document)"}
                  {issue.span ? ` (line ${issue.span.line})` : ""}
                </button>{" "}
                <span className="message">{issue.message}</span>
              </li>
            ))
          )}
        </ul>
      </div>
    </section>
  );
}

/** A routine's names, as a text of its file has them (null: a route, or it doesn't read). */
function namesIn(check: RouteCheck): RoutineNames | null {
  const route = check.route;
  return route?.routine ? { routine: route.routine, name: route.name } : null;
}

/** A number box: changes are written when it's left or Enter is pressed; empty means
 * the default (shown as its placeholder). Read-only, it shows a value it can't change. */
function NumberBox(props: { value: number | null | undefined; label: string; placeholder?: string; whole?: boolean; onCommit: (value: number | null) => void; testid?: string; wide?: boolean; readOnly?: boolean }) {
  const [draft, setDraft] = useState<string | null>(null);
  const shown = draft ?? (props.value == null ? "" : String(props.value));
  const commit = () => {
    if (draft === null) return;
    const typed = draft.trim();
    setDraft(null);
    if (typed === "") {
      if (props.value != null) props.onCommit(null);
      return;
    }
    const value = Number(typed);
    if (!Number.isFinite(value) || (props.whole && !Number.isInteger(value))) return; // back to what it was
    if (value !== props.value) props.onCommit(value);
  };
  return (
    <input
      className={props.wide ? "wide" : "num"}
      inputMode="decimal"
      aria-label={props.label}
      title={props.label}
      value={shown}
      placeholder={props.placeholder}
      readOnly={props.readOnly}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") commit();
        if (e.key === "Escape") setDraft(null);
      }}
      data-testid={props.testid}
    />
  );
}

/** A route's drive: section, its keys as the form shows them: label, unit. */
const DRIVE_FIELDS: readonly (readonly [keyof RouteDriveInfo, string, string])[] = [
  ["kS", "kS", "V"],
  ["kV", "kV", "V per in/s"],
  ["kA", "kA", "V per in/s²"],
  ["kT", "kT", "V, turning"],
  ["kP", "kP", "V per in/s behind"],
  ["max_velocity", "Max speed", "in/s"],
  ["max_accel", "Max accel", "in/s²"],
  ["max_lateral_accel", "Max turning accel", "in/s²"],
];

function Row(props: { label: string; children: ReactNode; unit?: string }) {
  return (
    <div className="design-row">
      <span className="design-label">{props.label}</span>
      <span className="design-values">{props.children}</span>
      <span className="design-unit muted">{props.unit ?? ""}</span>
    </div>
  );
}

/** The route's own settings: its name, start, robot, field and the headers of its functions. */
function RouteHead(props: {
  path: string;
  check: RouteCheck;
  robots: readonly (readonly [string, string])[];
  fields: readonly (readonly [string, string])[];
  onSet: (location: string, value: unknown) => void;
  onAdd: (location: string, value: unknown) => void; // to the end of the list there
  onRemove: (location: string) => void;
}) {
  const route = props.check.route!;
  const written = Object.hasOwn(props.check.places ?? {}, "drive"); // its drive: section, even empty
  const [name, setName] = useState<string | null>(null);
  const start = route.start;
  // each number on its own, so one changed just after another doesn't put the other back
  const setStart = (i: number, value: number | null) => value !== null && props.onSet(`start[${i}]`, value);
  const listed = new Set(route.functions);
  return (
    <section>
      <h3>Route</h3>
      <Row label="Name">
        <input
          className="wide"
          aria-label="Route name"
          value={name ?? route.name}
          onChange={(e) => setName(e.target.value)}
          onBlur={() => {
            if (name !== null && name.trim() && name !== route.name) props.onSet("name", name.trim());
            setName(null);
          }}
          onKeyDown={(e) => e.key === "Enter" && (e.target as HTMLInputElement).blur()}
          data-testid="route-name"
        />
      </Row>
      <Row label="Start" unit="in, °">
        <NumberBox value={start[0]} label="Start x (in)" onCommit={(v) => setStart(0, v)} testid="route-start-x" />
        <NumberBox value={start[1]} label="Start y (in)" onCommit={(v) => setStart(1, v)} testid="route-start-y" />
        <NumberBox value={start[2]} label="Start θ (degrees clockwise from +y)" onCommit={(v) => setStart(2, v)} testid="route-start-theta" />
      </Row>
      <Row label="Robot">
        <select
          className="wide"
          value={props.check.robot_path ?? ""}
          onChange={(e) => e.target.value && props.onSet("robot", relativePath(props.path, e.target.value))}
          aria-label="Robot"
          data-testid="route-robot"
        >
          {!props.check.robot_path && <option value="">{route.robot ?? "Pick one…"}</option>}
          {props.robots.map(([path, name]) => (
            <option key={path} value={path}>
              {name}
            </option>
          ))}
        </select>
      </Row>
      <Row label="Field">
        <select
          className="wide"
          value={props.check.field_path ?? ""}
          onChange={(e) => (e.target.value ? props.onSet("field", relativePath(props.path, e.target.value)) : route.field && props.onRemove("field"))}
          aria-label="Field"
          data-testid="route-field-select"
        >
          <option value="">Empty field (walls only)</option>
          {props.fields.map(([path, name]) => (
            <option key={path} value={path}>
              {name}
            </option>
          ))}
        </select>
      </Row>
      {(written || props.check.drive) && (
        <DriveModel
          route={route.drive ?? {}}
          drive={props.check.drive ?? null}
          written={written}
          used={route.steps.some((step) => isOwn(step.kind, step.library ?? "lemlib"))}
          onSet={props.onSet}
          onRemove={props.onRemove}
        />
      )}
      <details className="route-headers" open={route.functions.length === 0 && props.check.headers.length > 0}>
        <summary className="small">
          The team's functions: {route.functions.length ? route.functions.map((h) => h.split("/").at(-1)).join(", ") : "none yet"}
        </summary>
        {[...props.check.headers, ...route.functions.filter((h) => !props.check.headers.includes(h))].map((header) => (
          <label key={header} className="small route-header">
            <input
              type="checkbox"
              checked={listed.has(header)}
              onChange={(e) => (e.target.checked ? props.onAdd("functions", header) : props.onRemove(`functions[${route.functions.indexOf(header)}]`))}
              data-testid={`header-${header}`}
            />{" "}
            {header}
            {!props.check.headers.includes(header) && <span className="muted"> (listed; not one of the project's own headers under include/)</span>}
          </label>
        ))}
        {!props.check.headers.length && !route.functions.length && <p className="muted small">The project has no headers of its own under include/.</p>}
        <AnotherHeader listed={route.functions} onAdd={(header) => props.onAdd("functions", header)} />
        <CantBeSteps others={props.check.others} />
      </details>
    </section>
  );
}

/** Any other header of the project's for the route's functions (include/main.h, src/x.hpp): its
 * path in the project, typed. The route's check says if the project has no such file. */
function AnotherHeader(props: { listed: readonly string[]; onAdd: (header: string) => void }) {
  const [text, setText] = useState("");
  const header = text.trim().replace(/\\/g, "/").replace(/^\.\//, "");
  const add = () => {
    if (header && !props.listed.includes(header)) props.onAdd(header);
    setText("");
  };
  return (
    <div className="form-row small">
      <input
        value={text}
        onChange={(e) => setText(e.target.value)}
        onKeyDown={(e) => {
          if (e.key === "Enter") {
            e.preventDefault();
            add();
          }
        }}
        placeholder="another header: src/moves.hpp"
        aria-label="Another header for its functions (its path in the project)"
        spellCheck={false}
        data-testid="route-header-other"
      />
      <button type="button" className="small" disabled={!header || props.listed.includes(header)} onClick={add} data-testid="route-header-add">
        Add
      </button>
    </div>
  );
}

/** The functions the route's headers declare that a step can't call, and why (overloaded, it
 * takes a pointer or a reference...): `vexsim route check --functions`'s "not callable". */
function CantBeSteps(props: { others: readonly NotRouteFunctionInfo[] }) {
  if (!props.others.length) return null;
  return (
    <div className="route-others" data-testid="route-others">
      <p className="small">Can't be steps:</p>
      <ul className="small">
        {props.others.map((other) => (
          <li key={`${other.header}:${other.line}:${other.name}`} data-testid={`route-other-${other.name}`}>
            <code>{other.name}()</code> {other.why}{" "}
            <span className="muted">
              ({other.header.split("/").at(-1)}, line {other.line})
            </span>
          </li>
        ))}
      </ul>
    </div>
  );
}

/** The model of the drive its arcs and smooth paths drive with: each number the route's
 * drive: section gives, or (empty) vexsim's. */
/** The drive model its arcs and smooth paths drive with (`drive:`): its own numbers, vexsim's
 * (`drive`, from the robot) for the rest. Offered wherever they'd drive with it (a
 * differential drive or an H-drive), before the first arc too; and wherever `drive:` is
 * written, to change or take out. */
function DriveModel(props: {
  route: Record<string, number>;
  drive: RouteDriveInfo | null; // vexsim's, where its motions could drive with it
  written: boolean; // drive: is in the text
  used: boolean; // one of its steps drives with it
  onSet: (location: string, value: unknown) => void;
  onRemove: (location: string) => void;
}) {
  const given = Object.keys(props.route).length;
  const said = !props.drive
    ? "unused: vexsim's arcs and smooth paths drive a differential drive or an H-drive's sides, and this robot has neither"
    : given
      ? "its own numbers, and vexsim's for the rest"
      : props.used
        ? "vexsim's, from the robot"
        : "vexsim's, from the robot (for an arc or a smooth path, when it has one)";
  return (
    <details className="route-drive" open={given > 0 || (props.written && !props.drive)} data-testid="route-drive">
      <summary className="small">Drive model for its arcs and smooth paths: {said}</summary>
      {DRIVE_FIELDS.map(([key, label, unit]) => (
        <Row key={key} label={label} unit={unit}>
          <NumberBox
            value={props.route[key] ?? null}
            label={props.drive ? `${label} (empty: vexsim's, ${props.drive[key]})` : `${label} (empty: none)`}
            placeholder={props.drive ? String(props.drive[key]) : ""}
            onCommit={(v) => (v === null ? key in props.route && props.onRemove(`drive.${key}`) : props.onSet(`drive.${key}`, v))}
            testid={`route-drive-${key}`}
          />
        </Row>
      ))}
      {props.written && (
        <Row label="">
          <button type="button" className="small" onClick={() => props.onRemove("drive")} title="Take its drive: section out of the route (Undo puts it back)" data-testid="route-drive-remove">
            Take drive: out
          </button>
        </Row>
      )}
      <p className="muted small">
        How the drive answers voltage: each side gets kS + kV × its speed + kA × its acceleration, kT more on the outside of a turn (against the wheels' scrub), and kP more for each in/s its wheels are behind. And the limits its arcs and paths are planned within. vexsim works them out
        by driving the robot's config; for the real robot, fit them to its log on the Calibrate page and write them here.
      </p>
    </details>
  );
}

// The turn a direction left out makes, as its option's own value in the form
const SHORT_WAY = "";
const LABELS: Record<string, string> = {
  max_speed: "Max speed",
  min_speed: "Min speed",
  early_exit: "Exit early",
  lead: "Lead",
  horizontal_drift: "Drift",
  tolerance: "Tolerance",
  heading_tolerance: "Heading tolerance",
  lead_decay: "Lead decay",
  offset: "Offset",
  b_bar: "Steering b̄",
  zeta: "Damping ζ",
  lookahead: "Lookahead",
  max_accel: "Max accel",
  settle_push: "Push at rest",
  approach: "Approach",
};
const UNITS: Record<string, string> = { heading_tolerance: "°", offset: "° clockwise", early_exit: "in", lookahead: "in", max_accel: "in/s²", settle_push: "a second", approach: "in" };

/** What an FBLib routine's run says of FBLib's own plan of it, for the line under the field. */
function planNote(run: RouteRun, library: Library): string {
  const plan = run.plan;
  if (!plan) return "";
  if (plan.error) return ` · ${LIBRARY_TITLE[library]}'s own plan: ${plan.error}`;
  return plan.seconds != null ? ` · ${LIBRARY_TITLE[library]}'s own plan (dotted): ${plan.seconds.toFixed(2)} s of motion` : "";
}

/** The simulated run step by step, as `vexsim route run` prints it: when each step started and
 * ended, how long it took, where the robot really was, where its library's odometry put it and
 * (an FBLib routine's) where the library's own plan ended it, what one of vexsim's own motions
 * says of itself, and how it ended. And the run as
 * JSON, as `vexsim route run --json` prints it, to copy or save. */
function RunTable(props: { run: RouteRun | null; library: Library; open: boolean; onToggle: (open: boolean) => void; waiting: string; onCopy: () => void; onSave: () => void }) {
  const box = useScrollFocus<HTMLDivElement>();
  const { run } = props;
  const title = LIBRARY_TITLE[props.library];
  const rows = run ? runRows(run) : [];
  const accounts = rows.some((row) => row.account); // one of vexsim's own motions is among them
  const note = run ? planText(run, props.library) : "";
  return (
    <details className="route-run" open={props.open} onToggle={(e) => props.onToggle(e.currentTarget.open)} data-testid="route-run">
      <summary className="small">The simulated run, step by step</summary>
      {!run ? (
        <p className="muted small">{props.waiting}</p>
      ) : (
        <>
          <div className="table-scroll" ref={box} role="group" aria-label="The simulated run's steps">
            <table className="data" data-testid="route-run-table">
              <thead>
                <tr>
                  <th className="num">#</th>
                  <th>Step</th>
                  <th className="num" title="Seconds into the autonomous period">
                    Started (s)
                  </th>
                  <th className="num" title="Seconds into the autonomous period">
                    Ended (s)
                  </th>
                  <th className="num">Took (s)</th>
                  <th title="Where the robot really was when it ended: x, y in inches, θ in degrees clockwise from +y">Robot (x, y, θ)</th>
                  <th title={`Where ${title}'s odometry put the robot then`}>{title} (x, y, θ)</th>
                  {run.plan && <th title={`Where ${title}'s own dry run of the steps ended it, on an ideal drive`}>{title}'s plan (x, y, θ)</th>}
                  {accounts && (
                    <th title="What vexsim's own motions (arcs and smooth paths) said of themselves as they ended: how far LemLib's odometry left them from their target, how fast they still moved, and how far behind their plan they fell where that slowed it (2 in or more)">
                      By its own account
                    </th>
                  )}
                  <th title={props.library === "fblib" ? "FBLib's own word for how its motion ended" : "How its motion ended: an arc or a smooth path (vexsim's own) in its own word. LemLib says only that one is done"}>How it ended</th>
                </tr>
              </thead>
              <tbody>
                {rows.map((row) => (
                  <tr key={row.number} data-testid={`route-run-${row.number}`}>
                    <td className="num">{row.number}</td>
                    <td>{row.label}</td>
                    <td className="num">{row.started}</td>
                    <td className="num">{row.ended}</td>
                    <td className="num">{row.took}</td>
                    <td className="num">{row.robot}</td>
                    <td className="num">{row.library}</td>
                    {run.plan && <td className="num">{row.plan}</td>}
                    {accounts && <td className="account">{row.account}</td>}
                    <td className={row.short ? "bad" : undefined}>{row.how}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
          {note && <p className="muted small">{note}</p>}
          <div className="route-run-actions">
            <button type="button" className="small" onClick={props.onCopy} title="The run as vexsim route run --json prints it, to paste somewhere" data-testid="route-run-copy">
              Copy JSON
            </button>
            <button type="button" className="small" onClick={props.onSave} title="The run as vexsim route run --json prints it, saved as a file" data-testid="route-run-save">
              Save JSON…
            </button>
          </div>
        </>
      )}
    </details>
  );
}

/** The selected step's form: everything it says, each written in place as it changes. */
function StepForm(props: {
  step: RouteStepData;
  index: number;
  functions: readonly RouteFunctionInfo[];
  issues: string[];
  from: LemPose; // where the robot is before it, as planned
  planned: Planned | undefined;
  drive: RouteDriveInfo | null; // what vexsim's own motions drive with
  settles: boolean | null; // whether one of vexsim's own settles after its plan (null: as the project's copy of them does)
  onSet: (key: string, value: unknown) => void;
  onAdd: (key: string, value: unknown) => void; // to the end of the list there
  onTakeOut: (key: string) => void; // a list's item
  onInsert: (key: string, value: unknown) => void; // a list's item, put before the one there
  onMove: (key: string, to: number) => void; // a list's item, to another place in it
  onUnset: (key: string) => void;
  onReplace: (value: StepValue) => void;
  onDuplicate: () => void;
  onRemove: () => void;
}) {
  const { step, index } = props;
  const id = (key: string) => `step-${index}-${key}`;
  let body: ReactNode = null;
  const info = infoOf(step);
  const title = LIBRARY_TITLE[step.library ?? "lemlib"];
  if (info) {
    const target = step.target;
    const single = info.target === "heading" || info.target === "distance"; // written as one number
    const setTarget = (i: number, value: number | null) => value !== null && props.onSet(single ? step.kind : `${step.kind}[${i}]`, value);
    const option = (key: string) => step.options[key];
    const drive = props.drive;
    // vexsim's own motions' options: what one left empty is, and as its box shows it
    const owned: Record<string, [string, string, string, string]> = {
      max_velocity: ["Max speed", "in/s", drive ? `the drive's, ${drive.max_velocity}` : "the drive's", drive ? String(drive.max_velocity) : "auto"],
      max_accel: ["Max accel", "in/s²", drive ? `the drive's, ${drive.max_accel}` : "the drive's", drive ? String(drive.max_accel) : "auto"],
      max_lateral_accel: ["Turn limit", "in/s²", "drive limit", String(drive?.max_lateral_accel ?? "auto")],
      max_volts: ["Planning voltage", "V", "10.5", "10.5"],
      start_velocity: ["Entry speed", "in/s", "previous exit or measured speed", "auto"],
      end_velocity: ["Exit speed", "in/s", "stop and settle", "0"],
      b_bar: ["Steering b̄", "", "2, scaled by track width", "2"],
      zeta: ["Damping ζ", "", "0.7", "0.7"],
      end_heading: ["Ends facing", "°", "the way the path goes (degrees clockwise from +y)", "auto"],
    };
    const number = (key: string, label: string, whole = false) => {
      const [, unit, empty, shown] = owned[key] ?? [label, UNITS[key] ?? "", `${title}'s ${optionDefault(key)}`, String(optionDefault(key))];
      return (
        <Row label={label} key={key} unit={unit}>
          <NumberBox
            value={typeof option(key) === "number" ? (option(key) as number) : null}
            label={`${label} (empty: ${empty})`}
            placeholder={shown}
            whole={whole}
            onCommit={(v) => (v === null ? props.onUnset(key) : props.onSet(key, v))}
            testid={id(key)}
          />
        </Row>
      );
    };
    const points = pointsOf(step);
    /** A point after the path's last: as far on again as its last stretch goes (24 in, if it's short). */
    const nextPoint = (): number[] => {
      const last = points[points.length - 1];
      const before = points.length > 1 ? points[points.length - 2] : ([props.from[0], props.from[1]] as const);
      const length = Math.hypot(last[0] - before[0], last[1] - before[1]);
      const [dx, dy] = length > 1 ? [(last[0] - before[0]) / length, (last[1] - before[1]) / length] : ahead(props.from[2]);
      return [Math.round((last[0] + dx * 24) * 10) / 10, Math.round((last[1] + dy * 24) * 10) / 10];
    };
    /** A point halfway between point `k` and the one before it (where the step starts, for the first). */
    const pointBetween = (k: number): number[] => {
      const before = k === 0 ? [props.from[0], props.from[1]] : points[k - 1];
      return [Math.round(((before[0] + points[k][0]) / 2) * 10) / 10, Math.round(((before[1] + points[k][1]) / 2) * 10) / 10];
    };
    const seconds = props.planned?.seconds;
    const short = !props.settles && seconds != null && step.timeout != null && step.timeout < seconds * 1000; // (one that settles has a warning)
    const after = props.settles ? ", then it settles on its target, for up to 0.75 s." : props.settles === null ? "." : ", and it's over when the plan is.";
    body = (
      <>
        {info.target === "arc" && (
          <Row label="Arc" unit="in, °">
            <NumberBox value={target[0]} label="Radius (in)" onCommit={(v) => setTarget(0, v)} testid={id("radius")} />
            <NumberBox value={target[1]} label="Turns (degrees clockwise; negative: counter-clockwise)" onCommit={(v) => setTarget(1, v)} testid={id("degrees")} />
          </Row>
        )}
        {info.target === "path" && (
          <>
            {points.map(([x, y], k) => (
              <Row key={k} label={`Point ${k + 1}`} unit="in">
                <NumberBox value={x} label={`Point ${k + 1}: x (in)`} onCommit={(v) => v !== null && props.onSet(`${step.kind}[${k}][0]`, v)} testid={id(`point-${k}-x`)} />
                <NumberBox value={y} label={`Point ${k + 1}: y (in)`} onCommit={(v) => v !== null && props.onSet(`${step.kind}[${k}][1]`, v)} testid={id(`point-${k}-y`)} />
                <button
                  type="button"
                  className="ghost small"
                  onClick={() => props.onInsert(`${step.kind}[${k}]`, pointBetween(k))}
                  title={k === 0 ? "Put a point before this one, halfway from where the step starts" : `Put a point between ${k} and ${k + 1}, halfway`}
                  aria-label={`Put a point before point ${k + 1}`}
                  data-testid={id(`point-${k}-insert`)}
                >
                  +
                </button>
                <button type="button" className="ghost small" disabled={k === 0} onClick={() => props.onMove(`${step.kind}[${k}]`, k - 1)} title="Go through this point one sooner" aria-label={`Move point ${k + 1} up`} data-testid={id(`point-${k}-up`)}>
                  ↑
                </button>
                <button type="button" className="ghost small" disabled={k === points.length - 1} onClick={() => props.onMove(`${step.kind}[${k}]`, k + 1)} title="Go through this point one later" aria-label={`Move point ${k + 1} down`} data-testid={id(`point-${k}-down`)}>
                  ↓
                </button>
                {points.length > 1 && (
                  <button type="button" className="ghost small" onClick={() => props.onTakeOut(`${step.kind}[${k}]`)} title="Take this point out" aria-label={`Take point ${k + 1} out`} data-testid={id(`point-${k}-remove`)}>
                    ×
                  </button>
                )}
              </Row>
            ))}
            <Row label="">
              <button type="button" className="small" onClick={() => props.onAdd(step.kind, nextPoint())} title="Another point at the path's end, to go through after the others (drag it on the field)" data-testid={id("add-point")}>
                Add a point
              </button>
            </Row>
          </>
        )}
        {(info.target === "point" || info.target === "pose" || info.target === "heading") && (
          <Row label={info.target === "heading" ? "Heading" : info.target === "pose" ? "Pose" : "Point"} unit={info.target === "heading" ? "°" : "in"}>
            {info.target !== "heading" && (
              <>
                <NumberBox value={target[0]} label="x (in)" onCommit={(v) => setTarget(0, v)} testid={id("x")} />
                <NumberBox value={target[1]} label="y (in)" onCommit={(v) => setTarget(1, v)} testid={id("y")} />
              </>
            )}
            {info.target !== "point" && <NumberBox value={info.target === "pose" ? target[2] : target[0]} label="θ (degrees clockwise from +y)" onCommit={(v) => setTarget(info.target === "pose" ? 2 : 0, v)} testid={id("theta")} />}
          </Row>
        )}
        {info.swing && (
          <Row label="Locked side">
            <select value={step.side ?? "left"} onChange={(e) => props.onSet("locked_side", e.target.value)} data-testid={id("side")} aria-label="Locked side">
              <option value="left">left</option>
              <option value="right">right</option>
            </select>
          </Row>
        )}
        <Row label="Timeout" unit="ms">
          <NumberBox value={step.timeout} label="Timeout (ms)" whole onCommit={(v) => v !== null && props.onSet("timeout", v)} testid={id("timeout")} />
        </Row>
        {info.options.map((key) => {
          if (key === "c2") {
            const label = "Continuous curvature (C²)";
            return (
              <Row key={key} label={label}>
                <input type="checkbox" checked={option(key) === true} aria-label={label} data-testid={id(key)}
                  onChange={(e) => e.target.checked ? props.onSet(key, true) : props.onUnset(key)} />
              </Row>
            );
          }
          if (key === "ltv")
            return (
              <Row label="Tracker" key={key}>
                <select value={tracker(step)} data-testid={id(key)} aria-label="Tracker"
                  title="What keeps the robot on its plan. LTV's gains are worked out for each plan. RAMSETE's are two numbers of your own."
                  onChange={(e) => (e.target.value === "ramsete" ? props.onSet("ltv", false) : ["ltv", "b_bar", "zeta"].forEach((k) => option(k) !== undefined && props.onUnset(k)))}>
                  <option value="ltv">LTV</option>
                  <option value="ramsete">RAMSETE</option>
                </select>
              </Row>
            );
          if ((key === "b_bar" || key === "zeta") && info.own && tracker(step) !== "ramsete") return null; // (RAMSETE's gains)
          if (key === "time_scaling" || key === "settle") {
            const label = key === "settle" ? "Settle at target" : "Slow plan when behind";
            return (
              <Row key={key} label={label}>
                <input type="checkbox" checked={option(key) !== false} aria-label={label} data-testid={id(key)}
                  onChange={(e) => e.target.checked ? props.onUnset(key) : props.onSet(key, false)} />
              </Row>
            );
          }
          if (key === "forwards")
            return (
              <Row label="Drives" key={key}>
                <select value={option(key) === false ? "back" : "ahead"} onChange={(e) => (e.target.value === "back" ? props.onSet(key, false) : props.onUnset(key))} data-testid={id(key)} aria-label="Drives">
                  <option value="ahead">forwards</option>
                  <option value="back">backwards</option>
                </select>
              </Row>
            );
          if (key === "direction")
            return (
              <Row label="Turns" key={key}>
                <select
                  value={option(key) === "cw" || option(key) === "ccw" ? String(option(key)) : SHORT_WAY /* (left out, or written as the library's own word for it) */}
                  onChange={(e) => (e.target.value === SHORT_WAY ? props.onUnset(key) : props.onSet(key, e.target.value))}
                  data-testid={id(key)}
                  aria-label="Turns"
                >
                  <option value={SHORT_WAY}>the short way (auto)</option>
                  <option value="cw">clockwise</option>
                  <option value="ccw">counter-clockwise</option>
                </select>
              </Row>
            );
          const labels: Record<string, string> = { ...LABELS, ...Object.fromEntries(Object.entries(owned).map(([k, v]) => [k, v[0]])) };
          return number(key, labels[key] ?? key, (key === "max_speed" || key === "min_speed") && !!info.wholeSpeeds);
        })}
        <Row label="Then">
          {/* (LemLib's call goes on at once unless told to wait) */}
          <select
            value={(option("async") ?? true) ? "go" : "wait"}
            onChange={(e) => (e.target.value === "go" ? props.onUnset("async") : props.onSet("async", false))}
            data-testid={id("async")}
            aria-label="Then"
          >
            <option value="go">goes on at once (async)</option>
            <option value="wait">waits until it's done</option>
          </select>
        </Row>
        {Number(step.options.end_velocity) > 0 && <p className="muted small">This motion skips settling. Follow it immediately with an arc or path in the same direction.</p>}
        {seconds != null && !props.planned?.own && (
          <p className={`small ${short ? "bad" : "muted"}`} data-testid={id("plan")}>
            Its plan takes {seconds.toFixed(2)} s
            {short ? `: more than its timeout, which stops it short (${enoughMs(seconds, false)} ms would do).` : after}
          </p>
        )}
        {props.planned?.own && (
          <p className={`small ${props.planned.result && GAVE_UP.includes(props.planned.result) ? "bad" : "muted"}`} data-testid={id("plan")}>
            {title}'s own dry run of it (an ideal drive) ends {props.planned.result ?? "it"}
            {seconds != null ? ` after ${seconds.toFixed(2)} s` : ""} at ({props.planned.pose[0].toFixed(1)}, {props.planned.pose[1].toFixed(1)}) facing {props.planned.pose[2].toFixed(0)}°.
          </p>
        )}
      </>
    );
  } else if (step.kind === "wait" || step.kind === "wait_until") {
    body = (
      <Row label={step.kind === "wait" ? "Wait" : "Until"} unit={step.kind === "wait" ? "ms" : "in (° for a turn)"}>
        <NumberBox value={step.target[0]} label={step.kind === "wait" ? "Wait (ms)" : "Until this far along"} whole={step.kind === "wait"} onCommit={(v) => v !== null && props.onSet(step.kind, v)} testid={id("value")} />
      </Row>
    );
  } else if (step.kind === "call") {
    body = <CallForm step={step} index={index} functions={props.functions} onSet={props.onSet} onUnset={props.onUnset} onReplace={props.onReplace} />;
  }
  return (
    <div className="route-form" data-testid={`step-form-${index}`}>
      {body}
      {props.issues.map((message, i) => (
        <p key={i} className="bad small">
          {message}
        </p>
      ))}
      <div className="route-form-actions">
        <button type="button" className="small" onClick={props.onDuplicate} title="A copy of it after it (Ctrl+D)" data-testid={`duplicate-step-${index}`}>
          Duplicate
        </button>
        <button type="button" className="small danger" onClick={props.onRemove} title="Take it out (Delete)" data-testid={`remove-step-${index}`}>
          Delete
        </button>
      </div>
    </div>
  );
}

/** A call's function and arguments: each left empty takes its default. */
function CallForm(props: {
  step: RouteStepData;
  index: number;
  functions: readonly RouteFunctionInfo[];
  onSet: (key: string, value: unknown) => void;
  onUnset: (key: string) => void;
  onReplace: (value: StepValue) => void;
}) {
  const { step, index } = props;
  const fn = props.functions.find((f) => f.name === step.function);
  const id = (key: string) => `step-${index}-${key}`;
  const argument = (param: RouteParamInfo) => {
    const given = step.args[param.name];
    const key = `args.${param.name}`;
    const unset = () => (param.name in step.args ? props.onUnset(key) : undefined);
    const placeholder = param.default ?? "";
    if (param.kind === "bool" || param.kind === "enum") {
      const choices = param.kind === "bool" ? ["true", "false"] : param.values;
      return (
        <select value={given === undefined ? "" : String(given)} onChange={(e) => (e.target.value === "" ? unset() : props.onSet(key, param.kind === "bool" ? e.target.value === "true" : e.target.value))} aria-label={param.name} data-testid={id(`arg-${param.name}`)}>
          <option value="">{param.default !== null ? `default (${param.default})` : "pick one…"}</option>
          {choices?.map((c) => (
            <option key={c} value={c}>
              {c}
            </option>
          ))}
        </select>
      );
    }
    return (
      <NumberBox
        value={typeof given === "number" ? given : null}
        label={`${param.name} (${param.type})${param.default !== null ? `, empty: ${param.default}` : ""}`}
        placeholder={placeholder}
        whole={param.kind === "integer"}
        onCommit={(v) => (v === null ? unset() : props.onSet(key, v))}
        testid={id(`arg-${param.name}`)}
      />
    );
  };
  return (
    <>
      <Row label="Function">
        <select
          className="wide"
          value={step.function ?? ""}
          onChange={(e) => {
            const picked = props.functions.find((f) => f.name === e.target.value);
            if (picked) props.onReplace(stepValue(newStep("call", [0, 0, 0], picked)));
          }}
          aria-label="Function"
          data-testid={id("function")}
        >
          {!fn && <option value={step.function ?? ""}>{step.function}() (not in the headers)</option>}
          {props.functions.map((f) => (
            <option key={f.name} value={f.name}>
              {f.name}()
            </option>
          ))}
        </select>
      </Row>
      {fn && (
        <>
          <p className="muted small route-declaration" title={`${fn.header}, line ${fn.line}`}>
            <code>{fn.declaration}</code>
          </p>
          {fn.params.map((param) => (
            <Row key={param.name} label={param.name}>
              {argument(param)}
            </Row>
          ))}
          <p className="muted small">
            {fn.hint
              ? `The plan follows it as ${fn.hint.motion}(${fn.hint.args.join(", ")}), as its vexsim: comment says.`
              : fn.hint_problem
                ? fn.hint_problem
                : `The plan can't tell where it goes: a // vexsim: comment above its declaration would say (drive(inches), turn_by(degrees), arc(radius, degrees), point(x, y), pose(x, y, theta) or none).`}
          </p>
        </>
      )}
    </>
  );
}

/** An FBLib routine's own settings: its name (its registration's), its start (its setPose),
 * and where it's run: the run bar's robot and field, with the drive model that robot's config
 * makes for the project's code. */
function RoutineHead(props: {
  check: RouteCheck;
  file: string;
  start: [number, number, number] | null;
  onSet: (location: string, value: unknown) => void;
  onStart: (index: number, value: number) => void; // one number of its start
}) {
  const route = props.check.route!;
  const [name, setName] = useState<string | null>(null);
  const start = route.start;
  const from = route.start_from ?? null; // a function it calls first sets its start: not its own to change
  const shown = route.start_written || from !== null;
  const setStart = (i: number, value: number | null) => value !== null && from === null && props.onStart(i, value);
  // the run's start as LemLib has a pose: theta clockwise from +y
  const run = props.start ? [props.start[0], props.start[1], (((90 - props.start[2]) % 360) + 360) % 360] : null;
  return (
    <section>
      <h3>Routine</h3>
      <Row label="Name">
        <input
          className="wide"
          aria-label="Routine name"
          title="The name its selector lists it under (its FBLIB_AUTON line), and its function's"
          value={name ?? route.name}
          onChange={(e) => setName(e.target.value)}
          onBlur={() => {
            if (name !== null && name.trim() && name !== route.name) props.onSet("name", name.trim());
            setName(null);
          }}
          onKeyDown={(e) => e.key === "Enter" && (e.target as HTMLInputElement).blur()}
          data-testid="route-name"
        />
      </Row>
      <Row label="Function">
        <span className="small design-path" data-testid="routine-function">
          <code>{route.routine}()</code> in {props.file}
        </span>
      </Row>
      <Row label="Start" unit="in, °">
        <NumberBox value={shown ? start[0] : null} placeholder={shown ? undefined : String(run?.[0] ?? 0)} label="Start x (in)" onCommit={(v) => setStart(0, v)} testid="route-start-x" readOnly={from !== null} />
        <NumberBox value={shown ? start[1] : null} placeholder={shown ? undefined : String(run?.[1] ?? 0)} label="Start y (in)" onCommit={(v) => setStart(1, v)} testid="route-start-y" readOnly={from !== null} />
        <NumberBox value={shown ? start[2] : null} placeholder={shown ? undefined : String(run?.[2] ?? 0)} label="Start θ (degrees clockwise from +y)" onCommit={(v) => setStart(2, v)} testid="route-start-theta" readOnly={from !== null} />
      </Row>
      {from !== null && (
        <p className="muted small" data-testid="routine-start-from">
          Set by <code>{from}()</code>, which it calls first: change it there. A setPose of its own here would be overridden when that runs.
        </p>
      )}
      {!shown && (
        <p className="muted small" data-testid="routine-no-start">
          No setPose of numbers starts it: it's drawn from where the run bar puts the robot, and FBLib's plan follows its own code. A number here writes a setPose first in it.
          {run && (
            <button type="button" className="small ghost" onClick={() => props.onSet("start", run)} data-testid="routine-start-here">
              Start it where the run does
            </button>
          )}
        </p>
      )}
      <Row label="Run with">
        <span className="small muted design-path" title="A routine names no robot or field of its own: the run bar's are drawn and simulated">
          {`${props.check.robot_path ?? "no robot (pick one in the run bar)"} on ${props.check.field_path ?? "an empty field"}`}
        </span>
      </Row>
      {props.check.drive_cpp && (
        <details className="route-drive" data-testid="routine-drive">
          <summary className="small">Drive model for FBLib's planned motions: vexsim's, from the robot</summary>
          <p className="muted small">How hard the robot may go round a bend, which each motion that curves slows down for, and how its drive answers voltage, which movePlanned and the motions like it plan with. They go in the project's ChassisConfig after any stallTimeoutMs, in place of its own:</p>
          <Snippet text={props.check.drive_cpp} testid="routine-drive-cpp" copyTestid="copy-routine-drive" />
          <p className="muted small">vexsim works them out from the robot's config: the bend limit from its wheels' sideways grip (or its own max_lateral_accel), the rest by driving it. A log of the real robot gives its own, on the Calibrate page.</p>
        </details>
      )}
    </section>
  );
}

/** A routine's pauses that have a value: how its form shows it. */
const ROUTINE_PAUSES: Record<string, { label: string; unit: string; box: string }> = {
  wait: { label: "Wait", unit: "ms", box: "Wait (ms)" },
  wait_until: { label: "Until", unit: "in", box: "Distance (in)" },
  wait_until_turned: { label: "Until turned", unit: "°", box: "Turned (degrees, either way)" },
};

/** A routine's step, opened: each value it's written with in a box of its kind (FBLib's
 * motions' from its headers, with their comments as help), what's code as text, and its
 * statement's C++. An empty box takes the value out (its default). */
function RoutineStepForm(props: {
  step: RouteStepData;
  index: number;
  api: FblibApiInfo | null;
  functions: readonly RouteFunctionInfo[];
  issues: string[];
  onSet: (key: string, value: unknown) => void;
  onTakeOut: (key: string) => void;
  onMove: (key: string, to: number) => void; // a path's point, to another place in it
  onDuplicate: () => void;
  onRemove: () => void;
}) {
  const { step } = props;
  const motion = motionOf(props.api, step.kind);
  const [text, setText] = useState<string | null>(null);
  const code = step.code ?? {};
  const typed = (value: string): unknown => {
    const number = Number(value.trim());
    return value.trim() !== "" && Number.isFinite(number) ? number : value.trim();
  };
  const codeBox = (key: string, label: string) => (
    <CodeBox key={key} value={code[key]} label={`${label} (code)`} onCommit={(v) => (v === null ? props.onTakeOut(key) : props.onSet(key, typed(v)))} testid={`step-code-${key}`} />
  );
  /** ...and a target's, or one of its numbers (`at` in the step's code), which can't be taken out. */
  const targetBox = (key: string, label: string, at: string) => (
    <CodeBox key={key} value={code[at]} label={`${label} (code)`} onCommit={(v) => v !== null && props.onSet(key, at === "target" ? v : typed(v))} testid={`step-code-${at}`} />
  );
  const fn = step.kind === "call" ? (props.functions.find((f) => f.name === step.function) ?? props.functions.find((f) => step.function?.endsWith(`::${f.name}`) || f.name.endsWith(`::${step.function}`))) : undefined;
  const pause = ROUTINE_PAUSES[step.kind];
  /** A path's point's (or a pose's) buttons: one place sooner, one later. */
  const places = (what: "point" | "pose", p: number, count: number) =>
    count > 1 && (
      <span className="design-pair">
        <button type="button" className="ghost small" disabled={p === 0} onClick={() => props.onMove(`${step.kind}[${p}]`, p - 1)} title={`Go through this ${what} one sooner`} aria-label={`Move ${what} ${p + 1} up`} data-testid={`step-${what}-${p}-up`}>
          ↑
        </button>
        <button type="button" className="ghost small" disabled={p === count - 1} onClick={() => props.onMove(`${step.kind}[${p}]`, p + 1)} title={`Go through this ${what} one later`} aria-label={`Move ${what} ${p + 1} down`} data-testid={`step-${what}-${p}-down`}>
          ↓
        </button>
      </span>
    );
  const targets = motion ? motion.params.filter((p) => (p.kind === "number" || p.kind === "integer") && motion.params.indexOf(p) < motion.params.findIndex((q) => q.name === "timeout")) : [];
  return (
    <div className="design-item-body route-step-form" data-testid={`step-form-${props.index}`}>
      {props.issues.map((issue, k) => (
        <p key={k} className="bad small">
          {issue}
        </p>
      ))}
      {motion && (motion.shape === "path" || motion.shape === "poses") && "target" in code && (
        <Row label={motion.shape === "path" ? "Points" : "Poses"} unit={motion.shape === "path" ? "in" : "in, in, rad"}>
          {targetBox(step.kind, motion.shape === "path" ? "Points" : "Poses", "target")}
        </Row>
      )}
      {/* each number on its own, so one changed just after the other doesn't put the other back */}
      {motion?.shape === "path" &&
        !("target" in code) &&
        pointsOf(step).map((point, p, all) => (
          <Row key={p} label={`Point ${p + 1}`} unit="in">
            {point.map((value, k) => (
              <NumberBox key={k} value={value} label={`Point ${p + 1} ${"xy"[k]} (in)`} onCommit={(v) => v !== null && props.onSet(`${step.kind}[${p}][${k}]`, v)} testid={`step-point-${p}-${"xy"[k]}`} />
            ))}
            {places("point", p, all.length)}
          </Row>
        ))}
      {motion?.shape === "poses" &&
        !("target" in code) &&
        posesOf(step).map((pose, p, all) => (
          <Row key={p} label={`Pose ${p + 1}`} unit="in, rad">
            {pose.map((value, k) => (
              <NumberBox
                key={k}
                value={value}
                label={k < 2 ? `Pose ${p + 1} ${"xy"[k]} (in)` : `Pose ${p + 1} θ: the way it drives there, in radians counter-clockwise from +x (here ${Math.round(travelHeading(value)) % 360}° as a heading)`}
                onCommit={(v) => v !== null && props.onSet(`${step.kind}[${p}][${k}]`, v)}
                testid={`step-pose-${p}-${["x", "y", "theta"][k]}`}
              />
            ))}
            {places("pose", p, all.length)}
          </Row>
        ))}
      {motion && motion.shape !== "path" && targets.length > 0 && (
        <Row label="Target" unit={targets.map((p) => p.name).join(", ")}>
          {targets.map((p, k) =>
            `target[${k}]` in code ? (
              targetBox(`${step.kind}[${k}]`, p.name, `target[${k}]`)
            ) : (
              <NumberBox key={p.name} value={step.target[k]} label={`${p.name} (${p.type})`} onCommit={(v) => v !== null && props.onSet(`${step.kind}[${k}]`, v)} testid={`step-target-${k}`} />
            ),
          )}
        </Row>
      )}
      {motion?.kind === "swing" && (
        <Row label="Side">
          <select value={step.side ?? "left"} onChange={(e) => props.onSet("side", e.target.value)} aria-label="Swing side (the side that stays)" data-testid="step-side">
            <option value="left">left (stays)</option>
            <option value="right">right (stays)</option>
          </select>
        </Row>
      )}
      {motion && (
        <Row label="Timeout" unit="ms">
          {"timeout" in code ? codeBox("timeout", "Timeout") : <NumberBox value={step.timeout} placeholder="0 (none)" label="Timeout (ms)" onCommit={(v) => (v === null ? props.onTakeOut("timeout") : props.onSet("timeout", v))} testid="step-timeout" />}
        </Row>
      )}
      {motion?.fields
        .filter((f) => !f.hidden)
        .map((f) => {
          const value = step.options[f.key];
          const help = `${f.struct}::${f.name} (${f.type}, ${f.default_text || "no default"})${f.help ? `: ${f.help}` : ""}`;
          if (f.key in code) return <Row key={f.key} label={f.name}>{codeBox(f.key, f.name)}</Row>;
          if (f.kind === "bool" || f.kind === "enum") {
            const values = f.kind === "bool" ? ["true", "false"] : (props.api?.enums[f.enum ?? ""] ?? []);
            const shown = value === undefined ? "" : String(value);
            return (
              <Row key={f.key} label={f.name}>
                <select
                  value={shown}
                  title={help}
                  aria-label={f.name}
                  onChange={(e) => (e.target.value === "" ? props.onTakeOut(f.key) : props.onSet(f.key, f.kind === "bool" ? e.target.value === "true" : e.target.value))}
                  data-testid={`step-option-${f.key}`}
                >
                  <option value="">default ({String(f.default ?? f.default_text)})</option>
                  {values.map((v) => (
                    <option key={v} value={v}>
                      {v}
                    </option>
                  ))}
                </select>
              </Row>
            );
          }
          return (
            <Row key={f.key} label={f.name}>
              <span title={help} className="design-pair">
                <NumberBox value={typeof value === "number" ? value : null} placeholder={f.default_text.endsWith("quiet_NaN()") ? "—" : f.default_text || "—"} label={help} whole={f.kind === "integer"} onCommit={(v) => (v === null ? props.onTakeOut(f.key) : props.onSet(f.key, v))} testid={`step-option-${f.key}`} />
              </span>
            </Row>
          );
        })}
      {motion && (
        <Row label="Then">
          <label className="small" title="async: the call goes on at once, while the motion runs (a later wait_until or waitUntilSettled waits for it)">
            <input type="checkbox" checked={step.options.async === true} onChange={(e) => props.onSet("async", e.target.checked)} data-testid="step-async" /> go on at once (async)
          </label>
        </Row>
      )}
      {pause && (
        <Row label={pause.label} unit={pause.unit}>
          {"target[0]" in code ? targetBox(step.kind, "Value", "target[0]") : <NumberBox value={step.target[0]} label={pause.box} onCommit={(v) => v !== null && props.onSet(step.kind, v)} testid="step-wait" />}
        </Row>
      )}
      {step.kind === "call" &&
        (fn?.params ?? []).map((p) => {
          const key = `args.${p.name}`;
          if (key in code) return <Row key={key} label={p.name}>{codeBox(key, p.name)}</Row>;
          const value = step.args[p.name];
          if (p.kind === "bool" || p.kind === "enum") {
            const values = p.kind === "bool" ? ["true", "false"] : (p.values ?? []);
            return (
              <Row key={key} label={p.name}>
                <select value={value === undefined ? "" : String(value)} aria-label={p.name} title={`${p.type} ${p.name}${p.default ? ` = ${p.default}` : ""}`} onChange={(e) => (e.target.value === "" ? props.onTakeOut(key) : props.onSet(key, p.kind === "bool" ? e.target.value === "true" : e.target.value))} data-testid={`step-arg-${p.name}`}>
                  <option value="">{p.default ? `default (${p.default})` : "—"}</option>
                  {values.map((v) => (
                    <option key={v} value={v}>
                      {v}
                    </option>
                  ))}
                </select>
              </Row>
            );
          }
          if (p.kind === "code") return <Row key={key} label={p.name}><CodeBox value={value === undefined ? undefined : String(value)} label={`${p.name} (${p.type})`} onCommit={(v) => (v === null ? props.onTakeOut(key) : props.onSet(key, v))} testid={`step-arg-${p.name}`} /></Row>;
          return (
            <Row key={key} label={p.name} unit={p.type}>
              <NumberBox value={typeof value === "number" ? value : null} placeholder={p.default ?? ""} label={`${p.name} (${p.type})`} whole={p.kind === "integer"} onCommit={(v) => (v === null ? props.onTakeOut(key) : props.onSet(key, v))} testid={`step-arg-${p.name}`} />
            </Row>
          );
        })}
      <Row label="C++">
        <textarea
          className="wide code"
          rows={Math.min(8, Math.max(1, (text ?? step.text ?? "").split("\n").length))}
          aria-label="The statement's C++"
          spellCheck={false}
          value={text ?? step.text ?? ""}
          onChange={(e) => setText(e.target.value)}
          onBlur={() => {
            if (text !== null && text.trim() && text !== step.text) props.onSet("code", text);
            setText(null);
          }}
          data-testid="step-text"
        />
      </Row>
      <div className="design-actions">
        <button type="button" className="small" onClick={props.onDuplicate} data-testid="step-duplicate">
          Duplicate
        </button>
        <button type="button" className="small danger" onClick={props.onRemove} data-testid="step-remove">
          Remove
        </button>
      </div>
    </div>
  );
}

/** A box for a value written as code (an expression): changed as text, written as it is. */
function CodeBox(props: { value: string | undefined; label: string; onCommit: (value: string | null) => void; testid?: string }) {
  const [draft, setDraft] = useState<string | null>(null);
  const commit = () => {
    if (draft === null) return;
    const typed = draft.trim();
    setDraft(null);
    if (typed !== (props.value ?? "")) props.onCommit(typed === "" ? null : typed);
  };
  return (
    <input
      className="code"
      aria-label={props.label}
      title={props.label}
      value={draft ?? props.value ?? ""}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") commit();
        if (e.key === "Escape") setDraft(null);
      }}
      data-testid={props.testid}
    />
  );
}
