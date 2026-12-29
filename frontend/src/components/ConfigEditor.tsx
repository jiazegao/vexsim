import { useCallback, useEffect, useRef, useState } from "react";
import { api } from "../api";
import { fieldParts, partAtLine, robotParts, spanRange, textChange, unreadable } from "../configdoc";
import { copiedPart, copyOf, copyPart, DRIVE_PRESETS, pasteEdits, shapeOf } from "../design";
import type { Arranged } from "../fielddesign";
import { copiedElement, copyElement, elementLabel, moveElementEdits, pasteElementEdits, removeEdits } from "../fielddesign";
import type { ConfigCheck, ConfigEdit, ConfigFile, ConfigPatched, FieldConfig, PlacedIssue, RobotConfig, ScenarioChoices, SessionApplyRequest, TextSpan, WorkspaceInfo } from "../protocol";
import type { Written } from "../scenariodesign";
import type { DesignTools, Tool } from "./ConfigDiagram";
import { ConfigDiagram } from "./ConfigDiagram";
import { DesignPanel } from "./DesignPanel";
import { FieldDesignPanel } from "./FieldDesignPanel";
import { ScenarioPanel } from "./ScenarioPanel";
import { ScrollPre } from "./ScrollPre";
import type { YamlEditorHandle } from "./YamlEditor";
import { YamlEditor } from "./YamlEditor";

const CHECK_DELAY_MS = 250; // after the last keystroke

interface Checked {
  text: string; // the text this is the check of
  result: ConfigCheck;
}

interface Drawn {
  robot: RobotConfig | null;
  field: FieldConfig | null;
}

/** A scenario as its forms show it: as its YAML last read, and what they offer (with what a
 * key left out is). */
interface Shown {
  written: Written | null;
  choices: ScenarioChoices | null;
}

/** A robot or field config: its YAML beside a diagram drawn from it. Typing is checked as it
 * goes, with the issues at their lines; dragging on the diagram rewrites just the numbers
 * it changes; nothing is written to the file until Save (Ctrl+S). A robot and a field have a
 * Design view too: forms (and a robot's drawing tools) in place of the text, whose changes are
 * written into it. A benchmark scenario is its YAML, checked as `vexsim bench` loads it, with a
 * Design view of forms beside its text. */
/** What a page asks an open config's editor to write in: a fit's values under overrides, or a
 * calibration session's changes (`fit`: its report's, its hardware tests', or the field's size its
 * taped survey measured), each a new request (by id). */
export type ConfigRequest = { id: number; overrides: Record<string, number> } | { id: number; session: string; fit?: SessionApplyRequest["fit"] };

export function ConfigEditor(props: {
  path: string;
  active: boolean;
  closing: boolean; // its tab is being closed with unsaved changes: ask first
  onClose: () => void;
  onKeepOpen: () => void;
  onDirty: (path: string, dirty: boolean) => void;
  onSaved: (path: string) => void;
  request?: ConfigRequest | null; // fitted values to add, or a calibration session's changes
  design?: boolean; // open in the Design view (a robot just made)
  workspace?: WorkspaceInfo | null; // its robots, fields and projects: what a scenario's forms offer
}) {
  const { path } = props;
  const [file, setFile] = useState<ConfigFile | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [text, setText] = useState("");
  const [saved, setSaved] = useState<{ text: string; version: string } | null>(null);
  const [checked, setChecked] = useState<Checked | null>(null);
  const [drawn, setDrawn] = useState<Drawn>({ robot: null, field: null });
  const [shown, setShown] = useState<Shown>({ written: null, choices: null });
  const [selected, setSelected] = useState<string | null>(null);
  const [notice, setNotice] = useState<{ bad: boolean; text: string } | null>(null);
  const [conflict, setConflict] = useState(false);
  const [saving, setSaving] = useState(false);
  const [view, setView] = useState<"design" | "yaml">(props.design ? "design" : "yaml");
  const [tool, setTool] = useState<Tool>("select");
  const [step, setStep] = useState(0.25);
  const [mirror, setMirror] = useState(false);
  const [shapePart, setShapePart] = useState<number | null>(null);
  const editor = useRef<YamlEditorHandle>(null);
  const textRef = useRef(text);
  textRef.current = text;
  const queue = useRef<Promise<unknown>>(Promise.resolve()); // changes, one after another
  const robotNow = useRef<RobotConfig | null>(null); // the latest robot read, for queued changes
  // the latest check: for what's picked after a change, and a queued change's strict check
  const latest = useRef<Checked | null>(null);
  const quiet = useRef(false); // the text's cursor is being moved by the app: it picks nothing
  const picked = useRef<string | null>(null); // what's selected, as a queued change finds it
  picked.current = selected;

  const take = useCallback((forText: string, result: ConfigCheck) => {
    latest.current = { text: forText, result };
    setChecked({ text: forText, result });
    if (result.robot || result.field) setDrawn({ robot: result.robot ?? null, field: result.field ?? null });
    if (result.robot) robotNow.current = result.robot;
    if (result.written) setShown({ written: result.written, choices: result.choices ?? null });
  }, []);

  const load = useCallback(async () => {
    try {
      const opened = await api.config(path);
      setFile(opened);
      setSaved({ text: opened.text, version: opened.version });
      setText(opened.text);
      take(opened.text, opened.check);
      setLoadError(null);
      return opened;
    } catch (error) {
      setLoadError((error as Error).message);
      return null;
    }
  }, [path, take]);
  useEffect(() => {
    load();
  }, [load]);

  // checked as it's typed (a scenario's robot and field looked for from its folder)
  useEffect(() => {
    if (!file || checked?.text === text) return;
    let current = true;
    const timer = setTimeout(() => {
      api
        .checkConfig(file.kind, text, file.path)
        .then((result) => current && textRef.current === text && take(text, result))
        .catch(() => {});
    }, CHECK_DELAY_MS);
    return () => {
      current = false;
      clearTimeout(timer);
    };
  }, [file, text, checked, take]);

  // a calibration's fitted values, added under overrides, or a session's changes written in
  // (undoable), for you to look over
  const handled = useRef(0);
  const { request } = props;
  useEffect(() => {
    if (!file || !request || handled.current >= request.id || !editor.current) return;
    handled.current = request.id;
    (async () => {
      try {
        const before = textRef.current;
        const patched = "session" in request ? await api.applySession(request.session, before, request.fit) : await api.setOverrides(before, request.overrides);
        editor.current?.replace(patched.text);
        setText(patched.text);
        take(patched.text, patched.check);
        const change = textChange(before, patched.text);
        if (change) editor.current?.select(change.from, change.from + change.insert.length); // in view
        if ("session" in request) {
          const count = "changes" in patched ? patched.changes : 0;
          const what = { session: `what ${request.session} found`, hardware: `what ${request.session}'s hardware tests found`, field_size: `the size ${request.session}'s taped survey measured` }[request.fit ?? "session"];
          setNotice({ bad: false, text: `Wrote ${what} in (${count} change${count === 1 ? "" : "s"}): look ${count === 1 ? "it" : "them"} over, then save (Ctrl+Z takes ${count === 1 ? "it" : "them"} out).` });
        } else {
          const count = Object.keys(request.overrides).length;
          setNotice({ bad: false, text: `Added ${count} fitted value${count === 1 ? "" : "s"} under overrides: look them over, then save (Ctrl+Z takes them out).` });
        }
      } catch (error) {
        setNotice({ bad: true, text: `Couldn't write the ${"session" in request ? "session's changes" : "fitted values"} in: ${(error as Error).message}` });
      }
    })();
  }, [file, request, take]);

  const dirty = saved !== null && text !== saved.text;
  const { onDirty } = props;
  useEffect(() => onDirty(path, dirty), [onDirty, dirty, path]);

  const result = checked?.result ?? null;
  const issues: PlacedIssue[] = result?.issues ?? [];
  const current = checked?.text === text;
  const stale = !current || !(result?.robot || result?.field);

  const showPlace = (place: string, focus = false) => {
    const span = result?.places?.[place];
    if (!span || !current) return;
    const { from, to } = spanRange(text, span);
    editor.current?.select(from, to);
    if (focus) editor.current?.focus();
  };
  /** An element picked in a field's Design view: picked on the diagram too, and its text
   * selected (in the YAML view, hidden), as a click on the diagram does, so an Undo, which puts
   * the cursor back where it was, keeps it picked. Made after a change too: by the latest check. */
  const pickElement = (path: string | null) => {
    picked.current = path;
    setSelected(path);
    const now = latest.current;
    const span = path && now?.text === textRef.current ? now.result.places?.[path] : undefined;
    if (!span) return;
    const { from, to } = spanRange(textRef.current, span);
    quiet.current = true;
    try {
      editor.current?.select(from, to);
    } finally {
      quiet.current = false;
    }
  };

  /** A change the server writes into the text: made after the ones before it, on the text
   * they left. `strict` (the Design view): one that would leave a robot's or a field's YAML
   * unreadable isn't made, nor one that would leave a scenario that loads not loading. Rejects,
   * having said why, if it can't be made. */
  const change = (write: (base: string) => Promise<ConfigPatched>, strict: boolean, done: string | null | (() => string) = null): Promise<void> => {
    const made = queue.current.then(async () => {
      if (!file) throw new Error("not loaded");
      try {
        const base = textRef.current;
        const patched = await write(base);
        if (textRef.current !== base) throw new Error("The text changed while that was being written: make the change again.");
        const refused = strict ? unreadable(file.kind, patched.check) : null;
        if (refused) throw new Error(refused);
        const loaded = latest.current?.text === base && !!latest.current.result.scenario;
        if (strict && file.kind === "scenario" && loaded && !patched.check.scenario) {
          const why = patched.check.issues.find((i) => i.severity === "error");
          const because = why ? ` (${why.location ? `${why.location}: ` : ""}${why.message})` : "";
          throw new Error(`That would leave a scenario vexsim bench can't load${because}, so it wasn't made.`);
        }
        textRef.current = patched.text;
        // what's picked stays picked: the line the cursor is left on (where it was before the
        // change, or a line the change moved) isn't a pick
        quiet.current = true;
        try {
          editor.current?.replace(patched.text);
        } finally {
          quiet.current = false;
        }
        setText(patched.text);
        take(patched.text, patched.check);
        const said = typeof done === "function" ? done() : done;
        setNotice(said ? { bad: false, text: said } : null);
      } catch (error) {
        setNotice({ bad: true, text: (error as Error).message });
        throw error;
      }
    });
    queue.current = made.catch(() => {});
    return made;
  };
  // taking a list's item away names its place (elements[2]) in the text the forms were read
  // from: one made before the change ahead of it is written (a second click on x at once) would
  // take away whatever has moved into that place, so it isn't made
  const asSeen = (base: string, seen: string | null) => {
    if (seen !== null && base !== seen) throw new Error("That was to take something away from the config as it was before the last change, so nothing was taken away: do it again if you still mean to.");
  };
  const edit = (edits: ConfigEdit[], strict = false, done: string | null = null) => {
    const seen = edits.some((e) => e.op === "remove" && /\[\d+\]$/.test(e.location)) ? (latest.current?.text ?? null) : null;
    return change(
      (base) => {
        asSeen(base, seen);
        return api.patchConfig(file!.kind, base, edits, file!.path);
      },
      strict,
      done,
    );
  };
  const putDrive = (preset: string) => {
    const label = DRIVE_PRESETS.find(([id]) => id === preset)?.[1] ?? preset;
    const done = `It has a ${label} now: new wheels and motor groups, on free ports (Undo takes them back).`;
    change((base) => api.drivePreset(base, preset), true, done).catch(() => {});
  };

  const save = async (version: string | null = saved?.version ?? null): Promise<boolean> => {
    setSaving(true);
    const writing = textRef.current;
    try {
      const outcome = await api.saveConfig(path, writing, version);
      if ("conflict" in outcome) {
        setConflict(true);
        return false;
      }
      setSaved({ text: writing, version: outcome.version });
      setConflict(false);
      const errors = (checked?.text === writing ? checked.result.issues : []).filter((i) => i.severity === "error").length;
      setNotice(
        errors
          ? { bad: true, text: `Saved, with ${errors} error${errors > 1 ? "s" : ""}: runs with it won't start until they're fixed.` }
          : { bad: false, text: "Saved." },
      );
      props.onSaved(path);
      return true;
    } catch (error) {
      setNotice({ bad: true, text: `Couldn't save: ${(error as Error).message}` });
      return false;
    } finally {
      setSaving(false);
    }
  };

  const reloadFromDisk = async () => {
    const opened = await api.config(path).catch((error: Error) => {
      setNotice({ bad: true, text: error.message });
      return null;
    });
    if (!opened) return;
    editor.current?.replace(opened.text);
    setText(opened.text);
    setSaved({ text: opened.text, version: opened.version });
    take(opened.text, opened.check);
    setConflict(false);
    setNotice({ bad: false, text: "Loaded the file as it is on disk (Ctrl+Z brings yours back)." });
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
      event.preventDefault(); // not the browser's "save page"
      saveRef.current();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [props.active]);

  const revert = () => {
    if (!saved) return;
    editor.current?.replace(saved.text);
    setNotice(null);
  };

  const errors = issues.filter((i) => i.severity === "error").length;
  const warnings = issues.length - errors;
  const kindName = file?.kind === "scenario" ? "benchmark scenario" : file?.kind === "field" ? "field config" : "robot config";
  const scenario = file?.kind === "scenario"; // nothing to draw: its text takes the room, or shares it with its forms
  const scenarioDesign = scenario && view === "design";
  const textOnly = scenario && !scenarioDesign;

  // the Design view of a robot or a field (a scenario's is beside its text: scenarioDesign); a
  // robot's drawing tools and which part of its shape is selected
  const designView = view === "design" && !scenario;
  const shapeCount = drawn.robot ? shapeOf(drawn.robot.body).length : 0;
  useEffect(() => {
    if (shapePart !== null && shapePart >= shapeCount) setShapePart(null);
  }, [shapePart, shapeCount]);
  const design: DesignTools | null =
    designView && file?.kind === "robot"
      ? {
          tool,
          step,
          mirror,
          part: shapePart,
          onPart: (index) => {
            setShapePart(index);
            if (index !== null) setSelected(null);
          },
          onTool: setTool,
          onStep: setStep,
          onMirror: setMirror,
        }
      : null;
  // Ctrl+C and Ctrl+V on a robot's diagram: the selected part copied, and copies of it pasted
  // (into this robot or another one open beside it), each one selected as it lands
  const copySelected = () => {
    if (!drawn.robot) return;
    const copy = copyOf(drawn.robot, designView ? shapePart : null, selected);
    if (copy === null) {
      setNotice({ bad: false, text: "Select something to copy first: a wheel, a sensor or, in the Design view, a part of the shape." });
    } else if (typeof copy === "string") {
      setNotice({ bad: true, text: copy });
    } else {
      copyPart(copy);
      setNotice({ bad: false, text: `Copied ${copy.label}: Ctrl+V pastes a copy, into this robot or another.` });
    }
  };
  const pasteCopied = () => {
    const copy = copiedPart();
    if (!copy) return setNotice({ bad: false, text: "Nothing's copied yet: select a part of a robot and press Ctrl+C." });
    if (!drawn.robot || stale) return setNotice({ bad: true, text: "The YAML doesn't read just now: fix it before pasting." });
    // worked out in its turn, from the robot the pastes before it left (names, ports, places)
    let pasted: ReturnType<typeof pasteEdits> | null = null;
    const write = (base: string) => {
      pasted = pasteEdits(robotNow.current ?? drawn.robot!, copy);
      copy.pastes += 1;
      return api.patchConfig("robot", base, pasted.edits);
    };
    change(write, designView, () => `Pasted ${pasted!.label}.`)
      .then(() => {
        setShapePart(pasted!.part);
        setSelected(pasted!.path);
      })
      .catch(() => {});
  };

  /** A change to which elements a field has, or their order, worked out in its turn: from the
   * field and the element picked as the changes before it left them (so two presses of a key move
   * an element two places). `make` gives null where there's nothing to change. The element it's
   * about is picked after it. */
  const arrange = (make: (field: FieldConfig, picked: number | null) => Arranged | null): Promise<void> => {
    let made: Arranged | null = null;
    const write = async (base: string): Promise<ConfigPatched> => {
      let now = latest.current;
      if (now?.text !== base) {
        now = { text: base, result: await api.checkConfig("field", base, file!.path) };
        take(base, now.result);
      }
      const field = now.result.field;
      if (!field) throw new Error("The YAML doesn't read just now: fix it before changing its elements.");
      const at = Number(/^elements\[(\d+)\]$/.exec(picked.current ?? "")?.[1] ?? -1);
      made = make(field, at >= 0 && at < (field.elements ?? []).length ? at : null);
      if (!made) return { text: base, check: now.result };
      return api.patchConfig("field", base, made.edits, file!.path);
    };
    const over = () => {
      if (made) pickElement(made.select === null ? null : `elements[${made.select}]`);
      return made?.done ?? "";
    };
    return change(write, designView, over).catch(() => {});
  };
  const say = async (text: string) => setNotice({ bad: false, text });
  const pickFirst = "Select an element first: click it on the field or in the list.";
  const elements = {
    copy: () => {
      const at = Number(/^elements\[(\d+)\]$/.exec(selected ?? "")?.[1] ?? -1);
      const element = drawn.field?.elements?.[at];
      if (!drawn.field || !element) return void say(pickFirst);
      copyElement({ element, label: elementLabel(drawn.field, at) });
      say(`Copied ${elementLabel(drawn.field, at)}: Ctrl+V pastes a copy, into this field or another.`);
    },
    paste: () => {
      const copy = copiedElement();
      if (!copy) return say("Nothing's copied yet: select an element and press Ctrl+C.");
      return arrange((field, at) => pasteElementEdits(field, copy.element, at, (label) => `Pasted a copy of ${copy.label}: ${label}.`));
    },
    duplicate: () => {
      if (!selected) return say(pickFirst);
      return arrange((field, at) => (at === null ? null : pasteElementEdits(field, field.elements![at], at, (label) => `${label} is a copy of ${elementLabel(field, at)}.`)));
    },
    /** One place up the list (-1) or down it (1). */
    move: (by: number) => {
      if (!selected) return say(pickFirst);
      return arrange((field, at) => (at === null ? null : moveElementEdits(field, at, at + by)));
    },
    /** Element `from` dragged to where `to` is, in the list as it's shown. */
    moveTo: (from: number, to: number) => {
      const seen = latest.current?.text ?? null;
      return arrange((field) => (latest.current?.text === seen ? moveElementEdits(field, from, to) : null));
    },
    remove: (index: number) => {
      const seen = latest.current?.text ?? null;
      return arrange((field) => {
        asSeen(latest.current!.text, seen);
        return removeEdits(field, index);
      });
    },
  };

  /** Where something is written, shown in the text (the YAML view, if it's not on show). */
  const showText = (span: TextSpan) => {
    const select = () => {
      const { from, to } = spanRange(textRef.current, span);
      editor.current?.select(from, to);
      editor.current?.focus();
    };
    if (!designView) return select(); // (a scenario's text is beside its forms)
    setView("yaml");
    requestAnimationFrame(select);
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
      </section>
    );
  }
  return (
    <section className="config-editor" hidden={!props.active} aria-label={`Editing ${path}`} data-testid="config-editor" data-path={path}>
      <div className="editor-bar">
        <h1 className="editor-path" title={path}>
          {path}
        </h1>
        <span className="muted small">{file ? kindName : "opening…"}</span>
        {file && (
          <span className="view-switch" role="group" aria-label="Show">
            <button
              type="button"
              className={`small${designView || scenarioDesign ? " on" : ""}`}
              aria-pressed={designView || scenarioDesign}
              onClick={() => setView("design")}
              title={
                scenario
                  ? "Forms beside the text: what you change is written into the YAML"
                  : file.kind === "robot"
                    ? "Forms and drawing tools: what you change is written into the YAML"
                    : "Forms beside the field: what you change is written into the YAML"
              }
              data-testid="view-design"
            >
              Design
            </button>
            <button type="button" className={`small${designView || scenarioDesign ? "" : " on"}`} aria-pressed={!(designView || scenarioDesign)} onClick={() => setView("yaml")} title="The config's text" data-testid="view-yaml">
              YAML
            </button>
          </span>
        )}
        <span className="spacer" />
        <span className={`editor-state small${errors ? " bad" : ""}`} data-testid="config-state">
          {!current ? "checking…" : errors || warnings ? `${errors} error${errors === 1 ? "" : "s"}, ${warnings} warning${warnings === 1 ? "" : "s"}` : "no problems"}
          {dirty ? " · unsaved changes" : ""}
        </span>
        {(designView || scenarioDesign) && (
          <>
            <button type="button" onClick={() => editor.current?.undo()} title={scenario ? "Undo the last change (Ctrl+Z in the text)" : "Undo the last change (Ctrl+Z on the diagram)"} data-testid="undo">
              Undo
            </button>
            <button type="button" onClick={() => editor.current?.redo()} title={scenario ? "Redo it (Ctrl+Shift+Z in the text)" : "Redo it (Ctrl+Shift+Z on the diagram)"} data-testid="redo">
              Redo
            </button>
          </>
        )}
        <button type="button" onClick={revert} disabled={!dirty || saving} title="Back to the file as it was saved (Ctrl+Z undoes this too)">
          Revert
        </button>
        <button type="button" className="primary" onClick={() => save()} disabled={!dirty || saving} data-testid="save-config" title="Write it to the file (Ctrl+S)">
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
      {notice && (
        <div className={`editor-notice small${notice.bad ? " bad" : ""}`} role="status" data-testid="config-notice">
          {notice.text}
        </div>
      )}
      {(designView || scenarioDesign) && <h2 className="visually-hidden">Design</h2>}
      <div className={`editor-split${designView ? " designing" : ""}${textOnly ? " text-only" : ""}${scenarioDesign ? " scenario-design" : ""}`}>
        {scenarioDesign &&
          (shown.written ? (
            <ScenarioPanel
              path={path}
              written={shown.written}
              choices={shown.choices}
              stale={!current || !result?.written}
              issues={result?.written ? issues : []}
              workspace={props.workspace ?? null}
              onEdits={(edits, done) => edit(edits, true, done)}
              onProblem={(message) => setNotice({ bad: true, text: message })}
              onUndo={() => editor.current?.undo()}
              onRedo={() => editor.current?.redo()}
            />
          ) : (
            <div className="design-panel">
              <p className="muted small">{file ? "This scenario's YAML doesn't read, so there's nothing to show here yet: fix it in the text." : "Opening…"}</p>
            </div>
          ))}
        <div className="editor-text" hidden={designView}>
          {file && (
            <YamlEditor
              ref={editor}
              initial={file.text}
              issues={checked ? { text: checked.text, issues: checked.result.issues } : null}
              onChange={(changed) => {
                textRef.current = changed; // (before onCursor, which is told by it that the check is behind)
                setText(changed);
              }}
              onCursor={(line) => {
                if (quiet.current) return;
                // a line is a part of the text as last checked: not of a text since changed (an
                // Undo puts the cursor back on a line whose part may since have moved)
                const now = latest.current;
                if (!now || now.text !== textRef.current) return;
                const found = now.result.robot ? robotParts(now.result.robot) : now.result.field ? fieldParts(now.result.field) : [];
                const part = partAtLine(found, now.result.places ?? {}, line);
                if (part) setSelected(part.path);
              }}
              onSave={() => dirty && save()}
              label={`${path}, YAML`}
            />
          )}
        </div>
        {designView &&
          (file?.kind === "field" && drawn.field ? (
            <FieldDesignPanel
              field={drawn.field}
              stale={stale}
              issues={current ? issues : []}
              sizeWritten={!!result?.places?.size_in}
              selected={selected}
              onSelect={pickElement}
              onEdits={(edits) => edit(edits, true)}
              elements={elements}
              onProblem={(message) => setNotice({ bad: true, text: message })}
            />
          ) : file?.kind === "robot" && drawn.robot ? (
            <DesignPanel
              robot={drawn.robot}
              stale={stale}
              issues={current ? issues : []}
              selected={selected}
              onSelect={(path) => {
                setSelected(path);
                if (path) setShapePart(null);
              }}
              shapePart={shapePart}
              onShapePart={(index) => {
                setShapePart(index);
                if (index !== null) setSelected(null);
              }}
              onEdits={(edits) => edit(edits, true)}
              onPreset={putDrive}
              onProblem={(message) => setNotice({ bad: true, text: message })}
            />
          ) : (
            <div className="design-panel">
              <p className="muted small">
                {file ? (
                  <>
                    This {file.kind}'s YAML doesn't read, so there's nothing to show here yet:{" "}
                    <button type="button" className="ghost small" onClick={() => setView("yaml")}>
                      fix it in the YAML view
                    </button>
                  </>
                ) : (
                  "Opening…"
                )}
              </p>
            </div>
          ))}
        {!scenario && (
          <ConfigDiagram
            robot={drawn.robot}
            field={drawn.robot ? null : drawn.field}
            stale={stale}
            issues={current ? issues : []}
            selected={selected}
            onSelect={(part) => {
              setSelected(part?.path ?? null);
              if (part) showPlace(part.place);
            }}
            onEdits={(edits) => edit(edits, designView)}
            onUndo={() => editor.current?.undo()}
            onRedo={() => editor.current?.redo()}
            design={design}
            onCopy={drawn.robot ? copySelected : elements.copy}
            onPaste={drawn.robot ? pasteCopied : elements.paste}
            onDuplicate={elements.duplicate}
            onOrder={elements.move}
          />
        )}
      </div>
      <div className="editor-foot">
        <ul className="config-problems" data-testid="config-problems">
          {issues.length === 0 ? (
            <li className="muted">
              {current ? (
                scenario ? (
                  <>
                    No problems: <code>vexsim bench</code> would load it.
                  </>
                ) : (
                  <>
                    No problems: <code>vexsim validate-config</code> would say OK.
                  </>
                )
              ) : (
                "Checking…"
              )}
            </li>
          ) : (
            issues.map((issue, i) => (
              <li key={i}>
                <span className={`badge ${issue.severity}`}>{issue.severity}</span>
                <button
                  type="button"
                  className="place"
                  disabled={!issue.span || !current}
                  onClick={() => issue.span && showText(issue.span)}
                >
                  {issue.location || "(document)"}
                  {issue.span ? ` (line ${issue.span.line})` : ""}
                </button>{" "}
                <span className="message">{issue.message}</span>
              </li>
            ))
          )}
        </ul>
        {result?.summary?.length ? (
          <details className="config-summary">
            <summary>Summary</summary>
            <ScrollPre label="Its summary">{result.summary.join("\n")}</ScrollPre>
          </details>
        ) : null}
      </div>
    </section>
  );
}
