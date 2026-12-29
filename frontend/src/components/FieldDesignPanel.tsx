import { useEffect, useRef, useState } from "react";
import type { NewKind, NumberRule } from "../fielddesign";
import {
  addCornerEdits,
  addWayPointEdits,
  changesEdits,
  colorEdits,
  colorHex,
  cornerEdits,
  DEFAULTS,
  defaultedEdits,
  describeElement,
  describePushes,
  elementLabel,
  fieldNameEdits,
  fieldSizeEdits,
  LINE_ROLES,
  nameEdits,
  newElement,
  numberEdits,
  presentEdits,
  pushesEdits,
  removeCornerEdits,
  removeWayPointEdits,
  RULES,
  shapeEdits,
  solidEdits,
  wayPointEdits,
  wordEdits,
} from "../fielddesign";
import type { AutonomousLine, ConfigEdit, FieldConfig, ObstacleConfig, PieceConfig, PlacedIssue } from "../protocol";
import { useRoving } from "../roving";
import { useScrollFocus } from "../scrollfocus";
import type { Act } from "./DesignPanel";
import { Entry, Issues, issuesAt, Num, Row } from "./DesignPanel";

/** For buttons, boxes to tick and lists: the change, then `then` once it's made (what went wrong
 * is said in the editor). */
type Run = (make: () => ConfigEdit[], then?: () => void) => void;

const ADD: readonly (readonly [NewKind, string, string])[] = [
  ["rect", "Rectangle", "A fixed obstacle, a 6 in square to start with: a goal, a barrier, a base"],
  ["circle", "Circle", "A fixed round obstacle, 4 in across to start with: a post, a pole"],
  ["polygon", "Polygon", "A fixed obstacle of any convex outline, a 6 in hexagon to start with: a goal's octagon, a loader"],
  ["autonomous_line", "Line", "Tape on the floor, which nothing touches: the autonomous line across the field to start with, which a run is judged by crossing"],
  ["piece", "Piece", "A game piece the robot pushes about, like the field's last one: a ball, a ring"],
];

/** What the list does with the element selected (the editor says what was done, or why it wasn't). */
export interface ElementTools {
  copy: () => void;
  paste: () => Promise<void>; // after the one selected (at the end, with none)
  duplicate: () => Promise<void>;
  move: (by: number) => Promise<void>; // up the list (-1) or down it (1)
  moveTo: (from: number, to: number) => Promise<void>;
  remove: (index: number) => Promise<void>;
}

const DRAGGED = "text/x-vexsim-element"; // a row of the list, dragged to another place in it

/** A field config's Design view: its name and size, its elements (the one selected open, with
 * its form) and the other robots' pushes. Each change is a few edits the server writes into the
 * YAML in place, as a robot's Design view does; the forms show what it says. */
export function FieldDesignPanel(props: {
  field: FieldConfig;
  stale: boolean; // the YAML doesn't read just now: this is how it last did
  issues: PlacedIssue[];
  sizeWritten: boolean; // the text has size_in (else it's the default, written when it changes)
  selected: string | null; // the element selected on the diagram: "elements[3]"
  onSelect: (path: string | null) => void;
  onEdits: (edits: ConfigEdit[]) => Promise<void>; // rejects, having said why, if they can't be made
  elements: ElementTools;
  onProblem: (message: string) => void;
}) {
  const { field, selected, elements: tools } = props;
  const box = useScrollFocus<HTMLDivElement>();
  const list = useRoving<HTMLOListElement>("button.element-pick", { down: true, row: "li", beside: "button.element-remove" });

  const act: Act = async (make) => {
    let edits: ConfigEdit[];
    try {
      edits = make();
    } catch (problem) {
      props.onProblem((problem as Error).message);
      throw problem;
    }
    if (edits.length) await props.onEdits(edits);
  };
  const run: Run = (make, then) => {
    act(make)
      .then(then)
      .catch(() => {});
  };

  // what's selected on the diagram, in view here (its form open)
  const rowOf = (path: string | null) => (path ? (box.current?.querySelector(`[data-path="${CSS.escape(path)}"]`) ?? null) : null);
  useEffect(() => {
    rowOf(selected)?.scrollIntoView({ block: "nearest" });
  }, [selected, box]);

  // the keyboard goes with the element it's on: a change made from the list leaves another element
  // in that row, and takes the open form's buttons away with it
  const [made, setMade] = useState<{ with: string } | null>(null); // the button it was made with ("": a key)
  useEffect(() => {
    if (!made) return;
    const row = rowOf(selected);
    const again = made.with ? row?.querySelector<HTMLButtonElement>(`button[data-tool="${made.with}"]:not(:disabled)`) : null;
    (again ?? row?.querySelector<HTMLButtonElement>("button.element-pick"))?.focus();
  }, [made]);
  const arrange = (tool: string, make: () => Promise<void>) => {
    make().then(() => setMade({ with: tool }));
  };
  /** The list's keys: on a row, or a button of the open one's form. */
  const onListKey = (event: React.KeyboardEvent) => {
    if ((event.target as HTMLElement).closest("input, select, textarea")) return;
    const command = (event.ctrlKey || event.metaKey) && !event.shiftKey && !event.altKey;
    const key = event.key.toLowerCase();
    if (command && key === "c") {
      if (!window.getSelection()?.isCollapsed) return; // (text picked on the page is what it copies)
      tools.copy();
    } else if (command && key === "v") arrange("", tools.paste);
    else if (command && key === "d") arrange("", tools.duplicate);
    else if (event.altKey && !event.ctrlKey && !event.metaKey && !event.shiftKey && (key === "arrowup" || key === "arrowdown")) arrange("", () => tools.move(key === "arrowup" ? -1 : 1));
    else return;
    event.preventDefault();
  };

  const flag = (path: string): string => {
    const found = issuesAt(props.issues, path);
    return found.some((i) => i.severity === "error") ? " error" : found.length ? " warning" : "";
  };
  const pick = (path: string) => {
    if (selected !== path) props.onSelect(path);
  };

  const elements = field.elements ?? [];
  const size = field.size_in ?? DEFAULTS.size_in;
  const pushes = field.pushes ?? null;

  return (
    <div className="design-panel" ref={box} data-testid="field-design">
      {props.stale && (
        <p className="design-stale small" role="status">
          The YAML doesn't read just now, so this is how it last did. Undo, or fix the text in the YAML view.
        </p>
      )}
      <fieldset disabled={props.stale}>
        <section>
          <h3>Field</h3>
          <Row label="Name">
            <Entry value={field.name ?? ""} label="Field name" wide onCommit={(text) => act(() => fieldNameEdits(field, text))} testid="field-name" />
          </Row>
          <Row label="Size" unit="in" title="Inside the walls, along x and along y. A V5RC field is 144 × 144 in by its tiles; real ones measure a little less, so measure yours">
            {[0, 1].map((k) => (
              <Num key={k} label={`Field ${k ? "width (y)" : "length (x)"} (in)`} value={size[k]} act={act} onSet={(v) => fieldSizeEdits(field, props.sizeWritten, k, v)} testid={`field-size-${k}`} />
            ))}
          </Row>
          <Row label="GPS strip" title="Cameras need perimeter codes to acquire a position fix">
            <select aria-label="GPS strip" value={String(field.gps_strip ?? "auto")} onChange={(e) => {
              const value = e.target.value;
              run(() => defaultedEdits("gps_strip", value === "auto" ? null : value === "true", field.gps_strip ?? null, null));
            }}>
              <option value="auto">Automatic (Skills only)</option>
              <option value="true">Present</option>
              <option value="false">Absent</option>
            </select>
          </Row>
          <Row label="Placement" unit="± in" title="How far from its place a real field's crew may put each thing (placement_tolerance_in): every seed of a benchmark on this field moves each up to this far, unless its scenario says how far. Blank: 0, always as drawn here">
            <Num
              label="Placement tolerance (in)"
              value={field.placement_tolerance_in ?? DEFAULTS.placement_tolerance_in}
              act={act}
              onClear={() => numberEdits("placement_tolerance_in", "The placement tolerance", RULES.tolerance, field.placement_tolerance_in, null)}
              onSet={(v) => numberEdits("placement_tolerance_in", "The placement tolerance", RULES.tolerance, field.placement_tolerance_in, v)}
              testid="field-tolerance"
            />
          </Row>
        </section>

        <section data-testid="elements">
          <h3>Elements</h3>
          {elements.length === 0 && <p className="muted small">None yet. Obstacles stay put (goals, barriers, bases); pieces are discs the robot pushes about (balls, rings).</p>}
          <ol
            className="field-elements"
            {...list.props}
            onKeyDown={(event) => {
              onListKey(event);
              list.props.onKeyDown(event);
            }}
            aria-label="The field's elements"
          >
            {elements.map((element, i) => {
              const path = `elements[${i}]`;
              const open = selected === path;
              const label = elementLabel(field, i);
              return (
                <li key={i} className={`${flag(path)}${open ? " on" : ""}`.trim() || undefined} data-path={path} onFocus={() => pick(path)} data-testid={`element-${i}`}>
                  <div
                    className="design-item-head"
                    draggable
                    onDragStart={(e) => e.dataTransfer.setData(DRAGGED, String(i))}
                    onDragOver={(e) => e.dataTransfer.types.includes(DRAGGED) && e.preventDefault()}
                    onDrop={(e) => {
                      const dragged = e.dataTransfer.getData(DRAGGED);
                      if (dragged) tools.moveTo(Number(dragged), i);
                    }}
                  >
                    <button type="button" className="ghost small element-pick" aria-pressed={open} onClick={() => pick(path)} title={open ? "Its form is open below" : "Open its form (or click it on the diagram)"} data-testid={`element-${i}-pick`}>
                      <strong>{label}</strong> <span className="muted">{describeElement(element)}</span>
                    </button>
                    <button
                      type="button"
                      className="ghost small element-remove"
                      aria-label={`Remove ${label}`}
                      title="Take it off the field"
                      onClick={() => tools.remove(i)}
                    >
                      ×
                    </button>
                  </div>
                  {open &&
                    (element.type === "autonomous_line" ? (
                      <LineForm field={field} index={i} element={element} act={act} run={run} />
                    ) : element.type === "obstacle" ? (
                      <ObstacleForm field={field} index={i} element={element} act={act} run={run} />
                    ) : (
                      <PieceForm field={field} index={i} element={element} act={act} run={run} />
                    ))}
                  {open && <Issues issues={issuesAt(props.issues, path)} testid={`element-${i}-issues`} />}
                  {open && (
                    <div className="design-add" role="group" aria-label={`${label} in the list`}>
                      <button type="button" className="small" onClick={tools.copy} title="Copy it, to paste into this field or another (Ctrl+C)" data-tool="copy" data-testid="element-copy">
                        Copy
                      </button>
                      <button type="button" className="small" onClick={() => arrange("duplicate", tools.duplicate)} title="A copy beside it, where there's room (Ctrl+D)" data-tool="duplicate" data-testid="element-duplicate">
                        Duplicate
                      </button>
                      <button type="button" className="small" disabled={i === 0} onClick={() => arrange("up", () => tools.move(-1))} title="One place sooner in the list, which is the file's (Alt+↑, or drag its line)" data-tool="up" data-testid="element-up">
                        ↑ Move up
                      </button>
                      <button type="button" className="small" disabled={i === elements.length - 1} onClick={() => arrange("down", () => tools.move(1))} title="One place later in the list, which is the file's (Alt+↓, or drag its line)" data-tool="down" data-testid="element-down">
                        ↓ Move down
                      </button>
                    </div>
                  )}
                </li>
              );
            })}
          </ol>
          <div className="design-add" data-testid="add-element">
            <span className="muted small">Add</span>
            {ADD.map(([kind, label, hint]) => (
              <button
                key={kind}
                type="button"
                className="small"
                title={`${hint}: put where there's room, nearest the middle (drag it where it goes)`}
                onClick={() => {
                  const index = elements.length;
                  run(() => [{ location: "elements", op: "add", value: newElement(field, kind) }], () => props.onSelect(`elements[${index}]`));
                }}
                data-testid={`add-${kind}`}
              >
                {label}
              </button>
            ))}
            <button type="button" className="small" title="A copy of the element last copied (Copy, or Ctrl+C), here or in another field: after the one selected, where there's room (Ctrl+V)" onClick={tools.paste} data-testid="element-paste">
              Paste
            </button>
          </div>
        </section>

        <section data-testid="pushes">
          <h3>Pushes</h3>
          {pushes ? (
            <>
              <p className="muted small" data-testid="pushes-summary">
                Other robots shoving yours: {describePushes(pushes)}, each moving it sideways at once, to its left or right, unless something in the way stops it. Nothing on board feels them but the sensors.
              </p>
              <Row label="Count" title="How many shoves in a run: 1 to 100">
                <Num label="Pushes count" value={pushes.count} act={act} onSet={(v) => numberEdits("pushes.count", "The pushes' count", RULES.count, pushes.count, v)} testid="pushes-count" />
              </Row>
              <Row label="Distance" unit="in" title={`How far each one moves the robot, to its left or right (blank: ${DEFAULTS.distance_in})`}>
                <Num
                  label="Pushes distance (in)"
                  value={pushes.distance_in}
                  act={act}
                  onClear={() => numberEdits("pushes.distance_in", "Each push's distance", RULES.distance, pushes.distance_in, null)}
                  onSet={(v) => numberEdits("pushes.distance_in", "Each push's distance", RULES.distance, pushes.distance_in, v)}
                  testid="pushes-distance"
                />
              </Row>
              <Row label="After" unit="s" title={`None comes sooner than this into the run (blank: ${DEFAULTS.after_s})`}>
                <Num
                  label="Pushes after (s)"
                  value={pushes.after_s}
                  act={act}
                  onClear={() => numberEdits("pushes.after_s", "The pushes' start", RULES.after, pushes.after_s, null)}
                  onSet={(v) => numberEdits("pushes.after_s", "The pushes' start", RULES.after, pushes.after_s, v)}
                  testid="pushes-after"
                />
              </Row>
              <Row label="Within" unit="s" title={`They all come within this long after that (blank: ${DEFAULTS.within_s})`}>
                <Num
                  label="Pushes within (s)"
                  value={pushes.within_s}
                  act={act}
                  onClear={() => numberEdits("pushes.within_s", "The pushes' window", RULES.within, pushes.within_s, null)}
                  onSet={(v) => numberEdits("pushes.within_s", "The pushes' window", RULES.within, pushes.within_s, v)}
                  testid="pushes-within"
                />
              </Row>
              <div className="design-add">
                <button type="button" className="small" onClick={() => run(() => pushesEdits(field, false))} title="No other robots shove yours" data-testid="remove-pushes">
                  Take the pushes away
                </button>
              </div>
            </>
          ) : (
            <>
              <p className="muted small">None: nothing shoves the robot during a run.</p>
              <div className="design-add">
                <button type="button" className="small" onClick={() => run(() => pushesEdits(field, true))} title="Other robots shoving yours, as in a match" data-testid="add-pushes">
                  Add pushes
                </button>
              </div>
            </>
          )}
        </section>
      </fieldset>
    </div>
  );
}

// --- an element's form ---------------------------------------------------------------------------

interface FormProps<E> {
  field: FieldConfig;
  index: number;
  element: E;
  act: Act;
  run: Run;
}

/** Where an element is: x and y from the field's center (each its own number, in place). */
function Center(props: FormProps<ObstacleConfig | PieceConfig | AutonomousLine>) {
  const { field, index, element, act } = props;
  const label = elementLabel(field, index);
  return (
    <Row label="Center" unit="in" title="x and y from the field's center (or drag it on the diagram)">
      {[0, 1].map((k) => (
        <Num
          key={k}
          label={`${label} ${"xy"[k]} (in)`}
          value={element.pos_in[k]}
          act={act}
          onSet={(v) => numberEdits(`elements[${index}].pos_in[${k}]`, `${label}'s ${"xy"[k]}`, RULES.position, element.pos_in[k], v)}
        />
      ))}
    </Row>
  );
}

function ObstacleForm(props: FormProps<ObstacleConfig>) {
  const { field, index, element, act, run } = props;
  const at = `elements[${index}]`;
  const label = elementLabel(field, index);
  const number = (key: keyof ObstacleConfig, what: string, rule: NumberRule) => {
    const current = element[key] as number | null | undefined;
    return {
      onClear: () => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, current, null),
      onSet: (v: number) => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, current, v),
    };
  };
  return (
    <div className="element-form" data-testid={`element-${index}-form`}>
      <Row label="Name" title="What the viewer labels it, and what the robot code changes it by (vexsim::set_element)">
        <Entry value={element.name ?? ""} label={`${label} name`} wide placeholder="none" onCommit={(text) => act(() => nameEdits(field, index, text))} />
      </Row>
      <Row label="Shape">
        <select value={element.shape} onChange={(e) => run(() => shapeEdits(field, index, e.target.value as ObstacleConfig["shape"]))} aria-label={`${label} shape`}>
          <option value="rect">Rectangle</option>
          <option value="circle">Circle</option>
          <option value="polygon">Polygon</option>
        </select>
      </Row>
      <Center {...props} />
      {element.shape === "rect" && (
        <Row label="Size" unit="in" title="Its length (along its heading) and its width">
          {[0, 1].map((k) => (
            <Num
              key={k}
              label={`${label} ${k ? "width" : "length"} (in)`}
              value={element.size_in?.[k]}
              act={act}
              onSet={(v) => numberEdits(`${at}.size_in[${k}]`, `${label}'s ${k ? "width" : "length"}`, RULES.size, element.size_in?.[k], v)}
            />
          ))}
        </Row>
      )}
      {element.shape === "polygon" && (
        <Corners {...props} />
      )}
      {element.shape === "circle" ? (
        <Row label="Diameter" unit="in">
          <Num label={`${label} diameter (in)`} value={element.diameter_in} act={act} onSet={number("diameter_in", "diameter", RULES.diameter).onSet} />
        </Row>
      ) : (
        <Row label="Turned" unit="°" title="Degrees counter-clockwise from +x (or turn it by its handle on the diagram). Blank: 0">
          <Num label={`${label} heading (degrees)`} value={element.heading_deg ?? DEFAULTS.heading_deg} act={act} {...number("heading_deg", "heading", RULES.heading)} />
        </Row>
      )}
      <Row label="Height" unit="in" title="Its top, above the floor: a distance sensor whose beam is higher sees over it. Blank: taller than any sensor">
        <Num label={`${label} height (in)`} value={element.height_in ?? null} placeholder="tall" act={act} {...number("height_in", "height", RULES.height)} />
      </Row>
      <Row label="Bottom" unit="in" title="Where it starts above the floor: a distance sensor whose beam is lower passes under it (a loader's tube, a pin standing on a goal). Blank: 0, on the floor">
        <Num label={`${label} bottom (in)`} value={element.bottom_in ?? DEFAULTS.bottom_in} act={act} {...number("bottom_in", "bottom", RULES.bottom)} />
      </Row>
      <Row label="Solid" title="Robots and pieces can't pass through it. Untick for one low enough to drive over: a base, a line">
        <input
          type="checkbox"
          checked={element.solid ?? DEFAULTS.solid}
          onChange={(e) => run(() => solidEdits(field, index, e.target.checked))}
          aria-label={`${label} solid`}
        />
      </Row>
      <Row label="Color" title="How the viewer draws it">
        <ColorEntry color={element.color} location={`${at}.color`} label={`${label} color`} act={act} run={run} />
      </Row>
      <Row label="Seen within" unit="in" title="A distance sensor sees it only this close (a low cup is lost at range). Blank: from anywhere">
        <Num label={`${label} seen within (in)`} value={element.seen_within_in ?? null} placeholder="any" act={act} {...number("seen_within_in", "range", RULES.seen)} />
      </Row>
      <Row label="At start" title="It's on the field when the run starts, and so is every other obstacle of its name the robot code changes. Untick for one the robot code puts there later: it needs Changes">
        <input type="checkbox" checked={element.present ?? DEFAULTS.present} onChange={(e) => run(() => presentEdits(field, index, e.target.checked))} aria-label={`${label} there at the start`} />
      </Row>
      <Row label="Changes" title="The robot code may take it away or put it back (vexsim::set_element, by its name), and every other obstacle of its name with it: a cup and the pin in it, say. Ticked here, it's ticked on them all">
        <input type="checkbox" checked={element.changes ?? DEFAULTS.changes} onChange={(e) => run(() => changesEdits(field, index, e.target.checked))} aria-label={`${label} changes`} />
      </Row>
      <Row label="Reflectivity" title={`How strongly it returns a distance sensor's light, against a wall's (blank: ${DEFAULTS.reflectivity}, a wall's)`}>
        <Num label={`${label} reflectivity`} value={element.reflectivity ?? DEFAULTS.reflectivity} act={act} {...number("reflectivity", "reflectivity", RULES.reflectivity)} />
      </Row>
      <Way {...props} />
      <details className="design-more" open={(element.placement ?? DEFAULTS.placement) !== DEFAULTS.placement || !!element.placement_group || !!element.wall} data-testid={`element-${index}-placement`}>
        <summary className="small">When a benchmark moves things</summary>
        <Row label="Placed as" title="Which of a scenario's two offsets it's moved by, elements or pieces (placement): a game object the robot drives through is an obstacle here, but a crew sets it down as a piece">
          <select value={element.placement ?? DEFAULTS.placement} onChange={(e) => run(() => defaultedEdits<string>(`${at}.placement`, e.target.value, element.placement ?? DEFAULTS.placement, DEFAULTS.placement))} aria-label={`${label} is placed as`}>
            <option value="element">Field element</option>
            <option value="piece">Game piece</option>
          </select>
        </Row>
        <Row label="Moves with" title="Its group (placement_group): all of one group move as one, a pin with the goal it stands on, say. Give it that goal's name. Blank: with the others of its own name">
          <Entry value={element.placement_group ?? ""} label={`${label} placement group`} wide placeholder="those of its name" onCommit={(text) => act(() => wordEdits(`${at}.placement_group`, element.placement_group, text))} />
        </Row>
        <Row label="On wall" title="The wall it's mounted on (wall): it slides along that one, and goes with it where the field's side varies">
          <select value={element.wall ?? ""} onChange={(e) => run(() => wordEdits(`${at}.wall`, element.wall, e.target.value))} aria-label={`${label} wall`}>
            <option value="">None</option>
            {WALLS.map(([wall, name]) => (
              <option key={wall} value={wall}>
                {name}
              </option>
            ))}
          </select>
        </Row>
      </details>
    </div>
  );
}

const WALLS: readonly (readonly [NonNullable<ObstacleConfig["wall"]>, string])[] = [
  ["left", "Left (-x)"],
  ["right", "Right (+x)"],
  ["top", "Top (+y)"],
  ["bottom", "Bottom (-y)"],
];

/** A polygon's corners, x and y from its center, each a number to change; one that would leave
 * a shape that isn't convex isn't made. */
function Corners(props: FormProps<ObstacleConfig>) {
  const { field, index, element, act, run } = props;
  const label = elementLabel(field, index);
  const points = element.points_in ?? [];
  return (
    <>
      <table className="design-table points" data-testid={`element-${index}-corners`}>
        <thead>
          <tr>
            <th title="In order, either way round: the shape is convex">Corner</th>
            <th title="inches from its center, before it's turned">x</th>
            <th title="inches from its center, before it's turned">y</th>
            <th aria-label="Remove" />
          </tr>
        </thead>
        <tbody>
          {points.map((point, k) => (
            <tr key={k}>
              <td className="muted">{k + 1}</td>
              {point.map((value, axis) => (
                <td key={axis}>
                  <Num label={`${label} corner ${k + 1} ${"xy"[axis]} (in)`} value={value} act={act} onSet={(v) => cornerEdits(field, index, k, axis, v)} />
                </td>
              ))}
              <td>
                <button type="button" className="ghost small" aria-label={`Remove corner ${k + 1} of ${label}`} title={points.length <= 3 ? "A polygon needs three corners" : "Take this corner away"} disabled={points.length <= 3} onClick={() => run(() => removeCornerEdits(field, index, k))}>
                  ×
                </button>
              </td>
            </tr>
          ))}
        </tbody>
      </table>
      <div className="design-add">
        <button type="button" className="small" title="A corner halfway along the edge from the last back to the first" onClick={() => run(() => addCornerEdits(field, index))} data-testid={`element-${index}-add-corner`}>
          Add a corner
        </button>
      </div>
    </>
  );
}

/** The path a scripted obstacle follows (another robot, say), for the sensors to see: where it
 * is at each time, in a straight line between them. */
function Way(props: FormProps<ObstacleConfig>) {
  const { field, index, element, act, run } = props;
  const label = elementLabel(field, index);
  const path = element.trajectory ?? [];
  return (
    <details className="design-more" open={path.length > 0} data-testid={`element-${index}-path`}>
      <summary className="small">Its path during a run{path.length ? "" : ": none, it stays put"}</summary>
      {path.length > 0 && (
        <table className="design-table points">
          <thead>
            <tr>
              <th>Point</th>
              <th title="seconds into the run">s</th>
              <th title="inches from the field's center">x</th>
              <th title="inches from the field's center">y</th>
              <th aria-label="Remove" />
            </tr>
          </thead>
          <tbody>
            {path.map((point, k) => (
              <tr key={k}>
                <td className="muted">{k + 1}</td>
                {point.map((value, axis) => (
                  <td key={axis}>
                    <Num label={`${label} path point ${k + 1} ${["time (s)", "x (in)", "y (in)"][axis]}`} value={value} positive={axis === 0} act={act} onSet={(v) => wayPointEdits(field, index, k, axis, v)} />
                  </td>
                ))}
                <td>
                  <button type="button" className="ghost small" aria-label={`Remove point ${k + 1} of ${label}'s path`} title={path.length === 1 ? "Take its path away: it stays put" : "Take this point away"} onClick={() => run(() => removeWayPointEdits(field, index, k))}>
                    ×
                  </button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      <p className="muted small">Where the sensors see it go, from its center here in straight lines: another robot, say. The robot drives through it.</p>
      <div className="design-add">
        <button type="button" className="small" title="Where it is a second later. It can't be solid" onClick={() => run(() => addWayPointEdits(field, index))} data-testid={`element-${index}-add-way`}>
          Add a point
        </button>
      </div>
    </details>
  );
}

/** Tape on the field's floor: the line a run's autonomous is judged by, or the game's other
 * tape. Nothing touches it. */
function LineForm(props: FormProps<AutonomousLine>) {
  const { field, index, element, act, run } = props;
  const at = `elements[${index}]`;
  const label = elementLabel(field, index);
  const number = (key: "heading_deg" | "length_in" | "width_in", what: string, rule: NumberRule) => ({
    onClear: () => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, element[key], null),
    onSet: (v: number) => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, element[key], v),
  });
  const role = element.role ?? DEFAULTS.role;
  return (
    <div className="element-form" data-testid={`element-${index}-form`}>
      <Row label="Name">
        <Entry value={element.name ?? ""} label={`${label} name`} wide placeholder="none" onCommit={(text) => act(() => nameEdits(field, index, text))} />
      </Row>
      <Row label="Kind" title="Whether a run is judged by it (role): a robot that crosses a divider in autonomous is reported. The game's other tape is only drawn">
        <select className="wide" value={role} onChange={(e) => run(() => defaultedEdits<string>(`${at}.role`, e.target.value, role, DEFAULTS.role))} aria-label={`${label} role`}>
          {LINE_ROLES.map(([value, name]) => (
            <option key={value} value={value}>
              {name}
            </option>
          ))}
        </select>
      </Row>
      <Center {...props} />
      <Row label="Turned" unit="°" title="Which way it runs, degrees counter-clockwise from +x (or turn it by its handle on the diagram). Blank: 90, along y">
        <Num label={`${label} heading (degrees)`} value={element.heading_deg ?? DEFAULTS.line_heading_deg} act={act} {...number("heading_deg", "heading", RULES.lineHeading)} />
      </Row>
      <Row label="Length" unit="in" title="Blank: across the whole field, wall to wall">
        <Num label={`${label} length (in)`} value={element.length_in ?? null} placeholder="all" act={act} {...number("length_in", "length", RULES.lineLength)} />
      </Row>
      <Row label="Width" unit="in" title="The tape's width: a robot has crossed a divider once it's past its far edge. Blank: a line with no width">
        <Num label={`${label} width (in)`} value={element.width_in ?? null} placeholder="none" act={act} {...number("width_in", "width", RULES.lineWidth)} />
      </Row>
      <Row label="Color" title="How the viewer draws it: with none, white, as tape is">
        <ColorEntry color={element.color} location={`${at}.color`} label={`${label} color`} act={act} run={run} />
      </Row>
    </div>
  );
}

function PieceForm(props: FormProps<PieceConfig>) {
  const { field, index, element, act, run } = props;
  const at = `elements[${index}]`;
  const label = elementLabel(field, index);
  const number = (key: keyof PieceConfig, what: string, rule: NumberRule) => {
    const current = element[key] as number | null | undefined;
    return {
      onClear: () => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, current, null),
      onSet: (v: number) => numberEdits(`${at}.${key}`, `${label}'s ${what}`, rule, current, v),
    };
  };
  return (
    <div className="element-form" data-testid={`element-${index}-form`}>
      <Row label="Name" title="What the viewer labels it">
        <Entry value={element.name ?? ""} label={`${label} name`} wide placeholder="none" onCommit={(text) => act(() => nameEdits(field, index, text))} />
      </Row>
      <Center {...props} />
      <Row label="Diameter" unit="in" title="Its outer diameter: a ball's, a ring's">
        <Num label={`${label} diameter (in)`} value={element.diameter_in} act={act} onSet={number("diameter_in", "diameter", RULES.diameter).onSet} />
      </Row>
      <Row label="Mass" unit="kg">
        <Num label={`${label} mass (kg)`} value={element.mass_kg} act={act} onSet={number("mass_kg", "mass", RULES.mass).onSet} />
      </Row>
      <Row label="Friction" title={`Against the tiles, as it slides (blank: ${DEFAULTS.friction}, plastic on foam)`}>
        <Num label={`${label} friction`} value={element.friction ?? DEFAULTS.friction} act={act} {...number("friction", "friction", RULES.friction)} />
      </Row>
      <Row label="Restitution" title={`Its restitution, 0 to 1: how much of its speed it keeps off a wall, an obstacle, a robot or another piece (blank: ${DEFAULTS.restitution})`}>
        <Num label={`${label} restitution`} value={element.restitution ?? DEFAULTS.restitution} act={act} {...number("restitution", "restitution", RULES.restitution)} />
      </Row>
      <Row label="Color" title="How the viewer draws it">
        <ColorEntry color={element.color} location={`${at}.color`} label={`${label} color`} act={act} run={run} />
      </Row>
    </div>
  );
}

/** A color: the color box (written as "#rrggbb" once one is picked, not at each step of the
 * picker), what's written, and × to take it away (the viewer's own color, then). */
function ColorEntry(props: { color: string | null | undefined; location: string; label: string; act: Act; run: Run }) {
  const input = useRef<HTMLInputElement>(null);
  const [draft, setDraft] = useState<string | null>(null);
  const live = useRef(props);
  live.current = props;
  useEffect(() => {
    const box = input.current;
    if (!box) return;
    const picked = () => {
      const { act, location, color } = live.current;
      act(() => colorEdits(location, color, box.value))
        .catch(() => {}) // the editor says why
        .finally(() => setDraft(null));
    };
    box.addEventListener("change", picked); // the picker closed on a color (React's onChange is every step)
    return () => box.removeEventListener("change", picked);
  }, []);
  const hex = colorHex(props.color);
  return (
    <span className="color-entry">
      <input ref={input} type="color" value={draft ?? hex ?? "#808080"} onChange={(e) => setDraft(e.target.value)} aria-label={props.label} title={hex ? `${props.label}: ${hex}` : `${props.label}: none of its own yet`} />
      <span className={props.color ? undefined : "muted"}>{props.color ?? "none"}</span>
      <button
        type="button"
        className="ghost small"
        disabled={props.color == null}
        onClick={() => props.run(() => colorEdits(props.location, props.color, null))}
        aria-label={`Clear ${props.label}`}
        title="No color of its own: the viewer's"
      >
        ×
      </button>
    </span>
  );
}
