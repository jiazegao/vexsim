import { useEffect, useRef, useState } from "react";
import type { NewKind, NumberRule } from "../fielddesign";
import {
  changesEdits,
  colorEdits,
  colorHex,
  DEFAULTS,
  defaultedEdits,
  describeElement,
  describePushes,
  elementLabel,
  fieldNameEdits,
  fieldSizeEdits,
  nameEdits,
  newElement,
  numberEdits,
  presentEdits,
  pushesEdits,
  RULES,
  shapeEdits,
} from "../fielddesign";
import type { AutonomousLine, ConfigEdit, FieldConfig, ObstacleConfig, PieceConfig, PlacedIssue } from "../protocol";
import { useRoving } from "../roving";
import { useScrollFocus } from "../scrollfocus";
import type { Act } from "./DesignPanel";
import { Entry, Num, Row } from "./DesignPanel";

/** For buttons, boxes to tick and lists: the change, then `then` once it's made (what went wrong
 * is said in the editor). */
type Run = (make: () => ConfigEdit[], then?: () => void) => void;

const ADD: readonly (readonly [NewKind, string, string])[] = [
  ["rect", "Rectangle", "A fixed obstacle, a 6 in square to start with: a goal, a barrier, a base"],
  ["circle", "Circle", "A fixed round obstacle, 4 in across to start with: a post, a pole"],
  ["polygon", "Polygon", "A fixed obstacle of any convex outline, a 6 in hexagon to start with: a goal's octagon, a loader (its corners are written in the YAML)"],
  ["autonomous_line", "Autonomous line", "A divider for autonomous crossing checks"],
  ["piece", "Piece", "A game piece the robot pushes about, like the field's last one: a ball, a ring"],
];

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
  onProblem: (message: string) => void;
}) {
  const { field, selected } = props;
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
  useEffect(() => {
    if (!selected) return;
    box.current?.querySelector(`[data-path="${CSS.escape(selected)}"]`)?.scrollIntoView({ block: "nearest" });
  }, [selected, box]);

  const flag = (path: string): string => {
    const found = props.issues.filter((i) => i.location === path || i.location.startsWith(`${path}.`) || i.location.startsWith(`${path}[`));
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
        </section>

        <section data-testid="elements">
          <h3>Elements</h3>
          {elements.length === 0 && <p className="muted small">None yet. Obstacles stay put (goals, barriers, bases); pieces are discs the robot pushes about (balls, rings).</p>}
          <ol className="field-elements" {...list.props} aria-label="The field's elements">
            {elements.map((element, i) => {
              const path = `elements[${i}]`;
              const open = selected === path;
              const label = elementLabel(field, i);
              return (
                <li key={i} className={`${flag(path)}${open ? " on" : ""}`.trim() || undefined} data-path={path} onFocus={() => pick(path)} data-testid={`element-${i}`}>
                  <div className="design-item-head">
                    <button type="button" className="ghost small element-pick" aria-pressed={open} onClick={() => pick(path)} title={open ? "Its form is open below" : "Open its form (or click it on the diagram)"} data-testid={`element-${i}-pick`}>
                      <strong>{label}</strong> <span className="muted">{describeElement(element)}</span>
                    </button>
                    <button
                      type="button"
                      className="ghost small element-remove"
                      aria-label={`Remove ${label}`}
                      title="Take it off the field"
                      onClick={() => run(() => [{ location: path, op: "remove" }], () => props.onSelect(null))}
                    >
                      ×
                    </button>
                  </div>
                  {open &&
                    (element.type === "autonomous_line" ? (
                      <div className="element-form">
                        <Center field={field} index={i} element={element} act={act} run={run} />
                        <Row label="Heading" unit="°">
                          <Num label="Line heading (degrees)" value={element.heading_deg ?? 90} act={act}
                            onSet={(v) => numberEdits(path + ".heading_deg", "heading", { fallback: 90 }, element.heading_deg, v)} />
                        </Row>
                      </div>
                    ) : element.type === "obstacle" ? (
                      <ObstacleForm field={field} index={i} element={element} act={act} run={run} />
                    ) : (
                      <PieceForm field={field} index={i} element={element} act={act} run={run} />
                    ))}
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
        <Row label="Corners" title="Its corners, x and y from its center before it's turned, in order either way round: a convex shape. Edit them in the YAML view (points_in)">
          <span className="muted small" data-testid={`element-${index}-corners`}>
            {(element.points_in ?? []).length} corners, in the YAML (points_in)
          </span>
        </Row>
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
          onChange={(e) => run(() => defaultedEdits(`${at}.solid`, e.target.checked, element.solid ?? DEFAULTS.solid, DEFAULTS.solid))}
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
