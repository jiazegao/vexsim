// A field config's Design view: what its forms write into the field (vexsim/config/field.py).
// New elements, named and put where there's room for them; an obstacle's shape changed; the
// rules a field's obstacles keep (a rectangle has a size, a circle a diameter and a polygon its
// corners; one that isn't there at the start changes; the obstacles of a name the code changes
// all change, and start alike); and a value at its default, which is written by leaving its key
// out. As a robot's do (design.ts), the edits go through the server, which writes them into the
// YAML in place (vexsim/app/yamledit.py).

import { elementName } from "./configdoc";
import { shown } from "./design";
import type { AutonomousLine, ConfigEdit, FieldConfig, ObstacleConfig, PieceConfig, PushesConfig } from "./protocol";

export type Element = NonNullable<FieldConfig["elements"]>[number];
export type NewKind = "rect" | "circle" | "polygon" | "piece" | "autonomous_line";
type Outline = ObstacleConfig["shape"];

const set = (location: string, value: unknown): ConfigEdit => ({ location, op: "set", value });
const remove = (location: string): ConfigEdit => ({ location, op: "remove" });
const rename = (location: string, to: string): ConfigEdit => ({ location, op: "rename", value: to });

/** What field.py gives a key a field's YAML leaves out. */
export const DEFAULTS = {
  name: "V5RC field (empty)",
  size_in: [144, 144] as [number, number],
  heading_deg: 0,
  bottom_in: 0,
  solid: true,
  present: true,
  changes: false,
  reflectivity: 1,
  friction: 0.4,
  restitution: 0.3,
  distance_in: 4,
  after_s: 3,
  within_s: 12,
  placement_tolerance_in: 0,
  placement: "element" as NonNullable<ObstacleConfig["placement"]>,
  line_heading_deg: 90,
  role: "divider" as NonNullable<AutonomousLine["role"]>,
};

// --- numbers -----------------------------------------------------------------------------------

/** What a number in a field can be (field.py's types), and what a blank box means: `fallback`
 * left out, it's needed; null, none (the key left out); a number, its default (the key left out,
 * for a blank box or the default typed). */
export interface NumberRule {
  above?: number; // more than this
  least?: number; // this or more
  most?: number; // this or less
  whole?: boolean;
  fallback?: number | null;
}

export const RULES = {
  position: {},
  size: { above: 0 },
  diameter: { above: 0 },
  heading: { fallback: DEFAULTS.heading_deg },
  height: { above: 0, fallback: null },
  bottom: { least: 0, fallback: DEFAULTS.bottom_in },
  seen: { above: 0, fallback: null },
  reflectivity: { above: 0, fallback: DEFAULTS.reflectivity },
  mass: { above: 0 },
  friction: { least: 0, fallback: DEFAULTS.friction },
  restitution: { least: 0, most: 1, fallback: DEFAULTS.restitution },
  count: { whole: true, least: 1, most: 100 },
  distance: { above: 0, fallback: DEFAULTS.distance_in },
  after: { least: 0, fallback: DEFAULTS.after_s },
  within: { above: 0, fallback: DEFAULTS.within_s },
  tolerance: { least: 0, fallback: DEFAULTS.placement_tolerance_in },
  lineHeading: { fallback: DEFAULTS.line_heading_deg },
  lineLength: { above: 0, fallback: null },
  lineWidth: { above: 0, fallback: null },
  time: { above: 0 },
} satisfies Record<string, NumberRule>;

/** Why `value` can't be `what` (a number the rule refuses), or null. */
export function numberProblem(rule: NumberRule, what: string, value: number): string | null {
  if (!Number.isFinite(value)) return `${what} is a number.`;
  if (rule.whole && !Number.isInteger(value)) return `${what} is a whole number.`;
  if (rule.above !== undefined && !(value > rule.above)) return `${what} is more than ${rule.above}.`;
  if (rule.least !== undefined && value < rule.least) return `${what} is ${rule.least} or more.`;
  if (rule.most !== undefined && value > rule.most) return `${what} is ${rule.most} or less.`;
  return null;
}

/** A number typed (`typed`; null: the box left blank) where `location` is, which is `current`
 * now: nothing if it's what's there; its key taken out for its default (or for none); else the
 * number set. Throws, saying why, for a number the rule refuses or a blank one that's needed. */
export function numberEdits(location: string, what: string, rule: NumberRule, current: number | null | undefined, typed: number | null): ConfigEdit[] {
  const { fallback } = rule;
  if (typed === null) {
    if (fallback === undefined) throw new Error(`${what} needs a number.`);
    return current === null || current === undefined || current === fallback ? [] : [remove(location)];
  }
  const problem = numberProblem(rule, what, typed);
  if (problem) throw new Error(problem);
  return defaultedEdits(location, typed, current ?? null, fallback ?? null);
}

/** A value that has a default (`fallback`), changed from `current` to `value`: nothing if it's
 * the same, its key taken out for the default, else the value set. (A value at its default may be
 * written or not: either way it's left as it is.) */
export function defaultedEdits<T>(location: string, value: T, current: T, fallback: T): ConfigEdit[] {
  if (value === current) return [];
  return value === fallback ? [remove(location)] : [set(location, value)];
}

// --- the field ---------------------------------------------------------------------------------

/** The field's name: blank (or the default typed) leaves it out, so it's the default. */
export function fieldNameEdits(field: FieldConfig, text: string): ConfigEdit[] {
  return defaultedEdits("name", text.trim() || DEFAULTS.name, field.name ?? DEFAULTS.name, DEFAULTS.name);
}

/** One of the field's two sizes (inside the walls) changed: that number, where `size_in` is
 * written (`written`: the text has it), else all of it, added. The walls' size is always written:
 * it's the field's first number, even at the default. */
export function fieldSizeEdits(field: FieldConfig, written: boolean, axis: number, value: number): ConfigEdit[] {
  const what = `The field's ${axis ? "width (y)" : "length (x)"}`;
  const problem = numberProblem(RULES.size, what, value);
  if (problem) throw new Error(problem);
  const size = field.size_in ?? DEFAULTS.size_in;
  if (size[axis] === value) return [];
  return written ? [set(`size_in[${axis}]`, value)] : [set("size_in", size.map((v, k) => (k === axis ? value : v)))];
}

// --- elements ----------------------------------------------------------------------------------

/** An element as the list and the diagram name it: its name, or the physics' (configdoc's
 * elementName: its kind and place among its kind's, from 0). */
export function elementLabel(field: FieldConfig, index: number): string {
  return elementName(field, index);
}

const LINE_WORDS = { divider: "divider", midfield: "midfield tape", load_zone: "load zone tape" } as const;

/** What a line on the floor is, as the form offers it. */
export const LINE_ROLES: readonly (readonly [NonNullable<AutonomousLine["role"]>, string])[] = [
  ["divider", "Divider: a run is judged by it"],
  ["midfield", "Midfield tape"],
  ["load_zone", "Load zone tape"],
];

/** An element in a few words: "rectangle 48 × 3 in at 0, 0", "polygon of 8 corners, 6.4 in
 * across at 0, 0", "piece ⌀ 7 in, 0.25 kg at -24, 24". */
export function describeElement(element: Element): string {
  const at = `at ${shown(element.pos_in[0])}, ${shown(element.pos_in[1])}`;
  if (element.type === "piece") return `piece ⌀ ${shown(element.diameter_in)} in, ${shown(element.mass_kg)} kg ${at}`;
  if (element.type === "autonomous_line") {
    const long = element.length_in ? `${shown(element.length_in)} in long` : "across the field";
    return `${LINE_WORDS[element.role ?? DEFAULTS.role]} ${long}, ${at}, ${shown(element.heading_deg ?? DEFAULTS.line_heading_deg)}°`;
  }
  const away = (element.trajectory?.length ? ", on a path" : "") + (element.present === false ? ", away at the start" : "");
  const raised = element.bottom_in ? `, ${shown(element.bottom_in)} in up` : "";
  if (element.shape === "circle") return `circle ⌀ ${shown(element.diameter_in)} in ${at}${raised}${away}`;
  const turned = element.heading_deg ? `, turned ${shown(element.heading_deg)}°` : "";
  if (element.shape === "polygon") {
    const points = element.points_in ?? [];
    const across = 2 * Math.max(0, ...points.map(([x, y]) => Math.hypot(x, y)));
    return `polygon of ${points.length} corners, ${shown(Number(across.toFixed(2)))} in across ${at}${turned}${raised}${away}`;
  }
  const [length, width] = element.size_in ?? [0, 0];
  return `rectangle ${shown(length)} × ${shown(width)} in ${at}${turned}${raised}${away}`;
}

/** A polygon's corners on the field (its points_in turned by its heading about its center),
 * counter-clockwise, as field.py's `corners_in`. */
export function cornersOf(element: ObstacleConfig): [number, number][] {
  const h = ((element.heading_deg ?? 0) * Math.PI) / 180;
  const [c, s] = [Math.cos(h), Math.sin(h)];
  const points = (element.points_in ?? []).map(([x, y]): [number, number] => [element.pos_in[0] + c * x - s * y, element.pos_in[1] + s * x + c * y]);
  let area = 0;
  points.forEach(([x0, y0], i) => {
    const [x1, y1] = points[(i + 1) % points.length];
    area += x0 * y1 - x1 * y0;
  });
  return area < 0 ? points.reverse() : points;
}

/** How far a point is from an element's edge, inches (negative inside it), as field.py's
 * `_distance_to` has it for an obstacle; a piece is a disc. */
export function distanceTo(element: Element, point: [number, number]): number {
  if (element.type === "autonomous_line") return Infinity;
  const dx = point[0] - element.pos_in[0];
  const dy = point[1] - element.pos_in[1];
  if (element.type === "piece" || element.shape === "circle") return Math.hypot(dx, dy) - (element.diameter_in ?? 0) / 2;
  if (element.shape === "polygon") {
    const corners = cornersOf(element);
    let past = -Infinity;
    let nearest = Infinity;
    corners.forEach(([ax, ay], k) => {
      const [bx, by] = corners[(k + 1) % corners.length];
      const [ex, ey] = [bx - ax, by - ay];
      const length = Math.hypot(ex, ey) || 1;
      past = Math.max(past, ((point[0] - ax) * ey - (point[1] - ay) * ex) / length);
      const t = Math.min(Math.max(((point[0] - ax) * ex + (point[1] - ay) * ey) / (length * length), 0), 1);
      nearest = Math.min(nearest, Math.hypot(point[0] - ax - t * ex, point[1] - ay - t * ey));
    });
    return past <= 0 ? past : nearest;
  }
  const [length, width] = element.size_in ?? [0, 0];
  const h = ((element.heading_deg ?? 0) * Math.PI) / 180;
  const along = Math.abs(dx * Math.cos(h) + dy * Math.sin(h)) - length / 2;
  const across = Math.abs(-dx * Math.sin(h) + dy * Math.cos(h)) - width / 2;
  if (along <= 0 && across <= 0) return Math.max(along, across);
  return Math.hypot(Math.max(along, 0), Math.max(across, 0));
}

/** The grid a new element is put on, and the room it's given from the walls and the rest. */
export const SPOT_STEP = 6;
export const SPOT_GAP = 1;

/** Where a new element `radius` inches across goes: the point on a 6 in grid nearest the field's
 * center that keeps it inside the walls and 1 in clear of every element (the first such point
 * counter-clockwise from +x, of those as near); with no such point, the one with the most room. */
export function freeSpot(field: FieldConfig, radius: number): [number, number] {
  const [width, height] = field.size_in ?? DEFAULTS.size_in;
  const reach = (half: number) => Math.floor((half - radius - SPOT_GAP) / SPOT_STEP);
  const [nx, ny] = [reach(width / 2), reach(height / 2)];
  const spots: [number, number][] = [];
  for (let i = -nx; i <= nx; i++) for (let j = -ny; j <= ny; j++) spots.push([i * SPOT_STEP + 0, j * SPOT_STEP + 0]); // (+ 0: never -0)
  const turn = ([x, y]: [number, number]) => (Math.atan2(y, x) + 2 * Math.PI) % (2 * Math.PI);
  spots.sort((a, b) => Math.hypot(...a) - Math.hypot(...b) || turn(a) - turn(b));
  const elements = field.elements ?? [];
  let best: [number, number] | null = null;
  let most = -Infinity;
  for (const spot of spots) {
    const room = Math.min(Infinity, ...elements.map((e) => distanceTo(e, spot) - radius));
    if (room >= SPOT_GAP) return spot;
    if (room > most) [best, most] = [spot, room];
  }
  return best ?? [0, 0];
}

/** The names vexsim::set_element finds the obstacles by (each element's place in the list to
 * its name): its own, or "obstacle <n>" for one with none, its place among the obstacles from 0,
 * as field.py's check and the physics name it. */
export function obstacleNames(elements: readonly Element[]): Map<number, string> {
  const names = new Map<number, string>();
  let n = 0;
  elements.forEach((element, i) => {
    if (element.type !== "obstacle") return;
    names.set(i, element.name || `obstacle ${n}`);
    n += 1;
  });
  return names;
}

/** `base` and the first number from 1 that makes a name nothing in `taken` has. */
function nextName(base: string, taken: Set<string>): string {
  for (let n = 1; ; n++) if (!taken.has(`${base} ${n}`)) return `${base} ${n}`;
}

/** A new polygon's corners: a hexagon 6 in across its corners. */
export const NEW_POLYGON: [number, number][] = [
  [3, 0],
  [1.5, 2.598],
  [-1.5, 2.598],
  [-3, 0],
  [-1.5, -2.598],
  [1.5, -2.598],
];

/** A new element of a kind, named, where there's room for it inside the walls (`freeSpot`): an
 * obstacle a 6 in square, a 4 in circle or a 6 in hexagon ("obstacle 4"); a piece like the
 * field's last one, its size, mass and color, named after it ("ball 7" after "ball 6"), or with
 * none, a 4 in disc of 0.1 kg ("piece 1"). As it's written: its type first, nothing at its
 * default. */
export function newElement(field: FieldConfig, kind: NewKind): Record<string, unknown> {
  if (kind === "autonomous_line") return { type: kind, pos_in: [0, 0] };
  const elements = field.elements ?? [];
  const taken = new Set([...elements.map((e) => e.name ?? ""), ...obstacleNames(elements).values()]);
  if (kind === "piece") {
    const like = elements.filter((e): e is PieceConfig => e.type === "piece").at(-1);
    const diameter = like?.diameter_in ?? 4;
    const base = like?.name?.replace(/\s*\d+$/, "").trim() || "piece";
    const piece: Record<string, unknown> = { type: "piece", name: nextName(base, taken), pos_in: freeSpot(field, diameter / 2), diameter_in: diameter, mass_kg: like?.mass_kg ?? 0.1 };
    if (like?.color) piece.color = like.color;
    return piece;
  }
  const name = nextName("obstacle", taken);
  if (kind === "circle") return { type: "obstacle", name, shape: "circle", pos_in: freeSpot(field, 2), diameter_in: 4 };
  if (kind === "polygon") return { type: "obstacle", name, shape: "polygon", pos_in: freeSpot(field, 3), points_in: NEW_POLYGON.map((p) => [...p]) };
  return { type: "obstacle", name, shape: "rect", pos_in: freeSpot(field, Math.hypot(6, 6) / 2), size_in: [6, 6] };
}

// --- the list's order, and copies ---------------------------------------------------------------

/** A change to a field's list of elements: its edits, which of them is selected after it (null:
 * none), and what to say was done. */
export interface Arranged {
  edits: ConfigEdit[];
  select: number | null;
  done: string;
}

/** The names that keep a change to the list from giving an obstacle with none of its own the name
 * of one the robot code changes. An obstacle with none is "obstacle <n>", its place among them
 * (`obstacleNames`), so one taken away, moved or put in renumbers those after it: the code's
 * `vexsim::set_element("obstacle 3", ...)` would then find that one too. It's given the name it
 * went by until now (or, where another has that, the next free one); one whose new number is no
 * such name is left as it is. `after`: the list after the change, each element with its place
 * before it (`from`; null: a new one). */
export function keptNames(before: readonly Element[], after: readonly { element: Element; from: number | null }[]): { at: number; name: string }[] {
  const changing = new Set(after.flatMap(({ element }) => (element.type === "obstacle" && element.changes && element.name ? [element.name] : [])));
  const was = obstacleNames(before);
  const now = obstacleNames(after.map(({ element }) => element));
  const taken = new Set([...after.map(({ element }) => element.name ?? ""), ...now.values()]);
  const own = new Set(after.map(({ element }) => element.name ?? ""));
  const kept: { at: number; name: string }[] = [];
  after.forEach(({ element, from }, at) => {
    const name = now.get(at);
    if (element.type !== "obstacle" || element.name || !name || !changing.has(name)) return;
    const had = from === null ? null : was.get(from)!;
    if (had === name) return; // (it was so already: the field's check says it)
    const given = had !== null && !own.has(had) ? had : nextName("obstacle", taken);
    own.add(given);
    taken.add(given);
    kept.push({ at, name: given });
  });
  return kept;
}

/** What to say of the names given: which obstacle has which now, and why. */
function keptText(elements: readonly Element[], kept: readonly { at: number; name: string }[], after: readonly { element: Element; from: number | null }[]): string {
  if (!kept.length) return "";
  const now = obstacleNames(after.map(({ element }) => element));
  const named = kept.map(({ at, name }) => {
    const { element, from } = after[at];
    const where = `the one at ${shown(element.pos_in[0])}, ${shown(element.pos_in[1])}`;
    return `${where} is named "${name}"${from !== null && obstacleNames(elements).get(from) === name ? ", as it was called" : ""} (with no name it would be "${now.get(at)}", which the robot code changes)`;
  });
  return ` ${named.join("; ").replace(/^t/, "T")}.`;
}

type Listed = { element: Element; from: number | null };
const listed = (elements: readonly Element[]): Listed[] => elements.map((element, from) => ({ element, from }));

/** The edits that give `kept` their names, on the list as it was before the change. */
const nameKept = (kept: readonly { at: number; name: string }[], after: readonly Listed[]): ConfigEdit[] =>
  kept.flatMap(({ at, name }) => (after[at].from === null ? [] : [set(`elements[${after[at].from}].name`, name)]));

/** An element taken off the field. */
export function removeEdits(field: FieldConfig, index: number): Arranged {
  const elements = field.elements ?? [];
  const after = listed(elements).filter(({ from }) => from !== index);
  const kept = keptNames(elements, after);
  return { edits: [...nameKept(kept, after), remove(`elements[${index}]`)], select: null, done: `Took ${elementLabel(field, index)} away (Undo brings it back).${keptText(elements, kept, after)}` };
}

/** An element moved to the place `to` in the list (null: it's there already, or it's no place). */
export function moveElementEdits(field: FieldConfig, index: number, to: number): Arranged | null {
  const elements = field.elements ?? [];
  if (to === index || !elements[index] || to < 0 || to >= elements.length) return null;
  const after = listed(elements);
  after.splice(to, 0, ...after.splice(index, 1));
  const kept = keptNames(elements, after);
  const label = elementLabel(field, index);
  return { edits: [...nameKept(kept, after), { location: `elements[${index}]`, op: "move", value: to }], select: to, done: `Moved ${label} to place ${to + 1} of ${elements.length}.${keptText(elements, kept, after)}` };
}

/** An element copied, to paste into this field or another one open beside it. */
export interface CopiedElement {
  element: Element;
  label: string;
}

let copiedOne: CopiedElement | null = null; // one for the page, as a robot's part is

export function copyElement(copy: CopiedElement): void {
  copiedOne = copy;
}

export function copiedElement(): CopiedElement | null {
  return copiedOne;
}

const PLAIN: Record<Element["type"], Record<string, unknown>> = {
  obstacle: { heading_deg: DEFAULTS.heading_deg, bottom_in: DEFAULTS.bottom_in, solid: DEFAULTS.solid, present: DEFAULTS.present, changes: DEFAULTS.changes, reflectivity: DEFAULTS.reflectivity, placement: DEFAULTS.placement, trajectory: [] },
  piece: { friction: DEFAULTS.friction, restitution: DEFAULTS.restitution },
  autonomous_line: { heading_deg: DEFAULTS.line_heading_deg, role: DEFAULTS.role },
};
const FIRST = ["type", "name", "shape", "pos_in"]; // as a new element is written

/** An element as it's written: its kind, name, shape and place first, nothing at its default. */
function plainElement(element: Element): Record<string, unknown> {
  const entries = Object.entries(element).filter(([key, v]) => v !== null && v !== undefined && JSON.stringify(v) !== JSON.stringify(PLAIN[element.type][key]));
  const place = (key: string) => (FIRST.includes(key) ? FIRST.indexOf(key) : FIRST.length);
  return Object.fromEntries(entries.sort(([a], [b]) => place(a) - place(b)));
}

/** A copy's name: the original's with the next number nothing has ("ball 7" after "ball 6",
 * "red goal 2" after "red goal"). */
function copyName(name: string, taken: Set<string>): string {
  const [, base, number] = /^(.*?)\s*(\d*)$/.exec(name)!;
  for (let n = Number(number || 1) + 1; ; n++) if (!taken.has(`${base} ${n}`.trim())) return `${base} ${n}`.trim();
}

/** How far across an element is from its center. */
function reachOf(element: Element): number {
  if (element.type === "autonomous_line") return 0;
  if (element.type === "piece" || element.shape === "circle") return (element.diameter_in ?? 0) / 2;
  if (element.shape === "polygon") return Math.max(0, ...(element.points_in ?? []).map(([x, y]) => Math.hypot(x, y)));
  return Math.hypot(...(element.size_in ?? [0, 0])) / 2;
}

/** Where a copy of `element` goes: as near to where the element is as there's room for it, inside
 * the walls and an inch clear of every other, in steps of 6 in from there; with no such place, the
 * one with the most room. (A line, which nothing touches, goes beside itself.) */
export function copySpot(field: FieldConfig, element: Element): [number, number] {
  const [x, y] = element.pos_in;
  const half = (field.size_in ?? DEFAULTS.size_in).map((v) => v / 2);
  const reach = reachOf(element);
  const steps = (from: number, side: number): number[] => {
    const found: number[] = [];
    for (let k = Math.ceil((-side + reach + SPOT_GAP - from) / SPOT_STEP); from + k * SPOT_STEP <= side - reach - SPOT_GAP; k++) found.push(tidy(from + k * SPOT_STEP));
    return found;
  };
  const turn = (to: readonly number[]) => (Math.atan2(to[1] - y, to[0] - x) + 2 * Math.PI) % (2 * Math.PI);
  const away = (to: readonly number[]) => Math.hypot(to[0] - x, to[1] - y);
  const spots = steps(x, half[0])
    .flatMap((sx) => steps(y, half[1]).map((sy): [number, number] => [sx, sy]))
    .sort((a, b) => away(a) - away(b) || turn(a) - turn(b));
  const others = field.elements ?? [];
  if (element.type === "autonomous_line") {
    const h = ((element.heading_deg ?? DEFAULTS.line_heading_deg) * Math.PI) / 180;
    const beside = ([sx, sy]: readonly number[], line: AutonomousLine) => Math.abs(-(sx - line.pos_in[0]) * Math.sin(h) + (sy - line.pos_in[1]) * Math.cos(h));
    const lines = others.filter((e): e is AutonomousLine => e.type === "autonomous_line" && Math.abs(Math.sin((((e.heading_deg ?? DEFAULTS.line_heading_deg) * Math.PI) / 180) - h)) < 0.01);
    return spots.find((spot) => lines.every((line) => beside(spot, line) > SPOT_STEP / 2)) ?? [x, y];
  }
  let best: [number, number] = [x, y];
  let most = -Infinity;
  for (const spot of spots) {
    const room = Math.min(Infinity, ...others.map((e) => distanceTo(e, spot) - reach));
    if (room >= SPOT_GAP) return spot;
    if (room > most) [best, most] = [spot, room];
  }
  return best;
}

/** `element` copied into the field after element `after` (null: at the end): beside where it is
 * (`copySpot`), its path moved with it, and with a name of its own, the next number after the
 * original's. (One with no name has none, unless its number would be the name of one the robot
 * code changes.) `what`: what to say was done, from its name. */
export function pasteElementEdits(field: FieldConfig, element: Element, after: number | null, what: (label: string) => string): Arranged {
  const elements = field.elements ?? [];
  const index = after === null ? elements.length : after + 1;
  const taken = new Set([...elements.map((e) => e.name ?? ""), ...obstacleNames(elements).values()]);
  const pos_in = copySpot(field, element);
  const copy: Element = { ...element, pos_in, ...(element.name ? { name: taken.has(element.name) ? copyName(element.name, taken) : element.name } : {}) };
  if (copy.type === "obstacle" && copy.trajectory?.length) {
    const half = (field.size_in ?? DEFAULTS.size_in).map((v) => v / 2);
    const inside = (v: number, side: number) => tidy(Math.min(Math.max(v, 1 - side), side - 1));
    copy.trajectory = copy.trajectory.map(([t, px, py]) => [t, inside(px + pos_in[0] - element.pos_in[0], half[0]), inside(py + pos_in[1] - element.pos_in[1], half[1])]);
  }
  const list = listed(elements);
  list.splice(index, 0, { element: copy, from: null });
  const kept = keptNames(elements, list);
  const mine = kept.find(({ at }) => at === index);
  if (mine) copy.name = mine.name;
  const label = elementLabel({ ...field, elements: list.map((e) => e.element) }, index);
  return {
    edits: [...nameKept(kept, list), { location: `elements[${index}]`, op: "insert", value: plainElement(copy) }],
    select: index,
    done: `${what(label)}${keptText(elements, kept.filter(({ at }) => at !== index), list)}`,
  };
}

const SIZE_KEYS = { rect: "size_in", circle: "diameter_in", polygon: "points_in" } as const;

/** What an obstacle becoming `shape` is sized by: a circle as wide as the rectangle's narrower
 * side, or as the polygon at its nearest corner; a rectangle around the circle or the polygon
 * (about its center); a polygon of the rectangle's corners, or an octagon in the circle. */
function newSize(element: ObstacleConfig, shape: Outline): unknown {
  const round = (v: number) => Number(v.toFixed(3)) + 0; // (and never -0)
  const points = element.points_in ?? null;
  if (shape === "circle") {
    if (element.size_in) return Math.min(...element.size_in);
    return points ? round(2 * Math.min(...points.map(([x, y]) => Math.hypot(x, y)))) : 4;
  }
  if (shape === "rect") {
    if (element.diameter_in != null) return [element.diameter_in, element.diameter_in];
    if (!points) return [6, 6];
    return [round(2 * Math.max(...points.map(([x]) => Math.abs(x)))), round(2 * Math.max(...points.map(([, y]) => Math.abs(y))))];
  }
  if (element.size_in) {
    const [l, w] = element.size_in.map((v) => v / 2);
    return [
      [l, w],
      [-l, w],
      [-l, -w],
      [l, -w],
    ];
  }
  if (element.diameter_in != null) {
    const r = element.diameter_in / 2;
    return Array.from({ length: 8 }, (_, k) => [round(r * Math.cos((k * Math.PI) / 4)), round(r * Math.sin((k * Math.PI) / 4))]);
  }
  return NEW_POLYGON.map((p) => [...p]);
}

/** An obstacle's shape changed: the size the new shape needs written where the old one's was
 * (`newSize`), the others taken away, and the turn of a circle, which has none. A size of the
 * new shape's already there is kept. */
export function shapeEdits(field: FieldConfig, index: number, shape: Outline): ConfigEdit[] {
  const element = (field.elements ?? [])[index];
  if (!element || element.type !== "obstacle" || element.shape === shape) return [];
  const at = `elements[${index}]`;
  const edits: ConfigEdit[] = [set(`${at}.shape`, shape)];
  const target = SIZE_KEYS[shape];
  const written = Object.values(SIZE_KEYS).filter((key) => element[key] != null);
  let kept: string | null = target;
  if (element[target] == null) {
    // in the old size's place, if it's written
    const old = SIZE_KEYS[element.shape];
    kept = written.includes(old) ? old : (written[0] ?? null);
    if (kept) edits.push(rename(`${at}.${kept}`, target));
    edits.push(set(`${at}.${target}`, newSize(element, shape)));
  }
  for (const key of written) if (key !== target && key !== kept) edits.push(remove(`${at}.${key}`));
  if (shape === "circle" && element.heading_deg) edits.push(remove(`${at}.heading_deg`));
  return edits;
}

/** The obstacles (their places in the list) called `name` as vexsim::set_element finds them. */
function called(elements: readonly Element[], name: string): number[] {
  return [...obstacleNames(elements)].filter(([, other]) => other === name).map(([i]) => i);
}

/** An element's name changed (blank: none). An obstacle the robot code changes is found by its
 * name, with every other of that name, which it takes away and puts back with it: so it keeps a
 * name, shared with no obstacle that stays, nor with one that starts otherwise. A change that
 * would break that is refused (throws, saying why). */
export function nameEdits(field: FieldConfig, index: number, text: string): ConfigEdit[] {
  const elements = field.elements ?? [];
  const element = elements[index];
  const at = `elements[${index}].name`;
  const name = text.trim();
  if (element.type === "obstacle") {
    const label = elementLabel(field, index);
    if (element.changes && !name) throw new Error(`The robot code changes ${label}, which it finds by its name: it needs one.`);
    const after = elements.map((e, i) => (i === index ? { ...e, name: name || null } : e));
    const mine = obstacleNames(after).get(index)!;
    for (const i of called(after, mine)) {
      if (i === index) continue;
      const other = elements[i] as ObstacleConfig;
      if (element.changes && !other.changes) {
        throw new Error(`Another obstacle is called "${mine}" too, which the robot code doesn't change: ${label} is one it changes, and the obstacles of a name it changes all change.`);
      }
      if (!element.changes && other.changes) {
        throw new Error(`"${mine}" is the name of an obstacle the robot code changes (elements[${i}]): an obstacle that stays can't have it.`);
      }
      if (element.changes && (other.present ?? true) !== (element.present ?? true)) {
        throw new Error(`"${mine}" is the name of obstacles the robot code changes that are ${(other.present ?? true) ? "there" : "away"} at the start: ${label} isn't, and they come and go together.`);
      }
    }
  }
  if (!name) return element.name != null ? [remove(at)] : [];
  return name === element.name ? [] : [set(at, name)];
}

/** Whether an obstacle is there at the start, and with it every other of its name (the robot
 * code changes them together). One that isn't is one the robot code puts there, so it needs
 * `changes` first (else this throws, saying so). */
export function presentEdits(field: FieldConfig, index: number, present: boolean): ConfigEdit[] {
  const elements = field.elements ?? [];
  const element = elements[index] as ObstacleConfig;
  if (!present && !element.changes) {
    throw new Error(`${elementLabel(field, index)} can be away at the start only if the robot code puts it there: tick Changes first.`);
  }
  const together = element.changes ? called(elements, obstacleNames(elements).get(index)!) : [index];
  return together.flatMap((i) => defaultedEdits(`elements[${i}].present`, present, (elements[i] as ObstacleConfig).present ?? DEFAULTS.present, DEFAULTS.present));
}

/** Whether the robot code may change an obstacle (vexsim::set_element, by its name), and with
 * it every other of its name: they come and go together. One it changes needs a name; one that
 * isn't there at the start has to change (else this throws, saying so). */
export function changesEdits(field: FieldConfig, index: number, changes: boolean): ConfigEdit[] {
  const elements = field.elements ?? [];
  const element = elements[index] as ObstacleConfig;
  const label = elementLabel(field, index);
  const together = element.name ? called(elements, element.name) : [index];
  if (changes) {
    if (!element.name) throw new Error(`Give ${label} a name first: the robot code changes it by its name (vexsim::set_element).`);
    const present = element.present ?? DEFAULTS.present;
    const other = together.find((i) => ((elements[i] as ObstacleConfig).present ?? DEFAULTS.present) !== present);
    if (other !== undefined) {
      throw new Error(`Another obstacle called "${element.name}" (elements[${other}]) is ${present ? "away" : "there"} at the start: the obstacles of a name the robot code changes come and go together, so they start alike.`);
    }
  } else {
    const away = together.find((i) => (elements[i] as ObstacleConfig).present === false);
    if (away !== undefined) {
      const which = away === index ? label : `${elementLabel(field, away)}, of the same name,`;
      throw new Error(`${which} isn't there at the start, so the robot code must put it there: tick "At start" before unticking Changes.`);
    }
  }
  return together.flatMap((i) => defaultedEdits(`elements[${i}].changes`, changes, (elements[i] as ObstacleConfig).changes ?? DEFAULTS.changes, DEFAULTS.changes));
}

/** A color as the color box shows it: "#rrggbb" (lower case; "#abc" doubled), or null for none
 * or one it can't show (a name, say). */
export function colorHex(color: string | null | undefined): string | null {
  const hex = color?.trim().toLowerCase().match(/^#([0-9a-f]{3}|[0-9a-f]{6})$/)?.[1];
  if (!hex) return null;
  return `#${hex.length === 3 ? [...hex].map((c) => c + c).join("") : hex}`;
}

// --- a polygon's corners -----------------------------------------------------------------------

export type Corner = [number, number];

/** Why `points` can't be a polygon's corners (field.py's `convex_problem`), or null: three or
 * more, none twice in a row, going round a shape that never turns inward, once. */
export function convexProblem(points: readonly Corner[]): string | null {
  const n = points.length;
  if (n < 3) return "it needs three corners or more";
  const at = (k: number) => points[(k + n) % n];
  const turn = (k: number) => {
    const [[ax, ay], [bx, by], [cx, cy]] = [at(k - 1), at(k), at(k + 1)];
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  };
  for (let k = 0; k < n; k++) if (at(k)[0] === at(k + 1)[0] && at(k)[1] === at(k + 1)[1]) return `corners ${k + 1} and ${((k + 1) % n) + 1} are in one place`;
  let area = 0;
  points.forEach(([x, y], k) => (area += x * at(k + 1)[1] - at(k + 1)[0] * y));
  const size = Math.max(...points.flat().map(Math.abs));
  if (Math.abs(area) <= 1e-9 * size * size) return "it would have no area";
  for (let k = 0; k < n; k++) if (turn(k) * Math.sign(area) < -1e-9 * size * size) return `it would turn inward at corner ${k + 1}, and it has to be convex: a shape with a notch is two of them`;
  // (every turn the one way, but more than once round: a star)
  const around = points.reduce((sum, _, k) => {
    const [a, b] = [Math.atan2(at(k)[1] - at(k - 1)[1], at(k)[0] - at(k - 1)[0]), Math.atan2(at(k + 1)[1] - at(k)[1], at(k + 1)[0] - at(k)[0])];
    return sum + Math.abs(Math.atan2(Math.sin(b - a), Math.cos(b - a)));
  }, 0);
  return around > 2.5 * Math.PI ? "its edges would cross" : null;
}

/** A polygon's corners changed to `points`, by `edits`; throws, saying why, where they'd make
 * no convex shape. */
function corners(field: FieldConfig, index: number, points: readonly Corner[], edits: ConfigEdit[]): ConfigEdit[] {
  const problem = convexProblem(points);
  if (problem) throw new Error(`${elementLabel(field, index)}'s corners can't be that: ${problem}.`);
  return edits;
}

const cornersIn = (field: FieldConfig, index: number): Corner[] => ((field.elements ?? [])[index] as ObstacleConfig).points_in ?? [];

/** One number of one of a polygon's corners changed. */
export function cornerEdits(field: FieldConfig, index: number, corner: number, axis: number, value: number): ConfigEdit[] {
  const points = cornersIn(field, index);
  if (points[corner]?.[axis] === value) return [];
  const next = points.map((p, k): Corner => (k === corner ? (axis ? [p[0], value] : [value, p[1]]) : p));
  return corners(field, index, next, [set(`elements[${index}].points_in[${corner}][${axis}]`, value)]);
}

/** A corner added, halfway along the edge from the last back to the first (on it, so the shape
 * is as it was until the corner's moved). */
export function addCornerEdits(field: FieldConfig, index: number): ConfigEdit[] {
  const points = cornersIn(field, index);
  const [[ax, ay], [bx, by]] = [points[points.length - 1], points[0]];
  const exact: Corner = [(ax + bx) / 2, (ay + by) / 2];
  const round = exact.map((v) => Number(v.toFixed(6)) + 0) as Corner;
  const middle = convexProblem([...points, round]) ? exact : round; // (rounded, it can fall inside the edge)
  return corners(field, index, [...points, middle], [{ location: `elements[${index}].points_in`, op: "add", value: middle }]);
}

/** A corner taken away. */
export function removeCornerEdits(field: FieldConfig, index: number, corner: number): ConfigEdit[] {
  return corners(field, index, cornersIn(field, index).filter((_, k) => k !== corner), [remove(`elements[${index}].points_in[${corner}]`)]);
}

/** A number to a thousandth (never -0). */
function tidy(value: number): number {
  return Number(value.toFixed(3)) + 0;
}

// --- a scripted path ---------------------------------------------------------------------------

/** A point of an obstacle's path (`trajectory`): seconds into the run, and where it is then. */
export type WayPoint = [number, number, number];

/** A path's point one step on: a second after the last, as far on again as its last step went
 * (from the start alone: 12 in, toward the field's middle), but inside the walls. */
export function nextWayPoint(field: FieldConfig, element: ObstacleConfig): WayPoint {
  const path = element.trajectory ?? [];
  const from: WayPoint = [0, element.pos_in[0], element.pos_in[1]];
  const [a, b] = [from, ...path].slice(-2) as [WayPoint, WayPoint | undefined];
  const size = field.size_in ?? DEFAULTS.size_in;
  const inside = (v: number, side: number) => Math.min(Math.max(v, 1 - side / 2), side / 2 - 1);
  if (!b) {
    const away = Math.hypot(a[1], a[2]);
    const [dx, dy] = away > 12 ? [(-12 * a[1]) / away, (-12 * a[2]) / away] : [12, 0];
    return [1, tidy(inside(a[1] + dx, size[0])), tidy(inside(a[2] + dy, size[1]))];
  }
  return [tidy(b[0] + 1), tidy(inside(2 * b[1] - a[1], size[0])), tidy(inside(2 * b[2] - a[2], size[1]))];
}

/** A point added to an obstacle's path (its first makes the path). One on a path is there for
 * the sensors alone, so a solid obstacle has to stop being one first (else this throws). */
export function addWayPointEdits(field: FieldConfig, index: number): ConfigEdit[] {
  const element = (field.elements ?? [])[index] as ObstacleConfig;
  if (element.solid ?? DEFAULTS.solid) throw new Error(`${elementLabel(field, index)} is solid, and only the sensors can meet one on a path: untick Solid first.`);
  return [{ location: `elements[${index}].trajectory`, op: "add", value: nextWayPoint(field, element) }];
}

/** One number of one of a path's points changed: a time stays between the ones beside it. */
export function wayPointEdits(field: FieldConfig, index: number, point: number, axis: number, value: number): ConfigEdit[] {
  const path = ((field.elements ?? [])[index] as ObstacleConfig).trajectory ?? [];
  if (path[point]?.[axis] === value) return [];
  if (axis === 0) {
    const [before, after] = [path[point - 1]?.[0] ?? 0, path[point + 1]?.[0] ?? Infinity];
    if (!(value > before && value < after)) {
      throw new Error(`Point ${point + 1}'s time is after ${shown(before)} s${after === Infinity ? "" : ` and before ${shown(after)} s`}: a path's times go up.`);
    }
  }
  return [set(`elements[${index}].trajectory[${point}][${axis}]`, value)];
}

/** A path's point taken away (the path with the last one). */
export function removeWayPointEdits(field: FieldConfig, index: number, point: number): ConfigEdit[] {
  const path = ((field.elements ?? [])[index] as ObstacleConfig).trajectory ?? [];
  if (point >= path.length) return [];
  return [remove(`elements[${index}].trajectory${path.length === 1 ? "" : `[${point}]`}`)];
}

/** Whether an obstacle is solid. One on a path can't be (else this throws, saying so). */
export function solidEdits(field: FieldConfig, index: number, solid: boolean): ConfigEdit[] {
  const element = (field.elements ?? [])[index] as ObstacleConfig;
  if (solid && element.trajectory?.length) throw new Error(`${elementLabel(field, index)} is on a path, and only the sensors can meet one that is: take its path away first.`);
  return defaultedEdits(`elements[${index}].solid`, solid, element.solid ?? DEFAULTS.solid, DEFAULTS.solid);
}

/** A word typed for a key that can be left out (blank: none). */
export function wordEdits(location: string, current: string | null | undefined, text: string): ConfigEdit[] {
  return defaultedEdits(location, text.trim() || null, current ?? null, null);
}

/** An element's color picked ("#rrggbb"), or taken away (null: the viewer's own color). */
export function colorEdits(location: string, current: string | null | undefined, hex: string | null): ConfigEdit[] {
  if (hex === null) return current != null ? [remove(location)] : [];
  const picked = hex.toLowerCase();
  if (!colorHex(picked)) throw new Error(`A color is written "#rrggbb": "${hex}" isn't one.`);
  return current === picked ? [] : [set(location, picked)];
}

// --- pushes ------------------------------------------------------------------------------------

/** The pushes a field gets with Add: one shove, the rest of it at its defaults. */
export const NEW_PUSHES = { count: 1 };

/** What the pushes do, in a few words: "4 shoves of 4 in, at random from 3 s to 15 s into the run". */
export function describePushes(pushes: PushesConfig): string {
  const distance = pushes.distance_in ?? DEFAULTS.distance_in;
  const after = pushes.after_s ?? DEFAULTS.after_s;
  const within = pushes.within_s ?? DEFAULTS.within_s;
  const many = pushes.count === 1 ? "1 shove" : `${pushes.count} shoves`;
  return `${many} of ${shown(distance)} in, at random from ${shown(after)} s to ${shown(after + within)} s into the run`;
}

/** Other robots' pushes, added (`on`) or taken away. */
export function pushesEdits(field: FieldConfig, on: boolean): ConfigEdit[] {
  if (on) return field.pushes ? [] : [set("pushes", { ...NEW_PUSHES })];
  return field.pushes ? [remove("pushes")] : [];
}
