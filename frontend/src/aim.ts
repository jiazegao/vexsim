// What a change in the autonomous maker is made on, found again when it's made. A change names
// what it's made on by its place in the route as the maker showed it: a step (steps[3]), a path's
// point (steps[3].ramsete[1]), a header (functions[1]). The maker makes its changes one after
// another (RouteEditor's queue), so by the time one is made, the ones ahead of it may have moved
// what it names: a step taken out moves each one after it up a place, and a change made by the
// old place would be made on whatever moved into it. So each place is worked out again when the
// change is made: through the maker's own changes since the route was shown, which say where
// each step went; or, where the text has changed some other way since (typed, undone, read from
// the file again), by finding the step written just as it was. A change whose step (or point,
// or header) has gone is refused, saying so, rather than made on whatever is in its place now.

import type { RouteData, RouteEdit, RouteStepData } from "./protocol";

/** A route's text and the route its check read in it (null: it doesn't read): the one the maker
 * showed when a change was asked for, or the one the change is made on. */
export interface Version {
  text: string;
  route: RouteData | null;
}

/** One of the maker's own changes: its edits, as they were written, on the text `from`, which
 * they made `to`. */
export interface Made {
  from: string;
  to: string;
  edits: readonly RouteEdit[];
}

/** What a change was aimed at, in the route as it is when the change is made (`aimAt`). */
export interface Aim {
  /** The route as the changes ahead of this one left it (null: its text doesn't read). */
  now: RouteData | null;
  /** `location`, a place in the route as it was shown, in the route now: the same step's place
   * (the same point's, the same header's), wherever the changes since have moved it. Throws,
   * saying why, if it has gone. */
  place(location: string): string;
  /** Where step `index` (as shown) is now: `place`'s index. */
  step(index: number): number;
  /** Where a step put in after step `index` (as shown) goes now: after it, and after the steps
   * put in after it since, so steps added one after another go in the order they were added
   * (null: after the last). Throws, saying why, if step `index` has changed or gone other than
   * by the maker's own changes. */
  after(index: number | null): number;
}

/** A location's parts, as the server has them (configs.parse_location): keys and list indices. */
export type Path = (string | number)[];

export function parseLocation(location: string): Path {
  const path: Path = [];
  for (const [, name, index, quoted] of location.matchAll(/([^.[\]"]+)|\[(\d+)\]|\["([^"]+)"\]/g)) path.push(index !== undefined ? Number(index) : (name ?? quoted));
  return path;
}

export function formatLocation(path: Path): string {
  return path.map((part, i) => (typeof part === "number" ? `[${part}]` : /^[^.[\]"]+$/.test(part) ? `${i ? "." : ""}${part}` : `["${part}"]`)).join("");
}

/** Where what a change was aimed at is in the route as it is `now`, the change asked for when the
 * maker showed `shown` (null: nothing yet, as a route opens). `made`: the maker's own changes,
 * oldest first. */
export function aimAt(shown: Version | null, now: Version, made: readonly Made[]): Aim {
  const seen = shown?.route ?? null;
  // the maker's own edits since it was shown, in order (null: the text changed some other way)
  const since = !shown || !seen || shown.text === now.text ? [] : between(made, shown.text, now.text);
  const unchanged = since !== null && since.length === 0;

  const place = (location: string): string => {
    const path = parseLocation(location);
    if (unchanged || !seen || !path.some((part) => typeof part === "number")) return location;
    let at: Path | null = path;
    if (since) {
      for (const edit of since) {
        at = itemAfter(at, edit);
        if (!at) throw new Error(`${what(path, seen)} was taken out by a change made just before, so the change to it wasn't made.`);
      }
    } else {
      at = found(path, seen, now.route);
    }
    return at.every((part, i) => part === path[i]) ? location : formatLocation(at);
  };
  const step = (index: number) => parseLocation(place(`steps[${index}]`))[1] as number;
  const after = (index: number | null): number => {
    if (index === null) return now.route?.steps.length ?? seen?.steps.length ?? 0;
    if (unchanged || !seen) return index + 1;
    if (!since) return step(index) + 1;
    // step `index` is at `anchor`, and `run` steps put in after it since are just after it
    let anchor = index;
    let run = 0;
    for (const edit of since) {
      const listed = listEdit(edit);
      if (!listed || listed.list.length !== 1 || listed.list[0] !== "steps") continue;
      const k = listed.index;
      if (edit.op === "move" && k === anchor) {
        anchor = edit.value as number; // (what was put in after it stays where it was)
        run = 0;
        continue;
      }
      if (edit.op !== "insert") {
        // taken out of its place: the step before it is what this goes after, where it was the anchor
        if (k <= anchor) anchor -= 1;
        else if (k <= anchor + run) run -= 1;
      }
      if (edit.op !== "remove") {
        const to = edit.op === "insert" ? k : (edit.value as number);
        if (to <= anchor) anchor += 1;
        else if (to <= anchor + 1 + run) run += 1;
      }
    }
    return anchor + 1 + run;
  };
  return { now: now.route, place, step, after };
}

/** `edits`, made on the route as it was shown, as they're made on the route now: each place
 * worked out again, and a move made as far from where its item is now as it was to go from where
 * it was. (Edits in one change don't move each other's steps, as the maker makes them.) Throws,
 * saying why, if what one is made on has gone. */
export function aimed(edits: readonly RouteEdit[], at: Aim): RouteEdit[] {
  return edits.map((edit) => {
    const location = at.place(edit.location);
    if (edit.op !== "move" || typeof edit.value !== "number" || location === edit.location) return { ...edit, location };
    const from = parseLocation(edit.location).at(-1) as number;
    const to = parseLocation(location).at(-1) as number;
    return { ...edit, location, value: to + (edit.value - from) };
  });
}

/** The maker's own changes' edits that took the text `from` to `to`, in order; null if it got
 * there some other way too (typed, undone, read from the file again). */
function between(made: readonly Made[], from: string, to: string): RouteEdit[] | null {
  const found: RouteEdit[] = [];
  for (let i = made.length - 1, at = to; at !== from; i--) {
    if (i < 0 || made[i].to !== at) return null;
    found.unshift(...made[i].edits);
    at = made[i].from;
  }
  return found;
}

/** The list an edit puts an item in, takes one out of or moves one in, and the item's index. */
function listEdit(edit: RouteEdit): { list: Path; index: number } | null {
  if (edit.op !== "insert" && edit.op !== "remove" && edit.op !== "move") return null;
  const path = parseLocation(edit.location);
  const index = path.at(-1);
  if (typeof index !== "number" || (edit.op === "move" && typeof edit.value !== "number")) return null; // (a key taken out)
  return { list: path.slice(0, -1), index };
}

/** Where the item at `path` is after `edit` (made on the text it was in): moved along its list by
 * an item put in, taken out or moved ahead of it (or of the step it's in); null if the edit took
 * it out (or the step it's in). */
function itemAfter(path: Path, edit: RouteEdit): Path | null {
  const listed = listEdit(edit);
  if (!listed) return path;
  const { list, index: k } = listed;
  const inList = path.length > list.length && typeof path[list.length] === "number" && list.every((part, i) => path[i] === part);
  if (!inList) return path;
  const n = path[list.length] as number;
  const takenOut = (i: number) => (i > k ? i - 1 : i);
  const putIn = (i: number, at: number) => (i >= at ? i + 1 : i);
  let moved: number | null;
  if (edit.op === "insert") moved = putIn(n, k);
  else if (edit.op === "remove") moved = n === k ? null : takenOut(n);
  else moved = n === k ? (edit.value as number) : putIn(takenOut(n), edit.value as number);
  return moved === null ? null : [...list, moved, ...path.slice(list.length + 1)];
}

/** `path` in the route `now`, found again some other way than through the maker's own changes:
 * its step, written just as it was when `seen` was shown (a header, by its name). */
function found(path: Path, seen: RouteData, now: RouteData | null): Path {
  const [head, k] = path;
  if (typeof k !== "number" || (head !== "steps" && head !== "functions")) return path; // (start[1]: always there)
  if (!now) throw new Error(`${what(path, seen)} can't be found in the route as it is now, which doesn't read, so the change to it wasn't made.`);
  if (head === "functions") {
    const at = now.functions.indexOf(seen.functions[k]);
    if (at < 0) throw new Error(`${what(path, seen)} isn't in the route's functions any more, so the change to it wasn't made.`);
    return ["functions", at, ...path.slice(2)];
  }
  if (k >= seen.steps.length) return ["steps", now.steps.length + k - seen.steps.length, ...path.slice(2)]; // (after the last)
  const written = writtenAs(seen.steps[k]);
  const alike = seen.steps.map(writtenAs).flatMap((other, i) => (other === written ? [i] : []));
  const there = now.steps.map(writtenAs).flatMap((other, i) => (other === written ? [i] : []));
  if (!there.length) throw new Error(`${what(path, seen)} has changed or gone since it was shown, so the change to it wasn't made: make it again if you still mean to.`);
  if (there.length !== alike.length) throw new Error(`${what(path, seen)} can't be told from another step written just like it now, so the change to it wasn't made: make it again if you still mean to.`);
  return ["steps", there[alike.indexOf(k)], ...path.slice(2)];
}

/** A step as its check read it, its keys in order: two steps alike are written alike. */
function writtenAs(step: RouteStepData): string {
  return JSON.stringify(step, (_, value: unknown) => (value && typeof value === "object" && !Array.isArray(value) ? Object.fromEntries(Object.entries(value).sort(([a], [b]) => (a < b ? -1 : a > b ? 1 : 0))) : value));
}

/** What a place is, as the maker shows it: "Step 3", "Point 2 of step 3", a header's path. */
function what(path: Path, seen: RouteData): string {
  const [head, k, , point] = path;
  if (head === "functions" && typeof k === "number") return seen.functions[k] ?? formatLocation(path);
  if (head !== "steps" || typeof k !== "number") return formatLocation(path);
  return typeof point === "number" ? `Point ${point + 1} of step ${k + 1}` : `Step ${k + 1}`;
}
