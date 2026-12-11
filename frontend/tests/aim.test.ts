import { describe, expect, it } from "vitest";
import type { Made, Version } from "../src/aim";
import { aimAt, aimed, formatLocation, parseLocation } from "../src/aim";
import type { RouteData, RouteEdit, RouteStepData } from "../src/protocol";

// A route of waits, each step told apart by how long it waits (wait 0 is the first), and a path
// with three points; the maker's changes to it as the server would make them
const wait = (ms: number, more: Partial<RouteStepData> = {}): RouteStepData => ({
  kind: "wait",
  target: [ms],
  timeout: null,
  side: null,
  options: {},
  function: null,
  args: {},
  label: `wait ${ms}`,
  ...more,
});
const path = (...points: number[]): RouteStepData => ({ ...wait(0), kind: "ramsete", target: points, label: "path" });
const route = (steps: RouteStepData[], functions: string[] = []): RouteData => ({ name: "Test", start: [0, 0, 0], robot: null, field: null, functions, steps });
/** A version of the route: its text named for what it holds (as the maker has it, the text is
 * the route's own; here any text that tells the versions apart). */
const version = (name: string, steps: RouteStepData[], functions: string[] = []): Version => ({ text: name, route: route(steps, functions) });
const waits = (...ms: number[]) => ms.map((m) => wait(m));
const made = (from: Version, to: Version, ...edits: RouteEdit[]): Made => ({ from: from.text, to: to.text, edits });

describe("a change's places, worked out again when it's made", () => {
  it("reads and writes places as the server has them", () => {
    expect(parseLocation("steps[3].ramsete[1][0]")).toEqual(["steps", 3, "ramsete", 1, 0]);
    expect(parseLocation('drive["k S"]')).toEqual(["drive", "k S"]);
    expect(formatLocation(["steps", 3, "ramsete", 1, 0])).toBe("steps[3].ramsete[1][0]");
    expect(formatLocation(["functions", 0])).toBe("functions[0]");
  });

  it("leaves them as they are where the route is as it was shown, or nothing was shown", () => {
    const shown = version("A", waits(0, 1, 2));
    expect(aimAt(shown, shown, []).place("steps[2].wait")).toBe("steps[2].wait");
    expect(aimAt(null, version("B", waits(5)), []).place("steps[0]")).toBe("steps[0]");
    expect(aimAt(shown, shown, []).after(1)).toBe(2);
    expect(aimAt(shown, version("B", waits(0, 1, 2, 3)), []).after(null)).toBe(4); // after the last, as it is now
  });

  it("finds a step after one ahead of it is taken out; one taken out itself is refused", () => {
    const shown = version("six", waits(0, 1, 2, 3, 4, 5));
    const now = version("five", waits(0, 2, 3, 4, 5));
    const aim = aimAt(shown, now, [made(shown, now, { op: "remove", location: "steps[1]" })]);
    expect(aim.step(4)).toBe(3); // wait 4: one place up
    expect(aim.step(0)).toBe(0);
    expect(() => aim.step(1)).toThrow("Step 2 was taken out by a change made just before, so the change to it wasn't made.");
    expect(aimed([{ op: "set", location: "steps[5].wait", value: 50 }], aim)).toEqual([{ op: "set", location: "steps[4].wait", value: 50 }]);
  });

  it("moves a step one place on from where the change ahead of it moved it to", () => {
    const shown = version("A", waits(0, 1, 2, 3));
    const now = version("B", waits(0, 2, 1, 3));
    const aim = aimAt(shown, now, [made(shown, now, { op: "move", location: "steps[1]", value: 2 })]);
    expect(aim.step(1)).toBe(2);
    expect(aim.step(2)).toBe(1);
    expect(aimed([{ op: "move", location: "steps[1]", value: 2 }], aim)).toEqual([{ op: "move", location: "steps[2]", value: 3 }]);
    // through several of the maker's changes, one after another
    const later = version("C", waits(0, 2, 3, 1));
    const two = aimAt(shown, later, [made(shown, now, { op: "move", location: "steps[1]", value: 2 }), made(now, later, { op: "move", location: "steps[2]", value: 3 })]);
    expect([0, 1, 2, 3].map((i) => two.step(i))).toEqual([0, 3, 1, 2]);
  });

  it("puts a step added after another after the ones added there just before it, in the order they were added", () => {
    const shown = version("A", waits(0, 1, 2));
    const one = version("B", waits(0, 1, 10, 2));
    const two = version("C", waits(0, 1, 10, 11, 2));
    const first = made(shown, one, { op: "insert", location: "steps[2]", value: { wait: 10 } });
    const second = made(one, two, { op: "insert", location: "steps[3]", value: { wait: 11 } });
    expect(aimAt(shown, one, [first]).after(1)).toBe(3);
    expect(aimAt(shown, two, [first, second]).after(1)).toBe(4);
    expect(aimAt(shown, two, [first, second]).after(0)).toBe(1); // (before them)
    expect(aimAt(shown, two, [first, second]).after(2)).toBe(5);
    // the step it goes after moved since: after it where it is
    const moved = version("D", waits(0, 2, 1));
    expect(aimAt(shown, moved, [made(shown, moved, { op: "move", location: "steps[1]", value: 2 })]).after(1)).toBe(3);
    // or taken out: where it was
    const gone = version("E", waits(0, 2));
    expect(aimAt(shown, gone, [made(shown, gone, { op: "remove", location: "steps[1]" })]).after(1)).toBe(1);
  });

  it("finds a path's point after another of its points, or a step ahead of its own, is taken out", () => {
    const shown = version("A", [wait(0), path(1, 1, 2, 2, 3, 3)]);
    const now = version("B", [path(1, 1, 3, 3)]);
    const edits: RouteEdit[] = [
      { op: "remove", location: "steps[1].ramsete[1]" },
      { op: "remove", location: "steps[0]" },
    ];
    const aim = aimAt(shown, now, [made(shown, now, ...edits)]);
    expect(aim.place("steps[1].ramsete[2][0]")).toBe("steps[0].ramsete[1][0]");
    expect(() => aim.place("steps[1].ramsete[1][1]")).toThrow("Point 2 of step 2 was taken out by a change made just before");
    // a point put in before it moves it on; a change made on it is made there (a move, as far)
    const added = version("C", [wait(0), path(1, 1, 5, 5, 2, 2, 3, 3)]);
    const put = aimAt(shown, added, [made(shown, added, { op: "insert", location: "steps[1].ramsete[1]", value: [5, 5] })]);
    expect(aimed([{ op: "move", location: "steps[1].ramsete[1]", value: 2 }], put)).toEqual([{ op: "move", location: "steps[1].ramsete[2]", value: 3 }]);
    expect(aimed([{ op: "insert", location: "steps[1].ramsete[1]", value: [6, 6] }], put)).toEqual([{ op: "insert", location: "steps[1].ramsete[2]", value: [6, 6] }]);
  });

  it("finds a header by its place after another is taken out of the list, or by its name", () => {
    const shown = version("A", [], ["a.hpp", "b.hpp", "c.hpp"]);
    const now = version("B", [], ["b.hpp", "c.hpp"]);
    const aim = aimAt(shown, now, [made(shown, now, { op: "remove", location: "functions[0]" })]);
    expect(aimed([{ op: "remove", location: "functions[1]" }], aim)).toEqual([{ op: "remove", location: "functions[0]" }]);
    expect(() => aim.place("functions[0]")).toThrow("a.hpp was taken out by a change made just before");
    // the list changed in the text: by its name
    const typed = version("typed", [], ["c.hpp", "b.hpp"]);
    const found = aimAt(shown, typed, [made(shown, now, { op: "remove", location: "functions[0]" })]);
    expect(found.place("functions[1]")).toBe("functions[1]");
    expect(found.place("functions[2]")).toBe("functions[0]");
    expect(() => found.place("functions[0]")).toThrow("a.hpp isn't in the route's functions any more, so the change to it wasn't made.");
  });

  it("finds a step written just as it was where the text changed some other way, and refuses one that changed", () => {
    const shown = version("A", waits(0, 1, 2, 3));
    // a step typed in ahead of them (not the maker's change): each found where it is now
    const typed = version("typed", waits(9, 0, 1, 2, 3));
    const aim = aimAt(shown, typed, [made(shown, version("other", waits(0)), { op: "remove", location: "steps[1]" })]);
    expect([0, 1, 2, 3].map((i) => aim.step(i))).toEqual([1, 2, 3, 4]);
    expect(aim.after(1)).toBe(3);
    expect(aimed([{ op: "move", location: "steps[2]", value: 3 }], aim)).toEqual([{ op: "move", location: "steps[3]", value: 4 }]);
    // one changed since it was shown (its keys in another order are the same step)
    const changed = version("changed", [wait(0), wait(1, { timeout: 500 }), wait(2), wait(3)]);
    expect(() => aimAt(shown, changed, []).step(1)).toThrow("Step 2 has changed or gone since it was shown, so the change to it wasn't made: make it again if you still mean to.");
    expect(() => aimAt(shown, changed, []).after(1)).toThrow("Step 2 has changed or gone");
    const reordered = version("reordered", [wait(0), { ...wait(1), label: "wait 1", kind: "wait", target: [1] }, wait(2), wait(3)].map((s) => Object.fromEntries(Object.entries(s).reverse()) as unknown as RouteStepData));
    expect(aimAt(shown, reordered, []).step(1)).toBe(1);
    // the route doesn't read now
    expect(() => aimAt(shown, { text: "broken", route: null }, []).step(1)).toThrow("Step 2 can't be found in the route as it is now, which doesn't read");
    expect(aimAt(shown, { text: "broken", route: null }, []).place("start[1]")).toBe("start[1]");
  });

  it("tells steps written alike apart by their order while they're all there, and refuses when one has gone", () => {
    const shown = version("A", waits(0, 5, 1, 5));
    const typed = version("typed", waits(9, 0, 5, 1, 5));
    expect(aimAt(shown, typed, []).step(3)).toBe(4);
    expect(aimAt(shown, typed, []).step(1)).toBe(2);
    const one = version("one", waits(0, 1, 5));
    expect(() => aimAt(shown, one, []).step(3)).toThrow("Step 4 can't be told from another step written just like it now");
    // through the maker's own changes, the one taken out is told from the other
    const removed = version("removed", waits(0, 1, 5));
    expect(() => aimAt(shown, removed, [made(shown, removed, { op: "remove", location: "steps[1]" })]).step(1)).toThrow("Step 2 was taken out");
    expect(aimAt(shown, removed, [made(shown, removed, { op: "remove", location: "steps[1]" })]).step(3)).toBe(2);
  });
});
