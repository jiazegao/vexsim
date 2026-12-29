import { describe, expect, it } from "vitest";
import type { Layers, Picture, Shape } from "../src/draw";
import type { Moment } from "../src/fieldwords";
import { fieldWords } from "../src/fieldwords";
import type { FrameMessage } from "../src/protocol";

const LAYERS: Layers = { trails: true, estimate: true, beams: true, forces: true, drawings: true };
const NO_PATH = { xs: [], ys: [], length: 0 };
const LIVE: Moment = { kind: "live", state: "paused", t: 3.2, end: null };

const post = (name: string, x: number, y: number, solid = true) => ({ shape: "circle" as const, name, x, y, radius: 3, color: null, solid });
const box = (name: string, [x0, y0, x1, y1]: number[]) => ({
  shape: "polygon" as const,
  name,
  points: [[x0, y0], [x1, y0], [x1, y1], [x0, y1]] as [number, number][],
  color: null,
  solid: true,
});

/** An 18 x 18 in robot on a 144 in field with these elements. */
function scene(obstacles: Shape["field"]["obstacles"] = [], more: Partial<Shape["field"]> = {}, sensors: Shape["robot"]["sensors"] = []): Shape {
  return { robot: { name: "bot", footprint: [18, 18], wheels: [], sensors, mechanisms: [] }, field: { name: "field", size: [144, 144], obstacles, pieces: [], ...more } };
}

function frame(pose: [number, number, number], more: Partial<FrameMessage> = {}): FrameMessage {
  return { type: "frame", t: 3.2, phase: "autonomous", state: "paused", pose, estimate: null, speed_in_s: 0, wheels: [], distance: {}, pieces: [], contacts: [], ...more } as FrameMessage;
}

const picture = (shape: Shape | null, now: FrameMessage | null, more: Partial<Picture> = {}): Picture => ({ scene: shape, frame: now, overlay: null, truth: NO_PATH, estimate: NO_PATH, ...more });
const words = (shape: Shape, now: FrameMessage, more: Partial<Picture> = {}, layers = LAYERS) => fieldWords(picture(shape, now, more), layers, LIVE);
/** The sentence about one thing, by how it begins. */
const said = (all: string[], start: string) => all.find((sentence) => sentence.startsWith(start));

describe("the field in words", () => {
  it("says when, where the robot is and which way it faces, on the field as it's drawn", () => {
    const [when, where] = words(scene(), frame([33.3, 1.14, 180]));
    expect(when).toBe("The run is paused, at 3.20 s, in autonomous.");
    expect(where).toBe("The robot is at x 33.3, y 1.1 in, on the field's right side, facing left (180°), standing still.");
    const at = (pose: [number, number, number], speed = 0) => words(scene(), frame(pose, { speed_in_s: speed }))[1];
    expect(at([0, 0, 0], 41.6)).toContain("in the middle of the field, facing right (0°), moving at 42 in/s");
    expect(at([-60, 60, -46])).toContain("in the field's top left, facing down and to the right (314°)");
    expect(at([3, -55, 90])).toContain("on the field's bottom side, facing up (90°)");
    expect(at([0, 0, 359.8])).toContain("facing right (0°)");
  });

  it("says of what moment it is: a run's, a recording's, before any, or a real robot's log's", () => {
    const now = frame([0, 0, 0], { phase: "opcontrol" });
    const when = (moment: Moment, drawn: Picture = picture(scene(), now)) => fieldWords(drawn, LAYERS, moment)[0];
    expect(when({ ...LIVE, state: "running" })).toBe("The run is going, at 3.20 s, in driver control.");
    expect(when({ kind: "recording", state: null, t: 3.2, end: 15 })).toBe("The recorded run at 3.20 s of 15.00 s, in driver control.");
    expect(when(LIVE, picture(scene(), frame([0, 0, 0], { phase: "initialize" })))).toBe("The run is paused, at 3.20 s, while its program starts (initialize).");
    expect(when({ ...LIVE, state: "stopped" }, picture(scene(), frame([0, 0, 0], { phase: "done" })))).toBe("The run has ended, at 3.20 s.");
    const none = picture(scene(), null);
    expect(when({ kind: "live", state: "building", t: null, end: null }, none)).toBe("A run is starting.");
    expect(when({ kind: "live", state: "error", t: null, end: null }, none)).toBe("The run couldn't start.");
    expect(fieldWords(picture(null, null), LAYERS, { kind: "preview", state: null, t: null, end: null })).toEqual(["The field is empty: no robot is picked."]);
    const log: Moment = { kind: "log", state: null, t: 2, end: null };
    expect(fieldWords({ ...none, logged: [10, 0, 90] }, LAYERS, log).slice(0, 2)).toEqual([
      "A real robot's log at 2.00 s: what its code thought, not where it was.",
      "Its code thought it was at x 10.0, y 0.0 in, in the middle of the field, facing up (90°).",
    ]);
    expect(fieldWords(none, LAYERS, { ...log, t: null })).toEqual(["A real robot's log, which hasn't begun: it starts with the run beside it."]);
  });

  it("says where its code thinks it is, against where it is", () => {
    const thinks = (estimate: [number, number, number] | null, pose: [number, number, number] = [0, 0, 90]) => words(scene(), frame(pose, { estimate }))[2];
    expect(thinks(null)).toBe("Its code hasn't said where it thinks it is.");
    expect(thinks([0.2, 0.1, 90.4])).toBe("Its code thinks it's there too, to within 0.2 in and 0.4°.");
    expect(thinks([0, 0, 90])).toBe("Its code thinks it's there too, to within 0.1 in and 0.1°.");
    expect(thinks([-3, 0, 90])).toBe("Its code thinks it's 3.0 in to the left of there, facing the same way.");
    expect(thinks([2, 2, 86])).toBe("Its code thinks it's 2.8 in up and to the right of there, facing 4.0° further to its right.");
    expect(thinks([0, -5, -178], [0, 0, 179])).toBe("Its code thinks it's 5.0 in below there, facing 3.0° further to its left.");
    expect(thinks([0, 0.1, 95])).toBe("Its code thinks it's there, facing 5.0° further to its left.");
  });

  it("names what's near the robot, the nearest first, by where it is from the robot", () => {
    // facing up at (0, 0): its edges are 9 in from its middle
    const near = (elements: Shape["field"]["obstacles"], pose: [number, number, number] = [0, 0, 90], more: Partial<Picture> = {}) => said(words(scene(elements), frame(pose), more), "N");
    expect(near([post("red goal", 0, 20), post("blue goal", -17, 0), post("loader", 0, -60)])).toBe("Near it: blue goal (5 in to its left) and red goal (8 in ahead of it).");
    expect(near([post("goal", 12.1, 0)])).toBe("Near it: goal (touching it, to its right).");
    expect(near([post("pin", 2, 2, false)])).toBe("Near it: pin (under it).");
    // a long element by its nearest part, however far its corners are; and one it reaches across
    expect(near([box("barrier", [-60, 21, 60, 24])])).toBe("Near it: barrier (12 in ahead of it).");
    expect(near([box("bump", [-60, -1, 60, 1])])).toContain("bump (touching it");
    // an element of several parts, once
    expect(near([post("goal", 0, 20), post("goal", 0, 24)])).toBe("Near it: goal (8 in ahead of it).");
    // the walls, from the robot too: at the right wall, facing it
    expect(near([], [60, 0, 0])).toBe("Near it: the right wall (3 in ahead of it).");
    expect(near([], [0, 0, 0])).toBe("Nothing is within 24 in of it. The nearest: the left wall (63 in behind it).");
    // the first few, and how many more
    const many = [14, 15, 16, 17, 18, 19].map((x, i) => post(`pin ${i}`, x, 0));
    expect(near(many)).toBe("Near it: pin 0 (2 in to its right), pin 1 (3 in to its right), pin 2 (4 in to its right), pin 3 (5 in to its right) and 2 more within 24 in.");
    const pieces = scene([], { pieces: [{ radius: 2, color: null }] });
    expect(said(words(pieces, frame([0, 0, 90], { pieces: [[0, -16]] })), "Near")).toBe("Near it: a game piece (5 in behind it).");
  });

  it("says which elements its code has taken off the field, or put on it", () => {
    const field = scene([post("pin 1", 40, 0), post("pin 2", 40, 10), post("pin 2", 40, 12), post("goal", 40, 40)], { off_field: [post("scored pin", 40, 40), post("scored cup", 40, 41)] });
    const about = (off: string[] | null) => words(field, frame([0, 0, 0], { off_field: off })).filter((sentence) => /field since|on it since/.test(sentence));
    expect(about(["scored pin", "scored cup"])).toEqual([]); // as it was at the start
    expect(about(null)).toEqual([]);
    expect(about(["pin 1", "pin 2", "scored cup"])).toEqual(["Gone from the field since the start: pin 1 and pin 2.", "Put on it since: scored pin."]);
    // one that's gone isn't near the robot
    expect(said(words(field, frame([20, 0, 0], { off_field: ["pin 1"] })), "Near")).not.toContain("pin 1");
  });

  it("says what the key's layers show, and which are off", () => {
    const sensors = [
      { kind: "distance", port: 1, x: 9, y: 0, heading: 0 },
      { kind: "distance", port: 2, x: 0, y: 9, heading: 90 },
      { kind: "distance", port: 3, x: 0, y: -9, heading: -90 },
    ] as Shape["robot"]["sensors"];
    const now = frame([0, 0, 0], { distance: { 1: 508, 2: null, 3: 254 }, sensor_use: { 1: "used", 3: "low_confidence" }, wheels: [[0, 0, 0, 0.4, 0], [0, 0, 0, 1, 0]] });
    const more: Partial<Picture> = {
      truth: { xs: [0, 10, 10, 99], ys: [0, 0, 5, 99], length: 3 },
      overlay: { type: "overlay", path: null, target: [20, 20, null] },
      drawings: { mcl: [["text", 0, 0, "x"]] as never, empty: [] },
      ghosts: [{ label: "yesterday's", dash: [], robot: scene().robot, pose: [-4, 0, 0], path: NO_PATH }],
    };
    const all = words(scene([], {}, sensors), now, more);
    expect(all.slice(4)).toEqual([
      "1 of its 2 wheels is sliding.",
      "Its motion's target is 28 in ahead to its left.",
      "Its path so far is 15 in long.",
      "Its distance sensors read 20 in ahead of it, nothing to its left and 10 in to its right (left out: low confidence).",
      "Its code has drawn mcl.",
      "yesterday's, drawn over it, is 4.0 in behind it at this moment.",
    ]);
    const off = words(scene([], {}, sensors), now, more, { ...LAYERS, trails: false, beams: false, drawings: false });
    for (const start of ["Its path", "Its distance", "Its code has drawn"]) expect(said(off, start)).toBeUndefined();
    expect(off.at(-1)).toBe("Not drawn now, by the key's switches: the paths, the distance beams and what its code draws.");
  });

  it("says where the robot starts, before a run, and what it would start on", () => {
    const start = { pose: [50, 0, 180] as [number, number, number], robot: scene().robot, outline: false, grabbed: null, blocked: ["goal"] };
    expect(fieldWords(picture(scene([post("goal", 50, 0)]), null, { start }), LAYERS, { kind: "preview", state: null, t: null, end: null })).toEqual([
      "Before a run: the robot where it will start.",
      "The robot starts at x 50.0, y 0.0 in, on the field's right side, facing left (180°).",
      "It would start on top of goal: move it clear.",
      expect.stringMatching(/^Near it: goal \(touching it, .*\) and the right wall \(13 in behind it\)\.$/),
    ]);
  });
});
