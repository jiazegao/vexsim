import { describe, expect, it } from "vitest";
import type { Drawings } from "../src/draw";
import { beamStyle, draw, drawBeams, drawElements, drawField, drawShapes, elementStyle, elementsOn, faintBeams, fromAbove, linesText, shapeCount, tapeStyle } from "../src/draw";
import type { FieldLine, FieldScene, FrameMessage, FrameState, RobotScene } from "../src/protocol";
import type { Palette } from "../src/palette";
import { leftOut, sensorUse, useText } from "../src/sensoruse";
import type { View } from "../src/view";

// What the robot code draws, as the page draws it. Phase 15.6: a run of points of one color
// and size travels as one shape, "points", and is filled at once; recordings made before
// that hold each point as a shape of its own, and still play. The beams of the distance
// sensors the code's localizer says it left out (vexsim::sensor_use) are drawn faint.

const VIEW: View = { scale: 2, cx: 0, cy: 0, width: 400, height: 400 };
const COLORS = { hues: { violet: "#70f", red: "#f00", yellow: "#ff0", ink: "#000", muted: "#888" }, surface: "#fff", text: "#000" } as unknown as Palette;

/** A canvas that writes down what's asked of it. */
function canvas() {
  const calls: string[] = [];
  const context = new Proxy(
    {},
    {
      get: (_, name: string) =>
        name === "measureText" ? () => ({ width: 10 }) : (...values: unknown[]) => void calls.push(`${name}(${values.map((v) => (typeof v === "number" ? +v.toFixed(2) : v)).join(",")})`),
      set: (_, name: string, value) => {
        if (name === "fillStyle" || name === "strokeStyle" || name === "globalAlpha") calls.push(`${name}=${typeof value === "number" ? +value.toFixed(2) : value}`);
        return true;
      },
    },
  ) as unknown as CanvasRenderingContext2D;
  return { context, calls };
}

describe("what the robot code draws", () => {
  it("fills a run of points at once: an arc each, one fill", () => {
    const { context, calls } = canvas();
    const cloud: Drawings = { particles: [["points", "violet", 4, [0, 0, 10, 0, 0, 10]]] };
    drawShapes(context, VIEW, COLORS, cloud, false);
    expect(calls.filter((c) => c.startsWith("arc("))).toEqual(["arc(200,200,2,0,6.28)", "arc(220,200,2,0,6.28)", "arc(200,180,2,0,6.28)"]);
    expect(calls.filter((c) => c === "fill()")).toHaveLength(1);
    expect(calls).toContain("fillStyle=#70f");
    expect(calls.filter((c) => c.startsWith("moveTo("))).toHaveLength(3); // each its own circle, not joined
  });

  it("draws the same dots as the points one by one (a recording made before)", () => {
    const packed = canvas();
    const single = canvas();
    drawShapes(packed.context, VIEW, COLORS, { p: [["points", "red", 6, [1, 2, 3, 4]]] }, false);
    drawShapes(single.context, VIEW, COLORS, { p: [["point", 1, 2, "red", 6], ["point", 3, 4, "red", 6]] }, false);
    const arcs = (calls: string[]) => calls.filter((c) => c.startsWith("arc("));
    expect(arcs(packed.calls)).toEqual(arcs(single.calls));
    expect(single.calls.filter((c) => c === "fill()")).toHaveLength(2);
  });

  it("leaves points out of the text pass, and odd ends alone", () => {
    const { context, calls } = canvas();
    drawShapes(context, VIEW, COLORS, { p: [["points", "red", 6, [1, 2, 3, 4]]] }, true);
    expect(calls.filter((c) => c.startsWith("arc("))).toEqual([]);
    drawShapes(context, VIEW, COLORS, { p: [["points", "red", 6, [1, 2, 3]]] }, false); // a number short: one point
    expect(calls.filter((c) => c.startsWith("arc("))).toHaveLength(1);
  });

  it("counts each point of a run", () => {
    expect(shapeCount({})).toBe(0);
    expect(
      shapeCount({
        particles: [["points", "violet", 4, [0, 0, 1, 1, 2, 2]]],
        rays: [["line", 0, 0, 1, 1, "yellow"], ["point", 1, 1, "yellow", 5]],
      }),
    ).toBe(5);
  });
});

describe("the field as seen from above", () => {
  const colors = { surface: "#ffffff", obstacle: "#999999" } as unknown as Palette;

  it("draws lower parts first and taller ones over them, in the field's order where as tall", () => {
    const part = (name: string, height?: number | null) => ({ name, height });
    const order = fromAbove([part("tall"), part("cup top", 6.5), part("base", 0.4), part("rim", 6.5), part("post", null), part("pin", 9.86)]);
    expect(order.map((p) => p.name)).toEqual(["base", "cup top", "rim", "pin", "tall", "post"]);
  });

  it("fills a solid one opaque and edges it a shade off its color; one the robot drives through faint and dashed", () => {
    expect(elementStyle("#202020", true, colors)).toEqual({ fill: "#363636", edge: "#636363", dash: [] }); // a dark one edged lighter
    expect(elementStyle("#e0e0e0", true, colors)).toEqual({ fill: "#e3e3e3", edge: "#9d9d9d", dash: [] }); // a light one darker
    expect(elementStyle("#d4a017", false, colors)).toEqual({ fill: "#f2e3b9", edge: "#d4a017", dash: [4, 3] }); // a third of its color
    expect(elementStyle("#d41", false, colors).edge).toBe("#dd4411");
    expect(elementStyle("crimson", true, colors)).toEqual({ fill: "crimson", edge: "crimson", dash: [] }); // a name: as it is
  });

  it("draws a polygon by its corners, and a taller part after a lower one whatever their order", () => {
    const { context, calls } = canvas();
    const square = (name: string, half: number, height: number) => ({
      shape: "polygon" as const,
      name,
      points: [[-half, -half], [half, -half], [half, half], [-half, half]] as [number, number][],
      color: "#202020",
      solid: true,
      height,
      bottom: 0,
    });
    const field: FieldScene = { name: "f", size: [144, 144], obstacles: [square("top", 1, 9), square("base", 3, 0.4)], pieces: [] };
    drawElements(context, VIEW, colors, { robot: {} as never, field }, []);
    const moves = calls.filter((c) => c.startsWith("moveTo("));
    expect(moves).toEqual(["moveTo(194,206)", "moveTo(198,202)"]); // the base's corner, then the top's
    expect(calls.filter((c) => c.startsWith("lineTo(")).length).toBe(6);
    expect(calls.filter((c) => c === "stroke()").length).toBe(2); // each edged
  });
});

describe("the tape on the field's floor", () => {
  const colors = { surface: "#fcfcfb", muted: "#666560" } as unknown as Palette;
  const line = (more: Partial<FieldLine>): FieldLine => ({ name: "line", role: "divider", x: 0, y: 0, heading: 90, length: null, width: null, color: null, ...more });
  /** What a field of 144 in with `lines` on its floor strokes in their colors, in order. */
  const strokes = (...lines: FieldLine[]) => {
    const { context, calls } = canvas();
    drawField(context, VIEW, colors, [144, 144], lines);
    const from = calls.indexOf("clip()");
    return from < 0 ? [] : calls.slice(from, calls.indexOf("restore()", from)).filter((c) => /^(moveTo|lineTo|strokeStyle|setLineDash)/.test(c));
  };

  it("keeps its color, edged so it shows on any floor; dashes down the middle tell a divider", () => {
    expect(tapeStyle(line({}), colors)).toEqual({ fill: "#ffffff", edge: "#666560", dash: "#000000" }); // white, as the game's is
    expect(tapeStyle(line({ color: "#d50032" }), colors)).toEqual({ fill: "#d50032", edge: "#666560", dash: "#ffffff" });
    expect(tapeStyle(line({ color: "#00a3e0", role: "load_zone" }), colors)).toEqual({ fill: "#00a3e0", edge: "#666560", dash: null });
    expect(tapeStyle(line({ color: "#00a3e0" }), colors).dash).toBe("#000000"); // (what shows best on it)
    expect(tapeStyle({ ...line({ color: "white" }), edge: "#2a78d6" }, colors)).toEqual({ fill: "white", edge: "#2a78d6", dash: "#000000" });
  });

  it("goes from wall to wall with no length, clipped at them, and as far as it's long with one", () => {
    const across = strokes(line({}));
    expect(across.slice(0, 3).map((c) => c.split("=")[0].split("(")[0])).toEqual(["moveTo", "lineTo", "strokeStyle"]);
    const [, , y] = /^moveTo\((-?[\d.]+),(-?[\d.]+)\)$/.exec(across[0])!.map(Number);
    expect(y).toBeGreaterThan(200 + 72 * VIEW.scale); // past the wall, where the clip ends it
    expect(strokes(line({ length: 20, heading: 0, x: 10, role: "midfield" })).slice(3)).toEqual(["moveTo(200,200)", "lineTo(240,200)", "strokeStyle=#ffffff"]);
  });

  it("draws every line's edges first, then the other tape, then the dividers with their dashes", () => {
    const all = strokes(line({ color: "#111111", length: 10 }), line({ color: "#d50032", role: "load_zone", length: 10 }));
    expect(all.filter((c) => /^(strokeStyle|setLineDash)/.test(c))).toEqual([
      "strokeStyle=#666560",
      "strokeStyle=#666560",
      "strokeStyle=#d50032",
      "strokeStyle=#111111",
      "setLineDash(8,6)",
      "strokeStyle=#ffffff",
      "setLineDash()",
    ]);
  });

  it("is none on a field without any, or one recorded before lines were sent", () => {
    expect(strokes()).toEqual([]);
    expect(linesText(undefined)).toBe("");
    expect(linesText([line({ name: "autonomous line SE" }), line({ name: "midfield 1", role: "midfield" })])).toBe("autonomous line SE:divider|midfield 1:midfield");
  });
});

describe("the field's elements the robot code takes off it or puts on it", () => {
  const circle = (name: string, x: number) => ({ shape: "circle" as const, name, x, y: 0, radius: 2, color: "#d4a017", solid: false });
  const field: FieldScene = { name: "f", size: [144, 144], obstacles: [circle("pin", 10), circle("stack", 20)], pieces: [], off_field: [circle("base post", 30)] };
  const names = (frame: Parameters<typeof elementsOn>[1]) => elementsOn(field, frame).map((e) => e.name);

  it("draws those on the field as the run starts, before any frame says otherwise", () => {
    expect(names(null)).toEqual(["pin", "stack"]); // (the post isn't on it yet)
    expect(names({})).toEqual(["pin", "stack"]); // a recording made before frames said
    expect(names({ off_field: null })).toEqual(["pin", "stack"]);
    const old: FieldScene = { name: "f", size: [144, 144], obstacles: [circle("pin", 10)], pieces: [] }; // (a scene made before, too)
    expect(elementsOn(old, null).map((e) => e.name)).toEqual(["pin"]);
  });

  it("leaves out the ones a frame says are off it, and draws the ones put on it", () => {
    expect(names({ off_field: ["base post"] })).toEqual(["pin", "stack"]);
    expect(names({ off_field: ["pin", "base post"] })).toEqual(["stack"]); // the pin, picked up
    expect(names({ off_field: ["pin"] })).toEqual(["stack", "base post"]); // the base, scored: its post
    expect(names({ off_field: [] })).toEqual(["pin", "stack", "base post"]);
  });

  it("draws nothing of an element that's off the field", () => {
    const { context, calls } = canvas();
    drawElements(context, VIEW, { ...COLORS, obstacle: "#999" } as Palette, { robot: {} as never, field }, [], { off_field: ["pin", "base post"] });
    expect(calls.filter((c) => c.startsWith("arc("))).toEqual(["arc(240,200,4,0,6.28)"]); // the stack's, alone
  });

  it("draws the field of a run as the frame on show has it, live or recorded", () => {
    const grey = "#888888";
    const colors = new Proxy({}, { get: (_, name) => (name === "hues" ? new Proxy({}, { get: () => grey }) : grey) }) as Palette;
    const robot: RobotScene = { name: "robot", footprint: [18, 18], wheels: [], sensors: [], mechanisms: [] };
    const frame = (off: string[]) => ({ pose: [-50, -50, 0], estimate: null, wheels: [], contacts: [], pieces: [], off_field: off }) as unknown as FrameMessage;
    const none = { xs: [], ys: [], length: 0 };
    const drawn = (off: string[]) => {
      const { context, calls } = canvas();
      const layers = { trails: false, estimate: false, beams: false, forces: false, drawings: false };
      draw(context, VIEW, colors, { scene: { robot, field }, frame: frame(off), overlay: null, truth: none, estimate: none }, layers);
      const at: Record<string, string> = { "arc(220,200,4,0,6.28)": "pin", "arc(240,200,4,0,6.28)": "stack", "arc(260,200,4,0,6.28)": "base post" };
      return calls.filter((c) => c in at).map((c) => at[c]);
    };
    expect(drawn(["pin"])).toEqual(["stack", "base post"]); // the pin, picked up; the base, scored
    expect(drawn(["base post"])).toEqual(["pin", "stack"]);
  });
});

describe("the beams of the distance sensors the robot code's localizer left out", () => {
  const sensor = (port: number) => ({ kind: "distance", port, x: 0, y: 0, heading: 0 });
  const robot = (...ports: number[]) => ({ name: "robot", footprint: [18, 18], wheels: [], sensors: ports.map(sensor), mechanisms: [] }) as unknown as RobotScene;
  const colors = { ...COLORS, beam: "#eda100", muted: "#888" } as Palette;
  /** What the canvas is told to draw port 7's beam with: its strength, its colors, its strokes
   * and fills, and the dot (or ring) where it read. */
  const drawn = (mm: number | null, use?: Record<string, string> | null) => {
    const { context, calls } = canvas();
    drawBeams(context, VIEW, colors, robot(7), { pose: [0, 0, 0], distance: { "7": mm }, sensor_use: use });
    return calls.filter((c) => /^(globalAlpha|strokeStyle|fillStyle)=|^(stroke|fill|arc|setLineDash)\(/.test(c));
  };
  const usual = ["globalAlpha=1", "strokeStyle=#eda100", "stroke()", "globalAlpha=1", "arc(220,200,3.5,0,6.28)", "fillStyle=#eda100", "fill()"];

  it("reads each sensor's use from the frame, if the code says one", () => {
    const frame: Pick<FrameState, "sensor_use"> = { sensor_use: { "3": "used", "7": "obstacle" } };
    expect([sensorUse(frame, 3), sensorUse(frame, 7)]).toEqual(["used", "obstacle"]);
    expect(sensorUse(frame, 12)).toBeNull(); // a sensor it doesn't name
    expect(sensorUse({ sensor_use: {} }, 7)).toBeNull(); // it said none: its localizer stopped
    expect(sensorUse({}, 7)).toBeNull(); // code that never said, or a recording made before
    expect(sensorUse({ sensor_use: null }, 7)).toBeNull();
    expect(sensorUse(null, 7)).toBeNull();
    expect([null, "used"].map(leftOut)).toEqual([false, false]);
    expect(["obstacle", "out_of_range", "a_word_of_its_own"].map(leftOut)).toEqual([true, true, true]);
  });

  it("draws a beam as usual where the code doesn't say its localizer left the reading out", () => {
    expect(beamStyle(null)).toEqual({ alpha: 1, ring: false });
    expect(beamStyle("used")).toEqual({ alpha: 1, ring: false });
    expect(drawn(254)).toEqual(usual); // 10 in ahead, at 2 px an inch
    expect(drawn(254, { "7": "used" })).toEqual(usual);
    expect(drawn(254, { "3": "obstacle" })).toEqual(usual); // another sensor's
    expect(drawn(254, {})).toEqual(usual);
    expect(drawn(254, null)).toEqual(usual);
  });

  it("draws a left-out beam a third as strong, with a ring where it read in place of the dot", () => {
    for (const why of ["obstacle", "out_of_range", "low_confidence", "wall_angle", "near_cut", "disabled", "glare"]) {
      expect(beamStyle(why)).toEqual({ alpha: 1 / 3, ring: true });
    }
    expect(drawn(254, { "7": "obstacle" })).toEqual([
      "globalAlpha=0.33",
      "strokeStyle=#eda100",
      "stroke()",
      "globalAlpha=1", // (the ring as strong as ever: the reading still shows)
      "arc(220,200,3.5,0,6.28)",
      "fillStyle=#fff",
      "fill()",
      "strokeStyle=#eda100",
      "stroke()",
    ]);
    // one that reads nothing: its short dashed line, faint too
    expect(drawn(null, { "7": "out_of_range" })).toEqual(["globalAlpha=0.33", "setLineDash(3,4)", "strokeStyle=#888", "stroke()", "setLineDash()", "globalAlpha=1"]);
    expect(drawn(null)).toEqual(["globalAlpha=1", "setLineDash(3,4)", "strokeStyle=#888", "stroke()", "setLineDash()", "globalAlpha=1"]);
  });

  it("says which beams are faint, of the robot's distance sensors", () => {
    const frame = { sensor_use: { "3": "used", "7": "obstacle", "12": "out_of_range", "5": "obstacle" } }; // (5: no distance sensor)
    expect(faintBeams(robot(3, 7, 12), frame)).toEqual([7, 12]);
    expect(faintBeams(robot(3, 7, 12), { sensor_use: {} })).toEqual([]);
    expect(faintBeams(robot(3, 7, 12), null)).toEqual([]);
  });

  it("says each sensor's use in plain words under its reading, and a word it doesn't know as it is", () => {
    expect(useText("used")).toBe("used by its localizer");
    expect(useText("obstacle")).toBe("left out: beam crosses an obstacle");
    expect(useText("out_of_range")).toBe("left out: out of range");
    expect(useText("low_confidence")).toBe("left out: low confidence");
    expect(useText("wall_angle")).toBe("left out: meets the wall too far off square");
    expect(useText("near_cut")).toBe("left out: so close it's the robot itself");
    expect(useText("disabled")).toBe("left out: turned off by the code");
    expect(useText("glare")).toBe("left out: glare");
    expect(useText("constructor")).toBe("left out: constructor"); // (a word, not the table's own)
  });
});

it("moves a scripted robot on the run clock and rewinds without mutating the scene", () => {
  const field: FieldScene = {
    name: "match", size: [144, 144], pieces: [],
    obstacles: [{ shape: "circle", name: "blue", x: 10, y: -20, radius: 7.5,
      color: null, solid: false, motion: [[0, 0, 0], [1, 0, 20], [2, 10, 40]] }],
  };
  expect(elementsOn(field, { t: 1.5 })[0]).toMatchObject({ x: 15, y: 10 });
  expect(elementsOn(field, { t: 4 })[0]).toMatchObject({ x: 20, y: 20 });
  expect(elementsOn(field, { t: 0, off_field: ["blue"] })).toEqual([]);
  expect(elementsOn(field, { t: 0 })[0]).toMatchObject({ x: 10, y: -20 });
});
