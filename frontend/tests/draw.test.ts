import { describe, expect, it } from "vitest";
import type { Drawings } from "../src/draw";
import { draw, drawElements, drawShapes, elementStyle, elementsOn, fromAbove, shapeCount } from "../src/draw";
import type { FieldScene, FrameMessage, RobotScene } from "../src/protocol";
import type { Palette } from "../src/palette";
import type { View } from "../src/view";

// What the robot code draws, as the page draws it. Phase 15.6: a run of points of one color
// and size travels as one shape, "points", and is filled at once; recordings made before
// that hold each point as a shape of its own, and still play.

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
        if (name === "fillStyle") calls.push(`fillStyle=${value}`);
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
