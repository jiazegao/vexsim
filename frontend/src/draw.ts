// Drawing a run on a canvas: the field, its elements, the robot and what it senses.
// Everything is in field inches (see view.ts) except line widths, which are pixels.

import { frontOf, outlineOf } from "./body";
import type { Palette } from "./palette";
import { contrast, mix, withAlpha } from "./palette";
import type { DrawColor, Shape as DrawnShape, FieldLine, FieldScene, FrameMessage, FrameState, OverlayMessage, RobotScene } from "./protocol";
import { leftOut, sensorUse } from "./sensoruse";
import { handlePoint } from "./startpose";
import type { View } from "./view";
import { toScreen } from "./view";

export interface Layers {
  trails: boolean;
  estimate: boolean;
  beams: boolean;
  forces: boolean; // each wheel's sideways force
  drawings: boolean; // what the robot code draws (vexsim::draw_*, bot.draw)
}

/** What the robot code has drawn, by layer (only the layers to show). */
export type Drawings = Record<string, DrawnShape[]>;

/** A robot and a field: a run's scene, or a preview before any run. */
export interface Shape {
  robot: RobotScene;
  field: FieldScene;
}

/** The robot where it will start, which can be dragged: drawn as the robot itself when
 * no run is shown, or as a dashed outline over a finished run. */
export interface StartMarker {
  pose: [number, number, number];
  robot: RobotScene;
  outline: boolean;
  grabbed: "move" | "rotate" | null;
  blocked: string[]; // what it would start on top of (drawn red)
}

/** Another run drawn over this one, at the same moment: its path (in its dashes) and its
 * robot, labelled with its name. */
export interface Ghost {
  label: string;
  dash: readonly number[];
  robot: RobotScene;
  pose: readonly [number, number, number];
  path: TrailLike;
}

/** A path: the first `length` points of `xs`, `ys`. */
export interface TrailLike {
  xs: number[];
  ys: number[];
  length: number;
}

export interface Picture {
  scene: Shape | null;
  frame: FrameMessage | null;
  overlay: OverlayMessage | null;
  truth: TrailLike;
  estimate: TrailLike;
  pieces?: [number, number][]; // with no frame: where the field config puts the pieces
  start?: StartMarker | null;
  ghosts?: Ghost[];
  drawings?: Drawings | null;
  logged?: readonly [number, number, number] | null; // a real robot's estimate, from its log
  paths?: { color: DrawColor; trail: TrailLike }[]; // the log's other poses' paths (MCL's, say)
  stamp?: string | null; // written in the corner (a video's run and time)
}

export const HANDLE_GAP_PX = 18; // from the robot's front edge to its rotate handle
export const HANDLE_RADIUS_PX = 7;
const NEWTONS_TO_IN = 0.6; // side-force ticks: inches per newton, as the pygame viewer
const DEG = Math.PI / 180;
const MM_PER_IN = 25.4;
const NO_READING_IN = 10; // how long a beam that sees nothing is drawn
const LEFT_OUT_ALPHA = 1 / 3; // a beam the robot code's localizer left out: a third as strong
const WHEEL_WIDTH_IN = 1.1;
const DEFAULT_FIELD: [number, number] = [144, 144];
const POSE_TICK_PX = 14; // a drawn pose's heading tick
const TAPE = "#ffffff"; // tape with no color of its own: white, as the game's is
export const MIN_TAPE_PX = 4; // how wide a line is drawn at least (one with no width of its own, say)
const TAPE_EDGE_PX = 1.5;
const LABEL_FONT = "12px system-ui, -apple-system, 'Segoe UI', sans-serif";

export function draw(ctx: CanvasRenderingContext2D, view: View, colors: Palette, picture: Picture, layers: Layers): void {
  const { scene, frame } = picture;
  ctx.save();
  ctx.fillStyle = colors.page;
  ctx.fillRect(0, 0, view.width, view.height);
  const size = scene?.field.size ?? DEFAULT_FIELD;
  drawField(ctx, view, colors, size, scene?.field.lines);
  if (scene) drawElements(ctx, view, colors, scene, frame?.pieces ?? picture.pieces ?? [], frame);
  if (layers.trails) {
    drawTrail(ctx, view, picture.truth, colors.truth);
    if (layers.estimate) for (const path of picture.paths ?? []) drawTrail(ctx, view, path.trail, colors.hues[path.color], 1.5);
    if (layers.estimate) drawTrail(ctx, view, picture.estimate, colors.estimate);
  }
  if (picture.overlay) drawOverlay(ctx, view, colors, picture.overlay);
  const drawings = layers.drawings ? picture.drawings : null;
  if (drawings) drawShapes(ctx, view, colors, drawings, false);
  for (const ghost of picture.ghosts ?? []) drawGhostRun(ctx, view, colors, ghost);
  const start = picture.start;
  if (start && !start.outline) drawRobot(ctx, view, colors, start.robot, start.pose, mounted(start.robot, start.pose), false);
  if (scene && frame) {
    if (layers.beams) drawBeams(ctx, view, colors, scene.robot, frame);
    drawRobot(ctx, view, colors, scene.robot, frame.pose, frame.wheels, layers.forces);
    if (layers.estimate && frame.estimate) drawGhost(ctx, view, colors, scene.robot, frame.estimate);
    for (const [x, y] of frame.contacts) dot(ctx, view, x, y, 4, colors.slip);
  }
  if (layers.estimate && picture.logged) {
    // a log's estimate: the robot's outline where its code thought it was (a mark without a robot)
    if (scene) drawGhost(ctx, view, colors, scene.robot, picture.logged);
    else drawShapes(ctx, view, colors, { estimate: [["pose", ...picture.logged, "blue"]] }, false);
  }
  if (start) drawStart(ctx, view, colors, start);
  if (drawings) drawShapes(ctx, view, colors, drawings, true); // text over everything but labels
  for (const ghost of picture.ghosts ?? []) drawLabel(ctx, view, colors, ghost);
  if (picture.stamp) drawStamp(ctx, view, colors, picture.stamp);
  ctx.restore();
}

/** A field from above: its floor's tiles, the tape on it (`lines`), its walls and its axes. */
export function drawField(ctx: CanvasRenderingContext2D, view: View, colors: Palette, [w, h]: [number, number], lines: readonly TapeLine[] = []): void {
  const [x0, y0] = toScreen(view, -w / 2, h / 2);
  const [x1, y1] = toScreen(view, w / 2, -h / 2);
  ctx.fillStyle = colors.surface;
  ctx.fillRect(x0, y0, x1 - x0, y1 - y0);
  // 6 x 6 tiles
  ctx.strokeStyle = colors.grid;
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let i = 1; i < 6; i++) {
    const [gx] = toScreen(view, -w / 2 + (w * i) / 6, 0);
    const [, gy] = toScreen(view, 0, -h / 2 + (h * i) / 6);
    ctx.moveTo(Math.round(gx) + 0.5, y0);
    ctx.lineTo(Math.round(gx) + 0.5, y1);
    ctx.moveTo(x0, Math.round(gy) + 0.5);
    ctx.lineTo(x1, Math.round(gy) + 0.5);
  }
  ctx.stroke();
  if (lines.length) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(x0, y0, x1 - x0, y1 - y0); // (tape stops at the walls)
    ctx.clip();
    drawTape(ctx, view, colors, Math.hypot(w, h), lines);
    ctx.restore();
  }
  // walls
  ctx.strokeStyle = colors.ink2;
  ctx.lineWidth = 3;
  ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
  // axes, from the origin: +x right, +y up
  const [ox, oy] = toScreen(view, 0, 0);
  const length = Math.min(40, (x1 - x0) / 8);
  ctx.strokeStyle = colors.axis;
  ctx.fillStyle = colors.muted;
  ctx.lineWidth = 1.5;
  arrow(ctx, ox, oy, ox + length, oy);
  arrow(ctx, ox, oy, ox, oy - length);
  ctx.font = "11px system-ui, -apple-system, 'Segoe UI', sans-serif";
  ctx.fillText("x", ox + length + 4, oy + 4);
  ctx.fillText("y", ox - 3, oy - length - 5);
}

/** A line on the floor to draw; `edge`: the color of its edges, when they say something of it
 * (the config editor's). */
export type TapeLine = FieldLine & { edge?: string };

/** How a line on the floor is drawn: its own color (the tape's), edged so it shows on a floor of
 * its color too (white tape in the light theme). Down the middle of a divider, whose crossing a
 * run is judged by, go dashes (`dash`: their color), which the field's other tape hasn't. */
export function tapeStyle(line: Pick<TapeLine, "color" | "role" | "edge">, colors: Palette): { fill: string; edge: string; dash: string | null } {
  const color = line.color ?? TAPE;
  const hex = sixDigits(color);
  const dash = !hex || contrast(hex, "#000000") >= contrast(hex, "#ffffff") ? "#000000" : "#ffffff";
  return { fill: hex ?? color, edge: line.edge ?? colors.muted, dash: line.role === "divider" ? dash : null };
}

/** The tape on the floor: every line's edges first, so lines that meet do so without a seam,
 * then their tape, the dividers' over the others'. A line with no length goes on for `across`
 * each way: to the walls and past them. */
function drawTape(ctx: CanvasRenderingContext2D, view: View, colors: Palette, across: number, lines: readonly TapeLine[]): void {
  const drawn = [...lines].sort((a, b) => Number(a.role === "divider") - Number(b.role === "divider")).map((line) => {
    const reach = line.length === null ? across + Math.hypot(line.x, line.y) : line.length / 2;
    const [dx, dy] = [reach * Math.cos(line.heading * DEG), reach * Math.sin(line.heading * DEG)];
    const ends = [toScreen(view, line.x - dx, line.y - dy), toScreen(view, line.x + dx, line.y + dy)];
    return { ends, width: Math.max(MIN_TAPE_PX, (line.width ?? 0) * view.scale), style: tapeStyle(line, colors) };
  });
  const stroke = ([[ax, ay], [bx, by]]: number[][], color: string, width: number, past = 0) => {
    const length = Math.hypot(bx - ax, by - ay) || 1;
    const [ux, uy] = [((bx - ax) / length) * past, ((by - ay) / length) * past];
    ctx.beginPath();
    ctx.moveTo(ax - ux, ay - uy);
    ctx.lineTo(bx + ux, by + uy);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  };
  for (const { ends, width, style } of drawn) stroke(ends, style.edge, width + 2 * TAPE_EDGE_PX, TAPE_EDGE_PX);
  for (const { ends, width, style } of drawn) {
    stroke(ends, style.fill, width);
    if (!style.dash) continue;
    ctx.setLineDash([8, 6]);
    stroke(ends, style.dash, 1.5);
    ctx.setLineDash([]);
  }
}

/** The lines on a field, for its canvas's `data-lines`: each one's name and what it is. */
export function linesText(lines: readonly FieldLine[] | undefined): string {
  return (lines ?? []).map((line) => `${line.name}:${line.role}`).join("|");
}

/** The field's elements on it at a moment: those on it as the run started and those the robot
 * code can put on it, but the ones `frame` says are off it (vexsim::set_element). With no word
 * from a frame (none, or a recording made before frames said), those on it as the run started. */
export function elementsOn(field: FieldScene, frame: Partial<Pick<FrameState, "off_field" | "t">> | null): FieldScene["obstacles"] {
  const off = frame?.off_field;
  let visible = field.obstacles;
  if (off != null) {
    const gone = new Set(off);
    visible = [...visible, ...(field.off_field ?? [])].filter((element) => !gone.has(element.name));
  }
  const t = frame?.t;
  if (t === undefined || !visible.some((element) => element.motion)) return visible;
  return visible.map((element) => {
    const path = element.motion;
    if (!path?.length) return element;
    let i = 0;
    while (i + 1 < path.length && path[i + 1][0] <= t) i++;
    const [start, x, y] = path[i];
    const [end, u, v] = path[i + 1] ?? path[i];
    const f = end > start ? Math.max(0, (t - start) / (end - start)) : 0;
    const dx = x + f * (u - x), dy = y + f * (v - y);
    if (element.shape === "circle") return { ...element, x: element.x + dx, y: element.y + dy };
    const points = element.points.map(([a, b]): [number, number] => [a + dx, b + dy]);
    return { ...element, points };
  });
}

/** Elements in the order they're drawn: as the field looks from above, lower ones first and
 * taller ones over them (one of no height is taller than any), in the field's order where they
 * stand as tall. So an object of several parts shows its widest outline, its upper parts on top. */
export function fromAbove<T extends { height?: number | null }>(elements: readonly T[]): T[] {
  const top = (element: T) => element.height ?? Infinity;
  return elements.map((element, i) => [element, i] as const).sort(([a, i], [b, j]) => top(a) - top(b) || i - j).map(([element]) => element);
}

/** How an element is filled and edged. A solid one is opaque, edged a shade off its color, so
 * a taller part shows on a lower one of the same color; one the robot drives through is faint
 * (its color a third of the way from the field's) and dashed. Both are opaque: a part drawn over
 * another hides it, as seen from above, and parts of one object don't add up to a darker one. */
export function elementStyle(color: string, solid: boolean, colors: Palette): { fill: string; edge: string; dash: number[] } {
  const dash = solid ? [] : [4, 3];
  const hex = sixDigits(color);
  if (!hex) return { fill: color, edge: color, dash }; // (a color by its name: as it is)
  if (!solid) return { fill: mix(colors.surface, hex, 0.3), edge: hex, dash };
  return { fill: mix(colors.surface, hex, 0.9), edge: mix(hex, lightness(hex) < 0.5 ? "#ffffff" : "#000000", 0.3), dash };
}

/** "#rgb" or "#rrggbb" as "#rrggbb"; null for another way of writing a color. */
function sixDigits(color: string): string | null {
  const hex = /^#([0-9a-f]{3}|[0-9a-f]{6})$/i.exec(color.trim())?.[1];
  if (!hex) return null;
  return `#${hex.length === 3 ? [...hex].map((c) => c + c).join("") : hex}`;
}

/** How light a "#rrggbb" color is, 0 to 1. */
function lightness(hex: string): number {
  const n = parseInt(hex.slice(1), 16);
  return (0.299 * ((n >> 16) & 255) + 0.587 * ((n >> 8) & 255) + 0.114 * (n & 255)) / 255;
}

export function drawElements(ctx: CanvasRenderingContext2D, view: View, colors: Palette, scene: Shape, pieces: [number, number][], frame: Partial<Pick<FrameState, "off_field" | "t">> | null = null): void {
  for (const element of fromAbove(elementsOn(scene.field, frame))) {
    const color = element.color ?? colors.obstacle;
    ctx.beginPath();
    if (element.shape === "circle") {
      const [cx, cy] = toScreen(view, element.x, element.y);
      ctx.arc(cx, cy, element.radius * view.scale, 0, 2 * Math.PI);
    } else {
      element.points.forEach(([px, py], i) => {
        const [sx, sy] = toScreen(view, px, py);
        if (i === 0) ctx.moveTo(sx, sy);
        else ctx.lineTo(sx, sy);
      });
      ctx.closePath();
    }
    const style = elementStyle(color, element.solid, colors);
    ctx.fillStyle = style.fill;
    ctx.fill();
    ctx.setLineDash(style.dash);
    ctx.strokeStyle = style.edge;
    ctx.lineWidth = element.solid ? 1 : 1.5;
    ctx.stroke();
    ctx.setLineDash([]);
  }
  pieces.forEach(([x, y], i) => {
    const style = scene.field.pieces[i];
    dot(ctx, view, x, y, (style?.radius ?? 1.5) * view.scale, style?.color ?? colors.piece, colors.surface);
  });
}

function drawTrail(ctx: CanvasRenderingContext2D, view: View, trail: TrailLike, color: string, width = 2): void {
  if (trail.length < 2) return;
  ctx.beginPath();
  for (let i = 0; i < trail.length; i++) {
    const [sx, sy] = toScreen(view, trail.xs[i], trail.ys[i]);
    if (i === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  }
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.lineJoin = "round";
  ctx.stroke();
}

function drawOverlay(ctx: CanvasRenderingContext2D, view: View, colors: Palette, overlay: OverlayMessage): void {
  if (overlay.path && overlay.path.length > 1) {
    ctx.beginPath();
    overlay.path.forEach(([x, y], i) => {
      const [sx, sy] = toScreen(view, x, y);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    });
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = colors.target;
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.setLineDash([]);
  }
  if (overlay.target) {
    const [x, y, heading] = overlay.target;
    const [sx, sy] = toScreen(view, x, y);
    ctx.beginPath();
    ctx.arc(sx, sy, 7, 0, 2 * Math.PI);
    ctx.strokeStyle = colors.target;
    ctx.lineWidth = 2;
    ctx.stroke();
    if (heading !== null) {
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(sx + 14 * Math.cos(heading * DEG), sy - 14 * Math.sin(heading * DEG));
      ctx.stroke();
    }
  }
}

/** How many shapes the robot code drew: each point of a run of points counts (they travel
 * as one shape, "points"). */
export function shapeCount(drawings: Drawings): number {
  let count = 0;
  for (const shapes of Object.values(drawings)) for (const shape of shapes) count += shape[0] === "points" ? shape[3].length >> 1 : 1;
  return count;
}

/** What the robot code drew: its marks (under the robot), or its text (over it). Text is in
 * ink, with a dot of its color before it when it has one. */
export function drawShapes(ctx: CanvasRenderingContext2D, view: View, colors: Palette, drawings: Drawings, text: boolean): void {
  ctx.lineWidth = 1.5;
  ctx.lineJoin = "round";
  for (const shapes of Object.values(drawings)) {
    for (const shape of shapes) {
      if ((shape[0] === "text") !== text) continue;
      switch (shape[0]) {
        case "point": {
          const [, x, y, color, size] = shape;
          const [sx, sy] = toScreen(view, x, y);
          ctx.beginPath();
          ctx.arc(sx, sy, Math.max(0.75, size / 2), 0, 2 * Math.PI);
          ctx.fillStyle = colors.hues[color];
          ctx.fill();
          break;
        }
        case "points": {
          // a run of points of one color and size (a cloud of particles): filled at once
          const [, color, size, at] = shape;
          const radius = Math.max(0.75, size / 2);
          ctx.beginPath();
          for (let i = 0; i + 1 < at.length; i += 2) {
            const [sx, sy] = toScreen(view, at[i], at[i + 1]);
            ctx.moveTo(sx + radius, sy);
            ctx.arc(sx, sy, radius, 0, 2 * Math.PI);
          }
          ctx.fillStyle = colors.hues[color];
          ctx.fill();
          break;
        }
        case "line": {
          const [, x1, y1, x2, y2, color] = shape;
          const [ax, ay] = toScreen(view, x1, y1);
          const [bx, by] = toScreen(view, x2, y2);
          ctx.beginPath();
          ctx.moveTo(ax, ay);
          ctx.lineTo(bx, by);
          ctx.strokeStyle = colors.hues[color];
          ctx.stroke();
          break;
        }
        case "circle": {
          const [, x, y, radius, color] = shape;
          const [sx, sy] = toScreen(view, x, y);
          ctx.beginPath();
          ctx.arc(sx, sy, Math.max(0.5, radius * view.scale), 0, 2 * Math.PI);
          ctx.strokeStyle = colors.hues[color];
          ctx.stroke();
          break;
        }
        case "ellipse": {
          const [, x, y, rx, ry, rotation, color] = shape;
          const [sx, sy] = toScreen(view, x, y);
          ctx.beginPath();
          // the screen's y points down: a counter-clockwise turn on the field is clockwise here
          ctx.ellipse(sx, sy, Math.max(0.5, Math.abs(rx) * view.scale), Math.max(0.5, Math.abs(ry) * view.scale), -rotation * DEG, 0, 2 * Math.PI);
          ctx.fillStyle = withAlpha(colors.hues[color], 0.12);
          ctx.fill();
          ctx.strokeStyle = colors.hues[color];
          ctx.stroke();
          break;
        }
        case "pose": {
          const [, x, y, heading, color] = shape;
          const [sx, sy] = toScreen(view, x, y);
          ctx.beginPath();
          ctx.moveTo(sx, sy);
          ctx.lineTo(sx + POSE_TICK_PX * Math.cos(heading * DEG), sy - POSE_TICK_PX * Math.sin(heading * DEG));
          ctx.strokeStyle = colors.hues[color];
          ctx.lineWidth = 2;
          ctx.stroke();
          ctx.lineWidth = 1.5;
          dot(ctx, view, x, y, 4, colors.hues[color], colors.surface);
          break;
        }
        case "text": {
          const [, x, y, label, color] = shape;
          const [px, sy] = toScreen(view, x, y);
          let sx = px;
          if (color !== "ink" && color !== "muted") {
            dot(ctx, view, x, y, 3.5, colors.hues[color], colors.surface);
            sx += 7;
          }
          ctx.font = LABEL_FONT;
          ctx.textBaseline = "middle";
          ctx.lineWidth = 3;
          ctx.strokeStyle = colors.surface;
          ctx.strokeText(label, sx, sy);
          ctx.fillStyle = color === "muted" ? colors.muted : colors.ink;
          ctx.fillText(label, sx, sy);
          ctx.textBaseline = "alphabetic";
          ctx.lineWidth = 1.5;
          break;
        }
      }
    }
  }
}

/** Robot frame (x forward, y left) to field frame, for a robot at `pose`. */
export function place(pose: readonly [number, number, number], x: number, y: number): [number, number] {
  const c = Math.cos(pose[2] * DEG);
  const s = Math.sin(pose[2] * DEG);
  return [pose[0] + c * x - s * y, pose[1] + s * x + c * y];
}

/** How a distance sensor's beam is drawn, by what the robot code's localizer did with its
 * reading (`sensorUse`): as usual, or for a reading it left out, faint (`alpha` of the usual
 * strength), with a ring where it read in place of the dot, so the reading still shows. */
export function beamStyle(use: string | null): { alpha: number; ring: boolean } {
  return leftOut(use) ? { alpha: LEFT_OUT_ALPHA, ring: true } : { alpha: 1, ring: false };
}

/** The ports of the distance sensors whose beams are drawn faint at `frame`: those the robot
 * code's localizer left out. */
export function faintBeams(robot: RobotScene, frame: Pick<FrameState, "sensor_use"> | null): number[] {
  return robot.sensors.filter((s) => s.kind === "distance" && leftOut(sensorUse(frame, s.port))).map((s) => s.port);
}

/** Each distance sensor's beam, from its mount to what it reads, with a dot there (one that
 * reads nothing: a short dashed line), each as `beamStyle` says. */
export function drawBeams(ctx: CanvasRenderingContext2D, view: View, colors: Palette, robot: RobotScene, frame: Pick<FrameState, "pose" | "distance" | "sensor_use">): void {
  for (const sensor of robot.sensors) {
    if (sensor.kind !== "distance") continue;
    const reading = frame.distance[String(sensor.port)];
    const style = beamStyle(sensorUse(frame, sensor.port));
    const [ox, oy] = place(frame.pose, sensor.x, sensor.y);
    const angle = (frame.pose[2] + sensor.heading) * DEG;
    const length = reading === null || reading === undefined ? NO_READING_IN : reading / MM_PER_IN;
    const [sx, sy] = toScreen(view, ox, oy);
    const [ex, ey] = toScreen(view, ox + length * Math.cos(angle), oy + length * Math.sin(angle));
    ctx.beginPath();
    ctx.moveTo(sx, sy);
    ctx.lineTo(ex, ey);
    ctx.globalAlpha = style.alpha;
    if (reading === null || reading === undefined) {
      ctx.setLineDash([3, 4]);
      ctx.strokeStyle = colors.muted;
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.globalAlpha = 1;
    } else {
      ctx.strokeStyle = colors.beam;
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.globalAlpha = 1;
      ctx.beginPath();
      ctx.arc(ex, ey, 3.5, 0, 2 * Math.PI);
      if (style.ring) {
        ctx.fillStyle = colors.surface;
        ctx.fill();
        ctx.strokeStyle = colors.beam;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      } else {
        ctx.fillStyle = colors.beam;
        ctx.fill();
      }
    }
  }
}

/** Traces the robot's edge at `pose` (its footprint, or its shape's loops) as the path. */
export function traceBody(ctx: CanvasRenderingContext2D, view: View, robot: RobotScene, pose: readonly [number, number, number]): void {
  const outline = outlineOf(robot);
  const loops = outline ? outline.map((loop) => loop.map(([x, y]) => toScreen(view, ...place(pose, x, y)))) : [footprint(robot, pose, view)];
  ctx.beginPath();
  for (const loop of loops) {
    loop.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
    ctx.closePath();
  }
}

/** Marks where the robot faces: its footprint's front edge, thicker, or on a shape (which
 * has no one front edge), an arrow from its origin to its front. */
export function markFront(ctx: CanvasRenderingContext2D, view: View, robot: RobotScene, pose: readonly [number, number, number], width: number): void {
  if (outlineOf(robot)) {
    const [cx, cy] = toScreen(view, pose[0], pose[1]);
    const [fx, fy] = toScreen(view, ...place(pose, frontOf(robot), 0));
    ctx.lineWidth = width / 2 + 0.5;
    arrow(ctx, cx, cy, fx, fy, 9);
    return;
  }
  const corners = footprint(robot, pose, view);
  ctx.beginPath();
  ctx.moveTo(corners[0][0], corners[0][1]);
  ctx.lineTo(corners[1][0], corners[1][1]);
  ctx.lineWidth = width;
  ctx.stroke();
}

function footprint(robot: RobotScene, pose: readonly [number, number, number], view: View): [number, number][] {
  const [length, width] = robot.footprint;
  const corners: [number, number][] = [
    [length / 2, width / 2],
    [length / 2, -width / 2],
    [-length / 2, -width / 2],
    [-length / 2, width / 2],
  ];
  return corners.map(([x, y]) => {
    const [fx, fy] = place(pose, x, y);
    return toScreen(view, fx, fy);
  });
}

type WheelState = FrameMessage["wheels"][number];

/** The wheels of a robot standing at `pose`: where they're mounted, no slip, no force. */
function mounted(robot: RobotScene, pose: readonly [number, number, number]): WheelState[] {
  return robot.wheels.map((w) => [...place(pose, w.x, w.y), pose[2] + w.heading, 0, 0]);
}

function drawRobot(
  ctx: CanvasRenderingContext2D,
  view: View,
  colors: Palette,
  robot: RobotScene,
  pose: readonly [number, number, number],
  wheels: WheelState[],
  forces: boolean,
): void {
  traceBody(ctx, view, robot, pose);
  ctx.fillStyle = withAlpha(colors.ink, 0.08);
  ctx.fill();
  ctx.strokeStyle = colors.ink;
  ctx.lineWidth = 2;
  ctx.lineJoin = "round";
  ctx.stroke();
  if (!outlineOf(robot)) markFront(ctx, view, robot, pose, 4); // the front edge, thicker
  // wheels, colored by how much of their grip they use
  wheels.forEach(([x, y, heading, slip, side], i) => {
    const mount = robot.wheels[i];
    const length = mount ? mount.diameter : 3.25;
    const c = Math.cos(heading * DEG);
    const s = Math.sin(heading * DEG);
    const half = [
      [length / 2, WHEEL_WIDTH_IN / 2],
      [length / 2, -WHEEL_WIDTH_IN / 2],
      [-length / 2, -WHEEL_WIDTH_IN / 2],
      [-length / 2, WHEEL_WIDTH_IN / 2],
    ];
    ctx.beginPath();
    half.forEach(([u, v], j) => {
      const [sx, sy] = toScreen(view, x + c * u - s * v, y + s * u + c * v);
      if (j === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    });
    ctx.closePath();
    ctx.fillStyle = mix(colors.wheel, colors.slip, slip);
    ctx.fill();
    const roller = mount?.roller ?? 0;
    if (roller) {
      // mecanum: a stroke along the ground rollers' axis
      const g = (heading + roller) * DEG;
      const q = 0.35 * length;
      const [ax, ay] = toScreen(view, x - q * Math.cos(g), y - q * Math.sin(g));
      const [bx, by] = toScreen(view, x + q * Math.cos(g), y + q * Math.sin(g));
      ctx.beginPath();
      ctx.moveTo(ax, ay);
      ctx.lineTo(bx, by);
      ctx.strokeStyle = colors.surface;
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }
    if (forces && Math.abs(side) > 0.2) {
      // the sideways force on the wheel, across its rolling direction
      const n = (heading + roller + 90) * DEG;
      const reach = side * NEWTONS_TO_IN;
      const [sx, sy] = toScreen(view, x, y);
      const [ex, ey] = toScreen(view, x + reach * Math.cos(n), y + reach * Math.sin(n));
      ctx.beginPath();
      ctx.moveTo(sx, sy);
      ctx.lineTo(ex, ey);
      ctx.strokeStyle = colors.target;
      ctx.lineWidth = 2;
      ctx.stroke();
    }
  });
  // heading: center to front (on a shape, an arrow: it marks the front)
  ctx.strokeStyle = colors.ink;
  if (outlineOf(robot)) {
    markFront(ctx, view, robot, pose, 3);
  } else {
    const [cx, cy] = toScreen(view, pose[0], pose[1]);
    const [fx, fy] = toScreen(view, ...place(pose, frontOf(robot), 0));
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(fx, fy);
    ctx.lineWidth = 2;
    ctx.stroke();
  }
  dot(ctx, view, pose[0], pose[1], 3, colors.ink);
}

function drawStart(ctx: CanvasRenderingContext2D, view: View, colors: Palette, start: StartMarker): void {
  const { robot, pose } = start;
  if (start.blocked.length) {
    traceBody(ctx, view, robot, pose);
    ctx.fillStyle = withAlpha(colors.slip, 0.18);
    ctx.fill();
    ctx.strokeStyle = colors.slip;
    ctx.lineWidth = 2.5;
    ctx.stroke();
  } else if (start.outline) {
    traceBody(ctx, view, robot, pose);
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = colors.ink2;
    ctx.lineWidth = start.grabbed === "move" ? 2.5 : 1.5;
    ctx.stroke();
    ctx.setLineDash([]);
    markFront(ctx, view, robot, pose, 3);
  }
  // the rotate handle, on a stalk from the front
  const [ex, ey] = toScreen(view, ...place(pose, frontOf(robot), 0));
  const [hx, hy] = toScreen(view, ...handlePoint([...pose], robot, HANDLE_GAP_PX / view.scale));
  ctx.beginPath();
  ctx.moveTo(ex, ey);
  ctx.lineTo(hx, hy);
  ctx.strokeStyle = colors.ink2;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(hx, hy, HANDLE_RADIUS_PX, 0, 2 * Math.PI);
  ctx.fillStyle = start.grabbed === "rotate" ? colors.ink2 : colors.surface;
  ctx.fill();
  ctx.lineWidth = 2;
  ctx.stroke();
}

/** A compared run: its path so far, in its dashes, and its robot's outline, in grey ink. */
function drawGhostRun(ctx: CanvasRenderingContext2D, view: View, colors: Palette, ghost: Ghost): void {
  ctx.setLineDash([...ghost.dash]);
  drawTrail(ctx, view, ghost.path, colors.ink2);
  ctx.setLineDash([]);
  traceBody(ctx, view, ghost.robot, ghost.pose);
  ctx.fillStyle = withAlpha(colors.ink2, 0.08);
  ctx.fill();
  ctx.strokeStyle = colors.ink2;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  markFront(ctx, view, ghost.robot, ghost.pose, 3.5);
}

/** A compared run's name, above its robot (drawn last, so nothing covers it). */
function drawLabel(ctx: CanvasRenderingContext2D, view: View, colors: Palette, ghost: Ghost): void {
  const outline = outlineOf(ghost.robot);
  const corners = outline ? outline.flat().map(([x, y]) => toScreen(view, ...place(ghost.pose, x, y))) : footprint(ghost.robot, ghost.pose, view);
  const x = corners.reduce((sum, [cx]) => sum + cx, 0) / corners.length;
  const top = Math.min(...corners.map(([, cy]) => cy));
  ctx.font = "12px system-ui, -apple-system, 'Segoe UI', sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "bottom";
  ctx.lineWidth = 3;
  ctx.strokeStyle = colors.surface;
  ctx.strokeText(ghost.label, x, top - 4);
  ctx.fillStyle = colors.ink2;
  ctx.fillText(ghost.label, x, top - 4);
  ctx.textAlign = "start";
  ctx.textBaseline = "alphabetic";
}

/** A line of text in the bottom-left corner, on a plate. */
function drawStamp(ctx: CanvasRenderingContext2D, view: View, colors: Palette, text: string): void {
  ctx.font = "13px system-ui, -apple-system, 'Segoe UI', sans-serif";
  const width = ctx.measureText(text).width;
  ctx.fillStyle = withAlpha(colors.surface, 0.85);
  ctx.fillRect(8, view.height - 30, width + 16, 22);
  ctx.fillStyle = colors.ink;
  ctx.fillText(text, 16, view.height - 14);
}

function drawGhost(ctx: CanvasRenderingContext2D, view: View, colors: Palette, robot: RobotScene, pose: readonly [number, number, number]): void {
  traceBody(ctx, view, robot, pose);
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = colors.estimate;
  ctx.lineWidth = 2;
  ctx.stroke();
  ctx.setLineDash([]);
  const [cx, cy] = toScreen(view, pose[0], pose[1]);
  const [fx, fy] = toScreen(view, ...place(pose, frontOf(robot), 0));
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(fx, fy);
  ctx.stroke();
}

export function dot(ctx: CanvasRenderingContext2D, view: View, x: number, y: number, radiusPx: number, fill: string, ring?: string): void {
  const [sx, sy] = toScreen(view, x, y);
  ctx.beginPath();
  ctx.arc(sx, sy, Math.max(1.5, radiusPx), 0, 2 * Math.PI);
  ctx.fillStyle = fill;
  ctx.fill();
  if (ring) {
    ctx.strokeStyle = ring;
    ctx.lineWidth = 1;
    ctx.stroke();
  }
}

export function arrow(ctx: CanvasRenderingContext2D, x0: number, y0: number, x1: number, y1: number, head = 6): void {
  const angle = Math.atan2(y1 - y0, x1 - x0);
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.lineTo(x1 - head * Math.cos(angle - 0.45), y1 - head * Math.sin(angle - 0.45));
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - head * Math.cos(angle + 0.45), y1 - head * Math.sin(angle + 0.45));
  ctx.stroke();
}
