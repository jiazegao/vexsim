// The config editor's diagram: a robot seen from above in its own frame (+x forward), or a
// field with its elements, drawn from the config being edited; and which part is under the
// pointer, or under its turn handle.

import { configPoints, partPoints } from "./body";
import type { Part } from "./configdoc";
import { lineAt } from "./configdoc";
import type { ShapePart } from "./design";
import { handlesOf, motorWatts } from "./design";
import { drawField, elementStyle, fromAbove, MIN_TAPE_PX } from "./draw";
import type { Palette } from "./palette";
import { withAlpha } from "./palette";
import type { FieldConfig, RobotConfig } from "./protocol";
import type { View } from "./view";
import { toField, toScreen } from "./view";

export const HANDLE_GAP_PX = 16; // from a part's edge to its turn handle
export const HANDLE_RADIUS_PX = 6;
const GRAB_SLOP_PX = 5;
const MIN_GRAB_PX = 9; // a small part is still easy to grab
const DEG = Math.PI / 180;
const WHEEL_WIDTH_IN = 1.1;
const TRACKING_WIDTH_IN = 0.6;
const BEAM_IN = 5; // how long a distance sensor's beam is drawn
const HATCH_PX = 6; // between the lines of an obstacle that's away at the start
const FONT = "11px system-ui, -apple-system, 'Segoe UI', sans-serif";

type FieldElement = NonNullable<FieldConfig["elements"]>[number];

export interface PlanPicture {
  robot: RobotConfig | null;
  field: FieldConfig | null;
  parts: Part[]; // as they are now (a part being dragged where it's been dragged to)
  selected: string | null; // a part's path
  hovered: string | null;
  errors: Set<string>; // parts with errors (their paths)
  warnings: Set<string>;
  stale: boolean; // the text doesn't parse just now: this is how it last did
  design?: ShapePicture | null; // the Design view: the shape as its parts, editable
}

/** The robot's shape in the Design view: its parts (a footprint as one rectangle), the one
 * selected with its handles, and what's being drawn. */
export interface ShapePicture {
  parts: ShapePart[]; // as they are now (one being dragged where it's been dragged to)
  selected: number | null;
  hovered: number | null;
  preview: ShapePart[]; // being drawn (and its mirror image)
  sketch: [number, number][] | null; // an outline being drawn: its points, then the pointer
  closing: boolean; // the pointer is on the outline's first point: a click closes it
}

export const SHAPE_HANDLE_PX = 5; // half a shape handle's size

/** The robot's area: its footprint (or shape) and every part, with room around them. */
export function robotExtent(robot: RobotConfig, parts: Part[]): [number, number] {
  let half = Math.max(...configPoints(robot.body).map(([x, y]) => Math.max(Math.abs(x), Math.abs(y))));
  for (const part of parts) half = Math.max(half, Math.abs(part.x) + part.size / 2, Math.abs(part.y) + part.size / 2);
  return [2 * half + 8, 2 * half + 8];
}

export function drawPlan(ctx: CanvasRenderingContext2D, view: View, colors: Palette, picture: PlanPicture): void {
  ctx.save();
  ctx.fillStyle = colors.page;
  ctx.fillRect(0, 0, view.width, view.height);
  if (picture.stale) ctx.globalAlpha = 0.45;
  if (picture.robot) drawRobotPlan(ctx, view, colors, picture.robot, picture);
  else if (picture.field) drawFieldPlan(ctx, view, colors, picture.field, picture);
  ctx.globalAlpha = 1;
  ctx.restore();
}

// --- robots ----------------------------------------------------------------------------------

function drawRobotPlan(ctx: CanvasRenderingContext2D, view: View, colors: Palette, robot: RobotConfig, picture: PlanPicture): void {
  drawInchGrid(ctx, view, colors);
  if (picture.design) {
    drawDesign(ctx, view, colors, picture.design);
  } else if (robot.body.shape?.length) {
    drawShapePlan(ctx, view, colors, robot);
  } else {
    const [length, width] = robot.body.footprint_in ?? [0, 0];
    const corners: [number, number][] = [
      [length / 2, width / 2],
      [length / 2, -width / 2],
      [-length / 2, -width / 2],
      [-length / 2, width / 2],
    ];
    polygon(ctx, view, corners);
    ctx.fillStyle = withAlpha(colors.ink, 0.04);
    ctx.fill();
    ctx.strokeStyle = colors.ink2;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    // the front edge, thicker, as on the field
    line(ctx, view, corners[0], corners[1]);
    ctx.lineWidth = 4;
    ctx.stroke();
    label(ctx, view, colors, length / 2, 0, "front", "start", 8, 4);
  }

  for (const part of picture.parts) {
    const state = partState(part, picture);
    if (part.kind === "wheel" || part.kind === "tracking") drawWheelPart(ctx, view, colors, part, state);
    else if (part.kind === "distance") drawDistance(ctx, view, colors, part, state);
    else if (part.kind === "imu" || part.kind === "gps") drawBox(ctx, view, colors, part, state);
    else if (part.kind === "cg") drawCg(ctx, view, colors, part, state);
  }
  if (picture.design) {
    // (over the names of the sensors at the left side's edge, and under the right side's)
    for (const { x, y, above, text } of groupLabels(robot, picture.parts)) label(ctx, view, colors, x, y, text, "center", 0, above ? -24 : 16);
  }
  drawSelection(ctx, view, colors, picture);
}

/** What the diagram says of the motor groups with 5.5 W motors among them, whose motors aren't
 * drawn: "left: 2 × 11 W and 1 × 5.5 W", beside the wheels it turns: past the robot's edge on
 * their side (`above` it, or below), or for wheels in the middle, just under them. */
export function groupLabels(robot: RobotConfig, parts: readonly Part[]): { x: number; y: number; above: boolean; text: string }[] {
  const edge = Math.max(...configPoints(robot.body).map(([, y]) => Math.abs(y)), ...parts.map((part) => Math.abs(part.y) + part.size / 2));
  return Object.entries(robot.drivetrain.gearing).flatMap(([name, group]) => {
    const watts = motorWatts(group);
    const wheels = parts.filter((part) => part.kind === "wheel" && group.wheels.includes(part.label));
    if (!watts || !wheels.length) return [];
    const middle = (at: (part: Part) => number) => wheels.reduce((sum, part) => sum + at(part), 0) / wheels.length;
    const [x, y] = [middle((part) => part.x), middle((part) => part.y)];
    const under = Math.abs(y) < edge / 4 ? y - Math.max(...wheels.map((part) => part.size / 2)) : -edge;
    return [{ x, y: y >= edge / 4 ? edge : under, above: y >= edge / 4, text: `${name}: ${watts}` }];
  });
}

/** A robot's shape: each of its parts (overlaps show darker), and an arrow along its +x axis
 * to its front, as on the field. */
function drawShapePlan(ctx: CanvasRenderingContext2D, view: View, colors: Palette, robot: RobotConfig): void {
  for (const part of robot.body.shape ?? []) {
    polygon(ctx, view, partPoints(part));
    ctx.fillStyle = withAlpha(colors.ink, 0.05);
    ctx.fill();
    ctx.strokeStyle = colors.ink2;
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }
  const front = Math.max(...configPoints(robot.body).map(([x]) => x));
  arrowTo(ctx, view, colors.ink2, front);
  label(ctx, view, colors, front, 0, "front", "start", 8, 4);
}

/** The shape in the Design view: each part (the selected one in the focus color, with its
 * handles), the front, and whatever is being drawn, dashed. */
function drawDesign(ctx: CanvasRenderingContext2D, view: View, colors: Palette, design: ShapePicture): void {
  design.parts.forEach((part, i) => {
    polygon(ctx, view, partPoints(part));
    ctx.fillStyle = withAlpha(colors.ink, i === design.selected ? 0.1 : 0.05);
    ctx.fill();
    ctx.strokeStyle = i === design.selected ? colors.focus : i === design.hovered ? colors.ink : colors.ink2;
    ctx.lineWidth = i === design.selected ? 2.5 : 1.5;
    ctx.stroke();
  });
  const points = design.parts.flatMap((part) => partPoints(part));
  if (points.length) {
    const front = Math.max(...points.map(([x]) => x));
    arrowTo(ctx, view, colors.ink2, front);
    label(ctx, view, colors, front, 0, "front", "start", 8, 4);
  }
  const selected = design.selected === null ? null : design.parts[design.selected];
  if (selected) {
    for (const [x, y] of handlesOf(selected)) {
      const [sx, sy] = toScreen(view, x, y);
      ctx.fillStyle = colors.surface;
      ctx.strokeStyle = colors.focus;
      ctx.lineWidth = 1.5;
      ctx.fillRect(sx - SHAPE_HANDLE_PX, sy - SHAPE_HANDLE_PX, 2 * SHAPE_HANDLE_PX, 2 * SHAPE_HANDLE_PX);
      ctx.strokeRect(sx - SHAPE_HANDLE_PX, sy - SHAPE_HANDLE_PX, 2 * SHAPE_HANDLE_PX, 2 * SHAPE_HANDLE_PX);
    }
  }
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = colors.focus;
  ctx.lineWidth = 1.5;
  for (const part of design.preview) {
    polygon(ctx, view, partPoints(part));
    ctx.fillStyle = withAlpha(colors.focus, 0.08);
    ctx.fill();
    ctx.stroke();
  }
  if (design.sketch && design.sketch.length) {
    ctx.beginPath();
    design.sketch.forEach(([x, y], i) => {
      const [sx, sy] = toScreen(view, x, y);
      if (i === 0) ctx.moveTo(sx, sy);
      else ctx.lineTo(sx, sy);
    });
    ctx.stroke();
  }
  ctx.setLineDash([]);
  if (design.sketch) {
    design.sketch.slice(0, -1).forEach(([x, y], i) => {
      const [sx, sy] = toScreen(view, x, y);
      ctx.beginPath();
      ctx.arc(sx, sy, i === 0 && design.closing ? 6 : 3.5, 0, 2 * Math.PI);
      ctx.fillStyle = i === 0 && design.closing ? colors.focus : colors.surface;
      ctx.fill();
      ctx.strokeStyle = colors.focus;
      ctx.stroke();
    });
  }
}

function arrowTo(ctx: CanvasRenderingContext2D, view: View, color: string, front: number): void {
  const [ox, oy] = toScreen(view, 0, 0);
  const [fx, fy] = toScreen(view, front, 0);
  ctx.beginPath();
  ctx.moveTo(ox, oy);
  ctx.lineTo(fx, fy);
  ctx.lineTo(fx - 9 * Math.cos(-0.45), fy - 9 * Math.sin(-0.45));
  ctx.moveTo(fx, fy);
  ctx.lineTo(fx - 9 * Math.cos(0.45), fy - 9 * Math.sin(0.45));
  ctx.strokeStyle = color;
  ctx.lineWidth = 2;
  ctx.stroke();
}

/** A light inch grid (heavier every 6 in) and the robot's axes through its origin. */
function drawInchGrid(ctx: CanvasRenderingContext2D, view: View, colors: Palette): void {
  const [x0, y1] = [view.cx - view.width / 2 / view.scale, view.cy - view.height / 2 / view.scale];
  const [x1, y0] = [view.cx + view.width / 2 / view.scale, view.cy + view.height / 2 / view.scale];
  ctx.lineWidth = 1;
  for (const major of [false, true]) {
    ctx.beginPath();
    for (let x = Math.ceil(x0); x <= x1; x++) {
      if ((x % 6 === 0) !== major) continue;
      const [sx] = toScreen(view, x, 0);
      ctx.moveTo(Math.round(sx) + 0.5, 0);
      ctx.lineTo(Math.round(sx) + 0.5, view.height);
    }
    for (let y = Math.ceil(y1); y <= y0; y++) {
      if ((y % 6 === 0) !== major) continue;
      const [, sy] = toScreen(view, 0, y);
      ctx.moveTo(0, Math.round(sy) + 0.5);
      ctx.lineTo(view.width, Math.round(sy) + 0.5);
    }
    ctx.strokeStyle = major ? colors.grid : withAlpha(colors.grid, 0.45);
    ctx.stroke();
  }
  ctx.strokeStyle = colors.axis;
  ctx.beginPath();
  const [ox, oy] = toScreen(view, 0, 0);
  ctx.moveTo(0, Math.round(oy) + 0.5);
  ctx.lineTo(view.width, Math.round(oy) + 0.5);
  ctx.moveTo(Math.round(ox) + 0.5, 0);
  ctx.lineTo(Math.round(ox) + 0.5, view.height);
  ctx.stroke();
}

interface PartState {
  selected: boolean;
  hovered: boolean;
  error: boolean;
  warning: boolean;
}

function partState(part: Part, picture: PlanPicture): PartState {
  return {
    selected: picture.selected === part.path,
    hovered: picture.hovered === part.path,
    error: picture.errors.has(part.path),
    warning: picture.warnings.has(part.path),
  };
}

function outline(colors: Palette, state: PartState, normal: string): string {
  return state.error ? colors.critical : state.warning ? colors.warning : normal;
}

function drawWheelPart(ctx: CanvasRenderingContext2D, view: View, colors: Palette, part: Part, state: PartState): void {
  const tracking = part.kind === "tracking";
  const half = [part.size / 2, (tracking ? TRACKING_WIDTH_IN : WHEEL_WIDTH_IN) / 2];
  const corners = rotated(part, [
    [half[0], half[1]],
    [half[0], -half[1]],
    [-half[0], -half[1]],
    [-half[0], half[1]],
  ]);
  polygon(ctx, view, corners);
  ctx.fillStyle = tracking ? withAlpha(colors.wheel, 0.25) : colors.wheel;
  ctx.fill();
  if (tracking) ctx.setLineDash([3, 2]);
  ctx.strokeStyle = outline(colors, state, tracking ? colors.wheel : colors.ink2);
  ctx.lineWidth = state.error || state.warning || state.hovered ? 2 : 1;
  ctx.stroke();
  ctx.setLineDash([]);
  label(ctx, view, colors, part.x, part.y, part.label, "center", 0, -(half[1] * view.scale + 5));
}

function drawDistance(ctx: CanvasRenderingContext2D, view: View, colors: Palette, part: Part, state: PartState): void {
  const heading = (part.heading ?? 0) * DEG;
  line(ctx, view, [part.x, part.y], [part.x + BEAM_IN * Math.cos(heading), part.y + BEAM_IN * Math.sin(heading)]);
  ctx.strokeStyle = colors.beam;
  ctx.lineWidth = 2;
  ctx.setLineDash([5, 3]);
  ctx.stroke();
  ctx.setLineDash([]);
  const half = part.size / 2;
  polygon(ctx, view, rotated(part, [[half, half], [half, -half], [-half, -half], [-half, half]]));
  ctx.fillStyle = colors.beam;
  ctx.fill();
  ctx.strokeStyle = outline(colors, state, colors.ink);
  ctx.lineWidth = state.error || state.warning || state.hovered ? 2 : 1;
  ctx.stroke();
  label(ctx, view, colors, part.x, part.y, part.label, "center", 0, -(half * view.scale + 5));
}

function drawBox(ctx: CanvasRenderingContext2D, view: View, colors: Palette, part: Part, state: PartState): void {
  const half = part.size / 2;
  polygon(ctx, view, rotated(part, [[half, half], [half, -half], [-half, -half], [-half, half]]));
  ctx.fillStyle = colors.surface;
  ctx.fill();
  ctx.strokeStyle = outline(colors, state, colors.ink);
  ctx.lineWidth = state.error || state.warning || state.hovered ? 2.5 : 1.5;
  ctx.stroke();
  // which way it faces: its x axis (an IMU's) or its camera (a GPS's)
  const heading = (part.heading ?? 0) * DEG;
  const [sx, sy] = toScreen(view, part.x, part.y);
  const reach = half * view.scale;
  ctx.beginPath();
  ctx.moveTo(sx, sy);
  ctx.lineTo(sx + reach * Math.cos(heading), sy - reach * Math.sin(heading));
  ctx.strokeStyle = colors.ink;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  label(ctx, view, colors, part.x, part.y, part.label, "center", 0, -(reach + 5));
}

function drawCg(ctx: CanvasRenderingContext2D, view: View, colors: Palette, part: Part, state: PartState): void {
  const [sx, sy] = toScreen(view, part.x, part.y);
  const radius = Math.max(5, (part.size / 2) * view.scale);
  ctx.beginPath();
  ctx.arc(sx, sy, radius, 0, 2 * Math.PI);
  ctx.fillStyle = colors.surface;
  ctx.fill();
  ctx.strokeStyle = outline(colors, state, colors.ink);
  ctx.lineWidth = state.hovered ? 2 : 1.5;
  ctx.stroke();
  // the usual center-of-gravity mark: two opposite quarters filled
  ctx.beginPath();
  ctx.moveTo(sx, sy);
  ctx.arc(sx, sy, radius, -Math.PI / 2, 0);
  ctx.moveTo(sx, sy);
  ctx.arc(sx, sy, radius, Math.PI / 2, Math.PI);
  ctx.fillStyle = colors.ink;
  ctx.fill();
  label(ctx, view, colors, part.x, part.y, part.label, "start", radius + 4, 4);
}

// --- fields ----------------------------------------------------------------------------------

function drawFieldPlan(ctx: CanvasRenderingContext2D, view: View, colors: Palette, field: FieldConfig, picture: PlanPicture): void {
  const lines = picture.parts.flatMap((part) => {
    const line = lineAt(field, part);
    const state = partState(part, picture);
    // (its edges in the color of what the check says of it, or of its being picked)
    return line ? [{ ...line, edge: state.error || state.warning ? outline(colors, state, "") : state.selected || state.hovered ? colors.focus : undefined }] : [];
  });
  drawField(ctx, view, colors, field.size_in ?? [144, 144], lines);
  const elements = field.elements ?? [];
  const placed = picture.parts.flatMap((part) => {
    const element = elements[Number(/\[(\d+)\]/.exec(part.path)?.[1] ?? -1)];
    // (pieces over the obstacles, as on a run's field; obstacles lower ones first, as seen from above)
    return element ? [{ part, element, height: element.type === "obstacle" ? element.height_in : Infinity }] : [];
  });
  const pieces = placed.filter(({ element }) => element.type === "piece");
  for (const { part, element } of [...fromAbove(placed.filter(({ element }) => element.type === "obstacle")), ...pieces]) {
    const state = partState(part, picture);
    if (element.type === "autonomous_line") continue; // (on the floor already)
    if (element.type === "obstacle" && state.selected && element.trajectory?.length) drawWay(ctx, view, colors, part, element.trajectory);
    const color = element.color ?? (element.type === "piece" ? colors.piece : colors.obstacle);
    const trace = () => {
      if (element.type === "obstacle" && element.shape === "rect") {
        const [length, width] = element.size_in ?? [1, 1];
        polygon(ctx, view, rotated(part, [[length / 2, width / 2], [length / 2, -width / 2], [-length / 2, -width / 2], [-length / 2, width / 2]]));
      } else if (element.type === "obstacle" && element.shape === "polygon") {
        polygon(ctx, view, rotated(part, element.points_in ?? []));
      } else {
        const [sx, sy] = toScreen(view, part.x, part.y);
        ctx.beginPath();
        ctx.arc(sx, sy, Math.max(1.5, (part.size / 2) * view.scale), 0, 2 * Math.PI);
      }
    };
    trace();
    if (awayAtStart(element)) {
      // not there yet: what's under it shows, through a hatching of its color inside a dotted edge
      ctx.save();
      ctx.clip();
      const [sx, sy] = toScreen(view, part.x, part.y);
      const reach = (part.size / 2) * view.scale + HATCH_PX;
      ctx.beginPath();
      for (let d = -2 * reach; d <= 2 * reach; d += HATCH_PX) {
        ctx.moveTo(sx + d - reach, sy + reach);
        ctx.lineTo(sx + d + reach, sy - reach);
      }
      ctx.strokeStyle = color;
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.restore();
      trace();
      ctx.setLineDash([1.5, 3]);
      ctx.strokeStyle = outline(colors, state, state.selected || state.hovered ? colors.ink : colors.ink2);
      ctx.lineWidth = state.error || state.warning || state.hovered ? 2.5 : 1.75;
      ctx.stroke();
      ctx.setLineDash([]);
      if (state.hovered || state.selected) label(ctx, view, colors, part.x, part.y, `${part.label}, away at the start`, "center", 0, -((part.size / 2) * view.scale + 6));
      continue;
    }
    const solid = element.type === "piece" || element.solid !== false;
    const style = elementStyle(color, solid, colors);
    ctx.fillStyle = element.type === "piece" ? withAlpha(color, 0.9) : style.fill;
    ctx.fill();
    ctx.setLineDash(style.dash);
    ctx.strokeStyle = outline(colors, state, element.type === "piece" ? colors.surface : style.edge);
    ctx.lineWidth = state.error || state.warning || state.hovered ? 2.5 : 1.5;
    ctx.stroke();
    ctx.setLineDash([]);
    if (state.hovered || state.selected) label(ctx, view, colors, part.x, part.y, part.label, "center", 0, -((part.size / 2) * view.scale + 6));
  }
  for (const { part, element } of placed) {
    if (element.type === "autonomous_line" && (part.path === picture.hovered || part.path === picture.selected)) label(ctx, view, colors, part.x, part.y, part.label, "center", 0, -(grabRadius(part, view) + 6));
  }
  drawSelection(ctx, view, colors, picture);
}

/** Whether an element isn't on the field when a run starts: the robot code puts it there. */
export function awayAtStart(element: FieldElement): boolean {
  return element.type === "obstacle" && element.present === false;
}

/** A mark of the diagram's key: how it's drawn (a swatch's class in styles.css), and what it says. */
export type KeyMark = readonly [swatch: string, text: string];

/** What a field's diagram needs a key for: how the obstacles away at the start are told from
 * those that are there (nothing, for a field with none away). */
export function fieldKey(field: FieldConfig): KeyMark[] {
  const obstacles = (field.elements ?? []).filter((e) => e.type === "obstacle");
  if (!obstacles.some(awayAtStart)) return [];
  const there = obstacles.filter((e) => !awayAtStart(e));
  return [
    ...(there.some((e) => e.solid !== false) ? [["there", "On the field at the start"] as const] : []),
    ...(there.some((e) => e.solid === false) ? [["low", "On it, and driven through"] as const] : []),
    ["away", "Away at the start"],
  ];
}

/** The way a scripted obstacle goes, from where it starts to each point of its path in turn. */
function drawWay(ctx: CanvasRenderingContext2D, view: View, colors: Palette, part: Part, path: readonly (readonly number[])[]): void {
  const points = [[part.x, part.y], ...path.map(([, x, y]) => [x, y])].map(([x, y]) => toScreen(view, x, y));
  ctx.beginPath();
  points.forEach(([sx, sy], i) => (i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy)));
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = colors.focus;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.setLineDash([]);
  for (const [sx, sy] of points.slice(1)) {
    ctx.beginPath();
    ctx.arc(sx, sy, 3, 0, 2 * Math.PI);
    ctx.fillStyle = colors.focus;
    ctx.fill();
  }
}

// --- selection and handles -------------------------------------------------------------------

function drawSelection(ctx: CanvasRenderingContext2D, view: View, colors: Palette, picture: PlanPicture): void {
  const part = picture.parts.find((p) => p.path === picture.selected);
  if (!part) return;
  const [sx, sy] = toScreen(view, part.x, part.y);
  const radius = grabRadius(part, view);
  ctx.beginPath();
  ctx.arc(sx, sy, radius + 3, 0, 2 * Math.PI);
  ctx.strokeStyle = colors.focus;
  ctx.lineWidth = 2;
  ctx.stroke();
  const handle = handlePoint(part, view);
  if (handle) {
    const heading = (part.heading ?? 0) * DEG;
    ctx.beginPath();
    ctx.moveTo(sx + (radius + 3) * Math.cos(heading), sy - (radius + 3) * Math.sin(heading));
    ctx.lineTo(handle[0], handle[1]);
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(handle[0], handle[1], HANDLE_RADIUS_PX, 0, 2 * Math.PI);
    ctx.fillStyle = colors.surface;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.stroke();
  }
}

/** How far from a part's center it can be grabbed, in pixels. */
export function grabRadius(part: Part, view: View): number {
  return Math.max(MIN_GRAB_PX, (part.size / 2) * view.scale);
}

/** Where a turnable part's handle is, on the screen; null if it can't be turned. */
export function handlePoint(part: Part, view: View): [number, number] | null {
  if (part.heading === null || part.headingKey === null) return null;
  const [sx, sy] = toScreen(view, part.x, part.y);
  const reach = grabRadius(part, view) + 3 + HANDLE_GAP_PX;
  const heading = part.heading * DEG;
  return [sx + reach * Math.cos(heading), sy - reach * Math.sin(heading)];
}

/** Whether (px, py) is on a line's tape, as near as a part is grabbed. */
function onTape(part: Part, tape: NonNullable<Part["tape"]>, view: View, px: number, py: number): boolean {
  const slop = GRAB_SLOP_PX / view.scale;
  const [x, y] = toField(view, px, py);
  const [c, s] = [Math.cos((part.heading ?? 0) * DEG), Math.sin((part.heading ?? 0) * DEG)];
  const [along, aside] = [(x - part.x) * c + (y - part.y) * s, (y - part.y) * c - (x - part.x) * s].map(Math.abs);
  if (aside > Math.max(tape.width, MIN_TAPE_PX / view.scale) / 2 + slop) return false;
  if (tape.length !== null) return along <= tape.length / 2 + slop;
  return Math.abs(x) <= tape.walls[0] / 2 + slop && Math.abs(y) <= tape.walls[1] / 2 + slop;
}

/** What's under the pointer at (px, py): the selected part's turn handle first, then the
 * nearest part that can be grabbed there (the smallest, when they overlap; a line is as big as
 * it's long). */
export function hitPart(parts: Part[], view: View, px: number, py: number, selected: string | null): { part: Part; turn: boolean } | null {
  const chosen = parts.find((p) => p.path === selected);
  const handle = chosen ? handlePoint(chosen, view) : null;
  if (chosen && handle && Math.hypot(px - handle[0], py - handle[1]) <= HANDLE_RADIUS_PX + GRAB_SLOP_PX) {
    return { part: chosen, turn: true };
  }
  const across = ({ size, tape }: Part) => (tape ? (tape.length ?? Infinity) : size);
  let best: Part | null = null;
  for (const part of parts) {
    const [sx, sy] = toScreen(view, part.x, part.y);
    const near = Math.hypot(px - sx, py - sy) <= grabRadius(part, view) + GRAB_SLOP_PX;
    if (!near && !(part.tape && onTape(part, part.tape, view, px, py))) continue;
    if (!best || across(part) < across(best)) best = part;
  }
  return best ? { part: best, turn: false } : null;
}

// --- drawing helpers -------------------------------------------------------------------------

function rotated(part: Part, points: [number, number][]): [number, number][] {
  const heading = (part.heading ?? 0) * DEG;
  const c = Math.cos(heading);
  const s = Math.sin(heading);
  return points.map(([x, y]) => [part.x + c * x - s * y, part.y + s * x + c * y]);
}

function polygon(ctx: CanvasRenderingContext2D, view: View, points: [number, number][]): void {
  ctx.beginPath();
  points.forEach(([x, y], i) => {
    const [sx, sy] = toScreen(view, x, y);
    if (i === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  });
  ctx.closePath();
}

function line(ctx: CanvasRenderingContext2D, view: View, a: [number, number], b: [number, number]): void {
  const [ax, ay] = toScreen(view, ...a);
  const [bx, by] = toScreen(view, ...b);
  ctx.beginPath();
  ctx.moveTo(ax, ay);
  ctx.lineTo(bx, by);
}

function label(
  ctx: CanvasRenderingContext2D,
  view: View,
  colors: Palette,
  x: number,
  y: number,
  text: string,
  align: CanvasTextAlign,
  dx: number,
  dy: number,
): void {
  const [sx, sy] = toScreen(view, x, y);
  ctx.font = FONT;
  ctx.textAlign = align;
  ctx.lineWidth = 3;
  ctx.strokeStyle = colors.page;
  ctx.strokeText(text, sx + dx, sy + dy);
  ctx.fillStyle = colors.ink2;
  ctx.fillText(text, sx + dx, sy + dy);
  ctx.textAlign = "start";
}
