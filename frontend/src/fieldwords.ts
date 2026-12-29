// What the field shows, in words, for somebody who can't see it (components/FieldView.tsx puts
// them beside the canvas): where the robot is and which way it faces, where its code thinks it
// is, what's near it, which of the field's elements are gone, and what the key's layers show.
// The field is as it's drawn, from above: x to the right, y up; its walls are the left, the
// right, the top and the bottom one. What's near the robot is told from the robot.

import type { Body } from "./body";
import { extentOf, loopsOf, signedDistance } from "./body";
import { listing } from "./desktop";
import type { Layers, Picture, Shape } from "./draw";
import { elementsOn } from "./draw";
import { fixed, formatTime, poseError, wrapDegrees } from "./pose";
import type { FieldScene, SessionState } from "./protocol";
import { leftOut, sensorUse, useText } from "./sensoruse";

type Pose = readonly [number, number, number];
type Point = readonly [number, number];
type Element = FieldScene["obstacles"][number];

/** What the picture is of, and when. */
export interface Moment {
  kind: "live" | "recording" | "preview" | "log";
  state: SessionState | null; // the live run's
  t: number | null; // the run's time, or the log's; null: it hasn't one yet
  end: number | null; // a recording's
}

const DEG = Math.PI / 180;
const MM_PER_IN = 25.4;
export const NEAR_IN = 24; // a tile
const MOST_NEAR = 4; // things near the robot named, the nearest first
const MOST_GONE = 6; // elements gone named
const SLIDING = 0.99; // the share of its grip in use of a wheel that slides
const MOVING_IN_S = 0.5;
const PHASES: Record<string, string> = { initialize: ", while its program starts (initialize)", autonomous: ", in autonomous", opcontrol: ", in driver control", disabled: ", disabled" };

const FACING = ["right", "up and to the right", "up", "up and to the left", "left", "down and to the left", "down", "down and to the right"];
const OFF = ["to the right of", "up and to the right of", "above", "up and to the left of", "to the left of", "down and to the left of", "below", "down and to the right of"];
const ABOUT = ["ahead of it", "ahead to its left", "to its left", "behind to its left", "behind it", "behind to its right", "to its right", "ahead to its right"];

const eighth = (degrees: number) => ((Math.round(degrees / 45) % 8) + 8) % 8;
/** Where a point `dx`, `dy` from another is, on the field as it's drawn. */
const off = (dx: number, dy: number) => OFF[eighth(Math.atan2(dy, dx) / DEG)];
/** Where a point is, seen from a robot (forward, left). */
const about = (forward: number, left: number) => ABOUT[eighth(Math.atan2(left, forward) / DEG)];
const whole = (degrees: number) => ((Math.round(degrees) % 360) + 360) % 360;

/** A field point in the robot's frame: forward, left. */
function seen(pose: Pose, [x, y]: Point): [number, number] {
  const [c, s] = [Math.cos(pose[2] * DEG), Math.sin(pose[2] * DEG)];
  const [dx, dy] = [x - pose[0], y - pose[1]];
  return [c * dx + s * dy, -s * dx + c * dy];
}

/** The part of the field a point is in: its middle, a side of it, or a corner. */
function part([x, y]: Point, [w, h]: Point): string {
  const side = x < -w / 6 ? "left" : x > w / 6 ? "right" : "";
  const end = y > h / 6 ? "top" : y < -h / 6 ? "bottom" : "";
  if (!side && !end) return "in the middle of the field";
  return side && end ? `in the field's ${end} ${side}` : `on the field's ${side || end} side`;
}

const crosses = (a: Point, b: Point, c: Point, d: Point) => {
  const turn = (p: Point, q: Point, r: Point) => Math.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]));
  return turn(a, b, c) * turn(a, b, d) < 0 && turn(c, d, a) * turn(c, d, b) < 0;
};

/** How far an element is from the robot's edge (0 or less: they overlap), and the point of it
 * nearest the robot's middle, in the robot's frame. */
function apart(body: Body, pose: Pose, element: Element): { gap: number; at: [number, number] } {
  const loops = loopsOf(body);
  if (element.shape === "circle") {
    const [u, v] = seen(pose, [element.x, element.y]);
    const far = Math.hypot(u, v) || 1;
    const k = Math.max(0, far - element.radius) / far;
    return { gap: signedDistance(loops, u, v) - element.radius, at: [u * k, v * k] };
  }
  const points = element.points.map((p) => seen(pose, p));
  let gap = Infinity;
  for (const [u, v] of points) gap = Math.min(gap, signedDistance(loops, u, v));
  for (const loop of loops) for (const [u, v] of loop) gap = Math.min(gap, signedDistance([points], u, v));
  let at = points[0] ?? [0, 0];
  let nearest = Infinity;
  points.forEach(([x0, y0], i) => {
    const [x1, y1] = points[(i + 1) % points.length];
    if (gap > 0) for (const loop of loops) loop.forEach((p, j) => crosses([x0, y0], [x1, y1], p, loop[(j + 1) % loop.length]) && (gap = 0));
    const [dx, dy] = [x1 - x0, y1 - y0];
    const t = Math.max(0, Math.min(1, -(x0 * dx + y0 * dy) / (dx * dx + dy * dy || 1)));
    const near: [number, number] = [x0 + t * dx, y0 + t * dy];
    if (Math.hypot(...near) < nearest) [nearest, at] = [Math.hypot(...near), near];
  });
  return { gap, at };
}

interface Near {
  name: string;
  gap: number;
  where: string;
  solid: boolean;
}

/** What's around the robot at `pose`, the nearest first: the field's elements (each name once, by
 * its nearest part), its loose pieces and its walls. */
function around(scene: Shape, pose: Pose, elements: readonly Element[], pieces: readonly Point[]): Near[] {
  const found = new Map<string, Near>();
  const add = (near: Near) => {
    const before = found.get(near.name);
    if (!before || near.gap < before.gap) found.set(near.name, near);
  };
  for (const element of elements) {
    const { gap, at } = apart(scene.robot, pose, element);
    add({ name: element.name, gap, where: about(...at), solid: element.solid });
  }
  pieces.forEach((at, i) => {
    const radius = scene.field.pieces[i]?.radius ?? 1.5;
    const [u, v] = seen(pose, at);
    add({ name: "a game piece", gap: signedDistance(loopsOf(scene.robot), u, v) - radius, where: about(u, v), solid: true });
  });
  const [w, h] = scene.field.size;
  const [left, right, bottom, top] = extentOf(scene.robot, pose[2]);
  const [c, s] = [Math.cos(pose[2] * DEG), Math.sin(pose[2] * DEG)];
  const walls: [string, number, number, number][] = [
    ["left", pose[0] + left + w / 2, -1, 0],
    ["right", w / 2 - pose[0] - right, 1, 0],
    ["bottom", pose[1] + bottom + h / 2, 0, -1],
    ["top", h / 2 - pose[1] - top, 0, 1],
  ];
  for (const [name, gap, dx, dy] of walls) add({ name: `the ${name} wall`, gap, where: about(c * dx + s * dy, -s * dx + c * dy), solid: true });
  return [...found.values()].sort((a, b) => a.gap - b.gap);
}

function nearText({ name, gap, where, solid }: Near): string {
  if (gap < 0.5) return solid ? `${name} (touching it, ${where})` : `${name} (under it)`;
  return `${name} (${Math.max(1, Math.round(gap))} in ${where})`;
}

function nearSentence(scene: Shape, pose: Pose, elements: readonly Element[], pieces: readonly Point[]): string {
  const all = around(scene, pose, elements, pieces);
  const near = all.filter((one) => one.gap < NEAR_IN);
  if (!near.length) return `Nothing is within ${NEAR_IN} in of it. The nearest: ${nearText(all[0])}.`;
  const more = near.length - MOST_NEAR;
  return `Near it: ${listing([...near.slice(0, MOST_NEAR).map(nearText), ...(more > 0 ? [`${more} more within ${NEAR_IN} in`] : [])])}.`;
}

/** "x 33.3, y 1.1 in, on the field's right side, facing left (180°)". */
function poseText(pose: Pose, size: Point): string {
  return `x ${fixed(pose[0])}, y ${fixed(pose[1])} in, ${part([pose[0], pose[1]], size)}, facing ${FACING[eighth(pose[2])]} (${whole(pose[2])}°)`;
}

function whenText(moment: Moment, phase: string | null): string {
  const at = moment.t === null ? null : formatTime(moment.t);
  const during = PHASES[phase ?? ""] ?? "";
  if (moment.kind === "recording") return `The recorded run at ${at} of ${formatTime(moment.end ?? 0)}${during}.`;
  if (moment.kind === "log") return at === null ? "A real robot's log, which hasn't begun: it starts with the run beside it." : `A real robot's log at ${at}: what its code thought, not where it was.`;
  if (moment.kind === "preview") return "Before a run: the robot where it will start.";
  if (at === null) return moment.state === "error" ? "The run couldn't start." : "A run is starting.";
  const state = moment.state === "running" ? "The run is going" : moment.state === "paused" ? "The run is paused" : "The run has ended";
  return `${state}, at ${at}${during}.`;
}

/** Where the code thinks the robot is, against where it is. */
function estimateText(estimate: Pose | null, pose: Pose): string {
  if (!estimate) return "Its code hasn't said where it thinks it is.";
  const [far, degrees] = poseError(estimate, pose);
  if (far < 0.5 && degrees < 1) return `Its code thinks it's there too, to within ${fixed(Math.max(far, 0.1))} in and ${fixed(Math.max(degrees, 0.1))}°.`;
  const place = far < 0.5 ? "there" : `${fixed(far)} in ${off(estimate[0] - pose[0], estimate[1] - pose[1])} there`;
  const turned = wrapDegrees(estimate[2] - pose[2]);
  const facing = degrees < 1 ? "facing the same way" : `facing ${fixed(degrees)}° further to its ${turned > 0 ? "left" : "right"}`;
  return `Its code thinks it's ${place}, ${facing}.`;
}

/** The elements the robot's code has taken off the field since the run started, or put on it. */
function goneText(field: FieldScene, offField: readonly string[] | null | undefined): string[] {
  if (!offField) return [];
  const now = new Set(offField);
  const names = (elements: readonly Element[] | undefined) => [...new Set((elements ?? []).map((element) => element.name))];
  const said = (some: string[]) => listing([...some.slice(0, MOST_GONE), ...(some.length > MOST_GONE ? [`${some.length - MOST_GONE} more`] : [])]);
  const gone = names(field.obstacles).filter((name) => now.has(name));
  const put = names(field.off_field).filter((name) => !now.has(name));
  return [...(gone.length ? [`Gone from the field since the start: ${said(gone)}.`] : []), ...(put.length ? [`Put on it since: ${said(put)}.`] : [])];
}

const LAYER_NAMES: Record<keyof Layers, string> = {
  trails: "the paths",
  estimate: "where its code thinks it is",
  beams: "the distance beams",
  forces: "the wheels' side forces",
  drawings: "what its code draws",
};

/** What `picture` shows, a sentence or two for each thing, what matters most first. */
export function fieldWords(picture: Picture, layers: Layers, moment: Moment): string[] {
  const { scene, frame } = picture;
  if (!scene && moment.kind !== "log") return ["The field is empty: no robot is picked."];
  const words = [whenText(moment, frame?.phase ?? null)];
  const size = scene?.field.size ?? [144, 144];
  const pieces = frame?.pieces ?? picture.pieces ?? [];
  const elements = scene ? elementsOn(scene.field, frame) : [];
  const nearby = (pose: Pose) => (scene ? [nearSentence(scene, pose, elements, pieces)] : []);

  if (moment.kind === "log") {
    if (!picture.logged) return words;
    words.push(`Its code thought it was at ${poseText(picture.logged, size)}.`, ...nearby(picture.logged));
  } else if (frame) {
    const speed = frame.speed_in_s > MOVING_IN_S ? `, moving at ${Math.round(frame.speed_in_s)} in/s` : ", standing still";
    words.push(`The robot is at ${poseText(frame.pose, size)}${speed}.`, estimateText(frame.estimate, frame.pose), ...nearby(frame.pose));
    const sliding = frame.wheels.filter((wheel) => wheel[3] >= SLIDING).length;
    if (sliding) words.push(sliding === frame.wheels.length ? "All its wheels are sliding." : `${sliding} of its ${frame.wheels.length} wheels ${sliding === 1 ? "is" : "are"} sliding.`);
    words.push(...goneText(scene!.field, frame.off_field));
  } else if (picture.start) {
    const { pose, blocked } = picture.start;
    words.push(`The robot starts at ${poseText(pose, size)}.`);
    if (blocked.length) words.push(`It would start on top of ${listing(blocked)}: move it clear.`);
    words.push(...nearby(pose));
  }

  // what the layers show
  const target = picture.overlay?.target;
  if (frame && target) {
    const [u, v] = seen(frame.pose, [target[0], target[1]]);
    const far = Math.hypot(u, v);
    words.push(far < 1 ? "It's at its motion's target." : `Its motion's target is ${Math.round(far)} in ${about(u, v)}.`);
  }
  if (layers.trails && frame) {
    const { xs, ys, length } = picture.truth;
    let gone = 0;
    for (let i = 1; i < length; i++) gone += Math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
    if (gone >= 1) words.push(`Its path so far is ${Math.round(gone)} in long.`);
  }
  const sensors = scene?.robot.sensors.filter((sensor) => sensor.kind === "distance") ?? [];
  if (layers.beams && frame && sensors.length) {
    const read = sensors.map((sensor) => {
      const mm = frame.distance[String(sensor.port)];
      const where = about(Math.cos(sensor.heading * DEG), Math.sin(sensor.heading * DEG));
      const use = sensorUse(frame, sensor.port);
      return `${mm === null || mm === undefined ? "nothing" : `${Math.round(mm / MM_PER_IN)} in`} ${where}${leftOut(use) ? ` (${useText(use!)})` : ""}`;
    });
    words.push(`Its distance ${sensors.length === 1 ? "sensor reads" : "sensors read"} ${listing(read)}.`);
  }
  const drawn = layers.drawings ? Object.entries(picture.drawings ?? {}).filter(([, shapes]) => shapes.length > 0) : [];
  if (drawn.length) words.push(`Its code has drawn ${listing(drawn.map(([name]) => name))}.`);
  if (frame) {
    for (const ghost of picture.ghosts ?? []) {
      const [u, v] = seen(frame.pose, [ghost.pose[0], ghost.pose[1]]);
      const far = Math.hypot(u, v);
      words.push(`${ghost.label}, drawn over it, is ${far < 0.5 ? "in the same place" : `${fixed(far)} in ${about(u, v)}`} at this moment.`);
    }
  }
  const hidden = (Object.keys(LAYER_NAMES) as (keyof Layers)[]).filter((layer) => !layers[layer]).map((layer) => LAYER_NAMES[layer]);
  if (hidden.length) words.push(`Not drawn now, by the key's switches: ${listing(hidden)}.`);
  return words;
}
