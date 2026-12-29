import type { KeyboardEvent } from "react";
import { useEffect, useRef, useState } from "react";
import { api } from "../api";
import { frontOf } from "../body";
import { snapAxis, snapHeading, wrapHeading } from "../configdoc";
import { dot, drawElements, drawField, markFront, place, traceBody } from "../draw";
import type { Palette } from "../palette";
import { readPalette, withAlpha } from "../palette";
import type { ConfigEdit, Preview } from "../protocol";
import type { Placed, Places, Written } from "../scenariodesign";
import { endOf, placedName, placedOf, placeEdits, placesOf, putAt, turnedTo, turns } from "../scenariodesign";
import type { Pose } from "../startpose";
import { blockedBy, FINE, hitStart, keepInside, SNAP } from "../startpose";
import { onThemeChange } from "../theme";
import type { View } from "../view";
import { fitView, toField, toScreen } from "../view";

const HANDLE_PX = 7;
const GRAB_PX = HANDLE_PX + 5;
const START_GAP_PX = 14; // from the robot's front to the handle that turns it
const END_GAP_PX = 34; // and to the one of the heading its task ends at (past the start's)

interface Held {
  placed: Placed;
  turning: boolean;
  from: [number, number]; // where the pointer went down, in inches
  before: Places;
}

/** A scenario on its field: the robot where each trial starts, and where its task sends it (a
 * point, a pose, a heading, how far it drives, or a path's points), each dragged or moved by
 * keys, and written into the YAML in place as the forms' boxes are. One of them is picked (its
 * button under the field has the keyboard, or it's the last one dragged): the arrow keys move it,
 * [ and ] turn it. */
export function ScenarioField(props: {
  written: Written;
  robot: string | null; // the scenario's, as workspace paths, when each loads
  field: string | null;
  walls: string | null; // said where the field isn't the scenario's own: why it's an empty one
  refresh: unknown; // another value: a config may have changed on disk
  stale: boolean; // the YAML doesn't read just now
  onEdits: (edits: ConfigEdit[]) => Promise<void>;
  onUndo: () => void;
  onRedo: () => void;
}) {
  const { robot, field, refresh } = props;
  const [preview, setPreview] = useState<Preview | null>(null);
  const [why, setWhy] = useState<string | null>(null);
  useEffect(() => {
    if (!robot) return setPreview(null);
    let current = true;
    api
      .preview(robot, field)
      .then((made) => {
        if (!current) return;
        setPreview("preview" in made ? made.preview : null);
        setWhy("problem" in made ? made.problem.error : null);
      })
      .catch((error: Error) => current && setWhy(error.message));
    return () => {
      current = false;
    };
  }, [robot, field, refresh]);

  // moved here and not written yet: drawn where it is, and where the next key moves it from
  const [ahead, setAhead] = useState<Places | null>(null);
  const writing = useRef(0);
  const places = ahead ?? placesOf(props.written);
  const now = useRef(places);
  now.current = places;
  const [pickedAt, setPicked] = useState<Placed>("start");
  const things = placedOf(places);
  const picked = things.includes(pickedAt) ? pickedAt : "start";

  const show = (next: Places | null) => {
    if (next) now.current = next;
    setAhead(next);
  };
  const write = (before: Places, after: Places) => {
    const edits = placeEdits(before, after);
    if (!edits.length) return writing.current || show(null);
    show(after);
    writing.current += 1;
    props
      .onEdits(edits)
      .catch(() => {}) // (the editor says why; it's drawn as the text has it)
      .finally(() => {
        writing.current -= 1;
        if (!writing.current) show(null);
      });
  };

  const size = preview?.field.size ?? [144, 144];
  /** A thing moved to (x, y): the start inside the walls, the rest no further than them. */
  const put = (from: Places, placed: Placed, x: number, y: number, step: number): Places => {
    if (placed === "start" && preview) {
      const [sx, sy] = keepInside([x, y, from.start.heading], preview.robot, size);
      return putAt(from, placed, sx, sy, step);
    }
    const inside = (v: number, side: number) => Math.min(Math.max(v, -side / 2), side / 2);
    return putAt(from, placed, inside(x, size[0]), inside(y, size[1]), step);
  };
  const spotOf = (from: Places, placed: Placed): [number, number] => {
    if (placed === "start") return [from.start.x, from.start.y];
    if (typeof placed === "number") return from.waypoints[placed];
    const end = endOf(from);
    return end ? [end.x, end.y] : [from.start.x, from.start.y];
  };

  const live = useRef({ props, preview, picked, put, spotOf, write, show, setPicked });
  live.current = { props, preview, picked, put, spotOf, write, show, setPicked };
  const canvas = useRef<HTMLCanvasElement>(null);
  const box = useRef<HTMLDivElement>(null);
  const readout = useRef<HTMLDivElement>(null);
  const redraw = useRef<() => void>(() => {});

  const drawn = preview !== null;
  useEffect(() => {
    const element = canvas.current;
    const container = box.current;
    const ctx = element?.getContext("2d");
    if (!element || !container || !ctx) return;
    let view: View | null = null;
    let colors: Palette = readPalette();
    let held: Held | null = null;
    let pending = 0;

    const gap = (px: number) => px / view!.scale;
    /** The handle that turns a thing: ahead of the robot's front there. */
    const handleOf = (at: Places, placed: "start" | "target"): [number, number] | null => {
      const body = live.current.preview!.robot;
      if (placed === "start") return place([at.start.x, at.start.y, at.start.heading], frontOf(body) + gap(START_GAP_PX), 0);
      const end = endOf(at);
      return end && at.heading !== null ? place([end.x, end.y, at.heading], frontOf(body) + gap(at.target ? START_GAP_PX : END_GAP_PX), 0) : null;
    };
    const line = (points: readonly (readonly [number, number])[], color: string, width: number, dash: number[] = []) => {
      ctx.beginPath();
      points.forEach(([x, y], i) => {
        const [sx, sy] = toScreen(view!, x, y);
        if (i) ctx.lineTo(sx, sy);
        else ctx.moveTo(sx, sy);
      });
      ctx.setLineDash(dash);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.stroke();
      ctx.setLineDash([]);
    };
    const body = (pose: Pose, color: string, fill: number, width: number, dash: number[] = []) => {
      const shape = live.current.preview!.robot;
      traceBody(ctx, view!, shape, pose);
      ctx.fillStyle = withAlpha(color, fill);
      ctx.fill();
      ctx.setLineDash(dash);
      ctx.strokeStyle = color;
      ctx.lineWidth = width;
      ctx.stroke();
      ctx.setLineDash([]);
      markFront(ctx, view!, shape, pose, width + 1.5);
    };
    const handle = ([x, y]: readonly [number, number], shape: "square" | "round" | "diamond", color: string, on: boolean) => {
      const [sx, sy] = toScreen(view!, x, y);
      ctx.beginPath();
      if (shape === "round") ctx.arc(sx, sy, HANDLE_PX - 1, 0, 2 * Math.PI);
      else if (shape === "square") ctx.rect(sx - HANDLE_PX, sy - HANDLE_PX, 2 * HANDLE_PX, 2 * HANDLE_PX);
      else {
        for (const [dx, dy] of [[0, -1], [1, 0], [0, 1], [-1, 0]]) ctx.lineTo(sx + dx * (HANDLE_PX + 2), sy + dy * (HANDLE_PX + 2));
        ctx.closePath();
      }
      ctx.fillStyle = on ? color : colors.surface;
      ctx.fill();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.stroke();
    };

    const draw = () => {
      pending = 0;
      const { preview: p, picked: on, props: given } = live.current;
      if (!view || !p) return;
      const at = now.current;
      ctx.fillStyle = colors.page;
      ctx.fillRect(0, 0, view.width, view.height);
      drawField(ctx, view, colors, p.field.size, p.field.lines);
      drawElements(ctx, view, colors, p, p.pieces);
      ctx.globalAlpha = given.stale ? 0.45 : 1;
      const color = (placed: Placed) => (placed === on ? colors.focus : colors.target);
      const { start } = at;
      const pose: Pose = [start.x, start.y, start.heading];
      const end = endOf(at);
      // the way there, as the crow flies; the robot where the task leaves it, if it says how
      if (at.waypoints.length) line([[start.x, start.y], ...at.waypoints], colors.target, 1.5, [5, 4]);
      else if (end && (end.x !== start.x || end.y !== start.y)) line([[start.x, start.y], [end.x, end.y]], color("target"), 1.5, [5, 4]);
      if (end && end.heading !== null && (at.target || at.distance !== null)) body([end.x, end.y, end.heading], color("target"), 0.05, 1.25, [4, 3]);
      const blocked = blockedBy(pose, p.robot, { size: p.field.size, obstacles: p.field.obstacles }).length > 0;
      const ink = blocked ? colors.critical : on === "start" ? colors.focus : colors.ink;
      body(pose, ink, 0.12, on === "start" ? 2.5 : 2);
      dot(ctx, view, start.x, start.y, 3, ink);
      const startHandle = handleOf(at, "start")!;
      line([place(pose, frontOf(p.robot), 0), startHandle], ink, 1.5);
      handle(startHandle, "round", ink, held?.placed === "start" && held.turning);
      const endHandle = handleOf(at, "target");
      if (endHandle) {
        line([at.target ? place([end!.x, end!.y, at.heading!], frontOf(p.robot), 0) : [start.x, start.y], endHandle], color("target"), 1.5);
        handle(endHandle, "round", color("target"), held?.placed === "target" && held.turning);
      }
      if (end && (at.target || at.distance !== null)) handle([end.x, end.y], "square", color("target"), held?.placed === "target" && !held.turning);
      ctx.font = "bold 11px system-ui, -apple-system, 'Segoe UI', sans-serif";
      ctx.textAlign = "center";
      at.waypoints.forEach((point, k) => {
        handle(point, "diamond", color(k), held?.placed === k);
        const [sx, sy] = toScreen(view!, ...point);
        ctx.lineWidth = 3;
        ctx.strokeStyle = colors.surface;
        ctx.strokeText(String(k + 1), sx, sy - HANDLE_PX - 6);
        ctx.fillStyle = colors.ink;
        ctx.fillText(String(k + 1), sx, sy - HANDLE_PX - 6);
      });
      ctx.textAlign = "start";
      ctx.globalAlpha = 1;
      element.dataset.view = `${view.scale.toFixed(4)},${view.cx.toFixed(3)},${view.cy.toFixed(3)}`;
    };
    const schedule = () => {
      if (!pending) pending = requestAnimationFrame(draw);
    };
    redraw.current = schedule;
    const sizeCanvas = () => {
      const dpr = window.devicePixelRatio || 1;
      const [width, height] = [container.clientWidth, container.clientHeight];
      element.width = Math.max(1, Math.round(width * dpr));
      element.height = Math.max(1, Math.round(height * dpr));
      element.style.width = `${width}px`;
      element.style.height = `${height}px`;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      const [w, h] = live.current.preview!.field.size;
      view = fitView(w, h, width, height, 10);
      schedule();
    };
    const observer = new ResizeObserver(sizeCanvas);
    observer.observe(container);
    sizeCanvas();
    const stopTheme = onThemeChange(() => {
      colors = readPalette();
      schedule();
    });

    const local = (event: PointerEvent): [number, number] => {
      const rect = element.getBoundingClientRect();
      return [event.clientX - rect.left, event.clientY - rect.top];
    };
    /** What a pointer there takes hold of: the handles, what's picked first, then the robot. */
    const hit = (px: number, py: number): { placed: Placed; turning: boolean } | null => {
      const at = now.current;
      const near = (point: readonly [number, number] | null) => {
        if (!point) return false;
        const [sx, sy] = toScreen(view!, ...point);
        return Math.hypot(px - sx, py - sy) <= GRAB_PX;
      };
      const { picked: on, spotOf: spot } = live.current;
      for (const placed of [on, ...placedOf(at).reverse()]) {
        if (typeof placed !== "number" && turns(at, placed) && near(handleOf(at, placed))) return { placed, turning: true };
        if (placed !== "start" && (typeof placed === "number" || at.target || at.distance !== null) && near(spot(at, placed))) return { placed, turning: false };
      }
      const { x, y, heading } = at.start;
      return hitStart([x, y, heading], live.current.preview!.robot, toField(view!, px, py), 0, 0) === "move" ? { placed: "start", turning: false } : null;
    };
    const moved = (point: [number, number], fine: boolean): Places => {
      const { placed, turning, from, before } = held!;
      const step = fine ? FINE : SNAP;
      if (turning) {
        const [x, y] = live.current.spotOf(before, placed);
        return turnedTo(before, placed, snapHeading(point[0] - x, point[1] - y, step.turn));
      }
      const [x, y] = live.current.spotOf(before, placed);
      return live.current.put(before, placed, snapAxis(x, point[0] - from[0], step.move), snapAxis(y, point[1] - from[1], step.move), step.move);
    };
    const say = (text: string, event?: PointerEvent) => {
      const tip = readout.current;
      if (!tip) return;
      tip.textContent = text;
      tip.hidden = !text;
      if (!event) return;
      const [px, py] = local(event);
      // (in the panel, which cuts what's past its edge off: on the pointer's other side there)
      const left = px + 14 + tip.offsetWidth > container.clientWidth ? px - 14 - tip.offsetWidth : px + 14;
      tip.style.left = `${Math.max(0, left)}px`;
      tip.style.top = `${Math.min(py + 14, container.clientHeight - tip.offsetHeight)}px`;
    };
    const onDown = (event: PointerEvent) => {
      if (event.button !== 0 || !view) return;
      element.focus();
      const [px, py] = local(event);
      const found = live.current.props.stale ? null : hit(px, py);
      if (!found) return;
      live.current.setPicked(found.placed);
      held = { ...found, from: toField(view, px, py), before: now.current };
      element.setPointerCapture(event.pointerId);
      schedule();
    };
    const onMove = (event: PointerEvent) => {
      if (!view) return;
      const [px, py] = local(event);
      if (!held) {
        const over = live.current.props.stale ? null : hit(px, py);
        element.style.cursor = !over ? "" : over.turning ? "crosshair" : "move";
        return;
      }
      const next = moved(toField(view, px, py), event.shiftKey);
      live.current.show(next);
      say(reading(next, held.placed, held.turning), event);
    };
    const onUp = () => {
      if (!held) return;
      const { before } = held;
      held = null;
      say("");
      live.current.write(before, now.current);
      schedule();
    };
    element.addEventListener("pointerdown", onDown);
    element.addEventListener("pointermove", onMove);
    element.addEventListener("pointerup", onUp);
    element.addEventListener("pointercancel", onUp);
    return () => {
      cancelAnimationFrame(pending);
      observer.disconnect();
      stopTheme();
      element.removeEventListener("pointerdown", onDown);
      element.removeEventListener("pointermove", onMove);
      element.removeEventListener("pointerup", onUp);
      element.removeEventListener("pointercancel", onUp);
    };
  }, [drawn, size[0], size[1]]);
  useEffect(() => redraw.current());

  const onKey = (event: KeyboardEvent) => {
    const mod = event.ctrlKey || event.metaKey;
    const key = event.key.toLowerCase();
    if (mod && (key === "z" || key === "y")) {
      event.preventDefault();
      if (key === "y" || event.shiftKey) props.onRedo();
      else props.onUndo();
      return;
    }
    if (mod || event.altKey || props.stale) return;
    const step = event.shiftKey ? FINE : SNAP;
    const at = now.current;
    const nudge = { arrowleft: [-1, 0], arrowright: [1, 0], arrowup: [0, 1], arrowdown: [0, -1] }[key];
    if (nudge) {
      event.preventDefault(); // (nor does the panel scroll)
      const [x, y] = spotOf(at, picked);
      if (picked === "target" && at.distance !== null) {
        // along the line it drives: on with → and ↑, back with ← and ↓
        write(at, { ...at, distance: snapAxis(at.distance, (nudge[0] + nudge[1]) * step.move, step.move) });
      } else {
        write(at, put(at, picked, nudge[0] ? snapAxis(x, nudge[0] * step.move, step.move) : x, nudge[1] ? snapAxis(y, nudge[1] * step.move, step.move) : y, step.move));
      }
    } else if ((key === "[" || key === "]" || key === "{" || key === "}") && turns(at, picked)) {
      event.preventDefault();
      const heading = picked === "start" ? at.start.heading : at.heading!;
      write(at, turnedTo(at, picked, wrapHeading(heading + (key === "]" || key === "}" ? step.turn : -step.turn))));
    }
  };

  if (!robot) return <p className="muted small">It's drawn once its robot loads.</p>;
  return (
    <div className="scenario-field" onKeyDown={onKey}>
      {preview ? (
        <div className="diagram" ref={box}>
          <canvas
            ref={canvas}
            tabIndex={0}
            role="img"
            aria-label="The scenario on its field: drag the robot to where it starts, and its task's target or its path's points; a round handle turns it. Arrow keys move the one picked, [ and ] turn it."
            data-testid="scenario-diagram"
          />
          <div className="readout-tip" ref={readout} hidden aria-live="polite" data-testid="scenario-readout" />
        </div>
      ) : (
        <p className={`small ${why ? "bad" : "muted"}`}>{why ?? "Drawing its field…"}</p>
      )}
      {preview && (
        <>
          <div className="design-add" role="group" aria-label="What the arrow keys move">
            {things.map((placed) => (
              <button
                key={placed}
                type="button"
                className={`small${placed === picked ? " on" : ""}`}
                aria-pressed={placed === picked}
                aria-label={placedName(placed)}
                onClick={() => setPicked(placed)}
                onFocus={() => setPicked(placed)}
                title={`The arrow keys move ${placed === "start" ? "where the robot starts" : placed === "target" ? "where its task sends it" : `the path's point ${placed + 1}`}${turns(places, placed) ? ", [ and ] turn it" : ""} (Shift: finer)`}
                data-testid={`pick-${typeof placed === "number" ? `waypoint-${placed}` : placed}`}
              >
                {typeof placed === "number" ? placed + 1 : placedName(placed)}
              </button>
            ))}
            <span className="muted small" data-testid="scenario-picked">
              {reading(places, picked, false)}
            </span>
          </div>
          {props.walls && <p className="muted small">{props.walls}</p>}
        </>
      )}
    </div>
  );
}

/** Where a thing is, in words: "Target: (30, 30), 90°", or as it's turned, "Target: 90°". */
function reading(places: Places, placed: Placed, turning: boolean): string {
  const name = placedName(placed);
  if (typeof placed === "number") return `${name}: (${places.waypoints[placed]?.join(", ")})`;
  const heading = placed === "start" ? places.start.heading : places.heading;
  if (turning) return `${name}: ${heading}°`;
  if (placed === "start") return `${name}: (${places.start.x}, ${places.start.y}), ${heading}°`;
  if (places.distance !== null) return `${name}: ${Math.abs(places.distance)} in ${places.distance < 0 ? "back" : "ahead"}`;
  if (!places.target) return `${name}: ${heading}°`;
  return `${name}: (${places.target.join(", ")})${heading === null ? "" : `, ${heading}°`}`;
}
