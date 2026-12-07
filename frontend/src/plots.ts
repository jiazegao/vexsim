// What the Plots tab draws: a chart per quantity (one unit, one axis each) from a run's
// telemetry columns, with the compared runs beside the shown one where a chart has a single
// quantity; and their rows lined up on one time axis.

import type { Telemetry } from "./protocol";

export const MAX_SERIES = 8; // the palette's hues; more motors than this split into charts

export interface SeriesSpec {
  label: string;
  column: string;
  run: number; // 0: the shown run; 1, 2, ...: the compared runs, in order
  slot: number | null; // the palette slot (1-8), or null: grey ink (a compared run)
  dash: readonly number[] | null; // a compared run's dashes
}

export interface ChartSpec {
  id: string;
  title: string;
  unit: string;
  series: SeriesSpec[];
}

export interface RunColumns {
  name: string;
  telemetry: Telemetry;
  dash?: readonly number[]; // a compared run's
}

const TRUE_SLOT = 3; // aqua: the true path's color on the field
const ESTIMATE_SLOT = 1; // blue: the estimate's

function has(telemetry: Telemetry, column: string): boolean {
  return (telemetry.columns[column] ?? []).some((v) => v !== null);
}

/** The charts for the shown run (`runs[0]`) and the compared ones. */
export function chartsFor(runs: RunColumns[], mechanisms: string[] = []): ChartSpec[] {
  if (runs.length === 0) return [];
  const shown = runs[0].telemetry;
  const charts: ChartSpec[] = [];
  /** One quantity: the shown run and every compared run that logged it. */
  const single = (id: string, title: string, unit: string, column: string) => {
    if (!has(shown, column)) return;
    const series: SeriesSpec[] = [];
    runs.forEach((run, i) => {
      if (has(run.telemetry, column)) {
        series.push({ label: run.name, column, run: i, slot: i === 0 ? TRUE_SLOT : null, dash: i === 0 ? null : (run.dash ?? null) });
      }
    });
    charts.push({ id, title, unit, series });
  };
  /** The true value and the robot code's estimate of it. */
  const pair = (id: string, title: string, unit: string, truth: string, estimate: string) => {
    if (!has(shown, truth)) return;
    const series: SeriesSpec[] = [{ label: "True", column: truth, run: 0, slot: TRUE_SLOT, dash: null }];
    if (has(shown, estimate)) series.push({ label: "Its code's estimate", column: estimate, run: 0, slot: ESTIMATE_SLOT, dash: null });
    charts.push({ id, title, unit, series });
  };
  /** One series per motor port (or mechanism), in fixed order, MAX_SERIES to a chart. */
  const group = (id: string, title: string, unit: string, entries: { label: string; column: string }[]) => {
    const present = entries.filter((e) => has(shown, e.column));
    for (let at = 0; at < present.length; at += MAX_SERIES) {
      const part = present.slice(at, at + MAX_SERIES);
      const split = present.length > MAX_SERIES;
      charts.push({
        id: split ? `${id}-${at / MAX_SERIES + 1}` : id,
        title: split ? `${title}, ${part[0].label}–${part.at(-1)!.label}` : title,
        unit,
        series: part.map((e, k) => ({ ...e, run: 0, slot: k + 1, dash: null })),
      });
    }
  };

  single("pose-error", "Pose error", "in", "error_in");
  single("heading-error", "Heading error", "°", "error_deg");
  pair("x", "x position", "in", "x_in", "est_x_in");
  pair("y", "y position", "in", "y_in", "est_y_in");
  pair("heading", "Heading", "°", "heading_deg", "est_heading_deg");
  single("speed", "Speed", "in/s", "speed_in_s");
  single("turn-rate", "Turn rate", "°/s", "yaw_rate_deg_s");
  single("battery", "Battery", "V", "battery_v");
  const ports = motorPorts(shown);
  const motors = (suffix: string) => ports.map((p) => ({ label: `port ${p}`, column: `motor${p}_${suffix}` }));
  group("motor-current", "Motor current", "A", motors("current_a"));
  group("motor-temp", "Motor temperature", "°C", motors("temp_c"));
  group("motor-volts", "Motor voltage", "V", motors("volts"));
  group(
    "mechanisms",
    "Mechanisms",
    "°",
    mechanisms.map((name) => ({ label: name, column: `${name}_deg` })),
  );
  return charts;
}

/** The motor ports a telemetry log has columns for, in order. */
export function motorPorts(telemetry: Telemetry): number[] {
  const ports = new Set<number>();
  for (const column of Object.keys(telemetry.columns)) {
    const m = /^motor(\d+)_current_a$/.exec(column);
    if (m) ports.add(Number(m[1]));
  }
  return [...ports].sort((a, b) => a - b);
}

/** A chart's data as uPlot takes it: one time axis (every run's times, in order) and a row
 * of values per series. A run with no sample at a time has `undefined` there, which uPlot
 * draws straight across; `null` (no value logged) stays a gap. */
export function chartData(chart: ChartSpec, runs: RunColumns[]): [number[], ...(number | null | undefined)[][]] {
  const times = runs.map((run) => (run.telemetry.columns.time_s ?? []) as number[]);
  const used = [...new Set(chart.series.map((s) => s.run))];
  if (used.length === 1) {
    const t = times[used[0]];
    return [t, ...chart.series.map((s) => runs[s.run].telemetry.columns[s.column] ?? [])];
  }
  const all = [...new Set(used.flatMap((run) => times[run]))].sort((a, b) => a - b);
  const row = new Map(all.map((t, i) => [t, i]));
  const ys = chart.series.map((s) => {
    const out = new Array<number | null | undefined>(all.length).fill(undefined);
    const values = runs[s.run].telemetry.columns[s.column] ?? [];
    times[s.run].forEach((t, i) => {
      out[row.get(t)!] = values[i] ?? null;
    });
    return out;
  });
  return [all, ...ys];
}

/** The value of `series` nearest before or at `t` (for the readout), or null. */
export function valueAt(xs: readonly number[], ys: readonly (number | null | undefined)[], t: number): number | null {
  let low = 0;
  let high = xs.length - 1;
  if (high < 0 || t < xs[0]) return null;
  while (low < high) {
    const middle = (low + high + 1) >> 1;
    if (xs[middle] <= t) low = middle;
    else high = middle - 1;
  }
  for (let i = low; i >= 0; i--) {
    const v = ys[i];
    if (v !== undefined) return v;
  }
  return null;
}

// --- the charts as one picture (the Plots tab's Save picture) -----------------------------------

/** A chart as the picture takes it: its title (with its unit), the key of its lines (for more
 * than one), and the chart as drawn (uPlot's canvas, `width` by `height` CSS pixels). */
export interface PictureChart {
  title: string;
  keys: { label: string; color: string; dash: readonly number[] | null }[];
  image: CanvasImageSource;
  width: number;
  height: number;
}

/** What goes where in the picture, in CSS pixels (a text's `y` is its baseline). */
export type PictureItem =
  | { kind: "text"; text: string; x: number; y: number; font: string; color: "text" | "muted" }
  | { kind: "key"; label: string; color: string; dash: readonly number[] | null; x: number; y: number }
  | { kind: "chart"; image: CanvasImageSource; x: number; y: number; width: number; height: number };

export interface PlotsPicture {
  width: number;
  height: number;
  items: PictureItem[];
}

const FONT_FACE = "system-ui, -apple-system, 'Segoe UI', sans-serif";
export const PICTURE_FONTS = { title: `600 16px ${FONT_FACE}`, caption: `600 12.5px ${FONT_FACE}`, key: `12px ${FONT_FACE}` };
const PAD = 16; // around the picture
const GAP = 14; // between charts
const TITLE_PX = 30;
const CAPTION_PX = 20;
const KEY_PX = 17;
const SWATCH_PX = 18;

/** The charts laid out as one picture, as the tab shows them: `title` over them (none if it's
 * empty), then `columns` charts to a row, each with its title and key. `measure`: a text's width
 * in a font. */
export function plotsPicture(charts: readonly PictureChart[], title: string, columns: number, measure: (text: string, font: string) => number): PlotsPicture {
  const cell = Math.max(160, ...charts.map((chart) => chart.width));
  const across = Math.max(1, Math.min(Math.floor(columns), charts.length));
  const width = 2 * PAD + across * cell + (across - 1) * GAP;
  const items: PictureItem[] = [];
  let y = PAD;
  if (title.trim()) {
    items.push({ kind: "text", text: title.trim(), x: PAD, y: y + 17, font: PICTURE_FONTS.title, color: "text" });
    y += TITLE_PX;
  }
  for (let first = 0; first < charts.length; first += across) {
    let tallest = 0;
    charts.slice(first, first + across).forEach((chart, i) => {
      const left = PAD + i * (cell + GAP);
      let at = y;
      items.push({ kind: "text", text: chart.title, x: left, y: at + 14, font: PICTURE_FONTS.caption, color: "text" });
      at += CAPTION_PX;
      if (chart.keys.length > 1) {
        let x = left;
        for (const key of chart.keys) {
          const wide = SWATCH_PX + 5 + measure(key.label, PICTURE_FONTS.key);
          if (x > left && x + wide > left + cell) {
            x = left;
            at += KEY_PX;
          }
          items.push({ kind: "key", ...key, x, y: at + KEY_PX / 2 });
          x += wide + 12;
        }
        at += KEY_PX;
      }
      items.push({ kind: "chart", image: chart.image, x: left, y: at, width: chart.width, height: chart.height });
      tallest = Math.max(tallest, at + chart.height - y);
    });
    y += tallest + GAP;
  }
  return { width, height: y - GAP + PAD, items };
}

/** Draw the picture on a canvas `scale` times its size in CSS pixels (the screen's pixel ratio):
 * on the page's surface, in its text colors, each line of a key in its chart's color. */
export function drawPlotsPicture(ctx: CanvasRenderingContext2D, picture: PlotsPicture, colors: { background: string; text: string; muted: string }, scale = 1): void {
  ctx.save();
  ctx.scale(scale, scale);
  ctx.fillStyle = colors.background;
  ctx.fillRect(0, 0, picture.width, picture.height);
  for (const item of picture.items) {
    if (item.kind === "text") {
      ctx.font = item.font;
      ctx.fillStyle = colors[item.color];
      ctx.fillText(item.text, item.x, item.y);
    } else if (item.kind === "key") {
      ctx.beginPath();
      ctx.moveTo(item.x, item.y);
      ctx.lineTo(item.x + SWATCH_PX, item.y);
      ctx.setLineDash(item.dash ? [...item.dash] : []);
      ctx.strokeStyle = item.color;
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.font = PICTURE_FONTS.key;
      ctx.fillStyle = colors.muted;
      ctx.fillText(item.label, item.x + SWATCH_PX + 5, item.y + 4);
    } else {
      ctx.drawImage(item.image, item.x, item.y, item.width, item.height);
    }
  }
  ctx.restore();
}
