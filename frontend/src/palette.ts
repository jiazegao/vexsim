// Colors for the canvas, read from the page's CSS tokens (styles.css), so the field
// follows the light and dark themes like the rest of the page.

import type { DrawColor } from "./protocol";

export interface Palette {
  page: string;
  surface: string;
  ink: string;
  ink2: string;
  muted: string;
  grid: string;
  axis: string;
  truth: string; // the true path
  estimate: string; // where the robot code thinks it is
  target: string; // a motion's path and target
  beam: string; // distance sensor beams
  slip: string; // a wheel at its grip limit
  wheel: string; // a wheel well within it
  obstacle: string;
  piece: string;
  focus: string; // what's selected
  speedSlow: string; // a planned trajectory, slow to fast (one hue)
  speedFast: string;
  critical: string; // something with an error
  warning: string;
  hues: Record<DrawColor, string>; // what robot code draws in (vexsim::Color)
}

const TOKENS: Record<Exclude<keyof Palette, "hues">, string> = {
  page: "--page",
  surface: "--surface-1",
  ink: "--text-primary",
  ink2: "--text-secondary",
  muted: "--text-muted",
  grid: "--gridline",
  axis: "--axis",
  truth: "--series-3",
  estimate: "--series-1",
  target: "--series-2",
  beam: "--series-4",
  slip: "--series-8",
  wheel: "--wheel",
  obstacle: "--obstacle",
  piece: "--series-4",
  focus: "--focus",
  speedSlow: "--speed-slow",
  speedFast: "--speed-fast",
  critical: "--critical",
  warning: "--warning",
};

// The palette's hues by the names robot code draws with, in its slots' order
const HUES: Record<DrawColor, string> = {
  blue: "--series-1",
  orange: "--series-2",
  aqua: "--series-3",
  yellow: "--series-4",
  magenta: "--series-5",
  green: "--series-6",
  violet: "--series-7",
  red: "--series-8",
  ink: "--text-primary",
  muted: "--text-muted",
};

export function readPalette(element: Element = document.documentElement): Palette {
  const style = getComputedStyle(element);
  const read = (token: string) => style.getPropertyValue(token).trim() || "#888888";
  const palette = { hues: {} } as Palette;
  for (const [name, token] of Object.entries(TOKENS) as [Exclude<keyof Palette, "hues">, string][]) palette[name] = read(token);
  for (const [name, token] of Object.entries(HUES) as [DrawColor, string][]) palette.hues[name] = read(token);
  return palette;
}

/** `#rrggbb` mixed toward `#rrggbb` by t (0-1). */
export function mix(a: string, b: string, t: number): string {
  const pa = parse(a);
  const pb = parse(b);
  if (!pa || !pb) return t < 0.5 ? a : b;
  const c = pa.map((v, i) => Math.round(v + (pb[i] - v) * Math.min(1, Math.max(0, t))));
  return `#${c.map((v) => v.toString(16).padStart(2, "0")).join("")}`;
}

/** WCAG's contrast ratio of two `#rrggbb` colors: 1 (the same) to 21 (black on white). */
export function contrast(a: string, b: string): number {
  const [light, dark] = [luminance(a), luminance(b)].sort((x, y) => y - x);
  return (light + 0.05) / (dark + 0.05);
}

function luminance(color: string): number {
  const [r, g, b] = (parse(color) ?? [0, 0, 0]).map((v) => (v / 255 <= 0.03928 ? v / 255 / 12.92 : ((v / 255 + 0.055) / 1.055) ** 2.4));
  return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

/** `#rrggbb` at an opacity, for canvas fills. */
export function withAlpha(color: string, alpha: number): string {
  const p = parse(color);
  return p ? `rgba(${p[0]}, ${p[1]}, ${p[2]}, ${alpha})` : color;
}

function parse(color: string): [number, number, number] | null {
  const m = /^#([0-9a-f]{6})$/i.exec(color.trim());
  if (!m) return null;
  const n = parseInt(m[1], 16);
  return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
}
