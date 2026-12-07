// Charts on the page saved as one picture, as the analysis commands' --out writes theirs: each
// chart's canvas under its title and key, one above the other, all under the picture's title,
// on the page's own background (the theme on show).

import { saveFile } from "./host";

/** A series in a chart's key: its line (or the start's square), and what it's called. */
interface Key {
  label: string;
  color: string;
  dash: number[];
  width: number;
  square: boolean;
}

interface Figure {
  title: string;
  keys: Key[];
  canvas: HTMLCanvasElement;
}

const GAP = 14; // CSS pixels between the parts
const SWATCH = 18; // a key's line

/** What a chart's figure (LineChart, PathChart) shows: its title with its unit, its key, and
 * the canvas it's drawn on. */
function readFigure(figure: HTMLElement): Figure | null {
  const canvas = figure.querySelector("canvas");
  if (!canvas || !canvas.width || !canvas.height) return null;
  const caption = figure.querySelector("figcaption");
  const name = caption?.querySelector(".plot-title")?.textContent?.trim() ?? "";
  const unit = caption?.querySelector(":scope > span.muted:not(.small)")?.textContent?.trim() ?? "";
  const keys: Key[] = [];
  figure.querySelectorAll<HTMLElement>(".plot-key").forEach((key) => {
    const label = (key.querySelector(".plot-label")?.textContent ?? key.textContent ?? "").trim();
    const line = key.querySelector("line");
    const square = key.querySelector<HTMLElement>(".start-swatch");
    if (line) {
      const style = getComputedStyle(line);
      const dash = (line.getAttribute("stroke-dasharray") ?? "").split(/[\s,]+/).filter(Boolean).map(Number);
      keys.push({ label, color: style.stroke, dash, width: parseFloat(style.strokeWidth) || 2, square: false });
    } else if (square) {
      keys.push({ label, color: getComputedStyle(square).backgroundColor, dash: [], width: 0, square: true });
    }
  });
  return { title: unit ? `${name} ${unit}` : name, keys, canvas };
}

/** `text` broken into lines that fit `width`, at the context's font. */
function wrap(context: CanvasRenderingContext2D, text: string, width: number): string[] {
  const lines: string[] = [];
  let line = "";
  for (const word of text.split(/\s+/)) {
    const next = line ? `${line} ${word}` : word;
    if (line && context.measureText(next).width > width) {
      lines.push(line);
      line = word;
    } else {
      line = next;
    }
  }
  return line ? [...lines, line] : lines;
}

/** The figures (`figure.plot` elements of the page, in order) drawn into one picture under
 * `title`; null if none has been drawn. */
export function composeFigures(title: string, elements: readonly HTMLElement[]): HTMLCanvasElement | null {
  const figures = elements.map(readFigure).filter((f): f is Figure => f !== null);
  if (!figures.length) return null;
  const ratio = window.devicePixelRatio || 1;
  const px = (css: number) => Math.round(css * ratio);
  const style = getComputedStyle(document.documentElement);
  const token = (name: string) => style.getPropertyValue(name).trim();
  const family = getComputedStyle(document.body).fontFamily || "system-ui, sans-serif";
  const fonts = { title: `600 ${px(15)}px ${family}`, chart: `600 ${px(13)}px ${family}`, key: `${px(12)}px ${family}` };
  const inner = Math.max(...figures.map((f) => f.canvas.width));
  const width = inner + 2 * px(GAP);

  // first the layout (a dry run, measuring), then the drawing
  const out = document.createElement("canvas");
  const context = out.getContext("2d");
  if (!context) return null;
  const draw = (paint: boolean): number => {
    let y = px(GAP);
    const text = (words: string, font: string, color: string, size: number) => {
      context.font = font;
      for (const line of wrap(context, words, inner)) {
        if (paint) {
          context.fillStyle = color;
          context.fillText(line, px(GAP), y + px(size));
        }
        y += px(size * 1.4);
      }
    };
    text(title, fonts.title, token("--text-primary"), 15);
    for (const figure of figures) {
      y += px(GAP / 2);
      if (figure.title) text(figure.title, fonts.chart, token("--text-primary"), 13);
      if (figure.keys.length) {
        context.font = fonts.key;
        let x = px(GAP);
        for (const key of figure.keys) {
          const room = px(SWATCH + 6) + context.measureText(key.label).width;
          if (x > px(GAP) && x + room > px(GAP) + inner) {
            x = px(GAP);
            y += px(17);
          }
          if (paint) {
            const middle = y + px(9);
            if (key.square) {
              context.fillStyle = key.color;
              context.fillRect(x + px(5), middle - px(4), px(8), px(8));
            } else {
              context.strokeStyle = key.color;
              context.lineWidth = px(key.width);
              context.setLineDash(key.dash.map(px));
              context.beginPath();
              context.moveTo(x, middle);
              context.lineTo(x + px(SWATCH), middle);
              context.stroke();
              context.setLineDash([]);
            }
            context.fillStyle = token("--text-secondary");
            context.fillText(key.label, x + px(SWATCH + 6), middle + px(4));
          }
          x += room + px(GAP);
        }
        y += px(20);
      }
      if (paint) context.drawImage(figure.canvas, px(GAP), y);
      y += figure.canvas.height;
    }
    return y + px(GAP);
  };
  const height = draw(false);
  out.width = width;
  out.height = height;
  context.fillStyle = token("--surface-1") || "#ffffff";
  context.fillRect(0, 0, width, height);
  context.textBaseline = "alphabetic";
  draw(true);
  return out;
}

/** The charts in `box` saved as one PNG picture, `filename`, under `title`. */
export function saveFigures(box: HTMLElement | null, title: string, filename: string): void {
  const figures = box ? [...box.querySelectorAll<HTMLElement>("figure.plot")] : [];
  const picture = composeFigures(title, figures);
  picture?.toBlob((blob) => {
    if (blob) saveFile(blob, filename);
  }, "image/png");
}
