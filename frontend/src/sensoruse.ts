// What the robot code's localizer did with each distance sensor's reading on its last update
// (vexsim::sensor_use, bot.sensor_use), as a frame carries it: the field draws the beam of a
// sensor it left out faint (draw.ts), and the readings say why.

import type { FrameState } from "./protocol";

/** A sensor's use, as the frame says it: "used", the code's one word for why its localizer
 * left the reading out, or null where the code says nothing of it (its beam drawn as usual). */
export function sensorUse(frame: Pick<FrameState, "sensor_use"> | null, port: number): string | null {
  return frame?.sensor_use?.[String(port)] ?? null;
}

/** Whether the localizer left the reading out: it said a word for it, and not "used". */
export function leftOut(use: string | null): boolean {
  return use !== null && use !== "used";
}

// FBLib's words for why, in plain words; any other word is shown as the code says it
const WHY = new Map([
  ["obstacle", "beam crosses an obstacle"],
  ["out_of_range", "out of range"],
  ["low_confidence", "low confidence"],
  ["wall_angle", "meets the wall too far off square"],
  ["near_cut", "so close it's the robot itself"],
  ["disabled", "turned off by the code"],
]);

/** A sensor's use, as the readings say it under its reading. */
export function useText(use: string): string {
  return use === "used" ? "used by its localizer" : `left out: ${WHY.get(use) ?? use}`;
}
