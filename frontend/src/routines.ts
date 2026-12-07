// A PROS project's routines (include/custom/auton.hpp), as `vexsim routines` lists them: each one
// with the file that defines it and where its setPose starts the robot, and what the header
// declares that isn't a routine, with why.

import { lemlibTheta } from "./pose";
import type { RoutineInfo } from "./protocol";

/** A number as `vexsim routines` prints it (Python's :g): no trailing zeros. */
export function plain(value: number): string {
  return String(Number(value.toFixed(4)));
}

/** A file of a project, as the workspace names it (`project` is the project's own path). */
export function inProject(project: string, file: string): string {
  return project === "." || project === "" ? file : `${project}/${file}`;
}

/** Where a routine's setPose starts the robot, as the run bar's start takes it (x, y, heading
 * counter-clockwise from +x) and with LemLib's θ; null where its code doesn't say. */
export function routineStart(routine: RoutineInfo): string | null {
  if (!routine.start) return null;
  const [x, y, heading] = routine.start;
  return `(${plain(x)}, ${plain(y)}) facing ${plain(heading)}° (LemLib θ ${plain(lemlibTheta(heading))}°)`;
}

/** A routine in a few words, for its option in the run bar's list: its file, and its start. */
export function routineTitle(routine: RoutineInfo): string {
  if (!routine.source) return "vexsim can't tell which file defines it";
  const start = routineStart(routine);
  return start ? `${routine.source}: starts at ${start}` : routine.source;
}

/** The project a route is of: its file is in the project's routes/ folder. */
export function routeProject(route: string): string {
  return route.split("/").slice(0, -2).join("/") || ".";
}
