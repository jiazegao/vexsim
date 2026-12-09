// A PROS project's routines (include/custom/auton.hpp), as `vexsim routines` lists them: each one
// with the file that defines it and where its setPose starts the robot, and what the header
// declares that isn't a routine, with why.

import { lemlibTheta } from "./pose";
import type { RoutineInfo, WorkspaceItem } from "./protocol";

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

/** Whether *Export routes…* has something to write for `project`: a route of its own (a YAML
 * file, not one of an FBLib project's routines), and LemLib to write it with. A project that
 * holds FBLib alone has its routines in its C++ already: there's nothing to export. */
export function exportsRoutes(project: WorkspaceItem, items: readonly WorkspaceItem[]): boolean {
  const libraries = project.libraries ?? [];
  if (libraries.includes("fblib") && !libraries.includes("lemlib")) return false;
  return items.some((item) => item.kind === "route" && !item.routine && routeProject(item.path) === project.path);
}

/** Of the routes with changes not saved (workspace paths), the project's, as it names them
 * (routes/left.yaml). */
export function unsavedRoutes(project: string, unsaved: readonly string[]): string[] {
  const prefix = project === "." || project === "" ? "" : `${project}/`;
  return unsaved.filter((path) => routeProject(path) === (project || ".")).map((path) => path.slice(prefix.length));
}

/** What an export of the project's routes does with those that have changes not saved: it
 * reads their files, so it writes them as they were last saved. "" for none. */
export function unsavedNote(routes: readonly string[]): string {
  if (routes.length === 0) return "";
  if (routes.length === 1) return `${routes[0]} has changes not saved: it's exported as it was last saved. Save it first to export them.`;
  const names = `${routes.slice(0, -1).join(", ")} and ${routes.at(-1)}`;
  return `${names} have changes not saved: they're exported as they were last saved. Save them first to export the changes.`;
}
