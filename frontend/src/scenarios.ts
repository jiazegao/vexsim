// Benchmark scenarios made in the app ("New scenario…"): the tasks one can start from, and where
// its file goes.

import { newRobotPath, robotFolder } from "./design";
import type { NewScenarioRequest } from "./protocol";

export type ScenarioTask = NewScenarioRequest["task"];

/** The tasks a scenario can be (vexsim's bench/scenario.py), as the dialog offers them. */
export const SCENARIO_TASKS: readonly (readonly [ScenarioTask, string])[] = [
  ["move_to_point", "Move to a point"],
  ["move_to_pose", "Move to a pose (boomerang)"],
  ["turn_to_heading", "Turn to a heading"],
  ["drive", "Drive straight a distance"],
  ["follow", "Follow a path of waypoints"],
];

/** A path for a new scenario named `name`: in the folder that has the most scenarios already
 * (`scenarios` in a workspace with none), one no file in `taken` has. */
export function newScenarioPath(scenarios: readonly string[], name: string, taken: readonly string[]): string {
  return newRobotPath(robotFolder(scenarios, "scenarios"), name, taken, "scenario");
}

/** The item to start a new scenario with: the one the run form has, if it's one of them,
 * else the first ("" with none). */
export function startingWith(paths: readonly string[], picked: string): string {
  return paths.includes(picked) ? picked : (paths[0] ?? "");
}
