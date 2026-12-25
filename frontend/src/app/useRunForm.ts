// The run as the run bar sets it up (App.tsx): kept for the next visit, with what it names
// read from the server (a PROS project's routines, the robot on its field to draw before a
// run), a route to run, and the saved runs it's picked from and saved to.

import type { Dispatch, SetStateAction } from "react";
import { useCallback, useEffect, useMemo, useState } from "react";
import { api } from "../api";
import type { Preview, ProjectRoutines, RunConfiguration, RunProblem } from "../protocol";
import type { RoutineNames, RunForm } from "../runform";
import { following, formToSpec, routineRenamed, saveForm, specToForm } from "../runform";
import type { Pose } from "../startpose";
import { formatStart } from "../startpose";
import { projectOfFile, splitKey } from "../tabkey";
import { startOf } from "./shared";
import type { Workspace } from "./useWorkspace";

export function useRunForm(deps: { form: RunForm; setForm: Dispatch<SetStateAction<RunForm>>; ws: Workspace; setProblem: (problem: RunProblem | null) => void }) {
  const { form, setForm, ws, setProblem } = deps;
  const { info, workspace, rescans, configurations, saveConfigurations } = ws;
  const [preview, setPreview] = useState<Preview | null>(null);
  const [routines, setRoutines] = useState<ProjectRoutines | null>(null); // the PROS project's

  // The run form is kept for the next visit, once it's been brought back from the last one (the
  // list arrives with it): saved any sooner, the empty form it starts as would replace what was kept.
  useEffect(() => {
    if (info && workspace) saveForm(info.workspace, form);
  }, [form, info, workspace]);

  // A PROS project's routines (include/custom/auton.hpp), to pick one in the run bar.
  const isProject = !!workspace?.items.some((item) => item.kind === "project" && item.path === form.program);
  useEffect(() => {
    if (!info || !isProject) {
      setRoutines(null);
      return;
    }
    let current = true;
    api
      .routines(form.program)
      .then((result) => current && setRoutines("ok" in result ? result.ok : null))
      .catch(() => current && setRoutines(null));
    return () => {
      current = false;
    };
  }, [info, isProject, form.program, rescans]);

  // The robot and field as configured, to show before a run and drag the robot's start.
  useEffect(() => {
    if (!info || !form.robot) {
      setPreview(null);
      return;
    }
    let current = true;
    api
      .preview(form.robot, form.field || null)
      .then((result) => current && setPreview("preview" in result ? result.preview : null))
      .catch(() => current && setPreview(null));
    return () => {
      current = false;
    };
  }, [info, form.robot, form.field, rescans]);

  const startPose = useMemo(() => startOf(form), [form]);
  const moveStart = useCallback(
    (pose: Pose) => {
      setForm((current) => ({ ...current, x: formatStart(pose[0]), y: formatStart(pose[1]), heading: formatStart(pose[2]) }));
    },
    [setForm],
  );

  /** The run form set up to run a route: its project's, with its robot, field and start (as
   * its setPose has it). */
  const routeForm = async (path: string): Promise<(current: RunForm) => RunForm> => {
    const { file, routine } = splitKey(path);
    if (routine !== null) {
      // an FBLib routine: run by its name, in its project, where its setPose puts the robot
      const projects = workspace?.items.filter((i) => i.kind === "project").map((i) => i.path) ?? [];
      const project = projectOfFile(file, projects);
      const listed = await api.routines(project).catch(() => null);
      const found = listed && "ok" in listed ? listed.ok.routines.find((r) => r.display === routine || r.name === routine) : undefined;
      const at = found?.start;
      return (current) => ({
        ...current,
        program: project,
        routine: found?.name ?? routine,
        route: "",
        mode: current.mode === "driver" ? "" : current.mode,
        ...(at ? { x: formatStart(at[0]), y: formatStart(at[1]), heading: formatStart(at[2]) } : {}),
      });
    }
    const project = path.split("/").slice(0, -2).join("/") || ".";
    const listed = await api.routines(project).catch(() => null);
    const route = listed && "ok" in listed ? listed.ok.routes?.find((r) => r.path === path) : undefined;
    const start = route?.start;
    return (current) => ({
      ...current,
      program: project,
      routine: "",
      route: path,
      mode: current.mode === "driver" ? "" : current.mode,
      ...(start ? { x: formatStart(start[0]), y: formatStart(start[1]), heading: formatStart(start[2]) } : {}),
      ...(route?.robot ? { robot: route.robot } : {}),
      ...(route ? { field: route.field ?? "" } : {}),
    });
  };
  /** A route to run: picked in the run bar. */
  const pickRoute = async (path: string) => setForm(await routeForm(path));
  /** An FBLib routine of `file` saved under other names (renamed in the maker): what the form
   * has picked of it follows. (A saved run that names it is the team's to change.) */
  const routineSaved = (file: string, was: RoutineNames, now: RoutineNames) => {
    const projects = workspace?.items.filter((i) => i.kind === "project").map((i) => i.path) ?? [];
    setForm((current) => routineRenamed(current, projectOfFile(file, projects), was, now));
  };

  /** A log to follow, picked in the run bar: the run set up to follow it, from where it starts
   * (as `vexsim run --follow` starts it), unless it's no longer `wanted` when the server says
   * where that is (something else was picked meanwhile). Why not, if a run can't follow it;
   * else null. */
  const followLog = async (path: string, wanted: () => boolean = () => true): Promise<string | null> => {
    try {
      const found = await api.logStart(path);
      if ("problem" in found) return found.problem.error;
      if (wanted()) setForm((current) => following(current, path, found.ok.start));
      return null;
    } catch (error) {
      return `Couldn't read ${path}: ${(error as Error).message}`;
    }
  };

  const pickConfiguration = (name: string) => {
    const chosen = configurations.find((c) => c.name === name);
    setForm(chosen ? specToForm(chosen, chosen.name) : { ...form, config: "" });
    setProblem(null);
  };
  const saveConfiguration = async (name: string): Promise<string | null> => {
    const result = formToSpec(form);
    if ("error" in result) return result.error;
    const entry: RunConfiguration = { ...result.spec, name };
    const at = configurations.findIndex((c) => c.name === name);
    const next = at < 0 ? [...configurations, entry] : configurations.map((c, i) => (i === at ? entry : c));
    const error = await saveConfigurations(next);
    if (!error) setForm((current) => ({ ...current, config: name }));
    return error;
  };
  const deleteConfiguration = async (name: string): Promise<string | null> => {
    const error = await saveConfigurations(configurations.filter((c) => c.name !== name));
    if (!error) setForm((current) => (current.config === name ? { ...current, config: "" } : current));
    return error;
  };

  return { routines, preview, startPose, moveStart, routeForm, pickRoute, routineSaved, followLog, pickConfiguration, saveConfiguration, deleteConfiguration };
}
