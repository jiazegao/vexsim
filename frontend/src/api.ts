// The UI server's REST API (see vexsim/ui/server/). Every request carries the server's
// token: the page was opened with it in its link (?token=...), and the server traded it for a
// cookie. A page shown inside another app (the VS Code panel) gets no cookies, so the page
// keeps the token for this tab as well, and sends it with each request.
//
// Each request also says which folder the page was loaded on (its /api/info). Another can be
// opened in its place, from another page (Open folder…): what this page shows, and would save,
// is then the other folder's, so the server refuses it, and the page says so (onFolderMoved).

import type {
  About,
  AppInfo,
  BenchCompareRequest,
  BenchComparison,
  BenchFolder,
  BenchResult,
  CalibrationProgram,
  CalibrationSessionState,
  CalibrationSetup,
  CardImported,
  CardLogs,
  ConfigCheck,
  ConfigEdit,
  ConfigFile,
  ConfigKind,
  ConfigPatched,
  ConvertedRoute,
  EndFound,
  FieldExample,
  Folders,
  FoundSettings,
  GuideIndex,
  GuideText,
  HardwareState,
  JobInfo,
  LogStart,
  MclLogTape,
  MclStart,
  FblibRoutineMade,
  MirroredRoute,
  NewFieldRequest,
  NewRobot,
  NewRobotRequest,
  NewRoute,
  NewRouteRequest,
  NewScenarioRequest,
  NothingToPlay,
  OverrideParam,
  PassMarks,
  Preferences,
  PreferencesInfo,
  Preview,
  ProgramSettings,
  ProjectLogger,
  ProjectRoutines,
  Replay,
  RestartSession,
  ResultAbout,
  ResultKind,
  RobotLogTape,
  RouteCheck,
  RouteEdit,
  RouteFile,
  RoutePatched,
  RoutesExport,
  RoutinePlan,
  RunConfiguration,
  RenamedInSweep,
  RenamedRun,
  RunConfigurations,
  RunDetails,
  RunFile,
  RunProblem,
  RunRecord,
  RunSpec,
  RunUpdate,
  ScenarioInfo,
  SessionApplied,
  SessionApplyRequest,
  SessionCollected,
  SessionInfo,
  Shortcuts,
  StartJob,
  StartSession,
  Sweep,
  SweepsFile,
  Tape,
  TapeSurvey,
  Telemetry,
  WorkspaceFile,
  WorkspaceInfo,
  WorkspaceUnchanged,
} from "./protocol";

const TOKEN_KEY = "vexsim.token";

function keepToken(): string | null {
  if (typeof location === "undefined") return null; // not in a page (unit tests)
  const fromUrl = new URL(location.href).searchParams.get("token");
  try {
    if (fromUrl) sessionStorage.setItem(TOKEN_KEY, fromUrl);
    else return sessionStorage.getItem(TOKEN_KEY);
  } catch {
    // storage off: the cookie alone after a reload
  }
  return fromUrl;
}

const token = keepToken();
const FOLDER_HEADER = "x-vexsim-folder";
let folder: string | null = null; // the folder the page was loaded on, once /api/info has said
const folderMoved = new Set<(folder: string) => void>();

/** A request's headers: JSON, the token, and the folder the page was loaded on. */
function headers(): Record<string, string> {
  const all: Record<string, string> = { "content-type": "application/json" };
  if (token) all.authorization = `Bearer ${token}`;
  if (folder !== null) all[FOLDER_HEADER] = encodeURIComponent(folder);
  return all;
}

/** A request to the server. One refused because another folder is open now than the one the
 * page was loaded on tells `onFolderMoved`'s listeners which it is. */
async function send(path: string, init?: RequestInit): Promise<Response> {
  const response = await fetch(path, { credentials: "same-origin", headers: headers(), ...init });
  const moved = response.status === 409 ? response.headers.get(FOLDER_HEADER) : null;
  if (moved !== null) folderMoved.forEach((listener) => listener(decodeURIComponent(moved)));
  return response;
}

/** Call `listener` with the folder open now when the server says another than the page's was
 * opened since it was loaded. */
export function onFolderMoved(listener: (folder: string) => void): () => void {
  folderMoved.add(listener);
  return () => {
    folderMoved.delete(listener);
  };
}

/** Load the page again, on the folder the server has open now: from its first place (the
 * address's place was the last folder's). */
export function reloadHome(): void {
  location.replace(location.pathname + location.search);
}

/** One of the server's addresses with the token in it, for what can't send headers:
 * WebSockets, links and downloads. */
export function withToken(url: string): string {
  if (!token) return url;
  return `${url}${url.includes("?") ? "&" : "?"}token=${encodeURIComponent(token)}`;
}

/** The WebSocket address of the server's `path`. */
export function socketUrl(path: string): string {
  const scheme = location.protocol === "https:" ? "wss:" : "ws:";
  return withToken(`${scheme}//${location.host}${path}`);
}

export class ApiError extends Error {
  constructor(
    readonly status: number,
    message: string,
  ) {
    super(message);
  }
}

function describe(detail: unknown): string {
  if (typeof detail === "string") return detail;
  if (Array.isArray(detail)) {
    // FastAPI's validation errors: [{loc: [...], msg: "..."}]
    return detail
      .map((d) => {
        const item = d as { loc?: unknown[]; msg?: string };
        const where = (item.loc ?? []).filter((p) => p !== "body").join(".");
        return where ? `${where}: ${item.msg}` : String(item.msg);
      })
      .join("; ");
  }
  return "request failed";
}

async function request<T>(path: string, init?: RequestInit): Promise<T> {
  const response = await send(path, init);
  if (!response.ok) {
    const body = await response.json().catch(() => ({}));
    throw new ApiError(response.status, describe(body.detail ?? response.statusText));
  }
  if (response.status === 204) return undefined as T;
  return (await response.json()) as T;
}

/** What the server can't do, with the issues of the config that stops it. */
export class ProblemError extends Error {
  constructor(readonly problem: RunProblem) {
    super(problem.error);
  }
}

/** What a request gave, or throws the problem that stopped it. */
function orThrow<T>(found: { ok: T } | { problem: RunProblem }): T {
  if ("problem" in found) throw new ProblemError(found.problem);
  return found.ok;
}

export type StartResult = { session: SessionInfo } | { problem: RunProblem };

/** How long a run lasts, and when it gives up on its program (null: to its end; never). */
export type RunLength = Pick<StartSession, "seconds" | "max_seconds">;

/** A request whose 422 may carry a RunProblem (a config's issues): what it gave, or that. */
async function orProblem<T>(path: string, init: RequestInit): Promise<{ ok: T } | { problem: RunProblem }> {
  const response = await send(path, init);
  const body = await response.json().catch(() => ({}));
  if (response.status === 422) {
    if (typeof body.error === "string") return { problem: body as RunProblem };
    return { problem: { error: describe(body.detail), issues: [] } };
  }
  if (!response.ok) throw new ApiError(response.status, describe(body.detail ?? response.statusText));
  return { ok: body as T };
}

const post = (body: unknown): RequestInit => ({ method: "POST", body: JSON.stringify(body) });

/** An FBLib routine an editor has open: its name, and the run's robot and field it's drawn
 * with (workspace paths; "" for none). */
export interface RoutineOf {
  name: string;
  robot: string;
  field: string;
}
const routineFields = (routine: RoutineOf | null) => (routine ? { routine: routine.name, robot: routine.robot || null, field: routine.field || null } : {});
const path = (...parts: string[]) => parts.map(encodeURIComponent).join("/");

export const api = {
  /** About the server, and the folder it has open: the page's requests say they're for it. */
  async info(): Promise<AppInfo> {
    const about = await request<AppInfo>("/api/info");
    folder = about.workspace;
    return about;
  },
  /** What's in the folder. `unless`: the stamp of the answer the page has; null if the folder
   * is as it was then (nothing was read to say so). `fresh`: read everything, whatever the
   * stamps say (Refresh). */
  async workspace(unless: string | null = null, fresh = false): Promise<WorkspaceInfo | null> {
    const query = fresh ? "?fresh=true" : unless ? `?unless=${encodeURIComponent(unless)}` : "";
    const found = await request<WorkspaceInfo | WorkspaceUnchanged>(`/api/workspace${query}`);
    return "items" in found ? found : null;
  },
  sessions: () => request<SessionInfo[]>("/api/sessions"),
  stopSession: (id: string) => request<void>(`/api/sessions/${encodeURIComponent(id)}`, { method: "DELETE" }),
  jobs: () => request<JobInfo[]>("/api/jobs"),
  /** Start a job; a RunProblem if it can't start (a broken config, a missing file). */
  startJob: (job: StartJob) => orProblem<JobInfo>("/api/jobs", post(job)),
  /** A job's log from line `since` on, its items from `itemsSince` on, and its result. */
  job: (id: string, since = 0, itemsSince = 0) => request<JobInfo>(`/api/jobs/${path(id)}?since=${since}&items_since=${itemsSince}`),
  cancelJob: (id: string) => request<JobInfo>(`/api/jobs/${path(id)}`, { method: "DELETE" }),
  results: (kind: ResultKind) => request<ResultAbout[]>(`/api/results/${kind}`),
  result: <T>(kind: ResultKind, id: string) => request<T>(`/api/results/${kind}/${path(id)}`),
  deleteResult: (kind: ResultKind, id: string) => request<void>(`/api/results/${kind}/${path(id)}`, { method: "DELETE" }),
  /** Keep a result from pruning (it stays, however many come after it), or not. */
  keepResult: (kind: ResultKind, id: string, kept: boolean) =>
    request<ResultAbout>(`/api/results/${kind}/${path(id)}`, { method: "PATCH", body: JSON.stringify({ kept }) }),
  /** A file a job wrote in its result's folder (a report, a CSV), to open or download. */
  resultFileUrl: (kind: ResultKind, id: string, name: string) => withToken(`/api/results/${kind}/${path(id)}/files/${path(name)}`),
  /** A benchmark's worst case, drawn with its scenario's robot on the field its trial had (a
   * ProblemError where it can't be: a robot that no longer loads, say). */
  benchReplay: async (id: string, file: string) => orThrow(await orProblem<Replay>(`/api/results/bench/${path(id)}/replay`, post({ file }))),
  /** A scenario, described; `rules`: the motor rules its robot is held to ("": its own). */
  scenario: (scenario: string, rules = "") => orProblem<ScenarioInfo>(`/api/bench/scenario?path=${encodeURIComponent(scenario)}${rules && `&rules=${rules}`}`, { method: "GET" }),
  /** The folder's benchmarks run at a terminal (vexsim bench --out), newest first. */
  benchFolders: () => request<BenchFolder[]>("/api/bench/folders"),
  /** One of them, as the page shows a saved one. */
  benchFolder: (folder: string) => request<BenchResult>(`/api/bench/folder?path=${encodeURIComponent(folder)}`),
  /** A file of a benchmark's folder (its report, a CSV), to open or download. */
  benchFileUrl: (file: string) => withToken(`/api/bench/file?path=${encodeURIComponent(file)}`),
  /** The same of a benchmark in a folder. */
  benchFolderReplay: async (folder: string, file: string) => orThrow(await orProblem<Replay>("/api/bench/replay", post({ folder, file }))),
  /** Two benchmarks compared, paired by seed, as vexsim bench compare does. */
  compareBench: (compare: BenchCompareRequest) => request<BenchComparison[]>("/api/bench/compare", post(compare)),
  sweeps: () => request<SweepsFile>("/api/sweeps"),
  saveSweeps: (sweeps: Sweep[]) => request<SweepsFile>("/api/sweeps", { method: "PUT", body: JSON.stringify({ sweeps }) }),
  /** The same into the saved sweeps that vary FBLIB_AUTON over the old one (`renameInRuns`). */
  renameInSweeps: (sweeps: RenamedInSweep[]) => request<SweepsFile>("/api/sweeps", { method: "PATCH", body: JSON.stringify({ sweeps }) }),
  calibrationSetup: (robot: string) => orProblem<CalibrationSetup>(`/api/calibrate/parameters?robot=${encodeURIComponent(robot)}`, { method: "GET" }),
  routine: (robot: string, project: string, write = false) => orProblem<RoutinePlan>("/api/calibrate/routine", post({ robot, project, write })),
  setOverrides: (text: string, values: Record<string, number>) => request<ConfigPatched>("/api/config/overrides", post({ text, values })),
  overrideParams: () => request<OverrideParam[]>("/api/overrides"),
  configurations: () => request<RunConfigurations>("/api/configurations"),
  /** This computer's settings for builds and runs (the compiler, LemLib, the physics step, the
   * PROS CLI): as saved, and those an environment variable set before vexsim started. */
  preferences: () => request<PreferencesInfo>("/api/preferences"),
  /** Save them: the builds, jobs and runs the server starts from now on use them. */
  savePreferences: (values: Preferences) => request<PreferencesInfo>("/api/preferences", { method: "PUT", body: JSON.stringify(values) }),
  runs: () => request<RunRecord[]>("/api/runs"),
  run: (id: string) => request<RunDetails>(`/api/runs/${encodeURIComponent(id)}`),
  tape: (id: string) => request<Tape>(`/api/runs/${encodeURIComponent(id)}/tape`),
  telemetry: (id: string) => request<Telemetry>(`/api/runs/${encodeURIComponent(id)}/telemetry`),
  updateRun: (id: string, update: RunUpdate) =>
    request<RunRecord>(`/api/runs/${encodeURIComponent(id)}`, { method: "PATCH", body: JSON.stringify(update) }),
  deleteRun: (id: string) => request<void>(`/api/runs/${encodeURIComponent(id)}`, { method: "DELETE" }),
  csvUrl: (id: string) => withToken(`/api/runs/${encodeURIComponent(id)}/telemetry.csv`),
  /** A recorded run's console, as a text file. */
  consoleUrl: (id: string) => withToken(`/api/runs/${encodeURIComponent(id)}/console.txt`),
  /** A recorded run's motions and periods, as `vexsim run --motions` writes them. */
  motionsUrl: (id: string) => withToken(`/api/runs/${encodeURIComponent(id)}/motions.json`),
  /** What a recorded run's code wrote to its SD card. */
  runFiles: (id: string) => request<RunFile[]>(`/api/runs/${encodeURIComponent(id)}/files`),
  /** One of a run's files (`name` in its folder: sd/mcl_log1.1239e), to download. */
  runFileUrl: (id: string, name: string) => withToken(`/api/runs/${encodeURIComponent(id)}/files/${path(...name.split("/"))}`),
  /** A telemetry log from the workspace, drawn with `robot` (null: a stand-in) on `field`. */
  replay: (log: string, robot: string | null, field: string | null) =>
    request<Replay>("/api/replay", { method: "POST", body: JSON.stringify({ log, robot, field }) }),
  /** An MCL log from the workspace, to play on the field; a RunProblem if it doesn't read. */
  mclLog: (log: string) => orProblem<MclLogTape>(`/api/mcllog?path=${encodeURIComponent(log)}`, { method: "GET" }),
  /** Where a log a run can follow starts (an MCL log, or a robot log with its code's pose), as
   * `vexsim run --follow` starts the robot; a RunProblem if a run can't follow it. */
  /** When an MCL log's clock started on the telemetry `truth` of its run; or why that can't be told. */
  mclStart: (log: string, truth: string) => request<MclStart>(`/api/mclstart?log=${encodeURIComponent(log)}&truth=${encodeURIComponent(truth)}`),
  logStart: (log: string) => orProblem<LogStart>(`/api/logstart?path=${encodeURIComponent(log)}`, { method: "GET" }),
  /** A robot log (vexsim's logger), to play on the field: its rays drawn from where `robot` mounts the sensors. */
  robotLog: (log: string, robot: string) =>
    orProblem<RobotLogTape | NothingToPlay>(`/api/robotlog?path=${encodeURIComponent(log)}${robot ? `&robot=${encodeURIComponent(robot)}` : ""}`, { method: "GET" }),
  /** A calibration program's folder: the program, the PROS project, the plan it was written with. */
  calibrationProgram: (folder: string, robot: string) =>
    orProblem<CalibrationProgram>(`/api/calibration/program?folder=${encodeURIComponent(folder)}${robot ? `&robot=${encodeURIComponent(robot)}` : ""}`, { method: "GET" }),
  /** A calibration session: its runs (what each measured, by the robot's config) and its latest fit. */
  calibrationSession: (session: string, robot: string) =>
    orProblem<CalibrationSessionState>(`/api/calibration/session?path=${encodeURIComponent(session)}${robot ? `&robot=${encodeURIComponent(robot)}` : ""}`, { method: "GET" }),
  /** The calibration logs on the brain's card (folder null) or in a folder, into the session
   * (`again`: those too that a session beside it has already). */
  collectSession: (session: string, folder: string | null, robot: string, again = false) =>
    orProblem<SessionCollected>(`/api/calibration/collect${robot ? `?robot=${encodeURIComponent(robot)}` : ""}`, post({ session, folder, again })),
  /** The brain's SD card in this computer, and vexsim's logs on it. */
  card: () => request<CardLogs>("/api/calibration/card"),
  /** Copy the card's logs named into a folder of the workspace. */
  importFromCard: (names: string[], folder: string) => orProblem<CardImported>("/api/calibration/card", post({ names, folder })),
  /** Leave a run out of the fit, or put it back. */
  setRunUse: (session: string, file: string, use: boolean, robot: string) =>
    orProblem<CalibrationSessionState>(`/api/calibration/use${robot ? `?robot=${encodeURIComponent(robot)}` : ""}`, post({ session, file, use })),
  /** A robot config's text with the session's fitted changes written in; or its hardware tests', or a field's with its taped size (`fit`). */
  applySession: (session: string, text: string, fit: SessionApplyRequest["fit"] = "session") => request<SessionApplied>("/api/calibration/apply", post({ session, text, fit })),
  /** A session's hardware tests: whether they can be fitted, its taped survey, its latest fit. */
  hardware: (session: string, robot: string) =>
    orProblem<HardwareState>(`/api/calibration/hardware?session=${encodeURIComponent(session)}${robot ? `&robot=${encodeURIComponent(robot)}` : ""}`, { method: "GET" }),
  /** Keep a taped survey in the session's tape.yaml. */
  saveTape: (session: string, survey: TapeSurvey, robot: string) =>
    orProblem<HardwareState>(`/api/calibration/tape${robot ? `?robot=${encodeURIComponent(robot)}` : ""}`, { method: "PUT", body: JSON.stringify({ session, survey }) }),
  /** The autonomous check's pass marks: the team's, or vexsim's. */
  passMarks: () => request<PassMarks>("/api/calibration/marks"),
  savePassMarks: (max_distance_in: number, max_heading_deg: number) =>
    orProblem<PassMarks>("/api/calibration/marks", { method: "PUT", body: JSON.stringify({ max_distance_in, max_heading_deg }) }),
  /** Where two corners' tape marks put the robot. */
  endFound: (robot: string, field: string, text: string) => orProblem<EndFound>("/api/calibration/end", post({ robot, field, text })),
  /** vexsim's logger in a PROS project: its two files as they are there, whether its code starts a log, what src/main.cpp adds. */
  logger: (project: string) => orProblem<ProjectLogger>(`/api/logger?project=${encodeURIComponent(project)}`, { method: "GET" }),
  /** Add vexsim's logger to a PROS project (`vexsim logger add`). */
  addLogger: (project: string) => orProblem<ProjectLogger>("/api/logger", post({ project })),
  /** A text file a plan or a session's fit wrote (plan.txt, plan.yaml, report.md, changes.yaml, hardware.json), to download. */
  calibrationFileUrl: (path: string) => withToken(`/api/calibration/file?path=${encodeURIComponent(path)}`),
  /** A picture in the workspace (a plan's map, a report's plot), for an <img>. */
  imageUrl: (path: string, version = "") => withToken(`/api/image?path=${encodeURIComponent(path)}${version ? `&v=${encodeURIComponent(version)}` : ""}`),
  /** The settings a program said it reads from its run's environment, the last time it ran. */
  settings: (program: string) => request<ProgramSettings>(`/api/settings?program=${encodeURIComponent(program)}`),
  /** The same for a program that hasn't run here: the server builds it and runs it until its
   * initialize() is over, on the robot of `spec` (which may take a first build's time). One
   * that couldn't be asked isn't `known`, and says why (`problem`). */
  findSettings: (spec: RunSpec) => request<FoundSettings>("/api/settings/find", post({ spec })),
  /** A PROS project's autonomous routines (include/custom/auton.hpp), to pick one to run. */
  routines: (project: string) => orProblem<ProjectRoutines>(`/api/routines?project=${encodeURIComponent(project)}`, { method: "GET" }),
  saveConfigurations: (configurations: RunConfiguration[]) =>
    request<RunConfigurations>("/api/configurations", { method: "PUT", body: JSON.stringify({ configurations }) }),
  /** A renamed routine's new name into the saved runs that start it by the old one, where they have it. */
  renameInRuns: (runs: RenamedRun[]) => request<RunConfigurations>("/api/configurations", { method: "PATCH", body: JSON.stringify({ runs }) }),
  config: (path: string) => request<ConfigFile>(`/api/config?path=${encodeURIComponent(path)}`),
  /** A config's text checked as it's typed; with its file's `path`, a scenario's robot and field
   * are looked for too, from its folder. */
  checkConfig: (kind: ConfigKind, text: string, path: string | null = null) =>
    request<ConfigCheck>("/api/config/check", { method: "POST", body: JSON.stringify({ kind, text, path }) }),
  /** `path`: the config's, as for a check (a scenario's robot and field are looked for from its folder). */
  patchConfig: (kind: ConfigKind, text: string, edits: ConfigEdit[], path: string | null = null) =>
    request<ConfigPatched>("/api/config/patch", { method: "POST", body: JSON.stringify({ kind, text, edits, path }) }),
  /** A drivetrain preset (tank4, tank6, xdrive, mecanum, hdrive) put on a robot's text. */
  drivePreset: (text: string, preset: string) =>
    request<ConfigPatched>("/api/config/drive", { method: "POST", body: JSON.stringify({ text, preset }) }),
  /** A new robot config in the workspace: on a drive preset, or a copy of `source`. */
  newRobot: (robot: NewRobotRequest) => request<NewRobot>("/api/config/new", { method: "POST", body: JSON.stringify(robot) }),
  /** vexsim's example fields, that a new field can start from; a new field (never over a file). */
  fieldExamples: () => request<FieldExample[]>("/api/fields/examples"),
  newField: (field: NewFieldRequest) => request<WorkspaceFile>("/api/fields/new", post(field)),
  /** A new benchmark scenario in the workspace, to start from: a task for a robot on a field. */
  newScenario: (scenario: NewScenarioRequest) => request<WorkspaceFile>("/api/scenarios/new", post(scenario)),
  /** A route to edit (in a PROS project's routes/ folder), checked; or an FBLib routine of the
   * file `path` (its C++), drawn with the run's robot and field. */
  route: (path: string, routine: RoutineOf | null = null) => {
    const query = new URLSearchParams({ path, ...(routine ? { routine: routine.name, ...(routine.robot ? { robot: routine.robot } : {}), ...(routine.field ? { field: routine.field } : {}) } : {}) });
    return request<RouteFile>(`/api/route?${query}`);
  },
  checkRoute: (path: string, text: string, routine: RoutineOf | null = null) => request<RouteCheck>("/api/route/check", post({ path, text, ...routineFields(routine) })),
  patchRoute: (path: string, text: string, edits: RouteEdit[], routine: RoutineOf | null = null) => request<RoutePatched>("/api/route/patch", post({ path, text, edits, ...routineFields(routine) })),
  /** An FBLib routine copied after it in its file (as `name`), or taken out. */
  duplicateRoutine: (path: string, routine: string, name: string | null = null) => request<FblibRoutineMade>("/api/routines/duplicate", post({ path, routine, name })),
  deleteRoutine: (path: string, routine: string) => request<FblibRoutineMade>("/api/routines/delete", post({ path, routine })),
  /** A new route in a project's routes/ folder, with no steps: its path. */
  newRoute: (route: NewRouteRequest) => request<NewRoute>("/api/routes/new", post(route)),
  /** A mirrored copy of a route beside it (across x = 0 or y = 0): its path, and what it couldn't mirror. */
  mirrorRoute: (path: string, text: string, axis: "x" | "y", routine: string | null = null) => request<MirroredRoute>("/api/routes/mirror", post({ path, text, axis, routine })),
  /** What exporting a project's routes into it as routines would write; and writing it. */
  planExport: (project: string, updateLibrary = false) => request<RoutesExport>(`/api/routes/export?project=${encodeURIComponent(project)}${updateLibrary ? "&update_library=true" : ""}`),
  exportRoutes: (project: string, updateLibrary = false) => request<RoutesExport>("/api/routes/export", post({ project, update_library: updateLibrary })),
  /** What converting an FBLib route from before into a routine of its auton file would write; and writing it. */
  planConversion: (path: string) => request<ConvertedRoute>(`/api/routes/convert?path=${encodeURIComponent(path)}`),
  convertRoute: (path: string) => request<ConvertedRoute>("/api/routes/convert", post({ path })),
  duplicateFile: (path: string) => request<WorkspaceFile>("/api/files/duplicate", { method: "POST", body: JSON.stringify({ path }) }),
  /** A first program written into the folder (never over a file): its path. */
  starterProgram: () => request<WorkspaceFile>("/api/programs/starter", { method: "POST" }),
  /** vexsim's own documents, for the Guide page: which there are, one's text, a picture of one's. */
  guide: () => request<GuideIndex>("/api/guide"),
  guideDocument: (id: string) => request<GuideText>(`/api/guide/doc?id=${encodeURIComponent(id)}`),
  guidePictureUrl: (file: string) => withToken(`/api/guide/file?path=${encodeURIComponent(file)}`),
  deleteFile: (path: string) => request<void>(`/api/files?path=${encodeURIComponent(path)}`, { method: "DELETE" }),
  /** The folders the page can open: those vexsim was started on (a terminal, a shortcut, VS
   * Code), and those inside this one that vexsim opens as folders of their own. */
  folders: () => request<Folders>("/api/folders"),
  /** Open one of them in place of this one: the same server and address, on that folder. */
  openFolder: (path: string) => request<AppInfo>("/api/folders/open", post({ path })),
  /** Stop vexsim, as Ctrl+C in its terminal does: its runs and jobs too. */
  quit: () => request<void>("/api/quit", { method: "POST" }),
  /** The folder's shortcuts (vexsim shortcut): where this computer keeps them, and which are
   * there; made; removed. */
  shortcuts: () => request<Shortcuts>("/api/shortcut"),
  makeShortcuts: () => request<Shortcuts>("/api/shortcut", { method: "POST" }),
  removeShortcuts: () => request<Shortcuts>("/api/shortcut", { method: "DELETE" }),
  /** Where vexsim keeps the folder's runs and results, its builds and this computer's
   * settings, and what it runs on. */
  about: () => request<About>("/api/about"),
  /** vexsim's VS Code extension as a .vsix, to download. */
  vsixUrl: () => withToken("/api/vscode/vexsim.vsix"),

  /** Write a config opened at `version` (null: whatever is on disk); a conflict if the
   * file changed on disk since. */
  async saveConfig(path: string, text: string, version: string | null): Promise<{ version: string } | { conflict: string; version: string }> {
    const response = await send("/api/config", { method: "PUT", body: JSON.stringify({ path, text, version }) });
    const body = await response.json().catch(() => ({}));
    if (response.status === 409) return { conflict: String(body.detail), version: String(body.version) };
    if (!response.ok) throw new ApiError(response.status, describe(body.detail ?? response.statusText));
    return { version: String(body.version) };
  },

  /** The robot and field before a run; a RunProblem if their configs don't load. */
  async preview(robot: string, field: string | null): Promise<{ preview: Preview } | { problem: RunProblem }> {
    const response = await send("/api/preview", { method: "POST", body: JSON.stringify({ robot, field }) });
    const body = await response.json().catch(() => ({}));
    if (response.status === 422 && typeof body.error === "string") return { problem: body as RunProblem };
    if (!response.ok) throw new ApiError(response.status, describe(body.detail ?? response.statusText));
    return { preview: body as Preview };
  },

  /** Start a run (replacing any other), called `name` in the run history; a RunProblem
   * if it can't start. `robotLog`: its robot's sensors logged, as vexsim's logger does
   * (robot_log.csv, among the run's files). `length`: how long it lasts, and when it gives up on
   * its program (null: to its end; never). */
  async startSession(spec: RunSpec, name: string | null = null, robotLog = false, length: RunLength | null = null): Promise<StartResult> {
    const start: StartSession = { spec, replace: true, name, robot_log: robotLog, ...(length ?? {}) };
    const response = await send("/api/sessions", { method: "POST", body: JSON.stringify(start) });
    const body = await response.json().catch(() => ({}));
    if (response.status === 422) {
      if (typeof body.error === "string") return { problem: body as RunProblem };
      return { problem: { error: describe(body.detail), issues: [] } };
    }
    if (!response.ok) throw new ApiError(response.status, describe(body.detail ?? response.statusText));
    return { session: body as SessionInfo };
  },
  /** A session's run again, with its code as it is now: the session that runs it (itself, at
   * once, if none of its files has changed since it started; else a new one in its place, checked
   * and built), or why it can't start (the run that's there stays). `robotLog`: whether it logs
   * its robot's sensors from now on (a change starts it afresh). */
  async restartSession(id: string, robotLog: boolean | null = null): Promise<StartResult> {
    const restart: RestartSession = { robot_log: robotLog };
    const response = await send(`/api/sessions/${encodeURIComponent(id)}/restart`, { method: "POST", body: JSON.stringify(restart) });
    const body = await response.json().catch(() => ({}));
    if (response.status === 422) {
      if (typeof body.error === "string") return { problem: body as RunProblem };
      return { problem: { error: describe(body.detail), issues: [] } };
    }
    if (!response.ok) throw new ApiError(response.status, describe(body.detail ?? response.statusText));
    return { session: body as SessionInfo };
  },
};

/** The WebSocket address of a session's messages. */
export function sessionSocketUrl(id: string): string {
  return socketUrl(`/api/sessions/${encodeURIComponent(id)}/ws`);
}

/** Hold a connection to the server while this page is open, so it knows when the app's last
 * page has closed (a server started for a window of its own then stops). It reconnects if
 * the connection drops: soon, then less often while the server is gone. */
export function stayPresent(): void {
  let wait = 1000;
  const connect = () => {
    const socket = new WebSocket(socketUrl("/api/presence"));
    socket.onopen = () => {
      wait = 1000;
    };
    socket.onclose = () => {
      setTimeout(connect, wait);
      wait = Math.min(wait * 2, 30_000);
    };
  };
  connect();
}

/** Drop ?token=... from the address bar once the server has set its cookie. */
export function forgetTokenInUrl(): void {
  const url = new URL(location.href);
  if (!url.searchParams.has("token")) return;
  url.searchParams.delete("token");
  history.replaceState(history.state, "", url.pathname + url.search + url.hash);
}
