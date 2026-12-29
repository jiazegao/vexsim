// Generated from vexsim/ui/protocol.py: python -m vexsim.ui.protocol frontend/src/protocol.ts
// Don't edit by hand; a test fails when this file is stale.

export type ItemKind = "robot" | "field" | "scenario" | "program" | "project" | "route" | "input" | "log" | "calsession" | "robotlog" | "mcllog" | "cpucosts" | "invalid";
export type SessionState = "building" | "starting" | "running" | "paused" | "finished" | "error" | "stopped";
export type JobState = "queued" | "running" | "succeeded" | "failed" | "cancelled";
export type ConfigKind = "robot" | "field" | "scenario";
export type ResultKind = "bench" | "sweeps" | "calibrations" | "checks";
export type DrawColor = "violet" | "blue" | "orange" | "aqua" | "yellow" | "magenta" | "green" | "red" | "ink" | "muted";
export type Shape = ["point", number, number, DrawColor, number] | ["points", DrawColor, number, number[]] | ["line", number, number, number, number, DrawColor] | ["circle", number, number, number, DrawColor] | ["ellipse", number, number, number, number, number, DrawColor] | ["pose", number, number, number, DrawColor] | ["text", number, number, string, DrawColor];
export type StartJob = BuildJob | DoctorJob | MotorCurvesJob | DriftJob | OdometryJob | MclStatsJob | BenchJob | CalibrateJob | SweepJob | RouteJob | RouteSeedsJob | CalibrationProgramJob | CalibrationPracticeJob | CalibrationUsbJob | CalibrationFitJob | CalibrationCheckJob | CalibrationPlanJob | CalibrationHardwareJob | VscodeJob;
export type ServerMessage = SessionMessage | StatusMessage | SceneMessage | FrameMessage | OverlayMessage | DrawingsMessage | FollowingMessage | MotionsMessage | SettingsMessage | ConsoleMessage | BuildMessage | ErrorMessage | RecordedMessage | ChangedMessage;
export type ClientCommand = SimpleCommand | StepCommand | SpeedCommand | InputCommand;

/** A virtual driver that drives the robot along a log's path (`vexsim.runtime.follow`): the program's driver control, through its own sticks and drive curve. */
export interface Follow {
  log?: string | null;
  sticks?: "tank" | "arcade";
  curve?: [number, number, number] | null;
}

/** The time a PROS run's code takes on a Brain (`vexsim.bridge.cpu`): measured on this computer as it runs, or charged as a recording has it, so that the code takes that long. */
export interface Cpu {
  mode: "measure" | "charge";
  costs?: string | null;
  session?: string | null;
  factor?: number | null;
}

/** Everything `vexsim run` takes that decides what is simulated. Paths are as given: relative to the working directory for the CLI, to the workspace for the UI (`resolved` makes them absolute). `start` is x, y (inches) and heading (degrees, counter-clockwise from +x). */
export interface RunSpec {
  robot: string;
  program?: string | null;
  routine?: string | null;
  route?: string | null;
  field?: string | null;
  mode?: "autonomous" | "driver" | "match" | "skills" | null;
  start?: [number, number, number];
  seed?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  rules?: "override" | "pinnacle" | null;
  input?: string | null;
  follow?: Follow | null;
  env?: Record<string, string>;
  sd?: string | null;
  busy_timeout?: number;
  battery_soc?: number;
  motor_temp_c?: number | null;
  cpu?: Cpu | null;
}

export interface Issue {
  severity: "error" | "warning";
  location: string;
  message: string;
}

export interface AppInfo {
  version: string;
  workspace: string;
  workspace_name: string;
  python: string;
  platform: string;
  pages: number;
  stops_when_closed?: boolean;
}

export interface WorkspaceItem {
  kind: ItemKind;
  path: string;
  name: string;
  detail: string;
  problem: string;
  followable?: boolean;
  libraries?: ("lemlib" | "fblib")[] | null;
  routine?: string | null;
}

export interface WorkspaceInfo {
  root: string;
  name: string;
  items: WorkspaceItem[];
  stamp?: string;
}

/** `GET /api/workspace?unless=stamp`: the folder is as it was when that stamp was given, so the answer the page has still stands (nothing was read to say so). */
export interface WorkspaceUnchanged {
  unchanged?: true;
  stamp: string;
}

export interface SessionInfo {
  id: string;
  spec: RunSpec;
  command: string;
  state: SessionState;
  message: string | null;
  mode: string;
  created: number;
  run_id: string | null;
}

/** A long task (`GET /api/jobs/{id}?since=n&items_since=k`): its log from line n on, its items (parts of its result that came early) from k on, and once it's done, its result. Listed jobs (`GET /api/jobs`) carry neither, nor their result. */
export interface JobInfo {
  id: string;
  kind: string;
  title: string;
  params: Record<string, unknown>;
  state: JobState;
  log: string[];
  log_size: number;
  progress: [number, number] | null;
  items: Record<string, unknown>[];
  items_size: number;
  result: Record<string, unknown> | null;
  error: string | null;
  created: number;
  started: number | null;
  finished: number | null;
}

export interface StartSession {
  spec: RunSpec;
  replace?: boolean;
  name?: string | null;
  robot_log?: boolean;
  seconds?: number | null;
  max_seconds?: number | null;
}

/** A session's run again (`POST /api/sessions/{id}/restart`): `robot_log`, whether its runs log the robot's sensors from now on (None: as they did). */
export interface RestartSession {
  robot_log?: boolean | null;
}

/** What a benchmark's or a sweep's settings are held to once their code's time is known. */
export interface CpuLimits {
  budget?: number;
  epsilon?: number;
  control_ms?: number;
}

/** `vexsim build`. */
export interface BuildJob {
  kind: "build";
  project: string;
  debug?: boolean;
  workers?: number | null;
}

/** `vexsim doctor`: is there a compiler that builds and runs PROS projects? */
export interface DoctorJob {
  kind: "doctor";
  cxx?: string | null;
}

/** `vexsim motor-curves`; its result is a `MotorCurves`. */
export interface MotorCurvesJob {
  kind: "motor_curves";
  cartridge?: "red" | "green" | "blue" | "5.5w";
  supply_voltage?: number;
  points?: number;
}

/** `vexsim drift`; its result is a `Drift`. */
export interface DriftJob {
  kind: "drift";
  robot: string;
  left?: number;
  right?: number;
  seconds?: number;
  lateral_mu?: number[];
  rules?: "override" | "pinnacle" | null;
}

/** `vexsim odometry`; its result is an `Odometry`. */
export interface OdometryJob {
  kind: "odometry";
  robot: string;
  script?: "gentle" | "aggressive";
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  seed?: number;
  gps_strip?: boolean;
  rules?: "override" | "pinnacle" | null;
}

/** `vexsim mcl-stats`; its result is an `MclStats`, as the command's --json writes it. */
export interface MclStatsJob {
  kind: "mcl_stats";
  logs: string[];
  stack_face?: number;
  truth?: string | null;
  mcl_start_s?: number | null;
}

/** `vexsim bench`; its result is the id of a `BenchResult`. */
export interface BenchJob {
  kind: "bench";
  scenario: string;
  seeds?: number;
  first_seed?: number;
  robot_seeds?: number[] | null;
  run_seeds?: number[] | null;
  rules?: "override" | "pinnacle" | null;
  workers?: number | null;
  localizers?: string[] | null;
  controllers?: string[] | null;
  worst_cases?: boolean;
  cpu?: Cpu | null;
  cpu_limits?: CpuLimits | null;
}

/** `vexsim calibrate`; its result is the id of a `CalibrationResult`. */
export interface CalibrateJob {
  kind: "calibrate";
  robot: string;
  log: string;
  fit?: string[] | null;
  compare_only?: boolean;
  max_iterations?: number;
  workers?: number | null;
}

/** A sweep, as .vexsim/sweeps.yaml keeps it. */
export interface Sweep {
  name: string;
  description?: string;
  runs: string[];
  follow?: string[];
  vary?: Record<string, string[]>;
  seeds?: number;
  first_seed?: number;
  placement_sd?: [number, number, number];
  max_seconds?: number;
}

/** A sweep (saved or not); its result is the id of a `SweepResult`. */
export interface SweepJob {
  kind: "sweep";
  sweep: Sweep;
  workers?: number | null;
  cpu?: Cpu | "off" | null;
  cpu_limits?: CpuLimits | null;
}

/** A route run headless (`vexsim route run`); its result is a `RouteRun`. */
export interface RouteJob {
  kind: "route";
  route: string;
  seed?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  text?: string | null;
  routine?: string | null;
  robot?: string | null;
  field?: string | null;
  start?: [number, number, number] | null;
}

/** A route (or an FBLib routine: the rest as a `RouteJob` has it) run headless over the first `seeds` seeds, from 0, side by side; its result is a `RouteSeeds`. */
export interface RouteSeedsJob {
  kind: "route_seeds";
  route: string;
  seeds?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  text?: string | null;
  routine?: string | null;
  robot?: string | null;
  field?: string | null;
  start?: [number, number, number] | null;
  workers?: number | null;
}

/** Plan a calibration session on the field and write its program into a PROS project (`vexsim calibration program`); its result is the project's folder. */
export interface CalibrationProgramJob {
  kind: "calibration_program";
  robot: string;
  field: string;
  folder: string;
  margin?: number;
  force?: boolean;
  workers?: number | null;
}

/** A practice session: the simulated student runs the program in vexsim, its logs collected into `session` (marked as practice). */
export interface CalibrationPracticeJob {
  kind: "calibration_practice";
  robot: string;
  field: string;
  program: string;
  session: string;
  tests?: string[] | null;
  unlike?: boolean;
}

/** Collect over USB (no card in the brain) until stopped (`DELETE /api/jobs/{id}`): each log the program prints, added to the session as it ends. */
export interface CalibrationUsbJob {
  kind: "calibration_usb";
  session: string;
  port?: string | null;
}

/** Fit a calibration session (`vexsim calibrate ROBOT SESSION`): its report, and report/report.json for the page (`SessionReport`). */
export interface CalibrationFitJob {
  kind: "calibration_fit";
  robot: string;
  session: string;
  field?: string | null;
  workers?: number | null;
}

/** The autonomous check (`vexsim calibration check-auton`); its result is the id of an `AutonCheckResult`. */
export interface CalibrationCheckJob {
  kind: "calibration_check";
  robot: string;
  field: string;
  program: string;
  logs: string[];
  ends: string[];
  routine?: string | null;
  env?: Record<string, string>;
  seeds?: number;
  max_distance_in?: number | null;
  max_heading_deg?: number | null;
  workers?: number | null;
}

/** Plan a calibration session on the field, without its program (`vexsim calibration plan`): the plan and its maps in the folder's plan/, as the program's would be. */
export interface CalibrationPlanJob {
  kind: "calibration_plan";
  robot: string;
  field: string;
  folder: string;
  margin?: number;
  workers?: number | null;
}

/** Fit a session's hardware tests (`vexsim calibration hardware ROBOT SESSION`): kept in its report/, for the page (`HardwareReport`). */
export interface CalibrationHardwareJob {
  kind: "calibration_hardware";
  robot: string;
  session: string;
  field?: string | null;
  room_c?: number | null;
  tape?: boolean;
  profile?: string | null;
  localization_log?: string | null;
}

/** `vexsim vscode [--code EDITOR]`: vexsim's VS Code extension packaged and installed in VS Code, or another editor of its kind; its result says where the package is. */
export interface VscodeJob {
  kind: "vscode";
  editor?: "code" | "code-insiders" | "cursor" | "codium";
}

/** Where a step of a route ended in a run (LemLib's convention: x, y in inches, theta in degrees clockwise from +y); times are seconds into the autonomous period. */
export interface RouteStepEnd {
  number: number;
  kind: string;
  label: string;
  started_s: number | null;
  ended_s: number | null;
  duration_s: number | null;
  pose: [number, number, number] | null;
  lemlib: [number, number, number] | null;
  timed_out: boolean | null;
  result?: string | null;
  motion_result?: RouteMotionResult | null;
}

/** What one of vexsim's own motions said of itself as it ended (its `Result`). */
export interface RouteMotionResult {
  status: string;
  error_in: number;
  exit_speed_in_s: number;
  duration_ms: number;
  max_lag_in: number;
}

/** A step in its library's own dry run of the route (same convention). */
export interface RoutePlanStep {
  number: number;
  pose: [number, number, number] | null;
  seconds: number | null;
  result: string | null;
}

/** A route as its library plans it: FBLib's dry run of the steps, its controllers on an ideal drive (what its selector previews a routine with). */
export interface RoutePlan {
  error: string | null;
  steps: RoutePlanStep[];
  seconds: number | null;
  path: [number, number][];
}

/** A route run headless: where each step ended. */
export interface RouteRun {
  name: string;
  error: string | null;
  started: boolean;
  finished: boolean;
  ended_s: number | null;
  period_s: number;
  steps: RouteStepEnd[];
  path?: [number, number, number, number][];
  plan?: RoutePlan | null;
  json_text?: string;
}

export interface RouteParamInfo {
  name: string;
  type: string;
  kind: "integer" | "number" | "bool" | "enum" | "code";
  default: string | null;
  value: number | boolean | string | null;
  values?: string[];
}

/** How a function moves the robot, as the `// vexsim:` comment above it says. */
export interface MotionHintInfo {
  motion: "drive" | "turn_by" | "turn_to_heading" | "turn_to_point" | "arc" | "point" | "pose" | "none";
  args: (string | number)[];
}

/** One of the team's functions a route can call (`vexsim.bridge.functions`). */
export interface RouteFunctionInfo {
  name: string;
  header: string;
  line: number;
  declaration: string;
  params: RouteParamInfo[];
  required: number;
  hint: MotionHintInfo | null;
  hint_problem: string | null;
}

export interface NotRouteFunctionInfo {
  name: string;
  header: string;
  line: number;
  why: string;
}

/** A step as the route's file has it: `kind` is a motion's (move_to_point...), a pause's, `call`, or `invalid` (it doesn't read). A routine's (read from its C++): FBLib's method name, its options by FBLib's field names, or `code`, a statement kept as written. */
export interface RouteStepData {
  kind: string;
  library?: "lemlib" | "fblib";
  target: number[];
  timeout: number | null;
  side: "left" | "right" | null;
  options: Record<string, number | boolean | string>;
  function: string | null;
  args: Record<string, number | boolean | string>;
  label: string;
  code?: Record<string, string>;
  text?: string | null;
  comment?: string | null;
}

/** A route (`vexsim.app.routes.Route`), its numbers in LemLib's convention. */
export interface RouteData {
  name: string;
  library?: "lemlib" | "fblib";
  start: [number, number, number];
  robot: string | null;
  field: string | null;
  functions: string[];
  steps: RouteStepData[];
  drive?: Record<string, number>;
  routine?: string | null;
  start_written?: boolean;
  start_from?: string | null;
}

/** The model of the drive a route's arcs and smooth paths drive with, and the limits they're planned within (`vexsim.calibration.feedforward.DriveModel`): what the route's drive: section gives, and vexsim's for the rest, from its robot's config. */
export interface RouteDriveInfo {
  kS: number;
  kV: number;
  kA: number;
  kT: number;
  kP: number;
  max_velocity: number;
  max_accel: number;
  max_lateral_accel: number;
  top_speed: number;
}

/** A field of one of an FBLib motion's params structs, as FBLib declares it (`vexsim.bridge.fblib_api`); a step keeps it under `key`. */
export interface FblibFieldInfo {
  key: string;
  struct: string;
  name: string;
  type: string;
  kind: "number" | "integer" | "bool" | "enum" | "code";
  default: number | boolean | string | null;
  default_text: string;
  help: string;
  hidden: boolean;
  enum: string | null;
}

export interface FblibParamInfo {
  name: string;
  type: string;
  kind: string;
  default: string | null;
  enum: string | null;
  struct: string | null;
}

/** One of `FBLIB::Chassis`'s motions: what its target is drawn as (`shape`, from its parameters' names; None: from FBLib's plan alone), and whether it moves, turns, swings or settles on a point close by. */
export interface FblibMotionInfo {
  name: string;
  kind: "move" | "turn" | "swing" | "settle";
  shape: "point" | "pose" | "heading" | "distance" | "arc" | "arc_to" | "path" | "poses" | null;
  code_only: boolean;
  params: FblibParamInfo[];
  fields: FblibFieldInfo[];
}

/** FBLib's API, as the project's own headers declare it. */
export interface FblibApiInfo {
  motions: FblibMotionInfo[];
  enums: Record<string, string[]>;
  pause: boolean;
  registration: boolean;
  wait_turned?: boolean;
  drive_model?: boolean;
}

/** A route's text, checked: its issues where they're written, and when it reads, the route, the functions its headers declare, its robot and field to draw, and where each step is written (`steps[3]`). */
export interface RouteCheck {
  issues: PlacedIssue[];
  route: RouteData | null;
  functions: RouteFunctionInfo[];
  more_functions?: RouteFunctionInfo[];
  others: NotRouteFunctionInfo[];
  headers: string[];
  preview: Preview | null;
  track: number | null;
  drive?: RouteDriveInfo | null;
  libraries?: ("lemlib" | "fblib")[];
  places: Record<string, TextSpan>;
  project: string | null;
  robot_path: string | null;
  field_path: string | null;
  api?: FblibApiInfo | null;
  drive_cpp?: string | null;
  convertible?: boolean;
  own_library?: boolean;
}

/** A route, opened for editing. `version` is of the bytes on disk. */
export interface RouteFile {
  path: string;
  text: string;
  version: string;
  check: RouteCheck;
  routine?: string | null;
}

export interface RouteCheckRequest {
  path: string;
  text: string;
  routine?: string | null;
  robot?: string | null;
  field?: string | null;
}

/** A change to a route's text: `set` a value at `location`, `add` one to the end of the list there, `remove` the item or key there, `insert` one as the list item at `location` (`steps[2]`), or `move` the item there to the index `value` (`vexsim.app.yamledit`). */
export interface RouteEdit {
  op: "set" | "add" | "remove" | "rename" | "insert" | "move";
  location: string;
  value?: unknown;
}

export interface RoutePatchRequest {
  path: string;
  text: string;
  edits: RouteEdit[];
  routine?: string | null;
  robot?: string | null;
  field?: string | null;
}

/** The text with the edits made in place (nothing else in it changed), checked. */
export interface RoutePatched {
  text: string;
  check: RouteCheck;
}

/** A new route in a PROS project's routes/ folder (never over a file), with the robot and field given (workspace paths) and its start where the run bar has it (x, y, heading). Its motions are `library`'s, one the project holds; with none given, the project's: LemLib's, or FBLib's in a project that holds FBLib and not LemLib. */
export interface NewRouteRequest {
  project: string;
  name: string;
  robot?: string | null;
  field?: string | null;
  start?: [number, number, number];
  library?: "lemlib" | "fblib" | null;
}

export interface NewRoute {
  path: string;
  routine?: string | null;
  note?: string | null;
}

/** A mirrored copy of a route: across x = 0 (`x`: x becomes -x) or y = 0 (`y`). */
export interface MirrorRouteRequest {
  path: string;
  text: string;
  axis: "x" | "y";
  routine?: string | null;
}

export interface MirroredRoute {
  path: string;
  notes: string[];
  routine?: string | null;
}

/** One of an FBLib project's routines, in its file: to copy (as `name`) or delete. */
export interface FblibRoutineRequest {
  path: string;
  routine: string;
  name?: string | null;
}

/** A routine a change made (a new one, a copy, a mirrored copy), in its file. */
export interface FblibRoutineMade {
  path: string;
  routine: string;
  notes?: string[];
}

/** Write a PROS project's routes into it as routines (`POST /api/routes/export`). `update_library`: and update its copy of vexsim's motion library, if it's an older one that nobody has changed. */
export interface RoutesExportRequest {
  project: string;
  update_library?: boolean;
}

/** A route as a routine: `name()`, from `route` (relative to the project), starting at LemLib's x, y, theta. */
export interface ExportedRoutine {
  name: string;
  route: string;
  start: [number, number, number];
}

/** A file an export writes (relative to the project), and its change as a unified diff. */
export interface ExportedFile {
  path: string;
  state: "new" | "changed" | "unchanged";
  diff: string;
}

/** The project's own copy of vexsim's motion library (`vexsim.bridge.motionlib`), where its routes need it: what it is, whether an export can update it, and whether this one does. */
export interface ExportedLibrary {
  state: "current" | "older" | "newer" | "changed";
  says: string;
  can_update: boolean;
  updated: boolean;
}

/** A project's routes as routines (`vexsim.app.autons`): what an export would write (`GET`), or wrote (`POST`); the routes it leaves out, and why. No routines: none can be exported until the project's motion library is updated. */
export interface RoutesExport {
  project: string;
  routines: ExportedRoutine[];
  files: ExportedFile[];
  left_out: string[];
  notes: string[];
  library?: ExportedLibrary | null;
}

/** Write an FBLib route from before FBLib's routines were C++ into its project's auton file as a routine (`POST /api/routes/convert`); the route's file stays. */
export interface ConvertRouteRequest {
  path: string;
}

/** An FBLib route as a routine (`vexsim.app.autons.convert`): what converting it would write (`GET`), or wrote (`POST`). */
export interface ConvertedRoute {
  path: string;
  routine: string;
  function: string;
  file: ExportedFile;
  notes: string[];
  robot?: string | null;
  field?: string | null;
}

/** Why a run can't start (HTTP 422). */
export interface RunProblem {
  error: string;
  issues: Issue[];
}

export interface PreviewRequest {
  robot: string;
  field?: string | null;
}

/** A robot and a field before any run, to show them and drag the robot to its start. */
export interface Preview {
  robot: RobotScene;
  field: FieldScene;
  pieces: [number, number][];
}

/** A named run, kept in the workspace's .vexsim/launch.yaml. */
export interface RunConfiguration {
  robot: string;
  program?: string | null;
  routine?: string | null;
  route?: string | null;
  field?: string | null;
  mode?: "autonomous" | "driver" | "match" | "skills" | null;
  start?: [number, number, number];
  seed?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  rules?: "override" | "pinnacle" | null;
  input?: string | null;
  follow?: Follow | null;
  env?: Record<string, string>;
  sd?: string | null;
  busy_timeout?: number;
  battery_soc?: number;
  motor_temp_c?: number | null;
  cpu?: Cpu | null;
  name: string;
}

export interface RunConfigurations {
  file: string;
  configurations: RunConfiguration[];
  error?: string | null;
}

export interface SaveConfigurations {
  configurations: RunConfiguration[];
}

/** A saved run that starts a routine by a name it no longer has, and what to write there. */
export interface RenamedRun {
  name: string;
  routine?: string | null;
  auton?: string | null;
}

/** A renamed routine's new name into the saved runs that start it by the old one (`PATCH /api/configurations`): written in place, the file's comments kept. */
export interface RenameInRuns {
  runs: RenamedRun[];
}

export interface WheelMount {
  name: string;
  x: number;
  y: number;
  heading: number;
  diameter: number;
  type: string;
  roller: number;
}

export interface SensorMount {
  kind: "imu" | "distance" | "gps";
  port: number;
  x: number;
  y: number;
  heading: number;
}

export interface MechanismMount {
  name: string;
  range: [number, number] | null;
}

export interface RobotScene {
  name: string;
  footprint: [number, number];
  outline?: [number, number][][] | null;
  wheels: WheelMount[];
  sensors: SensorMount[];
  mechanisms: MechanismMount[];
}

export interface CircleObstacle {
  shape: "circle";
  name: string;
  x: number;
  y: number;
  radius: number;
  color: string | null;
  solid: boolean;
  height?: number | null;
  bottom?: number;
  motion?: [number, number, number][] | null;
}

export interface PolygonObstacle {
  shape: "polygon";
  name: string;
  points: [number, number][];
  color: string | null;
  solid: boolean;
  height?: number | null;
  bottom?: number;
  motion?: [number, number, number][] | null;
}

export interface PieceStyle {
  radius: number;
  color: string | null;
}

/** A line on the floor (a field config's `autonomous_line`), which nothing touches. */
export interface FieldLine {
  name: string;
  role: "divider" | "midfield" | "load_zone";
  x: number;
  y: number;
  heading: number;
  length: number | null;
  width: number | null;
  color: string | null;
}

export interface FieldScene {
  name: string;
  size: [number, number];
  obstacles: (CircleObstacle | PolygonObstacle)[];
  pieces: PieceStyle[];
  off_field?: (CircleObstacle | PolygonObstacle)[];
  lines?: FieldLine[];
}

export interface SessionMessage {
  type: "session";
  session: SessionInfo;
}

export interface StatusMessage {
  type: "status";
  state: SessionState;
  message: string | null;
  mode: string;
}

/** What doesn't move in a run: the robot and field, and what was asked for. */
export interface Scene {
  robot: RobotScene;
  field: FieldScene;
  mode: string;
  start: [number, number, number];
  seed: number;
  spec: RunSpec;
  command: string;
  run_id: string | null;
}

/** Sent when a run starts or restarts. */
export interface SceneMessage {
  robot: RobotScene;
  field: FieldScene;
  mode: string;
  start: [number, number, number];
  seed: number;
  spec: RunSpec;
  command: string;
  run_id: string | null;
  type: "scene";
}

export interface ControllerState {
  analog: Record<string, number>;
  digital: string[];
}

/** Where everything is at one moment (a recorded run's tape keeps these). */
export interface FrameState {
  t: number;
  phase: string;
  pose: [number, number, number];
  estimate: [number, number, number] | null;
  speed_in_s: number;
  battery: [number, number];
  wheels: [number, number, number, number, number][];
  distance: Record<string, number | null>;
  pieces: [number, number][];
  contacts: [number, number][];
  motors: [number, number, number, boolean][];
  controller: ControllerState;
  imu: Record<string, [number, number] | null>;
  gps: Record<string, [number, number, number, number, boolean] | null>;
  mechanisms: number[];
  period_left: number | null;
  off_field?: string[] | null;
  sensor_use?: Record<string, string> | null;
}

/** Where everything is, about 60 times a second while running. */
export interface FrameMessage {
  t: number;
  phase: string;
  pose: [number, number, number];
  estimate: [number, number, number] | null;
  speed_in_s: number;
  battery: [number, number];
  wheels: [number, number, number, number, number][];
  distance: Record<string, number | null>;
  pieces: [number, number][];
  contacts: [number, number][];
  motors: [number, number, number, boolean][];
  controller: ControllerState;
  imu: Record<string, [number, number] | null>;
  gps: Record<string, [number, number, number, number, boolean] | null>;
  mechanisms: number[];
  period_left: number | null;
  off_field?: string[] | null;
  sensor_use?: Record<string, string> | null;
  type: "frame";
  state: SessionState;
  speed: number | null;
  rate: number;
  lcd: string[];
  controller_screen: string[];
}

/** A Python program's chassis motion: its path and target. */
export interface Overlay {
  path: [number, number][] | null;
  target: [number, number, number | null] | null;
}

/** Sent when the motion's path or target changes. */
export interface OverlayMessage {
  path: [number, number][] | null;
  target: [number, number, number | null] | null;
  type: "overlay";
}

/** What the robot code has drawn (`vexsim::draw_*`, `bot.draw`), by layer: sent when it changes. */
export interface DrawingsMessage {
  type: "drawings";
  layers: Record<string, Shape[]>;
}

/** A run that follows a log (`RunSpec.follow`) began to: `start` is the moment of the run that goes with the log's first update. */
export interface FollowingMessage {
  type: "following";
  start: number;
}

/** How the run's routine has gone so far: sent whenever a step or a period starts or ends. */
export interface MotionsMessage {
  steps: MotionRow[];
  periods: PeriodRow[];
  cpu?: CpuProfile | null;
  route: boolean;
  type: "motions";
}

/** A setting a program says it reads from its run's environment (`vexsim::setting`, `bot.setting`: `vexsim.runtime.settings`). */
export interface ProgramSetting {
  name: string;
  kind: "number" | "flag" | "text" | "choice";
  value: string;
  label?: string;
  group?: string;
  about?: string;
  choices?: string[];
}

/** What a program said of its settings the last time it ran (`GET /api/settings?program=`); `known` is false for one that hasn't run yet. */
export interface ProgramSettings {
  program: string;
  known: boolean;
  settings: ProgramSetting[];
}

/** `POST /api/settings/find`: the run whose program is asked which settings it reads, as the run bar has it. */
export interface FindSettings {
  spec: RunSpec;
}

/** What a program says of its settings now, having been run for a moment to ask it (`POST /api/settings/find`): `known` is false only if it couldn't be asked, and `problem` then says why. */
export interface FoundSettings {
  program: string;
  known: boolean;
  settings: ProgramSetting[];
  problem?: string | null;
}

/** The settings the run's program says it reads: sent when it has said them (as it starts), and again if it says more. */
export interface SettingsMessage {
  type: "settings";
  settings: ProgramSetting[];
}

/** How far the robot code's pose was from the true one (see `Recorder.pose_error`). */
export interface PoseErrorSummary {
  mean_in: number;
  max_in: number;
  max_at_s: number;
  final_in: number;
  mean_deg: number;
  max_deg: number;
}

/** A recorded run, as its run.json has it. */
export interface RunRecord {
  id: string;
  name: string;
  created: number;
  spec: RunSpec;
  command: string;
  mode: string;
  robot: string;
  field: string;
  duration: number;
  ended: "finished" | "stopped" | "restarted" | "error";
  message: string | null;
  pose_error: PoseErrorSummary | null;
  samples: number;
  kept?: boolean;
  follow_start?: number | null;
  physics?: "compiled" | "python" | null;
  assumes?: Record<string, string> | null;
  derated_s?: number | null;
  cpu_costs?: boolean;
}

/** A run ended (finished, stopped, restarted, failed) and was recorded. */
export interface RecordedMessage {
  type: "recorded";
  run: RunRecord;
}

/** Files this run was made from (its program or project, its robot, field, route) have changed since it started: `files`, as the workspace names them. What's on the field is the code as it was; Restart runs it as it is now. Sent again when more change. */
export interface ChangedMessage {
  type: "changed";
  files: string[];
}

/** When what changes seldom changed: [time, the new value]. */
export interface TapeEvents {
  overlay: [number, Overlay][];
  lcd: [number, string[]][];
  controller_screen: [number, string[]][];
  drawings?: [number, Record<string, Shape[]>][];
}

/** A recorded run to scrub: its scene, and a frame every 50 ms of simulated time. */
export interface Tape {
  scene: Scene;
  samples: FrameState[];
  events: TapeEvents;
}

/** A run's 10 ms telemetry log as columns (at most 5000 rows), for plots: the log's columns (time_s, x_in, motor1_current_a, ...) plus error_in and error_deg, the robot code's pose error; and when each phase begins. */
export interface Telemetry {
  columns: Record<string, (number | null)[]>;
  phases: [number, string][];
}

export interface RunDetails {
  run: RunRecord;
  console: string[];
  motions?: RunMotions | null;
}

/** What `vexsim run --motions FILE` writes, and a recorded run's `GET /api/runs/{id}/motions.json`: each motion the robot code reported, against where the robot really was, and how each period ended. */
export interface MotionsReport {
  cpu?: CpuProfile | null;
  motions: MotionRow[];
  periods: PeriodRow[];
}

export interface RunUpdate {
  kept?: boolean | null;
  name?: string | null;
}

/** A file a recorded run left besides its record (`GET /api/runs/{id}/files`): one its code wrote to its SD card (what it opened under /usd/), the robot log it recorded (`robot_log.csv`: `StartSession.robot_log`), or the time its code took (`cpu.json`: `RunSpec.cpu`). */
export interface RunFile {
  name: string;
  path: string;
  kind: "robotlog" | "mcllog" | "cpucosts" | "other";
  detail: string;
  size: number;
  plays: boolean;
  followable: boolean;
}

/** Open a telemetry log (vexsim run --record) from the workspace, drawn with a robot: with none, a stand-in, an 18-inch square (its plots need no robot). */
export interface ReplayRequest {
  log: string;
  robot?: string | null;
  field?: string | null;
}

export interface Replay {
  name: string;
  tape: Tape;
  telemetry: Telemetry;
  console?: string[];
}

/** How a robot's MCL ran, by its log. */
export interface MclLogSummary {
  updates: number;
  duration_s: number;
  sensors: number;
  particles: number;
  start: [number, number, number];
  interval_ms: [number, number, number] | null;
  no_reading_pct: number | null;
  spread_in: [number, number];
}

/** A robot's MCL log (`vexsim.mcllog`), to play on the field: where its code thought it was, update by update, and what it saw, drawn as the robot code's drawings are. There's no truth: only the real robot knew where it was. */
export interface MclLogTape {
  kind?: "mcl";
  name: string;
  path: string;
  summary: MclLogSummary;
  times: number[];
  estimate: [number, number, number][];
  drawings: [number, Record<string, Shape[]>][];
}

/** What a robot log (vexsim's logger) holds, as it plays on the field. */
export interface RobotLogSummary {
  rows: number;
  duration_s: number;
  interval_ms: number | null;
  pose: string;
  poses: string[];
  start: [number, number, number];
  distance_sensors: number;
  no_reading_pct: number | null;
  robot: string | null;
  field: string | null;
  test: string | null;
  routine: string | null;
}

/** Another pose a robot log's code logged (MCL's, beside LemLib's), as a path: its point at each frame from `first` on (a frame it didn't log keeps the point before). */
export interface LogPath {
  name: string;
  color: DrawColor;
  first: number;
  xs: number[];
  ys: number[];
}

/** A robot log (`vexsim.app.logtape`), to play on the field as an MCL log plays: where its code thought it was (a pose it logged; a calibration log's, by odometry from its spot), its other poses and each distance sensor's reading as a ray, row by row. There's no truth: only the real robot knew where it was. */
export interface RobotLogTape {
  kind?: "robot";
  name: string;
  path: string;
  summary: RobotLogSummary;
  times: number[];
  estimate: [number, number, number][];
  drawings: [number, Record<string, Shape[]>][];
  paths: LogPath[];
}

/** A robot log that reads but has no path to play on the field: no pose of its code's, and no spot it started on (the quick fit's routine logs none). Why, in words. */
export interface NothingToPlay {
  kind?: "none";
  path: string;
  why: string;
}

/** Where a log a run can follow starts (`GET /api/logstart?path=`): an MCL log's first estimate, or the first pose a robot log's code logged (vexsim_log::pose). A run that follows it starts the robot there, as `vexsim run --follow LOG` does without --start. */
export interface LogStart {
  path: string;
  start: [number, number, number];
}

/** A PROS project's routine (`vexsim.bridge.routines`): a function its include/custom/auton.hpp declares that takes no arguments; in a project that holds FBLib, one it registers with FBLib's selector (or its auton file's other `void name()`). */
export interface RoutineInfo {
  name: string;
  line: number;
  source: string | null;
  start: [number, number, number] | null;
  display?: string | null;
  registered?: boolean;
}

export interface NotRoutineInfo {
  name: string;
  line: number;
  why: string;
}

/** A route in a PROS project's routes/ folder (`vexsim.app.routes`), to run it. */
export interface RouteInfo {
  path: string;
  name: string;
  robot: string | null;
  field: string | null;
  start: [number, number, number] | null;
  problem: string | null;
}

/** A PROS project's routines, to pick one for a run, and its routes. */
export interface ProjectRoutines {
  header: string;
  found: boolean;
  routines: RoutineInfo[];
  others: NotRoutineInfo[];
  routes?: RouteInfo[];
}

/** A motor still mounted, with no active port or torque in the simulation. */
export interface UnpluggedMotor {
  power_w: 5.5 | 11;
  drive?: boolean;
}

export interface RobotConfig {
  rules?: "override" | "pinnacle" | null;
  unplugged_motors?: UnpluggedMotor[];
  version?: 1;
  name?: string | null;
  body: BodyConfig;
  drivetrain: DrivetrainConfig;
  mechanisms?: Record<string, MechanismConfig>;
  sensors?: (ImuConfig | RotationConfig | DistanceConfig | GpsConfig)[];
  overrides?: Record<string, boolean | number | string>;
}

export interface BodyConfig {
  mass_kg: number;
  inertia_kgm2?: "auto" | number;
  footprint_in?: [number, number] | null;
  shape?: (RectPart | CirclePart | OutlinePart)[] | null;
  cg_in: [number, number, number];
  battery?: "v5_default";
}

/** A rectangle in the robot's shape. */
export interface RectPart {
  type: "rect";
  pos_in?: [number, number];
  size_in: [number, number];
  heading_deg?: number;
}

/** A circle in the robot's shape. */
export interface CirclePart {
  type: "circle";
  pos_in?: [number, number];
  diameter_in: number;
}

/** A closed outline in the robot's shape: straight edges from point to point, and from the last point back to the first. Its edges mustn't cross. */
export interface OutlinePart {
  type: "outline";
  points_in: [number, number][];
}

export interface DrivetrainConfig {
  type: "differential" | "xdrive" | "mecanum" | "hdrive";
  max_lateral_accel?: number | null;
  wheels: WheelConfig[];
  gearing: Record<string, GearGroupConfig>;
}

export interface WheelConfig {
  name: string;
  pos_in: [number, number];
  heading_deg?: number;
  type: "omni" | "traction" | "mecanum";
  diameter_in: number;
  drop_in?: number;
  roller_angle_deg?: number | null;
}

export interface GearGroupConfig {
  motors: number[];
  cartridge: "red" | "green" | "blue" | "5.5w";
  motors_5_5w?: number[];
  ratio?: string | number;
  wheels: string[];
}

/** Motors that drive something other than the wheels: a lift, an intake, an arm. The mechanism is one rotating output (a lift's spool, a roller, an arm's pivot) geared to its motors. Load values are at that output; positions are output degrees from where it starts, positive in its motors' positive direction (a negative port is reversed, as in the drive's gearing groups). `ratio` gears its cartridge's motors; 5.5W motors among them (`motors_5_5w`) are geared to turn it as fast at their 200 rpm as those do at their rated speed. */
export interface MechanismConfig {
  motors: number[];
  cartridge: "red" | "green" | "blue" | "5.5w";
  motors_5_5w?: number[];
  powered_by_drive?: boolean;
  ratio?: string | number;
  inertia_kgm2?: number;
  load_torque_nm?: number;
  friction_nm?: number;
  range_deg?: [number, number] | null;
}

export interface TrackingWheelConfig {
  pos_in: [number, number];
  heading_deg?: number;
  diameter_in: number;
}

export interface ImuConfig {
  type: "imu";
  port: number;
  pos_in?: [number, number];
  mount_yaw_deg?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec";
  scale_error?: number | null;
  scale_error_cw?: number | null;
  scale_error_ccw?: number | null;
}

export interface RotationConfig {
  type: "rotation";
  port: number;
  reversed?: boolean;
  tracking_wheel?: TrackingWheelConfig | null;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec";
}

export interface DistanceConfig {
  type: "distance";
  port: number;
  pos_in: [number, number];
  heading_deg?: number;
  height_in?: number | null;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec";
  occlusion?: OcclusionConfig | null;
  occluders?: OccluderConfig[];
  glancing_short?: [number, number] | null;
  size_gain?: number;
  latency_ms?: number | null;
  scale?: number;
  offset_in?: number;
}

/** Episodes in which something that isn't on the field stands in front of a distance sensor (phase 25.1): `share` of its samples, in episodes of `samples` samples on average, read short, each episode at its own fraction (from `fraction`) of the distance to what the sensor would have seen. */
export interface OcclusionConfig {
  share: number;
  samples?: number;
  fraction?: [number, number];
}

/** Part of the robot that comes in front of a distance sensor (phase 25.1): while each mechanism `when` names is within its range of output angles (degrees from the start), the sensor reads `mm` away, with an object size from `size` (each reading's drawn between the two) and, if given, this `confidence`. */
export interface OccluderConfig {
  when: Record<string, [number, number]>;
  mm: number | [number, number];
  size?: [number, number];
  confidence?: number | null;
}

export interface GpsConfig {
  type: "gps";
  port: number;
  pos_in: [number, number];
  mount_yaw_deg?: number;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec";
}

export interface FieldConfig {
  version?: 1;
  name?: string;
  size_in?: [number, number];
  placement_tolerance_in?: number;
  gps_strip?: boolean | null;
  elements?: (ObstacleConfig | PieceConfig | AutonomousLine)[];
  pushes?: PushesConfig | null;
}

/** A fixed field element. The robot and pieces can't pass through it unless it's low enough to drive over (`solid: false`); a distance sensor sees it unless the sensor's beam is above its `height_in` or below its `bottom_in`. A real object of several shapes (a goal's tiers, a cup with a pin in it) is several obstacles, each a band between its bottom and its top; those the robot code takes away or puts back together (`changes`) share a name. */
export interface ObstacleConfig {
  type: "obstacle";
  placement?: "element" | "piece";
  placement_group?: string | null;
  wall?: "top" | "bottom" | "left" | "right" | null;
  name?: string | null;
  shape: "rect" | "circle" | "polygon";
  pos_in: [number, number];
  size_in?: [number, number] | null;
  diameter_in?: number | null;
  points_in?: [number, number][] | null;
  heading_deg?: number;
  height_in?: number | null;
  bottom_in?: number;
  solid?: boolean;
  color?: string | null;
  seen_within_in?: number | null;
  present?: boolean;
  changes?: boolean;
  trajectory?: [number, number, number][];
  reflectivity?: number;
}

/** A movable game piece, modeled as a disc that slides on the tiles. */
export interface PieceConfig {
  type: "piece";
  name?: string | null;
  pos_in: [number, number];
  diameter_in: number;
  mass_kg: number;
  friction?: number;
  restitution?: number;
  color?: string | null;
}

/** Nonphysical field divider through pos_in, directed along heading_deg. */
export interface AutonomousLine {
  type: "autonomous_line";
  name?: string | null;
  pos_in: [number, number];
  heading_deg?: number;
  role?: "divider" | "midfield" | "load_zone";
  length_in?: number | null;
  width_in?: number | null;
  color?: string | null;
}

/** Other robots shoving yours (phase 25.10): `count` times, at random moments between `after_s` and `after_s + within_s` into the run, it moves `distance_in` sideways, to its left or right, at once, and keeps going: nothing on board feels it but the sensors. Walls, obstacles and pinned pieces stop it on its way. */
export interface PushesConfig {
  count: number;
  distance_in?: number;
  after_s?: number;
  within_s?: number;
}

export interface Scenario {
  version?: 1;
  name: string;
  description?: string;
  robot: string;
  rules?: "override" | "pinnacle" | null;
  field?: string | null;
  start?: StartPose;
  noise?: "ideal" | "default" | "legacy" | "uncalibrated" | "calibrated" | "harsh" | "measured" | "spec" | null;
  battery_soc?: number;
  time_limit_s?: number;
  check_awp?: boolean | null;
  settle_window_s?: number;
  task: MoveToPointTask | MoveToPoseTask | TurnTask | DriveTask | FollowTask;
  disturbances?: (PushDisturbance | ImuBiasStep | TrackingWheelLiftoff)[];
  randomize?: Randomize;
  assume?: Assumptions;
  robot_seeds?: number[] | null;
  run_seeds?: number[] | null;
  localizers?: string[];
  controllers?: ControllerSpec[];
}

export interface Assumptions {
  voltage_cap?: ("none" | "rated")[];
}

export interface StartPose {
  x?: number;
  y?: number;
  heading?: number;
}

export interface MoveToPointTask {
  type: "move_to_point";
  x: number;
  y: number;
  forwards?: boolean;
  tolerance_in?: number;
}

export interface MoveToPoseTask {
  type: "move_to_pose";
  x: number;
  y: number;
  heading: number;
  tolerance_in?: number;
  heading_tolerance_deg?: number;
}

export interface TurnTask {
  type: "turn_to_heading";
  heading: number;
  heading_tolerance_deg?: number;
}

export interface DriveTask {
  type: "drive";
  distance_in: number;
  tolerance_in?: number;
}

export interface FollowTask {
  type: "follow";
  waypoints: [number, number][];
  tolerance_in?: number;
}

/** An external force on the robot (field frame, newtons), like another robot shoving it. */
export interface PushDisturbance {
  type: "push";
  at_s: number;
  duration_s: number;
  force_n: [number, number];
}

/** The IMU's gyro bias jumps (e.g. after an impact); calibration doesn't see it. */
export interface ImuBiasStep {
  type: "imu_bias_step";
  at_s: number;
  deg_per_s: number;
  port?: number | null;
}

/** A tracking wheel loses contact (e.g. over a field element) and stops counting. */
export interface TrackingWheelLiftoff {
  type: "tracking_wheel_liftoff";
  at_s: number;
  duration_s: number;
  port: number;
}

/** Per-seed variation. Standard deviations for the start, uniform ranges otherwise. */
export interface Randomize {
  element_offset_in?: number | null;
  piece_offset_in?: number | null;
  field_size_in?: number | [number, number] | null;
  field_xy_in?: number;
  fix_field_offsets?: boolean;
  start_xy_in?: number;
  start_heading_deg?: number;
  battery_soc?: [number, number] | null;
  params?: Record<string, [number, number]>;
}

/** A controller to compare: a built-in kind with options, `file.py:factory`, or `pros` with a PROS project. A factory is called as `factory(task, geometry, **options)` and returns a controller with `step(pose, frame, dt)` and `done()`. A PROS project's autonomous() reads the task with `vexsim::benchmark_task()` and does its own localization; `options` reach it as `task.option(name, fallback)`. */
export interface ControllerSpec {
  name: string;
  kind?: string | null;
  project?: string | null;
  options?: Record<string, unknown>;
}

/** Where something is written in a config: 1-based lines and columns, the end just past its last character. */
export interface TextSpan {
  line: number;
  column: number;
  end_line: number;
  end_column: number;
}

export interface PlacedIssue {
  severity: "error" | "warning";
  location: string;
  message: string;
  span: TextSpan | null;
}

/** A scenario's robot, as its forms offer it: the names of the baseline localizers its sensors allow, and its IMUs' and rotation sensors' ports. */
export interface ScenarioRobotInfo {
  localizers: string[];
  imu_ports: number[];
  rotation_ports: number[];
}

/** What a benchmark scenario's forms (its Design view) offer: each task type's built-in controller kinds (the first is its default), every number `randomize.params` can vary (a robot's override key) with the models' own value (None: not a finite number), the scenario's robot and field as workspace paths (None: none, or not a file in the workspace), and its robot, when that loads. */
export interface ScenarioChoices {
  controller_kinds: Record<string, string[]>;
  params: Record<string, number | null>;
  robot_path?: string | null;
  field_path?: string | null;
  robot?: ScenarioRobotInfo | null;
  defaults?: Record<string, number | string | boolean>;
  task_defaults?: Record<string, Record<string, number | string | boolean>>;
}

/** A config's text, checked as `vexsim validate-config` would (a scenario as `vexsim bench` loads it): its issues where they're written, and when it parses, the config itself (`robot`, `field` or `scenario`), its summary, and where each part the editor's diagram draws is written (`sensors[1]`, `elements[3]`). A scenario's YAML, when it reads as a mapping (whether or not it's a scenario), comes `written` as it is (JSON's values), with what its forms offer. */
export interface ConfigCheck {
  issues: PlacedIssue[];
  robot?: RobotConfig | null;
  field?: FieldConfig | null;
  scenario?: Scenario | null;
  summary?: string[];
  places?: Record<string, TextSpan>;
  written?: Record<string, unknown> | null;
  choices?: ScenarioChoices | null;
}

/** A robot or field config, or a benchmark scenario, opened for editing. `version` is of the bytes on disk. */
export interface ConfigFile {
  path: string;
  kind: ConfigKind;
  text: string;
  version: string;
  check: ConfigCheck;
}

/** Check a config's text as it's typed. `path`: the file's, in the workspace: a scenario's robot and field are looked for from its folder, as `vexsim bench` looks for them (none: they aren't). */
export interface ConfigCheckRequest {
  kind: ConfigKind;
  text: string;
  path?: string | null;
}

/** Write `value` where `location` is: one number, or a list of them (`pos_in`), as a drag on the diagram does. With an `op` (the Design view's forms and tools): `set` any value there (a word, a number, a list, a mapping; a missing key is added), `add` it to the end of the list there, `insert` it before the list item there (`elements[2]`), `move` the list item there to the index `value`, `remove` the item or key there, or `rename` the key there to `value`. */
export interface ConfigEdit {
  location: string;
  value?: unknown;
  op?: "set" | "add" | "insert" | "move" | "remove" | "rename" | null;
}

/** Make `edits` in a config's text. `path`: the file's, as for a check (a scenario's robot and field are looked for from its folder). */
export interface ConfigPatchRequest {
  kind: ConfigKind;
  text: string;
  edits: ConfigEdit[];
  path?: string | null;
}

/** The text with the edits made in place (nothing else in it changed), checked. */
export interface ConfigPatched {
  text: string;
  check: ConfigCheck;
}

/** Write a config. `version`: the one it was opened at; the save is refused (409) if the file has changed since. None overwrites whatever is there. */
export interface ConfigSave {
  path: string;
  text: string;
  version?: string | null;
}

export interface ConfigSaved {
  version: string;
}

/** One of vexsim's own documents (the README, a file in docs/), for the Guide page. */
export interface GuideDocument {
  id: string;
  path: string;
  title: string;
  about: string;
}

/** `GET /api/guide`: the documents there are to read. `available`: they're installed beside vexsim, so the page can show them; otherwise it links to `repository`'s. */
export interface GuideIndex {
  available: boolean;
  repository: string;
  documents: GuideDocument[];
}

/** `GET /api/guide/doc?id=`: a document's Markdown. */
export interface GuideText {
  document: GuideDocument;
  text: string;
}

/** Make a robot config at `path` (in the workspace; never over a file): a rectangle to draw over on a `preset` drivetrain (tank4, tank6, xdrive, mecanum, hdrive), or a copy of the robot at `source`, named `name`. */
export interface NewRobotRequest {
  path: string;
  name: string;
  preset?: string;
  source?: string | null;
}

export interface NewRobot {
  path: string;
}

/** One of vexsim's example fields a new field can start from (`GET /api/fields/examples`). */
export interface FieldExample {
  file: string;
  name: string;
  detail: string;
}

/** Make a field config at `path` (in the workspace; never over a file), named `name`: an empty field, its walls only (144 x 144 in), or a copy of the example field `example` (its file's name, as `GET /api/fields/examples` lists it). The answer is a WorkspaceFile. */
export interface NewFieldRequest {
  path: string;
  name: string;
  example?: string | null;
}

/** Make a benchmark scenario at `path` (in the workspace; never over a file) to start from: a `task` of that type for the robot config `robot` on the field `field` (None: no field), with the task's built-in controllers, and what a scenario can hold written in it as comments. The answer is a WorkspaceFile. */
export interface NewScenarioRequest {
  path: string;
  name: string;
  robot: string;
  field?: string | null;
  task: "move_to_point" | "move_to_pose" | "turn_to_heading" | "drive" | "follow";
}

/** Put a drivetrain preset on a robot config's text: its wheels in the robot's box, its motors on free ports. The answer is a ConfigPatched. */
export interface ConfigDriveRequest {
  text: string;
  preset: string;
}

/** A file in the workspace, by its path there: one to copy (`POST /api/files/duplicate`, which answers with the copy's), or the copy. */
export interface WorkspaceFile {
  path: string;
}

export interface MotorCurve {
  command: string;
  label: string;
  speed_rpm: number[];
  torque_nm: number[];
  current_a: number[];
  power_w: number[];
}

/** A motor on the simulated dynamometer, under each command. */
export interface MotorCurves {
  cartridge: string;
  supply_voltage: number;
  current_limit_a: number;
  curves: MotorCurve[];
}

/** One roller friction's arc: the paths every 10 ms, to 0.01 in as `vexsim drift --csv` writes them; where the robot ends and how far off odometry is then, to 0.1 in as the command prints them. */
export interface DriftRun {
  lateral_mu: number;
  true: [number, number][];
  odometry: [number, number][];
  end_in: [number, number];
  final_error_in: number;
}

/** An arc at fixed side speeds, for each roller friction: the true path against what drive-encoder odometry believes. */
export interface Drift {
  left: number;
  right: number;
  seconds: number;
  runs: DriftRun[];
}

/** A localizer's estimate and its errors; the final and worst errors to 0.01, as `vexsim odometry` prints them. */
export interface OdometryEstimate {
  name: string;
  path: [number, number, number][];
  position_error_in: number[];
  heading_error_deg: number[];
  final_in: number;
  final_deg: number;
  worst_in: number;
}

/** A scripted drive, and each baseline localizer's estimate against the truth. */
export interface Odometry {
  script: string;
  noise: string | null;
  seed: number;
  note?: string | null;
  time_s: number[];
  truth: [number, number, number][];
  estimates: OdometryEstimate[];
}

/** The sensors: what nothing reads as, confidence close up, sizes, repeats, the period. */
export interface MclSensorStats {
  nothing_pct: number | null;
  nothing_confidence_0_pct: number | null;
  nothing_size_minus1_pct: number | null;
  nothing_velocity_0_pct: number | null;
  close_confidence_10_pct: number | null;
  close_confidence_63_pct: number | null;
  in_range_size_minus1_pct: number | null;
  max_mm: number | null;
  beyond_2000mm_pct: number | null;
  repeats_while_moving_pct: number | null;
  repeats_while_changing_pct: number | null;
  sample_period_ms: number | null;
}

export interface MclLag {
  median: number | null;
  windows: number;
}

export interface MclCompute {
  median: number | null;
  max: number | null;
}

export interface MclPeriod {
  median: number | null;
  p90: number | null;
  max: number | null;
}

/** The filter: readings used, used readings off the map, lag, jitter, the particles. */
export interface MclFilterStats {
  used_per_update: number | null;
  used_off_map_pct: number | null;
  used_wall_short_pct: number | null;
  used_wall_long_pct: number | null;
  lag_ms: MclLag;
  jitter_rms_in: number | null;
  jumps_over_1in_pct: number | null;
  ess_median: number | null;
  particles: number | null;
  resamples_per_s: number | null;
  collapses: number | null;
  compute_ms: MclCompute;
  period_ms: MclPeriod;
}

/** Readings over 200 mm with a confidence in a row's range (a parked robot's once), off the map: section 4.7 of the MCL review. */
export interface MclConfidenceRow {
  readings: number;
  median_in: number | null;
  within_1in_pct: number | null;
  within_2in_pct: number | null;
  over_3in_pct: number | null;
}

/** How far a sensor's readings trail the tracking wheel: the median of its runs' best delays, and that median's standard error (from 3 runs on). */
export interface MclDelay {
  ms: number | null;
  error_ms: number | null;
  runs: number;
}

export interface MclPooled {
  formats: number[];
  updates: number;
  seconds: number;
  readings: number;
  sensor: MclSensorStats;
  filter: MclFilterStats;
  confidence: Record<string, MclConfidenceRow>;
  delay: Record<string, MclDelay>;
}

/** One log's few numbers. */
export interface MclLogStats {
  log: string;
  updates: number;
  used_per_update: number | null;
  used_off_map_pct: number | null;
  lag_ms: number | null;
}

/** One simulated log's used readings against the team's map (`--truth`): how many are more than 3 in off it, cast from the poses in the log, and from where the robot really was. */
export interface MclTruth {
  start_s: number;
  updates: number;
  counted: number;
  used_per_update: number | null;
  off_pct: number | null;
  truth_off_pct: number | null;
}

/** MCL logs scored with the MCL review's numbers (`vexsim mcl-stats --json`): pooled over every log, and each log's few; and one log's against the truth, where that was asked. */
export interface MclStats {
  logs: number;
  pooled: MclPooled;
  each: MclLogStats[];
  truth?: MclTruth | null;
}

/** When an MCL log's clock started on its run's telemetry (`GET /api/mclstart`), found by lining up the pose the robot's code had in each (`vexsim.mcltruth`); or why it can't be. */
export interface MclStart {
  log: string;
  truth: string;
  start_s: number | null;
  apart_in: number | null;
  why?: string | null;
}

/** A saved result of a benchmark, a sweep or a calibration (`GET /api/results/{kind}`). */
export interface ResultAbout {
  id: string;
  kind: ResultKind;
  title: string;
  created: number;
  summary: string;
  kept?: boolean;
}

/** A saved result kept from pruning, or not (`PATCH /api/results/{kind}/{id}`). */
export interface ResultUpdate {
  kept: boolean;
}

export interface ScenarioController {
  name: string;
  kind: string;
  project: string | null;
  program?: string | null;
  native?: boolean;
  options?: Record<string, unknown>;
}

/** A benchmark scenario, described (`GET /api/bench/scenario?path=`). */
export interface ScenarioInfo {
  name: string;
  description: string;
  path: string;
  robot: string;
  field: string | null;
  task: string;
  tolerance_in: number | null;
  time_limit_s: number;
  noise: string | null;
  sensor_preset?: string | null;
  disturbances: string[];
  rules?: string | null;
  own_rules?: string | null;
  total_w?: number | null;
  drive_w?: number | null;
  check_awp?: boolean | null;
  randomized: string[];
  robot_seeds?: number[] | null;
  run_seeds?: number[] | null;
  localizers: string[];
  controllers: ScenarioController[];
}

export interface Metric {
  key: string;
  label: string;
}

export interface Combination {
  localizer: string;
  controller: string;
}

export interface Stats {
  mean: number;
  median: number;
  p95: number;
  max: number;
}

export interface BenchSummary {
  localizer: string;
  controller: string;
  trials: number;
  success_rate: number | null;
  timeouts: number;
  gave_up?: number;
  crashed?: number;
  stats: Record<string, Stats | null>;
  awp_checked?: number;
  awp_perimeter_clear?: number;
  line_checked?: number;
  line_crossed?: number;
  toggle_contact?: number;
  loader_contact?: number;
  moving?: number;
  lost?: number;
  touching?: number;
  reported?: Record<string, number>;
}

export interface WorstCase {
  localizer: string;
  controller: string;
  seed: number;
  file: string;
}

export interface CpuPoint {
  run: string;
  setting: string;
  utilization_pct: number | null;
  p95_in: number | null;
  control_ms: number | null;
  brain_ms: number | null;
  within_budget: boolean;
  trials: number;
  asked?: number;
  complete?: boolean;
  uncosted?: string[];
  front: boolean;
  cheapest_near_best: boolean;
  best_in_budget: boolean;
  utilization_low_pct?: number | null;
  utilization_high_pct?: number | null;
  control_low_ms?: number | null;
  control_high_ms?: number | null;
  brain_low_ms?: number | null;
  brain_high_ms?: number | null;
  within_budget_low?: boolean;
  within_budget_high?: boolean;
  best_in_budget_low?: boolean;
  best_in_budget_high?: boolean;
}

export interface CpuFront {
  mode?: string | null;
  source: string;
  factor?: number | null;
  band?: number[] | null;
  changed?: string[];
  points: CpuPoint[];
  advice: string;
  budget: number;
  epsilon: number;
  control_ms: number;
  others?: CpuFront[];
}

/** A benchmark's result (`GET /api/results/bench/{id}`). `rows` are the trials, as trials.csv has them. */
export interface BenchResult {
  cpu?: CpuFront | null;
  no_cpu?: string;
  about: ResultAbout;
  scenario: ScenarioInfo;
  first_seed: number;
  seeds: number;
  workers: number;
  wall_time_s: number;
  metrics: Metric[];
  combos: Combination[];
  summary: BenchSummary[];
  robot_spread?: (Record<string, string | number | null>)[];
  rows: Record<string, unknown>[];
  worst: WorstCase[];
  rerun_notes?: string[];
  report: string | null;
  files: string[];
  command: string;
  rules?: string | null;
  total_w?: number | null;
  drive_w?: number | null;
  sensor_preset?: string | null;
  check_awp?: boolean | null;
  robot_seeds?: number[] | null;
  run_seeds?: number[] | null;
  controller_settings?: Record<string, unknown>[];
  assumes?: Record<string, string>;
  notes?: string[];
  cap_ranking?: string;
  ambient_c?: number | null;
  folder?: string | null;
}

export interface ResultReplayRequest {
  file: string;
}

/** A worst case of a benchmark run at a terminal, to watch (`POST /api/bench/replay`). */
export interface BenchReplayRequest {
  folder: string;
  file: string;
}

/** A folder of the workspace's that holds a benchmark run at a terminal (`vexsim bench --out`: its trials.csv and bench.json), to open and compare (`GET /api/bench/folders`). */
export interface BenchFolder {
  path: string;
  title: string;
  created: number;
  summary: string;
}

/** A benchmark to compare: a result the app keeps (`result`: its id), or a folder of the workspace's that holds one (`folder`). */
export interface BenchSource {
  result?: string | null;
  folder?: string | null;
}

/** `vexsim bench compare` (`POST /api/bench/compare`): B's trials against A's, paired by seed. With no `b`, two combinations of A's benchmark. A combination is "localizer / controller", or a name only one has; with neither named, each one the two share. */
export interface BenchCompareRequest {
  a: BenchSource;
  b?: BenchSource | null;
  a_combination?: string | null;
  b_combination?: string | null;
  trades_time?: boolean;
}

/** A metric, B against A, over the seeds both have a number for (NaN: null). */
export interface ComparedMetric {
  metric: string;
  label: string;
  unit: string;
  n: number;
  mean_a: number | null;
  mean_b: number | null;
  diff: number | null;
  low: number | null;
  high: number | null;
  p95_a: number | null;
  p95_b: number | null;
  p95_change: number | null;
}

/** Success, B against A, over the paired seeds: each side's rate with its Wilson 95% interval, and the seeds B gained and lost, with McNemar's exact p. */
export interface ComparedSuccess {
  n: number;
  a: number;
  b: number;
  gained: number;
  lost: number;
  rate_a: number | null;
  rate_b: number | null;
  interval_a: [number | null, number | null];
  interval_b: [number | null, number | null];
  mcnemar_p: number;
}

/** How many trials timed out (or crashed) on each side. */
export interface ComparedTimeouts {
  a: number;
  b: number;
  new: number;
}

export interface CompareRule {
  name: string;
  holds: boolean;
  detail: string;
}

export interface ComparedAssumptions {
  a: Record<string, string>;
  b: Record<string, string>;
}

/** Something the two sides ran under that isn't the same: the robot, its rules, the noise. */
export interface ComparedDifference {
  what: string;
  a: string;
  b: string;
}

/** A grid's trials: they share robots and runs, and the intervals and p allow for both. */
export interface ComparedGrid {
  robots: number;
  runs: number;
}

/** Two combinations compared (`vexsim.bench.compare.Comparison.as_dict`, what `vexsim bench compare --json` writes): each metric, success and timeouts, each rule B must keep to, and the verdict. */
export interface BenchComparison {
  a: string;
  b: string;
  seeds: number[];
  only_a: number[];
  only_b: number[];
  grid: ComparedGrid | null;
  metrics: ComparedMetric[];
  success: ComparedSuccess;
  timeouts: ComparedTimeouts;
  crashes: ComparedTimeouts;
  rules: CompareRule[];
  trades_time: boolean;
  assumes: ComparedAssumptions;
  differs: ComparedDifference[];
  unrecorded: string[];
  verdict: "regression" | "improvement" | "no regression";
  improved: string[];
}

/** The workspace's sweeps (`.vexsim/sweeps.yaml`); `error` if that file can't be read. */
export interface SweepsFile {
  file: string;
  sweeps: Sweep[];
  error?: string | null;
}

export interface SaveSweeps {
  sweeps: Sweep[];
}

/** A saved sweep that varies FBLIB_AUTON over a name a routine no longer has: each such value, and what to write there. */
export interface RenamedInSweep {
  name: string;
  values: Record<string, string>;
}

/** A renamed routine's new name into the saved sweeps that have the old one (`PATCH /api/sweeps`), as `RenameInRuns` has it for the saved runs. */
export interface RenameInSweeps {
  sweeps: RenamedInSweep[];
}

export interface SweepVariation {
  label: string;
  env: Record<string, string>;
}

/** What a step aims for, as the robot code has it (LemLib's frame). */
export interface MotionTarget {
  x: number | null;
  y: number | null;
  theta: number | null;
  facing: boolean;
  tolerance_in: number | null;
  tolerance_deg: number | null;
}

/** One step of a routine as it went (`vexsim.runtime.motions.Motion.row`): a motion the robot code reported, or a route's step. Times are seconds into its period; poses are LemLib's (x, y in inches, theta in degrees clockwise from +y). */
export interface MotionRow {
  number: number;
  name: string;
  label: string;
  phase: string;
  target: MotionTarget;
  started_s: number | null;
  ended_s: number | null;
  time_s?: number | null;
  duration_s: number | null;
  result: string | null;
  end: "settled" | "passed" | "gave up" | null;
  pose: [number, number, number] | null;
  estimate: [number, number, number] | null;
  error_in: number | null;
  error_deg: number | null;
  believed_in: number | null;
  believed_deg: number | null;
  localization_in: number | null;
  exit_speed_in_s: number | null;
  exit_yaw_deg_s: number | null;
  moving: boolean;
  missed: boolean;
  motion_result?: RouteMotionResult | null;
}

/** How a competition period went (`vexsim.runtime.motions.Period.row`). */
export interface PeriodRow {
  name: string;
  limit_s: number | null;
  held?: boolean;
  seconds: number | null;
  cut: boolean;
  overran: boolean;
  at_s?: number | null;
  pose: [number, number, number] | null;
  estimate: [number, number, number] | null;
  perimeter_gap_in: number | null;
  perimeter_clear: boolean | null;
  awp_perimeter_gap_in?: number | null;
  awp_perimeter_clear?: boolean | null;
  line_crossed?: boolean | null;
  contacts?: string[];
  toggle_contact?: boolean;
  loader_contact?: boolean;
}

export interface CpuTask {
  id: number;
  name: string;
  priority: number;
  approximate: boolean;
  missing_cost?: boolean;
  slices: number;
  period_ms: number | null;
  period_p95_ms: number | null;
  calls_per_s: number;
  mean_ms: number;
  p95_ms: number;
  max_ms: number;
  utilization_pct: number;
  brain_mean_ms: number;
  brain_low_ms: number;
  brain_high_ms: number;
  brain_p95_ms: number;
  brain_pct: number;
  work_ms?: number | null;
  alive_s?: number[] | null;
  response_ms?: number | null;
  response_low_ms?: number | null;
  response_high_ms?: number | null;
  reading_age_ms?: number | null;
  overrun?: boolean;
}

/** What a run's CPU costs are the costs of. */
export interface CpuSource {
  program: string;
  build: string;
  robot: string;
  mode?: string | null;
  settings?: Record<string, string>;
}

/** A recorded task's costs: how many waits its loop has, and each slice's microseconds on a Brain, then for some of its PROS calls which one it was and how many were gone by then. */
export interface CpuCosts {
  name: string;
  loop: number;
  slices: number[][];
}

export interface CpuProfile {
  mode: string;
  source: string;
  factor: number;
  band: number[];
  ratios: Record<string, number>;
  host_kernels_us: Record<string, number>;
  duration_s: number;
  tasks: CpuTask[];
  total_pct: number;
  total_low_pct?: number | null;
  total_high_pct?: number | null;
  made_from?: CpuSource | null;
  changed?: string[];
  costs?: CpuCosts[] | null;
  costs_us?: Record<string, number[]> | null;
}

/** How a run's routine went (`vexsim.app.frames.routine_of`): each step, against where the robot really was, and each competition period. */
export interface RunMotions {
  steps: MotionRow[];
  periods: PeriodRow[];
  cpu?: CpuProfile | null;
  route: boolean;
}

/** A number over the trials that have it. */
export interface Spread {
  n: number;
  mean: number;
  p95: number;
  min: number;
  max: number;
}

/** One step over a run and variation's trials. */
export interface StepSummary {
  number: number;
  label: string;
  varies: boolean;
  trials: number;
  ended: number;
  results: Record<string, number>;
  moving: number;
  missed: number;
  ended_s: Spread | null;
  duration_s: Spread | null;
  error_in: Spread | null;
  error_deg: Spread | null;
  believed_in: Spread | null;
  believed_deg: Spread | null;
  localization_in: Spread | null;
  exit_speed_in_s: Spread | null;
  exit_yaw_deg_s: Spread | null;
}

/** How a route went with one seed (`RouteSeeds`). */
export interface RouteSeed {
  seed: number;
  error: string | null;
  finished: boolean;
  ended_s: number | null;
  steps: MotionRow[];
}

/** A route tried over several seeds (`vexsim.app.sweeps.try_seeds`): how each went, what its steps came to over them, and when the seeds that finished ended, against the autonomous period. */
export interface RouteSeeds {
  seeds: RouteSeed[];
  steps: StepSummary[];
  ended_s: Spread | null;
  period_s: number;
}

/** A variation of a sweep over all its trials, as `vexsim.app.sweeps.rank` orders them: best first by how far the code's pose was from the truth, then those that aren't ranked. */
export interface SweepRank {
  variation: string;
  runs: number;
  trials: number;
  failed: number;
  estimated: number;
  lost: number;
  missed?: number;
  mean_in: number | null;
  final_in: number | null;
  max_in: number | null;
}

/** A run and variation of a sweep, over its seeds (`vexsim.app.sweeps.summarize`). */
export interface SweepSummary {
  run: string;
  variation: string;
  trials: number;
  finished: number;
  failed: number;
  seconds: Spread | null;
  autonomous_s: Spread | null;
  autonomous_limit_s: number;
  late: number;
  awp_checked?: number;
  awp_perimeter_clear?: number;
  line_checked?: number;
  line_crossed?: number;
  toggle_contact?: number;
  loader_contact?: number;
  perimeter_checked: number;
  perimeter_clear: number;
  perimeter_gap_in: Spread | null;
  estimated: number;
  lost: number;
  mean_in: Spread | null;
  max_in: Spread | null;
  final_in: Spread | null;
  steps: StepSummary[];
}

/** One run of a sweep: what ran (`spec`, to run it again exactly), whether its program finished, and how far the robot code's pose was from the truth (None without one). */
export interface SweepTrial {
  index: number;
  run: string;
  variation: string;
  env: Record<string, string>;
  seed: number;
  start: [number, number, number];
  spec: RunSpec;
  finished: boolean;
  error: string | null;
  seconds: number | null;
  end: [number, number, number] | null;
  end_estimate: [number, number, number] | null;
  mean_in: number | null;
  max_in: number | null;
  final_in: number | null;
  max_deg: number | null;
  lost?: boolean | null;
  trace: (number | null)[];
  wall_s: number;
  steps?: MotionRow[];
  autonomous?: PeriodRow | null;
}

/** A sweep's result (`GET /api/results/sweeps/{id}`); live, its trials arrive one by one as the job's items. */
export interface SweepResult {
  cpu?: CpuFront | null;
  about: ResultAbout;
  sweep: Sweep;
  variations: SweepVariation[];
  trace_step_s: number;
  workers: number;
  wall_time_s: number;
  trials: SweepTrial[];
  summary?: SweepSummary[];
  ranking?: SweepRank[];
  files: string[];
}

export interface FitParameter {
  name: string;
  value: number;
  overridden: boolean;
}

/** What a fit adjusts unless told otherwise (`GET /api/calibrate/parameters?robot=`), and every other parameter it can adjust (`--fit`). */
export interface CalibrationSetup {
  robot: string;
  parameters: FitParameter[];
  others: FitParameter[];
}

export interface RoutineRequest {
  robot: string;
  project: string;
  write?: boolean;
}

export interface RoutineFile {
  path: string;
  state: "new" | "same" | "different";
}

export interface RoutineStep {
  name: string;
  start_s: number;
  seconds: number;
}

/** The calibration routine in a PROS project (`POST /api/calibrate/routine`). */
export interface RoutinePlan {
  project: string;
  files: RoutineFile[];
  seconds: number;
  steps: RoutineStep[];
}

export interface LogFacts {
  rows: number;
  seconds: number;
  found: string;
  skipped_lines: number;
  ignored_motors: number[];
}

export interface FittedParameter {
  name: string;
  before: number;
  after: number;
  uncertainty: number;
}

export interface DirectParameter {
  name: string;
  before: number | null;
  after: number;
}

export interface RmsGroup {
  group: string;
  unit: string;
  before: number | null;
  after: number;
}

export interface PanelSeries {
  name: string;
  values: (number | null)[];
}

export interface CalibrationPanel {
  title: string;
  unit: string;
  time_s: number[];
  series: PanelSeries[];
}

/** The model of the drive fitted to a robot's log (`vexsim.calibration.feedforward`): what a route's arcs and smooth paths drive with on that robot, as its drive: section. */
export interface FittedDrive {
  kS: number;
  kV: number;
  kA: number;
  kT: number;
  kP: number;
  max_velocity: number;
  max_accel: number;
  max_lateral_accel: number;
  top_speed: number;
  samples: number;
  r2: number;
  turned: boolean;
  velocity_rmse?: number | null;
  standard_errors?: Record<string, number>;
  arc_accel?: number | null;
  section: string;
  cpp?: string | null;
  cpp_note?: string | null;
}

/** A calibration's result (`GET /api/results/calibrations/{id}`). */
export interface CalibrationResult {
  about: ResultAbout;
  robot: string;
  log: string;
  log_facts: LogFacts;
  compare_only: boolean;
  parameters: FittedParameter[];
  direct: DirectParameter[];
  rms: RmsGroup[];
  overrides: Record<string, number>;
  replays: number;
  panels: CalibrationPanel[];
  files: string[];
  drive?: FittedDrive | null;
}

/** One of the session's tests, as the program's menu numbers it. */
export interface ProgramTest {
  number: number;
  key: string;
  title: string;
  kind: "on_hand" | "drive" | "push" | "spin";
  runs: number;
  place: string[];
  clearance_in: number | null;
  map: string | null;
  scale: number | null;
}

/** A test with no spot on the field, left out. */
export interface MissingTest {
  key: string;
  title: string;
  why?: string;
  blocked_by: string[];
  without?: string;
}

export interface ProgramPlan {
  robot: string;
  field: string;
  margin_in: number;
  tests: ProgramTest[];
  optional?: ProgramTest[];
  missing: MissingTest[];
  optional_missing?: MissingTest[];
}

/** A calibration program's folder (`GET /api/calibration/program`): whether the program and a PROS project are there, and the plan it was written with. */
export interface CalibrationProgram {
  folder: string;
  exists: boolean;
  pros_project: boolean;
  written: boolean;
  again: string | null;
  other_main: boolean;
  other_code: string[];
  plan: ProgramPlan | null;
  plan_files: string[];
}

/** One of a session's runs: its log, what collecting made of it, and what it measured. */
export interface SessionRun {
  file: string;
  test: string;
  run: number;
  name: string;
  started_ms: number;
  ended: string;
  quality: string;
  use: boolean;
  warnings: string[];
  result: string;
  plays: boolean;
  quick_fit: boolean;
}

/** A test the session has runs of, as the program's menu names it, whatever plan is there. */
export interface SessionTest {
  key: string;
  title: string;
  runs: number;
  optional: boolean;
}

/** A value a step of the fit found. */
export interface SessionValue {
  key: string;
  before: number | null;
  after: number | null;
  uncertainty: number | null;
  tolerance: number | null;
  pinned: boolean;
  note: string;
  why_not: string;
}

export interface SessionRms {
  group: string;
  unit: string;
  before: number | null;
  after: number | null;
}

export interface SessionStep {
  name: string;
  runs: string[];
  skipped: string;
  values: SessionValue[];
  rms: SessionRms[];
  notes: string[];
  warnings: string[];
}

export interface HeldOutGroup {
  group: string;
  unit: string;
  rms: number | null;
  noise: number | null;
}

/** The driving run the fit left out, replayed with what it found. */
export interface HeldOutRun {
  run: string;
  matches: boolean;
  groups: HeldOutGroup[];
}

/** One change the fit writes into the robot's config. */
export interface SessionChange {
  location: string;
  value: number | number[];
  key: string;
}

export interface SessionPlot {
  title: string;
  file: string;
}

/** A session's fit (its report/report.json). */
export interface SessionReport {
  robot: string;
  robot_file: string;
  config_digest: string;
  fitted: string;
  session: string;
  steps: SessionStep[];
  held_out: HeldOutRun | null;
  drive: string | null;
  drive_section: string | null;
  drive_cpp?: string | null;
  drive_cpp_note?: string | null;
  changes: SessionChange[];
  warnings: string[];
  plots: SessionPlot[];
}

/** A calibration session (`GET /api/calibration/session`): its runs and its latest fit. */
export interface CalibrationSessionState {
  path: string;
  name: string;
  exists: boolean;
  robot: string | null;
  field: string | null;
  practice: boolean;
  runs: SessionRun[];
  refused: string | null;
  tests: SessionTest[];
  report: SessionReport | null;
}

export interface SessionCollectRequest {
  session: string;
  folder?: string | null;
  again?: boolean;
}

/** Logs that another session has already, left out of the one they were collected for. */
export interface HeldLogs {
  session: string;
  logs: number;
}

export interface SessionCollected {
  card: string;
  added: number;
  messages: string[];
  elsewhere: HeldLogs[];
  state: CalibrationSessionState;
}

export interface CardLog {
  name: string;
  detail: string;
  size: number;
  modified: number;
}

/** The brain's SD card in this computer, and vexsim's logs on it (`GET /api/calibration/card`). */
export interface CardLogs {
  card: string | null;
  logs: CardLog[];
}

export interface CardImportRequest {
  names: string[];
  folder: string;
}

/** The card's logs copied into the workspace (`POST /api/calibration/card`). */
export interface CardImported {
  card: string;
  copied: string[];
  there: string[];
}

export interface SessionUseRequest {
  session: string;
  file: string;
  use: boolean;
}

/** Where the robot was parked for a Tape survey log, from the field's center (in, and degrees counterclockwise from +x). None: not measured, or not a number in the file. */
export interface TapeSpot {
  log: string;
  x: number | null;
  y: number | null;
  heading: number | null;
  hold_out?: boolean;
}

/** The taped field, as the session's tape.yaml has it (docs/hardware.md). */
export interface TapeSurvey {
  x_in: (number | null)[];
  y_in: (number | null)[];
  spots: TapeSpot[];
}

export interface SaveTapeSurvey {
  session: string;
  survey: TapeSurvey;
}

export interface TapeLog {
  file: string;
  run: number;
}

/** A file of the workspace the brain's speed (T9) is told by. */
export interface HardwareFile {
  path: string;
  detail: string;
}

/** A value the hardware tests found. */
export interface HardwareValue {
  key: string;
  port: number | null;
  location: string | null;
  before: number | string | null;
  after: number | string;
  why_not: string;
}

/** One of the hardware tests, T1 to T10 (docs/hardware.md). */
export interface HardwareTest {
  test: string;
  found: boolean;
  values: HardwareValue[];
  note: string;
}

/** How the heat logs fitted: one factor on the heat model's four constants. */
export interface HeatFit {
  factor: number;
  sd: number | null;
  room_c: number | null;
  starts_c: number[];
  rms_c: number | null;
}

/** How far off an IMU read by hand's ten turns, as a fraction, each way. */
export interface ImuTurns {
  port: number;
  condition: string;
  cw: number | null;
  ccw: number | null;
}

export interface BrainSpeed {
  factor: number;
  band: number[];
  ratios: Record<string, number>;
  predicted_us: number | null;
  measured_us: number | null;
  ratio: number | null;
}

export interface SurveyedSensor {
  port: number;
  scale: number;
  offset_in: number;
  spots: number;
  max_residual_mm: number;
  holdout_max_mm: number | null;
}

export interface SurveyFit {
  size_in: number[];
  before_in: number[] | null;
  spread_in: number[];
  sensors: SurveyedSensor[];
  missing_ports: number[];
}

export interface HardwareChange {
  location: string;
  value: number | string;
}

/** What a session's hardware tests found (its report/hardware_report.json). */
export interface HardwareReport {
  robot: string;
  robot_file: string;
  field_file: string | null;
  config_digest: string;
  field_digest: string | null;
  fitted: string;
  room_c: number | null;
  profile: string | null;
  localization_log: string | null;
  tests: HardwareTest[];
  heat: HeatFit | null;
  imu: ImuTurns[];
  brain: BrainSpeed | null;
  survey: SurveyFit | null;
  changes: HardwareChange[];
  field_size: number[] | null;
}

/** A session's hardware tests (`GET /api/calibration/hardware`). */
export interface HardwareState {
  session: string;
  practice: boolean;
  refused: string;
  heat_logs: number;
  tape_logs: TapeLog[];
  tape_unused: string[];
  survey: TapeSurvey | null;
  survey_problem: string;
  report: HardwareReport | null;
  profiles: HardwareFile[];
  localization_logs: HardwareFile[];
}

export interface SessionApplyRequest {
  session: string;
  text: string;
  fit?: "session" | "hardware" | "field_size";
}

export interface SessionApplied {
  text: string;
  check: ConfigCheck;
  changes: number;
}

/** The autonomous check's pass marks: the team's (.vexsim/calibration.yaml), or vexsim's. */
export interface PassMarks {
  max_distance_in: number;
  max_heading_deg: number;
  source: string;
  file: string | null;
  warnings: string[];
}

export interface SavePassMarks {
  max_distance_in: number;
  max_heading_deg: number;
}

export interface LoggerRequest {
  project: string;
}

export interface WrittenFile {
  path: string;
  state: "new" | "updated" | "same";
}

/** vexsim's logger in a PROS project (`GET /api/logger?project=`; `POST /api/logger` adds it, as `vexsim logger add` does). */
export interface ProjectLogger {
  project: string;
  files: RoutineFile[];
  starts: boolean;
  lemlib: boolean;
  main_cpp: string;
  wrote: WrittenFile[];
}

/** Where two corners' tape marks put the robot (`parse_end`'s words). */
export interface EndRequest {
  robot: string;
  field: string;
  text: string;
}

export interface EndFound {
  x: number;
  y: number;
  heading: number;
  misfit_in: number;
  corners: string[];
  warning: string | null;
}

export interface CheckMarks {
  max_distance_in: number;
  max_heading_deg: number;
  source: string;
}

/** A real run, against the simulated ones. */
export interface CheckRun {
  log: string;
  end: string | null;
  measured: [number, number, number] | null;
  end_off: [number, number] | null;
  run_rms_in: number | null;
  parted_s: number | null;
}

export interface CheckSim {
  seed: number;
  end: [number, number, number];
}

/** An autonomous check (`GET /api/results/checks/{id}`). */
export interface AutonCheckResult {
  about: ResultAbout;
  routine: string;
  env?: Record<string, string>;
  robot: string | null;
  field: string | null;
  program: string | null;
  start: [number, number, number] | null;
  marks: CheckMarks;
  passed: boolean;
  failures: string[];
  warnings: string[];
  runs: CheckRun[];
  sims: CheckSim[];
  sim_end: [number, number, number] | null;
  end_off: [number, number] | null;
  run_rms_in: number | null;
  sim_spread: [number, number] | null;
  real_spread: [number, number] | null;
  plots: string[];
}

/** Set `overrides` in a robot config's text (`POST /api/config/overrides`). */
export interface ConfigOverridesRequest {
  text: string;
  values: Record<string, number>;
}

/** A key a robot config's `overrides` takes (`GET /api/overrides`): what it is when it isn't overridden (its spec's default; a sensor's, its default noise preset's; None: no limit), the words it can be for a setting that's one (`motor.zero_voltage`), and what the spec says of it. */
export interface OverrideParam {
  key: string;
  group: string;
  name: string;
  default: number | string | null;
  choices?: string[];
  about?: string;
}

/** The user's settings for builds and runs on this computer (`PUT /api/preferences`), each the value of an environment variable vexsim reads; "" leaves it to vexsim. */
export interface Preferences {
  cxx?: string;
  lemlib_source?: string;
  lemlib_version?: string;
  step?: "" | "python" | "compiled" | "check";
  pros?: string;
}

/** The settings (`GET /api/preferences`, and the answer to a save): as saved, and those an environment variable set before vexsim started, which win over what's saved. A setting that isn't right (a compiler that isn't there, say) is an answer too, not an error: the save says why it saved nothing (`problem`). */
export interface PreferencesInfo {
  saved: Preferences;
  environment: Record<string, string>;
  variables: Record<string, string>;
  file: string;
  problem?: string | null;
}

/** A folder the app can open (`GET /api/folders`), by its full path. */
export interface FolderChoice {
  path: string;
  name: string;
  detail?: string;
}

/** `GET /api/folders`: the folders the app can open. `recent`: those vexsim was started on from outside the browser (a terminal, a shortcut, VS Code), the latest first, the one this vexsim was started on among them; `inside`: those inside the one open now that vexsim opens as folders of their own. The one open now (`folder`) is in neither if it was opened from inside another. `busy`: why it can't open another just now (a run or a job is going), or None. */
export interface Folders {
  folder: string;
  recent: FolderChoice[];
  inside: FolderChoice[];
  busy?: string | null;
}

/** `POST /api/folders/open`: open one of the folders `GET /api/folders` offers, by the path it gave (no other: 422; the one open stays open as it is); refused (409) while a run or a job is going. The answer is the server's `AppInfo`, on the folder opened. */
export interface OpenFolder {
  path: string;
}

/** Where this computer keeps shortcuts (the Start menu, the desktop, the applications menu, the Applications folder), and the folder's shortcut there. */
export interface ShortcutPlace {
  label: string;
  path: string;
  made: boolean;
}

/** The shortcuts that open the folder open in vexsim's own window (`vexsim shortcut`): `GET /api/shortcut` says where they go and which are there; `POST` makes them, and `DELETE` removes them (`--remove`). `changed`: the places one was made in or removed from, by that request. `problem`: why this computer can't have them (None: it can). */
export interface Shortcuts {
  folder: string;
  places: ShortcutPlace[];
  changed?: string[];
  problem?: string | null;
}

/** Where vexsim keeps one kind of its files, and the environment variable that moves them (read when vexsim starts). */
export interface Kept {
  what: "runs" | "results" | "builds" | "settings";
  path: string;
  variable: string;
  moved: boolean;
}

/** `GET /api/about`: the folder open, where vexsim keeps its runs, results, builds and this computer's settings, and the vexsim and Python it runs on. */
export interface About {
  folder: string;
  kept: Kept[];
  version: string;
  python: string;
  executable: string;
  platform: string;
}

export interface ConsoleMessage {
  type: "console";
  lines: string[];
}

export interface BuildMessage {
  type: "build";
  lines: string[];
}

export interface ErrorMessage {
  type: "error";
  message: string;
  issues: Issue[];
  traceback: string | null;
}

export interface SimpleCommand {
  cmd: "pause" | "resume" | "restart" | "stop";
}

/** Advance a paused run. */
export interface StepCommand {
  cmd: "step";
  ms?: number;
}

export interface SpeedCommand {
  cmd: "speed";
  value: number;
}

/** The virtual controller's sticks (-127 to 127) and pressed buttons. */
export interface InputCommand {
  cmd: "input";
  analog: Record<string, number>;
  digital: string[];
}
